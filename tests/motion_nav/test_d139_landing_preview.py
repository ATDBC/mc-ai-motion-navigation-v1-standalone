from __future__ import annotations

from mc2p.motion_nav.actions.profiles import ActionProfiles

from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from mc2p.contracts.action import ActionPriorityV0
from mc2p.contracts.action_v1 import LookV1, MovementV1
from mc2p.motion_nav.action_route import ActionRoute, ControlledDropSegment, WalkSegment
from mc2p.motion_nav.action_route_executor import ActionRouteDecision, ActionRouteExecutor, ActionRouteState
from mc2p.motion_nav.async_work import AsyncComputationScope
from mc2p.motion_nav.controlled_drop import ControlledDropEdge
from mc2p.motion_nav.fixed_route import FixedRoute, GroundHandoffTarget, RoutePoint
from mc2p.motion_nav.landing_edge_probe import LandingEdgeProbe
from mc2p.motion_nav.motion_coordination import (
    GapPreparationStatus, MotionRouteCoordinator, _planned_air_transition_request,
    prepare_planned_air_transition,
)
from mc2p.motion_nav.motion_solver import (
    DEFAULT_AIR_TRANSITION_POLICIES, MotionCommandTick, SolveStatus, solve_air_transition,
)
from mc2p.motion_nav.navigation_session import NavigationSession, NavigationSessionProfiles
from mc2p.motion_nav.movement_transition import MovementMode
from mc2p.motion_nav.online_motion import CandidateExecutionWindow
from mc2p.motion_nav.physics_adapter import PhysicsWorldView
from mc2p.motion_nav.physics_types import JAVA_1_21_RULESET
from mc2p.motion_nav.retry_ledger import RetryLedger
from mc2p.motion_nav.route_admission import ActiveRoute, ExecutableCorridor
from mc2p.motion_nav.route_body_controller import RouteControl
from mc2p.motion_nav.support_surfaces import HorizontalRegion, SupportSurface, SurfaceNodeId
from mc2p.motion_nav.world_model import BlockGeometry, VisualAirEvidence
from tests.motion_nav.test_navigation_session import _InlinePlanner, _ground_anchor, _source
from tests.observation_v3_fixtures import valid_snapshot_v3
from tests.sim.runner import InlineMotionWorker, LatencyMotionWorker, Scenario, run
from tests.sim.continuity_courses import all_courses, course_scene


class LandingPreviewTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.profiles = NavigationSessionProfiles.load(Path("config/motion-navigation"))

    def fixture(self, *, height=2, dependencies=(), extra_walk=False, current_walk=True,
                landing_preview=True):
        session = NavigationSession(
            "landing-preview", self.profiles, planner_worker=_InlinePlanner(),
            clock_ns=lambda: 1_000_000_000,
            landing_preview=landing_preview, require_landing_sight=True,
        )
        session.bind_source(_source())
        current = session.ingest(valid_snapshot_v3(sequence=1))
        owner = current.world._owner
        stamp = current.body.stamp
        owner.confirm_air(stamp, tuple(
            (x, y, z) for x in range(-2, 3)
            for y in range(57, 69) for z in range(-2, 11)
        ))
        stone = BlockGeometry.full_cube("minecraft:stone")
        owner.observe_blocks(stamp, {
            **{(x, 63, z): stone for x in range(-1, 2) for z in range(-2, 4)},
            **{(x, 63 - height, z): stone for x in range(-1, 2) for z in range(4, 10)},
        })
        current = replace(current, world=owner.view(), body=replace(current.body, yaw_radians=0.))
        session.observe(current, ())
        start_id = SurfaceNodeId(0, 3, 64, 0)
        end_id = SurfaceNodeId(0, 4, 64 - height, 0)
        start = SupportSurface(
            start_id, (.5, 64., 3.5), HorizontalRegion(0, 3, 1, 4),
            1., ("minecraft:stone",), (),
        )
        end = SupportSurface(
            end_id, (.5, float(64 - height), 4.5), HorizontalRegion(0, 4, 1, 5),
            1., ("minecraft:stone",), (),
        )
        walk = WalkSegment(
            FixedRoute("preview-walk", (RoutePoint(.5, 64., .5), RoutePoint(.5, 64., 3.5))),
            (SurfaceNodeId(0, 0, 64, 0), start_id), (),
        )
        drop = ControlledDropSegment(
            ControlledDropEdge(start_id, end_id, next(
                profile.profile_id for profile in self.profiles.action_profiles.values() if hasattr(profile, 'mode')
                if profile.mode is MovementMode.CONTROLLED_DROP
            ), 1., ()),
            start, end, dependencies,
        )
        prefix = (walk, walk) if extra_walk else (walk,) if current_walk else (drop,)
        actions = ActionRoute("preview-route", prefix + (drop,))
        route = ActiveRoute(
            "preview-route", 1, "request", "goal", 1,
            current.session.value, None, 1., 0., (),
            ExecutableCorridor((start_id, end_id), (), 1., end_id), actions,
        )
        executor = ActionRouteExecutor(self.profiles.ground, self.profiles.action_profiles, ground_modes=self.profiles.ground_modes)
        executor.start(
            actions, current,
        )
        control = RouteControl(route, executor)
        self.assertTrue(session._supervisor.offer_route(control, current))
        landing = (0, 64 - height, 4)
        return session, current, control, landing

    def proposal(self, session, current, *, look=None, conditioned=None, decision=None):
        if decision is None:
            decision = ActionRouteDecision(
                ActionRouteState.RUNNING, MovementV1(forward=1), look,
                1, 0, "tracking", (), 0,
            )
        body = SimpleNamespace(
            decision=decision,
            route_advance=SimpleNamespace(conditioned_ordinary_walk=conditioned is not None,
                                         control=session._supervisor.route),
        )
        return session._route_proposal(
            body, current, None, 2_000_000_000, None, conditioned,
        )

    def assert_no_preview_pitch(self, proposal):
        self.assertTrue(all(
            row.intent.look is None or row.intent.look.pitch_delta_degrees == 0.
            for row in proposal.control_frame.intents
        ))

    def test_approaching_walk_requests_landing_and_looks_down_at_task_priority(self):
        session, current, _, landing = self.fixture()
        proposal = self.proposal(session, current)
        self.assertIn(landing, proposal.control_frame.observation_request.air_positions)
        looks = [row.intent for row in proposal.control_frame.intents if row.intent.look is not None]
        self.assertEqual(len(looks), 1)
        self.assertIs(looks[0].priority, ActionPriorityV0.TASK)
        self.assertEqual(looks[0].look.yaw_delta_degrees, 0.)
        self.assertGreater(looks[0].look.pitch_delta_degrees, 0.)
        self.assertLessEqual(looks[0].look.pitch_delta_degrees, 36.)
        self.assertEqual(proposal.route_decision.look, looks[0].look)
        self.assertEqual(session._last_decision.look, looks[0].look)

    def test_disabled_preview_keeps_walk_look_and_does_not_request_landing(self):
        # Exercises the edge-probe fallback; landing preview would supply ordinary evidence first.
        session, current, _, _ = self.fixture(landing_preview=False)
        original = LookV1(-17.25, 0.)
        proposal = self.proposal(session, current, look=original)
        self.assertEqual(proposal.control_frame.observation_request.air_positions, ())
        self.assertEqual(proposal.route_decision.look, original)
        self.assert_no_preview_pitch(proposal)

    def test_default_preview_keeps_far_drop_probe_fallback(self):
        course = next(course for course in all_courses() if course.name == "drop-4-budget")
        created = []
        initialize = LandingEdgeProbe.__post_init__

        def capture(probe):
            initialize(probe)
            created.append(probe.landing_cell)

        with patch.object(LandingEdgeProbe, "__post_init__", capture):
            result = run(Scenario(
                course.name, course_scene(course), course.start, course.goal,
                yaw_degrees=course.yaw_degrees, max_ticks=600,
                damage_points=course.damage_budget, landing_preview=True, require_landing_sight=True,
            ), motion_factory=LatencyMotionWorker)

        self.assertEqual(result.outcome, "success", result.reason)
        self.assertEqual(result.violations, [])
        self.assertLessEqual(result.damage, course.damage_budget)
        self.assertTrue(created)

    def test_walk_yaw_is_preserved_when_pitch_is_merged(self):
        session, current, _, _ = self.fixture()
        original = LookV1(-17.25, 0.)
        proposal = self.proposal(session, current, look=original)
        looks = [row.intent for row in proposal.control_frame.intents if row.intent.look is not None]
        self.assertEqual(len(looks), 1)
        self.assertEqual(looks[0].look.yaw_delta_degrees, original.yaw_delta_degrees)
        self.assertGreater(looks[0].look.pitch_delta_degrees, 0.)
        self.assertIs(looks[0].priority, ActionPriorityV0.TASK)

    def test_conditioned_external_look_keeps_request_without_pitch(self):
        session, current, _, landing = self.fixture()
        proposal = self.proposal(session, current, conditioned="external-look")
        self.assertIn(landing, proposal.control_frame.observation_request.air_positions)
        self.assert_no_preview_pitch(proposal)

    def test_requests_repeat_without_adapter_retry_and_respect_budgets(self):
        dependencies = tuple((index, 60, 4) for index in range(1, 16))
        session, _, _, landing = self.fixture(dependencies=dependencies)
        # Prime ordinary dependency refreshes so only the preview contributes.
        session._adapter.air_request(dependencies, max_positions=128, include_known=True)
        first = session.observation_request(max_positions=8)
        second = session.observation_request(max_positions=8)
        self.assertEqual(first.air_positions, second.air_positions)
        self.assertEqual(len(first.air_positions), 8)
        self.assertIn(landing, first.air_positions)
        self.assertIn((0, 61, 4), first.air_positions)
        self.assertEqual(session.observation_request(max_positions=1).air_positions, (landing,))
        self.assertEqual(session.observation_request(max_positions=0).air_positions, ())
        self.assertEqual(len(session.observation_request(max_positions=128).air_positions), 8)

    def test_sufficient_evidence_or_owned_probe_disables_preview(self):
        for evidence in (False, True):
            with self.subTest(evidence=evidence):
                session, current, _, landing = self.fixture()
                if evidence:
                    current.world._owner.confirm_air(
                        current.body.stamp, (landing,),
                        {landing: VisualAirEvidence(current.body.stamp, 4., True)},
                    )
                    current = replace(current, world=current.world._owner.view())
                    session.observe(current, ())
                else:
                    session._edge_probe = LandingEdgeProbe("goal", 1, landing, 1)
                self.assertEqual(session.observation_request().air_positions, ())
                self.assert_no_preview_pitch(self.proposal(session, current))

    def test_single_block_drop_does_not_preview(self):
        session, current, _, _ = self.fixture(height=1)
        self.assertEqual(session.observation_request().air_positions, ())
        self.assert_no_preview_pitch(self.proposal(session, current))

    def test_only_immediate_successor_is_previewed(self):
        session, current, _, _ = self.fixture(extra_walk=True)
        self.assertEqual(session.observation_request().air_positions, ())
        self.assert_no_preview_pitch(self.proposal(session, current))

    def test_non_walk_current_action_does_not_preview_its_successor(self):
        session, current, _, _ = self.fixture(current_walk=False)
        self.assertEqual(session.observation_request().air_positions, ())
        self.assert_no_preview_pitch(self.proposal(session, current))

    def test_preview_requires_ground_and_horizontal_range(self):
        for grounded, position in ((False, (.5, 64., .5)), (True, (.5, 64., -1.01))):
            with self.subTest(grounded=grounded, position=position):
                session, current, _, _ = self.fixture()
                current = replace(current, body=replace(
                    current.body, is_on_ground=grounded, position=position,
                ))
                session.observe(current, ())
                self.assertEqual(session.observation_request().air_positions, ())
                self.assert_no_preview_pitch(self.proposal(session, current))

    def test_pending_motion_solve_keeps_request_without_pitch(self):
        session, current, control, landing = self.fixture()
        worker = LatencyMotionWorker()
        coordinator = MotionRouteCoordinator(
            control.route, control.executor, worker,
            retry_ledger=RetryLedger("preview-task"),
            computation_scope=AsyncComputationScope(current.session.value, "preview-task", 1),
            clock_ns=lambda: 1_000_000_000,
        )
        session._supervisor._route = replace(control, coordinator=coordinator)
        coordinator._submit_action(
            1, _ground_anchor(current), PhysicsWorldView(current.world, JAVA_1_21_RULESET),
            entry_prefix=(MotionCommandTick(MovementV1(forward=1), 0.),),
        )
        proposal = self.proposal(session, current)
        self.assertIn(landing, proposal.control_frame.observation_request.air_positions)
        self.assert_no_preview_pitch(proposal)

    def test_verified_command_keeps_request_without_pitch(self):
        session, current, _, landing = self.fixture()
        decision = ActionRouteDecision(
            ActionRouteState.RUNNING, MovementV1(forward=1), LookV1(),
            1, 0, "tracking", (), 0,
            verified_command_index=0, expected_movement_tick=2,
            latest_movement_tick=3,
        )
        proposal = self.proposal(session, current, decision=decision)
        self.assertIn(landing, proposal.control_frame.observation_request.air_positions)
        self.assert_no_preview_pitch(proposal)

    def test_newly_submitted_solve_keeps_request_without_pitch(self):
        session, current, control, landing = self.fixture()
        worker = InlineMotionWorker()
        coordinator = MotionRouteCoordinator(
            control.route, control.executor, worker,
            retry_ledger=RetryLedger("preview-task"),
            computation_scope=AsyncComputationScope(current.session.value, "preview-task", 1),
            clock_ns=lambda: 1_000_000_000,
        )
        session._supervisor._route = replace(control, coordinator=coordinator)
        anchor = _ground_anchor(current)
        coordinator._submit_action(
            1, anchor, PhysicsWorldView(current.world, JAVA_1_21_RULESET),
            entry_prefix=(MotionCommandTick(MovementV1(forward=1), 0.),),
        )
        self.assertTrue(any(name == "pending_connection" for _, name in coordinator.async_diagnostics.resources))
        proposal = self.proposal(session, current)
        self.assertIn(landing, proposal.control_frame.observation_request.air_positions)
        self.assert_no_preview_pitch(proposal)

    def test_installed_and_executing_ground_prefix_keep_request_without_pitch(self):
        session, current, control, landing = self.fixture()
        anchor = _ground_anchor(current)
        anchor = replace(anchor, physics_state=replace(anchor.physics_state, position=(.5, 64., 3.5)))
        world = PhysicsWorldView(current.world, JAVA_1_21_RULESET)
        request, reason = _planned_air_transition_request(
            control.route, 1, anchor, CandidateExecutionWindow(2, 3),
            control.executor._damage_budget, DEFAULT_AIR_TRANSITION_POLICIES,
        )
        self.assertEqual(reason, "ready")
        solved = solve_air_transition(anchor, world, request)
        self.assertIs(solved.status, SolveStatus.SOLVED)
        prepared = prepare_planned_air_transition(
            control.route, 1, anchor, world, candidate_revision=1,
            intended_start_tick=2, precomputed=solved,
        )
        self.assertIs(prepared.status, GapPreparationStatus.READY)
        control.executor.install_verified_motion(prepared.candidate)
        self.assertTrue(control.executor.has_verified_motion(1))
        for executing in (False, True):
            with self.subTest(executing=executing):
                if executing:
                    control.executor.prepare_ground_handoff(GroundHandoffTarget(
                        (.5, 64., 3.5), 2, (MovementV1(forward=1),), 6,
                        movement_yaws_radians=(0.,),
                    ))
                proposal = self.proposal(session, current)
                self.assertIn(landing, proposal.control_frame.observation_request.air_positions)
                self.assert_no_preview_pitch(proposal)


if __name__ == "__main__":
    unittest.main()
