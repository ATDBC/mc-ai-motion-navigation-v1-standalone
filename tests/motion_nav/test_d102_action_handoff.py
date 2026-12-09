
from mc2p.motion_nav.actions.profiles import ActionProfiles
"""Ordinary action completion, tracker progress and input responsibility."""
from mc2p.motion_nav.motion_solver import (
    DEFAULT_AIR_TRANSITION_POLICIES,

)
from mc2p.motion_nav.motion_risk import TaskDamageBudget
from dataclasses import replace
import unittest
from unittest.mock import patch

from mc2p.contracts.action_v1 import ActionSnapshotV1, MovementV1
from mc2p.motion_nav.action_route import ActionRoute, JumpGapSegment, WalkSegment
from mc2p.motion_nav.action_route_executor import ActionRouteExecutor
from mc2p.motion_nav.actions.registry import ACTION_REGISTRY, ActionRegistry
from mc2p.motion_nav.async_work import AsyncComputationScope
from mc2p.motion_nav.execution_supervisor import ExecutionSupervisor
from mc2p.motion_nav.fixed_route import FixedRoute, FixedRouteController, RoutePoint
from mc2p.motion_nav.jump_gap import JumpGapEdge
from mc2p.motion_nav.motion_candidate import AdmittedMotionCandidate, MotionCandidateContext, VerifiedMotionCandidate
from mc2p.motion_nav.motion_coordination import MotionRouteCoordinator
from mc2p.motion_nav.motion_risk import TaskDamageBudget
from mc2p.motion_nav.motion_solver import (
    AirTransitionSolveRequest,
    LandingRegion,
    solve_air_transition,
)
from mc2p.motion_nav.motion_worker import MotionResultInbox
from mc2p.motion_nav.online_motion import (
    CandidateExecutionWindow, InputApplicationLedger, InputApplicationStatus,
    InputLedgerCapacityExceeded, MotionTickPhase, StateAnchor,
)
from mc2p.motion_nav.physics_adapter import PhysicsWorldView
from mc2p.motion_nav.retry_ledger import RetryLedger
from mc2p.motion_nav.route_admission import ActiveRoute, ExecutableCorridor
from mc2p.motion_nav.route_body_controller import RouteControl
from mc2p.motion_nav.route_validation import ActiveRouteValidationDisposition
from mc2p.motion_nav.support_surfaces import HorizontalRegion, SupportSurface, SurfaceNodeId
from mc2p.motion_nav.world_model import ObservationStamp, WorldSessionId
from tests.motion_nav import test_b10_motion_candidate as candidate_fixtures
from tests.motion_nav.test_b10_online_motion import sample
from tests.motion_nav import test_d102_receiver as receiver_fixtures
from tests.motion_nav.test_fixed_route_walk import profile as ground_profile
from tests.motion_nav.test_jump_up import jump_profile


class ActionHandoffTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        from tests.motion_nav.test_b10_gap_solver import fixture
        anchor, world, _, _ = fixture()
        cls.world = world._world._owner
        stamp = ObservationStamp(anchor.session, 1, 1, "test", 0)
        cls.world.confirm_air(stamp, ((0, 63, 3),))
        world = PhysicsWorldView(cls.world.view(), world.ruleset)
        cls.physics_world = world
        cls.proofs = []
        state = anchor.physics_state
        for index, z in enumerate((2, 4)):
            current = cls.anchor(state, index + 1)
            solved = solve_air_transition(current, world, AirTransitionSolveRequest(
                'jump_gap',
                (0, 1),
                LandingRegion(.3, .7, z + .3, z + .7, 64.),
                CandidateExecutionWindow(state.movement_tick_id + 1, state.movement_tick_id + 2),
                max_candidates=12,
                max_ticks=20,
                policy=DEFAULT_AIR_TRANSITION_POLICIES['jump_gap'],
            ))
            if solved.proof is None:
                raise AssertionError("the ordinary solver must select each gap input sequence")
            cls.proofs.append(solved.proof)
            state = solved.proof.exit_state

    @staticmethod
    def anchor(state, observation):
        return StateAnchor(state.session, observation, state.movement_tick_id,
                           MotionTickPhase.AFTER_MOVEMENT, None, None, state.ruleset_id,
                           state.state_schema, "mc2p.input-projection.v1", state)

    def frame(self, anchor):
        result = candidate_fixtures.VerifiedMotionRouteIntegrationTests.frame(self.world.view(), anchor.physics_state,
                                                         anchor.observation_sequence_id)
        return replace(result, body=replace(result.body, movement_tick_id=anchor.movement_tick_id))

    def setUp(self):
        self.worker = receiver_fixtures.QueuedWorker()
        self.inbox = MotionResultInbox(worker=self.worker)
        self.addCleanup(self.inbox.close)
        surfaces = []
        for z in (0, 2, 4):
            node = SurfaceNodeId(0, z, 64, 0)
            surfaces.append(SupportSurface(node, (.5, 64., z + .5),
                HorizontalRegion(0, z, 1, z + 1), 1., ("minecraft:stone",), ()))
        actions = tuple(JumpGapSegment(JumpGapEdge(a.node_id, b.node_id, "test-gap", .9, ()),
                        a, b, ()) for a, b in zip(surfaces, surfaces[1:]))
        route_id = "d102-handoff"
        self.route = ActiveRoute(route_id, 1, "request-handoff", "goal-handoff", 1,
            self.proofs[0].entry_state.session.value, None, 4., 0., (),
            ExecutableCorridor(tuple(s.node_id for s in surfaces), (), 4., surfaces[-1].node_id),
            ActionRoute(route_id, actions))
        self.executor = ActionRouteExecutor(ground_profile(), ActionProfiles({'jump_up': jump_profile()}))
        self.coordinator = MotionRouteCoordinator(self.route, self.executor, self.worker,
            result_inbox=self.inbox, retry_ledger=RetryLedger("task-handoff"),
            computation_scope=AsyncComputationScope(self.route.world_session, "task-handoff", 1))
        self.current = self.anchor(self.proofs[0].entry_state, 1)
        self.ledger = InputApplicationLedger()
        self.ledger_id = "ledger-handoff"
        self.ledger.submit(self.current.session, ActionSnapshotV1("episode", 10, 1, 1_000_000),
                           requested_first_tick=self.current.movement_tick_id)
        self.ledger.observe_sample(sample(10, self.current.movement_tick_id, forward=0., sample_state="neutral"))
        self.coordinator.start(self.frame(self.current))
        for index, proof in enumerate(self.proofs):
            context = MotionCandidateContext(self.route.source_request_id, 0, self.route.goal_id, 1,
                route_id, 1, index, index + 1, TaskDamageBudget(), proof.resource_incomplete_reasons)
            self.executor.install_verified_motion(AdmittedMotionCandidate(
                VerifiedMotionCandidate(proof, context), proof.anchor_observation_sequence_id,
                proof.anchor_movement_tick_id, proof.execution_window.earliest_start_tick))
        self.control = RouteControl(self.route, self.executor, self.coordinator)
        self.supervisor = ExecutionSupervisor()
        self.supervisor.offer_route(self.control, self.frame(self.current), self.ledger, self.current)
        self.executor.decide(self.frame(self.current), state_anchor=self.current, input_ledger=self.ledger)


    @staticmethod
    def damage_registry():
        return ActionRegistry(tuple(
            replace(
                spec,
                tracks_damage=True,
                expected_damage_points=lambda action: 7.0,
                damage_committed=lambda action, frame, *, force=False: (
                    force or not frame.body.is_on_ground
                ),
            ) if spec.segment_type is JumpGapSegment else spec
            for spec in ACTION_REGISTRY.specs
        ))

    def observe_first(self, *, stop_airborne=False):
        proof = self.proofs[0]
        for index, command in enumerate(proof.commands):
            decision = self.executor.decide(self.frame(self.current), state_anchor=self.current,
                                            input_ledger=self.ledger)
            tick = proof.execution_window.earliest_start_tick + index
            sequence = 20 + index
            if decision.verified_command_index is not None:
                self.executor.register_verified_submission(index, control_sequence=sequence,
                    requested_movement_tick=decision.expected_movement_tick,
                    requested_latest_movement_tick=decision.latest_movement_tick)
            action = ActionSnapshotV1("episode", sequence, self.current.observation_sequence_id,
                                      1_000_000, movement=command.movement)
            self.ledger.submit(self.current.session, action, requested_first_tick=tick)
            self.ledger.observe_sample(sample(sequence, tick, forward=float(command.movement.forward),
                strafe=float(command.movement.strafe), jump=command.movement.jump,
                sneak=command.movement.sneak, sprint=command.movement.sprint))
            self.current = replace(self.anchor(proof.trajectory[index + 1], index + 2),
                confirmed_control_sequence=sequence, confirmed_control_tick_range=(tick, tick))
            if stop_airborne and not self.current.physics_state.on_ground:
                self.executor.decide(self.frame(self.current), state_anchor=self.current, input_ledger=self.ledger)
                return
        return self.executor.decide(self.frame(self.current), state_anchor=self.current, input_ledger=self.ledger)


    def test_route_progress_prepare_is_pure_and_commit_is_bound_to_one_epoch(self):
        tracker = self.control.tracker
        before = tracker.identity
        self.assertTrue(
            callable(getattr(tracker, "prepare_progress", None)),
            "tracker progress has no pure prepare boundary",
        )

        plan = tracker.prepare_progress(
            1,
            None,
            observation_sequence_id=self.current.observation_sequence_id,
        )

        self.assertEqual(tracker.identity, before)
        self.assertEqual(plan.tracker_identity, before)
        self.assertEqual(plan.action_index, 1)
        self.assertEqual(
            plan.observation_sequence_id,
            self.current.observation_sequence_id,
        )
        committed = tracker.commit_progress(plan)
        self.assertEqual(committed.identity.action_index, 1)
        rejected = tracker.commit_progress(plan)
        self.assertIs(rejected.disposition, ActiveRouteValidationDisposition.STOP)
        self.assertEqual(tracker.identity.action_index, 1)


    def test_ordinary_advance_uses_the_shared_action_completion(self):
        original = self.executor.prepare_action_completion
        prepared = []

        def prepare(*args, **kwargs):
            plan = original(*args, **kwargs)
            prepared.append(plan)
            return plan

        with patch.object(
                self.executor, "prepare_action_completion",
                side_effect=prepare), patch(
                    "mc2p.motion_nav.actions.registry.ACTION_REGISTRY",
                    self.damage_registry()):
            self.observe_first()

        self.assertEqual(len(prepared), 1)
        self.assertEqual(prepared[0].action_index, 0)
        self.assertEqual(self.executor.action_index, 1)
        self.assertEqual(self.executor.completed_movement_damage_points, 7.0)
        self.assertEqual(self.executor._committed_damage_actions, {0})

    def test_action_completion_does_not_repeat_booked_damage(self):
        with patch(
                "mc2p.motion_nav.actions.registry.ACTION_REGISTRY",
                self.damage_registry()):
            self.executor._commit_action_damage_if_started(
                self.route.action_route.actions[0],
                self.frame(self.current),
                force=True,
            )
            self.observe_first()

        self.assertEqual(self.executor.completed_movement_damage_points, 7.0)
        self.assertEqual(self.executor._committed_damage_actions, {0})


    def test_ground_path_keeps_fixed_controller(self):
        walk = WalkSegment(FixedRoute("ordinary", (RoutePoint(.5, 1., .5), RoutePoint(.5, 1., 2.5))),
                           (SurfaceNodeId(0, 0, 1, 0), SurfaceNodeId(0, 2, 1, 0)), ())
        executor = ActionRouteExecutor(ground_profile(), ActionProfiles({'jump_up': jump_profile()}))
        executor.start(ActionRoute("ordinary", (walk,)), self.frame(self.current))
        self.assertIsInstance(executor._controller, FixedRouteController)
        self.assertFalse(executor.has_verified_motion(0))


class LedgerResponsibilityChecks(unittest.TestCase):
    def test_full_ledger_rejects_new_submission_without_losing_superseded_record(self):
        ledger = InputApplicationLedger(max_records=2)
        session = WorldSessionId("d102-ledger-responsibility")
        for sequence in (11, 20):
            ledger.submit(session, ActionSnapshotV1("episode", sequence, 1, 1_000_000),
                          requested_first_tick=11)
        ledger.observe_sample(sample(20, 11, forward=0., sample_state="neutral"))
        superseded = ledger.record(11)
        self.assertIs(superseded.status, InputApplicationStatus.SUPERSEDED)
        ledger.submit(session, ActionSnapshotV1("episode", 21, 1, 1_000_000),
                      requested_first_tick=12)
        self.assertIsNone(ledger.record(20))
        before = ledger.snapshot()
        with self.assertRaises(InputLedgerCapacityExceeded):
            ledger.submit(session, ActionSnapshotV1("episode", 22, 1, 1_000_000),
                          requested_first_tick=12)
        self.assertEqual(ledger.snapshot(), before)
        self.assertIs(ledger.record(11), superseded)
        self.assertIsNone(ledger.record(22))

    def test_partial_late_application_retains_responsibility_until_actual_expiry(self):
        ledger = InputApplicationLedger(max_records=1)
        session = WorldSessionId("d102-ledger-responsibility")
        ledger.submit(session, ActionSnapshotV1("episode", 11, 1, 1_000_000,
                                               movement=MovementV1(forward=1), valid_for_ticks=2),
                      requested_first_tick=11)
        partial = ledger.observe_sample(sample(11, 13))
        self.assertIs(partial.status, InputApplicationStatus.APPLIED_OUTSIDE_WINDOW)
        with self.assertRaises(InputLedgerCapacityExceeded):
            ledger.submit(session, ActionSnapshotV1("episode", 12, 1, 1_000_000),
                          requested_first_tick=14)
        finished = ledger.observe_sample(sample(11, 14, forward=0., sample_state="expired"))
        self.assertIs(finished.status, InputApplicationStatus.EXPIRED)
        ledger.submit(session, ActionSnapshotV1("episode", 12, 1, 1_000_000),
                      requested_first_tick=15)
        self.assertEqual(tuple(r.control_sequence for r in ledger.snapshot()), (12,))


if __name__ == "__main__":
    unittest.main()
