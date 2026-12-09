"""Only failures backed by the named strict edge may exclude it."""

from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from mc2p.contracts import observation_v3
from mc2p.motion_nav import motion_coordination
from mc2p.motion_nav.action_route import JumpUpSegment
from mc2p.motion_nav.action_route_executor import ActionRouteState
from mc2p.motion_nav.exploration_route import StrictAdviceLeg
from mc2p.motion_nav.geometry import QueryStatus
from mc2p.motion_nav.goal_planning_policy import GoalPlanningPolicy
from mc2p.motion_nav.known_map_planner import _SurfaceExpander
from mc2p.motion_nav.motion_coordination import MotionTerminalFailure, MotionTerminalFailureKind
from mc2p.motion_nav.motion_risk import TaskDamageBudget
from mc2p.motion_nav.motion_solver import SolveResult, SolveStatus
from mc2p.motion_nav.navigation_session import NavigationSession, NavigationSessionProfiles
from mc2p.motion_nav.online_motion import InputApplicationLedger
from mc2p.motion_nav.physics_adapter import PhysicsWorldView
from mc2p.motion_nav.physics_types import JAVA_1_21_RULESET
from mc2p.motion_nav.runtime_adapter import NavigationFrame
from mc2p.motion_nav.support_surfaces import SurfaceNodeId
from mc2p.skills.exploration_decisions import ExplorationDecisions
from scripts.exploration_gauge import load_scene
from tests.motion_nav.exploration_fixtures import Fixture, STONE
from tests.motion_nav import test_route_advice_proof as route_fixtures
from tests.motion_nav.test_exploration_search_client import FakeWorker, WorldFixture, result_for, task_for
from tests.motion_nav.test_navigation_session import _ground_anchor, _source
from tests.sim.backend import Scene
from tests.sim.explore_runner import run_exploration
from tests.sim.native_vision import NativeVisionBackend
from tests.sim.runner import _goal


POINTS = ((.5, 1., .5), (.5, 1., 3.5), (.5, 2., 4.5))
TAKEOFF, LANDING = POINTS[1:]
READ_CELL = (0, 1, 4)
UNKNOWN_CELL = (0, 3, 6)


class FailureAttributionTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.profiles = NavigationSessionProfiles.load(Path('config/motion-navigation'))
        profile, = cls.profiles.action_profiles.profiles_for('jump_up')
        cls.leg = StrictAdviceLeg(1, 'jump_up', profile.profile_id,
                                  SurfaceNodeId(0, 3, 1, 0), SurfaceNodeId(0, 4, 2, 0))

    def setUp(self):
        self.fixture = Fixture((x, z) for x in range(-2, 3) for z in range(-2, 8))
        self.fixture.blocks({READ_CELL: STONE})
        self.session = NavigationSession('t336-attribution', self.profiles, clock_ns=lambda: 20)
        self.addCleanup(self.session.close)
        self.session.bind_source(_source())
        self.session.start_goal('goal', 1, _goal(LANDING), self.frame(),
                                planning_policy=GoalPlanningPolicy.FOLLOW_ROUTE_ADVICE)
        self.worker = FakeWorker()
        self.decisions = ExplorationDecisions(goal=_goal(LANDING), profiles=self.profiles,
                                              search_worker=self.worker)
        self.addCleanup(self.decisions.close)

    def frame(self, position=POINTS[0]):
        return NavigationFrame(self.fixture.session, self.fixture.body(*position),
                               self.fixture.world.view(), 'test')

    def offer(self, version):
        self.assertTrue(self.session.update_route_advice('goal', 1, route_version=version,
            points=POINTS, reaches_destination=True, strict_legs=(self.leg,)))

    def advance(self, frame):
        self.session.propose(frame, _ground_anchor(frame), 2_000_000_000,
                             input_ledger=InputApplicationLedger())
        progress = self.session.route_advice_progress
        self.decisions._observe_navigation(progress, frame, frame.body.movement_tick_id)
        return progress

    def prove(self, ground, frame):
        return ground.prove_mixed_route_advice(frame, profiles=self.profiles,
            damage_budget=TaskDamageBudget(), state_anchor=None)

    def test_stale_height_keeps_the_downstream_jump_available(self):
        self.fixture.blocks({(0, 1, 0): STONE})
        frame = self.frame((.5, 2., .5))
        self.offer(1)
        proof = self.prove(self.session._ground_navigation, frame)
        self.assertIs(proof.status, QueryStatus.BLOCKED)
        self.assertFalse(proof.path)
        self.assertIsNone(proof.failed_leg)
        progress = self.advance(frame)
        self.assertEqual(progress.reason, 'route_advice_not_attachable')
        self.assertIsNone(progress.failed_leg)
        self.assertFalse(self.decisions._excluded)

    def test_blocked_walk_before_jump_keeps_the_jump_available(self):
        self.fixture.blocks({(0, 1, 1): STONE, (0, 2, 1): STONE})
        frame = self.frame()
        self.offer(1)
        proof = self.prove(self.session._ground_navigation, frame)
        self.assertIs(proof.status, QueryStatus.BLOCKED)
        self.assertIsNone(proof.failed_leg)
        self.assertIsNone(self.advance(frame).failed_leg)
        self.assertFalse(self.decisions._excluded)

    def test_strict_edge_rebuild_failure_names_that_edge(self):
        self.fixture.blocks({(0, 2, 4): STONE})
        self.offer(1)
        proof = self.prove(self.session._ground_navigation, self.frame())
        self.assertIs(proof.status, QueryStatus.BLOCKED)
        self.assertEqual(proof.failed_leg, self.leg)

    def test_landing_tail_reports_its_strict_leg_and_real_unknown_cell(self):
        fixture, frame, profiles, ground, leg = route_fixtures.RouteAdviceProofTests().long_jump_advice()
        cell = (0, 0, 15)
        fixture.unknown(cell)
        frame = replace(frame, world=fixture.world.view())
        proof = ground.prove_mixed_route_advice(frame, profiles=profiles,
            damage_budget=TaskDamageBudget(), state_anchor=None)
        self.assertIs(proof.status, QueryStatus.NEEDS_INFORMATION)
        self.assertEqual(proof.failed_leg, leg)
        self.assertIn(cell, proof.missing_cells)
        self.assertFalse(proof.strict_legs)

    def test_rebuilt_jump_with_incompatible_prefix_is_not_attributed_to_the_jump(self):
        self.offer(1)
        frame = self.frame()
        original = _SurfaceExpander.rebuild_advice_edge

        def rebuild(expander, leg, start_point, end_point):
            start, end, edge, missing = original(expander, leg, start_point, end_point)
            self.assertIsNotNone(edge)
            # Model a strict builder resolving a different attachment point
            # while still proving its own edge successfully.
            shifted = replace(start.surface, position=(.51, *start.position[1:]))
            return replace(start, surface=shifted), end, edge, missing

        with patch.object(_SurfaceExpander, 'rebuild_advice_edge', rebuild):
            proof = self.prove(self.session._ground_navigation, frame)
        self.assertIs(proof.status, QueryStatus.BLOCKED)
        self.assertIsNone(proof.failed_leg)

    def test_feedback_only_names_a_leg_for_missing_world_or_static_no_solution(self):
        self.offer(1)
        frame = self.frame()
        self.assertEqual(self.advance(frame).accepted_version, 1)
        incumbent = self.session._supervisor.incumbent_route
        self.assertIsNotNone(incumbent)
        self.fixture.unknown(UNKNOWN_CELL)
        frame = self.frame()
        for kind, missing, reason in (
            (None, (), 'route_advice_not_attachable'),
            (MotionTerminalFailureKind.NEEDS_STATE, (), 'route_advice_not_attachable'),
            (MotionTerminalFailureKind.BASIS_CHANGED, (), 'route_advice_not_attachable'),
            (MotionTerminalFailureKind.NO_SOLUTION, (), 'route_advice_blocked'),
            (MotionTerminalFailureKind.NEEDS_WORLD, (UNKNOWN_CELL,), 'ground_segment_requires_information'),
        ):
            with self.subTest(kind=kind):
                self.decisions._excluded.clear()
                failure = (None if kind is None else
                           MotionTerminalFailure(kind, 1, missing, (READ_CELL,)))
                decision = SimpleNamespace(action_index=1, state=ActionRouteState.NEEDS_REPLAN,
                                           missing_cells=missing)
                with patch.object(incumbent.coordinator, '_terminal_failure', failure):
                    self.session._return_failed_advice(incumbent, decision, frame, retire=False)
                progress = self.session.route_advice_progress
                self.assertEqual(progress.reason, reason)
                self.assertEqual(progress.missing_cells, missing)
                self.decisions._observe_navigation(progress, frame, frame.body.movement_tick_id)
                if missing or kind is MotionTerminalFailureKind.NO_SOLUTION:
                    self.assertEqual(progress.failed_leg.identity, self.leg.identity)
                    self.assertTrue(self.decisions._excluded)
                    if not missing:
                        self.assertIn(READ_CELL, progress.failed_leg.read_cells)
                else:
                    self.assertIsNone(progress.failed_leg)
                    self.assertFalse(self.decisions._excluded)

    def assert_sync_failure(self, yaw, expected_kind, *, excludes):
        leg = replace(self.leg, leg_index=0)
        self.session.update_route_advice('goal', 1, route_version=1,
            points=(TAKEOFF, LANDING), reaches_destination=True, strict_legs=(leg,))
        frame = self.frame(TAKEOFF)
        frame = replace(frame, body=replace(frame.body, yaw_radians=yaw))
        anchor = _ground_anchor(frame)
        ledger = InputApplicationLedger()
        self.session._advance_route_advice(frame, anchor, ledger)
        incumbent = self.session._supervisor.incumbent_route
        owner = incumbent.coordinator
        failure = SolveResult(SolveStatus.NO_SOLUTION_WITHIN_SEARCH, read_cells=(READ_CELL,))
        with patch.object(motion_coordination, 'solve_air_transition', return_value=failure):
            decision = owner.decide(frame, anchor, ledger, PhysicsWorldView(frame.world, JAVA_1_21_RULESET),
                                    changed_cells=(), current_scope=owner.computation_scope)
        self.assertIs(owner.terminal_failure.kind, expected_kind)
        self.session._return_failed_advice(incumbent, decision, frame, retire=False)
        progress = self.session.route_advice_progress
        self.decisions._observe_navigation(progress, frame, frame.body.movement_tick_id)
        if excludes:
            self.assertEqual(progress.failed_leg.identity, leg.identity)
            self.assertTrue(self.decisions._excluded)
        else:
            self.assertIsNone(progress.failed_leg)
            self.assertFalse(self.decisions._excluded)

    def test_sync_no_solution_at_legal_entry_excludes_the_jump(self):
        self.assert_sync_failure(0., MotionTerminalFailureKind.NO_SOLUTION, excludes=True)

    def test_sync_no_solution_at_misaligned_entry_keeps_the_jump_available(self):
        self.assert_sync_failure(1.57, MotionTerminalFailureKind.NEEDS_STATE, excludes=False)

    def test_version_only_rejections_share_one_search_until_the_body_moves(self):
        # Search returns the same geometry under a fresh version after rejection.
        search_fixture = WorldFixture()
        frame = self.frame((.5, 2., .5))
        task = replace(task_for(search_fixture), body=frame.body)
        client = self.decisions._search
        client.bind(search_fixture.world(), task)

        def deliver():
            self.worker.deliver(result_for(self.worker.submitted[-1], search_fixture, known=True, prefix=3))
            client.observe(search_fixture.world(), replace(task, body=frame.body))

        deliver()
        self.fixture.blocks({(0, 1, 0): STONE})
        for version in range(1, 6):
            frame = self.frame((.5, 2., .5))
            self.offer(version)
            progress = self.advance(frame)
            self.assertEqual(progress.reason, 'route_advice_not_attachable')
            self.assertIsNone(progress.failed_leg)
            client.observe(search_fixture.world(), replace(task, body=frame.body))
            if self.worker.active is not None:
                deliver()
        self.assertEqual(len(self.worker.submitted), 2)
        moved = self.frame((.5, 1., 2.5))
        self.assertEqual(self.advance(moved).accepted_version, 5)
        jump, = (action for action in self.session.active_route.action_route.actions
                 if isinstance(action, JumpUpSegment))
        self.assertEqual((jump.edge.start, jump.edge.end), ((0, 1, 3), (0, 2, 4)))
        self.assertFalse(self.decisions._excluded)


class JumpLeaseRecoveryTests(unittest.TestCase):
    def test_lease_exhaustion_reanchors_and_executes_the_same_jump(self):
        start, goal = (.5, 64., .5), (.5, 65., 7.5)
        takeoff, landing = (0, 64, 3), (0, 65, 4)
        solids = {(x, 63, z): 'minecraft:stone' for x in (-1, 0, 1) for z in range(-2, 10)}
        solids.update({(x, 64, z): 'minecraft:stone' for x in (-1, 0, 1) for z in range(4, 10)})
        scene = Scene(solids, ((-3, 3), (55, 70), (-4, 11)))
        injected = False
        failures, takeoffs, applied = [], [], []
        decisions = None
        first_failed_route = None

        class TimedVisionBackend(NativeVisionBackend):
            def __init__(self, *args, **kwargs):
                super().__init__(*args, action_timing_v3=True, **kwargs)

        def capture(tick, explorer, runtime, session, backend):
            nonlocal injected, decisions, first_failed_route
            decisions = explorer._decisions
            if not injected and 1.1 <= backend.state.position[2] <= 1.6:
                injected = True
                backend.perturbations.rejected_ticks = frozenset({backend.movement_tick + 1})
            owner = session._coordinator
            state = backend.state
            if owner is not None and owner.terminal_failure is not None and not failures:
                check = owner._sync_takeoff_last_check
                action = owner.route.action_route.actions[check.action_index]
                self.assertIsInstance(action, JumpUpSegment)
                self.assertEqual((action.edge.start, action.edge.end), (takeoff, landing))
                first_failed_route = owner.route.route_id
                failures.append((owner.terminal_failure.kind, check.solve_result.status,
                                 state, session.route_advice_progress))
            if backend.sample_states:
                if (applied and applied[-1][1].on_ground and not state.on_ground
                        and backend.applied[-1].jump):
                    action = owner.route.action_route.actions[owner.executor.action_index]
                    takeoffs.append((owner.route.route_id, action))
                applied.append((backend.sample_states[-1], state))

        with patch.object(observation_v3, 'SIM_FULL_VIEW_AIR', True):
            outcome = run_exploration(scene, start, goal, max_ticks=100, frame_hook=capture,
                                      backend_factory=TimedVisionBackend)

        self.assertTrue(injected)
        self.assertEqual([sample for sample, _ in applied].count('lease_exhausted'), 1)
        (kind, status, body, progress), = failures
        self.assertIs(status, SolveStatus.NO_SOLUTION_WITHIN_SEARCH)
        self.assertIs(kind, MotionTerminalFailureKind.BASIS_CHANGED)
        self.assertTrue(body.on_ground)
        self.assertGreater(takeoff[2] + .5 - body.position[2], 2.)
        self.assertLessEqual(takeoff[2] + .5 - body.position[2], 3.)
        self.assertEqual(progress.reason, 'route_advice_not_attachable')
        self.assertIsNone(progress.failed_leg)
        self.assertTrue(any(state.on_ground and abs(state.position[2] - 1.36) <= .03
                            and state.velocity_blocks_per_tick[2] == 0. for _, state in applied))
        self.assertEqual(decisions.exclusion_events, [])
        self.assertFalse(decisions._excluded)
        self.assertEqual(outcome.result, 'arrived', outcome.reason)
        (route_id, action), = takeoffs
        self.assertNotEqual(route_id, first_failed_route)
        self.assertIsInstance(action, JumpUpSegment)
        self.assertEqual((action.edge.start, action.edge.end), (takeoff, landing))
        self.assertTrue(any(state.on_ground and state.position[1] == 65.
                            and int(state.position[2]) == landing[2] for _, state in applied))


class RidgeExclusionTests(unittest.TestCase):
    def test_native_vision_ridge_reaches_goal_without_excluding_legal_actions(self):
        scene, start, goal, yaw, *_ = load_scene('d169-ridge-over-start-goal')
        decisions = None

        def capture(tick, explorer, runtime, session, backend):
            nonlocal decisions
            decisions = explorer._decisions

        with patch.object(observation_v3, 'SIM_FULL_VIEW_AIR', True):
            result = run_exploration(scene, start, goal, yaw_degrees=yaw, max_ticks=300,
                                     add_floor=False, frame_hook=capture)
        self.assertEqual(result.result, 'arrived', result)
        self.assertEqual(decisions.exclusion_events, [])
