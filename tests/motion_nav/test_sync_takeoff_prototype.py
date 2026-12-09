"""Closed-loop takeoff prototype: current-state proofs and safe approach stops."""
from dataclasses import replace
from pathlib import Path
from unittest.mock import patch
import unittest

from mc2p.contracts.action_v1 import MovementV1
from mc2p.motion_nav.action_route import WalkSegment
from mc2p.motion_nav.action_route_executor import ActionRouteExecutor, ActionRouteState
from mc2p.motion_nav.actions.profiles import ActionProfiles
from mc2p.motion_nav.async_work import AsyncComputationScope
from mc2p.motion_nav.fixed_route import FixedRoute, FixedRouteController, FixedRouteState, RoutePoint
from mc2p.motion_nav.ground_motion import PlanarBodyState
from mc2p.motion_nav.motion_coordination import MotionRouteCoordinator
from mc2p.motion_nav.motion_solver import load_air_transition_solver_policies, SolveResult, SolveStatus
from mc2p.motion_nav.online_motion import InputApplicationLedger, CandidateExecutionWindow
from mc2p.motion_nav.retry_ledger import RetryLedger
from tests.motion_nav import test_air_transition_solver as air
from tests.motion_nav import test_b10_motion_candidate as candidates
from tests.motion_nav.test_fixed_route_walk import FlatFixture, profile
from tests.motion_nav.test_r27_async_admission import DeferredMotionWorker


class SyncTakeoffTests(unittest.TestCase):
    def owner(self, *, speed=1.5, with_walk=False, worker_factory=DeferredMotionWorker):
        anchor, world, _ = air.fixture('jump_up', speed=speed)
        route = air.AirTransitionSolverTests().active_route('jump_up')
        action = route.action_route.actions[0]
        route = replace(route, action_route=replace(route.action_route,
            actions=(replace(action, edge=replace(action.edge,
                profile_id=candidates.jump_profile().profile_id)),)))
        if with_walk:
            x, y, z = anchor.physics_state.position
            walk = WalkSegment(FixedRoute('approach', (
                RoutePoint(x, y, z - 2), RoutePoint(x, y, z))), (route.corridor.node_ids[0],), ())
            route = replace(route, action_route=replace(route.action_route,
                actions=(walk, *route.action_route.actions)))
        worker = worker_factory()
        executor = ActionRouteExecutor(candidates.ground_profile(), ActionProfiles({
            'jump_up': candidates.jump_profile(), 'step': candidates.step_profile()}))
        retries = RetryLedger(route.goal_id)
        owner = MotionRouteCoordinator(route, executor, worker, retry_ledger=retries,
            computation_scope=AsyncComputationScope(route.world_session, retries.task_id, 1),
            air_transition_policies=load_air_transition_solver_policies(Path(
                'config/motion-navigation/verified-height-transitions-v1.json')))
        frame = candidates.VerifiedMotionRouteIntegrationTests.frame(world._world, anchor.physics_state, 1)
        owner.start(frame)
        self.addCleanup(owner.result_inbox.close)
        return owner, frame, anchor, world, InputApplicationLedger(), worker

    def decide(self, state):
        owner, frame, anchor, world, ledger, _ = state
        return owner.decide(frame, anchor, ledger, world, changed_cells=(), current_scope=owner.computation_scope)

    def test_success_starts_program_in_same_decision_and_preserves_exact_window(self):
        state = self.owner(with_walk=True)
        decision = self.decide(state)
        owner, _, anchor, _, _, worker = state
        self.assertEqual(owner.executor.action_index, 1)
        self.assertTrue(decision.movement.jump)
        self.assertEqual(decision.verified_command_index, 0)
        self.assertEqual((decision.expected_movement_tick, decision.latest_movement_tick), (11, 11))
        self.assertEqual(owner.executor._verified_motion[1].proof.execution_window, CandidateExecutionWindow(11, 11))
        self.assertTrue(owner.preserves_sync_program_window(decision))
        self.assertEqual(worker.jobs, [])

    def test_pre_jump_ground_input_is_executed_by_program(self):
        state = self.owner(with_walk=True)
        owner = state[0]
        # Retain the ranked pre=1 template while forcing the pre=0 rollouts
        # to fail trajectory validation, so this test exercises a real proof.
        import mc2p.motion_nav.motion_solver as solver
        original = solver._ranked_air_rollouts
        def only_pre_one(anchor, world, request, **kwargs):
            request = replace(request, policy=replace(request.policy,
                templates=tuple(t for t in request.policy.templates if t.pre_action_forward_ticks == 1)))
            yield from original(anchor, world, request, **kwargs)
        with patch.object(solver, '_ranked_air_rollouts', side_effect=only_pre_one):
            decision = self.decide(state)
        self.assertEqual(owner.executor.action_index, 1)
        self.assertEqual(decision.verified_command_index, 0)
        self.assertFalse(decision.movement.jump)
        self.assertGreater(decision.movement.forward, 0)
        proof = owner.executor._verified_motion[1].proof
        self.assertEqual(decision.movement, proof.commands[0].movement)
        _, _, anchor, world, ledger, _ = state
        owner.executor.register_verified_submission(0, control_sequence=20,
            requested_movement_tick=11, requested_latest_movement_tick=11)
        candidates.VerifiedMotionExecutorTests.applied(ledger, anchor, 20, 11, decision.movement,
            requested_tick=11, requested_latest_tick=11)
        anchor = replace(anchor, movement_tick_id=11,
            observation_sequence_id=anchor.observation_sequence_id + 1,
            physics_state=proof.trajectory[1])
        frame = candidates.VerifiedMotionRouteIntegrationTests.frame(world._world, anchor.physics_state, 2)
        second = owner.decide(frame, anchor, ledger, world, changed_cells=(),
                              current_scope=owner.computation_scope)
        self.assertEqual(second.verified_command_index, 1)
        self.assertTrue(second.movement.jump)
        self.assertEqual(second.movement, proof.commands[1].movement)
        self.assertEqual(len(owner.sync_takeoff_checks), 1)

    def test_rejected_check_never_submits_worker_or_handoff(self):
        state = self.owner(with_walk=True)
        owner = state[0]
        with patch('mc2p.motion_nav.motion_coordination.solve_air_transition',
                return_value=SolveResult(SolveStatus.NO_SOLUTION_WITHIN_SEARCH, reasons=('test_reject',))), patch.object(
                    owner.executor, 'prepare_ground_handoff') as handoff:
            decision = self.decide(state)
        self.assertFalse(decision.movement.jump)
        self.assertEqual(state[-1].jobs, [])
        handoff.assert_not_called()
        self.assertEqual(owner.sync_takeoff_checks[-1]['reason'], 'test_reject')

    def test_latched_stop_exits_after_current_no_solution(self):
        state = self.owner(speed=0., with_walk=True)
        owner, frame, anchor, world, ledger, worker = state
        controller = owner.executor._controller
        original = controller._evaluate_candidate
        def blocked_forward(*args, **kwargs):
            candidate = original(*args, **kwargs)
            return replace(candidate, blocked=True) if candidate.movement != MovementV1() else candidate
        with patch('mc2p.motion_nav.motion_coordination.solve_air_transition',
                return_value=SolveResult(SolveStatus.NO_SOLUTION_WITHIN_SEARCH)), patch.object(
                    controller, '_evaluate_candidate', side_effect=blocked_forward):
            stopped = self.decide(state)
        self.assertEqual(stopped.movement, MovementV1())
        self.assertEqual(stopped.reason_code, 'sync_takeoff_no_safe_approach')
        self.assertTrue(controller._sync_takeoff_stopped)
        self.assertIs(stopped.state, ActionRouteState.CANCELLING)
        self.assertIsNotNone(owner._terminal_failure)
        anchor = replace(anchor, movement_tick_id=11, observation_sequence_id=anchor.observation_sequence_id + 1,
                         physics_state=replace(anchor.physics_state, movement_tick_id=11))
        frame = candidates.VerifiedMotionRouteIntegrationTests.frame(world._world, anchor.physics_state, 2)
        decision = owner.decide(frame, anchor, ledger, world, changed_cells=(), current_scope=owner.computation_scope)
        self.assertFalse(decision.movement.jump)
        self.assertIs(decision.state, ActionRouteState.NEEDS_REPLAN)
        self.assertEqual(worker.jobs, [])

    def test_live_approach_can_start_after_prior_rejection(self):
        state = self.owner(with_walk=True)
        owner, frame, anchor, world, ledger, worker = state
        with patch('mc2p.motion_nav.motion_coordination.solve_air_transition',
                return_value=SolveResult(SolveStatus.NO_SOLUTION_WITHIN_SEARCH)):
            first = self.decide(state)
        self.assertIs(first.state, ActionRouteState.RUNNING)
        self.assertFalse(owner.executor._cancel_requested)
        anchor = replace(anchor, movement_tick_id=11,
            observation_sequence_id=anchor.observation_sequence_id + 1,
            physics_state=replace(anchor.physics_state, movement_tick_id=11))
        frame = candidates.VerifiedMotionRouteIntegrationTests.frame(world._world, anchor.physics_state, 2)
        decision = owner.decide(frame, anchor, ledger, world, changed_cells=(),
                                current_scope=owner.computation_scope)
        self.assertTrue(decision.movement.jump)
        self.assertEqual(decision.expected_movement_tick, 12)
        self.assertEqual(worker.jobs, [])

    def test_unconfirmed_tick_does_not_install_a_stale_successor(self):
        state = self.owner(with_walk=True)
        owner, frame, anchor, world, ledger, _ = state
        with patch('mc2p.motion_nav.motion_coordination.solve_air_transition',
                   side_effect=AssertionError('unconfirmed control cannot start a program')):
            decision = owner.decide(frame, anchor, ledger, world, changed_cells=(),
                current_scope=owner.computation_scope, input_confirmed=False)
        self.assertIs(owner.executor.state, ActionRouteState.INPUT_LOST)
        self.assertFalse(owner.executor.has_verified_motion(1))
        self.assertEqual(list(owner.sync_takeoff_checks), [])
        # Existing input-loss handling requires a fresh route start. It must
        # use the new anchor rather than retain the unconfirmed tick's proof.
        anchor = replace(anchor, movement_tick_id=11,
            observation_sequence_id=anchor.observation_sequence_id + 1,
            physics_state=replace(anchor.physics_state, movement_tick_id=11))
        frame = candidates.VerifiedMotionRouteIntegrationTests.frame(world._world, anchor.physics_state, 2)
        owner.start(frame)
        decision = owner.decide(frame, anchor, ledger, world, changed_cells=(),
            current_scope=owner.computation_scope)
        self.assertTrue(decision.movement.jump)
        self.assertEqual((decision.expected_movement_tick, decision.latest_movement_tick), (12, 12))

    def test_no_safe_forward_candidate_stops_and_does_not_probe_again(self):
        fixture, motion = FlatFixture(), profile()
        body = PlanarBodyState(.5, .5, 0., 0., 0.)
        controller = FixedRouteController(motion)
        route = FixedRoute('stop', (RoutePoint(.5, 1., .5), RoutePoint(.5, 1., 2.5)))
        controller.start(route, fixture.frame(0, body))
        controller.set_sync_takeoff_approach((.5, 3.5), (0, 1))
        original = controller._evaluate_candidate
        def blocked_forward(*args, **kwargs):
            candidate = original(*args, **kwargs)
            return replace(candidate, blocked=True) if candidate.movement != MovementV1() else candidate
        with patch.object(controller, '_evaluate_candidate', side_effect=blocked_forward):
            first = controller.decide(fixture.frame(1, body))
        self.assertEqual(first.movement, MovementV1())
        self.assertEqual(first.reason, 'sync_takeoff_no_safe_approach')
        with patch.object(controller, '_ranked_tracking_candidates', side_effect=AssertionError('repeated approach')):
            second = controller.decide(fixture.frame(2, body))
        self.assertEqual(second.movement, MovementV1())
        self.assertEqual(second.reason, 'sync_takeoff_no_safe_approach')
        controller.state = FixedRouteState.CANCELLED
        controller.start(route, fixture.frame(3, body))
        self.assertIsNone(controller._sync_takeoff_target)
        self.assertFalse(controller._sync_takeoff_stopped)


if __name__ == '__main__':
    unittest.main()
