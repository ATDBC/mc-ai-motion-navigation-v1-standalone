"""Same-task recovery keeps its owner until a selected successor takes over."""
from __future__ import annotations

from dataclasses import replace
import unittest
from unittest.mock import patch

from mc2p.contracts.action_v1 import MovementV1
from mc2p.contracts.common import ContractViolation
from mc2p.motion_nav.action_route_executor import ActionRouteState
from mc2p.motion_nav.bridge_planner import BridgeInteractionPlan
from mc2p.motion_nav.body_control import HandoffDisposition, HandoffEvidence, StopCause
from mc2p.motion_nav.async_work import ComputationInvalidationCause
from mc2p.motion_nav.navigation_handoff import HandoffDestination, NavigationHandoffCoordinator
from mc2p.motion_nav.motion_coordination import MotionRouteCoordinator
from mc2p.motion_nav.navigation_session import NavigationSession, NavigationSessionState
from mc2p.motion_nav.online_motion import InputApplicationLedger
from mc2p.motion_nav.planning_coordinator import PlanningUpdate, PlanningUpdateKind
from mc2p.motion_nav.retry_ledger import (
    RecoveryFinishEvidence, RecoveryFinishKind, RecoveryIdentity,
    RetryCause, RetryLedger, TaskDemandState,
)
from mc2p.motion_nav.route_validation import (
    ActiveRouteValidationDisposition, ActiveRouteValidationReason,
)
from mc2p.motion_nav.route_risk import (
    RouteRiskDisposition, RouteRiskHook, RouteRiskVerdict, complete_route_geometry,
)
from mc2p.motion_nav.world_model import BlockGeometry, ObservationStamp
from mc2p.motion_nav.world_interaction import InteractionKind, RequiredInteraction
from tests.motion_nav.test_b07_step_route import frame
from tests.motion_nav.test_navigation_session import (
    _InlinePlanner, _RepeatingRecoveryExecutor,
    _goal, _ground_anchor, _known_world, _nodes, _replace_route_executor, _source,
)
from tests.motion_nav import test_navigation_session as session_fixtures
from tests.observation_v3_fixtures import valid_snapshot_v3


class MovingHandoffTests(unittest.TestCase):
    def _session(self, *, repeat_recovery=True):
        world = _known_world({
            (x, 0, z): BlockGeometry.full_cube("minecraft:stone")
            for x in range(-2, 10) for z in range(-2, 3)
        })
        start, goal = _nodes(world, (0, 8))
        planner = _InlinePlanner()
        session = NavigationSession("moving-recovery", session_fixtures.NavigationSessionTests().profiles(),
            planner_worker=planner, clock_ns=lambda: 1_000_000_000)
        self.addCleanup(session.close_resources_only)
        session.bind_source(_source())
        initial = frame(world, 0, start.position)
        ledger = InputApplicationLedger()
        session.start_goal("task", 1, _goal(goal.position), initial)
        session.propose(initial, _ground_anchor(initial), 2_000_000_000, input_ledger=ledger)
        self.assertIsNotNone(session.active_route)
        if repeat_recovery:
            _replace_route_executor(session, _RepeatingRecoveryExecutor(
                ActionRouteState.NEEDS_REPLAN, "ordinary_ground_speed_outside_model"))
        incumbent = session._supervisor.incumbent_route
        return session, planner, world, ledger, incumbent


    @staticmethod
    def _moving_frame(world, sequence, *, speed=2.):
        current = frame(world, sequence, (.8, 1., .5))
        return replace(current, body=replace(current.body,
            velocity_blocks_per_second=(speed, 0., 0.)))


    def _propose(self, session, world, ledger, sequence, *, speed=2.):
        current = self._moving_frame(world, sequence, speed=speed)
        return session.propose(current, _ground_anchor(current), 2_000_000_000,
                               input_ledger=ledger)


    def test_moving_successor_finishes_recovery_only_when_selected(self):
        session, planner, world, ledger, incumbent = self._session()
        original_request = session._request.request_id
        self._propose(session, world, ledger, 1)
        self.assertNotEqual(session._request.request_id, original_request)
        self.assertIs(session._supervisor.incumbent_route, incumbent)
        identity = session._retry_ledger.active_recovery_id
        self.assertIsNotNone(identity)
        successor = self._propose(session, world, ledger, 2)
        self.assertNotEqual(successor.route_decision.movement, MovementV1())
        self.assertTrue(session._supervisor.has_pending_route)
        self.assertIs(session._supervisor.incumbent_route, incumbent)
        self.assertIsNotNone(session._handoff.stop_request)
        self.assertEqual(session._retry_ledger.active_recovery_id, identity)
        session.register_verified_submission(successor, control_sequence=1,
            actual_movement=successor.route_decision.movement)
        self.assertIsNot(session._supervisor.incumbent_route, incumbent)
        self.assertFalse(session._supervisor.has_pending_route)
        self.assertIsNone(session._handoff.stop_request)
        self.assertIsNone(session._retry_ledger.active_recovery_id)
        self.assertIs(session.report.state, NavigationSessionState.EXECUTING)
        self.assertIs(session._supervisor.last_handoff.disposition, HandoffDisposition.TRANSFERABLE)


    def _successor_with_stopped_incumbent(self):
        session, planner, world, ledger, incumbent = self._session()
        self._propose(session, world, ledger, 1)
        scope = session.current_computation_scope
        stopped = replace(incumbent.tracker.unaffected(),
            disposition=ActiveRouteValidationDisposition.STOP,
            reason=ActiveRouteValidationReason.ROUTE_IDENTITY_CHANGED)
        offer = session._supervisor.offer_route
        def offer_with_coordinator(candidate, *args, **kwargs):
            coordinator = MotionRouteCoordinator(
                candidate.route, candidate.executor, None,
                computation_scope=session.current_computation_scope,
                retry_ledger=session._retry_ledger,
                result_inbox=session._motion_result_inbox,
                clock_ns=session._clock)
            return offer(replace(candidate, coordinator=coordinator), *args, **kwargs)
        with patch.object(incumbent.tracker, "validate", return_value=stopped), \
                patch.object(session._supervisor, "offer_route", side_effect=offer_with_coordinator):
            successor = self._propose(session, world, ledger, 2)
        self.assertIs(session._route_validation.incumbent.disposition,
                      ActiveRouteValidationDisposition.STOP)
        self.assertIs(session._route_validation.pending.disposition,
                      ActiveRouteValidationDisposition.UNAFFECTED)
        self.assertTrue(session._supervisor.has_pending_route)
        self.assertNotEqual(successor.route_decision.movement, MovementV1())
        return session, world, ledger, incumbent, successor, scope


    def test_selected_successor_keeps_scope_when_old_route_stops_same_frame(self):
        session, world, ledger, incumbent, successor, scope = self._successor_with_stopped_incumbent()
        coordinator = session._supervisor.route.coordinator
        self.assertEqual(coordinator.computation_scope, scope)
        self.assertEqual(session.current_computation_scope, scope)
        session.register_verified_submission(successor, control_sequence=1,
            actual_movement=successor.route_decision.movement)
        self.assertIsNot(session._supervisor.incumbent_route, incumbent)
        self.assertIsNone(session._handoff.stop_request)
        self.assertEqual(session.current_computation_scope, coordinator.computation_scope)
        self._propose(session, world, ledger, 3)
        self.assertEqual(session.current_computation_scope, coordinator.computation_scope)


    def test_high_speed_does_not_transfer_until_walk_can_execute(self):
        session, planner, world, ledger, incumbent = self._session(repeat_recovery=False)
        self._propose(session, world, ledger, 1, speed=8.)
        self._propose(session, world, ledger, 2, speed=8.)
        self.assertIs(session._supervisor.incumbent_route, incumbent)
        self.assertIsNotNone(session._retry_ledger.active_recovery_id)
        successor = self._propose(session, world, ledger, 3, speed=2.)
        if successor.route_decision is None or successor.route_decision.movement == MovementV1():
            successor = self._propose(session, world, ledger, 4, speed=2.)
        self.assertIsNotNone(successor.route_decision)
        self.assertNotEqual(successor.route_decision.movement, MovementV1())
        self.assertIs(session._supervisor.incumbent_route, incumbent)
        session.register_verified_submission(successor, control_sequence=1,
            actual_movement=successor.route_decision.movement)
        self.assertIsNot(session._supervisor.incumbent_route, incumbent)


    def test_upward_knockback_flag_is_not_a_landing_anchor(self):
        session, planner, world, ledger, incumbent = self._session()
        original_request = session._request.request_id
        current = self._moving_frame(world, 1, speed=8.)
        current = replace(current, body=replace(current.body,
            velocity_blocks_per_second=(8., 6.432, 0.)))
        session.propose(current, _ground_anchor(current), 2_000_000_000, input_ledger=ledger)
        self.assertEqual(session._request.request_id, original_request)
        self.assertIs(session._supervisor.incumbent_route, incumbent)
        self.assertEqual(planner.jobs, [])
        self._propose(session, world, ledger, 2, speed=2.)
        self.assertNotEqual(session._request.request_id, original_request)



    def test_repeated_old_stop_does_not_retire_late_planning(self):
        session, planner, world, ledger, incumbent = self._session()
        planner.hold_first = True
        self._propose(session, world, ledger, 1)
        scope = session.current_computation_scope
        request = session._request.request_id
        stopped = replace(incumbent.tracker.unaffected(),
            disposition=ActiveRouteValidationDisposition.STOP,
            reason=ActiveRouteValidationReason.ROUTE_IDENTITY_CHANGED)
        with patch.object(incumbent.tracker, "validate", return_value=stopped):
            for sequence in range(2, 10):
                self._propose(session, world, ledger, sequence)
                self.assertEqual(session.current_computation_scope, scope)
                self.assertEqual(session._request.request_id, request)
                self.assertIs(session._supervisor.incumbent_route, incumbent)
                self.assertFalse(session._supervisor.has_pending_route)
        self.assertEqual(session._retry_ledger.total_recovery_starts, 1)
        planner.hold_first = False
        successor = self._propose(session, world, ledger, 10)
        self.assertIsNotNone(successor.route_decision)
        self.assertNotEqual(successor.route_decision.movement, MovementV1())

    def test_goal_revision_during_recovery_plans_while_body_is_moving(self):
        session, planner, world, ledger, incumbent = self._session()
        self._propose(session, world, ledger, 1)
        with patch.object(session, "_stage_goal_revision_for_body_release",
                          side_effect=AssertionError("revision waited for body release")):
            self.assertTrue(session.update_goal("task", 2, _goal((4.5, 1., 1.5))))
        self.assertIsNone(session._pending_goal)
        self.assertEqual(session._request.goal_revision, 2)
        successor = self._propose(session, world, ledger, 2, speed=.2)
        self.assertIsNotNone(successor.route_decision)
        self.assertNotEqual(successor.route_decision.movement, MovementV1())
        self.assertIs(session._supervisor.incumbent_route, incumbent)
        session.register_verified_submission(successor, control_sequence=1,
            actual_movement=successor.route_decision.movement)
        self.assertIsNot(session._supervisor.incumbent_route, incumbent)
        self.assertIsNone(session._handoff.stop_request)
        self.assertIsNone(session._retry_ledger.active_recovery_id)

    def test_late_planning_does_not_block_quiescent_release(self):
        session, planner, world, ledger, incumbent = self._session()
        planner.hold_first = True
        self._propose(session, world, ledger, 1)
        request = session._request.request_id
        scope = session.current_computation_scope
        for sequence in range(2, 7):
            self._propose(session, world, ledger, sequence, speed=0.)
        self.assertIsNone(session._supervisor.incumbent_route)
        self.assertIsNone(session._handoff.stop_request)
        self.assertIsNone(session._retry_ledger.active_recovery_id)
        self.assertEqual(session._request.request_id, request)
        self.assertEqual(session.current_computation_scope, scope)
        self.assertEqual(session._retry_ledger.total_recovery_starts, 1)

    def test_waiting_successor_does_not_keep_quiescent_incumbent(self):
        session, planner, world, ledger, incumbent = self._session()
        self._propose(session, world, ledger, 1)
        self._propose(session, world, ledger, 2)
        pending = session._supervisor.route
        executor = session_fixtures._WaitingRouteExecutor()
        executor.route = pending.route.action_route
        session._supervisor._pending_route = replace(pending, executor=executor, coordinator=None)
        request = session._request.request_id
        self._propose(session, world, ledger, 3, speed=0.)
        self.assertIsNot(session._supervisor.incumbent_route, incumbent)
        self.assertFalse(session._supervisor.has_pending_route)
        self.assertIsNone(session._handoff.stop_request)
        self.assertIsNone(session._retry_ledger.active_recovery_id)
        self.assertNotEqual(session._request.request_id, request)
        self.assertEqual(session._retry_ledger.total_recovery_starts, 1)

    def test_moving_connection_refusal_reanchors_only_after_body_release(self):
        self._connection_refusal_reanchors_after_release(
            (.8, 1.5, .5), (2., -1., 0.))

    def test_grounded_forward_connection_does_not_buy_another_recovery(self):
        session, planner, world, ledger, incumbent = self._session()
        self._propose(session, world, ledger, 1)
        recoveries = session._retry_ledger.total_recovery_starts
        request = session._request.request_id
        current = frame(world, 2, (2.8, 1., .5))
        current = replace(current, body=replace(current.body,
            velocity_blocks_per_second=(2., 0., 0.)))
        successor = session.propose(current, _ground_anchor(current),
            2_000_000_000, input_ledger=ledger)
        self.assertTrue(session._supervisor.has_pending_route)
        self.assertIsNotNone(successor.route_decision)
        self.assertNotEqual(successor.route_decision.movement, MovementV1())
        self.assertEqual(session._request.request_id, request)
        # Successful admission clears the previous local failure chain.
        self.assertEqual(session._planning_coordinator.local_attempt_failures, 0)
        self.assertEqual(session._retry_ledger.total_recovery_starts, recoveries)
        session.register_verified_submission(successor, control_sequence=1,
            actual_movement=successor.route_decision.movement)
        self.assertIsNot(session._supervisor.incumbent_route, incumbent)
        self.assertIsNone(session._handoff.stop_request)

    @patch("mc2p.motion_nav.route_docking.select_connection_fallback_entry", return_value=None)
    def test_grounded_connection_before_prefix_stops_then_replans_once(self, _fallback):
        # T182 now connects this body; keep covering the path used when it cannot.
        session, planner, world, ledger, incumbent = self._session(repeat_recovery=False)
        session.update_goal("task", 2, _goal((7.5, 1., .5)))
        current = frame(world, 1, (-.8, 1., .5))
        current = replace(current, body=replace(current.body,
            velocity_blocks_per_second=(2., 0., 0.)))
        session.propose(current, _ground_anchor(current), 2_000_000_000,
                        input_ledger=ledger)
        self.assertIs(session._handoff.stop_request.destination, HandoffDestination.REPLAN)
        self.assertIs(session._handoff.stop_request.retry_cause, RetryCause.PLANNING)
        self.assertEqual(session._retry_ledger.total_recovery_starts, 1)
        self.assertEqual(session._planning_coordinator.local_attempt_failures, 0)
        self.assertIs(session._supervisor.incumbent_route, incumbent)
        request = session._request.request_id
        planner.hold_first = True
        for sequence in range(2, 7):
            stopped = frame(world, sequence, (-.8, 1., .5))
            session.propose(stopped, _ground_anchor(stopped), 2_000_000_000,
                            input_ledger=ledger)
        self.assertIsNone(session._supervisor.incumbent_route)
        self.assertIsNone(session._handoff.stop_request)
        self.assertNotEqual(session._request.request_id, request)
        self.assertEqual(session._request.start.column_x, -1)
        self.assertEqual(session._planning_coordinator.local_attempt_failures, 1)
        self.assertEqual(session._retry_ledger.total_recovery_starts, 1)
        self.assertFalse(session.report.terminal)

    def _connection_refusal_reanchors_after_release(self, position, velocity):
        session, planner, world, ledger, incumbent = self._session()
        self._propose(session, world, ledger, 1)
        request = session._request.request_id
        current = frame(world, 2, position)
        current = replace(current, body=replace(current.body, is_on_ground=position[1] == 1.,
            velocity_blocks_per_second=velocity))
        session.propose(current, _ground_anchor(current), 2_000_000_000, input_ledger=ledger)
        self.assertIs(session._supervisor.incumbent_route, incumbent)
        self.assertFalse(session.report.terminal)
        self.assertIs(session._handoff.stop_request.destination, HandoffDestination.REPLAN)
        self.assertEqual(session._planning_coordinator.local_attempt_failures, 1)
        for sequence in range(3, 7):
            current = frame(world, sequence, (1.8, 1., .5))
            session.propose(current, _ground_anchor(current), 2_000_000_000, input_ledger=ledger)
            if session._supervisor.incumbent_route is not incumbent:
                break
        self.assertIsNot(session._supervisor.incumbent_route, incumbent)
        self.assertIsNone(session._handoff.stop_request)
        self.assertNotEqual(session._request.request_id, request)
        self.assertEqual(session._request.start.column_x, 1)
        self.assertEqual(session._retry_ledger.total_recovery_starts, 1)
        current = frame(world, sequence + 1, (1.8, 1., .5))
        successor = session.propose(current, _ground_anchor(current), 2_000_000_000, input_ledger=ledger)
        self.assertIsNotNone(successor.route_decision)
        self.assertNotEqual(successor.route_decision.movement, MovementV1())
        self.assertFalse(session.report.terminal)

    def test_connection_refusal_without_recovery_stops_then_replans(self):
        session, planner, world, ledger, incumbent = self._session(repeat_recovery=False)
        session.update_goal("task", 2, _goal((7.5, 1., .5)))
        current = frame(world, 1, (.8, 1.5, .5))
        current = replace(current, body=replace(current.body, is_on_ground=False,
            velocity_blocks_per_second=(2., -1., 0.)))
        session.propose(current, _ground_anchor(current), 2_000_000_000, input_ledger=ledger)
        self.assertIs(session._handoff.stop_request.destination, HandoffDestination.REPLAN)
        self.assertIs(session._handoff.stop_request.retry_cause, RetryCause.PLANNING)
        self.assertEqual(session._retry_ledger.total_recovery_starts, 1)
        self.assertFalse(session.report.terminal)
        planner.hold_first = True
        for sequence in range(2, 7):
            current = frame(world, sequence, (1.8, 1., .5))
            session.propose(current, _ground_anchor(current), 2_000_000_000,
                            input_ledger=ledger)
        self.assertEqual(session._planning_coordinator.local_attempt_failures, 1)
        self.assertEqual(session._retry_ledger.total_recovery_starts, 1)
        self.assertEqual(session._request.start.column_x, 1)
        self.assertFalse(session.report.terminal)

    def test_connection_refusal_exhausted_recovery_budget_enters_fail(self):
        session, planner, world, ledger, incumbent = self._session(
            repeat_recovery=False)
        budget = session._retry_ledger
        for sequence in range(budget.policy.maximum_recoveries):
            identity = RecoveryIdentity(sequence, "previous-recovery")
            budget.begin_recovery(identity, RetryCause.PLANNING)
            budget.finish_recovery(identity, RecoveryFinishEvidence(
                RecoveryFinishKind.SAFE_RELEASE))
        session.update_goal("task", 2, _goal((7.5, 1., .5)))
        current = frame(world, budget.policy.maximum_recoveries + 1, (.8, 1.5, .5))
        current = replace(current, body=replace(current.body, is_on_ground=False,
            velocity_blocks_per_second=(2., -1., 0.)))
        session.propose(current, _ground_anchor(current), 2_000_000_000,
                        input_ledger=ledger)
        self.assertIs(session._handoff.stop_request.destination, HandoffDestination.FAIL)
        self.assertEqual(session._handoff.stop_request.reason,
                         "task_recovery_budget_exhausted")
        self.assertEqual(budget.total_recovery_starts, budget.policy.maximum_recoveries)

    def test_first_goal_connection_refusal_reanchors_after_ownerless_landing(self):
        world = _known_world({
            (x, 0, z): BlockGeometry.full_cube("minecraft:stone")
            for x in range(-2, 10) for z in range(-2, 3)
        })
        planner = _InlinePlanner()
        session = NavigationSession(
            "first-goal-refusal", session_fixtures.NavigationSessionTests().profiles(),
            planner_worker=planner, clock_ns=lambda: 1_000_000_000)
        self.addCleanup(session.close_resources_only)
        session.bind_source(_source())
        ledger = InputApplicationLedger()
        initial = frame(world, 0, (.5, 1., .5))
        session.start_goal("task", 1, _goal((8.5, 1., .5)), initial)
        current = frame(world, 1, (1.8, 1.5, .5))
        current = replace(current, body=replace(current.body, is_on_ground=False,
            velocity_blocks_per_second=(2., -1., 0.)))
        session.propose(current, _ground_anchor(current), 2_000_000_000,
                        input_ledger=ledger)
        self.assertIsNone(session._supervisor.incumbent_route)
        self.assertIs(session._handoff.stop_request.destination, HandoffDestination.REPLAN)
        self.assertIs(session._handoff.stop_request.retry_cause, RetryCause.PLANNING)
        self.assertEqual(session._retry_ledger.total_recovery_starts, 1)
        planner.hold_first = True
        airborne = frame(world, 2, (1.9, 1.2, .5))
        airborne = replace(airborne, body=replace(airborne.body, is_on_ground=False,
            velocity_blocks_per_second=(1., -2., 0.)))
        session.propose(airborne, _ground_anchor(airborne), 2_000_000_000,
                        input_ledger=ledger)
        self.assertEqual(session._planning_coordinator.local_attempt_failures, 0)
        for sequence, velocity in ((3, (0., 1., 0.)), (4, (2., 0., 0.))):
            unsettled = frame(world, sequence, (2.1, 1., .5))
            unsettled = replace(unsettled, body=replace(unsettled.body,
                velocity_blocks_per_second=velocity))
            anchor = _ground_anchor(unsettled)
            if velocity[1] > 0.:
                # The normal ground fixture replaces vertical speed with
                # gravity. Preserve this upward knockback sample instead.
                anchor = replace(anchor, physics_state=replace(anchor.physics_state,
                    velocity_blocks_per_tick=tuple(v / 20. for v in velocity)))
            session.propose(unsettled, anchor, 2_000_000_000,
                            input_ledger=ledger)
            self.assertEqual(session._planning_coordinator.local_attempt_failures, 0)
            self.assertIsNotNone(session._handoff.stop_request)
        for sequence in range(5, 9):
            landed = frame(world, sequence, (2.1, 1., .5))
            session.propose(landed, _ground_anchor(landed), 2_000_000_000,
                            input_ledger=ledger)
        self.assertEqual(session._planning_coordinator.local_attempt_failures, 1)
        self.assertEqual(session._retry_ledger.total_recovery_starts, 1)
        self.assertEqual(session._request.start.column_x, 2)
        self.assertFalse(session.report.terminal)

    def test_goal_revision_before_first_recovery_keeps_new_request_live(self):
        session, planner, world, ledger, incumbent = self._session()
        planner.hold_first = True
        self.assertTrue(session.update_goal("task", 2, _goal((4.5, 1., 1.5))))
        request = session._request.request_id
        scope = session.current_computation_scope
        self.assertIsNone(session._handoff.stop_request)
        self._propose(session, world, ledger, 1, speed=.2)
        self.assertIsNot(session.report.state, NavigationSessionState.STOPPING)
        self.assertEqual(session._request.request_id, request)
        self.assertEqual(session.current_computation_scope, scope)
        self.assertEqual(session._retry_ledger.total_recovery_starts, 1)
        self.assertIs(session._supervisor.incumbent_route, incumbent)
        self.assertIs(session._handoff.stop_request.destination, HandoffDestination.REPLAN)
        planner.hold_first = False
        successor = self._propose(session, world, ledger, 2, speed=.2)
        self.assertNotEqual(successor.route_decision.movement, MovementV1())
        session.register_verified_submission(successor, control_sequence=1,
            actual_movement=successor.route_decision.movement)
        self.assertIsNot(session._supervisor.incumbent_route, incumbent)
        self.assertIsNone(session._handoff.stop_request)
        self.assertIsNone(session._retry_ledger.active_recovery_id)
        self.assertEqual(session.current_computation_scope, scope)

    def test_goal_revision_before_tracker_stop_keeps_new_request_live(self):
        session, planner, world, ledger, incumbent = self._session()
        planner.hold_first = True
        self.assertTrue(session.update_goal("task", 2, _goal((4.5, 1., 1.5))))
        request = session._request.request_id
        scope = session.current_computation_scope
        stopped = replace(incumbent.tracker.unaffected(),
            disposition=ActiveRouteValidationDisposition.STOP,
            reason=ActiveRouteValidationReason.ROUTE_IDENTITY_CHANGED)
        with patch.object(incumbent.tracker, "validate", return_value=stopped):
            self._propose(session, world, ledger, 1, speed=.2)
        self.assertIsNot(session.report.state, NavigationSessionState.STOPPING)
        self.assertEqual(session._request.request_id, request)
        self.assertEqual(session.current_computation_scope, scope)

    def test_stopped_incumbent_does_not_hide_pending_dependency_stop(self):
        session, world, ledger, incumbent, successor, scope = self._successor_with_stopped_incumbent()
        pending = session._supervisor.route
        request = session._request.request_id
        stopped = replace(pending.tracker.unaffected(),
            disposition=ActiveRouteValidationDisposition.STOP,
            reason=ActiveRouteValidationReason.ROUTE_IDENTITY_CHANGED)
        with patch.object(pending.tracker, "validate", return_value=stopped):
            self._propose(session, world, ledger, 3)
        self.assertNotEqual(session._request.request_id, request)
        self.assertGreater(session.current_computation_scope.generation, scope.generation)
        self.assertFalse(session._supervisor.has_pending_route)

    def test_recovery_successor_is_retired_when_world_session_changes(self):
        session, planner, world, ledger, incumbent = self._session()
        planner.hold_first = True
        self.assertTrue(session.update_goal("task", 2, _goal((4.5, 1., 1.5))))
        self._propose(session, world, ledger, 1, speed=.2)
        scope = session.current_computation_scope
        changed = session.ingest(replace(
            valid_snapshot_v3(sequence=2), episode_id="another-world",
        ))
        self.assertIs(session.report.state, NavigationSessionState.FAILED)
        self.assertEqual(session.report.reason, "world_session_changed")
        self.assertGreater(session.current_computation_scope.generation, scope.generation)
        self.assertEqual(session.current_computation_scope.world_session_id, changed.session.value)

    def test_neutral_needs_replan_candidate_is_discarded_before_input(self):
        session, planner, world, ledger, incumbent = self._session()
        self._propose(session, world, ledger, 1)
        offer = session._supervisor.offer_route
        def rejected(candidate, *args, **kwargs):
            executor = _RepeatingRecoveryExecutor(
                ActionRouteState.NEEDS_REPLAN, "candidate_cannot_execute")
            executor.route = candidate.route.action_route
            return offer(replace(candidate, executor=executor, coordinator=None), *args, **kwargs)
        with patch.object(session._supervisor, "offer_route", side_effect=rejected):
            self._propose(session, world, ledger, 2)
        self.assertFalse(session._supervisor.has_pending_route)
        self.assertIs(session._supervisor.incumbent_route, incumbent)
        planner.hold_first = True
        for sequence in range(3, 7):
            self._propose(session, world, ledger, sequence, speed=0.)
        self.assertIsNone(session._supervisor.incumbent_route)
        self.assertIsNone(session._handoff.stop_request)

    def test_cancel_during_replanning_preserves_existing_stopping(self):
        session, planner, world, ledger, incumbent = self._session()
        planner.hold_first = True
        self._propose(session, world, ledger, 1)
        session.cancel("user_cancelled")
        proposal = self._propose(session, world, ledger, 2)
        self.assertIs(proposal.report.state, NavigationSessionState.STOPPING)
        self.assertIs(session._supervisor.incumbent_route, incumbent)
        self.assertIs(session._handoff.stop_request.destination, HandoffDestination.CANCEL)
        self.assertFalse(session._supervisor.has_pending_route)

    def test_progress_uses_advance_control_when_pending_route_is_shorter(self):
        session, planner, world, ledger, incumbent = self._session()
        self._propose(session, world, ledger, 1)
        self._propose(session, world, ledger, 2)
        self.assertTrue(session._supervisor.has_pending_route)
        action_route = replace(incumbent.route.action_route,
            actions=incumbent.route.action_route.actions * 6)
        route = replace(incumbent.route, action_route=action_route, validation_plan=None)
        executor = _RepeatingRecoveryExecutor(ActionRouteState.RUNNING, "old_progress")
        executor.route = action_route
        control = replace(incumbent, route=route, executor=executor, tracker=None)
        session._supervisor._route = control
        session._last_retry_route_id = route.route_id
        session._last_retry_action_index = 0
        decision = replace(executor.decide(session._frame), action_index=5)
        evidence = session._record_retry_route_progress(session._frame, decision, control)
        self.assertEqual(sum(item.action_id is not None for item in evidence), 5)
        self.assertEqual(session._last_retry_route_id, control.route.route_id)

    def test_damage_is_recorded_once_for_the_control_that_advanced(self):
        session, planner, world, ledger, incumbent = self._session()
        self._propose(session, world, ledger, 1)
        self._propose(session, world, ledger, 2)
        pending = session._supervisor.route
        self.assertIsNot(pending, incumbent)
        incumbent.executor._completed_movement_damage_points = 1.
        pending.executor._completed_movement_damage_points = 2.
        for control in (incumbent, pending, incumbent, pending):
            session._record_completed_movement_damage(control=control)
        self.assertEqual(session._movement_damage_spent_points, 3.)
        incumbent.executor._completed_movement_damage_points = 1.5
        session._record_completed_movement_damage(control=incumbent)
        self.assertEqual(session._movement_damage_spent_points, 3.5)

    def test_recovery_risk_hooks_evaluate_new_successor_before_its_command(self):
        session, planner, world, ledger, incumbent = self._session()
        self._propose(session, world, ledger, 1)
        seen = []
        def allow(value):
            seen.append(value)
            return RouteRiskVerdict(RouteRiskDisposition.ALLOW)
        session.select_route_risk(allow)
        proposal = self._propose(session, world, ledger, 2)
        admission = next(value for value in seen if value.hook is RouteRiskHook.ADMISSION)
        execution = next(value for value in seen if value.hook is RouteRiskHook.EXECUTION)
        successor = session._supervisor.route
        self.assertIsNot(successor, incumbent)
        self.assertIs(session._supervisor.incumbent_route, incumbent)
        self.assertEqual(admission.route_id, successor.route.route_id)
        self.assertEqual(admission.route_geometry, complete_route_geometry(successor.route, (.8, 1., .5))[1])
        self.assertNotEqual(admission.route_geometry, complete_route_geometry(incumbent.route, (.8, 1., .5))[1])
        self.assertEqual(admission.route_geometry[0][0], (.8, 1., .5))
        self.assertEqual(execution.route_id, proposal.route_owner_id)
        self.assertEqual(execution.route_id, successor.route.route_id)
        self.assertEqual(execution.action_index, proposal.route_decision.action_index)
        movement = proposal.control_frame.intents[0].intent.movement
        self.assertEqual(execution.proposed_movement, (movement.forward, movement.strafe,
            movement.jump, movement.sneak, movement.sprint))

    def test_recovery_admission_refusal_evaluates_incumbent_command_at_hook_b(self):
        session, planner, world, ledger, incumbent = self._session()
        self._propose(session, world, ledger, 1)
        seen = []
        def refuse_successor(value):
            seen.append(value)
            return RouteRiskVerdict(RouteRiskDisposition.RETREAT_REQUIRED
                if value.hook is RouteRiskHook.ADMISSION else RouteRiskDisposition.ALLOW)
        session.select_route_risk(refuse_successor)
        proposal = self._propose(session, world, ledger, 2)
        admission = next(value for value in seen if value.hook is RouteRiskHook.ADMISSION)
        execution = next(value for value in seen if value.hook is RouteRiskHook.EXECUTION)
        self.assertNotEqual(admission.route_geometry, complete_route_geometry(incumbent.route, (.8, 1., .5))[1])
        self.assertFalse(session._supervisor.has_pending_route)
        self.assertEqual(execution.route_id, incumbent.route.route_id)
        self.assertEqual(execution.route_id, proposal.route_owner_id)
        self.assertEqual(execution.action_index, proposal.route_decision.action_index)

    def test_waiting_successor_risk_uses_retained_body_action(self):
        session, planner, world, ledger, incumbent = self._session()
        self._propose(session, world, ledger, 1)
        self._propose(session, world, ledger, 2)
        pending = session._supervisor.route
        executor = session_fixtures._WaitingRouteExecutor()
        executor.route = pending.route.action_route
        session._supervisor._pending_route = replace(pending, executor=executor, coordinator=None)
        seen = []
        def allow(value):
            seen.append(value)
            return RouteRiskVerdict(RouteRiskDisposition.ALLOW)
        session.select_route_risk(allow)
        proposal = self._propose(session, world, ledger, 3, speed=2.)
        execution = next(value for value in seen if value.hook is RouteRiskHook.EXECUTION)
        self.assertEqual(session.report.reason, "executing_safe_prefix_during_handoff")
        self.assertIs(proposal.route_control, incumbent)
        self.assertEqual(execution.route_id, incumbent.route.route_id)
        self.assertEqual(execution.action_index, incumbent.executor.action_index)
        self.assertEqual(execution.route_geometry, complete_route_geometry(incumbent.route, (.8, 1., .5))[1])
        self.assertEqual(execution.proposed_movement, (0, 0, False, False, False))

    def _same_id_incumbent_proposal(self):
        session, planner, world, ledger, incumbent = self._session()
        self._propose(session, world, ledger, 1)
        self._propose(session, world, ledger, 2)
        pending = session._supervisor.route
        self.assertEqual(incumbent.route.route_id, pending.route.route_id)
        self.assertNotEqual(incumbent.route.source_request_id, pending.route.source_request_id)
        decision = replace(incumbent.executor.decide(session._frame),
            state=ActionRouteState.RUNNING, movement=MovementV1(forward=1))
        proposal = session._proposal(decision.movement, None, 1, 2_000_000_000,
            route_decision=decision, route_control=incumbent)
        return session, incumbent, pending, proposal

    def test_same_route_id_hook_b_uses_incumbent_prefix_geometry(self):
        session, incumbent, pending, proposal = self._same_id_incumbent_proposal()
        seen = []
        session.select_route_risk(lambda value: (seen.append(value),
            RouteRiskVerdict(RouteRiskDisposition.ALLOW))[1])
        proposal = session._proposal(proposal.route_decision.movement, None, 1, 2_000_000_000,
            route_decision=proposal.route_decision, route_control=incumbent)
        session._route_risk_execution(proposal, session._frame, session._control_anchor)
        self.assertEqual(seen[-1].route_geometry,
            complete_route_geometry(incumbent.route, session._frame.body.position)[1])

    def test_same_route_id_selected_incumbent_does_not_adopt_pending(self):
        session, incumbent, pending, proposal = self._same_id_incumbent_proposal()
        with patch.object(incumbent.executor, 'register_verified_submission') as selected:
            session.register_verified_submission(proposal, control_sequence=1,
                actual_movement=proposal.route_decision.movement)
        selected.assert_called_once()
        self.assertEqual(selected.call_args.kwargs['control_sequence'], 1)
        self.assertTrue(session._supervisor.route_has_selected_input(
            incumbent, proposal.route_decision.action_index))
        self.assertFalse(session._supervisor.route_has_selected_input(
            pending, proposal.route_decision.action_index))
        self.assertIs(session._supervisor.incumbent_route, incumbent)
        self.assertIs(session._supervisor.route, pending)

    def test_same_route_id_discarded_incumbent_does_not_discard_pending(self):
        for method in ("reject_unselected_route_proposal", "discard_prepared_proposal"):
            with self.subTest(method=method):
                session, incumbent, pending, proposal = self._same_id_incumbent_proposal()
                getattr(session, method)(proposal, session._frame)
                self.assertIs(session._supervisor.incumbent_route, incumbent)
                self.assertIs(session._supervisor.route, pending)

    def test_retired_control_proposal_is_not_registered_to_current_owner(self):
        session, incumbent, pending, proposal = self._same_id_incumbent_proposal()
        session._supervisor._route = pending
        session._supervisor._pending_route = None
        session.register_verified_submission(proposal, control_sequence=1,
            actual_movement=proposal.route_decision.movement)
        self.assertFalse(session._supervisor.route_has_selected_input(pending, 0))

    def test_cancel_keeps_existing_stop_notifications_on_each_frame(self):
        session, planner, world, ledger, incumbent = self._session()
        self._propose(session, world, ledger, 1)
        session.cancel("user_cancelled")
        stopped = replace(incumbent.tracker.unaffected(),
            disposition=ActiveRouteValidationDisposition.STOP,
            reason=ActiveRouteValidationReason.ROUTE_IDENTITY_CHANGED)
        with patch.object(incumbent.tracker, "validate", return_value=stopped):
            for sequence in (2, 3):
                generation = session.current_computation_scope.generation
                proposal = self._propose(session, world, ledger, sequence)
                self.assertGreater(session.current_computation_scope.generation, generation)
                self.assertIs(proposal.report.state, NavigationSessionState.STOPPING)
                self.assertIs(session._handoff.stop_request.destination, HandoffDestination.CANCEL)
