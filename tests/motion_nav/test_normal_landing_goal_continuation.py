"""Normal completion can request a bounded Walk back to the unchanged goal."""
from dataclasses import replace
import math
import unittest
from unittest.mock import patch

from mc2p.contracts.action_v1 import MovementV1
from mc2p.motion_nav.action_route_executor import ActionRouteExecutor, ActionRouteState
from mc2p.motion_nav.actions.profiles import ActionProfiles
from mc2p.motion_nav.body_control import StopCause
from mc2p.motion_nav.goal_reach_policy import GoalReachPolicy
from mc2p.motion_nav.geometry import QueryStatus
from mc2p.motion_nav.movement_transition import MovementMode, ResourceState
from mc2p.motion_nav.navigation_handoff import (
    HandoffDestination, NavigationHandoffCoordinator, PendingGoalRevision,
)
from mc2p.motion_nav.navigation_session import NavigationSession, NavigationSessionState
from mc2p.motion_nav.online_motion import InputApplicationLedger
from mc2p.motion_nav.planning_coordinator import PlanningAttemptPermit, PlanningAttemptPermitKind
from mc2p.motion_nav.retry_ledger import (
    RecoveryBudgetPolicy, RecoveryFinishEvidence, RecoveryFinishKind,
    RecoveryIdentity, RetryCause, RetryLedger, TaskDemandState,
)
from mc2p.motion_nav.route_admission import AdmissionStatus
from mc2p.motion_nav.safety import evaluate_ground_rollout
from mc2p.motion_nav.support_surfaces import SurfaceNodeId, query_standable_connection
from mc2p.motion_nav.world_model import BlockGeometry, ObservationStamp
from tests.motion_nav import test_navigation_session as fixtures
from tests.motion_nav.test_b07_step_transition import frame
from tests.motion_nav.test_b07_surface_planning import ordinary_profile
from tests.motion_nav import test_post_input_loss_landing_recovery as local_fixtures


class NormalLandingGoalContinuationTests(unittest.TestCase):
    def finished(self, *, position=(.708, 1., .5), velocity=(0., 0., 0.)):
        world, admission = local_fixtures.PostInputLossLandingRecoveryTests().local(start=.708)
        self.assertIs(admission.status, AdmissionStatus.ACCEPTED)
        current = frame(world, 2, position, velocity=velocity)
        executor = ActionRouteExecutor(ordinary_profile(), ActionProfiles({}))
        executor.start(admission.route.action_route, current)
        executor._actions_finished = True
        return world, executor, current

    def finish(self, executor, current, *, anchor=True):
        return executor.decide(
            current, state_anchor=fixtures._ground_anchor(current) if anchor else None,
            input_ledger=InputApplicationLedger(),
        )

    def session(self, *, reach_policy=GoalReachPolicy.COMPLETE_ON_REACH):
        world = fixtures._known_world({
            (0, 0, 0): BlockGeometry.full_cube("minecraft:stone"),
        })
        session = NavigationSession(
            "normal-landing", fixtures.NavigationSessionTests().profiles(),
            planner_worker=fixtures._InlinePlanner(), clock_ns=lambda: 1_000_000_000,
        )
        self.addCleanup(session.close)
        session.bind_source(fixtures._source())
        session.start_goal(
            "goal", 1, fixtures._goal((.5, 1., .5)),
            frame(world, 0, (.3, 1., .5)), reach_policy=reach_policy,
        )
        ledger = InputApplicationLedger()
        initial = frame(world, 1, (.3, 1., .5))
        session.propose(initial, fixtures._ground_anchor(initial), 2_000_000_000,
                        input_ledger=ledger)
        self.assertIsNotNone(session._executor)
        session._executor._actions_finished = True
        return world, session, ledger

    def propose(self, world, session, ledger, sequence, position=(.708, 1., .5)):
        current = frame(world, sequence, position)
        return session.propose(
            current, fixtures._ground_anchor(current), 2_000_000_000,
            input_ledger=ledger,
        )

    def test_position_mismatch_requests_replan_without_input_loss(self):
        _, executor, current = self.finished()
        decision = self.finish(executor, current)
        self.assertIs(decision.state, ActionRouteState.NEEDS_REPLAN)
        self.assertEqual(decision.reason_code, "normal_landing_goal_continuation")
        self.assertIs(decision.failure_cause, StopCause.GOAL_POSITION_NOT_REACHED)
        self.assertIsNone(executor._final_action_failure_cause)
        self.assertFalse(decision.movement.jump)

    def test_next_neutral_mismatch_is_not_reported_complete(self):
        _, executor, current = self.finished(position=(.599, 1., .5), velocity=(.131, 0., 0.))
        decision = self.finish(executor, current)
        self.assertIs(decision.state, ActionRouteState.NEEDS_REPLAN)
        self.assertEqual(decision.reason_code, "normal_landing_goal_continuation")

    def test_non_position_mismatches_keep_failure_boundary(self):
        for kind in ("resource", "heading", "pose", "mode", "support_kind", "risk", "speed"):
            with self.subTest(kind=kind):
                _, executor, current = self.finished()
                goal = executor.route.goal_state
                changes = {
                    "resource": dict(minimum_resources=ResourceState((("food_points", 21.),))),
                    "heading": dict(required_yaw_radians=0., maximum_yaw_error_radians=.01),
                    "pose": dict(allowed_poses=frozenset({"crouching"})),
                    "mode": dict(allowed_modes=frozenset({MovementMode.SPRINT})),
                    "support_kind": dict(support=type(goal.support).FLUID),
                    "risk": dict(risk_policy_id="other_policy"),
                    "speed": dict(maximum_terminal_speed_blocks_per_second=0.),
                }[kind]
                executor.route = replace(executor.route, goal_state=replace(goal, **changes))
                if kind == "speed":
                    current = replace(current, body=replace(current.body, velocity_blocks_per_second=(.2, 0., 0.)))
                decision = self.finish(executor, current)
                self.assertIs(decision.state, ActionRouteState.FAILED)
                self.assertEqual(decision.reason_code, "goal_state_not_satisfied")

    def test_heading_only_still_aligns(self):
        _, executor, current = self.finished(position=(.5, 1., .5))
        executor.route = replace(executor.route, goal_state=replace(
            executor.route.goal_state, required_yaw_radians=0., maximum_yaw_error_radians=.01,
        ))
        decision = self.finish(executor, current)
        self.assertIs(decision.state, ActionRouteState.RUNNING)
        self.assertEqual(decision.reason_code, "aligning_goal_heading")
        self.assertTrue(math.isfinite(decision.look.yaw_delta_degrees))

    def test_unknown_support_airborne_and_unproved_release_do_not_continue(self):
        for kind in ("unknown", "airborne", "missing_anchor", "unsafe_tail"):
            with self.subTest(kind=kind):
                world, executor, current = self.finished()
                if kind == "unknown":
                    world.invalidate(ObservationStamp(world.session, 3, 3, "test", 1), ((0, 0, 0),))
                    current = frame(world, 3, current.body.position)
                elif kind == "airborne":
                    current = replace(current, body=replace(current.body, is_on_ground=False))
                if kind == "unsafe_tail":
                    with patch("mc2p.motion_nav.action_route_executor.released_ground_tail") as tail:
                        tail.return_value.completed = False
                        decision = self.finish(executor, current)
                else:
                    decision = self.finish(executor, current, anchor=kind != "missing_anchor")
                self.assertIs(decision.state, ActionRouteState.NEEDS_INFORMATION if kind == "unknown" else ActionRouteState.FAILED)
                self.assertNotEqual(decision.reason_code, "normal_landing_goal_continuation")

    def test_session_uses_existing_recovery_and_same_support_local_admission(self):
        world, session, ledger = self.session()
        original = session._request.goal_state
        with patch.object(session._admitter, "admit_ground_direct", wraps=session._admitter.admit_ground_direct) as admit:
            self.propose(world, session, ledger, 2)
            self.assertEqual(session._retry_ledger.total_recovery_starts, 1)
            self.propose(world, session, ledger, 3)
        self.assertTrue(admit.called)
        request = admit.call_args.args[0]
        self.assertEqual(request.goal_state, original)
        self.assertEqual(request.start, request.goal)
        self.assertTrue(all(type(action).__name__ == "WalkSegment" for action in session.active_route.action_route.actions))

    def test_keep_active_mismatch_keeps_previous_failure_semantics(self):
        world, session, ledger = self.session(reach_policy=GoalReachPolicy.KEEP_ACTIVE_ON_REACH)
        proposal = self.propose(world, session, ledger, 2)
        self.assertIs(proposal.report.state, NavigationSessionState.FAILED)
        self.assertEqual(proposal.report.reason, "goal_state_not_satisfied")
        self.assertIsNone(proposal.route_decision.failure_cause)
        self.assertIsNone(proposal.report.failure_cause)
        self.assertEqual(session._retry_ledger.total_recovery_starts, 0)

    def test_report_text_does_not_choose_continuation_permission(self):
        for reach_policy in (GoalReachPolicy.COMPLETE_ON_REACH,
                             GoalReachPolicy.KEEP_ACTIVE_ON_REACH):
            with self.subTest(reach_policy=reach_policy):
                world, session, ledger = self.session(reach_policy=reach_policy)
                original_request_id = session._request.request_id
                finish = session._executor._finish_goal

                def renamed(*args, **kwargs):
                    return replace(finish(*args, **kwargs), reason_code="cosmetic_report_text")

                with patch.object(session._executor, "_finish_goal", side_effect=renamed):
                    proposal = self.propose(world, session, ledger, 2)
                if reach_policy is GoalReachPolicy.KEEP_ACTIVE_ON_REACH:
                    self.assertIs(proposal.report.state, NavigationSessionState.FAILED)
                    self.assertEqual(proposal.report.reason, "goal_state_not_satisfied")
                    self.assertIsNone(proposal.report.failure_cause)
                    self.assertEqual(session._retry_ledger.total_recovery_starts, 0)
                else:
                    self.assertEqual(session._retry_ledger.total_recovery_starts, 1)
                    self.propose(world, session, ledger, 3)
                    self.assertNotEqual(session.active_route.source_request_id, original_request_id)
                    self.assertTrue(all(type(action).__name__ == "WalkSegment"
                                        for action in session.active_route.action_route.actions))

    def test_recovery_budget_exhaustion_keeps_continuation_and_limit_reason(self):
        with patch.object(NavigationSession, "_recovery_budget_policy", return_value=RecoveryBudgetPolicy.finite(maximum_recoveries=1)):
            world, session, ledger = self.session()
        identity = RecoveryIdentity(0, "previous-recovery")
        session._retry_ledger.begin_recovery(identity, RetryCause.EXECUTION)
        session._retry_ledger.finish_recovery(identity, RecoveryFinishEvidence(RecoveryFinishKind.SAFE_RELEASE))
        proposal = self.propose(world, session, ledger, 2)
        self.assertIs(proposal.report.state, NavigationSessionState.FAILED)
        self.assertEqual(proposal.report.reason, "normal_landing_goal_continuation_task_recovery_budget_exhausted")
        self.assertIsNot(proposal.report.failure_cause, StopCause.INPUT_LOST)
        self.assertEqual(session._retry_ledger.total_recovery_starts, 1)

    def test_handoff_exhaustion_prefix_is_recorded_by_the_owner(self):
        for already_exhausted in (False, True):
            with self.subTest(already_exhausted=already_exhausted):
                owner = NavigationHandoffCoordinator()
                budget = RetryLedger("normal-landing-budget", policy=RecoveryBudgetPolicy.finite(maximum_recoveries=1))
                previous = RecoveryIdentity(0, "previous")
                budget.begin_recovery(previous, RetryCause.EXECUTION)
                budget.finish_recovery(previous, RecoveryFinishEvidence(RecoveryFinishKind.SAFE_RELEASE))
                permit = owner.observe_task_activity(
                    budget=budget, observation_sequence=2, demand_state=TaskDemandState.UNMET,
                )
                if already_exhausted:
                    budget.begin_recovery(RecoveryIdentity(1, "limit-reached"), RetryCause.EXECUTION)
                result = owner.request_recovery(
                    request_id="normal-landing", destination=HandoffDestination.REPLAN,
                    reason="normal_landing_goal_continuation", budget=budget,
                    activity_permit=permit, recovery_identity=RecoveryIdentity(2, "normal-landing"),
                    exhausted_reason_prefix="normal_landing_goal_continuation",
                )
                self.assertIsNotNone(result.limit_status)
                self.assertTrue(owner.accepted_ending)
                self.assertEqual(owner.stop_request.reason, "normal_landing_goal_continuation_task_recovery_budget_exhausted")

    def test_cancel_does_not_buy_continuation(self):
        world, session, ledger = self.session()
        session.cancel("test_cancel")
        proposal = self.propose(world, session, ledger, 2)
        self.assertIs(proposal.report.state, NavigationSessionState.CANCELLED)
        self.assertEqual(session._retry_ledger.total_recovery_starts, 0)

    def test_goal_update_during_continuation_takes_priority(self):
        world, session, ledger = self.session()
        original_request_id = session.active_route.source_request_id
        self.propose(world, session, ledger, 2)
        walking = self.propose(world, session, ledger, 3)
        continuation = session.active_route
        self.assertNotEqual(continuation.source_request_id, original_request_id)
        self.assertTrue(all(type(action).__name__ == "WalkSegment"
                            for action in continuation.action_route.actions))
        self.assertIsNotNone(walking.route_decision)
        self.assertTrue(walking.route_decision.movement.forward
                        or walking.route_decision.movement.strafe)

        def advance(proposal, sequence):
            current = session._frame
            state = fixtures._ground_anchor(current).physics_state
            decision = proposal.route_decision
            movement = (decision.movement if decision is not None
                        and decision.submit_input else MovementV1())
            if decision is not None and decision.look is not None:
                state = replace(state, yaw_radians=state.yaw_radians
                                + math.radians(decision.look.yaw_delta_degrees))
            rollout = evaluate_ground_rollout(
                current, state, movement, control_ticks=1, tail_ticks=0,
                minimum_support=.01,
            )
            self.assertTrue(rollout.completed)
            observed = rollout.final_state
            current = frame(world, sequence, observed.position,
                            velocity=tuple(value * 20. for value in observed.velocity_blocks_per_tick),
                            yaw=observed.yaw_radians, on_ground=observed.on_ground)
            return session.propose(current, fixtures._ground_anchor(current),
                                   2_000_000_000, input_ledger=ledger)

        progressing = advance(walking, 4)
        self.assertLess(session._frame.body.position[0], .708)
        self.assertGreater(session._frame.body.position[0], .55)
        self.assertEqual(session.active_route.route_id, continuation.route_id)
        revised = fixtures._goal((.8, 1., .5))
        self.assertTrue(session.update_goal("goal", 2, revised))
        with patch.object(session._admitter, "admit_ground_direct",
                          wraps=session._admitter.admit_ground_direct) as admit:
            proposal = progressing
            for sequence in range(5, 13):
                proposal = advance(proposal, sequence)
                if (session.active_route is not None
                        and session.active_route.goal_revision == 2):
                    break
        self.assertTrue(admit.called)
        self.assertTrue(all(call.args[0].goal_state == revised
                            and call.args[0].goal_revision == 2
                            for call in admit.call_args_list))
        self.assertEqual(session._request.goal_revision, 2)
        self.assertEqual(session._request.goal_state, revised)
        self.assertIsNotNone(session.active_route)
        self.assertEqual(session.active_route.goal_revision, 2)
        self.assertNotEqual(session.active_route.route_id, continuation.route_id)
        self.assertEqual(session._retry_ledger.total_recovery_starts, 1)

    def test_planning_retry_exhaustion_keeps_continuation_reason(self):
        world, session, ledger = self.session()
        planning = session._ensure_planning_coordinator()
        planning.begin(
            session._request, session._frame,
            permit=PlanningAttemptPermit(
                "previous-planning", session._retry_ledger.task_id,
                session._request.goal_revision, "task-start", PlanningAttemptPermitKind.TASK_UPDATE,
            ),
            state_anchor=None, remaining_damage_budget=session._remaining_damage_budget(),
        )
        for index in range(planning._local_attempts.maximum_failures - 1):
            planning._local_attempts.record(f"prior-planning-failure-{index}")
        finish = session._executor._finish_goal
        with patch.object(session._executor, "_finish_goal", side_effect=lambda *args, **kwargs:
                          replace(finish(*args, **kwargs), reason_code="cosmetic_report_text")):
            proposal = self.propose(world, session, ledger, 2)
        self.assertIs(proposal.report.state, NavigationSessionState.FAILED)
        self.assertEqual(proposal.report.reason, "normal_landing_goal_continuation_planning_retry_exhausted")

    def test_pending_goal_before_completion_does_not_buy_old_continuation(self):
        world, session, ledger = self.session()
        revised = fixtures._goal((.8, 1., .5))
        session._pending_goal = PendingGoalRevision("goal", 2, revised, session._remaining_damage_budget())
        finish = session._executor._finish_goal
        with patch.object(session._executor, "_finish_goal", side_effect=lambda *args, **kwargs:
                          replace(finish(*args, **kwargs), reason_code="cosmetic_report_text")):
            self.propose(world, session, ledger, 2)
        self.assertEqual(session._request.goal_revision, 2)
        self.assertEqual(session._request.goal_state, revised)
        self.assertEqual(session._retry_ledger.total_recovery_starts, 0)

    def test_report_text_cannot_bypass_same_support_continuation_limit(self):
        world, session, ledger = self.session()
        finish = session._executor._finish_goal
        with patch.object(session._executor, "_finish_goal", side_effect=lambda *args, **kwargs:
                          replace(finish(*args, **kwargs), reason_code="cosmetic_report_text")), \
             patch.object(session, "_surface_for_body", return_value=(SurfaceNodeId(1, 0, 1, 0), ())):
            proposal = self.propose(world, session, ledger, 2)
        self.assertIs(proposal.report.state, NavigationSessionState.FAILED)
        self.assertEqual(proposal.report.reason, "normal_landing_goal_continuation_local_path_unavailable")
        self.assertFalse(session._planner.jobs)

    def test_local_connection_rejection_does_not_fall_back_to_graph_planning(self):
        world, session, ledger = self.session()
        self.propose(world, session, ledger, 2)

        def reject(*args, **kwargs):
            return replace(query_standable_connection(*args, **kwargs),
                           status=QueryStatus.BLOCKED, position=None)

        with patch("mc2p.motion_nav.route_admission.query_standable_connection", side_effect=reject):
            proposal = self.propose(world, session, ledger, 3)
        self.assertIs(proposal.report.state, NavigationSessionState.FAILED)
        self.assertEqual(proposal.report.reason, "same_support_local_path_unavailable")
        self.assertFalse(session._planner.jobs)


if __name__ == "__main__":
    unittest.main()
