"""Only typed, exhausted motion failures ask the session to replan."""
from dataclasses import replace
import unittest
from unittest.mock import patch

from mc2p.motion_nav.action_route import ActionRoute
from mc2p.motion_nav.action_route_executor import ActionRouteState
from mc2p.motion_nav.motion_coordination import (
    GapPreparationResult, GapPreparationStatus,
)
from mc2p.motion_nav.motion_solver import SolveResult, SolveStatus
from mc2p.motion_nav.retry_ledger import WaitVerdict
from tests.motion_nav import test_b10_motion_candidate as candidate_fixtures
from tests.motion_nav.test_r27_async_admission import DeferredMotionWorker, gap_owner


class FailedChainReplanTests(unittest.TestCase):
    def owner(self, *, future=False):
        owner, frame, anchor, world, ledger = gap_owner(DeferredMotionWorker())
        self.addCleanup(owner.result_inbox.close)
        if future:
            first = owner.route.action_route.actions[0]
            owner.route = replace(owner.route, action_route=ActionRoute(
                owner.route.route_id, (first, first),
            ))
        return owner, frame, anchor, world, ledger

    def accept_failure(self, owner, anchor, world, status, *, index=0,
                       retryable=False, stale=False,
                       preparation_status=GapPreparationStatus.SOLVE_FAILED):
        failure = SolveResult(status, reasons=("unrelated_diagnostic_text",))
        prepared = GapPreparationResult(
            preparation_status, solve_result=failure,
            reason="opaque_diagnostic", retryable=retryable,
        )
        attempts = 3 if retryable or stale else 1
        for revision in range(1, attempts + 1):
            connection = owner._connection_id(index)
            owner._pending_action_index = index
            result = candidate_fixtures.pending_domain_result(
                owner, connection, revision, failure, anchor,
            )
            with patch(
                "mc2p.motion_nav.motion_coordination.prepare_planned_air_transition",
                return_value=prepared,
            ), patch.object(owner, "_negative_basis_changed", return_value=stale), \
                    patch.object(owner, "_submit_action"):
                owner._accept_result(result, anchor, world, (),
                                     current_scope=owner.computation_scope)

    def decide(self, owner, frame, anchor, world, ledger):
        return owner.decide(frame, anchor, ledger, world, changed_cells=(),
                            current_scope=owner.computation_scope)

    def test_current_allowed_solve_failures_replan_without_parsing_reason(self):
        for status in (SolveStatus.NEEDS_WORLD, SolveStatus.NEEDS_STATE,
                       SolveStatus.NO_SOLUTION_WITHIN_SEARCH):
            with self.subTest(status=status):
                owner, frame, anchor, world, ledger = self.owner()
                self.accept_failure(owner, anchor, world, status)
                decision = self.decide(owner, frame, anchor, world, ledger)
                self.assertIs(decision.state, ActionRouteState.NEEDS_REPLAN)
                self.assertIn("opaque_diagnostic", decision.reason_code)

    def test_future_preparation_exhaustion_replans(self):
        owner, frame, anchor, world, ledger = self.owner(future=True)
        self.accept_failure(owner, anchor, world, SolveStatus.NEEDS_STATE,
                            index=1, retryable=True)
        self.assertEqual(owner._terminal_failure.action_index, 1)
        self.assertIs(self.decide(owner, frame, anchor, world, ledger).state,
                      ActionRouteState.NEEDS_REPLAN)

    def test_negative_basis_exhaustion_replans(self):
        owner, frame, anchor, world, ledger = self.owner()
        self.accept_failure(owner, anchor, world,
                            SolveStatus.NO_SOLUTION_WITHIN_SEARCH, stale=True)
        self.assertIs(self.decide(owner, frame, anchor, world, ledger).state,
                      ActionRouteState.NEEDS_REPLAN)

    def test_revalidation_exhaustion_uses_typed_result_for_current_and_future(self):
        for future in (False, True):
            for status, expected in (
                    (SolveStatus.NEEDS_STATE, ActionRouteState.NEEDS_REPLAN),
                    (SolveStatus.NO_SOLUTION_WITHIN_SEARCH, ActionRouteState.NEEDS_REPLAN),
                    (SolveStatus.INTERNAL_ERROR, ActionRouteState.UNSUPPORTED),
                    (SolveStatus.BUDGET_EXHAUSTED, ActionRouteState.UNSUPPORTED)):
                with self.subTest(future=future, status=status):
                    owner, frame, anchor, world, ledger = self.owner(future=future)
                    self.accept_failure(owner, anchor, world, status,
                        index=int(future), retryable=True,
                        preparation_status=GapPreparationStatus.REVALIDATION_REQUIRED)
                    self.assertIs(self.decide(owner, frame, anchor, world, ledger).state,
                                  expected)

    def test_nonterminal_rejection_does_not_mark_the_route_for_replan(self):
        owner, frame, anchor, world, ledger = self.owner(future=True)
        self.accept_failure(owner, anchor, world, SolveStatus.NEEDS_WORLD, index=1)
        self.assertIsNone(owner._terminal_failure)
        self.assertFalse(owner.executor._cancel_requested)
        self.assertIsNot(self.decide(owner, frame, anchor, world, ledger).state,
                         ActionRouteState.NEEDS_REPLAN)

    def test_shutdown_retains_the_failure_that_started_cancellation(self):
        owner, frame, anchor, world, ledger = self.owner()
        self.accept_failure(owner, anchor, world, SolveStatus.NEEDS_WORLD)
        failed_action = owner._terminal_failure
        owner.cancel_work("route_stop_replaced")
        with patch.object(owner.worker, "is_alive", return_value=False):
            decision = self.decide(owner, frame, anchor, world, ledger)
        self.assertIs(owner._terminal_failure, failed_action)
        self.assertIs(decision.state, ActionRouteState.NEEDS_REPLAN)

    def test_internal_budget_and_other_solver_errors_stay_unsupported(self):
        for status in (SolveStatus.INTERNAL_ERROR, SolveStatus.BUDGET_EXHAUSTED,
                       SolveStatus.INVALID_INPUT, SolveStatus.UNSUPPORTED,
                       SolveStatus.HARD_CONFLICT):
            with self.subTest(status=status):
                owner, frame, anchor, world, ledger = self.owner()
                self.accept_failure(owner, anchor, world, status)
                self.assertIs(self.decide(owner, frame, anchor, world, ledger).state,
                              ActionRouteState.UNSUPPORTED)

    def test_restart_discards_terminal_failure(self):
        owner, frame, anchor, world, ledger = self.owner()
        self.accept_failure(owner, anchor, world, SolveStatus.NEEDS_WORLD)
        owner.start(frame)
        self.assertIsNone(owner._terminal_failure)
        self.assertIsNot(self.decide(owner, frame, anchor, world, ledger).state,
                         ActionRouteState.NEEDS_REPLAN)

    def test_entry_state_wait_exhaustion_replans(self):
        owner, frame, anchor, world, ledger = self.owner()
        owner._entry_state_request = object()
        with patch.object(owner.retry_ledger, "check_wait",
                          return_value=WaitVerdict.EXHAUSTED_TICKS):
            decision = self.decide(owner, frame, anchor, world, ledger)
        self.assertIs(decision.state, ActionRouteState.NEEDS_REPLAN)
        self.assertEqual(decision.reason_code, "motion_unsolvable:needs_state")

    def test_unstarted_entry_change_exhaustion_replans(self):
        owner, frame, anchor, world, ledger = self.owner()
        with patch.object(owner.executor, "current_verified_motion_can_start",
                          return_value=False), patch.object(owner, "_submit_current"):
            for revision in (1, 2, 3):
                owner._candidate_revision = revision
                decision = self.decide(owner, frame, anchor, world, ledger)
        self.assertIs(decision.state, ActionRouteState.NEEDS_REPLAN)
        self.assertEqual(decision.reason_code,
                         "motion_unsolvable:verified_entry_changed_before_submission")

    def test_delivered_expiry_exhaustion_stays_unsupported(self):
        owner, frame, anchor, world, ledger = self.owner()
        for revision in (1, 2, 3):
            result = candidate_fixtures.pending_domain_result(
                owner, owner._connection_id(0), revision,
                SolveResult(SolveStatus.NO_SOLUTION_WITHIN_SEARCH), anchor,
            )
            owner._expire_delivered_result(result,
                                          movement_tick=anchor.movement_tick_id)
        decision = self.decide(owner, frame, anchor, world, ledger)
        self.assertIs(decision.state, ActionRouteState.UNSUPPORTED)
        self.assertEqual(decision.reason_code,
                         "motion_unsolvable:motion_solver_retry_exhausted")

    def test_scope_and_worker_failure_stay_unsupported(self):
        for cause in ("scope", "worker"):
            with self.subTest(cause=cause):
                owner, frame, anchor, world, ledger = self.owner()
                if cause == "scope":
                    decision = owner.decide(frame, anchor, ledger, world,
                        changed_cells=(), current_scope=replace(
                            owner.computation_scope, generation=2))
                else:
                    with patch.object(owner.worker, "is_alive", return_value=False):
                        decision = self.decide(owner, frame, anchor, world, ledger)
                self.assertIs(decision.state, ActionRouteState.UNSUPPORTED)


if __name__ == "__main__":
    unittest.main()
