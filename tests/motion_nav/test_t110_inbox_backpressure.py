"""Capacity is a bounded resource wait, independent of candidate revisions."""
from dataclasses import replace
import unittest
from unittest.mock import patch

from mc2p.motion_nav.action_route_executor import ActionRouteState
from mc2p.motion_nav.action_route import ActionRoute, WalkSegment
from mc2p.motion_nav.async_work import AsyncComputationScope, AsyncWorkIdentity, AsyncWorkKind
from mc2p.motion_nav.motion_coordination import MotionRouteCoordinator
from mc2p.motion_nav.motion_solver import SolveResult, SolveStatus
from mc2p.motion_nav.motion_worker import GapMotionSolveResult, MotionResultInbox
from mc2p.motion_nav.retry_ledger import RetryLedger
from mc2p.motion_nav.fixed_route import FixedRoute, RoutePoint
from mc2p.motion_nav.online_motion import InputApplicationLedger
from mc2p.motion_nav.world_model import WorldKnowledge, WorldSessionId
from tests.motion_nav import test_b10_motion_candidate as fixtures


class _ControlledWorker:
    def __init__(self):
        self.jobs = []

    def submit(self, job):
        self.jobs.append(job)
        return True

    def poll_available(self):
        return ()

    def close(self):
        pass

    def is_alive(self):
        return True


class T110InboxBackpressureTests(unittest.TestCase):
    def setUp(self):
        fixture = fixtures.VerifiedMotionRouteIntegrationTests()
        self.anchor, self.world, active, executor = fixture.coordinator_fixture("t110-capacity")
        self.worker = _ControlledWorker()
        self.inbox = MotionResultInbox()
        self.addCleanup(self.inbox.close)
        self.clock = [0]
        self.retry = RetryLedger("t110-task")
        self.coordinator = MotionRouteCoordinator(
            active, executor, self.worker, retry_ledger=self.retry,
            computation_scope=AsyncComputationScope(active.world_session, self.retry.task_id, 1),
            result_inbox=self.inbox, clock_ns=lambda: self.clock[0],
        )
        self.coordinator.start(fixture.frame(self.world._world, self.anchor.physics_state, 1))
        self.old = []
        for revision in (1, 2):
            identity = AsyncWorkIdentity(
                self.coordinator.computation_scope, "old-owner", AsyncWorkKind.MOTION_SOLVE,
                "old-action", revision,
            )
            self.assertTrue(self.inbox.register(identity))
            self.inbox.mark_submitted(identity)
            self.inbox.retire(identity)
            self.old.append(identity)

    def submit_at(self, elapsed_ticks, *, clock_ns=None):
        self.clock[0] = elapsed_ticks * 50_000_000 if clock_ns is None else clock_ns
        anchor = replace(self.anchor, movement_tick_id=self.anchor.movement_tick_id + elapsed_ticks)
        self.coordinator._submit_action(0, anchor, self.world)

    def finish_old(self, index=0):
        identity = self.old[index]
        # This is the result receiver's normal publication operation. Calling
        # it at the chosen boundary makes before/after timing deterministic.
        self.inbox._process_legacy(GapMotionSolveResult(
            identity.subject_id, identity.revision,
            SolveResult(SolveStatus.NEEDS_STATE, reasons=("old-result",)), 0, identity,
        ))

    def start_closed_ground_approach(self):
        """A closed approach must traverse its bend before reaching the entry."""
        fixture = fixtures.VerifiedMotionRouteIntegrationTests()
        air_action = self.coordinator.route.action_route.actions[0]
        active = replace(self.coordinator.route, action_route=ActionRoute(
            self.coordinator.route.route_id, (
                WalkSegment(FixedRoute("t110-closed-approach", (
                    RoutePoint(.5, 64., .5), RoutePoint(.5, 64., -.2), RoutePoint(.5, 64., .5),
                )), (air_action.start_surface.node_id,), ()), air_action,
            ),
        ))
        _, _, _, executor = fixture.coordinator_fixture("t110-exit-capacity")
        self.coordinator = MotionRouteCoordinator(
            active, executor, self.worker, retry_ledger=self.retry,
            computation_scope=self.coordinator.computation_scope,
            result_inbox=self.inbox, clock_ns=lambda: self.clock[0],
        )
        self.coordinator.start(fixture.frame(self.world._world, self.anchor.physics_state, 1))
        return fixture

    def test_real_walk_blocked_clears_wait_without_tail_resubmission(self):
        fixture = self.start_closed_ground_approach()
        ledger = InputApplicationLedger(max_records=64)
        # Stationary observations truthfully exercise the controller's existing
        # no-progress limit. Create the resource wait just before that limit.
        for sequence in range(2, 20):
            decision = self.coordinator.executor.decide(
                fixture.frame(self.world._world, self.anchor.physics_state, sequence),
                state_anchor=self.anchor, input_ledger=ledger,
            )
            self.assertIs(decision.state, ActionRouteState.RUNNING)
        self.coordinator._submit_action(1, self.anchor, self.world)
        self.assertTrue(self.retry.active_waits())
        for sequence in range(20, 25):
            before_revision = self.coordinator._candidate_revision
            decision = self.coordinator.decide(
                fixture.frame(self.world._world, self.anchor.physics_state, sequence),
                self.anchor, ledger, self.world, changed_cells=(),
                current_scope=self.coordinator.computation_scope,
            )
            if decision.state is ActionRouteState.BLOCKED:
                break
        self.assertIs(decision.state, ActionRouteState.BLOCKED)
        self.assertEqual(decision.reason_code, "fixed_route_stalled")
        self.assertEqual(self.retry.active_waits(), ())
        self.assertEqual(self.coordinator._candidate_revision, before_revision)
        self.assertIsNone(self.coordinator._pending_job)
        self.assertIsNone(self.coordinator._work_identity)
        before_revision = self.coordinator._candidate_revision
        again = self.coordinator.decide(
            fixture.frame(self.world._world, self.anchor.physics_state, sequence + 1),
            self.anchor, ledger, self.world, changed_cells=(),
            current_scope=self.coordinator.computation_scope,
        )
        self.assertIs(again.state, ActionRouteState.BLOCKED)
        self.assertEqual(self.retry.active_waits(), ())
        self.assertEqual(self.coordinator._candidate_revision, before_revision)
        self.assertEqual(self.worker.jobs, [])

    def test_real_failed_executor_clears_wait_without_tail_resubmission(self):
        fixture = self.start_closed_ground_approach()
        self.coordinator._submit_action(1, self.anchor, self.world)
        self.assertTrue(self.retry.active_waits())
        frame = fixture.frame(self.world._world, self.anchor.physics_state, 2)
        foreign = WorldSessionId("t110-replaced-world")
        frame = replace(frame, session=foreign, world=WorldKnowledge(foreign).view(),
                        body=replace(frame.body, session=foreign, stamp=replace(frame.body.stamp, session=foreign)))
        before_revision = self.coordinator._candidate_revision
        decision = self.coordinator.decide(
            frame, self.anchor, InputApplicationLedger(max_records=64), self.world, changed_cells=(),
            current_scope=self.coordinator.computation_scope,
        )
        self.assertIs(decision.state, ActionRouteState.FAILED)
        self.assertEqual(decision.reason_code, "world_session_changed")
        self.assertEqual(self.retry.active_waits(), ())
        self.assertEqual(self.coordinator._candidate_revision, before_revision)
        self.assertEqual(self.worker.jobs, [])

    def test_failed_exit_retires_pending_job_before_next_decision(self):
        fixture = self.start_closed_ground_approach()
        self.coordinator._submit_action(1, self.anchor, self.world)
        self.finish_old(0)
        self.finish_old(1)
        with patch.object(self.worker, "submit", return_value=False) as submit:
            self.coordinator._submit_action(1, self.anchor, self.world)
            self.assertIsNotNone(self.coordinator._pending_job)
            frame = fixture.frame(self.world._world, self.anchor.physics_state, 2)
            foreign = WorldSessionId("t110-replaced-pending-world")
            frame = replace(frame, session=foreign, world=WorldKnowledge(foreign).view(),
                            body=replace(frame.body, session=foreign, stamp=replace(frame.body.stamp, session=foreign)))
            ledger = InputApplicationLedger(max_records=64)
            decision = self.coordinator.decide(
                frame, self.anchor, ledger, self.world, changed_cells=(),
                current_scope=self.coordinator.computation_scope,
            )
            self.assertIs(decision.state, ActionRouteState.FAILED)
            self.assertEqual(self.retry.active_waits(), ())
            self.assertIsNone(self.coordinator._pending_job)
            self.assertIsNone(self.coordinator._work_identity)
            submitted_before = submit.call_count
            self.clock[0] = 2_000_000_000
            decision = self.coordinator.decide(
                replace(frame, body=replace(frame.body, sequence_id=3)), self.anchor, ledger, self.world,
                changed_cells=(), current_scope=self.coordinator.computation_scope,
            )
            self.assertIs(decision.state, ActionRouteState.FAILED)
            self.assertEqual(submit.call_count, submitted_before)
            self.assertEqual(self.retry.active_waits(), ())

    def test_unfinished_retired_work_waits_without_spending_failures(self):
        for elapsed in range(5):
            self.submit_at(elapsed)
        self.assertEqual(self.worker.jobs, [])
        self.assertEqual(self.coordinator._local_attempts.failure_count, 0)
        self.assertIs(self.coordinator.executor.state, ActionRouteState.RUNNING)
        self.assertEqual(self.coordinator.last_failure_reason, "motion_inbox_wait")
        waits = self.retry.active_waits()
        self.assertEqual(len(waits), 1)
        self.assertEqual(waits[0].started_movement_tick, self.anchor.movement_tick_id)
        self.assertEqual(waits[0].started_monotonic_ns, 0)
        self.assertEqual(len(self.inbox._active), 2)

    def test_result_just_before_next_decision_allows_submission(self):
        self.submit_at(0)
        self.finish_old()
        self.submit_at(1)
        self.assertEqual(len(self.worker.jobs), 1)
        self.assertEqual(self.worker.jobs[0].anchor.movement_tick_id, self.anchor.movement_tick_id + 1)
        self.assertEqual(self.coordinator._local_attempts.failure_count, 0)

    def test_decide_keeps_walking_while_upcoming_action_waits(self):
        from tests.motion_nav.preparation_fixture import apply_tick
        fixture = fixtures.VerifiedMotionRouteIntegrationTests()
        air_action = self.coordinator.route.action_route.actions[0]
        active = replace(self.coordinator.route, action_route=ActionRoute(
            self.coordinator.route.route_id, (
                WalkSegment(FixedRoute("t110-approach", (
                    RoutePoint(.5, 64., .2), RoutePoint(.5, 64., .5),
                )), (air_action.start_surface.node_id,), ()),
                air_action,
            ),
        ))
        anchor = replace(self.anchor, physics_state=replace(
            self.anchor.physics_state, position=(.5, 64., .2),
            velocity_blocks_per_tick=(0., -.0784000015258789, .1),
        ))
        _, _, _, executor = fixture.coordinator_fixture("t110-walk-capacity")
        self.coordinator = MotionRouteCoordinator(
            active, executor, self.worker, retry_ledger=self.retry,
            computation_scope=self.coordinator.computation_scope,
            result_inbox=self.inbox, clock_ns=lambda: self.clock[0],
        )
        self.coordinator.start(fixture.frame(self.world._world, anchor.physics_state, 1))
        ledger = InputApplicationLedger(max_records=64)
        first_wait = None
        movements = []
        for elapsed in range(3):
            self.clock[0] = elapsed * 50_000_000
            decision = self.coordinator.decide(
                fixture.frame(self.world._world, anchor.physics_state, elapsed + 1),
                anchor, ledger, self.world, changed_cells=(),
                current_scope=self.coordinator.computation_scope,
            )
            self.assertIs(decision.state, ActionRouteState.RUNNING)
            if decision.action_index == 0:
                self.assertTrue(decision.submit_input)
                self.assertTrue(decision.movement.forward or decision.movement.strafe)
            else:
                self.assertEqual(decision.reason_code, "awaiting_verified_motion")
            movements.append(decision.movement)
            waits = self.retry.active_waits()
            self.assertEqual(len(waits), 1)
            if first_wait is None:
                first_wait = waits[0]
            self.assertEqual(waits[0], first_wait)
            anchor = apply_tick(anchor, self.world, ledger, decision.movement, sequence=100 + elapsed)
        self.assertTrue(any(movement.forward or movement.strafe for movement in movements))
        self.assertEqual(self.coordinator.executor.action_index, 1)
        self.assertEqual(self.worker.jobs, [])
        self.assertEqual(self.coordinator._local_attempts.failure_count, 0)

    def test_result_just_after_next_decision_waits_one_more_tick(self):
        self.submit_at(0)
        self.submit_at(1)
        self.assertEqual(self.worker.jobs, [])
        self.finish_old()
        self.assertEqual(self.worker.jobs, [])
        self.submit_at(2)
        self.assertEqual(len(self.worker.jobs), 1)
        self.assertEqual(self.worker.jobs[0].anchor.movement_tick_id, self.anchor.movement_tick_id + 2)

    def test_tick_budget_exhaustion_has_distinct_failure(self):
        self.submit_at(0)
        self.submit_at(19, clock_ns=900_000_000)
        self.assertIs(self.coordinator.executor.state, ActionRouteState.RUNNING)
        self.submit_at(20, clock_ns=950_000_000)
        self.assertEqual(self.coordinator.last_failure_reason, "motion_inbox_wait_exhausted")
        self.assertIn(self.coordinator.executor.state, {ActionRouteState.CANCELLING, ActionRouteState.CANCELLED})
        self.assertEqual(self.coordinator._local_attempts.failure_count, 0)
        self.assertEqual(self.worker.jobs, [])

    def test_clock_budget_exhaustion_has_distinct_failure(self):
        self.submit_at(0)
        self.submit_at(1, clock_ns=1_000_000_000)
        self.assertEqual(self.coordinator.last_failure_reason, "motion_inbox_wait_exhausted")
        self.assertIn(self.coordinator.executor.state, {ActionRouteState.CANCELLING, ActionRouteState.CANCELLED})

    def test_released_slot_after_budget_does_not_restart_wait(self):
        self.submit_at(0)
        self.finish_old()
        self.submit_at(20)
        self.assertEqual(self.worker.jobs, [])
        self.assertEqual(self.coordinator.last_failure_reason, "motion_inbox_wait_exhausted")

    def test_repeated_full_slots_keep_original_action_deadline(self):
        self.submit_at(0)
        self.finish_old()
        self.submit_at(1)
        self.assertEqual(len(self.worker.jobs), 1)
        self.coordinator._retire_work("test-preparation-rejected")
        self.submit_at(19, clock_ns=900_000_000)
        self.assertEqual(len(self.worker.jobs), 1)
        self.assertEqual(self.retry.active_waits()[0].started_movement_tick, self.anchor.movement_tick_id)
        self.submit_at(20, clock_ns=950_000_000)
        self.assertEqual(self.coordinator.last_failure_reason, "motion_inbox_wait_exhausted")

    def test_cancel_releases_wait_and_never_submits_after_slot_frees(self):
        self.submit_at(0)
        self.coordinator.executor.cancel()
        self.coordinator.cancel_work()
        self.assertEqual(self.retry.active_waits(), ())
        self.finish_old()
        self.submit_at(1)
        self.assertEqual(self.worker.jobs, [])

    def test_other_registration_rejections_keep_failure_budget(self):
        from mc2p.motion_nav.motion_worker import MotionInboxRegistration
        with patch.object(self.inbox, "register", return_value=MotionInboxRegistration.CLOSED):
            self.submit_at(0)
        self.assertEqual(self.coordinator._local_attempts.failure_count, 1)
        self.assertEqual(self.retry.active_waits(), ())
        self.assertEqual(self.coordinator.last_failure_reason, "motion_inbox_capacity_exhausted")

    def test_registration_reports_duplicate_retired_capacity_and_closed(self):
        from mc2p.motion_nav.motion_worker import MotionInboxRegistration
        inbox = MotionResultInbox(max_results=1)
        self.addCleanup(inbox.close)
        first, second = self.old
        self.assertIs(inbox.register(first), MotionInboxRegistration.REGISTERED)
        self.assertIs(inbox.register(first), MotionInboxRegistration.ALREADY_REGISTERED)
        self.assertIs(inbox.register(second), MotionInboxRegistration.RESULTS_FULL)
        inbox.mark_submitted(first)
        inbox.retire(first)
        self.assertIs(inbox.register(first), MotionInboxRegistration.RETIRED_IDENTITY)
        inbox.close()
        self.assertIs(inbox.register(second), MotionInboxRegistration.CLOSED)
        self.assertIs(self.inbox.register(AsyncWorkIdentity(
            first.scope, "another-owner", first.work_kind, first.subject_id, 3,
        )), MotionInboxRegistration.UNFINISHED_FULL)


if __name__ == "__main__":
    unittest.main()
