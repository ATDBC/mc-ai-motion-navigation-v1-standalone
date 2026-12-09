"""Transient inbox pressure and failed solves must not abort useful motion."""
from dataclasses import replace
import unittest
from unittest.mock import patch

from mc2p.contracts.action_v1 import MovementV1
from mc2p.motion_nav import motion_coordination
from mc2p.motion_nav.action_route_executor import ActionRouteState
from mc2p.motion_nav.motion_coordination import MotionRouteCoordinator
from mc2p.motion_nav.motion_solver import (
    SolveResult, SolveStatus, minimum_prewarm_prefix_ticks,
)
from mc2p.motion_nav.motion_worker import GapMotionSolveResult, MotionResultInbox
from tests.motion_nav.test_action_continuity_formal import _DeliveryWorker, _gap_case
from tests.motion_nav import test_d113_delivery_adaptation as delivery
from tests.motion_nav import test_d112_worker_degradation as degradation
from tests.motion_nav.test_r27_async_admission import DeferredMotionWorker, gap_owner
from tests.sim.continuity_courses import all_courses, course_scene
from tests.motion_nav.test_action_continuity_formal import observed_walk_view
from tests.sim.runner import LatencyMotionWorker, Scenario, run


class _OccupiedWorker(_DeliveryWorker):
    """Two retired requests retain their real inbox slots until completion."""

    def __init__(self):
        super().__init__(delivery_polls=2)
        self.obsolete = ()
        self.release_tick = None

    def poll_available(self):
        results = super().poll_available()
        if (self.release_tick is not None
                and self.observed_movement_tick >= self.release_tick):
            results += tuple(GapMotionSolveResult(
                identity.subject_id, identity.revision,
                SolveResult(SolveStatus.HARD_CONFLICT), 1, identity,
            ) for identity in self.obsolete)
            self.obsolete = ()
            self.release_tick = None
        return results


class D138InboxCapacityTests(unittest.TestCase):
    def test_waiting_for_verified_action_stays_neutral_on_capacity_rejection(self):
        worker = DeferredMotionWorker()
        owner, frame, anchor, world, ledger = gap_owner(worker)
        self.addCleanup(owner.result_inbox.close)
        with patch.object(owner.result_inbox, "register", return_value=False):
            decision = owner.decide(frame, anchor, ledger, world, changed_cells=(),
                                    current_scope=owner.computation_scope)
        self.assertIs(owner.executor.state, ActionRouteState.RUNNING)
        self.assertIs(decision.state, ActionRouteState.RUNNING)
        self.assertTrue(decision.requires_verified_motion)
        self.assertEqual(decision.movement, MovementV1())
        self.assertEqual(worker.jobs, [])

    def run_occupied(self, release_after):
        worker = _OccupiedWorker()
        register = MotionResultInbox.register
        rejections, decisions = [], []
        seeded = False
        decide = MotionRouteCoordinator.decide

        def occupied(inbox, identity):
            nonlocal seeded
            if not seeded:
                seeded = True
                worker.obsolete = tuple(replace(identity, subject_id=f"obsolete-{i}")
                                        for i in range(2))
                for old in worker.obsolete:
                    self.assertTrue(register(inbox, old))
                    inbox.mark_submitted(old)
                    inbox.retire(old)
                if release_after is not None:
                    worker.release_tick = worker.observed_movement_tick + release_after
            accepted = register(inbox, identity)
            if not accepted:
                rejections.append(worker.observed_movement_tick)
            return accepted

        def observe(owner, *args, **kwargs):
            decision = decide(owner, *args, **kwargs)
            decisions.append((args[1].movement_tick_id, decision,
                              owner.last_failure_reason))
            return decision

        with patch.object(MotionResultInbox, "register", occupied), patch.object(
                MotionRouteCoordinator, "decide", observe):
            result = run(_gap_case(), motion_factory=lambda: worker)
        return result, worker, rejections, decisions

    def test_temporary_full_inbox_keeps_task_and_resumes_after_real_completion(self):
        result, worker, rejections, decisions = self.run_occupied(1)
        self.assertTrue(rejections)
        first = next(decision for tick, decision, _ in decisions if tick == rejections[0])
        self.assertIs(first.state, ActionRouteState.RUNNING)
        if first.requires_verified_motion:
            self.assertEqual(first.movement, MovementV1())
        else:
            self.assertEqual(first.movement.forward, 1)
        self.assertEqual(result.outcome, "success", result.reason)
        self.assertTrue(worker.jobs)
        degradation.D112WorkerDegradationTests()._assert_bounded_and_safe(result)
        degradation.D112WorkerDegradationTests()._assert_no_blind_strict_start(result, worker)

    @observed_walk_view()
    def test_always_full_uses_fixed_action_wait_bound_and_retains_terminal_reason(self):
        result, worker, rejections, decisions = self.run_occupied(None)
        self.assertEqual(result.outcome, "failed", result.reason)
        self.assertEqual(result.reason, "motion_unsolvable:motion_inbox_wait_exhausted")
        # Each candidate shares this action's first capacity-wait deadline.
        # The 20-tick / one-second allowance ends before a twenty-first
        # registration attempt; unfinished obsolete work never frees a slot.
        self.assertEqual(rejections, list(range(rejections[0], rejections[0] + 20)))
        exhausted = next(tick for tick, _, reason in decisions
                         if reason == "motion_inbox_wait_exhausted")
        self.assertEqual(exhausted - rejections[0], 20)
        self.assertTrue(all(reason == "motion_inbox_wait" and decision.state is ActionRouteState.RUNNING
                            for tick, decision, reason in decisions if rejections[0] <= tick < exhausted))
        self.assertEqual(worker.jobs, [])
        self.assertTrue(all(reason == "motion_inbox_wait_exhausted"
                            for tick, _, reason in decisions if tick >= exhausted))
        degradation.D112WorkerDegradationTests()._assert_bounded_and_safe(result)
        degradation.D112WorkerDegradationTests()._assert_no_blind_strict_start(result, worker)

    def test_fast_failed_new_subject_cannot_shrink_next_success_start_margin(self):
        # Use the existing delivery fixture, but a full SOLVE on a new subject.
        fixture = delivery.DeliveryEstimateTests()
        fixture.setUp()
        owner = fixture.owner
        owner._solve_basis_job.operation = motion_coordination.MotionJobOperation.SOLVE
        owner._delivery_identity = replace(fixture.identity, subject_id="previous-action")
        for status in (SolveStatus.NEEDS_STATE, SolveStatus.NO_SOLUTION_WITHIN_SEARCH,
                       SolveStatus.HARD_CONFLICT):
            with self.subTest(status=status):
                result = replace(fixture.result, solve_result=SolveResult(status))
                fixture.sample(result, delay=1)
                self.assertEqual(owner._delivery_ticks, 4)
                self.assertEqual(owner._delivery_identity.subject_id, "previous-action")

        # The next real request uses the retained estimate to predict preparation.
        from mc2p.motion_nav.motion_worker import _execute_job
        worker = DeferredMotionWorker()
        coordinator, frame, anchor, world, ledger = gap_owner(worker)
        self.addCleanup(coordinator.result_inbox.close)
        coordinator._delivery_ticks = owner._delivery_ticks
        coordinator.decide(frame, anchor, ledger, world, changed_cells=(),
                           current_scope=coordinator.computation_scope)
        job = worker.jobs[-1]
        solved = _execute_job(job)
        self.assertIs(solved.solve_result.status, SolveStatus.SOLVED)
        delivery_tick = anchor.movement_tick_id + 3
        self.assertGreaterEqual(solved.solve_result.proof.execution_window.earliest_start_tick
                                - (delivery_tick + 1), 1)

    def test_all_min3_modeled_background_route_is_not_cancelled(self):
        # Exercise the policy seam after T32 moved per-kind rules into the solver.
        # Raise every kind to at least three ticks; retain any larger product margin.
        def at_least_three(kind):
            return max(3, minimum_prewarm_prefix_ticks(kind))

        course = next(c for c in all_courses() if c.name == "down-then-gap")
        with patch.object(motion_coordination, "minimum_prewarm_prefix_ticks",
                          side_effect=at_least_three) as policy:
            result = run(Scenario(course.name, course_scene(course), course.start, course.goal,
                                  yaw_degrees=course.yaw_degrees, max_ticks=600),
                         motion_factory=LatencyMotionWorker)
        self.assertIn(unittest.mock.call('jump_gap'), policy.call_args_list)
        self.assertNotIn(unittest.mock.call('jump_up'), policy.call_args_list)
        self.assertNotEqual(result.outcome, "cancelled", result.reason)
        self.assertIn(result.outcome, {"success", "failed"}, result.reason)
        self.assertTrue(result.reason)
        degradation.D112WorkerDegradationTests()._assert_bounded_and_safe(result)


if __name__ == "__main__":
    unittest.main()
