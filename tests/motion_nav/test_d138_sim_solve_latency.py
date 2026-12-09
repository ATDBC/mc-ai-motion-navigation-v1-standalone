"""模型耗时只影响结果送达；默认模拟和生产 FIFO 边界保持可查。"""
from mc2p.motion_nav.motion_solver import (
    DEFAULT_AIR_TRANSITION_POLICIES,

)
from dataclasses import replace
import unittest
from unittest.mock import patch

from mc2p.motion_nav import physics_1_21
from mc2p.motion_nav.async_work import AsyncComputationScope, AsyncWorkIdentity, AsyncWorkKind
from mc2p.motion_nav.motion_solver import AirTransitionSolveRequest, LandingRegion
from mc2p.motion_nav.motion_worker import GapMotionSolveJob, MotionResultInbox, _execute_job
from mc2p.motion_nav.online_motion import CandidateExecutionWindow
from scripts.d138_continuity_baseline import result_metrics
from tests.motion_nav.test_b10_gap_solver import fixture
from tests.sim.continuity_courses import all_courses, course_scene
from tests.sim.runner import InlineMotionWorker, LatencyMotionWorker, Scenario, run


class D138SimSolveLatencyTests(unittest.TestCase):
    def test_default_flat_matches_explicit_inline(self):
        course = all_courses()[0]
        scenario = Scenario(course.name, course_scene(course), course.start, course.goal, max_ticks=600)
        default = result_metrics(run(scenario))
        self.assertEqual(default, result_metrics(run(scenario, motion_factory=InlineMotionWorker)))
        self.assertTrue(default["goal_reached"])
        self.assertEqual(default["stop_events"], [])

    def test_fifo_and_retired_request_still_occupies_worker(self):
        anchor, world, target, _ = fixture()
        scope = AsyncComputationScope(anchor.session.value, "task", 1)
        first_identity = AsyncWorkIdentity(scope, "owner", AsyncWorkKind.MOTION_SOLVE, "first", 1)
        first = GapMotionSolveJob("first", 1, anchor, world,
                                  AirTransitionSolveRequest(
                                      'jump_gap',
                                      (0, 1),
                                      LandingRegion(*target),
                                      CandidateExecutionWindow(11, 12),
                                      max_candidates=12,
                                      max_ticks=20,
                                      policy=DEFAULT_AIR_TRANSITION_POLICIES['jump_gap'],
                                  ), first_identity)
        second_identity = replace(first_identity, subject_id="second")
        second = replace(first, connection_id="second", work_identity=second_identity)
        results = {job.connection_id: _execute_job(job) for job in (first, second)}
        worker = LatencyMotionWorker()
        self.addCleanup(worker.close)
        inbox = MotionResultInbox()
        self.addCleanup(inbox.close)
        self.assertTrue(inbox.register(first_identity))
        self.assertTrue(inbox.register(second_identity))

        def solve(job):
            for _ in range(1000):
                physics_1_21.step()
            return results[job.connection_id]

        # 1000 * .11 = 110 ms. First starts at 500 ms and finishes at
        # 610 ms (delivery 14); second queues at 550 ms, starts at 610 ms
        # and finishes at 720 ms (delivery 16), even though first is retired.
        with patch.object(physics_1_21, "step", return_value=None), patch(
                "mc2p.motion_nav.motion_worker._execute_job", side_effect=solve):
            worker.observe_simulated_movement_tick(10)
            self.assertTrue(worker.submit(first))
            inbox.retire(first_identity)
            worker.observe_simulated_movement_tick(11)
            self.assertTrue(worker.submit(second))
            self.assertFalse(worker.submit(second))
        first_row, second_row = worker.solve_requests
        self.assertEqual(first_row["submit_tick"], 10)
        self.assertEqual(first_row["start_ms"], 500.)
        self.assertEqual(first_row["completion_ms"], 610.)
        self.assertEqual(first_row["delivery_tick"], 14)
        self.assertEqual(second_row["submit_tick"], 11)
        self.assertEqual(second_row["start_ms"], 610.)
        self.assertEqual(second_row["completion_ms"], 720.)
        self.assertEqual(second_row["delivery_tick"], 16)
        self.assertEqual([row["physics_steps"] for row in worker.solve_requests], [1000, 1000])
        worker.observe_simulated_movement_tick(13)
        self.assertEqual(worker.poll_available(), ())
        worker.observe_simulated_movement_tick(14)
        self.assertEqual(worker.poll_available(), (results["first"],))
        worker.observe_simulated_movement_tick(15)
        self.assertEqual(worker.poll_available(), ())
        worker.observe_simulated_movement_tick(16)
        self.assertEqual(worker.poll_available(), (results["second"],))

    def test_modeled_course_waits_for_verified_motion(self):
        # The production fixes leave little waiting at the calibrated cost, so a
        # ten-times slower model checks that late results do produce waits.
        class SlowLatencyMotionWorker(LatencyMotionWorker):
            PHYSICS_STEP_US = 1_100

        course = next(course for course in all_courses() if course.name == "down-then-gap")
        worker = SlowLatencyMotionWorker()
        result = run(Scenario(course.name, course_scene(course), course.start, course.goal,
                              yaw_degrees=course.yaw_degrees, max_ticks=600),
                     motion_factory=lambda: worker)
        self.assertTrue(any(row["session_reason"] == "awaiting_verified_motion"
                            for row in result.trace))
        self.assertTrue(worker.solve_requests)
        self.assertTrue(any(row["physics_steps"] > 0 for row in worker.solve_requests))


if __name__ == "__main__":
    unittest.main()
