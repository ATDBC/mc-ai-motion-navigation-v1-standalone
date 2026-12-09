"""JumpUp 允许带横向速度起跳，JumpGap 保留速度方向限制。"""
from mc2p.motion_nav.motion_solver import (
    DEFAULT_AIR_TRANSITION_POLICIES,

)
from dataclasses import replace
import math
import unittest

from mc2p.motion_nav.motion_solver import (
    AirTransitionSolveRequest,
    LandingRegion,
    SolveStatus,
    check_motion_entry,
)
from mc2p.motion_nav.online_motion import CandidateExecutionWindow
from scripts.d138_continuity_baseline import continuity_metrics
from tests.motion_nav.test_b10_gap_solver import fixture
from tests.sim.continuity_courses import all_courses, course_scene
from tests.sim.runner import Scenario, run


class D138JumpUpHeadingTests(unittest.TestCase):
    def check_hill_continuity(self, name):
        course = next(course for course in all_courses() if course.name == name)
        result = run(Scenario(
            course.name, course_scene(course), course.start, course.goal,
            yaw_degrees=course.yaw_degrees, max_ticks=600,
        ))
        self.assertEqual(result.outcome, "success", result.reason)
        self.assertEqual(result.damage, 0.)
        self.assertEqual(result.violations, [])
        metrics = continuity_metrics(result.trace)
        self.assertGreater(metrics["total_jumps"], 0)
        self.assertLessEqual(
            metrics["steps_stopped"] * 3, metrics["total_jumps"], metrics,
        )

    def test_hill_pyramid_stops_before_at_most_one_third_of_jumps(self):
        self.check_hill_continuity("hill-pyramid")

    def test_hill_switchback_stops_before_at_most_one_third_of_jumps(self):
        self.check_hill_continuity("hill-switchback")

    def test_jump_gap_still_rejects_velocity_at_51_degrees(self):
        anchor, world, target, _ = fixture()
        angle = math.radians(51.)
        speed = 1.5 / 20.
        anchor = replace(anchor, physics_state=replace(
            anchor.physics_state,
            velocity_blocks_per_tick=(
                -speed * math.sin(angle),
                anchor.physics_state.velocity_blocks_per_tick[1],
                speed * math.cos(angle),
            ),
        ))
        request = AirTransitionSolveRequest(
            kind='jump_gap',
            direction=(0, 1),
            landing=LandingRegion(*target),
            execution_window=CandidateExecutionWindow(11, 12),
            max_candidates=12,
            max_ticks=20,
            policy=DEFAULT_AIR_TRANSITION_POLICIES['jump_gap'],
        )
        result = check_motion_entry(anchor, world, request)
        self.assertIsNotNone(result)
        self.assertIs(result.status, SolveStatus.NEEDS_STATE)
        self.assertEqual(result.reasons, ("entry_velocity_direction",))


if __name__ == "__main__":
    unittest.main()
