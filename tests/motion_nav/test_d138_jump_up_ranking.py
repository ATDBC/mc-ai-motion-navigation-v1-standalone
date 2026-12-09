"""JumpUp 在普通台阶上应保持腾空前进和落地速度。"""
import math
import unittest

from tests.sim.continuity_courses import all_courses, course_scene
from tests.sim.runner import Scenario, run


class D138JumpUpRankingTests(unittest.TestCase):
    def test_steps_up_keeps_forward_input_and_landing_speed(self):
        course = next(course for course in all_courses() if course.name == "steps-up")
        result = run(Scenario(
            course.name, course_scene(course), course.start, course.goal,
            yaw_degrees=course.yaw_degrees, max_ticks=600,
        ))
        self.assertEqual(result.outcome, "success", result.reason)
        takeoffs = [index for index, row in enumerate(result.trace)
                    if row.get("action_kind") == "JumpUpSegment"
                    and row.get("sampled_input", {}).get("jump")
                    and (index == 0 or not result.trace[index - 1].get(
                        "sampled_input", {}).get("jump"))]
        self.assertEqual(len(takeoffs), 3)
        for index in takeoffs:
            takeoff = result.trace[index]["movement_tick"]
            landing_index = next((later for later in range(index + 1, len(result.trace))
                                  if result.trace[later].get("on_ground")), None)
            self.assertIsNotNone(landing_index, f"起跳 tick {takeoff} 未落地")
            with self.subTest(takeoff=takeoff, check="forward_input"):
                for row in result.trace[index:landing_index + 1]:
                    self.assertEqual(row["sampled_input"]["forward"], 1,
                                     f"tick {row['movement_tick']} 在腾空期松键或后退")
            with self.subTest(takeoff=takeoff, check="landing_speed"):
                velocity = result.trace[landing_index]["velocity"]
                self.assertGreaterEqual(math.hypot(velocity[0], velocity[2]), .08)


if __name__ == "__main__":
    unittest.main()
