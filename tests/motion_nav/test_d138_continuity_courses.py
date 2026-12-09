"""D138 地形转写与连续性量尺的少量行为检查。"""
import math
from collections import deque
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from scripts import d138_continuity_baseline as baseline
from scripts.d138_continuity_baseline import continuity_metrics, result_metrics
from tests.sim.backend import SLAB_ID
from tests.sim.continuity_courses import all_courses, course_scene
from tests.sim.runner import Scenario, run


class D138ContinuityCoursesTests(unittest.TestCase):
    def test_course_support_and_mountain_heights(self):
        courses = all_courses()
        self.assertEqual(len(courses), 17)
        for course in courses:
            with self.subTest(course=course.name):
                scene = course_scene(course)
                for position in (course.start, course.goal):
                    x, y, z = position
                    self.assertIn((math.floor(x), math.floor(y) - 1, math.floor(z)), scene.solids)
        by_name = {course.name: course for course in courses}
        self.assertEqual(by_name["hill-switchback"].heights[(2, 1)], 67)
        self.assertEqual(by_name["hill-switchback"].heights[(0, 5)], 71)
        self.assertEqual(by_name["hill-pyramid"].heights[(1, 5)], 68)

    def test_new_courses_cover_requested_transitions_and_budget(self):
        courses = all_courses()
        self.assertEqual([c.name for c in courses[10:]], [
            "hill-descent", "up-down-alternate", "long-mixed", "drop-2",
            "drop-4-budget", "irregular-field", "slab-steps"])
        by_name = {c.name: c for c in courses}
        ascent, descent = by_name["hill-switchback"], by_name["hill-descent"]
        self.assertEqual(descent.heights, ascent.heights)
        self.assertEqual((descent.start, descent.goal), (ascent.goal, ascent.start))
        alternate = by_name["up-down-alternate"]
        rows = [alternate.heights[0, z] for z in range(19)]
        changes = [b-a for a, b in zip(rows, rows[1:]) if a != b]
        self.assertEqual(changes, [1, -1] * 4)
        mixed = by_name["long-mixed"]
        self.assertEqual([mixed.heights.get((0, z)) for z in range(31)],
                         [63]*5 + [64]*3 + [65]*3 + [None] + [65]*3 + [64]*3
                         + [None] + [64]*3 + [None] + [64]*3 + [65]*5)
        for name, drop, budget in (("drop-2", 2, 0), ("drop-4-budget", 4, 2)):
            course = by_name[name]
            self.assertEqual(course.start[1] - course.goal[1], drop)
            self.assertEqual(course.damage_budget, budget)
            self.assertGreater(course.goal[2], 8)
        self.assertTrue(all(c.damage_budget == 0 for c in courses if c.name != "drop-4-budget"))

    def test_seeded_irregular_field_is_connected_with_bounded_height_changes(self):
        course = next(c for c in all_courses() if c.name == "irregular-field")
        self.assertEqual(course.heights, next(c for c in all_courses() if c.name == course.name).heights)
        self.assertEqual(len(course.heights), 9 * 15)
        self.assertEqual(set(course.heights.values()), {63, 64, 65, 66})
        seen, queue = set(), deque([(0, 0)])
        while queue:
            cell = queue.popleft()
            if cell in seen:
                continue
            seen.add(cell)
            x, z = cell
            for other in ((x-1, z), (x+1, z), (x, z-1), (x, z+1)):
                if other in course.heights:
                    self.assertLessEqual(abs(course.heights[cell] - course.heights[other]), 1)
                    if other not in seen:
                        queue.append(other)
        self.assertEqual(seen, set(course.heights))
        self.assertEqual((course.start[2], course.goal[2]), (.5, 14.5))

    def test_slab_steps_have_six_half_block_rises_and_explicit_bottom_states(self):
        course = next(c for c in all_courses() if c.name == "slab-steps")
        scene = course_scene(course)
        surfaces = []
        for z in range(17):
            y = course.heights[0, z]
            block = scene.solids[0, y, z]
            surface = (y + max(b.max_y for b in scene.geometry(block).boxes)
                       if (0, z) in course.top_slabs else y+1)
            surfaces.append(surface)
            if (0, z) in course.top_slabs:
                self.assertEqual(block, SLAB_ID + "[type=bottom]")
        self.assertEqual([b-a for a, b in zip(surfaces, surfaces[1:]) if a != b], [.5]*6)

    def test_baseline_passes_course_damage_budget_to_scenario(self):
        root = Path(baseline.ROOT) / '.tmp/codex-T35'
        root.mkdir(parents=True, exist_ok=True)
        with tempfile.TemporaryDirectory(dir=root) as directory, \
                patch.object(baseline, 'run') as execute, patch.object(
                    baseline, 'result_metrics', return_value=dict(
                        outcome='success', ticks=1, goal_reached=True, reason='test')):
            self.assertEqual(baseline.main(['--course', 'drop-4-budget', '--output', directory]), 0)
            self.assertEqual(execute.call_args.args[0].damage_points, 2.)

    def test_short_stops_and_jump_attribution(self):
        def row(tick, speed=.1, jump=False, ground=True, **changes):
            return {"movement_tick": tick, "position": (0., 64., tick * .1),
                    "velocity": (0., 0., speed), "on_ground": ground,
                    "source_bound": True, "goal_satisfied": False,
                    "driver_state": "running", "action_kind": "JumpUpSegment",
                    "controller_phase": "strict_preparation",
                    "sampled_input": {"jump": jump, "forward": 0, "strafe": 0}, **changes}

        trace = [row(1, 0, sampled_input={"forward": 1}), row(2, .029), row(3, jump=True, ground=False),
                 row(4, jump=True, ground=False), row(5), row(6),
                 row(7, sampled_input={"forward": 1}),
                 row(8, jump=True, ground=False), row(9), row(10, 0),
                 row(11, .03), row(12, 0, goal_satisfied=True),
                 row(13, 0, driver_state="success"), row(14, 0, driver_state="success")]
        metrics = continuity_metrics(trace)
        self.assertEqual(metrics["stop_events"], [
            {"start_tick": 1, "end_tick": 2, "action_kind": "JumpUpSegment",
             "controller_phase": "strict_preparation", "grounded_ticks": [1, 2],
             "grounded": True}])
        self.assertEqual(metrics["grounded_stop_events"], 1)
        self.assertEqual(metrics["airborne_blocked_events"], 0)
        self.assertEqual(metrics["movement_start_tick"], 1)
        self.assertEqual(metrics["startup_wait_ticks"], 0)

        # A takeoff blocked by a step face (airborne, no horizontal speed)
        # is reported separately and does not mark the step as stopped.
        blocked = [row(1, sampled_input={"forward": 1}), row(2, jump=True, ground=False, speed=0),
                   row(3, ground=False, speed=0), row(4), row(5),
                   row(6, jump=True, ground=False)]
        blocked_metrics = continuity_metrics(blocked)
        self.assertEqual(blocked_metrics["grounded_stop_events"], 0)
        self.assertEqual(blocked_metrics["airborne_blocked_events"], 1)
        self.assertFalse(blocked_metrics["jumps"][1]["stopped_before"])
        self.assertEqual(metrics["total_jumps"], 2)
        self.assertEqual(metrics["steps_stopped"], 1)
        self.assertEqual(metrics["jumps"][0], {
            "takeoff_tick": 3, "landing_tick": 5, "action_kind": "JumpUpSegment",
            "stopped_before": True, "landing_to_next_move_ticks": 2})
        self.assertFalse(metrics["jumps"][1]["stopped_before"])
        self.assertIsNone(metrics["jumps"][1]["landing_to_next_move_ticks"])

    def test_startup_wait_is_separate_from_first_jump_stop(self):
        def row(tick, forward=0, strafe=0, speed=0, jump=False, ground=True):
            return {"movement_tick": tick, "velocity": (0., 0., speed),
                    "on_ground": ground, "source_bound": True,
                    "goal_satisfied": False, "driver_state": "running",
                    "action_kind": "JumpUpSegment", "controller_phase": "planning_wait",
                    "sampled_input": {"forward": forward, "strafe": strafe, "jump": jump}}

        waiting = [row(tick) for tick in range(1, 6)]
        metrics = continuity_metrics(waiting + [row(6, forward=1, speed=.1),
                                               row(7, forward=1, jump=True, ground=False)])
        self.assertEqual(metrics["movement_start_tick"], 6)
        self.assertEqual(metrics["startup_wait_ticks"], 5)
        self.assertEqual(metrics["grounded_stop_events"], 1)
        self.assertFalse(metrics["jumps"][0]["stopped_before"])
        self.assertEqual(metrics["steps_stopped"], 0)

        # Count only the part of a stop after movement starts for jump attribution.
        for slow_movement_ticks, stopped_before in ((1, False), (2, True)):
            with self.subTest(slow_movement_ticks=slow_movement_ticks):
                moving = [row(tick, strafe=1)
                          for tick in range(6, 6 + slow_movement_ticks)]
                takeoff = row(6 + slow_movement_ticks, strafe=1, speed=.1,
                              jump=True, ground=False)
                metrics = continuity_metrics(waiting + moving + [takeoff])
                self.assertEqual(metrics["movement_start_tick"], 6)
                self.assertEqual(metrics["startup_wait_ticks"], 5)
                self.assertEqual(metrics["jumps"][0]["stopped_before"], stopped_before)

        no_movement = continuity_metrics(waiting)
        self.assertIsNone(no_movement["movement_start_tick"])
        self.assertEqual(no_movement["startup_wait_ticks"], 5)
        self.assertEqual(no_movement["steps_stopped"], 0)
        self.assertEqual(continuity_metrics([])["startup_wait_ticks"], 0)
        isolated_slow_tick = continuity_metrics([row(1), row(2, forward=1, speed=.1)])
        self.assertEqual(isolated_slow_tick["startup_wait_ticks"], 0)

    def test_flat_reaches_goal_without_stop(self):
        course = all_courses()[0]
        result = run(Scenario(course.name, course_scene(course), course.start, course.goal,
                              max_ticks=600))
        metrics = result_metrics(result)
        self.assertTrue(metrics["goal_reached"], result.reason)
        self.assertEqual(metrics["stop_events"], [])


if __name__ == "__main__":
    unittest.main()
