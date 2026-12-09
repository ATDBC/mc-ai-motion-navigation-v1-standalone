"""只检查扰动量尺的定义和计数，不运行模拟矩阵。"""
import unittest
from dataclasses import replace

from scripts.d142_disturbance_matrix import (
    disturbance_impulse, disturbance_ticks, phase_of, summarize_rows,
    can_recover,
)
from scripts.d142_classify_runs import category_of
from tests.sim.backend import CalculatorBackend, Scene


class DisturbanceMatrixTests(unittest.TestCase):
    def test_light_push_on_flat_is_recoverable(self):
        scene = Scene({(x, 63, z): "minecraft:stone"
                       for x in range(-3, 4) for z in range(-3, 4)},
                      ((-6, 6), (52, 80), (-6, 6)))
        backend = CalculatorBackend([0], scene, (.5, 64., .5))
        state = replace(backend.state, velocity_blocks_per_tick=(.15, -.0784, 0.))
        self.assertTrue(can_recover(state, backend.world, 0.))

    def test_outward_knock_off_suspended_narrow_path_is_unrecoverable(self):
        scene = Scene({(0, 63, z): "minecraft:stone" for z in range(-3, 4)},
                      ((-6, 6), (52, 80), (-6, 6)))
        backend = CalculatorBackend([0], scene, (1.29, 64., .5))
        state = replace(backend.state, velocity_blocks_per_tick=(.4, .36, 0.))
        self.assertFalse(can_recover(state, backend.world, 0.))

    def test_fall_damage_uses_remaining_budget_and_impulse_tick_damage(self):
        scene = Scene({(x, 63, z): "minecraft:stone"
                       for x in range(-3, 4) for z in range(-3, 4)},
                      ((-6, 6), (52, 80), (-6, 6)))
        backend = CalculatorBackend([0], scene, (.5, 64., .5))
        falling = replace(backend.state, position=(.5, 64.2, .5), on_ground=False,
                          fall_distance_blocks=3.2, velocity_blocks_per_tick=(0., -.3, 0.))
        self.assertFalse(can_recover(falling, backend.world, 0.))
        self.assertTrue(can_recover(falling, backend.world, 1.))
        self.assertFalse(can_recover(backend.state, backend.world, 0., initial_damage=1.))

    def test_cross_check_lists_successes_even_when_success_category_wins(self):
        row = dict(course="edge", disturbance="knock-right", tick=11, phase="walk",
                   applied=True, outcome="success", damage=0., damage_budget=0.,
                   violations={"count": 0}, recoverable=False, reason="done")
        row["category"] = category_of(row)
        summary = summarize_rows([row])
        self.assertEqual(summary["totals"]["categories"]["success"], 1)
        check = summary["recoverability_cross_check"]
        self.assertEqual(check["runs"], [dict(course="edge", disturbance="knock-right", tick=11)])
        self.assertTrue(check["exceeds_ten_percent"])

    def test_category_order_and_unknown_recoverability(self):
        row = dict(outcome="success", damage=0., damage_budget=0.,
                   violations={"count": 0}, recoverable=False)
        self.assertEqual(category_of(row), "success")
        self.assertEqual(category_of(dict(row, outcome="exception")), "harness")
        self.assertEqual(category_of(dict(row, outcome="timeout")), "harness")
        self.assertEqual(category_of(dict(row, damage=1.)), "unrecoverable")
        self.assertEqual(category_of(dict(row, damage=1., recoverable=None)), "reached_harmed")
        self.assertEqual(category_of(dict(row, violations={"count": 1}, recoverable=True)),
                         "reached_harmed")
        self.assertEqual(category_of(dict(row, outcome="failed", recoverable=None)),
                         "handling_failure")

    def test_minecraft_left_and_normalized_diagonal(self):
        self.assertEqual(disturbance_impulse((0, 64, 0), (0, 64, 10), "light-left"),
                         (.15, 0., 0.))
        self.assertEqual(disturbance_impulse((0, 64, 0), (10, 64, 0), "knock-right"),
                         (0., .36, .4))
        impulse = disturbance_impulse((0, 0, 0), (3, 100, 4), "light-fwd")
        self.assertAlmostEqual(impulse[0], .09)
        self.assertAlmostEqual(impulse[2], .12)

    def test_phase_and_tick_boundaries(self):
        for kind, grounded, expected in (
            ("Walk", True, "walk"), ("Walk", False, "other"),
            ("JumpUp", True, "air-entry"), ("JumpGap", False, "airborne"),
            ("ControlledDrop", False, "airborne"), ("Step", True, "step"),
            ("WalkSegment", True, "walk"), ("JumpUpSegment", True, "air-entry"),
            ("ControlledDropSegment", False, "airborne"), ("StepSegment", False, "step"),
            (None, True, "other"),
        ):
            self.assertEqual(phase_of({"action_kind": kind, "on_ground": grounded}), expected)
        self.assertEqual(disturbance_ticks(22), [5, 11, 17])
        self.assertEqual(disturbance_ticks(9), [])

    def test_summary_excludes_unapplied_from_success_rate(self):
        base = dict(course="flat", phase="walk", disturbance="late", applied=True,
                    outcome="success", reason="done", extra_ticks=2, over_budget=False,
                    tick=5, damage=0., damage_budget=0., violations={"count": 0}, recoverable=None)
        rows = [base, dict(base, extra_ticks=6, over_budget=True),
                dict(base, outcome="failed", reason="blocked", extra_ticks=None),
                dict(base, applied=False, extra_ticks=0),
                dict(base, outcome="exception"),
                dict(base, outcome="failed", recoverable=False)]
        for row in rows:
            row["category"] = category_of(row)
        summary = summarize_rows(rows)
        group = summary["by_course"][0]
        self.assertEqual((group["runs"], group["successes"], group["unapplied"]), (6, 2, 1))
        self.assertEqual(group["success_rate"], 2 / 4)
        self.assertEqual(group["recoverable_success_rate"], 2 / 3)
        self.assertEqual(group["categories"], dict(harness=1, success=3, unrecoverable=1,
                                                   reached_harmed=0, handling_failure=1))
        self.assertEqual(summary["failure_reasons"], [dict(reason="blocked", count=1,
                         samples=[dict(course="flat", disturbance="late", tick=5)])])


if __name__ == "__main__":
    unittest.main()
