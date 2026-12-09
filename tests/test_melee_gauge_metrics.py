"""Metric event boundaries, censoring, and CLI argument validation."""
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from scripts.melee_gauge import distribution, main, metrics


class MeleeGaugeMetricsTests(unittest.TestCase):
    def result(self):
        ticks = []
        for tick, distance, moving, forward in (
            (1, 2.9, True, 1.), (2, 3.4, True, 0.),
            (3, 3.3, True, 0.), (4, 2.8, True, 1.),
            (5, 4., False, 0.),
        ):
            ticks.append({"elapsed_tick": tick, "distance": distance,
                          "velocity_blocks_per_tick": [0., 0., 0.],
                          "target_velocity_blocks_per_tick": [0., 0., .05 if moving else 0.],
                          "movement": {"forward": forward, "strafe": 0.}})
        attacks = [{"elapsed_tick": 1, "outcome": "hit", "distance_before": 2.9,
                    "distance_after": 3.3}, {"elapsed_tick": 4, "outcome": "invulnerable"}]
        return {"summary": {"report": {}}, "ticks": ticks, "attacks": attacks,
                "hits": [attacks[0]], "attack_arbitration_rejections": ["rejected"],
                "frames": [{"elapsed_tick": 2, "report": {"confirmed_hits": 1},
                            "position": [0., 64., 0.], "target": [0., 64., 3.4]}]}

    def test_physical_excursions_and_unfinished_event(self):
        row = metrics(self.result())
        self.assertEqual(row["reapproach_events"], [
            {"left_tick": 1, "returned_tick": 4, "ticks": 3}])
        self.assertEqual(row["reapproach_unfinished_since_tick"], 5)
        self.assertEqual(row["reapproach_ticks"]["max"], 3)

    def test_stall_and_starvation_have_different_populations(self):
        row = metrics(self.result())
        self.assertEqual(row["pursuit_pause_total_ticks"], 2)
        self.assertEqual(row["pursuit_pause_longest_ticks"], 2)
        self.assertEqual(row["input_starvation_ticks"], 3)
        self.assertEqual(row["first_hit_tick"], 2)
        self.assertEqual(row["first_physical_hit_tick"], 1)
        self.assertEqual((row["hits"], row["attacks"], row["misses"],
                          row["invulnerable_attacks"], row["attack_arbitration_rejections"]),
                         (1, 2, 0, 1, 1))

    def test_spacing_excludes_unfinished_last_interval_and_endpoints(self):
        row = metrics(self.result())["cooldown_spacing"]
        self.assertEqual(row["samples"], 2)
        self.assertAlmostEqual(row["mean"], 3.35)
        self.assertEqual(row["max"], 3.4)

    def test_empty_sample_is_unavailable(self):
        self.assertEqual(distribution([]), {"count": 0, "p50": None, "p95": None, "max": None})
        self.assertEqual(distribution(range(1, 21)), {"count": 20, "p50": 10, "p95": 19, "max": 20})

    def test_timing_rejects_parallel_and_determinism_modes(self):
        with patch("sys.stderr"):
            for extra in (["--workers", "2"], ["--verify-determinism"]):
                with self.assertRaises(SystemExit) as failure:
                    main(["--measure", "--output", "unused", *extra])
                self.assertEqual(failure.exception.code, 2)

    def test_driver_exception_is_repeated_and_next_scenario_runs(self):
        def run(name):
            failed = name == "still"
            return {"exception": {"type": "ContractViolation"} if failed else None,
                    "metrics": {"reason": "driver_exception" if failed else "target_dead",
                                "report": {"reason": "pursuing" if failed else "target_dead"}}}
        with TemporaryDirectory() as directory, patch("scripts.melee_gauge.run_one", side_effect=run) as runner:
            status = main(["--scenarios", "still", "walk_1_0", "--output", directory,
                           "--verify-determinism"])
            self.assertEqual(status, 0)
            self.assertEqual([call.args[0] for call in runner.call_args_list],
                             ["still", "still", "walk_1_0", "walk_1_0"])
            rows = json.loads((Path(directory) / "summary.json").read_text(encoding="utf-8"))
            self.assertEqual([r["reason"] for r in rows], ["driver_exception", "target_dead"])
            checks = json.loads((Path(directory) / "determinism.json").read_text(encoding="utf-8"))
            self.assertTrue(all(r["all_fields_equal"] for r in checks))

    def test_timing_keeps_exception_frame_and_continues(self):
        sample = {"timings_ns": [{"driver_preparation_and_bookkeeping_ns": 7}],
                  "exception": {"type": "ContractViolation"}, "timing_definition": "test"}
        with TemporaryDirectory() as directory, patch("scripts.melee_gauge.run_scenario", return_value=sample) as runner:
            self.assertEqual(main(["--scenarios", "still", "walk_1_0", "--output", directory,
                                   "--measure"]), 0)
            self.assertEqual(runner.call_count, 2)
            rows = json.loads((Path(directory) / "timings.json").read_text(encoding="utf-8"))
            self.assertEqual(set(rows), {"still", "walk_1_0"})
            self.assertEqual(rows["still"]["ns"]["max"], 7)
            self.assertEqual(rows["still"]["exception"]["type"], "ContractViolation")


if __name__ == "__main__":
    unittest.main()
