"""Verification tests for procedural natural mountain-climbing exploration scenes."""
from __future__ import annotations

import json
import math
from pathlib import Path
import unittest

from scripts.exploration_fabric_cli import SCENE_NAMES
from scripts.exploration_fabric_runtime import build_fixture, simulation_scene
from scripts.exploration_gauge import load_scene
from tests.sim.mountain_scenes import (
    MOUNTAIN_META_BY_ID,
    MOUNTAIN_SCENE_NAMES,
    mountain_scene,
    reference_walk_climb_path,
)

_FACTS_PATH = Path(__file__).resolve().parents[2] / "config/motion-navigation/block-motion-facts-1_21.json"


class MountainScenesTest(unittest.TestCase):
    def test_all_mountains_registered_reachable_and_require_frequent_turns(self):
        blocks_catalog = json.loads(_FACTS_PATH.read_text(encoding="utf-8"))["blocks"]
        self.assertEqual(len(MOUNTAIN_SCENE_NAMES), 3)
        for name in MOUNTAIN_SCENE_NAMES:
            with self.subTest(scene=name):
                self.assertIn(name, SCENE_NAMES)
                scene, start, goal, yaw = mountain_scene(name)
                meta = MOUNTAIN_META_BY_ID[name]
                self.assertEqual(round(goal[1] - start[1]), meta.elevation_gain)
                # Summit must start outside the 16-block vision radius.
                self.assertGreater(math.dist(start, goal), 16.0)
                # Every block must exist in the official motion-facts catalog, and leaves must be persistent.
                for block_id in set(scene.solids.values()):
                    base = block_id.split("[", 1)[0]
                    self.assertIn(base, blocks_catalog, f"block {block_id} missing from motion facts")
                    if "leaves" in base:
                        self.assertIn("persistent=true", block_id)
                ref = reference_walk_climb_path(scene, start, goal)
                self.assertTrue(ref["reachable"], f"{name} must be reachable by walk/jump_up/drop")
                self.assertGreaterEqual(ref["jump_ups"], meta.elevation_gain)
                self.assertGreaterEqual(ref["turns"], 18, f"{name} should require frequent heading changes")
                self.assertLessEqual(ref["max_straight_jump"], 3, f"{name} should not be a long straight staircase")
                for direction, count in ref["jump_dirs"].items():
                    self.assertGreater(count, 0, f"{name} should climb in all 4 directions, missing {direction}")

    def test_fabric_fixture_and_gauge_load_cleanly_with_flush_floor(self):
        for idx, name in enumerate(MOUNTAIN_SCENE_NAMES):
            with self.subTest(scene=name):
                sim_scene, sim_start, sim_goal = simulation_scene(name)
                self.assertEqual(sim_scene.volume[1][0], 63)
                fixture = build_fixture(name, index=idx)
                self.assertLessEqual(fixture.forceload_chunks, 256)
                # Outer padded floor must sit flush with the start meadow (y = 63 + offset_y).
                outer_floor_y = 63 + fixture.offset[1]
                self.assertIn((fixture.bounds[0][0], outer_floor_y, fixture.bounds[2][0]), fixture.scene.solids)
                self.assertNotIn((fixture.bounds[0][0], outer_floor_y + 1, fixture.bounds[2][0]), fixture.scene.solids)
                gauge_scene, g_start, g_goal, *_ = load_scene(name)
                self.assertEqual(g_start, sim_start)
                self.assertEqual(g_goal, sim_goal)
                self.assertGreater(len(gauge_scene.solids), len(sim_scene.solids))


if __name__ == "__main__":
    unittest.main()
