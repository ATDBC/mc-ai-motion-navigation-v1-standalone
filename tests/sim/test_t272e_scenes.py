"""Fixture checks for the controlled long-wall comparisons."""

import math
import unittest
from types import SimpleNamespace
from unittest.mock import patch

from mc2p.motion_nav.geometry import QueryStatus
from mc2p.motion_nav.support_surfaces import query_support_surfaces
from mc2p.motion_nav.world_model import ObservationStamp, WorldKnowledge, WorldSessionId
from tests.sim.backend import Scene
from tests.sim.maze_scenes import long_wall_scene
from tests.sim.t272e_scenes import (
    enclosure_failure_evidence, load_scene, seed_enclosed_start, wall_distance_baseline,
)


class WallSceneTests(unittest.TestCase):
    def test_fabric_long_wall_uses_exact_terrain_and_world_coordinates(self):
        from scripts.exploration_fabric_runtime import build_fixture

        fabric = build_fixture('long-wall')
        scene, start, goal, yaw, *_ = load_scene('long-wall-fabric')
        self.assertEqual((scene, start, goal, yaw), (fabric.scene, fabric.start, fabric.goal, fabric.yaw_degrees))
        self.assertEqual(scene.solids[(fabric.bounds[0][0], int(start[1]) - 1, fabric.bounds[2][0])],
                         'minecraft:stone')

    def test_true_opening_moves_to_the_goal_side_without_changing_endpoints(self):
        original, start, goal, *_ = load_scene("long-wall")
        mirrored, new_start, new_goal, *_ = load_scene("long-wall-near-opening")
        self.assertEqual((start, goal), (new_start, new_goal))
        self.assertEqual(original.volume, mirrored.volume)
        self.assertEqual(len(original.solids), len(mirrored.solids))
        for y in (64, 65, 66):
            self.assertNotIn((32, y, 5), original.solids)
            self.assertIn((32, y, 79), original.solids)
            self.assertIn((32, y, -16), mirrored.solids)
            self.assertIn((32, y, 57), mirrored.solids)
            self.assertNotIn((32, y, 58), mirrored.solids)

    def test_south_goal_is_on_original_floor_and_includes_near_end_column(self):
        original, *_ = load_scene("long-wall")
        moved, _start, goal, *_ = load_scene("long-wall-south-goal")
        source, *_ = long_wall_scene()
        x, y, z = map(math.floor, goal)
        self.assertEqual(source.solids[(x, y - 1, z)], "minecraft:stone")
        self.assertNotIn((x, y, z), source.solids)
        self.assertNotIn((x, y + 1, z), source.solids)
        self.assertEqual(original, moved)
        self.assertEqual(z + 16, max(k for a, b, k in moved.solids if a == 32 and b == y))

        session = WorldSessionId("t272e-south-goal")
        facts = WorldKnowledge(session)
        stamp = ObservationStamp(session, 1, 1, "test-clock", 50_000_000)
        floor = (x, y - 1, z)
        facts.observe_blocks(stamp, {floor: source.geometry(source.solids[floor])})
        facts.confirm_air(stamp, ((x, y, z), (x, y + 1, z)))
        result = query_support_surfaces(facts.view(), x, z, y, y)
        self.assertIs(result.status, QueryStatus.FEASIBLE)
        self.assertIn(goal, (surface.position for surface in result.surfaces))

    def test_geometric_reference_accounts_for_body_width_at_the_opening(self):
        scene, start, goal, *_ = load_scene("long-wall")
        self.assertGreater(wall_distance_baseline(scene, start, goal), math.dist(start, goal))
        self.assertGreater(wall_distance_baseline(scene, start, goal),
                           wall_distance_baseline(scene, start, goal, half_width=0))


class SealedSceneTests(unittest.TestCase):
    def test_sealed_body_confirms_room_clearance_and_goal_column(self):
        scene, start, goal, *_ = load_scene("sealed-body")
        frame = SimpleNamespace(body=SimpleNamespace(position=start))
        runtime = SimpleNamespace(navigation_observation_adapter=SimpleNamespace(latest_frame=frame))
        with patch("tests.sim.t272e_scenes.seed_memory") as seed:
            self.assertIs(seed_enclosed_start(runtime, scene, goal), frame)
        supplied = [call.args[1] for call in seed.call_args_list]
        self.assertEqual([part.volume for part in supplied],
                         [((18, 22), (58, 71), (18, 22)), ((2, 2), (58, 71), (2, 2))])
        for part in supplied:
            for cell in part.air_cells():
                self.assertNotIn(cell, scene.solids)
            for cell, block in part.solids.items():
                self.assertEqual(block, scene.solids[cell])

    def test_expected_failure_requires_a_complete_wall_and_terminal_on_start_side(self):
        for name in ("sealed-body", "sealed-goal"):
            with self.subTest(name=name):
                scene, start, goal, *_ = load_scene(name)
                self.assertTrue(enclosure_failure_evidence(scene, start, goal, start))
                self.assertIsNone(enclosure_failure_evidence(scene, start, goal, goal))
                solids = dict(scene.solids)
                for y in (64, 65, 66):
                    del solids[(18, y, 20)]
                opened = Scene(solids, scene.volume)
                self.assertIsNone(enclosure_failure_evidence(opened, start, goal, start))


if __name__ == "__main__":
    unittest.main()
