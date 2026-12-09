"""T326 geometry and formal-vision checks for the shared Fabric fixtures."""
import unittest

from scripts.exploration_fabric_cli import SCENE_NAMES
from scripts.exploration_fabric_runtime import build_fixture
from scripts.exploration_gauge import load_scene as gauge_scene
from tests.sim.native_vision import NativeVisionBackend
from tests.sim.t287_scenes import load_scene as t287_scene


class HiddenMaterialFixtureTests(unittest.TestCase):
    def _observed_positions(self, fixture, *, pose=None, yaw=None):
        position = fixture.start if pose is None else pose
        direction = fixture.yaw_degrees if yaw is None else yaw
        backend = NativeVisionBackend([0], fixture.scene, position,
                                      yaw_degrees=direction, full_view_air=True)
        self.addCleanup(backend.close)
        blocks, _ = backend.sense(position, 1.62, direction, 0.)
        return {block.position for block in blocks}

    def test_original_half_step_keeps_the_existing_geometry_and_pose(self):
        name = "t287-half-step"
        self.assertIn(name, SCENE_NAMES)
        original, start, goal, yaw, *_ = t287_scene(name)
        fixture = build_fixture(name, offset=(0, 0, 0))
        self.assertEqual((fixture.start, fixture.goal, fixture.yaw_degrees), (start, goal, yaw))
        self.assertEqual({p: fixture.scene.solids[p] for p in original.solids}, original.solids)
        self.assertEqual(gauge_scene(name)[:4],
                         (fixture.scene, fixture.start, fixture.goal, fixture.yaw_degrees))

    def test_turn_arms_swap_only_substrate_and_share_gauge_geometry(self):
        stone = build_fixture("t326-turn-stone", offset=(0, 0, 0))
        ice = build_fixture("t326-turn-ice", offset=(0, 0, 0))
        self.assertEqual(stone.scene.solids.keys(), ice.scene.solids.keys())
        self.assertEqual((stone.start, stone.goal), (ice.start, ice.goal))
        self.assertEqual(stone.start, (.5, 64.5, 6.5))
        self.assertEqual(stone.goal[1], 64.)
        self.assertNotIn((26, 64, 17), stone.scene.solids)
        changed = {p for p, material in ice.scene.solids.items()
                   if material != stone.scene.solids[p]}
        self.assertGreater(len(changed), 50)
        for x, y, z in changed:
            self.assertEqual(y, 63)
            self.assertEqual(stone.scene.solids[x, y, z], "minecraft:stone")
            self.assertEqual(ice.scene.solids[x, y, z], "minecraft:blue_ice")
            self.assertEqual(ice.scene.solids[x, y + 1, z],
                             "minecraft:smooth_stone_slab[type=bottom]")
        for fixture in (stone, ice):
            self.assertEqual(gauge_scene(fixture.name)[:4],
                             (fixture.scene, fixture.start, fixture.goal, fixture.yaw_degrees))
            observed = self._observed_positions(fixture)
            self.assertIn((0, 64, 6), observed)
            self.assertIn((0, 64, 7), observed)
            self.assertNotIn((0, 63, 6), observed)
            self.assertNotIn((0, 63, 7), observed)

    def test_pit_entry_variants_keep_the_same_edge_and_ice(self):
        safe = build_fixture("t326-pit-safe", offset=(0, 0, 0))
        danger = build_fixture("t326-pit-danger", offset=(0, 0, 0))
        self.assertEqual(safe.scene, danger.scene)
        self.assertEqual(safe.goal, danger.goal)
        self.assertEqual(safe.goal, (12.5, 64., 14.5))
        goal_floor = (12, 63, 14)
        for fixture in (safe, danger):
            self.assertEqual(gauge_scene(fixture.name)[:4],
                             (fixture.scene, fixture.start, fixture.goal, fixture.yaw_degrees))
            self.assertNotIn(goal_floor, self._observed_positions(fixture))
        self.assertIn(goal_floor, self._observed_positions(
            danger, pose=(2.74, 64.5, 13.777), yaw=-90.))
        self.assertEqual(safe.scene.solids[8, 63, 14], "minecraft:blue_ice")
        self.assertIn((8, 64, 14), safe.scene.solids)
        self.assertEqual(safe.scene.solids[9, 63, 14], "minecraft:stone")
        self.assertEqual(safe.scene.solids[goal_floor], "minecraft:stone")
        self.assertNotIn((9, 64, 14), safe.scene.solids)
        self.assertIn((14, 63, 14), safe.scene.solids)
        self.assertNotIn((15, 63, 14), safe.scene.solids)
        self.assertEqual(safe.start, (-5.5, 64., 14.5))
        self.assertEqual(danger.start, (.5, 64., 1.5))
        observed = self._observed_positions(safe)
        self.assertIn((-6, 63, 14), observed)
        self.assertIn((-2, 64, 14), observed)
        self.assertNotIn((0, 63, 14), observed)
        self.assertEqual(safe.scene.solids[3, 63, 15], "minecraft:blue_ice")
        self.assertNotIn((3, 63, 16), safe.scene.solids)
        self.assertNotIn((3, 64, 16), safe.scene.solids)
        self.assertIn((3, 53, 16), safe.scene.solids)
