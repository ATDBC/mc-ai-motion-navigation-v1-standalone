"""D165 material fixtures preserve topology and exercise real navigation."""
import unittest

from scripts.exploration_fabric_cli import SCENE_NAMES
from scripts.exploration_fabric_runtime import build_fixture
from tests.sim.backend import Scene
from tests.sim.native_vision import NativeVisionBackend
from tests.sim.runner import Scenario, run


class MaterialSceneTests(unittest.TestCase):
    def test_material_swaps_preserve_collision_geometry_and_anchor_gravity_blocks(self):
        for variant, stone, replacement in (
                ("t323-yard-sand", "yard-64", "minecraft:sand"),
                ("t323-scatter-gravel", "scatter-5-s1", "minecraft:gravel"),
                ("t323-dead-end-cobblestone", "dead-end", "minecraft:cobblestone")):
            with self.subTest(variant=variant):
                self.assertIn(variant, SCENE_NAMES)
                actual = build_fixture(variant, offset=(0, 0, 0))
                baseline = build_fixture(stone, offset=(0, 0, 0))
                self.assertEqual((actual.start, actual.goal, actual.bounds),
                                 (baseline.start, baseline.goal, baseline.bounds))
                self.assertEqual(set(actual.scene.solids), set(baseline.scene.solids))
                changed = set()
                for position, block in actual.scene.solids.items():
                    old_block = baseline.scene.solids[position]
                    self.assertEqual(actual.scene.geometry(block).world_boxes(position),
                                     baseline.scene.geometry(old_block).world_boxes(position))
                    if block == old_block:
                        continue
                    changed.add(position)
                    self.assertEqual(block, replacement)
                    if replacement in {"minecraft:sand", "minecraft:gravel"}:
                        x, y, z = position
                        below = actual.scene.solids[(x, y - 1, z)]
                        self.assertEqual(actual.scene.geometry(below).collision_kind, "full_cube")
                self.assertGreaterEqual(len(changed), 500)
                self.assertTrue(any(y == 63 for _, y, _ in changed))
                self.assertEqual(any(y > 63 for _, y, _ in changed), stone != "yard-64")

    def test_vegetation_has_stable_fabric_placement_and_empty_collision(self):
        fixture = build_fixture("t323-vegetation", offset=(0, 0, 0))
        bare = build_fixture("t323-vegetation-bare", offset=(0, 0, 0))
        self.assertEqual((fixture.start, fixture.goal, fixture.bounds),
                         (bare.start, bare.goal, bare.bounds))
        self.assertEqual({p: fixture.scene.solids[p] for p in bare.scene.solids},
                         bare.scene.solids)
        added = fixture.scene.solids.keys() - bare.scene.solids.keys()
        rows = {}
        for x, y, z in added:
            block = fixture.scene.solids[x, y, z]
            self.assertEqual(fixture.scene.geometry(block).collision_kind, "empty")
            if block == "minecraft:tall_grass[half=upper]":
                self.assertEqual(fixture.scene.solids[x, y - 1, z], "minecraft:tall_grass[half=lower]")
            else:
                self.assertEqual(fixture.scene.solids[x, y - 1, z], "minecraft:grass_block")
                if block == "minecraft:tall_grass[half=lower]":
                    self.assertEqual(fixture.scene.solids[x, y + 1, z], "minecraft:tall_grass[half=upper]")
            rows.setdefault((y, z), set()).add(x)
        self.assertGreaterEqual(len(added), 15)
        self.assertTrue(any({-1, 0, 1} <= row for (y, z), row in rows.items() if y == 64))
        self.assertIn("minecraft:short_grass", {fixture.scene.solids[p] for p in added})
        self.assertIn("minecraft:poppy", {fixture.scene.solids[p] for p in added})
        self.assertIn("minecraft:torch", {fixture.scene.solids[p] for p in added})

    def test_formal_navigation_crosses_vegetated_grass_and_a_torch_on_stone(self):
        scene = self._corridor()
        scene.solids[(0, 64, 5)] = "minecraft:tall_grass[half=lower]"
        scene.solids[(0, 65, 5)] = "minecraft:tall_grass[half=upper]"
        scene.solids[(0, 64, 8)] = "minecraft:poppy"
        scene.solids[(0, 63, 11)] = "minecraft:stone"
        scene.solids[(0, 64, 11)] = "minecraft:torch"
        result = run(Scenario("vegetated corridor", scene, (.5, 64., 2.5), (.5, 64., 15.5),
                              max_ticks=100), after_terminal_ticks=0)
        self.assertEqual(result.outcome, "success", result.reason)
        self.assertEqual(result.damage, 0.)
        crossings = [row["position"][2] for row in result.trace if 4.5 <= row["position"][2] < 12.]
        self.assertGreater(len(crossings), 10)
        self.assertGreater(min(b - a for a, b in zip(crossings, crossings[1:])), .002)

    def test_visible_plant_keeps_its_id_and_empty_collision(self):
        fixture = build_fixture("t323-vegetation", offset=(0, 0, 0))
        known = (0, 64, 13)
        backend = NativeVisionBackend([0], fixture.scene, fixture.start, 0.)
        try:
            blocks, _ = backend.sense((.5, 64., 10.5), 1.62, 0., 20.)
        finally:
            backend.close()
        block = next(block for block in blocks if block.position == known)
        self.assertEqual(block.block_id, "minecraft:poppy")
        self.assertEqual(block.collision.kind, "empty")
        self.assertIn("surface_depth", block.sources)

    def test_formal_navigation_rejects_a_wither_rose_in_the_same_corridor(self):
        scene = self._corridor()
        scene.solids[(0, 64, 5)] = "minecraft:wither_rose"
        result = run(Scenario("wither rose corridor", scene, (.5, 64., 2.5), (.5, 64., 15.5),
                              max_ticks=35), after_terminal_ticks=0)
        self.assertNotEqual(result.outcome, "success")
        self.assertLessEqual(max(row["position"][2] for row in result.trace), 4.7)
        self.assertEqual(result.damage, 0.)

    @staticmethod
    def _corridor():
        solids = {(0, 63, z): "minecraft:grass_block" for z in range(18)}
        solids.update({(x, y, z): "minecraft:stone" for z in range(18)
                       for x in (-1, 1) for y in range(64, 68)})
        solids.update({(0, 66, z): "minecraft:stone" for z in range(18)})
        return Scene(solids, ((-1, 1), (63, 67), (0, 17)))
