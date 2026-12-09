from __future__ import annotations

from pathlib import Path
import json
import pickle
import tempfile
import unittest

from mc2p.contracts.common import ContractViolation
from mc2p.motion_nav.block_motion_traits import (
    BlockMotionCatalog, default_block_motion_catalog,
    MotionEffect,
    TraitStatus,
)
from mc2p.motion_nav.world_model import Aabb, BlockGeometry


ROOT = Path(__file__).resolve().parents[2]
REGISTRY = ROOT / "config/motion-navigation/vanilla-block-registry-1_21.json"
FACTS = ROOT / "config/motion-navigation/block-motion-facts-1_21.json"


class B06BlockMotionTraitsTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.catalog = BlockMotionCatalog.load(FACTS, REGISTRY)

    def test_registry_snapshot_covers_the_frozen_vanilla_blockstate_set(self):
        self.assertEqual(self.catalog.minecraft_version, "1.21")
        self.assertEqual(len(self.catalog.registered_materials), 1062)
        self.assertIn("minecraft:air", self.catalog.registered_materials)
        self.assertIn("minecraft:stone", self.catalog.registered_materials)
        self.assertIn("minecraft:powder_snow", self.catalog.registered_materials)

    def test_dry_empty_states_allow_occupancy_without_support(self):
        for material in ("air", "cave_air", "void_air", "short_grass", "dandelion",
                         "torch", "rail", "redstone_wire", "sugar_cane", "light", "snow"):
            with self.subTest(material=material):
                geometry = BlockGeometry.empty(f"minecraft:{material}")
                self.assertEqual(self.catalog.classify(geometry).status.value, "passable")
                self.assertTrue(self.catalog.allows_occupancy(geometry, "ordinary-ground-v1"))
                self.assertFalse(self.catalog.allows_support(geometry, "ordinary-ground-v1"))

        for material in ("detector_rail", "stone_button", "wither_rose", "tripwire_hook"):
            with self.subTest(material=material):
                self.assertFalse(self.catalog.allows_occupancy(
                    BlockGeometry.empty(f"minecraft:{material}"), "ordinary-ground-v1"))
        self.assertFalse(self.catalog.allows_occupancy(
            BlockGeometry.empty("minecraft:light", fluid=True), "ordinary-ground-v1"))

    def test_stage_one_support_expands_only_the_validated_families(self):
        ground = self.catalog.materials_for_ground_model("ordinary-ground-v1")
        with_shapes = self.catalog.materials_for_ground_model(
            "ordinary-ground-v1", include_shape_materials=True)
        self.assertEqual(len(ground), 391)
        self.assertEqual(len(with_shapes), 526)
        self.assertTrue({"minecraft:bedrock", "minecraft:sand", "minecraft:gravel",
                         "minecraft:cobblestone", "minecraft:diamond_block"} <= ground)
        self.assertTrue({"minecraft:dirt_path", "minecraft:oak_slab", "minecraft:snow"} <= with_shapes)
        self.assertFalse({"minecraft:ice", "minecraft:piston", "minecraft:mud",
                          "minecraft:magma_block", "minecraft:farmland"} & with_shapes)
        self.assertNotIn("minecraft:cut_copper_slab", ground)
        self.assertTrue(self.catalog.allows_support(
            BlockGeometry.full_cube("minecraft:cut_copper_slab"), "ordinary-ground-v1"))

    def test_installed_catalog_is_reused_across_worker_payloads(self):
        installed = default_block_motion_catalog()
        self.assertIs(pickle.loads(pickle.dumps(installed)), installed)

    def test_loader_refuses_to_open_hazard_states(self):
        facts = json.loads(FACTS.read_text("utf-8"))
        magma = facts["blocks"]["minecraft:magma_block"]
        magma["motion_effects"] = []
        magma["contact_callbacks"] = {}
        for group in magma["collision"]["shapes"][0]["recommendations"]:
            group["use"] = "ordinary"
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / FACTS.name
            path.write_text(json.dumps(facts), encoding="utf-8", newline="\n")
            with self.assertRaisesRegex(ContractViolation, "hazard or trigger.*minecraft:magma_block"):
                BlockMotionCatalog.load(path, REGISTRY)

    def test_confirmed_ordinary_full_cubes_share_one_motion_model(self):
        results = tuple(self.catalog.classify(BlockGeometry.full_cube(material)) for material in (
            "minecraft:grass_block",
            "minecraft:stone",
            "minecraft:dirt",
            "minecraft:oak_planks",
            "minecraft:glass",
        ))
        self.assertTrue(all(result.status is TraitStatus.SUPPORTED for result in results))
        self.assertEqual({result.ground_model_id for result in results}, {"ordinary-ground-v1"})
        self.assertTrue(all(result.effects == frozenset() for result in results))

    def test_geometry_and_special_effects_prevent_unsafe_ordinary_fallback(self):
        same_id_different_shape = self.catalog.classify(BlockGeometry(
            "minecraft:stone", "boxes", (Aabb(0, 0, 0, 1, 0.5, 1),),
        ))
        self.assertIs(same_id_different_shape.status, TraitStatus.UNSUPPORTED)
        self.assertEqual(same_id_different_shape.reason_code, "ordinary_geometry_mismatch")

        ice = self.catalog.classify(BlockGeometry.full_cube("minecraft:ice"))
        self.assertIs(ice.status, TraitStatus.DEFERRED)
        self.assertIn(MotionEffect.SLIPPERY, ice.effects)
        self.assertIsNone(ice.ground_model_id)

        cobweb = self.catalog.classify(BlockGeometry.empty("minecraft:cobweb"))
        self.assertIs(cobweb.status, TraitStatus.DEFERRED)
        self.assertIn(MotionEffect.VOLUME_SLOWING, cobweb.effects)

        water = self.catalog.classify(BlockGeometry.empty("minecraft:water", fluid=True))
        self.assertIs(water.status, TraitStatus.DEFERRED)
        self.assertIn(MotionEffect.FLUID, water.effects)

    def test_unregistered_behavior_and_unknown_id_are_not_treated_as_ordinary(self):
        known_but_unclassified = self.catalog.classify(
            BlockGeometry.full_cube("minecraft:item_frame")
        )
        self.assertIs(known_but_unclassified.status, TraitStatus.UNSUPPORTED)
        self.assertEqual(known_but_unclassified.reason_code, "motion_behavior_unclassified")

        unknown = self.catalog.classify(BlockGeometry.full_cube("example:future_block"))
        self.assertIs(unknown.status, TraitStatus.UNSUPPORTED)
        self.assertEqual(unknown.reason_code, "material_not_in_frozen_registry")

    def test_b07_whitelisted_partial_shapes_reuse_ordinary_ground_dynamics(self):
        representatives = (
            ("minecraft:smooth_stone_slab", (Aabb(0, 0, 0, 1, .5, 1),)),
            ("minecraft:oak_stairs", (
                Aabb(0, 0, 0, 1, .5, 1),
                Aabb(0, .5, .5, 1, 1, 1),
            )),
            ("minecraft:white_carpet", (Aabb(0, 0, 0, 1, 1 / 16, 1),)),
            ("minecraft:snow", (Aabb(0, 0, 0, 1, 3 / 8, 1),)),
            ("minecraft:dirt_path", (Aabb(0, 0, 0, 1, 15 / 16, 1),)),
        )

        for material, boxes in representatives:
            with self.subTest(material=material):
                result = self.catalog.classify(BlockGeometry(material, "boxes", boxes))
                self.assertIs(result.status, TraitStatus.SUPPORTED)
                self.assertEqual(result.ground_model_id, "ordinary-ground-v1")
                self.assertEqual(result.reason_code, "ordinary_shape_supported")

        double_slab = self.catalog.classify(
            BlockGeometry.full_cube("minecraft:smooth_stone_slab")
        )
        self.assertIs(double_slab.status, TraitStatus.SUPPORTED)
        self.assertEqual(double_slab.reason_code, "ordinary_shape_full_cube_supported")


if __name__ == "__main__":
    unittest.main()
