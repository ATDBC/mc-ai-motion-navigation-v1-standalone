import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from copy import deepcopy

from mc2p.motion_nav.physics_adapter import PhysicsWorldView
from mc2p.motion_nav.physics_types import JAVA_1_21_RULESET
from mc2p.motion_nav.evidence.physics_validation import (
    compare_open_loop_rows, compare_tick_rows, declared_fixture_validation_world,
)
from mc2p.motion_nav.world_model import (
    BlockGeometry, ObservationStamp, WorldKnowledge, WorldSessionId,
)


class B09RPhysicsValidationTests(unittest.TestCase):
    def test_declared_fixture_retains_slab_collision_and_fluid_state(self):
        declarations = (
            ("minecraft:air", (0, 1, 2, 3)),
            ("minecraft:smooth_stone_slab[type=bottom]", (0,)),
            ("minecraft:smooth_stone_slab[type=top,waterlogged=true]", (1,)),
            ("minecraft:smooth_stone_slab[type=double]", (2,)),
        )
        with TemporaryDirectory() as directory:
            path = Path(directory) / "fixture.jsonl"
            path.write_text("".join(json.dumps({
                "material": material, "positions": [(x, 64, 0) for x in columns],
            }) + "\n" for material, columns in declarations), encoding="utf-8")
            world = declared_fixture_validation_world(path, JAVA_1_21_RULESET)

        bottom = world.cell((0, 64, 0)).block
        top = world.cell((1, 64, 0)).block
        double = world.cell((2, 64, 0)).block
        self.assertEqual(bottom.material_key, "minecraft:smooth_stone_slab")
        self.assertEqual(bottom.boxes[0].as_tuple(), (0, 0, 0, 1, .5, 1))
        self.assertFalse(bottom.fluid)
        self.assertEqual(top.boxes[0].as_tuple(), (0, .5, 0, 1, 1, 1))
        self.assertTrue(top.fluid)
        self.assertEqual(double.collision_kind, "full_cube")
        self.assertIsNone(world.cell((3, 64, 0)).block)

    def test_frozen_fabric_ground_tick_matches_within_predeclared_tolerance(self):
        session = WorldSessionId("fabric-ground-validation")
        stamp = ObservationStamp(session, 0, 0, "frozen-fabric", 0)
        knowledge = WorldKnowledge(session)
        positions = tuple(
            (x, y, z) for x in range(-2, 7) for y in range(-64, -56)
            for z in range(3, 11)
        )
        knowledge.confirm_air(stamp, positions)
        knowledge.observe_blocks(stamp, {
            (x, -61, z): BlockGeometry.full_cube("minecraft:grass_block")
            for x in range(-2, 7) for z in range(3, 11)
        })
        row = {
            "schema_version": "mc2p.client-physics-tick.v1",
            "movement_tick_id": 1,
            "pre_state": {
                "position": {"x": 2.5, "y": -60., "z": 6.5},
                "velocity": {"x": 0., "y": -.0784000015258789, "z": 0.},
                "yaw": 12., "pitch": 0., "on_ground": True,
                "horizontal_collision": False, "vertical_collision": True,
                "actual_sprinting": False, "actual_sneaking": False,
                "pose": "standing",
            },
            "movement_yaw": 12.,
            "actual_input": {"forward": 1., "strafe": 0., "jump": False,
                             "sneak": False, "sprint": False},
            "post_state": {
                "position": {"x": 2.4796295549723992, "y": -60.,
                             "z": 6.595859510377999},
                "velocity": {"x": -.011122264276950266,
                             "y": -.0784000015258789,
                             "z": .05233929874573485},
                "yaw": 12., "pitch": 0., "on_ground": True,
                "horizontal_collision": False, "vertical_collision": True,
                "actual_sprinting": False, "actual_sneaking": False,
                "pose": "standing",
            },
            "contact_events": ["vertical_collision"],
        }
        owner = {"x": 2, "y": -61, "z": 6}
        for phase in ("pre_state", "post_state"):
            row[phase]["supporting_block_pos"] = owner
            row[phase]["velocity_affecting_pos"] = owner
        row["post_state"]["landing_pos"] = owner
        report = compare_tick_rows(
            (row,), PhysicsWorldView(knowledge.view(), JAVA_1_21_RULESET),
            JAVA_1_21_RULESET, compare_sample_positions=True,
        )
        self.assertEqual(report.complete_rows, 1)
        self.assertEqual(report.incomplete_rows, 0)
        self.assertLess(report.position_error_max, 1e-4)
        self.assertLess(report.velocity_error_max, 1e-4)
        self.assertEqual(report.event_mismatch_rows, ())
        self.assertEqual(len(report.differences[0].sample_differences), 5)
        self.assertTrue(all(item.matches for item in report.differences[0].sample_differences))

        row["post_state"]["velocity_affecting_pos"] = {**owner, "z": 7}
        report = compare_tick_rows(
            (row,), PhysicsWorldView(knowledge.view(), JAVA_1_21_RULESET),
            JAVA_1_21_RULESET, compare_sample_positions=True,
        )
        mismatches = [item.field for item in report.differences[0].sample_differences
                      if not item.matches]
        self.assertEqual(mismatches, ["post_velocity_affecting_pos"])

    def test_invalid_or_incomplete_evidence_is_not_counted_as_a_match(self):
        session = WorldSessionId("invalid-evidence")
        world = PhysicsWorldView(WorldKnowledge(session).view(), JAVA_1_21_RULESET)
        report = compare_tick_rows(({"schema_version": "wrong"},), world,
                                   JAVA_1_21_RULESET)
        self.assertEqual(report.complete_rows, 0)
        self.assertEqual(report.incomplete_rows, 1)
        self.assertIn("row_0:invalid_schema", report.issues)

    def test_open_loop_report_explains_pose_transition_sequence_break(self):
        session = WorldSessionId("fabric-boundary-validation")
        stamp = ObservationStamp(session, 0, 0, "frozen-fabric", 0)
        knowledge = WorldKnowledge(session)
        positions = tuple(
            (x, y, z) for x in range(-2, 3) for y in range(62, 68)
            for z in range(-2, 3)
        )
        knowledge.confirm_air(stamp, positions)
        knowledge.observe_blocks(stamp, {
            (x, 63, z): BlockGeometry.full_cube("minecraft:stone")
            for x in range(-2, 3) for z in range(-2, 3)
        })
        base = {
            "schema_version": "mc2p.client-physics-tick.v1",
            "movement_tick_id": 1,
            "pre_state": {
                "position": {"x": .5, "y": 64., "z": .5},
                "velocity": {"x": 0., "y": -.0784000015258789, "z": 0.},
                "yaw": 0., "pitch": 0., "on_ground": True,
                "horizontal_collision": False, "vertical_collision": True,
                "actual_sprinting": False, "actual_sneaking": False,
                "pose": "crouching",
            },
            "movement_yaw": 0.,
            "actual_input": {"forward": 0., "strafe": 0., "jump": False,
                             "sneak": False, "sprint": False},
            "post_state": {
                "position": {"x": .5, "y": 64., "z": .5},
                "velocity": {"x": 0., "y": -.0784000015258789, "z": 0.},
                "yaw": 0., "pitch": 0., "on_ground": True,
                "horizontal_collision": False, "vertical_collision": True,
                "actual_sprinting": False, "actual_sneaking": False,
                "pose": "crouching",
            },
            "contact_events": ["vertical_collision"],
        }
        next_row = deepcopy(base)
        next_row["movement_tick_id"] = 2
        next_row["pre_state"]["pose"] = "swimming"
        next_row["post_state"]["pose"] = "swimming"

        report = compare_open_loop_rows(
            (base, next_row),
            PhysicsWorldView(knowledge.view(), JAVA_1_21_RULESET),
            JAVA_1_21_RULESET,
        )

        self.assertEqual(report.sequence_count, 2)
        self.assertEqual(report.sequence_breaks, ((1, ("pose",)),))


if __name__ == "__main__":
    unittest.main()
