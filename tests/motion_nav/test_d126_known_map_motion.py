"""D126 keeps known-map motion tests separate from visual sensing."""
from __future__ import annotations

from dataclasses import replace
import hashlib
import json
from pathlib import Path
from types import SimpleNamespace
import unittest

from mc2p.contracts.observation_v3 import (
    AirQueryResultV3,
    CollisionShapeV3,
    ObservedBlockV3,
)
from mc2p.contracts.common import ContractViolation
from mc2p.motion_nav.runtime_adapter import NavigationObservationAdapter, TEST_ORACLE
from mc2p.motion_nav.world_model import BlockGeometry, CellKnowledge
from mc2p.motion_nav.world_snapshot import DependencyStatus
from scripts.d122_fabric_timing import seed_runtime_known_fixture_map
from tests.motion_nav.test_d059_consumers_and_identity import _snapshot
from tests.observation_v3_fixtures import valid_snapshot_v3


class D126KnownMapMotionTests(unittest.TestCase):
    def _runtime(self):
        adapter = NavigationObservationAdapter()
        adapter.ingest(_snapshot(1))
        return SimpleNamespace(navigation_observation_adapter=adapter)

    def test_seed_runtime_owner_preserves_owner_and_source_report(self):
        runtime = self._runtime()
        rows = [{"phase": "support", "material": "minecraft:stone", "positions": [[0, 63, 0]]},
                {"phase": "clear", "material": "minecraft:air", "positions": [[0, 64, 0]]}]
        facts = {"blocks": [[0, 63, 0, "minecraft:stone"]], "air": [[0, 64, 0]]}
        def digest(value):
            return hashlib.sha256(json.dumps(value, sort_keys=True, separators=(",", ":")).encode()).hexdigest()
        known = {"blocks": {(0, 63, 0): BlockGeometry.full_cube("minecraft:stone")},
                 "air": ((0, 64, 0),), "rows_sha256": digest(rows), "facts_sha256": digest(facts)}
        frame, report = seed_runtime_known_fixture_map(runtime, known)
        self.assertIs(
            frame.world._owner,
            runtime.navigation_observation_adapter.snapshot_world_port,
        )
        self.assertEqual(report["source"], "test_oracle_fixture_map")
        self.assertEqual(report["rows_sha256"], known["rows_sha256"])

    def test_seeding_a_temporary_adapter_does_not_prepare_runtime_owner(self):
        runtime = self._runtime()
        known = {"blocks": {(0, 63, 0): BlockGeometry.full_cube("minecraft:stone")},
                 "air": ((0, 64, 0),)}
        temporary = NavigationObservationAdapter()
        temporary.ingest(_snapshot(1))
        temporary.seed_test_oracle_memory(TEST_ORACLE, known["blocks"], known["air"])
        current = runtime.navigation_observation_adapter.latest_frame
        self.assertIsNotNone(current)
        unknown = tuple(position for position in (*known["blocks"], *known["air"])
                        if current.world.cell(position).knowledge is CellKnowledge.UNKNOWN)
        gate = {"unknown": unknown}
        self.assertGreater(len(gate["unknown"]), 0)

    def test_oracle_boundary_rejects_untrusted_caller(self):
        runtime = self._runtime()
        known = {"blocks": {(0, 63, 0): BlockGeometry.full_cube("minecraft:stone")},
                 "air": ((0, 64, 0),)}
        with self.assertRaises(ContractViolation):
            runtime.navigation_observation_adapter.seed_test_oracle_memory(
                object(), known["blocks"], known["air"],
            )


    def test_later_occluded_result_does_not_erase_known_map_fact(self):
        runtime = self._runtime()
        known = {"blocks": {(0, 63, 0): BlockGeometry.full_cube("minecraft:stone")},
                 "air": ((0, 64, 0),)}
        runtime.navigation_observation_adapter.seed_test_oracle_memory(TEST_ORACLE, known["blocks"], known["air"])
        frame = runtime.navigation_observation_adapter.latest_frame
        position = next(iter(known["air"]))
        self.assertIs(frame.world.cell(position).knowledge, CellKnowledge.AIR)
        newer = _snapshot(2)
        perception = newer.perception.value
        newer = replace(
            newer,
            perception=replace(
                newer.perception,
                value=replace(
                    perception,
                    air_query_results=(AirQueryResultV3(position, "occluded"),),
                ),
            ),
        )
        after = runtime.navigation_observation_adapter.ingest(newer)
        self.assertIs(after.world.cell(position).knowledge, CellKnowledge.AIR)
        versions = after.world._owner.dependency_versions((position,))

        changed = valid_snapshot_v3(
            sequence=3,
            blocks=(ObservedBlockV3(
                position,
                "minecraft:stone",
                CollisionShapeV3("full_cube"),
                None,
                ("surface_depth",),
            ),),
        )
        runtime.navigation_observation_adapter.ingest(changed)
        result = after.world._owner.dependency_changes(versions)

        self.assertIs(result.status, DependencyStatus.CHANGED)
        self.assertEqual(result.changed_positions, (position,))


    def test_oracle_seed_requires_an_existing_frame_and_disjoint_facts(self):
        known = {"blocks": {(0, 63, 0): BlockGeometry.full_cube("minecraft:stone")},
                 "air": ((0, 64, 0),)}
        fresh = NavigationObservationAdapter()
        with self.assertRaises(ContractViolation):
            fresh.seed_test_oracle_memory(
                TEST_ORACLE, known["blocks"], known["air"],
            )

        runtime = self._runtime()
        position = next(iter(known["blocks"]))
        with self.assertRaises(ContractViolation):
            runtime.navigation_observation_adapter.seed_test_oracle_memory(
                TEST_ORACLE, known["blocks"], (*known["air"], position),
            )

    def test_production_runtime_and_skill_modules_never_use_test_oracle(self):
        for root in (Path(__file__).resolve().parents[2] / "mc2p/runtime", Path(__file__).resolve().parents[2] / "mc2p/skills"):
            for path in root.rglob("*.py"):
                source = path.read_text("utf-8")
                self.assertNotIn("seed_test_oracle_memory", source, path)
                self.assertNotIn("TEST_ORACLE", source, path)


if __name__ == "__main__":
    unittest.main()
