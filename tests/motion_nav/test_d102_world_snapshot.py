"""World dependencies, observation updates and detached physics snapshots."""
from dataclasses import replace
import pickle
import unittest
from unittest.mock import patch

from mc2p.contracts.common import ContractViolation
from mc2p.motion_nav.physics_adapter import PhysicsWorldBounds, PhysicsWorldView
from mc2p.motion_nav.physics_types import JAVA_1_21_RULESET
from mc2p.motion_nav.world_model import BlockGeometry, CellKnowledge, ObservationStamp, VisualAirEvidence, WorldKnowledge, WorldSessionId


class SnapshotTests(unittest.TestCase):
    position = (0, 0, 0)
    bounds = PhysicsWorldBounds(0, 3, 0, 1, 0, 1)

    def setUp(self):
        self.world = WorldKnowledge(WorldSessionId("snapshot-world"))
        self.stone = BlockGeometry.full_cube("minecraft:stone")
        self.observe(1, {self.position: self.stone})

    def stamp(self, sequence):
        return ObservationStamp(self.world.session, sequence, sequence, "clock", sequence * 50_000_000)

    def observe(self, sequence, blocks):
        self.world.observe_blocks(self.stamp(sequence), blocks)


    def test_unrelated_cell_change_keeps_dependency_valid(self):
        from mc2p.motion_nav.world_snapshot import DependencyStatus
        dependencies = self.world.dependency_versions((self.position,))
        self.observe(2, {(3, 0, 0): self.stone})
        self.assertIs(self.world.dependency_changes(dependencies).status,
                      DependencyStatus.UNCHANGED)

    def test_related_change_invalidates_without_reclaiming_lease(self):
        from mc2p.motion_nav.world_snapshot import DependencyStatus
        dependencies = self.world.dependency_versions((self.position,))
        self.world.confirm_air(self.stamp(2), (self.position,))
        check = self.world.dependency_changes(dependencies)
        self.assertIs(check.status, DependencyStatus.CHANGED)
        self.assertEqual(check.changed_positions, (self.position,))


    def test_stamp_refresh_does_not_fake_geometry_change(self):
        from mc2p.motion_nav.world_snapshot import DependencyStatus
        dependencies = self.world.dependency_versions((self.position,))
        original = self.world.view()
        self.observe(2, {self.position: self.stone})
        self.assertIs(self.world.dependency_changes(dependencies).status,
                      DependencyStatus.UNCHANGED)
        newer = self.world.view()
        self.assertEqual(original.geometry_revision, newer.geometry_revision)
        self.assertGreater(newer.evidence_revision, original.evidence_revision)

    def test_evidence_only_refresh_is_coalesced_until_snapshot_borrow(self):
        section_position = (0, 0, 0)
        self.assertIsNotNone(self.world.borrow_snapshot_version(
            self.bounds, ruleset=JAVA_1_21_RULESET,
        ))
        original = self.world._snapshot_sections[section_position]
        original_geometry_revision = self.world.view().geometry_revision
        original_evidence_revision = self.world.view().evidence_revision

        self.observe(2, {self.position: self.stone})

        live = self.world.view().cell(self.position)
        self.assertEqual(live.stamp.sequence_id, 2)
        self.assertEqual(self.world.view().geometry_revision, original_geometry_revision)
        self.assertGreater(self.world.view().evidence_revision, original_evidence_revision)
        self.assertIs(self.world._snapshot_sections[section_position], original)

        refreshed = self.world.borrow_snapshot_version(
            self.bounds, ruleset=JAVA_1_21_RULESET,
        )
        self.assertIsNotNone(refreshed)
        self.assertIsNot(refreshed.section_references[0], original)
        self.assertEqual(dict(refreshed.section_references[0].facts)[self.position].stamp.sequence_id, 2)
        self.assertEqual(dict(original.facts)[self.position].stamp.sequence_id, 1)

    def test_latest_visual_air_evidence_is_preserved_when_snapshot_is_borrowed(self):
        air = (1, 0, 0)
        first_stamp = self.stamp(2)
        first = VisualAirEvidence(first_stamp, 3.0, False)
        self.world.confirm_air(first_stamp, (air,), {air: first})
        section_position = (0, 0, 0)
        self.assertIsNotNone(self.world.borrow_snapshot_version(
            self.bounds, ruleset=JAVA_1_21_RULESET,
        ))
        original = self.world._snapshot_sections[section_position]

        newer_stamp = self.stamp(3)
        newer = VisualAirEvidence(newer_stamp, 1.0, True)
        self.world.confirm_air(newer_stamp, (air,), {air: newer})

        self.assertIs(self.world._snapshot_sections[section_position], original)
        self.assertEqual(self.world.view().cell(air).visual_air_evidence, newer)
        refreshed = self.world.borrow_snapshot_version(
            self.bounds, ruleset=JAVA_1_21_RULESET,
        )
        self.assertIsNotNone(refreshed)
        self.assertEqual(
            dict(refreshed.section_references[0].facts)[air].visual_air_evidence,
            newer,
        )

    def test_locally_validated_observation_does_not_repeat_deep_graph_validation(self):
        import mc2p.contracts.motion_activation as activation
        dirt = BlockGeometry.full_cube("minecraft:dirt")

        with patch.object(
            activation,
            "validate_frozen_value",
            side_effect=AssertionError("trusted observation repeated deep validation"),
        ):
            self.observe(2, {self.position: dirt})
            self.assertIsNotNone(self.world.borrow_snapshot_version(
                self.bounds, ruleset=JAVA_1_21_RULESET,
            ))

        self.assertEqual(
            self.world._snapshot_sections[(0, 0, 0)].facts[0][1].block,
            dirt,
        )


    def test_history_incomplete_and_session_change_are_not_unchanged(self):
        from mc2p.motion_nav.world_snapshot import DependencyStatus
        unknown = (3, 0, 0)
        original = self.world.dependency_versions((unknown,))
        for sequence in range(2, 4100):
            self.observe(sequence, {self.position: BlockGeometry.full_cube(
                "minecraft:stone" if sequence % 2 else "minecraft:dirt")})
        self.assertIs(self.world.dependency_changes(original).status, DependencyStatus.HISTORY_INCOMPLETE)
        other = WorldKnowledge(WorldSessionId("new-session"))
        self.assertIs(other.dependency_changes(original).status, DependencyStatus.CHANGED)


    def test_explicit_pickle_rejects_deleted_or_changed_original_section(self):
        for mode in ("invalidate", "evict", "change"):
            with self.subTest(mode=mode):
                self.world = WorldKnowledge(WorldSessionId(mode), max_known_cells=1,
                                            protection_radius_blocks=0)
                self.observe(1, {self.position: self.stone})
                live = PhysicsWorldView(self.world.view(), JAVA_1_21_RULESET)
                if mode == "invalidate":
                    self.world.invalidate(self.stamp(2), (self.position,))
                elif mode == "evict":
                    self.observe(2, {(32, 0, 0): self.stone})
                else:
                    self.observe(2, {self.position: BlockGeometry.full_cube("minecraft:dirt")})
                with self.assertRaisesRegex(ContractViolation, "section changed"):
                    pickle.dumps(live)

    def test_runtime_port_reuses_owner_and_old_session_port_can_release(self):
        from mc2p.motion_nav.runtime_adapter import NavigationObservationAdapter
        from tests.observation_v3_fixtures import valid_snapshot_v3
        adapter = NavigationObservationAdapter()
        self.assertIsNone(adapter.snapshot_world_port)
        first = adapter.ingest(replace(valid_snapshot_v3(sequence=1), episode_id="one"))
        self.assertIs(adapter.snapshot_world_port, first.world._owner)
        self.world = adapter.snapshot_world_port
        original_port = self.world
        second = adapter.ingest(replace(valid_snapshot_v3(sequence=0), episode_id="two"))
        self.assertIs(adapter.snapshot_world_port, second.world._owner)
        self.assertIsNot(adapter.snapshot_world_port, original_port)

    def test_legacy_explicit_physics_pickle_exports_only_detached_facts(self):
        live = PhysicsWorldView(self.world.view(), JAVA_1_21_RULESET)
        live.shapes((self.position,))
        self.assertTrue(live._shape_cache)
        restored = pickle.loads(pickle.dumps(live))
        self.assertTrue(restored.is_detached)
        self.assertIsNone(restored._world._owner)
        self.assertEqual(restored._shape_cache, {})
        self.assertIs(restored.cell((2, 0, 0)).knowledge, CellKnowledge.UNKNOWN)
        self.observe(2, {self.position: BlockGeometry.full_cube("minecraft:dirt")})
        self.assertEqual(restored.cell(self.position).block, self.stone)
        with self.assertRaises(ContractViolation):
            restored._world.set_protection((0., 0., 0.), ())


if __name__ == "__main__":
    unittest.main()
