import math
import unittest
from dataclasses import replace

from mc2p.contracts.common import ContractViolation
from mc2p.contracts.observation_request_v3 import ObservationRequestV3
from mc2p.contracts.observation_v3 import (
    AabbV3, AirQueryResultV3, CollisionShapeV3, ObservedBlockV3,
)
from mc2p.motion_nav.runtime_adapter import NavigationObservationAdapter
from mc2p.motion_nav.world_model import CellKnowledge
from tests.observation_v3_fixtures import valid_snapshot_v3


def _with_world_tick(snapshot, tick):
    groups = {
        name: replace(getattr(snapshot, name), sample_world_tick=tick)
        for name in (
            "self_state", "inventory", "gui", "perception", "targeting",
            "tracked_entity",
        )
    }
    return replace(
        snapshot,
        world_time_ticks=replace(snapshot.world_time_ticks, value=tick),
        **groups,
    )


class B02RuntimeAdapterTests(unittest.TestCase):
    def test_latest_frame_is_empty_before_ingest_then_tracks_current_world(self):
        adapter = NavigationObservationAdapter()
        self.assertIsNone(adapter.latest_frame)

        frame = adapter.ingest(valid_snapshot_v3(sequence=1))

        self.assertIs(adapter.latest_frame, frame)

    def test_fabric_and_craftground_share_body_and_world_contract(self):
        base = valid_snapshot_v3(sequence=3)
        fabric = replace(base, episode_id="same-episode", source_backend="fabric")
        craftground = replace(base, episode_id="same-episode", source_backend="craftground")

        fabric_frame = NavigationObservationAdapter().ingest(fabric)
        craftground_frame = NavigationObservationAdapter().ingest(craftground)

        for frame in (fabric_frame, craftground_frame):
            self.assertEqual(frame.body.position, (0.5, 64.0, 0.5))
            self.assertEqual(frame.body.body_box.as_tuple(), (0.2, 64.0, 0.2, 0.8, 65.8, 0.8))
            self.assertAlmostEqual(frame.body.yaw_radians, math.radians(base.self_state.value.yaw_degrees))
            self.assertEqual(frame.body.velocity_blocks_per_second, tuple(
                value * 20.0 for value in (
                    base.self_state.value.velocity.x,
                    base.self_state.value.velocity.y,
                    base.self_state.value.velocity.z,
                )))
            self.assertFalse(frame.body.is_sprinting)
            self.assertFalse(frame.body.is_sneaking)
            self.assertEqual(frame.body.food_points, 20)
            self.assertEqual(frame.body.saturation_points, 5.0)
        self.assertNotEqual(fabric_frame.session, craftground_frame.session)

    def test_actual_ground_mode_facts_are_projected_from_observation(self):
        snapshot = valid_snapshot_v3(sequence=4)
        own = replace(
            snapshot.self_state.value,
            pose="crouching",
            is_sprinting=False,
            is_sneaking=True,
            food_points=7,
            saturation_points=1.5,
        )
        frame = NavigationObservationAdapter().ingest(replace(
            snapshot,
            self_state=replace(snapshot.self_state, value=own),
            food_points=replace(snapshot.food_points, value=7.0),
        ))
        self.assertEqual(frame.body.pose, "crouching")
        self.assertFalse(frame.body.is_sprinting)
        self.assertTrue(frame.body.is_sneaking)
        self.assertEqual(frame.body.food_points, 7)
        self.assertEqual(frame.body.saturation_points, 1.5)

    def test_item_use_and_active_hand_follow_the_latest_observation(self):
        adapter = NavigationObservationAdapter()
        for sequence, hand in ((1, "off_hand"), (2, "main_hand"), (3, None)):
            snapshot = valid_snapshot_v3(sequence=sequence)
            own = replace(snapshot.self_state.value, is_using_item=hand is not None,
                          active_hand=hand, item_use_ticks_remaining=10 if hand else 0)
            observed = adapter.ingest(replace(
                snapshot, self_state=replace(snapshot.self_state, value=own)))
            self.assertEqual(observed.body.is_using_item, hand is not None)
            self.assertEqual(observed.body.active_hand, hand)

    def test_new_episode_replaces_world_owner_and_rejects_old_snapshot(self):
        adapter = NavigationObservationAdapter()
        first = adapter.ingest(replace(valid_snapshot_v3(sequence=1), episode_id="one"))
        second = adapter.ingest(replace(valid_snapshot_v3(sequence=0), episode_id="two"))
        self.assertNotEqual(first.session, second.session)
        with self.assertRaisesRegex(ContractViolation, "retired world session"):
            adapter.ingest(replace(valid_snapshot_v3(sequence=2), episode_id="one"))

    def test_shared_world_owner_reuses_the_same_frame_across_task_sessions(self):
        adapter = NavigationObservationAdapter()
        snapshot = valid_snapshot_v3(sequence=3)

        first = adapter.ingest(snapshot)
        second = adapter.ingest(snapshot)

        self.assertIs(second, first)
        self.assertIs(second.world, first.world)

    def test_sequence_order_survives_server_world_time_rollback(self):
        adapter = NavigationObservationAdapter()
        first = _with_world_tick(valid_snapshot_v3(sequence=1), 200)
        second = _with_world_tick(valid_snapshot_v3(sequence=2), 190)

        adapter.ingest(first)
        frame = adapter.ingest(second)

        self.assertEqual(frame.body.sequence_id, 2)
        self.assertEqual(frame.body.stamp.world_tick, 190)

    def test_older_sequence_is_rejected_even_when_world_time_is_later(self):
        adapter = NavigationObservationAdapter()
        current = _with_world_tick(valid_snapshot_v3(sequence=2), 190)
        stale = _with_world_tick(valid_snapshot_v3(sequence=1), 200)

        adapter.ingest(current)
        with self.assertRaisesRegex(ContractViolation, "order moved backward"):
            adapter.ingest(stale)

    def test_air_request_is_bounded_sorted_and_positive_only(self):
        positions = tuple((x, 64, 0) for x in range(3))
        request = ObservationRequestV3("navigation_v1", tuple(reversed(positions)))
        self.assertEqual(request.air_positions, positions)
        with self.assertRaises(ContractViolation):
            ObservationRequestV3("navigation_v1", tuple((x, 64, 0) for x in range(513)))

        air = ObservedBlockV3((1, 64, 0), "minecraft:air", CollisionShapeV3("empty"),
                              None, ("air_query",))
        occupied_air = ObservedBlockV3((0, 64, 0), "minecraft:air", CollisionShapeV3("empty"),
                                       None, ("body_contact",))
        wall = ObservedBlockV3((2, 64, 0), "minecraft:stone", CollisionShapeV3("full_cube"),
                               None, ("surface_depth",))
        adapter = NavigationObservationAdapter()
        frame = adapter.ingest(valid_snapshot_v3(blocks=(occupied_air, air, wall), sequence=4))
        self.assertIs(frame.world.cell((0, 64, 0)).knowledge, CellKnowledge.AIR)
        self.assertIs(frame.world.cell((1, 64, 0)).knowledge, CellKnowledge.AIR)
        self.assertIs(frame.world.cell((2, 64, 0)).knowledge, CellKnowledge.BLOCK)
        self.assertIs(frame.world.cell((0, 65, 0)).knowledge, CellKnowledge.UNKNOWN)

    def test_visual_air_evidence_is_kept_with_the_confirmed_air_cell(self):
        position = (1, 64, 0)
        air = ObservedBlockV3(
            position, "minecraft:air", CollisionShapeV3("empty"),
            None, ("air_query",),
        )
        snapshot = valid_snapshot_v3(blocks=(air,), sequence=4)
        perception = replace(
            snapshot.perception.value,
            air_query_results=(AirQueryResultV3(
                position, "visible_air", 3.5, True,
            ),),
        )

        frame = NavigationObservationAdapter().ingest(replace(
            snapshot,
            perception=replace(snapshot.perception, value=perception),
        ))

        evidence = frame.world.cell(position).visual_air_evidence
        self.assertIsNotNone(evidence)
        self.assertEqual(evidence.observer_distance_blocks, 3.5)
        self.assertTrue(evidence.lower_region_visible)
        self.assertEqual(evidence.stamp.world_tick, frame.body.stamp.world_tick)

    def test_request_builder_preserves_unknown_and_limits_one_frame(self):
        cells = tuple((index, 64, 0) for index in range(700))
        adapter = NavigationObservationAdapter()
        adapter.ingest(valid_snapshot_v3(sequence=1))
        request, deferred = adapter.air_request(cells, max_positions=128)
        self.assertEqual(len(request.air_positions), 128)
        self.assertEqual(len(deferred), 572)
        self.assertEqual(request.air_positions + deferred, cells)

    def test_unknown_air_request_is_suppressed_until_retry_tick(self):
        adapter = NavigationObservationAdapter()
        first = valid_snapshot_v3(sequence=1)
        adapter.ingest(first)
        position = (10, 64, 0)
        request, deferred = adapter.air_request((position,))
        self.assertEqual(request.air_positions, (position,))
        self.assertEqual(deferred, ())
        request, _ = adapter.air_request((position,))
        self.assertEqual(request.air_positions, ())
        for sequence in range(2, 6):
            adapter.ingest(valid_snapshot_v3(sequence=sequence))
        request, _ = adapter.air_request((position,))
        self.assertEqual(request.air_positions, ())
        adapter.ingest(valid_snapshot_v3(sequence=6))
        request, _ = adapter.air_request((position,))
        self.assertEqual(request.air_positions, (position,))

    def test_known_route_dependencies_can_be_rechecked_without_reopening_all_known_cells(self):
        adapter = NavigationObservationAdapter()
        position = (0, 63, 0)
        adapter.ingest(valid_snapshot_v3(
            blocks=(ObservedBlockV3(
                position, "minecraft:stone", CollisionShapeV3("full_cube"),
                None, ("surface_depth",),
            ),),
        ))

        ordinary, _ = adapter.air_request((position,))
        recheck, _ = adapter.air_request((position,), include_known=True)

        self.assertEqual(ordinary.air_positions, ())
        self.assertEqual(recheck.air_positions, (position,))

    def test_frame_reports_only_cells_whose_navigation_geometry_changed(self):
        position=(4,64,0)
        air=ObservedBlockV3(position,"minecraft:air",CollisionShapeV3("empty"),
                            None,("air_query",))
        wall=ObservedBlockV3(position,"minecraft:stone",CollisionShapeV3("full_cube"),
                             None,("surface_depth",))
        adapter=NavigationObservationAdapter()
        first=adapter.ingest(valid_snapshot_v3(blocks=(air,),sequence=1))
        second=adapter.ingest(valid_snapshot_v3(blocks=(wall,),sequence=2))
        third=adapter.ingest(valid_snapshot_v3(blocks=(wall,),sequence=3))
        self.assertIn(position,first.changed_cells)
        self.assertEqual(second.changed_cells,(position,))
        self.assertEqual(third.changed_cells,())

    def test_reobservation_reuses_equal_geometry_but_refreshes_its_evidence(self):
        position = (4, 64, 0)
        shape = CollisionShapeV3("boxes", (
            AabbV3(0.0, 0.0, 0.0, 1.0, 0.5, 1.0),
        ))
        first_block = ObservedBlockV3(
            position, "minecraft:stone_slab", shape,
            None, ("surface_depth",),
        )
        second_block = ObservedBlockV3(
            position, "minecraft:stone_slab", shape,
            None, ("body_contact",),
        )
        adapter = NavigationObservationAdapter()

        first = adapter.ingest(valid_snapshot_v3(blocks=(first_block,), sequence=1))
        first_fact = first.world.cell(position)
        second = adapter.ingest(valid_snapshot_v3(blocks=(second_block,), sequence=2))
        second_fact = second.world.cell(position)

        self.assertIs(second_fact.block, first_fact.block)
        self.assertEqual(second_fact.stamp.sequence_id, 2)
        self.assertEqual(second.world.geometry_revision, first.world.geometry_revision)
        self.assertGreater(second.world.evidence_revision, first.world.evidence_revision)
        self.assertEqual(second.changed_cells, ())


if __name__ == "__main__":
    unittest.main()
