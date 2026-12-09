from itertools import product
import math
import unittest
from unittest.mock import patch

from mc2p.contracts.common import ContractViolation
from mc2p.contracts.observation_v3 import AabbV3, CollisionShapeV3, ObservedBlockV3
from mc2p.motion_nav.legacy.air_confirmation import (
    AirConfirmationBatch, AirConfirmationService,
)
from mc2p.motion_nav.geometry import (
    QueryStatus, _possible_owner_cells, occupied_cells_for_sweep, query_support,
    required_cells_for_sweep, sweep,
)
from mc2p.motion_nav.observed_block_adapter import apply_observed_blocks
from mc2p.motion_nav.world_model import (
    Aabb, BlockGeometry, COLLISION_OWNER_BELOW_REACH_CELLS, CellKnowledge,
    ObservationStamp, WorldKnowledge,
    WorldQueryCache, WorldSessionId, WorldUpdateStatus, elapsed_seconds,
)
import mc2p.motion_nav.world_model as world_model


def stamp(session, sequence, tick, received_ns=None):
    return ObservationStamp(
        session=session,
        sequence_id=sequence,
        world_tick=tick,
        controller_clock_id="controller-a",
        received_monotonic_ns=tick * 50_000_000 if received_ns is None else received_ns,
    )


class PositiveAirProbe:
    def __init__(self, air_positions):
        self.air_positions = frozenset(air_positions)
        self.calls = []

    def confirm_air(self, session, positions, request_stamp):
        self.calls.append(positions)
        confirmed = tuple(position for position in positions if position in self.air_positions)
        return AirConfirmationBatch(stamp(session, request_stamp.sequence_id + 1,
                                           request_stamp.world_tick), confirmed)


class WorldKnowledgeTests(unittest.TestCase):
    def test_live_view_expires_only_when_its_queried_section_changes(self):
        session = WorldSessionId("partitioned-world")
        world = WorldKnowledge(session)
        world.observe_blocks(stamp(session, 1, 1), {
            (0, 0, 0): BlockGeometry.full_cube("minecraft:stone"),
        })
        local_view = world.view()

        world.observe_blocks(stamp(session, 2, 2), {
            (32, 0, 0): BlockGeometry.full_cube("minecraft:stone"),
        })
        self.assertIs(local_view.cell((0, 0, 0)).knowledge, CellKnowledge.BLOCK)

        world.observe_blocks(stamp(session, 3, 3), {
            (1, 0, 0): BlockGeometry.full_cube("minecraft:stone"),
        })
        with self.assertRaisesRegex(ContractViolation, "section changed"):
            local_view.cell((0, 0, 0))

    def test_capacity_never_evicts_current_area_or_route_dependencies(self):
        session = WorldSessionId("bounded-world")
        world = WorldKnowledge(session, max_known_cells=2)
        world.set_protection((0.5, 0.5, 0.5), ((32, 0, 0),))
        world.observe_blocks(stamp(session, 1, 1), {
            (0, 0, 0): BlockGeometry.full_cube("minecraft:stone"),
            (32, 0, 0): BlockGeometry.full_cube("minecraft:stone"),
        })

        full = world.observe_blocks(stamp(session, 2, 2), {
            (64, 0, 0): BlockGeometry.full_cube("minecraft:stone"),
        })

        self.assertIs(full.status, WorldUpdateStatus.CAPACITY_EXHAUSTED)
        self.assertEqual(full.rejected_positions, ((64, 0, 0),))
        self.assertIs(world.view().cell((0, 0, 0)).knowledge, CellKnowledge.BLOCK)
        self.assertIs(world.view().cell((32, 0, 0)).knowledge, CellKnowledge.BLOCK)

        world.set_protection((128.5, 0.5, 0.5), ())
        admitted = world.observe_blocks(stamp(session, 3, 3), {
            (64, 0, 0): BlockGeometry.full_cube("minecraft:stone"),
        })
        self.assertIs(admitted.status, WorldUpdateStatus.APPLIED)
        self.assertEqual(admitted.applied_count, 1)
        self.assertGreaterEqual(len(admitted.evicted_positions), 1)
        self.assertEqual(world.known_cell_count, 2)

    def test_section_recency_never_moves_backward_for_an_older_cell_fact(self):
        session = WorldSessionId("section-recency")
        world = WorldKnowledge(session, max_known_cells=3)
        stone = BlockGeometry.full_cube("minecraft:stone")
        world.observe_blocks(stamp(session, 100, 100), {(0, 0, 0): stone})
        world.observe_blocks(stamp(session, 50, 50), {(1, 0, 0): stone})
        world.observe_blocks(stamp(session, 75, 75), {(32, 0, 0): stone})

        result = world.observe_blocks(
            stamp(session, 101, 101), {(64, 0, 0): stone},
        )

        self.assertEqual(result.evicted_positions, ((32, 0, 0),))
        view = world.view()
        self.assertIs(view.cell((0, 0, 0)).knowledge, CellKnowledge.BLOCK)
        self.assertIs(view.cell((1, 0, 0)).knowledge, CellKnowledge.BLOCK)
        self.assertIs(view.cell((32, 0, 0)).knowledge, CellKnowledge.UNKNOWN)

    def test_evicted_then_reobserved_section_never_revives_an_old_view(self):
        session = WorldSessionId("section-reobserved")
        world = WorldKnowledge(session, max_known_cells=1)
        stone = BlockGeometry.full_cube("minecraft:stone")
        world.observe_blocks(stamp(session, 1, 1), {(0, 0, 0): stone})
        old_view = world.view()
        self.assertIs(old_view.cell((0, 0, 0)).knowledge, CellKnowledge.BLOCK)

        world.observe_blocks(stamp(session, 2, 2), {(32, 0, 0): stone})
        world.observe_blocks(stamp(session, 3, 3), {(0, 0, 0): stone})

        with self.assertRaisesRegex(ContractViolation, "section changed"):
            old_view.cell((0, 0, 0))

    def test_thirty_minute_equivalent_updates_keep_world_state_bounded(self):
        session = WorldSessionId("thirty-minute-capacity")
        world = WorldKnowledge(session, max_known_cells=32)
        for tick in range(1, 36_001):
            position = (tick * 16, 0, 0)
            world.confirm_air(stamp(session, tick, tick), (position,))
            world.invalidate(stamp(session, tick + 40_000, tick + 40_000), (
                (tick * 16, 32, 0),
            ))

        self.assertLessEqual(world.known_cell_count, 32)
        self.assertLessEqual(world.tombstone_count, 32)
        self.assertLessEqual(world.section_count, 32)
        self.assertLessEqual(world.metadata_section_count, 64)

    def test_elapsed_time_requires_same_world_session_and_clock(self):
        first_session = WorldSessionId("world-a")
        later = stamp(first_session, 2, 11, 1_150_000_000)
        earlier = stamp(first_session, 1, 10, 1_000_000_000)
        self.assertAlmostEqual(elapsed_seconds(later, earlier), 0.15)
        with self.assertRaises(ContractViolation):
            elapsed_seconds(stamp(WorldSessionId("world-b"), 1, 1), earlier)
        with self.assertRaises(ContractViolation):
            ObservationStamp(first_session, 3, 12, "other-clock", 1_200_000_000).elapsed_seconds(earlier)

    def test_visible_block_air_and_unknown_remain_distinct(self):
        session = WorldSessionId("world-a")
        world = WorldKnowledge(session)
        world.observe_blocks(stamp(session, 1, 1), {
            (0, 0, 0): BlockGeometry.full_cube("minecraft:stone"),
        })
        world.confirm_air(stamp(session, 2, 2), ((0, 1, 0),))
        view = world.view()
        self.assertIs(view.cell((0, 0, 0)).knowledge, CellKnowledge.BLOCK)
        self.assertIs(view.cell((0, 1, 0)).knowledge, CellKnowledge.AIR)
        self.assertIs(view.cell((0, 2, 0)).knowledge, CellKnowledge.UNKNOWN)
        with self.assertRaises(ContractViolation):
            world.confirm_air(stamp(WorldSessionId("world-b"), 3, 3), ((0, 2, 0),))

    def test_fact_order_uses_sequence_when_world_time_moves_backward(self):
        session = WorldSessionId("world-a")
        world = WorldKnowledge(session)
        position = (0, 0, 0)
        world.observe_blocks(stamp(session, 1, 200), {
            position: BlockGeometry.full_cube("minecraft:stone"),
        })

        world.confirm_air(stamp(session, 2, 190), (position,))
        world.observe_blocks(stamp(session, 1, 210), {
            position: BlockGeometry.full_cube("minecraft:stone"),
        })

        self.assertIs(world.view().cell(position).knowledge, CellKnowledge.AIR)

    def test_air_confirmation_is_batched_positive_only_and_cached(self):
        session = WorldSessionId("world-a")
        world = WorldKnowledge(session)
        world.observe_blocks(stamp(session, 1, 1), {
            (0, 0, 0): BlockGeometry.full_cube("minecraft:stone"),
        })
        probe = PositiveAirProbe({(0, 1, 0)})
        service = AirConfirmationService(world, probe, retry_after_ticks=5)
        requested = ((0, 0, 0), (0, 1, 0), (1, 1, 0), (0, 1, 0))
        first = service.ensure_air(requested, stamp(session, 2, 2))
        self.assertEqual(probe.calls, [((0, 1, 0), (1, 1, 0))])
        self.assertEqual(first.confirmed_air, ((0, 1, 0),))
        self.assertEqual(first.unresolved, ((1, 1, 0),))
        self.assertIs(world.view().cell((1, 1, 0)).knowledge, CellKnowledge.UNKNOWN)
        second = service.ensure_air(requested, stamp(session, 4, 3))
        self.assertEqual(len(probe.calls), 1)
        self.assertEqual(second.cached_air, ((0, 1, 0),))
        service.ensure_air(requested, stamp(session, 7, 5))
        self.assertEqual(probe.calls[-1], ((1, 1, 0),))

    def test_large_air_volume_uses_one_probe_call_and_world_change_invalidates_it(self):
        session = WorldSessionId("world-a")
        world = WorldKnowledge(session)
        positions = tuple((x, 1, z) for x in range(20) for z in range(20))
        probe = PositiveAirProbe(positions)
        service = AirConfirmationService(world, probe)
        service.ensure_air(positions, stamp(session, 1, 1))
        self.assertEqual(len(probe.calls), 1)
        self.assertEqual(len(probe.calls[0]), 400)
        service.ensure_air(positions, stamp(session, 3, 2))
        self.assertEqual(len(probe.calls), 1)

        changed = ((3, 1, 4),)
        world.invalidate(stamp(session, 4, 3), changed)
        service.invalidate_attempts(changed)
        self.assertIs(world.view().cell(changed[0]).knowledge, CellKnowledge.UNKNOWN)
        service.ensure_air(changed, stamp(session, 5, 3))
        self.assertEqual(probe.calls[-1], changed)

        world.invalidate(stamp(session, 8, 4), changed)
        world.confirm_air(stamp(session, 7, 3), changed)
        self.assertIs(world.view().cell(changed[0]).knowledge, CellKnowledge.UNKNOWN)

    def test_observed_block_adapter_preserves_visible_collision_geometry(self):
        session = WorldSessionId("world-a")
        world = WorldKnowledge(session)
        block = ObservedBlockV3(
            (3, 4, 5), "minecraft:stone", CollisionShapeV3("full_cube"), None,
            ("surface_depth",),
        )
        apply_observed_blocks(world, stamp(session, 1, 1), (block,))
        fact = world.view().cell((3, 4, 5))
        self.assertIs(fact.knowledge, CellKnowledge.BLOCK)
        self.assertEqual(fact.block.material_key, "minecraft:stone")
        self.assertEqual(fact.block.collision_kind, "full_cube")

    def test_observed_shape_beyond_vertical_extent_is_unsupported_not_fatal(self):
        session = WorldSessionId("moving-piston")
        world = WorldKnowledge(session)
        fence = ObservedBlockV3(
            (0, 0, 0), "minecraft:oak_fence",
            CollisionShapeV3("boxes", (AabbV3(.375, 0, .375, .625, 1.5, .625),)),
            None, ("surface_depth",),
        )
        pushed = ObservedBlockV3(
            (1, 0, 0), "minecraft:moving_piston",
            CollisionShapeV3("boxes", (AabbV3(0, .7, 0, 1, 1.7, 1),)),
            None, ("surface_depth",),
        )
        apply_observed_blocks(world, stamp(session, 1, 1), (fence, pushed))
        self.assertEqual(world.view().cell((0, 0, 0)).block.collision_kind, "boxes")
        self.assertEqual(world.view().cell((1, 0, 0)).block.collision_kind, "unsupported")

    def test_weak_visual_air_does_not_erase_known_partial_or_hidden_contact_block(self):
        session = WorldSessionId("visual-air-precedence")
        world = WorldKnowledge(session)
        partial = ObservedBlockV3(
            (0, 0, 0), "minecraft:oak_slab",
            CollisionShapeV3("boxes", (AabbV3(0, 0, 0, 1, .5, 1),)),
            None, ("surface_depth",),
        )
        barrier = ObservedBlockV3(
            (1, 0, 0), "minecraft:barrier",
            CollisionShapeV3("full_cube"), None, ("body_contact",),
        )
        apply_observed_blocks(world, stamp(session, 1, 1), (partial, barrier))
        visual_air = (
            ObservedBlockV3((0, 0, 0), "minecraft:air", CollisionShapeV3("empty"), None, ("air_query",)),
            ObservedBlockV3((1, 0, 0), "minecraft:air", CollisionShapeV3("empty"), None, ("air_query",)),
        )

        changed = apply_observed_blocks(world, stamp(session, 2, 2), visual_air)

        self.assertEqual(changed, ())
        self.assertEqual(world.view().cell((0, 0, 0)).block.material_key, "minecraft:oak_slab")
        self.assertEqual(world.view().cell((1, 0, 0)).block.material_key, "minecraft:barrier")

    def test_body_contact_air_replaces_remembered_slab(self):
        session = WorldSessionId("state-air-replaces-slab")
        world = WorldKnowledge(session)
        position = (0, 0, 0)
        slab = ObservedBlockV3(
            position, "minecraft:oak_slab",
            CollisionShapeV3("boxes", (AabbV3(0, 0, 0, 1, .5, 1),)),
            None, ("surface_depth",),
        )
        apply_observed_blocks(world, stamp(session, 1, 1), (slab,))
        air = ObservedBlockV3(
            position, "minecraft:air", CollisionShapeV3("empty"), None, ("body_contact",),
        )
        updated = stamp(session, 2, 2)

        self.assertEqual(apply_observed_blocks(world, updated, (air,)), (position,))
        fact = world.view().cell(position)
        self.assertIs(fact.knowledge, CellKnowledge.AIR)
        self.assertEqual(fact.stamp, updated)

    def test_compact_visual_air_preserves_remembered_slab_and_barrier(self):
        from mc2p.contracts.observation_v3 import VisibleAirCellsV3

        session = WorldSessionId("compact-air-preserves-collision")
        world = WorldKnowledge(session)
        slab, barrier = (0, 0, 0), (1, 0, 0)
        world.observe_blocks(stamp(session, 1, 1), {
            slab: BlockGeometry("minecraft:oak_slab", "boxes", (Aabb(0, 0, 0, 1, .5, 1),)),
            barrier: BlockGeometry.full_cube("minecraft:barrier"),
        })
        changed = apply_observed_blocks(
            world, stamp(session, 2, 2), (),
            visible_air_cells=VisibleAirCellsV3((0, 0, 0), (slab, barrier)),
        )

        self.assertEqual(changed, ())
        self.assertEqual(world.view().cell(slab).block.material_key, "minecraft:oak_slab")
        self.assertEqual(world.view().cell(barrier).block.material_key, "minecraft:barrier")

    def test_batch_block_observation_reports_only_semantic_changes(self):
        session = WorldSessionId("classified-block-refresh")
        world = WorldKnowledge(session)
        stone = BlockGeometry.full_cube("minecraft:stone")
        dirt = BlockGeometry.full_cube("minecraft:dirt")

        first, first_changes = world.observe_blocks_with_changes(
            stamp(session, 1, 1), {(0, 0, 0): stone, (1, 0, 0): stone},
        )
        first_view = world.view()
        second, second_changes = world.observe_blocks_with_changes(
            stamp(session, 2, 2), {(0, 0, 0): stone, (1, 0, 0): stone},
        )
        second_view = world.view()
        third, third_changes = world.observe_blocks_with_changes(
            stamp(session, 3, 3), {(0, 0, 0): dirt, (1, 0, 0): stone},
        )

        self.assertEqual(first.applied_count, 2)
        self.assertEqual(first_changes, ((0, 0, 0), (1, 0, 0)))
        self.assertEqual(second.applied_count, 2)
        self.assertEqual(second_changes, ())
        self.assertEqual(second_view.geometry_revision, first_view.geometry_revision)
        self.assertGreater(second_view.evidence_revision, first_view.evidence_revision)
        self.assertEqual(third.applied_count, 2)
        self.assertEqual(third_changes, ((0, 0, 0),))


class GeometryTests(unittest.TestCase):
    def test_sweep_cells_match_translated_aabb_in_order(self):
        for body, delta in (
            (Aabb(-2, -1, -1, -1, 0, 0), (0., 0., 0.)),
            (Aabb(-1, -1, -1, 0, 0, 0), (2, 0, 0)),
            (Aabb(1, 0, 1, 2, 2, 2), (-2., 1., -3.)),
            (Aabb(-1.e-10, .2, .9, 1.e-10, .8, 1.1), (0., -.5, .2)),
            (Aabb(.2, 1., .2, .8, 2.8, .8), (-.2, .2, 1.2)),
        ):
            with self.subTest(body=body, delta=delta):
                end = body.moved(*delta)
                start_bounds, end_bounds = body.as_tuple(), end.as_tuple()
                axes = (
                    range(math.floor(min(start_bounds[i], end_bounds[i]) + 1.e-9),
                          math.floor(max(start_bounds[i + 3], end_bounds[i + 3]) - 1.e-9) + 1)
                    for i in range(3)
                )
                self.assertEqual(occupied_cells_for_sweep(body, delta), tuple(product(*axes)))

    def test_sweep_cells_reject_invalid_translations(self):
        body = Aabb(0., 0., 0., 1., 1., 1.)
        for box, delta in (
            (body, (math.nan, 0., 0.)),
            (body, (0., math.inf, 0.)),
            (body, (0., 0., -math.inf)),
            (body, (0., 0., float(2**53))),
            (Aabb(0., 2**53, 0., 1., 2**53 + 1, 1.), (1., 0., 0.)),
            (Aabb(8.e307, 0., 0., 9.e307, 1., 1.), (1.e308, 0., 0.)),
        ):
            with self.subTest(box=box, delta=delta):
                with self.assertRaises(ContractViolation):
                    box.moved(*delta)
                with self.assertRaises(ContractViolation):
                    occupied_cells_for_sweep(box, delta)

    def test_owner_expansion_is_sorted_and_unique_across_cache_cutoff(self):
        for size in (0, 32, 33):
            with self.subTest(size=size):
                cells = tuple((i // 3 - 5, i % 2, -1) for i in reversed(range(size)))
                expected = tuple(sorted({
                    (x, y - depth, z) for x, y, z in cells
                    for depth in range(COLLISION_OWNER_BELOW_REACH_CELLS + 1)
                }))
                self.assertEqual(_possible_owner_cells(cells), expected)
                self.assertEqual(_possible_owner_cells(cells), expected)

    def _sweep_world_except_unknown(self, body, delta, unknown):
        session = WorldSessionId("unknown-owner-sweep")
        world = WorldKnowledge(session)
        world.confirm_air(stamp(session, 1, 1), tuple(
            p for p in required_cells_for_sweep(body, delta) if p not in unknown
        ))
        return world

    def test_scatter15_suggested_leg_ignores_unknowns_outside_actual_sweep(self):
        body = Aabb(34.2, 64., 33.2, 34.8, 65.8, 33.8)
        delta = (2., 0., 3.)
        unknown = ((34, 63, 36), (34, 64, 36), (34, 65, 36))
        world = self._sweep_world_except_unknown(body, delta, unknown)

        for cached in (False, True):
            with self.subTest(cached=cached):
                view = world.view()
                result = sweep(body, delta, view,
                               query_cache=WorldQueryCache(view) if cached else None)
                self.assertIs(result.status, QueryStatus.FEASIBLE)
                self.assertEqual(result.missing_cells, ())
                self.assertTrue(set(unknown) <= set(result.dependencies))
                self.assertEqual(result.dependencies, required_cells_for_sweep(body, delta))

    def test_straight_sweep_ignores_unknown_owner_below_its_maximum_top(self):
        body = Aabb(.2, 64.5, .2, .8, 66.3, .8)
        delta = (2., 0., 0.)
        unknown = ((1, 63, 0),)
        world = self._sweep_world_except_unknown(body, delta, unknown)

        result = sweep(body, delta, world.view())

        self.assertIs(result.status, QueryStatus.FEASIBLE)
        self.assertEqual(result.missing_cells, ())
        self.assertIn(unknown[0], result.dependencies)

    def test_sweep_keeps_unknown_owners_that_can_intersect_motion_or_initial_body(self):
        cases = (
            (Aabb(.2, 64., .2, .8, 65.8, .8), (2., 0., 0.), (1, 63, 0)),
            (Aabb(.2, 64., .2, .8, 65.8, .8), (2., 0., 2.), (1, 64, 1)),
            (Aabb(.2, 64., .2, .8, 65.8, .8), (0., 0., 0.), (0, 64, 0)),
            (Aabb(.2, 64., .2, .8, 65.8, .8), (-2., 0., 0.), (0, 63, 0)),
        )
        for body, delta, owner in cases:
            with self.subTest(delta=delta, owner=owner):
                world = self._sweep_world_except_unknown(body, delta, (owner,))
                result = sweep(body, delta, world.view())
                self.assertIs(result.status, QueryStatus.NEEDS_INFORMATION)
                self.assertEqual(result.missing_cells, (owner,))
                self.assertIn(owner, result.dependencies)

    def test_unknown_sweep_filter_preserves_known_geometry_and_fluid_results(self):
        body = Aabb(.2, 64., .2, .8, 65.8, .8)
        delta = (2., 0., 2.)
        for owner, block, status in (
            ((1, 64, 1), BlockGeometry.full_cube("minecraft:stone"), QueryStatus.BLOCKED),
            ((0, 64, 2), BlockGeometry.full_cube("minecraft:stone"), QueryStatus.FEASIBLE),
            ((0, 64, 2), BlockGeometry.full_cube("minecraft:water", fluid=True), QueryStatus.UNSUPPORTED),
        ):
            with self.subTest(owner=owner, status=status):
                world = self._sweep_world_except_unknown(body, delta, ())
                world.observe_blocks(stamp(world.session, 2, 2), {owner: block})
                result = sweep(body, delta, world.view())
                self.assertIs(result.status, status)
                self.assertEqual(result.missing_cells, ())
                self.assertIn(owner, result.dependencies)

    def test_query_cache_validates_each_new_position_only_once(self):
        session = WorldSessionId("query-cache-validation")
        world = WorldKnowledge(session)
        world.observe_blocks(stamp(session, 1, 1), {
            (0, 0, 0): BlockGeometry.full_cube("minecraft:stone"),
        })
        cache = WorldQueryCache(world.view())

        with patch.object(world_model, "_position", wraps=world_model._position) as validate:
            first = cache.cell((0, 0, 0))
            second = cache.cell((0, 0, 0))

        self.assertIs(first, second)
        self.assertEqual(validate.call_count, 1)

    def test_cross_cell_collision_box_is_owned_by_and_depends_on_source_cell(self):
        session = WorldSessionId("cross-cell-owner")
        world = WorldKnowledge(session)
        body = Aabb(.2, 1.2, .2, .8, 3.0, .8)
        initial = sweep(body, (0.0, 0.0, 0.0), world.view())
        world.confirm_air(stamp(session, 1, 1), initial.missing_cells)
        world.observe_blocks(stamp(session, 2, 2), {
            (0, 0, 0): BlockGeometry(
                "minecraft:cobblestone_wall", "boxes",
                (Aabb(.25, 0.0, .25, .75, 1.5, .75),),
            ),
        })

        result = sweep(body, (0.0, 0.0, 0.0), world.view())

        self.assertIs(result.status, QueryStatus.BLOCKED)
        self.assertIn((0, 0, 0), result.dependencies)

    def test_cross_cell_owner_lookup_works_across_negative_coordinate_boundary(self):
        session = WorldSessionId("negative-cross-cell-owner")
        world = WorldKnowledge(session)
        body = Aabb(-.75, 1.2, .2, -.25, 3.0, .8)
        initial = sweep(body, (0.0, 0.0, 0.0), world.view())
        world.confirm_air(stamp(session, 1, 1), initial.missing_cells)
        world.observe_blocks(stamp(session, 2, 2), {
            (-1, 0, 0): BlockGeometry(
                "minecraft:cobblestone_wall", "boxes",
                (Aabb(.25, 0.0, .25, .75, 1.5, .75),),
            ),
        })

        result = sweep(body, (0.0, 0.0, 0.0), world.view())

        self.assertIs(result.status, QueryStatus.BLOCKED)
        self.assertIn((-1, 0, 0), result.dependencies)

    def test_cross_cell_support_uses_actual_top_and_owner_dependency(self):
        session = WorldSessionId("cross-cell-support")
        world = WorldKnowledge(session)
        body = Aabb(.2, 1.5, .2, .8, 3.3, .8)
        initial = query_support(body, world.view())
        world.confirm_air(stamp(session, 1, 1), initial.missing_cells)
        world.observe_blocks(stamp(session, 2, 2), {
            (0, 0, 0): BlockGeometry(
                "minecraft:cobblestone_wall", "boxes",
                (Aabb(0.0, 0.0, 0.0, 1.0, 1.5, 1.0),),
            ),
        })

        result = query_support(body, world.view())

        self.assertIs(result.status, QueryStatus.FEASIBLE)
        self.assertAlmostEqual(result.support_fraction, 1.0)
        self.assertIn((0, 0, 0), result.dependencies)

    def test_collision_box_extent_is_finite_and_bounded_to_neighbor_cells(self):
        BlockGeometry(
            "minecraft:cobblestone_wall", "boxes",
            (Aabb(0.0, 0.0, 0.0, 1.0, 1.5, 1.0),),
        )
        with self.assertRaisesRegex(ContractViolation, "vertical neighbor extent"):
            BlockGeometry(
                "minecraft:custom", "boxes",
                (Aabb(-.01, 0.0, 0.0, 1.0, 1.0, 1.0),),
            )
        with self.assertRaisesRegex(ContractViolation, "vertical neighbor extent"):
            BlockGeometry(
                "minecraft:custom", "boxes",
                (Aabb(0.0, 0.0, 0.0, 1.0, 1.51, 1.0),),
            )

    def test_integer_support_does_not_read_unreachable_lower_owner(self):
        for height in (64., -60.):
            with self.subTest(height=height):
                session = WorldSessionId("support-owner-reach")
                world = WorldKnowledge(session)
                world.observe_blocks(stamp(session, 1, 1), {
                    (0, int(height)-1, 0): BlockGeometry(
                        "minecraft:smooth_stone_slab", "boxes",
                        (Aabb(0, .5, 0, 1, 1, 1),),
                    ),
                })
                result = query_support(Aabb(.2, height, .2, .8, height+1.8, .8), world.view())
                self.assertIs(result.status, QueryStatus.FEASIBLE)
                self.assertEqual(result.missing_cells, ())
                self.assertNotIn((0, int(height)-2, 0), result.dependencies)

    def test_half_height_support_still_reads_reachable_lower_owner(self):
        session = WorldSessionId("half-height-support-owner")
        world = WorldKnowledge(session)
        world.confirm_air(stamp(session, 1, 1), ((0, 63, 0),))
        body = Aabb(.2, 63.5, .2, .8, 65.3, .8)
        missing = query_support(body, world.view())
        self.assertIs(missing.status, QueryStatus.NEEDS_INFORMATION)
        self.assertIn((0, 62, 0), missing.missing_cells)
        world.observe_blocks(stamp(session, 2, 2), {
            (0, 62, 0): BlockGeometry(
                "minecraft:oak_fence", "boxes",
                (Aabb(.375, 0, .375, .625, 1.5, .625),),
            ),
        })
        supported = query_support(body, world.view())
        self.assertIs(supported.status, QueryStatus.FEASIBLE)
        self.assertIn((0, 62, 0), supported.dependencies)

    def test_support_tolerance_checks_the_block_below_an_integer_boundary(self) -> None:
        session = WorldSessionId("support-tolerance")
        world = WorldKnowledge(session)
        observed = stamp(session, 1, 1)
        world.observe_blocks(observed, {
            (0, 0, 0): BlockGeometry.full_cube("minecraft:grass_block"),
        })
        world.confirm_air(observed, ((0, 1, 0),))
        result = query_support(Aabb(.2, 1.02, .2, .8, 2.82, .8), world.view())
        self.assertIs(result.status, QueryStatus.FEASIBLE)
        self.assertAlmostEqual(result.support_fraction, 1.0)
        self.assertIn((0, 0, 0), result.dependencies)

    def test_sweep_requests_unknown_volume_then_reuses_confirmed_air(self):
        session = WorldSessionId("world-a")
        world = WorldKnowledge(session)
        body = Aabb(.2, 1.0, .2, .8, 2.8, .8)
        first = sweep(body, (2.0, 0.0, 0.0), world.view())
        self.assertIs(first.status, QueryStatus.NEEDS_INFORMATION)
        self.assertTrue(first.missing_cells)
        world.confirm_air(stamp(session, 1, 1), first.missing_cells)
        second = sweep(body, (2.0, 0.0, 0.0), world.view())
        self.assertIs(second.status, QueryStatus.FEASIBLE)
        self.assertFalse(second.missing_cells)

    def test_continuous_sweep_detects_middle_obstacle_with_clear_endpoints(self):
        session = WorldSessionId("world-a")
        world = WorldKnowledge(session)
        body = Aabb(.2, 1.0, .2, .8, 2.8, .8)
        initial = sweep(body, (2.0, 0.0, 0.0), world.view())
        world.confirm_air(stamp(session, 1, 1), initial.missing_cells)
        world.observe_blocks(stamp(session, 2, 2), {
            (1, 1, 0): BlockGeometry.full_cube("minecraft:stone"),
        })
        result = sweep(body, (2.0, 0.0, 0.0), world.view())
        self.assertIs(result.status, QueryStatus.BLOCKED)
        self.assertGreaterEqual(result.first_collision_fraction, 0.0)
        self.assertLess(result.first_collision_fraction, 1.0)

    def test_sweep_allows_touching_at_end_and_moving_away_from_contact(self):
        session = WorldSessionId("world-a")
        world = WorldKnowledge(session)
        world.observe_blocks(stamp(session, 1, 1), {
            (1, 1, 0): BlockGeometry.full_cube("minecraft:stone"),
        })
        toward = Aabb(.2, 1.0, .2, .8, 1.8, .8)
        cells = sweep(toward, (.2, 0.0, 0.0), world.view()).missing_cells
        world.confirm_air(stamp(session, 2, 2), cells)
        self.assertIs(sweep(toward, (.2, 0.0, 0.0), world.view()).status,
                      QueryStatus.FEASIBLE)

        touching = Aabb(.4, 1.0, .2, 1.0, 1.8, .8)
        cells = sweep(touching, (-.1, 0.0, 0.0), world.view()).missing_cells
        world.confirm_air(stamp(session, 3, 3), cells)
        self.assertIs(sweep(touching, (-.1, 0.0, 0.0), world.view()).status,
                      QueryStatus.FEASIBLE)

    def test_sweep_treats_negative_integer_contact_as_contact_when_moving_up(self):
        session = WorldSessionId("negative-contact")
        world = WorldKnowledge(session)
        world.observe_blocks(stamp(session, 1, 1), {
            (19, -61, -8): BlockGeometry.full_cube("minecraft:stone"),
        })
        body = Aabb(
            19.19, -60.00000000000001, -7.88,
            19.81, -58.20000000000001, -7.26,
        )
        movement = (0.0, 1.0e-6, 0.0)
        missing = sweep(body, movement, world.view()).missing_cells
        world.confirm_air(stamp(session, 2, 2), missing)

        self.assertIs(sweep(body, movement, world.view()).status,
                      QueryStatus.FEASIBLE)

    def test_partial_support_is_reported_without_turning_unknown_into_air(self):
        session = WorldSessionId("world-a")
        world = WorldKnowledge(session)
        world.observe_blocks(stamp(session, 1, 1), {
            (0, 0, 0): BlockGeometry.full_cube("minecraft:stone"),
        })
        body = Aabb(.7, 1.0, .2, 1.3, 2.8, .8)
        result = query_support(body, world.view())
        self.assertIs(result.status, QueryStatus.FEASIBLE)
        self.assertGreater(result.support_fraction, 0.0)
        self.assertLess(result.support_fraction, 1.0)

        empty = WorldKnowledge(WorldSessionId("world-b"))
        unknown = query_support(body, empty.view())
        self.assertIs(unknown.status, QueryStatus.NEEDS_INFORMATION)
        empty.confirm_air(stamp(empty.session, 1, 1), unknown.missing_cells)
        unsupported = query_support(body, empty.view())
        self.assertIs(unsupported.status, QueryStatus.BLOCKED)
        self.assertEqual(unsupported.support_fraction, 0.0)


if __name__ == "__main__":
    unittest.main()
