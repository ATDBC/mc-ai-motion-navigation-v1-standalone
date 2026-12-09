from __future__ import annotations

from dataclasses import replace
import unittest

from mc2p.motion_nav.geometry import QueryStatus, sweep
from mc2p.motion_nav.runtime_adapter import BodyState
from mc2p.motion_nav.support_surfaces import (
    SurfaceNodeId, _solid_surface_for_body, query_standable_connection,
    query_support_surfaces, query_surface_by_id, standable_region_in_goal,
    surface_for_body, validate_standable_region,
)
from mc2p.motion_nav.world_model import (
    Aabb, BlockGeometry, CellKnowledge, ObservationStamp, WorldKnowledge, WorldSessionId,
)


def surface_world(blocks, *, known_y=range(-2, 6), unknown_cells=()):
    session = WorldSessionId("b07-surfaces")
    world = WorldKnowledge(session)
    observed = ObservationStamp(session, 1, 1, "test-clock", 50_000_000)
    world.confirm_air(observed, tuple(
        (x, y, z)
        for x in range(-1, 2)
        for y in known_y
        for z in range(-1, 2)
        if (x, y, z) not in unknown_cells
    ))
    world.observe_blocks(observed, blocks)
    return world


class B07SupportSurfaceTests(unittest.TestCase):
    def test_full_cube_support_shields_unknown_collision_owner_below_it(self):
        session = WorldSessionId("b07-surface-covered-unknown")
        world = WorldKnowledge(session)
        observed = ObservationStamp(session, 1, 1, "test-clock", 50_000_000)
        world.confirm_air(observed, ((0, 0, 0), (0, 1, 0)))
        world.observe_blocks(observed, {
            (0, -1, 0): BlockGeometry.full_cube("minecraft:stone"),
        })

        result = query_support_surfaces(world.view(), 0, 0, 0.0, 0.0)

        self.assertIs(result.status, QueryStatus.FEASIBLE)
        self.assertEqual(result.surfaces[0].position, (.5, 0.0, .5))
        # D124 proved that a full-cube support owns this boundary.  The broad
        # collision candidate below it is deliberately absent from the proof.
        self.assertNotIn((0, -2, 0), result.dependencies)
        self.assertIn((0, -1, 0), result.dependencies)

    def test_top_slab_support_does_not_require_unreachable_lower_owner(self):
        session = WorldSessionId("b07-top-slab-covered-unknown")
        world = WorldKnowledge(session)
        observed = ObservationStamp(session, 1, 1, "test-clock", 50_000_000)
        world.confirm_air(observed, ((0, 0, 0), (0, 1, 0)))
        world.observe_blocks(observed, {
            (0, -1, 0): BlockGeometry(
                "minecraft:smooth_stone_slab", "boxes",
                (Aabb(0, .5, 0, 1, 1, 1),),
            ),
        })

        result = query_support_surfaces(world.view(), 0, 0, 0.0, 0.0)

        self.assertIs(result.status, QueryStatus.FEASIBLE)
        self.assertNotIn((0, -2, 0), result.dependencies)

    def test_completion_selection_and_validation_ignore_unreachable_lower_owner(self):
        for height in (64., -60.):
            with self.subTest(height=height):
                session = WorldSessionId("completion-owner-reach")
                world = WorldKnowledge(session)
                observed = ObservationStamp(session, 1, 1, "test-clock", 50_000_000)
                world.confirm_air(observed, tuple(
                    (x, y, z) for x in range(-1, 2)
                    for y in (int(height), int(height)+1)
                    for z in range(-1, 2)
                ))
                world.observe_blocks(observed, {
                    (x, int(height)-1, z): BlockGeometry(
                        "minecraft:smooth_stone_slab", "boxes",
                        (Aabb(0, .5, 0, 1, 1, 1),),
                    ) for x in range(-1, 2) for z in range(-1, 2)
                })
                view = world.view()
                surfaces = query_support_surfaces(view, 0, 0, height, height)
                self.assertIs(surfaces.status, QueryStatus.FEASIBLE)
                goal = Aabb(.3, height-.05, .3, .7, height+.05, .7)
                surface = surfaces.surfaces[0]
                selected = standable_region_in_goal(view, surface, goal)
                self.assertIs(selected.status, QueryStatus.FEASIBLE)
                checked = validate_standable_region(view, surface, goal,
                                                    selected.completion_region)
                self.assertIs(checked.status, QueryStatus.FEASIBLE)
                self.assertEqual(selected.missing_cells, ())
                self.assertEqual(checked.missing_cells, ())

    def test_bottom_slab_covers_unknown_collision_owner_below_it(self):
        session = WorldSessionId("b07-bottom-slab-covered-unknown")
        world = WorldKnowledge(session)
        observed = ObservationStamp(session, 1, 1, "test-clock", 50_000_000)
        world.confirm_air(observed, ((0, 0, 0), (0, 1, 0)))
        world.observe_blocks(observed, {
            (0, -1, 0): BlockGeometry(
                "minecraft:smooth_stone_slab", "boxes",
                (Aabb(0, 0, 0, 1, .5, 1),),
            ),
        })

        view = world.view()
        result = query_support_surfaces(view, 0, 0, -.5, .5)

        # The slab fills the entire 0.5-block reach of the lower owner.
        self.assertIs(result.status, QueryStatus.FEASIBLE)
        self.assertEqual(result.surfaces[0].position, (.5, -.5, .5))
        self.assertNotIn((0, -2, 0), result.dependencies)
        goal = Aabb(.35, -.55, .35, .65, -.45, .65)
        surface = result.surfaces[0]
        selected = standable_region_in_goal(view, surface, goal)
        self.assertIs(selected.status, QueryStatus.FEASIBLE)
        revalidated = validate_standable_region(
            view, surface, goal, selected.completion_region,
        )
        self.assertIs(revalidated.status, QueryStatus.FEASIBLE)
        for proof in (selected, revalidated):
            self.assertIn((0, -1, 0), proof.dependencies)
            self.assertNotIn((0, -2, 0), proof.dependencies)

    def test_observed_slab_contact_keeps_the_canonical_start_with_lower_unknown(self):
        world = surface_world({
            (0, 64, 0): BlockGeometry("minecraft:smooth_stone_slab", "boxes",
                                      (Aabb(0, 0, 0, 1, .5, 1),)),
        }, known_y=range(64, 68)).view()
        position = (.481, 64.5, .67)
        body = Aabb(.181, 64.5, .37, .781, 66.3, .97)
        broad = query_support_surfaces(world, 0, 0, 63.5, 65.5)
        self.assertIs(broad.status, QueryStatus.NEEDS_INFORMATION)
        self.assertIn((0, 62, 0), broad.missing_cells)
        band = query_support_surfaces(world, 0, 0, 64., 65. - 1.e-7,
                                      allow_partial_surfaces=True)
        self.assertEqual(len(band.surfaces), 1)
        self.assertEqual(
            _solid_surface_for_body(world, position, body), (band.surfaces[0].node_id, ()),
        )

    def test_observed_slab_contact_does_not_remove_unknown_next_to_footprint(self):
        world = surface_world({
            (0, 64, 0): BlockGeometry("minecraft:smooth_stone_slab", "boxes",
                                      (Aabb(0, 0, 0, 1, .5, 1),)),
        }, known_y=range(64, 68)).view()
        position = (.85, 64.5, .5)
        body = Aabb(.55, 64.5, .2, 1.15, 66.3, .8)
        node, missing = _solid_surface_for_body(world, position, body)
        self.assertIsNone(node)
        self.assertIn((1, 63, 0), missing)

    def test_observed_slab_edge_entry_with_known_neighbor_ignores_buried_lower_unknown(self):
        # Stepping up onto a bottom slab edge (support < 0.5) over known lower stone
        # must still resolve the slab start surface instead of reporting y-2 below it.
        world = surface_world({
            (-1, 63, 0): BlockGeometry.full_cube("minecraft:stone"),
            (0, 64, 0): BlockGeometry("minecraft:smooth_stone_slab", "boxes",
                                      (Aabb(0, 0, 0, 1, .5, 1),)),
        }, known_y=range(64, 68)).view()
        position = (-.19, 64.5, .5)
        body = Aabb(-.49, 64.5, .2, .11, 66.3, .8)
        band = query_support_surfaces(world, 0, 0, 64., 65. - 1.e-7,
                                      allow_partial_surfaces=True)
        self.assertEqual(len(band.surfaces), 1)
        self.assertEqual(
            _solid_surface_for_body(world, position, body), (band.surfaces[0].node_id, ()),
        )

    def test_carpet_and_open_trapdoor_preserve_unknown_lower_owner(self):
        for material, box in (
            ("white_carpet", Aabb(0, 0, 0, 1, .0625, 1)),
            ("oak_trapdoor", Aabb(0, 0, 0, .1875, 1, 1)),
        ):
            with self.subTest(material=material):
                world = surface_world({(0, 0, 0): BlockGeometry(
                    f"minecraft:{material}", "boxes", (box,))}, known_y=range(0, 5))
                result = query_support_surfaces(world.view(), 0, 0, 0., 1.)
                self.assertIs(result.status, QueryStatus.NEEDS_INFORMATION)
                self.assertIn((0, -1, 0), result.missing_cells)

    def test_bottom_slab_has_same_support_and_clearance_over_air_fence_or_wall(self):
        slab = BlockGeometry("minecraft:smooth_stone_slab", "boxes",
                             (Aabb(0, 0, 0, 1, .5, 1),))
        fence = BlockGeometry("minecraft:oak_fence", "boxes",
                              (Aabb(.375, 0, .375, .625, 1.5, .625),))
        wall = BlockGeometry("minecraft:cobblestone_wall", "boxes",
                             (Aabb(.25, 0, .25, .75, 1.5, .75),))
        body = Aabb(.2, .5, .2, .8, 2.3, .8)
        for lower in (None, fence, wall):
            with self.subTest(lower=lower):
                blocks = {(0, 0, 0): slab}
                if lower is not None:
                    blocks[0, -1, 0] = lower
                world = surface_world(blocks).view()
                result = query_support_surfaces(world, 0, 0, .5, .5)
                self.assertIs(result.status, QueryStatus.FEASIBLE)
                self.assertEqual(len(result.surfaces), 1)
                surface = result.surfaces[0]
                self.assertEqual(surface.position, (.5, .5, .5))
                self.assertEqual((surface.region.min_x, surface.region.min_z,
                                  surface.region.max_x, surface.region.max_z), (0., 0., 1., 1.))
                self.assertEqual(surface.materials, ("minecraft:smooth_stone_slab",))
                self.assertIs(sweep(body, (0., 0., .05), world).status, QueryStatus.FEASIBLE)

    def test_current_surface_query_does_not_require_an_owner_two_cells_below(self):
        session = WorldSessionId("b07-current-surface-owner-reach")
        world = WorldKnowledge(session)
        observed = ObservationStamp(session, 1, 1, "test-clock", 50_000_000)
        world.confirm_air(observed, ((0, 0, 0), (0, 1, 0)))
        world.observe_blocks(observed, {
            (0, -1, 0): BlockGeometry.full_cube("minecraft:stone"),
        })

        result = query_support_surfaces(world.view(), 0, 0, -1.0, 1.0)

        self.assertIs(result.status, QueryStatus.FEASIBLE)
        self.assertNotIn((0, -3, 0), result.dependencies)

    def test_bottom_and_top_slabs_keep_their_actual_surface_height(self):
        bottom = surface_world({
            (0, 0, 0): BlockGeometry(
                "minecraft:smooth_stone_slab", "boxes",
                (Aabb(0, 0, 0, 1, .5, 1),),
            ),
        })
        top = surface_world({
            (0, 0, 0): BlockGeometry(
                "minecraft:smooth_stone_slab", "boxes",
                (Aabb(0, .5, 0, 1, 1, 1),),
            ),
        })

        lower = query_support_surfaces(bottom.view(), 0, 0, 0.0, 2.0)
        upper = query_support_surfaces(top.view(), 0, 0, 0.0, 2.0)

        self.assertIs(lower.status, QueryStatus.FEASIBLE)
        self.assertEqual(tuple(surface.position[1] for surface in lower.surfaces), (.5,))
        self.assertIs(upper.status, QueryStatus.FEASIBLE)
        self.assertEqual(tuple(surface.position[1] for surface in upper.surfaces), (1.0,))

    def test_same_column_surfaces_have_distinct_stable_ids(self):
        world = surface_world({
            (0, 0, 0): BlockGeometry.full_cube("minecraft:stone"),
            (0, 4, 0): BlockGeometry.full_cube("minecraft:stone"),
        }, known_y=range(-2, 8))

        first = query_support_surfaces(world.view(), 0, 0, 1.0, 5.0)
        second = query_support_surfaces(world.view(), 0, 0, 1.0, 5.0)

        self.assertEqual(first.surfaces, second.surfaces)
        self.assertEqual(tuple(surface.position[1] for surface in first.surfaces), (1.0, 5.0))
        self.assertEqual(
            tuple(surface.node_id for surface in first.surfaces),
            (SurfaceNodeId(0, 0, 1, 0), SurfaceNodeId(0, 0, 5, 0)),
        )

    def test_stair_upper_tread_is_a_standable_surface_but_fence_top_is_not(self):
        stair = surface_world({
            (0, 0, 0): BlockGeometry(
                "minecraft:oak_stairs", "boxes",
                (
                    Aabb(0, 0, 0, 1, .5, 1),
                    Aabb(0, .5, .5, 1, 1, 1),
                ),
            ),
        })
        fence = surface_world({
            (0, 0, 0): BlockGeometry(
                "minecraft:oak_fence", "boxes",
                (Aabb(.375, 0, .375, .625, 1.5, .625),),
            ),
        })

        stair_result = query_support_surfaces(stair.view(), 0, 0, 0.0, 2.0)
        fence_result = query_support_surfaces(fence.view(), 0, 0, 0.0, 2.0)

        self.assertIs(stair_result.status, QueryStatus.FEASIBLE)
        self.assertEqual(
            tuple(surface.position[1] for surface in stair_result.surfaces),
            (.5, 1.0),
        )
        self.assertLess(stair_result.surfaces[0].position[2], .5)
        self.assertIs(fence_result.status, QueryStatus.BLOCKED)
        self.assertEqual(fence_result.surfaces, ())

    def test_adjacent_boxes_at_same_height_form_one_surface_component(self):
        world = surface_world({
            (0, 0, 0): BlockGeometry(
                "minecraft:oak_stairs", "boxes",
                (
                    Aabb(0, 0, 0, .5, 1, 1),
                    Aabb(.5, 0, 0, 1, 1, 1),
                ),
            ),
        })

        result = query_support_surfaces(world.view(), 0, 0, 0.0, 2.0)

        self.assertIs(result.status, QueryStatus.FEASIBLE)
        self.assertEqual(len(result.surfaces), 1)
        self.assertEqual(result.surfaces[0].position, (.5, 1.0, .5))

    def test_carpet_and_snow_layers_preserve_fractional_height(self):
        carpet = surface_world({
            (0, 0, 0): BlockGeometry(
                "minecraft:white_carpet", "boxes",
                (Aabb(0, 0, 0, 1, 1 / 16, 1),),
            ),
        })
        snow = surface_world({
            (0, 0, 0): BlockGeometry(
                "minecraft:snow", "boxes",
                (Aabb(0, 0, 0, 1, 6 / 16, 1),),
            ),
        })

        carpet_result = query_support_surfaces(carpet.view(), 0, 0, 0.0, 1.0)
        snow_result = query_support_surfaces(snow.view(), 0, 0, 0.0, 1.0)

        self.assertEqual(carpet_result.surfaces[0].position[1], 1 / 16)
        self.assertEqual(snow_result.surfaces[0].position[1], 6 / 16)

    def test_only_ground_queries_use_thin_snow_foundation_with_real_layer_height(self):
        snow_cell, floor_cell = (0, 0, 0), (0, -1, 0)
        for layers in (1, 2, 3, 4):
            with self.subTest(layers=layers):
                height = (layers - 1) / 8
                snow = (BlockGeometry.empty("minecraft:snow") if layers == 1
                        else BlockGeometry("minecraft:snow", "boxes",
                            (Aabb(0, 0, 0, 1, height, 1),)))
                world = surface_world({snow_cell: snow}, unknown_cells=(floor_cell,)).view()
                strict = query_support_surfaces(world, 0, 0, 0., .4)

                grounded = query_support_surfaces(world, 0, 0, 0., .4, allow_thin_snow=True)

                self.assertEqual(strict.missing_cells, (floor_cell,))
                self.assertEqual(strict.surfaces, ())
                self.assertIs(grounded.status, QueryStatus.FEASIBLE)
                surface, = grounded.surfaces
                self.assertEqual(surface.position, (.5, height, .5))
                self.assertTrue({floor_cell, snow_cell}.issubset(surface.dependencies))
                foundation, = surface.thin_snow_foundations
                self.assertEqual((foundation.floor_cell, foundation.snow_cell, foundation.layers),
                                 (floor_cell, snow_cell, layers))
                self.assertEqual(foundation.nominal_floor_y, 0.)
                self.assertEqual(foundation.minimum_feet_y, -.125 if layers == 1 else height)
                self.assertIs(world.cell(floor_cell).knowledge, CellKnowledge.UNKNOWN)
                self.assertIsNone(query_surface_by_id(world, surface.node_id)[0])
                self.assertEqual(query_surface_by_id(
                    world, surface.node_id, allow_thin_snow=True)[0], surface)

    def test_explicit_snow_query_uses_observed_ground_and_keeps_carpet_and_thick_snow_strict(self):
        snow_cell, floor_cell = (0, 0, 0), (0, -1, 0)
        one_layer = BlockGeometry.empty("minecraft:snow")
        soul_sand = BlockGeometry("minecraft:soul_sand", "boxes", (Aabb(0, 0, 0, 1, .875, 1),))
        carpet = BlockGeometry("minecraft:white_carpet", "boxes", (Aabb(0, 0, 0, 1, .0625, 1),))
        thick_snow = BlockGeometry("minecraft:snow", "boxes", (Aabb(0, 0, 0, 1, .5, 1),))
        cases = (
            ({snow_cell: one_layer}, (), None),
            ({snow_cell: one_layer, floor_cell: soul_sand}, (), -.125),
            ({snow_cell: carpet}, (floor_cell,), None),
            ({snow_cell: thick_snow}, (floor_cell,), .5),
        )
        for blocks, unknown, feet_y in cases:
            with self.subTest(blocks=blocks):
                world = surface_world(blocks, unknown_cells=unknown).view()
                minimum_y = min(feet_y, 0.) if feet_y is not None else 0.
                strict = query_support_surfaces(world, 0, 0, minimum_y, .5)
                grounded = query_support_surfaces(
                    world, 0, 0, minimum_y, .5, allow_thin_snow=True)
                self.assertEqual(grounded, strict)
                if feet_y is None:
                    self.assertEqual(grounded.surfaces, ())
                else:
                    surface, = grounded.surfaces
                    self.assertEqual(surface.position[1], feet_y)
                    self.assertEqual(surface.thin_snow_foundations, ())

    def test_thin_snow_ground_view_keeps_real_facts_and_only_models_explicit_unknown_floor(self):
        from mc2p.motion_nav.thin_snow import thin_snow_foundation, thin_snow_ground_view

        snow_cell, floor_cell = (0, 0, 0), (0, -1, 0)
        adjacent_snow, adjacent_floor = (1, 0, 0), (1, -1, 0)
        snow = BlockGeometry.empty("minecraft:snow")
        knowledge = surface_world({snow_cell: snow, adjacent_snow: snow},
                                  unknown_cells=(floor_cell, adjacent_floor))
        world = knowledge.view()
        foundation = thin_snow_foundation(world, floor_cell)
        self.assertIsNotNone(foundation)

        nominal = thin_snow_ground_view(world, (foundation,))
        lowered = thin_snow_ground_view(world, (foundation,), lowered=frozenset({floor_cell}))

        self.assertEqual(nominal.cell(floor_cell).block.world_boxes(floor_cell)[0].max_y, 0.)
        self.assertEqual(lowered.cell(floor_cell).block.world_boxes(floor_cell)[0].max_y, -.125)
        self.assertIs(nominal.cell(adjacent_floor).knowledge, CellKnowledge.UNKNOWN)
        self.assertEqual(nominal.cell(adjacent_snow), world.cell(adjacent_snow))
        self.assertIs(world.cell(floor_cell).knowledge, CellKnowledge.UNKNOWN)
        next_stamp = ObservationStamp(world.session, 2, 2, "test-clock", 100_000_000)
        knowledge.confirm_air(next_stamp, (floor_cell,))
        updated = knowledge.view()
        self.assertIsNone(thin_snow_foundation(updated, floor_cell))
        self.assertIs(thin_snow_ground_view(updated, (foundation,)).cell(floor_cell).knowledge,
                      CellKnowledge.AIR)

    def test_standing_body_matches_the_nominal_node_from_either_one_layer_foot_height(self):
        snow_cell, floor_cell = (0, 0, 0), (0, -1, 0)
        world = surface_world({snow_cell: BlockGeometry.empty("minecraft:snow")},
                              unknown_cells=(floor_cell,)).view()
        stamp = world.cell(snow_cell).stamp
        for feet_y in (0., -.125):
            with self.subTest(feet_y=feet_y):
                body = BodyState(world.session, 1, stamp, (.5, feet_y, .5), (0., 0., 0.),
                    0., 0., "standing", Aabb(.2, feet_y, .2, .8, feet_y + 1.8, .8),
                    True, False, True)
                strict = surface_for_body(world, body)
                self.assertIn(floor_cell, strict[1])
                self.assertEqual(surface_for_body(world, body, allow_thin_snow=True),
                                 (SurfaceNodeId(0, 0, 0, 0), ()))
                airborne = replace(body, is_on_ground=False)
                self.assertEqual(surface_for_body(world, airborne, allow_thin_snow=True),
                                 surface_for_body(world, airborne))

    def test_thin_snow_connection_reuses_native_clearance_and_tracks_both_source_cells(self):
        snow_cells = ((0, 0, 0), (1, 0, 0))
        floor_cells = ((0, -1, 0), (1, -1, 0))
        knowledge = surface_world(dict.fromkeys(snow_cells, BlockGeometry.empty("minecraft:snow")),
                                  unknown_cells=floor_cells)
        world = knowledge.view()
        a, b = (.5, 0., .5), (1.5, 0., .5)
        surface, = query_support_surfaces(world, 1, 0, 0., 0., allow_thin_snow=True).surfaces
        strict = query_standable_connection(world, surface, b, a)
        self.assertIs(strict.status, QueryStatus.NEEDS_INFORMATION)

        grounded = query_standable_connection(world, surface, b, a, allow_thin_snow=True)

        self.assertIs(grounded.status, QueryStatus.FEASIBLE)
        self.assertEqual(grounded.position, b)
        self.assertTrue(set(snow_cells + floor_cells).issubset(grounded.dependencies))
        self.assertIs(query_standable_connection(
            world, surface, b, a, allow_thin_snow=True, ordinary_only=True).status,
            QueryStatus.BLOCKED)

        observed = ObservationStamp(world.session, 2, 2, "test-clock", 100_000_000)
        knowledge.observe_blocks(observed, {
            floor_cells[1]: BlockGeometry("minecraft:oak_fence", "boxes",
                (Aabb(.375, 0, .375, .625, 1.5, .625),)),
        })
        changed = query_standable_connection(knowledge.view(), surface, b, a, allow_thin_snow=True)
        self.assertIs(changed.status, QueryStatus.BLOCKED)

    def test_unknown_column_fact_is_not_silently_ignored(self):
        session = WorldSessionId("b07-surface-unknown")
        world = WorldKnowledge(session)

        result = query_support_surfaces(world.view(), 0, 0, 0.0, 2.0)

        self.assertIs(result.status, QueryStatus.NEEDS_INFORMATION)
        self.assertTrue(result.missing_cells)
        self.assertEqual(result.surfaces, ())

    def test_surface_dependencies_include_shape_owner_and_clearance(self):
        world = surface_world({
            (0, 0, 0): BlockGeometry(
                "minecraft:dirt_path", "boxes",
                (Aabb(0, 0, 0, 1, 15 / 16, 1),),
            ),
        })

        result = query_support_surfaces(world.view(), 0, 0, 0.0, 2.0)

        self.assertIs(result.status, QueryStatus.FEASIBLE)
        self.assertIn((0, 0, 0), result.dependencies)
        self.assertIn((0, 0, 0), result.surfaces[0].dependencies)


if __name__ == "__main__":
    unittest.main()
