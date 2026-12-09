"""Live region facts and invalidation over the actual walking band."""
import unittest
from pathlib import Path

from mc2p.contracts.common import ContractViolation
from mc2p.motion_nav.connection_cache import PlannerConnectionCache
from mc2p.motion_nav.exploration_search import _HYPOTHETICAL_SUPPORT
from mc2p.motion_nav.geometry import QueryStatus
from mc2p.motion_nav.ground_navigation import prove_ground_polyline
from mc2p.motion_nav.known_map_planner import KnownMapBounds, SurfacePlanningRequest
from mc2p.motion_nav.navigation_session import NavigationSessionProfiles
from mc2p.motion_nav.route_admission import ActiveRouteTracker, RouteAdmitter
from mc2p.motion_nav.route_validation import (
    ActiveRouteValidationDisposition, GroundCapabilityIdentity, replay_walk_validation_recipe,
)
from mc2p.motion_nav.standing_regions import StandingRegions
from mc2p.motion_nav.support_surfaces import query_support_surfaces
from mc2p.motion_nav.world_model import (
    BlockGeometry, CellKnowledge, ObservationStamp, WorldKnowledge, WorldSessionId, WorldView,
)
from tests.motion_nav.test_b07_step_transition import frame
from tests.motion_nav.test_b07_surface_planning import flat_surface_world, ordinary_profile
from tests.motion_nav.test_d161_connection_cache import altered, edge_query, fixture
from tests.motion_nav.test_navigation_suggested_segment import goal


class MainThreadStandingRegionsTests(unittest.TestCase):
    START = (1.5, 1., 1.5)
    END = (6.5, 1., 6.5)
    WATER = BlockGeometry.empty("minecraft:water", fluid=True)

    @staticmethod
    def stamp(world, tick):
        return ObservationStamp(world.session, tick, tick, "clock", tick * 50_000_000)

    def test_updates_and_invalidations_match_cold_build(self):
        world = flat_surface_world(8)
        view = world.view()
        query = view.standing_query()
        start, end = self.START, self.END
        profile = ordinary_profile()
        dependencies = query.prove(start, end, .3, 0., profile)
        self.assertTrue(dependencies)
        for tick, edit, expected in (
            (2, lambda stamp: world.observe_blocks(stamp, {(3, 1, 3): self.WATER}), None),
            (3, lambda stamp: world.confirm_air(stamp, ((3, 1, 3),)), dependencies),
            (4, lambda stamp: world.invalidate(stamp, ((6, 0, 6),)), None),
        ):
            with self.subTest(tick=tick):
                edit(self.stamp(world, tick))
                current = world.view()
                live = current.standing_query()
                cold = StandingRegions().bind_real(current)
                self.assertEqual(live.prove(start, end, .3, 0., profile), expected)
                self.assertEqual(cold.prove(start, end, .3, 0., profile), expected)
                self.assertEqual(live.regions.tiles[(0, 0)].layers, cold.regions.tiles[(0, 0)].layers)
                self.assertEqual(live.regions.tiles[(0, 0)].blocks, cold.regions.tiles[(0, 0)].blocks)
        with self.assertRaisesRegex(ContractViolation, "expired"):
            query.prove(start, end, .3, 0., profile)

    def test_same_facts_produce_identical_masks_in_all_three_world_views(self):
        world = flat_surface_world(8)
        scope = KnownMapBounds(0, 15, 0, 3, 0, 15, True)
        volume = (0, 15, -4, 8, 0, 15)
        explorer_regions = StandingRegions()
        profile = ordinary_profile()
        water = (3, 1, 3)
        floor = (6, 0, 6)
        facts = dict(world.view().known_cells(volume))
        updates = (
            (None, lambda stamp: None),
            (water, lambda stamp: world.observe_blocks(stamp, {water: self.WATER})),
            (water, lambda stamp: world.confirm_air(stamp, (water,))),
            (floor, lambda stamp: world.invalidate(stamp, (floor,))),
        )
        for tick, (position, apply) in enumerate(updates, 1):
            with self.subTest(tick=tick):
                apply(self.stamp(world, tick))
                live = world.view()
                if position is not None:
                    fact = live.cell(position)
                    if fact.knowledge is CellKnowledge.UNKNOWN:
                        facts.pop(position)
                        explorer_regions.advance({}, (position,))
                    else:
                        facts[position] = fact
                        explorer_regions.advance({position: fact}, ())
                snapshot = WorldView.detached(live.session, live.geometry_revision,
                    live.evidence_revision, facts)
                queries = (live.standing_query(), StandingRegions().bind_real(snapshot, scope),
                           explorer_regions.bind(snapshot, scope, 1, _HYPOTHETICAL_SUPPORT))
                proofs = tuple(query.prove(self.START, self.END, .3, 0., profile, real_only=True)
                               for query in queries)
                self.assertEqual(proofs, (proofs[0],) * len(queries))
                tiles = tuple(query.regions.tiles[(0, 0)] for query in queries)
                def material_masks(tile):
                    return {key: {y: rows for y, rows in layers.items() if any(rows)}
                            for key, (_, layers) in tile.models.items()}

                for rebuilt in tiles[1:]:
                    self.assertEqual(rebuilt.layers, tiles[0].layers)
                    self.assertEqual(rebuilt.blocks, tiles[0].blocks)
                    self.assertEqual(material_masks(rebuilt), material_masks(tiles[0]))

    def test_evicted_section_never_supplies_a_cached_floor(self):
        session = WorldSessionId("standing-region-eviction")
        world = WorldKnowledge(session, max_known_cells=3)
        first, last = self.START, self.START
        floor, feet, head = (1, 0, 1), (1, 1, 1), (1, 2, 1)
        world.observe_blocks(self.stamp(world, 1), {floor: BlockGeometry.full_cube("minecraft:stone")})
        world.confirm_air(self.stamp(world, 2), (feet, head))
        profile = ordinary_profile()
        self.assertTrue(world.view().standing_query().prove(first, last, .3, 0., profile))
        result = world.confirm_air(self.stamp(world, 3), ((20, 1, 20),))
        self.assertEqual(result.evicted_positions, (floor, feet, head))
        self.assertIsNone(world.view().standing_query().prove(first, last, .3, 0., profile))

    def test_water_in_band_or_removed_floor_stops_route(self):
        for cell, block in (((3, 1, 3), self.WATER), ((6, 0, 6), None)):
            with self.subTest(cell=cell):
                world = flat_surface_world(8)
                profile = ordinary_profile()
                initial = frame(world, 2, self.START)
                legs, status, missing = prove_ground_polyline(
                    initial.world, (self.START, self.END), ground_profile=profile)
                self.assertIs(status, QueryStatus.FEASIBLE, missing)
                off_band = (1, 1, 5)
                self.assertIn(cell, legs[0][2])
                self.assertNotIn(off_band, legs[0][2])
                start_surface = query_support_surfaces(initial.world, 1, 1, 1., 1.).surfaces[0]
                request = SurfacePlanningRequest(
                    1, "test-request", "test-goal", 1, world.session.value,
                    start_surface.node_id, legs[-1][0].node_id, goal_state=goal(self.END),
                )
                admitted = RouteAdmitter().admit_ground_polyline(
                    request, initial, legs, ground_profile=profile,
                    capability_identity=GroundCapabilityIdentity.from_profile(profile),
                )
                self.assertIsNotNone(admitted.route, admitted.reason)
                tracker = ActiveRouteTracker(admitted.route)
                world.observe_blocks(self.stamp(world, 3), {off_band: self.WATER})
                view = world.view()
                self.assertEqual(prove_ground_polyline(
                    view, (self.START, self.END), ground_profile=profile), (legs, status, missing))
                self.assertIs(tracker.validate(view, (off_band,)).disposition,
                              ActiveRouteValidationDisposition.UNAFFECTED)
                if block is None:
                    world.confirm_air(self.stamp(world, 4), (cell,))
                else:
                    world.observe_blocks(self.stamp(world, 4), {cell: block})
                self.assertIs(tracker.validate(world.view(), (cell,)).disposition,
                              ActiveRouteValidationDisposition.STOP)

    def test_cached_walk_loses_the_edge_after_water_or_floor_change(self):
        _, initial = fixture()
        cache = PlannerConnectionCache()
        first, state = edge_query(initial, cache)
        self.assertTrue(state[0])
        floor = (1, 0, 0)
        self.assertIn(floor, first._binding.read_cells)
        edge_query(initial, cache)
        prior_hits = cache.stats["connection_success_hits"]
        self.assertGreater(prior_hits, 0)

        outside = altered(initial, {(3, 1, 2): self.WATER})
        self.assertEqual(edge_query(outside, cache)[1], state)
        self.assertGreater(cache.stats["connection_success_hits"], prior_hits)

        for change in ({floor: None}, {(1, 1, 0): self.WATER}):
            with self.subTest(change=change):
                self.assertEqual(edge_query(initial, cache)[1], state)
                changed = altered(initial, change)
                expander = edge_query(changed, cache, end=(0, 1))[0]
                self.assertFalse(any(node.position[1] == 1. for node in expander.column(1, 0)))
                self.assertEqual(expander.outgoing(state[0][0].start),
                    edge_query(changed, None, end=(0, 1))[0].outgoing(state[0][0].start))

    def test_direct_sprint_and_brake_tail_own_their_individual_bands(self):
        world = flat_surface_world(10)
        initial = frame(world, 2, self.START)
        end = (8.5, 1., 1.5)
        start_surface = query_support_surfaces(initial.world, 1, 1, 1., 1.).surfaces[0]
        end_surface = query_support_surfaces(initial.world, 8, 1, 1., 1.).surfaces[0]
        navigation = NavigationSessionProfiles.load(Path("config/motion-navigation"))
        request = SurfacePlanningRequest(
            1, "split-request", "split-goal", 1, world.session.value,
            start_surface.node_id, end_surface.node_id, goal_state=goal(end),
        )
        result = RouteAdmitter().admit_ground_direct(
            request, initial, ground_profile=navigation.ground, ground_modes=navigation.ground_modes,
            capability_identity=GroundCapabilityIdentity.from_profile(navigation.ground),
        )
        self.assertIsNotNone(result.route, result.reason)
        sprint, walk = (recipe for recipe in result.route.validation_plan.recipes
                        if recipe.standable_connection is not None)
        self.assertNotIn((1, 0, 1), walk.dependencies)
        self.assertNotIn((8, 0, 1), sprint.dependencies)
        for recipe in (sprint, walk):
            self.assertEqual(replay_walk_validation_recipe(recipe, initial.world),
                             (QueryStatus.FEASIBLE, recipe.dependencies))


if __name__ == "__main__":
    unittest.main()
