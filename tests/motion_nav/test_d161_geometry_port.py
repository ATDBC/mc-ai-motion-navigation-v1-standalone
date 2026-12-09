"""Exact geometry contracts for ordinary adjacency and air-template paths."""
from dataclasses import replace
import unittest
from unittest.mock import patch

from mc2p.motion_nav import air_motion as air, route_validation as routes
from mc2p.motion_nav import support_surfaces as surfaces
from mc2p.motion_nav.geometry import QueryStatus
from mc2p.motion_nav.movement_transition import MovementMode
from mc2p.motion_nav.world_model import BlockGeometry, WorldQueryCache
from tests.motion_nav.test_b09_air_transitions import air_profile
from tests.motion_nav.test_d161_fast_paths import known_world, reads, surface


class GeometryPortTests(unittest.TestCase):
    def assert_walk_exact(self, world, start, end, *, cached=False):
        kwargs = dict(query_cache=WorldQueryCache(world)) if cached else {}
        with reads() as actual_reads:
            actual = routes.query_surface_walk_edge(world, start, end, **kwargs)
        kwargs = dict(query_cache=WorldQueryCache(world)) if cached else {}
        with reads() as expected_reads:
            expected = routes.query_surface_walk_edge(
                world, start, end, fast_path=False, **kwargs)
        self.assertEqual(actual, expected)
        self.assertEqual(actual_reads, expected_reads)
        return actual, actual_reads

    def test_walk_guard_stops_at_shadowing_block_before_floor(self):
        cube = BlockGeometry.full_cube('minecraft:stone')
        world = known_world({(0, -1, 0): cube, (0, -1, 1): cube,
                             (0, 0, 1): cube})
        for cached in (False, True):
            with self.subTest(cached=cached):
                result, touched = self.assert_walk_exact(
                    world, surface(0, 0), surface(0, 1), cached=cached)
                self.assertIs(result[0], QueryStatus.BLOCKED)
                self.assertNotIn((0, -1, 1), touched)

    def test_walk_hits_all_directions_without_sweep(self):
        cube = BlockGeometry.full_cube('minecraft:stone')
        for x, z in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            world = known_world({(0, -1, 0): cube, (x, -1, z): cube})
            start, end = surface(0, 0), surface(x, z)
            for cached in (False, True):
                self.assert_walk_exact(world, start, end, cached=cached)
                kwargs = dict(query_cache=WorldQueryCache(world)) if cached else {}
                with patch.object(routes, 'sweep', side_effect=AssertionError('sweep')):
                    self.assertIs(routes.query_surface_walk_edge(
                        world, start, end, **kwargs)[0], QueryStatus.FEASIBLE)

    def test_walk_offset_unknown_and_partial_fallback_reads(self):
        from mc2p.motion_nav.world_model import Aabb
        cube = BlockGeometry.full_cube('minecraft:stone')
        slab = BlockGeometry('minecraft:stone_slab', 'boxes',
                             (Aabb(0., 0., 0., 1., .5, 1.),))
        start, end = surface(0, 0), surface(1, 0)
        for blocks, missing in (({(0, -1, 0): cube, (1, -1, 0): cube},
                                 ((1, 1, 0),)),
                                ({(0, -1, 0): slab, (1, -1, 0): cube}, ())):
            world = known_world(blocks, missing)
            self.assert_walk_exact(world, start, end)
        world = known_world({(0, -1, 0): cube, (1, -1, 0): cube})
        self.assert_walk_exact(world, replace(start, position=(.5, 0., .8)),
                               replace(end, position=(1.5, 0., .8)))

    def test_warm_cache_and_point_memo_preserve_exact_walk_reads(self):
        from mc2p.motion_nav.world_model import Aabb
        cube = BlockGeometry.full_cube('minecraft:stone')
        world = known_world({(0, -1, 0): cube, (1, -1, 0): cube})
        start, end = surface(0, 0), surface(1, 0)
        cache = WorldQueryCache(world)
        routes.query_surface_walk_edge(world, start, end, query_cache=cache,
                                       fast_path=False)
        body = Aabb(.2, 0., .2, .8, 1.8, .8)
        surfaces._region_support(body, world, query_cache=cache)
        surfaces._region_sweep(body, (0., 0., 0.), world, query_cache=cache)
        self.assertGreater(len(world._point_queries), 0)
        native_cache = WorldQueryCache(world)
        native_cache._facts.update(cache._facts)
        native_cache._boxes.update(cache._boxes)
        with reads() as actual_reads:
            actual = routes.query_surface_walk_edge(world, start, end,
                                                    query_cache=cache)
        with reads() as native_reads:
            native = routes.query_surface_walk_edge(world, start, end,
                query_cache=native_cache, fast_path=False)
        self.assertEqual(actual, native)
        self.assertEqual(actual_reads, native_reads)

    def test_air_blocked_recovery_exact_complete_native_reads(self):
        profile = air_profile(MovementMode.JUMP_GAP)
        air.prepare_air_motion_templates(iter((profile,)))
        cube = BlockGeometry.full_cube('minecraft:grass_block')
        world = known_world({(0, -1, 0): cube, (0, -1, 2): cube,
                             (0, -1, 3): cube, (0, 0, 3): cube,
                             (0, 1, 3): cube})
        args = world, surface(0, 0), surface(0, 2), profile
        with reads() as actual_reads:
            actual = air.query_air_motion(*args)
        with reads() as native_reads:
            native = air.query_air_motion(*args, fast_path=False)
        self.assertEqual(actual, native)
        self.assertEqual(actual_reads, native_reads)
        self.assertIn((0, -1, 3), actual_reads)

    def test_air_reentry_and_all_directions_hit_without_native_sweep(self):
        profile = air_profile(MovementMode.JUMP_GAP)
        profiles = air.prepare_air_motion_templates(iter((profile,)))
        self.assertEqual(profiles, (profile,))
        self.assertEqual(air.prepare_air_motion_templates(profiles), profiles)
        cube = BlockGeometry.full_cube('minecraft:grass_block')
        for ux, uz in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            world = known_world({(ux * d, -1, uz * d): cube for d in (0, 2, 3)})
            args = world, surface(0, 0), surface(ux * 2, uz * 2), profile
            with reads() as native_reads:
                native = air.query_air_motion(*args, fast_path=False)
            with patch.object(air, 'sweep', side_effect=AssertionError('sweep')), reads() as actual_reads:
                actual = air.query_air_motion(*args)
            self.assertIs(actual.status, QueryStatus.FEASIBLE)
            self.assertEqual(actual, native)
            self.assertEqual(actual_reads, native_reads)

    def test_cold_air_query_builds_only_the_requested_template(self):
        profile = air_profile(MovementMode.JUMP_GAP)
        cube = BlockGeometry.full_cube('minecraft:grass_block')
        world = known_world({(0, -1, z): cube for z in (0, 2, 3)})
        args = world, surface(0, 0), surface(0, 2), profile
        expected = air.query_air_motion(*args, fast_path=False)
        with (patch.dict(air._AIR_MOTION_TEMPLATES, clear=True),
              patch.object(air, '_build_air_motion_template',
                           wraps=air._build_air_motion_template) as build):
            air.register_air_motion_templates((profile,))
            build.assert_not_called()
            self.assertEqual(air.query_air_motion(*args), expected)
            self.assertEqual(air.query_air_motion(*args), expected)
            build.assert_called_once_with(profile, (0, 1))


if __name__ == '__main__':
    unittest.main()
