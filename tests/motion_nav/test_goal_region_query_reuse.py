"""Equivalent terminal queries reuse facts only within one admission."""
import unittest
from unittest.mock import patch
from dataclasses import replace
import math

from mc2p.contracts.common import ContractViolation
from mc2p.motion_nav import route_admission as admission
from mc2p.motion_nav import support_surfaces as surfaces
from mc2p.motion_nav.world_model import ObservationStamp
from tests.motion_nav.test_f2_ground_completion_region import region_fixture


class GoalRegionQueryReuseTests(unittest.TestCase):
    def test_region_and_terminal_queries_share_one_fact_cache(self):
        backend, surface, goal = region_fixture()
        world = backend.world._world
        caches = []
        original = surfaces.query_support

        def record(*args, **kwargs):
            caches.append(kwargs.get("query_cache"))
            return original(*args, **kwargs)

        with patch.object(surfaces, "query_support", side_effect=record):
            admission.RouteAdmitter._goal_completion(world, surface, goal, None, surface.position)
        self.assertTrue(caches)
        self.assertTrue(all(cache is not None for cache in caches))
        self.assertEqual(len({id(cache) for cache in caches}), 1)

    def test_connection_reuse_keeps_complete_surface_and_endpoints(self):
        backend, surface, _ = region_fixture()
        world = backend.world._world
        queries = admission._GoalRegionQueries(world)
        expected = surfaces.query_standable_connection(world, surface, surface.position, surface.position)
        with patch.object(admission, "query_standable_connection", wraps=surfaces.query_standable_connection) as query:
            self.assertEqual(queries.connection(surface, surface.position, surface.position), expected)
            self.assertEqual(queries.connection(surface, surface.position, surface.position), expected)
            self.assertEqual(query.call_count, 1)
            incoming = (surface.position[0] + .01, *surface.position[1:])
            queries.connection(surface, surface.position, incoming)
            queries.connection(replace(surface, dependencies=()), surface.position, surface.position)
            queries.connection(surface, incoming, surface.position)
            self.assertEqual(query.call_count, 4)

    def test_unknown_clearance_keeps_missing_cells_when_reused(self):
        backend, surface, _ = region_fixture()
        position = tuple(math.floor(value) for value in surface.position)
        backend.truth.invalidate(
            ObservationStamp(backend.truth.session, 9999, 9999, "test-clock", 9999),
            (position,),
        )
        world = backend.truth.view()
        expected = surfaces.query_standable_connection(
            world, surface, surface.position, surface.position,
        )
        self.assertIs(expected.status, surfaces.QueryStatus.NEEDS_INFORMATION)
        self.assertIn(position, expected.missing_cells)
        queries = admission._GoalRegionQueries(world)
        self.assertEqual(queries.connection(surface, surface.position, surface.position), expected)
        self.assertEqual(queries.connection(surface, surface.position, surface.position), expected)

    def test_reuse_rejects_expired_world(self):
        backend, surface, _ = region_fixture()
        world = backend.world._world
        queries = admission._GoalRegionQueries(world)
        queries.connection(surface, surface.position, surface.position)
        position = surface.dependencies[0]
        backend.truth.invalidate(ObservationStamp(world.session, 9999, 9999, "test-clock", 9999), (position,))
        with self.assertRaises(ContractViolation):
            queries.connection(surface, surface.position, surface.position)


if __name__ == "__main__":
    unittest.main()
