"""Exact region point reuse follows the world view and its dependency sections."""
from dataclasses import replace
import unittest
from unittest.mock import patch

from mc2p.contracts.common import ContractViolation
from mc2p.motion_nav import support_surfaces as surfaces
from mc2p.motion_nav.geometry import QueryStatus, query_support, sweep
from mc2p.motion_nav.world_model import (
    Aabb, BlockGeometry, ObservationStamp, WorldKnowledge, WorldQueryCache,
    WorldSessionId, WorldView,
)
from tests.motion_nav.test_f2_ground_completion_region import region_fixture


class PointQueryReuseTests(unittest.TestCase):
    def setUp(self):
        self.known = WorldKnowledge(WorldSessionId('t130-points'))
        self.body = Aabb(.2, 16., .2, .8, 17.8, .8)
        self.cells = tuple((0, y, 0) for y in range(14, 18))
        self.known.confirm_air(self.stamp(1), self.cells)

    def stamp(self, sequence):
        return ObservationStamp(self.known.session, sequence, sequence, 't130-clock', sequence)

    def support(self, view, body=None, **kwargs):
        return surfaces._region_support(body or self.body, view,
                                        query_cache=WorldQueryCache(view), **kwargs)

    def clearance(self, view, body=None, delta=(0., 0., 0.)):
        return surfaces._region_sweep(body or self.body, delta, view,
                                      query_cache=WorldQueryCache(view))

    def test_same_view_shares_points_across_independent_fact_caches(self):
        view = self.known.view()
        with patch.object(surfaces, 'query_support', wraps=query_support) as support:
            first = self.support(view)
            self.assertIs(self.support(view), first)
            self.assertEqual(support.call_count, 1)
        with patch.object(surfaces, 'sweep', wraps=sweep) as clearance:
            first = self.clearance(view)
            self.assertIs(self.clearance(view), first)
            self.assertEqual(clearance.call_count, 1)

    def test_new_view_reuses_unchanged_dependency_sections(self):
        first_view = self.known.view()
        support = self.support(first_view)
        clearance = self.clearance(first_view)
        # This changes the world revision in a different horizontal section.
        self.known.confirm_air(self.stamp(2), ((40, 16, 0),))
        next_view = self.known.view()
        with patch.object(surfaces, 'query_support', wraps=query_support) as query:
            self.assertIs(self.support(next_view), support)
            self.assertEqual(query.call_count, 0)
        with patch.object(surfaces, 'sweep', wraps=sweep) as query:
            self.assertIs(self.clearance(next_view), clearance)
            self.assertEqual(query.call_count, 0)

    def test_evidence_refresh_reuses_only_the_new_view(self):
        view = self.known.view()
        first = self.support(view)
        self.known.confirm_air(self.stamp(2), self.cells)
        with self.assertRaisesRegex(ContractViolation, 'expired'):
            self.support(view)
        with patch.object(surfaces, 'query_support', wraps=query_support) as query:
            self.assertIs(self.support(self.known.view()), first)
            self.assertEqual(query.call_count, 0)

    def test_changed_dependency_invalidates_across_frames(self):
        view = self.known.view()
        first = self.support(view)
        dependency = (0, 15, 0)
        self.assertIn(dependency, first.dependencies)
        self.known.invalidate(self.stamp(2), (dependency,))
        next_view = self.known.view()
        expected = query_support(self.body, next_view)
        with patch.object(surfaces, 'query_support', wraps=query_support) as query:
            actual = self.support(next_view)
            self.assertEqual(actual, expected)
            self.assertEqual(query.call_count, 1)
        self.assertIs(actual.status, QueryStatus.NEEDS_INFORMATION)
        self.assertIn(dependency, actual.missing_cells)
        with self.assertRaisesRegex(ContractViolation, 'expired'):
            self.support(view)

    def test_sweep_dependency_above_section_boundary_invalidates(self):
        view = self.known.view()
        first = self.clearance(view)
        # The broad lower owner y=15 checks its covering cell y=16.
        dependency = (0, 16, 0)
        self.assertIn(dependency, first.dependencies)
        self.known.invalidate(self.stamp(2), (dependency,))
        next_view = self.known.view()
        with patch.object(surfaces, 'sweep', wraps=sweep) as query:
            actual = self.clearance(next_view)
            self.assertEqual(actual, sweep(self.body, (0., 0., 0.), next_view))
            self.assertEqual(query.call_count, 1)
        self.assertIn(dependency, actual.missing_cells)
        with self.assertRaisesRegex(ContractViolation, 'expired'):
            self.clearance(view)

    def test_detached_unknowns_remain_unknown_and_views_do_not_share(self):
        view = WorldView.detached(self.known.session, 0, 0, {})
        first = self.support(view)
        self.assertIs(first.status, QueryStatus.NEEDS_INFORMATION)
        self.assertTrue(first.missing_cells)
        self.assertIs(self.support(view), first)
        separate = WorldView.detached(self.known.session, 0, 0, {})
        with patch.object(surfaces, 'query_support', wraps=query_support) as query:
            self.assertEqual(self.support(separate), first)
            self.assertEqual(query.call_count, 1)

    def test_replaced_detached_view_does_not_copy_point_results(self):
        view = WorldView.detached(self.known.session, 0, 0, {})
        self.assertIs(self.support(view).status, QueryStatus.NEEDS_INFORMATION)
        known_view = self.known.view()
        separate = replace(view, geometry_revision=1,
                           _snapshot_facts={p: known_view.cell(p) for p in self.cells})
        expected = query_support(self.body, separate)
        self.assertIs(expected.status, QueryStatus.BLOCKED)
        self.assertEqual(self.support(separate), expected)
        self.assertIsNot(separate._point_queries, view._point_queries)

    def assert_unknown_becomes_known(self, kind, block, body_x, body_y):
        known = WorldKnowledge(WorldSessionId('t130-unknown-transition'))
        body = Aabb(body_x + .2, float(body_y), .2, body_x + .8, body_y + 1.8, .8)
        dependency = (body_x, body_y - 1 if kind == 'support' else body_y, 0)
        remaining = tuple((body_x, y, 0) for y in range(body_y - 2, body_y + 3)
                          if (body_x, y, 0) != dependency)
        known.confirm_air(ObservationStamp(known.session, 1, 1, 't130-clock', 1), remaining)
        view = known.view()
        cached_query = self.support if kind == 'support' else self.clearance
        raw_query = query_support if kind == 'support' else sweep
        raw_name = 'query_support' if kind == 'support' else 'sweep'
        with patch.object(surfaces, raw_name, wraps=raw_query) as query:
            first = cached_query(view, body)
            self.assertIs(first.status, QueryStatus.NEEDS_INFORMATION)
            self.assertIn(dependency, first.missing_cells)
            self.assertEqual(query.call_count, 1)
            query.reset_mock()
            self.assertIs(cached_query(view, body), first)
            self.assertEqual(query.call_count, 0)

        stamp = ObservationStamp(known.session, 2, 2, 't130-clock', 2)
        if block:
            known.observe_blocks(stamp, {dependency: BlockGeometry.full_cube('minecraft:stone')})
        else:
            known.confirm_air(stamp, (dependency,))
        next_view = known.view()
        expected = (query_support(body, next_view) if kind == 'support'
                    else sweep(body, (0., 0., 0.), next_view))
        expected_status = (QueryStatus.FEASIBLE if block else QueryStatus.BLOCKED
                           ) if kind == 'support' else (
                               QueryStatus.BLOCKED if block else QueryStatus.FEASIBLE)
        with patch.object(surfaces, raw_name, wraps=raw_query) as query:
            actual = cached_query(next_view, body)
            self.assertEqual(query.call_count, 1)
            self.assertEqual(actual, expected)
            self.assertIsNot(actual, first)
            self.assertIs(actual.status, expected_status)
            self.assertNotIn(dependency, actual.missing_cells)
            query.reset_mock()
            self.assertIs(cached_query(known.view(), body), actual)
            self.assertEqual(query.call_count, 0)

    def test_unknown_to_air_invalidates_support_points(self):
        for body_x, body_y in ((1, 16), (1, 17), (16, 16)):
            with self.subTest(dependency_x=body_x, dependency_y=body_y - 1):
                self.assert_unknown_becomes_known('support', False, body_x, body_y)

    def test_unknown_to_block_invalidates_support_points(self):
        for body_x, body_y in ((1, 16), (1, 17), (16, 16)):
            with self.subTest(dependency_x=body_x, dependency_y=body_y - 1):
                self.assert_unknown_becomes_known('support', True, body_x, body_y)

    def test_unknown_to_air_invalidates_sweep_points(self):
        for body_x, body_y in ((1, 17), (1, 16), (16, 17)):
            with self.subTest(dependency_x=body_x, dependency_y=body_y):
                self.assert_unknown_becomes_known('sweep', False, body_x, body_y)

    def test_unknown_to_block_invalidates_sweep_points(self):
        for body_x, body_y in ((1, 17), (1, 16), (16, 17)):
            with self.subTest(dependency_x=body_x, dependency_y=body_y):
                self.assert_unknown_becomes_known('sweep', True, body_x, body_y)

    def test_all_body_coordinates_and_tolerance_distinguish_queries(self):
        view = self.known.view()
        with patch.object(surfaces, 'query_support', wraps=query_support) as query:
            self.support(view)
            for name in ('min_x', 'min_y', 'min_z', 'max_x', 'max_y', 'max_z'):
                self.support(view, replace(self.body, **{name: getattr(self.body, name) + .001}))
            self.support(view, vertical_tolerance=.06)
            self.assertEqual(query.call_count, 8)

    def test_sweep_motion_and_signed_zero_distinguish_queries(self):
        view = self.known.view()
        with patch.object(surfaces, 'sweep', wraps=sweep) as query:
            self.clearance(view)
            self.clearance(view, delta=(-0., 0., 0.))
            for delta in ((.01, 0., 0.), (0., .01, 0.), (0., 0., .01)):
                self.clearance(view, delta=delta)
            self.assertEqual(query.call_count, 5)
        with patch.object(surfaces, 'query_support', wraps=query_support) as query:
            self.support(view, replace(self.body, min_x=0.))
            self.support(view, replace(self.body, min_x=-0.))
            self.assertEqual(query.call_count, 2)

    def test_both_world_caches_remain_bounded(self):
        view = self.known.view()
        with patch.object(WorldQueryCache, '_MAX_POINT_QUERY_ENTRIES', 4):
            for index in range(9):
                self.support(view, vertical_tolerance=.05 + index * .001)
                self.assertLessEqual(len(view._point_queries), 4)
                self.assertLessEqual(len(self.known._point_queries), 4)

    def test_region_rechecks_material_limits_after_point_reuse(self):
        backend, surface, goal = region_fixture()
        view = backend.world._world
        first = surfaces.standable_region_in_goal(view, surface, goal.region)
        self.assertIs(first.status, QueryStatus.FEASIBLE)
        rejected = surfaces.standable_region_in_goal(
            view, surface, goal.region, allowed_materials=frozenset(),
        )
        self.assertIs(rejected.status, QueryStatus.UNSUPPORTED)
        self.assertEqual(surfaces.standable_region_in_goal(view, surface, goal.region), first)


if __name__ == '__main__':
    unittest.main()
