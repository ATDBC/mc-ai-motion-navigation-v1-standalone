"""Jump planning depends on the arc and on known intermediate walking surfaces."""
from dataclasses import replace
import unittest
from unittest.mock import patch

from mc2p.motion_nav import air_motion, known_map_planner
from mc2p.motion_nav.actions.jump_gap import JUMP_GAP_SPEC
from mc2p.motion_nav.actions.long_jump import LONG_JUMP_SPEC
from mc2p.motion_nav.air_motion import query_air_motion
from mc2p.motion_nav.connection_cache import PlannerConnectionCache
from mc2p.motion_nav.exploration_search import _OptimisticTerrain
from mc2p.motion_nav.geometry import QueryStatus
from mc2p.motion_nav.known_map_planner import (
    KnownMapBounds, PlanningBlockerKind, _SurfaceExpander,
)
from mc2p.motion_nav.world_model import BlockGeometry
from tests.motion_nav.test_d161_connection_cache import altered
from tests.motion_nav.test_exploration_search_worker import worker_fixture


JUMPS = ((JUMP_GAP_SPEC, 2), (LONG_JUMP_SPEC, 4))
NARROW = KnownMapBounds(-1, 6, 1, 1, -1, 1, True, 2)
WIDE = KnownMapBounds(-1, 6, -3, 4, -1, 1, True, 2)
STONE = BlockGeometry.full_cube("minecraft:stone")


def pit(distance):
    world, task = worker_fixture(length=distance)
    known_air = world.cell((0, 2, 0))
    gap = {(x, 0, 0): known_air for x in range(1, distance)}
    return altered(world, gap), task


def expander(world, task, spec, bounds=WIDE, cache=None):
    return _SurfaceExpander(
        world, bounds, task.ground_profile, task.action_profiles,
        allow_partial_surfaces=True, enabled_action_specs=(spec,),
        connection_cache=cache,
    )


def endpoints(graph, distance):
    return tuple(
        next(node for node in graph.column(x, 0) if node.position[1] == 1.)
        for x in (0, distance)
    )


def action_blockers(graph):
    return {
        blocker.position for blocker in graph._planning_blockers
        if blocker.kind is PlanningBlockerKind.ACTION_PRECONDITION
    }


class JumpMiddleColumnTests(unittest.TestCase):
    def test_lazy_graph_matches_precomputed_edges(self):
        for spec, distance in JUMPS:
            world, task = pit(distance)
            for arc in (None, (distance // 2, 3, 0)):
                with self.subTest(action=spec.kind_name, unknown_arc=arc):
                    view = world if arc is None else altered(world, {arc: None})
                    with (patch.dict(air_motion._AIR_MOTION_TEMPLATES, clear=True),
                          patch.object(known_map_planner, 'register_air_motion_templates',
                                       air_motion.prepare_air_motion_templates)):
                        graph = expander(view, task, spec)
                        begin, end = endpoints(graph, distance)
                        expected = (graph._build_edges(begin, end),
                                    graph._build_edges(end, begin))
                    with patch.dict(air_motion._AIR_MOTION_TEMPLATES, clear=True):
                        graph = expander(view, task, spec)
                        begin, end = endpoints(graph, distance)
                        actual = (graph._build_edges(begin, end),
                                  graph._build_edges(end, begin))
                    self.assertEqual(actual, expected)
                    if arc is None:
                        self.assertTrue(actual[0])

    def test_deep_unknown_does_not_change_edge_when_search_range_grows(self):
        for spec, distance in JUMPS:
            with self.subTest(action=spec.kind_name):
                world, task = pit(distance)
                deep = (distance - 1, -3, 0)
                world = altered(world, {deep: None})
                narrow = expander(world, task, spec, NARROW)
                wide = expander(world, task, spec)
                expected = narrow._build_edges(*endpoints(narrow, distance))
                actual = wide._build_edges(*endpoints(wide, distance))
                self.assertIs(narrow.column_status[deep[0], deep[2]], QueryStatus.BLOCKED)
                self.assertIs(wide.column_status[deep[0], deep[2]], QueryStatus.NEEDS_INFORMATION)
                self.assertIn((deep, PlanningBlockerKind.SUPPORT), {
                    (blocker.position, blocker.kind) for blocker in wide._planning_blockers
                })
                self.assertEqual(len(expected), 1)
                self.assertEqual(actual, expected)

    def test_known_walkable_surface_prunes_jump_at_both_search_ranges(self):
        for spec, distance in JUMPS:
            world, task = pit(distance)
            middle = distance - 1
            world = altered(world, {(middle, 0, 0): STONE, (middle, -3, 0): None})
            for bounds, status in ((NARROW, QueryStatus.FEASIBLE),
                                   (WIDE, QueryStatus.NEEDS_INFORMATION)):
                with self.subTest(action=spec.kind_name, bounds=bounds):
                    graph = expander(world, task, spec, bounds)
                    self.assertEqual(graph._build_edges(*endpoints(graph, distance)), ())
                    self.assertIs(graph.column_status[middle, 0], status)
                    self.assertIn(1., [node.position[1] for node in graph.column(middle, 0)])

    def test_arc_obstacle_blocks_jump_and_unknown_arc_cell_requests_information(self):
        for spec, distance in JUMPS:
            world, task = pit(distance)
            arc = (distance // 2, 3, 0)
            for fact, status in ((STONE, QueryStatus.BLOCKED),
                                 (None, QueryStatus.NEEDS_INFORMATION)):
                with self.subTest(action=spec.kind_name, status=status):
                    graph = expander(altered(world, {arc: fact}), task, spec)
                    start, end = endpoints(graph, distance)
                    profile = next(p for p in spec.edge_profile(graph.edge_context)
                                   if p.horizontal_cells == distance)
                    query = query_air_motion(graph.world, start.surface, end.surface, profile)
                    self.assertIs(query.status, status)
                    self.assertEqual(graph._build_edges(start, end), ())
                    if status is QueryStatus.NEEDS_INFORMATION:
                        self.assertEqual(query.missing_cells, (arc,))
                        self.assertEqual(action_blockers(graph), {arc})

    def test_unknown_landing_support_is_an_action_blocker(self):
        for spec, distance in JUMPS:
            with self.subTest(action=spec.kind_name):
                world, task = pit(distance)
                original = expander(world, task, spec)
                start, end = endpoints(original, distance)
                # Keep every sampled landing footprint off LongJump's second
                # known landing block, so this tests the selected support.
                start = replace(start, surface=replace(start.surface, position=(.4, 1., .5)))
                self.assertEqual(len(spec.build_edges(original.edge_context, start, end)), 1)
                support = (distance, 0, 0)
                graph = expander(altered(world, {support: None}), task, spec)
                profile = next(p for p in spec.edge_profile(graph.edge_context)
                               if p.horizontal_cells == distance)
                query = query_air_motion(graph.world, start.surface, end.surface, profile)
                self.assertIs(query.status, QueryStatus.NEEDS_INFORMATION)
                self.assertIn(support, query.missing_cells)
                self.assertEqual(spec.build_edges(graph.edge_context, start, end), ())
                self.assertIn(support, action_blockers(graph))

    def test_cached_jump_and_cached_prune_expire_when_middle_surface_changes(self):
        for spec, distance in JUMPS:
            gap, task = pit(distance)
            bridge = altered(gap, {(distance - 1, 0, 0): STONE})
            for before, after, had_edge in ((gap, bridge, True), (bridge, gap, False)):
                with self.subTest(action=spec.kind_name, had_edge=had_edge):
                    cache = PlannerConnectionCache()
                    for snapshot, expected in ((before, had_edge), (before, had_edge),
                                               (after, not had_edge)):
                        graph = expander(snapshot, task, spec, cache=cache)
                        self.assertEqual(
                            bool(graph._build_edges(*endpoints(graph, distance))), expected,
                        )
                    hit = "connection_success_hits" if had_edge else "connection_failure_hits"
                    self.assertEqual(cache.stats[hit], 1)
                    self.assertEqual(cache.stats["connection_queries"], 2)
                    self.assertGreater(cache.stats["content_invalidations"], 0)

    def test_unsupported_middle_still_prunes_jump(self):
        for spec, distance in JUMPS:
            with self.subTest(action=spec.kind_name):
                world, task = pit(distance)
                middle = distance - 1
                world = altered(world, {
                    (middle, -3, 0): BlockGeometry("minecraft:water", "empty", fluid=True),
                })
                graph = expander(world, task, spec)
                start, end = endpoints(graph, distance)
                self.assertEqual(graph._build_edges(start, end), ())
                self.assertIs(graph.column_status[middle, 0], QueryStatus.UNSUPPORTED)

    def test_optimistic_floor_prunes_jump_until_gap_opening_is_known(self):
        world, task = pit(2)
        deep = (1, -3, 0)
        opening = (1, 0, 0)
        walk = known_map_planner.seconds_to_planning_ticks(
            1. / task.ground_profile.maximum_speed_blocks_per_second)
        for seen in (False, True):
            with self.subTest(opening_seen=seen):
                updates = {deep: None}
                if not seen:
                    updates[opening] = None
                actual = altered(world, updates)
                graph = expander(actual, task, JUMP_GAP_SPEC)
                terrain = _OptimisticTerrain(graph, 1., walk, True)
                self.assertEqual(terrain.site((1, 1., 0)), not seen)
                self.assertEqual(terrain.compatible((0, 1., 0), (2, 1., 0), 'jump_gap'), seen)
                edges = graph._build_edges(*endpoints(graph, 2))
                self.assertIs(graph.column_status[1, 0], QueryStatus.NEEDS_INFORMATION)
                self.assertEqual(bool(edges), seen)
