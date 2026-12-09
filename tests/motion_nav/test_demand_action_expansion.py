"""Check that directional action pruning preserves usable surface edges."""
from collections import Counter
from contextlib import contextmanager
from dataclasses import replace
from pathlib import Path
import pickle
import sys
import unittest
from unittest.mock import Mock, patch

from mc2p.motion_nav import exploration_search as search
from mc2p.motion_nav import known_map_planner as planner
from mc2p.motion_nav.actions.registry import ACTION_REGISTRY
from mc2p.motion_nav.actions.walk import WALK_SPEC
from mc2p.motion_nav.connection_cache import PlannerConnectionCache
from mc2p.motion_nav.geometry import QueryStatus
from mc2p.motion_nav.navigation_session import NavigationSessionProfiles
from mc2p.motion_nav.planner_worker import _execute_job, _PlanningJob
from mc2p.motion_nav.step_transition import StepEdge
from mc2p.motion_nav.world_model import Aabb, BlockGeometry
from tests.motion_nav.test_b07_step_transition import step_world
from tests.motion_nav.test_b07_support_surfaces import surface_world
from tests.motion_nav.test_d161_connection_cache import altered
from tests.motion_nav.test_d161_demand_actions import fixture
from tests.motion_nav.test_exploration_search_worker import worker_fixture


STONE = BlockGeometry.full_cube('minecraft:stone')
GAP_BOUNDS = planner.KnownMapBounds(-1, 5, -3, 4, -1, 1, True, 3)


@contextmanager
def action_calls(select=lambda start, end: True):
    generators = {spec.build_edges.__code__: spec.kind_name for spec in ACTION_REGISTRY.specs}
    calls = Counter()
    previous = sys.getprofile()

    def count(frame, event, arg):
        if (event == 'call' and frame.f_code in generators
                and select(frame.f_locals['start'], frame.f_locals['end'])):
            calls[generators[frame.f_code]] += 1

    sys.setprofile(count)
    try:
        yield calls
    finally:
        sys.setprofile(previous)


def east_from_origin(start, end):
    return (start.node_id.column_x == 0 and start.node_id.column_z == 0
            and end.node_id.column_x > 0 and end.node_id.column_z == 0)


@contextmanager
def east_worker_work():
    connections = []
    original = planner._SurfaceExpander._build_edges

    def connect(expander, start, end, *args, **kwargs):
        if east_from_origin(start, end):
            connections.append(end.node_id.column_x)
        return original(expander, start, end, *args, **kwargs)

    with (patch.object(planner._SurfaceExpander, '_build_edges', connect),
          action_calls(east_from_origin) as actions):
        yield connections, actions


def detour_job():
    world, task = worker_fixture(length=5)
    # A wall cuts the direct line, leaving a known Walk detour on either side.
    world = altered(world, {(2, y, 0): STONE for y in range(1, 5)})
    actions = tuple(spec.kind_name for spec in ACTION_REGISTRY.edge_generation_specs)
    task = replace(task, identity=replace(task.identity, enabled_actions=actions),
                   scope_bounds=planner.KnownMapBounds(-1, 6, 1, 1, -1, 1, True, 3))
    return world, task


class DemandActionExpansionTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.profiles = NavigationSessionProfiles.load(
            Path(__file__).resolve().parents[2] / 'config/motion-navigation')

    def expander(self, world, bounds, **kwargs):
        return planner._SurfaceExpander(
            world, bounds, self.profiles.ground, self.profiles.action_profiles,
            allow_partial_surfaces=True, **kwargs,
        )

    def test_flat_direction_skips_all_strict_actions_and_keeps_walk(self):
        snapshot = fixture('flat-complete')
        walk_only = self.expander(snapshot.world, snapshot.bounds, enabled_action_specs=(WALK_SPEC,))
        start = walk_only.column(0, 0)[0].node_id
        expected = walk_only.outgoing(start)
        self.assertEqual(len(expected), 2)

        graph = self.expander(snapshot.world, snapshot.bounds)
        # These columns have already supplied their support and frontier facts.
        for x in range(-4, 5):
            graph.column(x, 0)
        with (patch.object(graph, 'column', wraps=graph.column) as column,
              patch.object(graph, '_build_edges', wraps=graph._build_edges) as connect,
              action_calls() as calls):
            actual = graph.outgoing(start)

        self.assertEqual(actual, expected)
        self.assertEqual(calls, Counter(walk=2))
        self.assertTrue(all(abs(call.args[0]) <= 1 for call in column.call_args_list))
        self.assertTrue(all(abs(call.args[1].node_id.column_x) <= 1
                            for call in connect.call_args_list))

    def gap_expander(self, world, **kwargs):
        return self.expander(world, GAP_BOUNDS, **kwargs)

    def test_gap_in_one_direction_is_kept_when_another_direction_can_walk(self):
        flat, _ = worker_fixture(length=4)
        world = altered(flat, {(1, 0, 0): flat.cell((1, 1, 0))})
        graph = self.gap_expander(world)
        start = graph.column(0, 0)[0]
        self.assertNotIn((2, 0), graph.columns)

        edges = graph.outgoing(start.node_id)

        self.assertTrue(any(type(edge) is planner.SurfaceWalkEdge for edge in edges))
        landing = graph.columns[2, 0][0].node_id
        self.assertTrue(any(type(edge) is planner.SurfaceJumpGapEdge and edge.end == landing
                            for edge in edges))

    def test_half_block_step_still_builds_up_and_down_edges(self):
        world = step_world().view()
        bounds = planner.KnownMapBounds(0, 1, 0, 1, 0, 0, True, 2)
        graph = self.expander(world, bounds)
        low = graph.column(0, 0)[0]
        high = graph.column(1, 0)[0]

        self.assertEqual((low.position[1], high.position[1]), (.5, 1.0))
        for start, end, direction in ((low, high, 'up'), (high, low, 'down')):
            with self.subTest(direction=direction):
                self.assertIn(direction, {edge.direction for edge in graph.outgoing(start.node_id)
                                          if type(edge) is StepEdge and edge.end == end.node_id})

    def test_one_block_rise_still_builds_jump_up(self):
        world = surface_world({(0, 0, 0): STONE, (1, 0, 0): STONE, (1, 1, 0): STONE}).view()
        bounds = planner.KnownMapBounds(0, 1, 1, 2, 0, 0, True, 2)
        graph = self.expander(world, bounds)
        low = graph.column(0, 0)[0]
        high = graph.column(1, 0)[0]

        self.assertEqual((low.position[1], high.position[1]), (1., 2.))
        self.assertTrue(any(type(edge) is planner.SurfaceJumpUpEdge and edge.end == high.node_id
                            for edge in graph.outgoing(low.node_id)))

    def test_two_faces_in_one_column_are_filtered_independently(self):
        slab = BlockGeometry('minecraft:smooth_stone_slab', 'boxes', (Aabb(0, 0, 0, 1, .5, 1),))
        stairs = BlockGeometry('minecraft:oak_stairs', 'boxes', (
            Aabb(0, 0, 0, 1, .5, 1), Aabb(0, .5, .5, 1, 1, 1),
        ))
        world = surface_world({(0, 0, 0): slab, (1, 0, 0): stairs}).view()
        bounds = planner.KnownMapBounds(0, 1, 0, 1, 0, 0, True, 2)
        graph = self.expander(world, bounds)
        start = graph.column(0, 0)[0]
        level, upper = graph.column(1, 0)

        self.assertEqual((start.position[1], level.position[1], upper.position[1]), (.5, .5, 1.))
        with (action_calls(lambda left, right: right.node_id == level.node_id) as level_calls,
              patch.object(graph, '_build_edges', wraps=graph._build_edges) as connect):
            edges = graph.outgoing(start.node_id)

        self.assertEqual(level_calls['step'], 0)
        self.assertEqual({call.args[1].node_id for call in connect.call_args_list},
                         {level.node_id, upper.node_id})
        self.assertTrue(any(type(edge) is StepEdge and edge.end == upper.node_id for edge in edges))

    def test_unresolved_near_column_keeps_the_original_far_query(self):
        world, _ = worker_fixture(length=4)
        unknown = (1, 1, 0)
        graph = self.gap_expander(altered(world, {unknown: None}))
        start = graph.column(0, 0)[0]
        self.assertEqual(graph.column(1, 0), ())
        self.assertIs(graph.column_status[1, 0], QueryStatus.NEEDS_INFORMATION)
        graph.column(2, 0)

        with patch.object(graph, 'column', wraps=graph.column) as column:
            graph.outgoing(start.node_id)

        self.assertIn((2, 0), [call.args[:2] for call in column.call_args_list])
        self.assertIn(unknown, {blocker.position for blocker in graph._planning_blockers})

    def test_proved_near_face_prunes_far_connections_in_a_partial_column(self):
        world, _ = worker_fixture(length=4)
        unknown = (1, -3, 0)
        graph = self.gap_expander(altered(world, {unknown: None}))
        start = graph.column(0, 0)[0]
        middle, = graph.column(1, 0)
        self.assertEqual(middle.position[1], start.position[1])
        self.assertIs(graph.column_status[1, 0], QueryStatus.NEEDS_INFORMATION)
        for x in range(2, 5):
            graph.column(x, 0)

        with patch.object(graph, '_build_edges', wraps=graph._build_edges) as connect:
            edges = graph.outgoing(start.node_id)

        east_targets = [call.args[1].node_id for call in connect.call_args_list
                        if east_from_origin(*call.args)]
        self.assertEqual(east_targets, [middle.node_id])
        self.assertTrue(any(type(edge) is planner.SurfaceWalkEdge and edge.end == middle.node_id
                            for edge in edges))
        self.assertIn(unknown, {blocker.position for blocker in graph._planning_blockers})

    def test_pruned_jump_does_not_read_uncached_far_column(self):
        observed, _ = worker_fixture(length=4)
        unknown = (2, -3, 0)
        world = altered(observed, {unknown: None})

        def expand(demand_actions):
            graph = self.gap_expander(
                world, options=planner.SurfacePlannerOptions(demand_actions=demand_actions),
            )
            start = graph.column(0, 0)[0].node_id
            graph.column(1, 0)
            self.assertIs(graph.column_status[1, 0], QueryStatus.FEASIBLE)
            self.assertNotIn((2, 0), graph.columns)
            return graph, graph.outgoing(start)

        native, native_edges = expand(False)
        self.assertTrue(any(blocker.position == unknown
                            and blocker.kind is planner.PlanningBlockerKind.SUPPORT
                            and blocker.frontier_kind is planner.PlanningFrontierKind.SEARCH_EDGE
                            for blocker in native._planning_blockers))
        self.assertFalse(native.complete)

        graph, edges = expand(True)
        self.assertNotIn((2, 0), graph.columns)
        self.assertNotIn(unknown, {blocker.position for blocker in graph._planning_blockers})
        self.assertTrue(graph.complete)
        self.assertEqual(graph.scope_truncated, native.scope_truncated)
        self.assertEqual(edges, native_edges)

    def test_near_fact_change_invalidates_cache_and_restores_gap_edge(self):
        world, _ = worker_fixture(length=4)
        middle = (1, 0, 0)
        cache = PlannerConnectionCache()
        flat = self.gap_expander(world, connection_cache=cache)
        flat.column(1, 0)
        landing = flat.column(2, 0)[0].node_id
        start = flat.column(0, 0)[0].node_id
        first = flat.outgoing(start)
        self.assertFalse(any(type(edge) is planner.SurfaceJumpGapEdge and edge.end == landing
                             for edge in first))

        opened = altered(world, {middle: world.cell((1, 1, 0))})
        gap = self.gap_expander(opened, connection_cache=cache)
        edges = gap.outgoing(start)

        self.assertTrue(cache.stats['content_invalidations'])
        jump, = (edge for edge in edges
                 if type(edge) is planner.SurfaceJumpGapEdge and edge.end == landing)
        self.assertIn(middle, jump.dependencies)

    def test_planning_worker_uses_directional_pruning(self):
        world, task = detour_job()
        job = _PlanningJob(planner.KnownMapSnapshot(world, task.scope_bounds), task.ground_profile,
                           task.ground_mode_profile, task.action_profiles, task.request_template)

        with east_worker_work() as (connections, calls):
            result = _execute_job(job)

        self.assertIs(result.status, planner.SurfacePlanningStatus.COMPLETE)
        self.assertEqual(set(connections), {1})
        self.assertGreater(calls['walk'], 0)
        self.assertEqual(set(calls), {'walk'})

    def test_exploration_worker_uses_directional_pruning(self):
        world, task = detour_job()
        facts = {position: search.fact_value(fact)
                 for position, fact in world.known_cells(search._fact_scope(task.scope_bounds))}
        pipe = Mock()
        pipe.recv_bytes.side_effect = [pickle.dumps({
            'kind': 'search', 'task': task, 'stamp': task.body.stamp, 'forgotten': (),
            'facts': search._pack_fact_delta(facts),
        }), pickle.dumps({'kind': 'close'})]

        with east_worker_work() as (connections, calls):
            search._exploration_search_process(pipe)

        message = pickle.loads(pipe.send_bytes.call_args.args[0])
        self.assertEqual(message['kind'], 'result', message.get('error'))
        result = search.SearchResult.from_wire(message['result'])
        self.assertEqual(result.status, 'complete')
        self.assertGreater(dict(result.metrics)['astar_calls'], 0)
        self.assertEqual(set(connections), {1})
        self.assertGreater(calls['walk'], 0)
        self.assertEqual(set(calls), {'walk'})


if __name__ == '__main__':
    unittest.main()
