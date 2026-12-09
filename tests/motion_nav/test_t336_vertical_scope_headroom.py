from dataclasses import replace
import unittest
from unittest.mock import patch

from mc2p.contracts import observation_v3
from mc2p.motion_nav import exploration_search as search
from mc2p.motion_nav.connection_cache import PlannerConnectionCache
from mc2p.motion_nav.world_model import Aabb, BlockGeometry, CellFact, CellKnowledge
from scripts.exploration_gauge import load_scene
from tests.motion_nav.test_d169_a1_cross_height_exploration import expander, with_facts
from tests.motion_nav.test_exploration_search_worker import worker_fixture
from tests.sim.explore_runner import run_exploration


def scoped_at(task, height, previous=None):
    x, old_height, z = task.body.position
    body = replace(task.body, position=(x, height, z),
                   body_box=task.body.body_box.moved(0., height - old_height, 0.))
    return search._scope_for_task(replace(task, body=body), previous)


def vertical_bounds(task):
    return task.scope_bounds.min_feet_y, task.scope_bounds.max_feet_y


class VerticalScopeHeadroomTests(unittest.TestCase):
    def test_dirt_path_and_one_block_jump_reuse_scope_and_connection_cache(self):
        world, task = worker_fixture(body_position=(.5, 64., .5), goal=(12.5, 64., .5))
        facts = {(x, y + 63, z): fact for (x, y, z), fact in world._snapshot_facts.items()}
        facts[1, 63, 0] = CellFact(CellKnowledge.BLOCK, task.body.stamp,
            BlockGeometry('minecraft:dirt_path', 'boxes', (Aabb(0., 0., 0., 1., 15/16, 1.),)))
        world = with_facts(world, facts)
        initial = scoped_at(task, 64.)
        cache = PlannerConnectionCache()
        column = expander(world, initial, cache=cache).column(1, 0)
        self.assertEqual(tuple(node.position[1] for node in column), (63.9375,))
        cache.stats['context_resets'] = 0
        previous = initial
        for height in (63.9375, 64., 65.25, 64.):
            with self.subTest(height=height):
                current = scoped_at(task, height, previous)
                self.assertEqual(current.scope_bounds, initial.scope_bounds)
                hits = cache.stats['column_hits']
                self.assertEqual(expander(world, current, cache=cache).column(1, 0), column)
                self.assertGreater(cache.stats['column_hits'], hits)
                self.assertEqual(cache.stats['context_resets'], 0)
                previous = current

    def test_scope_grows_before_both_edges_and_keeps_the_added_range(self):
        _, task = worker_fixture(goal=(12.5, 64., .5))
        initial = scoped_at(task, 64.)
        self.assertEqual(vertical_bounds(initial), (60, 68))
        for edge, nearby, expanded in ((66., 67., (60, 71)), (62., 61., (57, 68))):
            with self.subTest(height=nearby):
                at_margin = scoped_at(task, edge, initial)
                self.assertEqual(at_margin.scope_bounds, initial.scope_bounds)
                grown = scoped_at(task, nearby, at_margin)
                self.assertEqual(vertical_bounds(grown), expanded)
                self.assertEqual(scoped_at(task, 64., grown).scope_bounds, grown.scope_bounds)

    def test_scope_stops_at_world_height_limits(self):
        for goal_height, edge, expected in ((-59., -64., (-64, -55)), (315., 320., (311, 320))):
            with self.subTest(goal_height=goal_height):
                _, task = worker_fixture(goal=(12.5, goal_height, .5))
                initial = scoped_at(task, goal_height)
                grown = scoped_at(task, edge, initial)
                self.assertEqual(vertical_bounds(grown), expected)
                for height in (goal_height, edge, (goal_height + edge) / 2, edge):
                    self.assertEqual(scoped_at(task, height, grown).scope_bounds, grown.scope_bounds)
                self.assertEqual(scoped_at(task, edge).scope_bounds, grown.scope_bounds)

    def test_small_margins_keep_stable_bounds_after_fractional_movement(self):
        _, task = worker_fixture(goal=(12.5, 64., .5))
        for margin in (0, 1):
            with self.subTest(margin=margin):
                narrow = replace(task, vertical_margin=margin)
                initial = scoped_at(narrow, 64.)
                self.assertEqual(vertical_bounds(initial), (64 - margin, 64 + margin))
                self.assertEqual(scoped_at(narrow, 64., initial).scope_bounds, initial.scope_bounds)
                below = scoped_at(narrow, 63.9375, initial)
                self.assertEqual(vertical_bounds(below), (63 - margin, 64 + margin))
                above = scoped_at(narrow, 64.0625, below)
                self.assertEqual(vertical_bounds(above), (63 - margin, 65 + margin))
                for height in (64., 63.9375, 64.0625, 64.):
                    self.assertEqual(scoped_at(narrow, height, above).scope_bounds, above.scope_bounds)

    def test_native_vision_routes_over_ridge_without_taking_over_a_return_route(self):
        scene, start, goal, yaw, *_ = load_scene('d169-ridge-over-start-goal')
        positions = {}

        def capture_body(tick, explorer, runtime, session, backend):
            positions[tick] = backend.state.position

        with patch.object(observation_v3, 'SIM_FULL_VIEW_AIR', True):
            result = run_exploration(scene, start, goal, yaw_degrees=yaw, add_floor=False,
                                     max_ticks=320, frame_hook=capture_body, capture_navigation=True)

        self.assertEqual(result.result, 'arrived', (result.reason, result.final_position))
        self.assertIn(68., {position[1] for position in positions.values()})
        returns = [
            (event['applied_movement_tick'], positions[row['loop_tick']], event['actions'][-1]['points'][-1])
            for row in result.trace if positions[row['loop_tick']][2] > 4.5
            for event in row['navigation_events'] if event['kind'] == 'takeover'
            and event['actions'][-1]['points'][-1][2] <= 4.5
        ]
        self.assertEqual(returns, [])
        self.assertTrue(any(
            positions[row['loop_tick']][1] == 68.
            and any(point[1] >= 70. and point[2] > positions[row['loop_tick']][2]
                    for point in event['points'])
            for row in result.trace for event in row['navigation_events']
            if event['kind'] == 'route_advice'
        ))
