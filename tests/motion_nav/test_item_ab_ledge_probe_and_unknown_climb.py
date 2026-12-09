"""Tests for Tier-1 cliff-edge standing observation (Item A) and unknown integer climb search (Item B)."""
from __future__ import annotations

from dataclasses import replace
import math
from pathlib import Path
import unittest
from unittest.mock import patch

from mc2p.contracts import observation_v3
from mc2p.motion_nav import exploration_search as search, known_map_planner as planner
from mc2p.motion_nav.actions.registry import ACTION_REGISTRY
from mc2p.motion_nav.motion_risk import TaskDamageBudget
from mc2p.motion_nav.navigation_session import NavigationSessionProfiles
from mc2p.motion_nav.runtime_adapter import NavigationFrame
from mc2p.motion_nav.world_model import Aabb, BlockGeometry, CellFact, CellKnowledge, WorldView
from mc2p.skills.exploration_decisions import ExplorationDecisions
from scripts.exploration_gauge import load_scene
from tests.motion_nav.test_d169_a1_cross_height_exploration import expander, with_facts
from tests.motion_nav.test_exploration_search_worker import worker_fixture
from tests.sim.explore_runner import run_exploration
from tests.sim.native_vision import NativeVisionBackend
from tests.sim.runner import _goal


_ALL_ACTIONS = tuple(spec.kind_name for spec in ACTION_REGISTRY.edge_generation_specs)


class LedgeStandingProbeTests(unittest.TestCase):
    def test_ordinary_stop_occlusion_triggers_for_three_block_drop_not_two(self):
        region = Aabb(0., 63., 3., 1., 64., 4.)
        point = (.5, 64., 3.5)
        self.assertTrue(
            ExplorationDecisions._drop_occluded_at_ordinary_stop(
                point, region, 0, 1, (0, 4, 61, 0), ((0, 60, 4), (0, 61, 4)), 1.62,
            )
        )
        self.assertFalse(
            ExplorationDecisions._drop_occluded_at_ordinary_stop(
                point, region, 0, 1, (0, 4, 62, 0), ((0, 61, 4), (0, 62, 4)), 1.62,
            )
        )

    def test_thin_snow_resolves_buried_floor_question(self):
        world, task = worker_fixture(length=3)
        stamp = task.body.stamp
        facts = dict(world._snapshot_facts)
        facts.pop((1, 0, 0), None)
        facts[1, 1, 0] = CellFact(CellKnowledge.BLOCK, stamp, BlockGeometry('minecraft:snow', 'empty', ()))
        snow_world = with_facts(world, facts)
        self.assertFalse(ExplorationDecisions._cell_unresolved(snow_world, (1, 0, 0)))

        # An exclusion already recorded for an unknown floor cell under thin snow
        # (e.g., when NavigationSession requires the real floor for a strict leg)
        # must stay excluded until that floor cell itself is observed.
        decisions = ExplorationDecisions(goal=_goal(task.goal_position),
            profiles=NavigationSessionProfiles.load(Path('config/motion-navigation')))
        self.addCleanup(decisions.close)
        key = (('jump_up', 'profile', (0, 0, 1, 0), (1, 0, 2, 0)), ((1, 0, 0),))
        decisions._excluded[key] = ((1, 0, 0),)
        decisions._update_exclusions(snow_world, tick=5)
        self.assertIn(key, decisions._excluded)
        revealed = with_facts(snow_world, {**facts, (1, 0, 0): world.cell((0, 0, 0))})
        decisions._update_exclusions(revealed, tick=6)
        self.assertNotIn(key, decisions._excluded)

    def test_a3_probes_centerline_without_detour_while_a2_and_slope_b_skip_probe(self):
        with patch.object(observation_v3, 'SIM_FULL_VIEW_AIR', True):
            scene, start, goal, yaw, *_ = load_scene('a3')
            a3 = run_exploration(scene, start, goal, yaw_degrees=yaw, max_ticks=120,
                                 backend_factory=NativeVisionBackend, add_floor=False)
            self.assertEqual(a3.result, 'arrived', (a3.reason, a3.final_position))
            self.assertLessEqual(a3.arrival_tick, 70)
            self.assertEqual(max(row['damage'] for row in a3.trace), 0.)
            self.assertTrue(all(row['navigation_contract_violation'] is None for row in a3.trace))
            self.assertTrue(any(item['drop_observation'] is not None for item in a3.logic_timings))
            self.assertTrue(all(.2 <= row['position'][0] <= .8 for row in a3.trace),
                            'a3 should drop down the centerline without lateral detour')

            for name in ('a2', 'd169-three-level-slope-b'):
                with self.subTest(scene=name):
                    s, st, g, yw, *_ = load_scene(name)
                    res = run_exploration(s, st, g, yaw_degrees=yw, max_ticks=150,
                                          backend_factory=NativeVisionBackend, add_floor=False)
                    self.assertEqual(res.result, 'arrived', (res.reason, res.final_position))
                    self.assertEqual(max(row['damage'] for row in res.trace), 0.)
                    self.assertTrue(all(row['navigation_contract_violation'] is None for row in res.trace))
                    self.assertFalse(any(item['drop_observation'] is not None for item in res.logic_timings))


class UnknownClimbSearchTests(unittest.TestCase):
    def test_unknown_integer_climb_uses_jump_up_not_speculative_half_slabs(self):
        world, initial = worker_fixture(length=4, body_position=(.5, 1., .5), goal=(12.5, 17., .5))
        facts = dict(world.known_cells((-2, 2, -2, 6, -2, 2)))
        world = with_facts(world, facts)
        full_task = replace(initial, identity=replace(initial.identity, enabled_actions=_ALL_ACTIONS))
        graph = expander(world, full_task)
        walk = planner.seconds_to_planning_ticks(1. / full_task.ground_profile.maximum_speed_blocks_per_second)
        terrain = search._OptimisticTerrain(graph, 17., walk, True)
        neighbors = list(terrain.neighbors((2, 1., 0), 0., real_entry=True))
        self.assertTrue(any(kind == 'jump_up' and end[1] == 2. for end, kind, _, _ in neighbors))
        self.assertFalse(any(abs(end[1] - 1.5) < 1.e-7 for end, _, _, _ in neighbors), neighbors)

        # Walk-only tasks without jump_up still retain sub-block speculation.
        walk_task = replace(initial, identity=replace(initial.identity, enabled_actions=('walk',)))
        walk_graph = expander(world, walk_task)
        walk_terrain = search._OptimisticTerrain(walk_graph, 17., walk, True)
        walk_neighbors = list(walk_terrain.neighbors((2, 1., 0), 0., real_entry=True))
        self.assertTrue(any(abs(end[1] - 1.5) < 1.e-7 for end, _, _, _ in walk_neighbors))

        # Fractional goals keep a single fractional alignment substep.
        frac_terrain = search._OptimisticTerrain(graph, 2.5, walk, True)
        frac_neighbors = list(frac_terrain.neighbors((2, 1., 0), 0., real_entry=True))
        self.assertTrue(any(abs(end[1] - 1.5) < 1.e-7 for end, _, _, _ in frac_neighbors))

    def test_empty_band_heuristic_is_consistent_with_mixed_slabs_and_snow(self):
        world, initial = worker_fixture(length=7)
        stamp = initial.body.stamp
        stone = world.cell((0, 0, 0))
        slab = CellFact(CellKnowledge.BLOCK, stamp,
                        BlockGeometry('minecraft:smooth_stone_slab', 'boxes', (Aabb(0., 0., 0., 1., .5, 1.),)))
        snow2 = CellFact(CellKnowledge.BLOCK, stamp,
                         BlockGeometry('minecraft:snow', 'boxes', (Aabb(0., 0., 0., 1., .125, 1.),)))
        facts = dict(world._snapshot_facts)
        facts[1, 1, 0] = slab
        facts[2, 1, 0] = stone
        facts[3, 1, 0] = stone
        facts[3, 2, 0] = snow2
        facts[4, 1, 0] = stone
        facts[4, 2, 0] = stone
        for y in range(-2, 10):
            facts.pop((6, y, 0), None)
        mixed_world = with_facts(world, facts)
        for actions in (_ALL_ACTIONS, ('walk', 'jump_up'), ('walk', 'step')):
            task = replace(initial, identity=replace(initial.identity, enabled_actions=actions),
                           request_template=replace(initial.request_template,
                                                    damage_budget=TaskDamageBudget('test', 2.)))
            graph = expander(mixed_world, task)
            walk = planner.seconds_to_planning_ticks(1. / task.ground_profile.maximum_speed_blocks_per_second)
            nodes = [node for x in range(8) for node in graph.column(x, 0)]
            for goal in ((6.5, 14., .5), (6.5, 14.5, .5), (6.5, -6., .5)):
                h = graph.exploration_heuristic(goal, True)
                self.assertEqual(h(goal), 0.)
                terrain = search._OptimisticTerrain(graph, goal[1], walk, True)
                for node in nodes:
                    for edge in graph.outgoing(node.node_id):
                        cost = planner._surface_edge_planning_ticks(edge, walk)
                        self.assertLessEqual(h(node.position), cost + h(graph.nodes[edge.end].position) + 1.e-9,
                                             (actions, goal, node.position, edge))
                    x, y, z = node.position
                    for end, _, ticks, _ in terrain.neighbors((math.floor(x), y, math.floor(z)), 2., real_entry=True):
                        self.assertLessEqual(h(node.position), ticks + h(search._column_point(end)) + 1.e-9,
                                             (actions, goal, node.position, end))

    def test_mountain_startup_bounds_optimistic_expansions(self):
        with patch.object(observation_v3, 'SIM_FULL_VIEW_AIR', True):
            for name in ('mountain-winding-ascent', 'mountain-cliff-switchback'):
                with self.subTest(scene=name):
                    scene, start, goal, yaw, *_ = load_scene(name)
                    seen_max_o = []
                    orig = search.ExplorationSearchEngine.search
                    def spy(engine, world, task):
                        res = orig(engine, world, task)
                        seen_max_o.append(dict(res.metrics).get('optimistic_expanded', 0))
                        return res
                    with patch.object(search.ExplorationSearchEngine, 'search', spy):
                        res = run_exploration(scene, start, goal, yaw_degrees=yaw, max_ticks=600,
                                              backend_factory=NativeVisionBackend, add_floor=False)
                    self.assertEqual(res.result, 'arrived', (res.reason, res.final_position))
                    self.assertEqual(max(row['damage'] for row in res.trace), 0.)
                    self.assertTrue(all(row['navigation_contract_violation'] is None for row in res.trace))
                    self.assertLess(max(seen_max_o, default=0), 600)


if __name__ == '__main__':
    unittest.main()
