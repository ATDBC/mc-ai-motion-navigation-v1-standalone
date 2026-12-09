"""D156 composed policy, exploration pricing, and placement budget regressions."""

from contextlib import redirect_stderr
from dataclasses import replace
from io import StringIO
import math
import os
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from mc2p.contracts.behavior import BehaviorProfileV0
from mc2p.contracts.common import ContractViolation
from mc2p.contracts.reset import ResetRequestV0
from mc2p.motion_nav import exploration_search as search
from mc2p.motion_nav import known_map_planner as planner
from mc2p.motion_nav import terrain_change_planner as terrain
from mc2p.motion_nav.bridge_planner import BridgePlacementPolicy
from mc2p.motion_nav.navigation_session import NavigationSession, NavigationSessionProfiles
from mc2p.motion_nav.runtime_adapter import NavigationFrame
from mc2p.motion_nav.support_surfaces import SurfaceNodeId
from mc2p.motion_nav.world_interaction import PlacementPosture
from mc2p.motion_nav.world_model import BlockGeometry, CellFact, CellKnowledge, WorldView
from mc2p.runtime.player_runtime_v1 import PlayerRuntimeV1
from mc2p.skills.exploration_decisions import ExplorationDecisions, ExplorationState
from mc2p.skills.exploration_driver import ExplorationDriver
from mc2p.skills.navigation_session_driver import RuntimeNavigationDriver
from scripts import exploration_fabric_runtime as fabric
from scripts import run_action_continuity_fabric as entry
from tests.motion_nav import test_exploration_fabric_runtime as fabric_tests
from tests.motion_nav.test_d156_terrain_change_phase1 import _InlineExplorationWorker, _world_from_solids
from tests.motion_nav.test_d156_terrain_change_phase2 import _VisionPlacementBackend
from tests.motion_nav.test_d169_a1_cross_height_exploration import expander
from tests.motion_nav.test_exploration_search_client import FakeWorker
from tests.motion_nav.test_exploration_search_worker import worker_fixture
from tests.motion_nav.test_navigation_session import _InlinePlanner
from tests.sim.backend import Scene
from tests.sim.d169_scenes import second_floor_same_xz
from tests.sim.runner import _goal
from tests.test_player_runtime import _RecordingTrace


CONFIG = Path('config/motion-navigation')


class TerrainChangePolicyTests(unittest.TestCase):
    def test_pure_locomotion_runs_full_search_without_placement(self):
        world, task = worker_fixture(goal=(10.5, 5., .5))
        facts = dict(world.known_cells((-2, 2, -5, 8, -2, 2)))
        world = WorldView.detached(world.session, 2, 2, facts)
        task = replace(task, identity=replace(task.identity, enabled_actions=('walk',)))

        def run(policy, budget=10):
            with patch.object(search.time, 'perf_counter_ns', return_value=1):
                return search.ExplorationSearchEngine().search(
                    world, replace(task, terrain_change_policy=policy,
                                   remaining_placement_budget=budget))

        with (patch.object(search, 'generate_placement_transitions') as real,
              patch.object(search, 'generate_speculative_placement_neighbors') as hypothetical,
              patch.object(search, 'placement_overhead_ticks') as overhead,
              patch.object(search._OptimisticTerrain, 'unknown_detour_surcharge') as detour):
            baseline = run(None)
            self.assertEqual(baseline.status, 'complete')
            self.assertGreater(dict(baseline.metrics)['optimistic_expanded'], 0)
            pure = terrain.terrain_change_preset('pure_locomotion')
            self.assertIsNone(pure)
            off = terrain.TerrainChangePolicy(placement=None, mining=None, unknown_detour_factor=2.)
            self.assertIsNone(terrain.normalize_terrain_change_policy(off))
            self.assertEqual(run(pure), baseline)
            self.assertEqual(run(off), baseline)
            self.assertEqual(run(terrain.terrain_change_preset('direct', allow_dig=True), budget=0), baseline)
        real.assert_not_called()
        hypothetical.assert_not_called()
        overhead.assert_not_called()
        detour.assert_not_called()

    def test_presets_are_parameter_snapshots_with_independent_overrides(self):
        for name, expected in (
            ('conservative', (4., 25., 3., 8., True, 1.)),
            ('direct', (.8, 20., 1., 6., True, 1.8)),
            ('tunnel_and_bridge', (.2, 10., .2, 0., False, 2.5)),
        ):
            with self.subTest(name=name):
                self.assertIsNone(terrain.terrain_change_preset(name).mining)
                policy = terrain.terrain_change_preset(name, allow_dig=True)
                p, m = policy.placement, policy.mining
                self.assertEqual((p.block_cost_equiv_blocks, p.place_ticks_per_block,
                                  m.dig_equiv_blocks, m.unknown_thickness_equiv_blocks,
                                  m.require_known_exit_air, policy.unknown_detour_factor), expected)
                self.assertIsNone(p.max_chain_blocks)

        place_only = terrain.terrain_change_preset(
            'pure_locomotion', allow_place=True, placement_budget=10, max_chain_blocks=3,
            block_cost_equiv_blocks=.1, place_ticks_per_block=0., allow_shortcut_over_detour=False,
            maximum_search_nodes=64,
        )
        self.assertTrue(place_only.has_placement and place_only.is_enabled)
        self.assertFalse(place_only.has_mining or place_only.allow_shortcut_over_detour)
        self.assertEqual(place_only.placement, terrain.PlacementPolicy(
            task_budget=10, max_chain_blocks=3, block_cost_equiv_blocks=.1, place_ticks_per_block=0.,
        ))
        self.assertEqual(place_only.maximum_search_nodes, 64)
        dig_only = terrain.terrain_change_preset(
            'direct', allow_place=False, allow_dig=True, mining_budget=4, dig_equiv_blocks=0.0,
            unknown_thickness_equiv_blocks=1., require_known_exit_air=False,
            min_tool_durability_reserve=0, unknown_detour_factor=1.,
        )
        self.assertFalse(dig_only.has_placement)
        self.assertTrue(dig_only.has_mining and dig_only.is_enabled)
        self.assertEqual(dig_only.mining, terrain.MiningPolicy(
            task_budget=4, dig_equiv_blocks=0., unknown_thickness_equiv_blocks=1.,
            require_known_exit_air=False, min_tool_durability_reserve=0,
        ))
        self.assertEqual(dig_only.initial_placement_budget(), 0)
        self.assertEqual(dig_only.initial_mining_budget(), 4)
        self.assertEqual(dig_only.effective_mining_budget(10), 4)
        self.assertIsNone(terrain.terrain_change_preset('direct', allow_place=False, allow_dig=False))
        self.assertIsNone(terrain.terrain_change_preset('direct', max_chain_blocks=None).placement.max_chain_blocks)

    def test_strictly_validates_types_and_ranges(self):
        cases = (
            (terrain.PlacementPolicy, dict(task_budget=0)),
            (terrain.PlacementPolicy, dict(place_ticks_per_block=True)),
            (terrain.PlacementPolicy, dict(max_chain_blocks=9)),
            (terrain.PlacementPolicy, dict(block_cost_equiv_blocks=0)),
            (terrain.PlacementPolicy, dict(allow_sneak_descend=1)),
            (terrain.MiningPolicy, dict(allowed_tool_kinds=('sword',))),
            (terrain.MiningPolicy, dict(allowed_tool_kinds=())),
            (terrain.MiningPolicy, dict(allowed_tool_kinds=['hand'])),
            (terrain.MiningPolicy, dict(min_tool_durability_reserve=-1)),
            (terrain.MiningPolicy, dict(task_budget=577)),
            (terrain.MiningPolicy, dict(dig_equiv_blocks=float('nan'))),
            (terrain.MiningPolicy, dict(unknown_thickness_equiv_blocks=-1)),
            (terrain.MiningPolicy, dict(require_known_exit_air=1)),
            (terrain.MiningPolicy, dict(allow_stair_descend_clear=1)),
            (terrain.TerrainChangePolicy, dict(mining=False)),
            (terrain.TerrainChangePolicy, dict(unknown_detour_factor=.9)),
            (terrain.TerrainChangePolicy, dict(unknown_detour_factor=float('inf'))),
            (terrain.TerrainChangePolicy, dict(maximum_search_nodes=True)),
        )
        for factory, kwargs in cases:
            with self.subTest(factory=factory, kwargs=kwargs), self.assertRaises(ContractViolation):
                factory(**kwargs)
        with self.assertRaises(ContractViolation):
            terrain.terrain_change_preset('unknown')
        with self.assertRaises(ContractViolation):
            terrain.normalize_terrain_change_policy(terrain.PlacementPolicy())

    def test_exhausted_placement_leaves_mining_active_until_both_budgets_are_zero(self):
        world, task = worker_fixture()
        frame = NavigationFrame(world.session, task.body, world, 'test')
        policy = terrain.terrain_change_preset('direct', allow_dig=True, placement_budget=10, mining_budget=3)
        ledger = terrain.TerrainLedger(policy.initial_placement_budget(), policy.initial_mining_budget())
        decisions = ExplorationDecisions(goal=_goal(task.goal_position), search_worker=FakeWorker(),
                                         profiles=NavigationSessionProfiles.load(CONFIG),
                                         terrain_change_policy=policy, ledger=lambda: ledger)
        self.addCleanup(decisions.close)
        decisions.bind(frame, available_placement_blocks=0)
        dig_task = decisions._task(frame, None)
        self.assertEqual(dig_task.terrain_change_policy, replace(policy, placement=None))
        self.assertEqual((dig_task.remaining_placement_budget, dig_task.remaining_mining_budget), (0, 3))
        self.assertEqual(dig_task.identity.intent, ('exploration', 'terrain_change', policy.identity_key(0, 3)))
        decisions.disable_placement()
        self.assertEqual(decisions.remaining_mining_budget, 3)
        self.assertEqual(decisions._task(frame, None).identity, dig_task.identity)
        for index in range(3):
            ledger.settle(f'mine-exhaust-{index}', 'mining', None)
        pure_task = decisions._task(frame, None)
        self.assertIsNone(pure_task.terrain_change_policy)
        self.assertEqual(pure_task.identity.intent, ('exploration',))

    def test_search_identity_only_includes_effective_subpolicies(self):
        world, task = worker_fixture()
        frame = NavigationFrame(world.session, task.body, world, 'test')
        profiles = NavigationSessionProfiles.load(CONFIG)

        def identity(policy):
            ledger = terrain.TerrainLedger(policy.initial_placement_budget(), policy.initial_mining_budget())
            decisions = ExplorationDecisions(goal=_goal(task.goal_position), profiles=profiles,
                                             search_worker=FakeWorker(), terrain_change_policy=policy,
                                             ledger=lambda: ledger)
            self.addCleanup(decisions.close)
            decisions.bind(frame, available_placement_blocks=3)
            return decisions._task(frame, None).identity

        conservative = terrain.terrain_change_preset('conservative')
        self.assertEqual(identity(conservative), identity(terrain.TerrainChangePolicy(
            placement=terrain.PlacementPolicy(task_budget=10, block_cost_equiv_blocks=4.,
                                              place_ticks_per_block=25.),
        )))
        with_mining = replace(conservative, mining=terrain.MiningPolicy(task_budget=2))
        without_m3 = replace(with_mining, mining=replace(with_mining.mining, allow_stair_descend_clear=False))
        self.assertEqual(with_mining.identity_key(3, 0), conservative.identity_key(3))
        self.assertNotEqual(identity(with_mining), identity(conservative))
        self.assertNotEqual(identity(with_mining), identity(without_m3))

    def test_sneak_descend_is_independent_of_sneak_bridge(self):
        world, task = worker_fixture()
        cliff = SurfaceNodeId(0, 0, 4, 0)
        facts = dict(world.known_cells((-2, 2, -5, 8, -2, 2)))
        for y in range(1, 4):
            facts[0, y, 0] = CellFact(CellKnowledge.BLOCK, task.body.stamp,
                                      BlockGeometry.full_cube('minecraft:stone'))
        world = WorldView.detached(world.session, 2, 2, facts)
        bounds = planner.KnownMapBounds(-1, 1, 1, 5, -1, 1, True)
        descend_only = terrain.TerrainChangePolicy(placement=terrain.PlacementPolicy(
            allow_standing_place=False,
            allow_sneak_bridge=False, allow_jump_pillar=False, allow_sneak_descend=True,
        ))
        bridge_only = BridgePlacementPolicy().to_terrain_change_policy()
        mining_only = terrain.terrain_change_preset('direct', allow_place=False, allow_dig=True)

        def real(policy):
            return terrain.generate_placement_transitions(
                world, cliff, 4., bounds, 5., policy, 1, allow_speculative_landing=True,
            )

        def speculative(policy):
            return terrain.generate_speculative_placement_neighbors(world, (0, 4., 0), bounds, 5., policy, 1)

        self.assertEqual({edge.first_step.kind for edge in real(descend_only)}, {'sneak_descend'})
        self.assertTrue(speculative(descend_only))
        self.assertTrue(all(end[1] == 2. for end, _, _ in speculative(descend_only)))
        self.assertFalse(any(edge.first_step.kind == 'sneak_descend' for edge in real(bridge_only)))
        self.assertFalse(any(end[1] == 2. for end, _, _ in speculative(bridge_only)))
        self.assertEqual(real(mining_only), ())
        self.assertEqual(speculative(mining_only), ())
        self.assertAlmostEqual(
            terrain.shortcut_lower_bound_ticks((0., 4., 0.), (1., 2., 0.), 5., mining_only),
            16.0,
        )
        with self.assertRaises(ContractViolation):
            terrain.placement_overhead_ticks(1, 5., mining_only)


def _macro(source, landing, blocks, cost, *, side):
    start = (source.column_x, source.vertical_band, source.column_z)
    support = (start[0], start[1] - 1, start[2])
    destination = (support[0], support[1], support[2] + side)
    step = terrain.PlacementStep(
        'sneak_bridge', source, support, 'south' if side > 0 else 'north', destination,
        (start[0] + .5, float(start[1]), start[2] + .5),
        PlacementPosture.SNEAK_EDGE, .08, tuple(sorted((support, destination))),
    )
    return terrain.PlacementMacroEdge(
        source, (landing[0], float(landing[1]), landing[2]), blocks, cost, cost, step, (start, destination, landing),
    )


class PlacementFrontierTests(unittest.TestCase):
    def setUp(self):
        # The fast route spends two blocks. The slower route spends one and
        # preserves the nine blocks required after both routes meet.
        self.world, self.task = worker_fixture(length=12)
        self.start = SurfaceNodeId(0, 0, 1, 0)
        self.join = SurfaceNodeId(3, 0, 1, 0)
        self.goal = SurfaceNodeId(12, 0, 1, 0)
        self.policy = terrain.terrain_change_preset('conservative', placement_budget=10)
        self.fast = _macro(self.start, (3, 1, 0), 2, 2., side=1)
        self.slow = _macro(self.start, (3, 1, 0), 1, 4., side=-1)
        self.last = _macro(self.join, (12, 1, 0), 9, 10., side=1)
        self.bounds = planner.KnownMapBounds(0, 12, 1, 4, -2, 2, True)

    def test_known_map_keeps_the_slower_path_with_enough_blocks(self):
        nodes = {
            node: SimpleNamespace(node_id=node, position=(node.column_x + .5, 1., .5))
            for node in (self.start, self.join, self.goal)
        }
        graph = SimpleNamespace(
            nodes=nodes, node=nodes.get, column=lambda x, z: tuple(
                node for node in nodes.values() if node.node_id.column_x == x and node.node_id.column_z == z),
            horizontal_cost_lower_bound_ticks=lambda: 0., outgoing=lambda _: (),
        )

        def placements(world, source, y, bounds, walking, policy, remaining, **kwargs):
            if source == self.start:
                return self.fast, self.slow
            return (self.last,) if source == self.join and remaining >= self.last.placed_blocks else ()

        with (patch.object(terrain, '_SurfaceExpander', return_value=graph),
              patch.object(terrain, 'generate_placement_transitions', side_effect=placements)):
            plan = terrain.plan_terrain_change_route(
                planner.KnownMapSnapshot(self.world, self.bounds), self.task.request_template,
                self.task.ground_profile, self.task.action_profiles, self.policy, 10,
            )
        self.assertIsNotNone(plan)
        self.assertEqual(plan.required_placements, 10)
        self.assertEqual(plan.requirement.destination, self.slow.first_step.destination)
        self.assertEqual(plan.total_cost_ticks, 14.)

    def test_exploration_keeps_the_slower_path_with_enough_blocks(self):
        task = replace(self.task, terrain_change_policy=self.policy, remaining_placement_budget=10)
        graph = expander(self.world, task, bounds=self.bounds)
        graph.node(self.start)
        start = planner.PlannerStateKey(self.start, None, None)

        def placements(world, coords, bounds, walking, policy, remaining, **kwargs):
            if coords == self.fast.end_coords and remaining >= self.last.placed_blocks:
                return ((self.last.end_coords, self.last.placed_blocks, self.last.cost_ticks),)
            return ()

        with (patch.object(search, 'generate_placement_transitions', return_value=(self.fast, self.slow)),
              patch.object(search, 'generate_speculative_placement_neighbors', side_effect=placements),
              patch.object(search._OptimisticTerrain, 'neighbors', return_value=()),
              patch.object(search._OptimisticTerrain, 'known_site', return_value=False)):
            result = search._search_continuation(task, graph, task.request_template, start, None,
                lambda _: 0., lambda _: (), None, None, 5., True)
        self.assertFalse(result.timed_out)
        self.assertEqual(result.planned_placement[4], self.slow.first_step.destination)
        self.assertEqual(result.continuation, (self.fast.end_coords, self.last.end_coords))
        self.assertEqual(result.selection_score, 14.)

    def test_unmodified_and_modified_routes_at_same_point_keep_their_edge_prices(self):
        join = (3, 1., 0)
        target = (4, 2., 0)
        task = replace(self.task, goal_position=(4.5, 2., .5),
                       terrain_change_policy=self.policy, remaining_placement_budget=10)
        graph = expander(self.world, task, bounds=self.bounds)
        graph.node(self.start)
        start = planner.PlannerStateKey(self.start, None, None)
        proof = planner._ExplorationBoundary((), (3.5, 1., .5), (), 3, ())

        def neighbors(source, *args, **kwargs):
            return {
                (0, 1., 0): ((join, 'walk', 3., 0.),),
                join: ((target, 'jump_up', 10., 0.),),
            }.get(source, ())

        for macro_cost in (2., 4.):
            with self.subTest(macro_cost=macro_cost):
                checked_budgets = []

                def placements(world, coords, bounds, walking, policy, remaining, **kwargs):
                    if coords == join:
                        checked_budgets.append(remaining)
                    return ()

                macro = replace(self.fast, cost_ticks=macro_cost)
                with (patch.object(search, 'generate_placement_transitions', return_value=(macro,)),
                      patch.object(search, 'generate_speculative_placement_neighbors', side_effect=placements),
                      patch.object(search._OptimisticTerrain, 'neighbors', side_effect=neighbors),
                      patch.object(search._OptimisticTerrain, 'known_site', return_value=False),
                      patch.object(search, '_prove_boundary', return_value=proof),
                      patch.object(search, 'placement_overhead_ticks', wraps=terrain.placement_overhead_ticks)
                      as overhead):
                    result = search._search_continuation(task, graph, task.request_template, start, None,
                        lambda _: 0., lambda _: (), None, None, 5., True)
                self.assertCountEqual(checked_budgets, [8, 10])
                overhead.assert_called_once_with(1, 5., self.policy)
                self.assertIs(result.boundary, proof)
                self.assertEqual(result.selection_score, 13.)


class UnknownDetourTests(unittest.TestCase):
    def test_unknown_detour_only_charges_unconfirmed_space_that_does_not_approach(self):
        world, task = worker_fixture()
        graph = expander(world, task)
        policy = terrain.terrain_change_preset('direct')
        optimistic = search._OptimisticTerrain(graph, 1., 5., True,
            target_xz=(10, 0), unknown_detour_factor=policy.unknown_detour_factor)
        self.assertEqual(optimistic.unknown_detour_surcharge((0, 1., 0), (0, 1., 1), 'walk'), 0.)
        self.assertEqual(optimistic.unknown_detour_surcharge((6, 1., 0), (7, 1., 0), 'walk'), 0.)
        self.assertAlmostEqual(optimistic.unknown_detour_surcharge((0, 1., 2), (0, 1., 3), 'walk'), 4.)
        self.assertAlmostEqual(optimistic.unknown_detour_surcharge((-2, 1., 0), (-3, 1., 0), 'walk'), 4.)
        self.assertAlmostEqual(optimistic.unknown_detour_surcharge((0, 1., 3), (1, 1., 4), 'walk'), 8.)

    def test_lateral_boundary_preserves_surcharge_on_validation_and_repricing(self):
        original, task = worker_fixture(length=2)
        facts = {(0, y, 0): original.cell((0, y, 0)) for y in range(-2, 5)}
        facts[1, 1, 0] = CellFact(CellKnowledge.BLOCK, task.body.stamp, BlockGeometry.full_cube('minecraft:stone'))
        world = WorldView.detached(original.session, 2, 2, facts)
        task = replace(task, identity=replace(task.identity, enabled_actions=('walk',)),
                       terrain_change_policy=terrain.terrain_change_preset('direct', allow_place=False, allow_dig=True),
                       remaining_mining_budget=1)
        bounds = planner.KnownMapBounds(0, 2, 1, 1, 0, 1, True)
        start = planner.PlannerStateKey(task.request_template.start, None, None)
        first = (0, 1., 0)
        checked = search._OptimisticTerrain.neighbors
        for step_ticks, expected_passes in ((5, 1), (8, 2)):
            with self.subTest(step_ticks=step_ticks):
                graph = expander(world, task, bounds=bounds)
                graph.node(start.node_id)
                proof = planner._ExplorationBoundary((), (.5, 1., 1.5), (), step_ticks, ())
                starts = Mock()

                def neighbors(optimistic, source, *args, **kwargs):
                    if source == first and kwargs.get('real_entry'):
                        starts()
                    return checked(optimistic, source, *args, **kwargs)

                with (patch.object(search, '_prove_boundary', return_value=proof) as prove,
                      patch.object(search._OptimisticTerrain, 'neighbors', new=neighbors),
                      patch.object(search, 'generate_placement_transitions') as place,
                      patch.object(search, 'generate_speculative_placement_neighbors') as speculative_place):
                    result = search._search_continuation(task, graph, task.request_template, start, None,
                        lambda _: 0., lambda _: (), None, None, 5., True)
                self.assertFalse(result.timed_out)
                self.assertIs(result.boundary, proof)
                self.assertEqual(prove.call_args.kwargs['destination'], (0, 1., 1))
                self.assertEqual(starts.call_count, expected_passes)
                self.assertAlmostEqual(result.selection_score, step_ticks + 4. + 3 * 5.)
                self.assertEqual(dict(result.exploration_stats)['boundary_validations'], 1)
                place.assert_not_called()
                speculative_place.assert_not_called()


def _wall_scene(height, door_x):
    stone = 'minecraft:stone'
    solids = {(x, 63, z): stone for x in range(-5, 8) for z in range(-2, 15)}
    solids.update({(x, y, 6): stone for x in range(-5, 8) if x != door_x
                   for y in range(64, 64 + height)})
    solids.update({(x, y, z): stone for x in (-5, 7) for z in range(-2, 15) for y in range(64, 74)})
    return Scene(solids, ((-5, 7), (62, 77), (-2, 14)))


class _RecordingSearchWorker(_InlineExplorationWorker):
    def __init__(self):
        super().__init__()
        self.optimistic_expanded = 0
        self.lateral_expanded = 0

    def submit(self, task, world, changed_cells=None):
        checked = search._OptimisticTerrain.neighbors
        goal_x = math.floor(task.goal_position[0])

        def neighbors(optimistic, source, *args, **kwargs):
            if not kwargs.get('real_entry') and not kwargs.get('reverse') and source[0] != goal_x:
                self.lateral_expanded += 1
            return checked(optimistic, source, *args, **kwargs)

        with patch.object(search._OptimisticTerrain, 'neighbors', new=neighbors):
            submitted = super().submit(task, world, changed_cells)
        self.optimistic_expanded += dict(self._results[-1].metrics).get('optimistic_expanded', 0)
        return submitted


class DirectModeScenarioTests(unittest.TestCase):
    def run_scenario(self, scene, start, goal, preset, *, yaw=0., max_ticks=430):
        clock = [100_000_000]
        backend = _VisionPlacementBackend(
            clock, scene, start, yaw_degrees=yaw, episode='ep-t337',
            hotbar={1: ('minecraft:cobblestone', 64)}, selected_hotbar_slot=1, full_view_air=True,
        )
        runtime = PlayerRuntimeV1(backend, _RecordingTrace(), lambda: clock[0])
        self.addCleanup(runtime.close)
        self.assertTrue(runtime.reset(ResetRequestV0('r-t337', 'ep-t337', 'test', 1, 10_000_000_000)).succeeded)
        profiles = NavigationSessionProfiles.load(CONFIG)
        session = NavigationSession(
            't337-explore', profiles, planner_worker=_InlinePlanner(), clock_ns=lambda: clock[0],
        )
        self.addCleanup(session.close)
        nav = RuntimeNavigationDriver(runtime, session, clock_ns=lambda: clock[0])
        search_worker = _RecordingSearchWorker()
        driver = ExplorationDriver(
            nav, task_id='task-t337', goal_id='goal-t337', goal=_goal(goal), profiles=profiles,
            clock_ns=lambda: clock[0], search_worker=search_worker,
            terrain_change_policy=terrain.terrain_change_preset(preset),
        )
        self.addCleanup(driver.close)
        driver.start(clock[0])
        first_descent = None
        positions = []
        for tick in range(1, max_ticks + 1):
            clock[0] += 50_000_000
            driver.tick(BehaviorProfileV0(), clock[0] + 500_000_000)
            positions.append(backend.state.position)
            active = driver._active_placement
            if first_descent is None and active is not None and active.step_kind == 'sneak_descend':
                first_descent = tick
            if driver.released:
                break
        return SimpleNamespace(
            state=driver.state, reason=driver.reason, released=driver.released, ticks=tick,
            placements=driver.confirmed_placements, first_descent=first_descent, positions=positions,
            health=backend.health, violation=nav.last_contract_violation,
            optimistic_expanded=search_worker.optimistic_expanded,
            lateral_expanded=search_worker.lateral_expanded,
        )

    def assert_arrived(self, result):
        self.assertEqual(result.state, ExplorationState.ARRIVED, result.reason)
        self.assertTrue(result.released)
        self.assertEqual(result.health, 20.)
        self.assertIsNone(result.violation)

    def test_direct_descends_open_cliff_earlier_with_less_lateral_search(self):
        def run(preset):
            solids = {}
            for x in range(-10, 12):
                for z in range(-3, 15):
                    # A wide five-block lip exposes a stepped way down only at the east end.
                    top = 69 if z <= 5 else max(64, 69 - 2 * (z - 5)) if x >= 7 else 64
                    solids.update({(x, y, z): 'minecraft:stone' for y in range(62, top)})
            return self.run_scenario(Scene(solids, ((-10, 11), (62, 76), (-3, 14))),
                                     (.5, 69., 3.5), (.5, 64., 11.5), preset)

        conservative = run('conservative')
        direct = run('direct')
        for result in (conservative, direct):
            self.assert_arrived(result)
            self.assertEqual(result.placements, 1)
            self.assertIsNotNone(result.first_descent)
        self.assertLess(direct.first_descent, conservative.first_descent)
        self.assertLessEqual(direct.ticks, conservative.ticks - 8)
        self.assertLess(2 * direct.optimistic_expanded, conservative.optimistic_expanded)
        self.assertLess(2 * direct.lateral_expanded, conservative.lateral_expanded)

    def test_direct_uses_short_known_door_without_placement(self):
        scene = _wall_scene(2, 2)
        known = _world_from_solids(scene.solids, (-5, 7), (62, 76), (-2, 14))
        _, task = worker_fixture(body_position=(.5, 64., 4.5), goal=(.5, 64., 7.5))
        facts = {pos: replace(fact, stamp=task.body.stamp)
                 for pos, fact in known.view().known_cells((-5, 7, 62, 76, -2, 14))}
        world = WorldView.detached(task.body.session, 1, 1, facts)
        task = replace(task, terrain_change_policy=terrain.terrain_change_preset('direct'),
                       remaining_placement_budget=64)
        result = search.ExplorationSearchEngine().search(world, task)
        self.assertEqual(result.status, 'complete')
        self.assertTrue(result.all_known)
        self.assertIsNone(result.planned_placement)
        self.assertTrue(any(math.floor(point.position[0]) == 2 for point in result.route))

    def test_direct_explores_around_ten_block_wall_without_pillaring(self):
        result = self.run_scenario(_wall_scene(10, 5), (.5, 64., 1.5), (.5, 64., 11.5), 'direct')
        self.assert_arrived(result)
        self.assertEqual(result.placements, 0)
        self.assertTrue(any(math.floor(x) == 5 and math.floor(z) == 6 for x, _, z in result.positions))

    def test_direct_reaches_second_floor_by_first_leaving_goal_column(self):
        case = second_floor_same_xz()
        result = self.run_scenario(case.scene, case.start, case.goal, 'direct')
        self.assert_arrived(result)
        self.assertEqual(result.placements, 0)
        self.assertGreater(max(math.hypot(x - case.goal[0], z - case.goal[2])
                               for x, _, z in result.positions), 4.)


class TerrainChangeCliTests(unittest.TestCase):
    def test_new_options_compose_with_legacy_overrides_and_clear_when_absent(self):
        options = ['--explore', '--explore-scene', 'corner']
        overrides = dict(
            TERRAIN_CHANGE_PRESET='direct', TERRAIN_CHANGE_BUDGET='10',
            TERRAIN_CHANGE_EQUIV='0.5', TERRAIN_CHANGE_EMPTY_HOTBAR='1',
            PLACE_TICKS='0.0', UNKNOWN_DETOUR_FACTOR='1.25',
        )
        with patch.dict(os.environ, {}, clear=True), patch.object(entry, 'launcher_main', return_value=0):
            self.assertEqual(entry.main(options + [
                '--explore-terrain-change-preset', 'direct', '--explore-terrain-change-budget', '10',
                '--explore-terrain-change-equiv', '.5', '--explore-terrain-change-empty-hotbar',
                '--explore-place-ticks', '0', '--explore-unknown-detour-factor', '1.25',
            ]), 0)
            for suffix, value in overrides.items():
                self.assertEqual(os.environ['MC2P_EXPLORATION_' + suffix], value)
            self.assertEqual(entry.main(options + ['--explore-terrain-change-budget', '0']), 0)
            self.assertEqual(os.environ['MC2P_EXPLORATION_TERRAIN_CHANGE_BUDGET'], '0')
            for suffix in overrides.keys() - {'TERRAIN_CHANGE_BUDGET'}:
                self.assertNotIn('MC2P_EXPLORATION_' + suffix, os.environ)
            self.assertEqual(entry.main([]), 0)
            self.assertNotIn('MC2P_EXPLORATION_TERRAIN_CHANGE_BUDGET', os.environ)

    def test_rejects_options_without_explore_or_preset_and_invalid_numbers(self):
        options = ['--explore', '--explore-scene', 'corner']
        preset = ['--explore-terrain-change-preset', 'direct']
        cases = (
            (preset, 'requires --explore'),
            (['--explore-place-ticks', '0'], 'requires --explore'),
            (['--explore-unknown-detour-factor', '1.2'], 'requires --explore'),
            (options + ['--explore-terrain-change-preset', 'typo'], 'invalid choice'),
            (options + ['--explore-terrain-change-equiv', '1'], 'requires --explore-terrain-change-budget'),
            (options + ['--explore-terrain-change-empty-hotbar'], 'requires --explore-terrain-change-budget'),
            (options + ['--explore-place-ticks', '0'], 'requires --explore-terrain-change-budget'),
            (options + ['--explore-unknown-detour-factor', '1'], 'requires --explore-terrain-change-budget'),
            (options + preset + ['--explore-place-ticks', 'nan'], 'finite and nonnegative'),
            (options + preset + ['--explore-place-ticks', '-1'], 'finite and nonnegative'),
            (options + preset + ['--explore-unknown-detour-factor', 'inf'], 'finite and at least 1.0'),
            (options + preset + ['--explore-unknown-detour-factor', '.9'], 'finite and at least 1.0'),
        )
        for args, message in cases:
            stderr = StringIO()
            with (self.subTest(args=args), patch.dict(os.environ, {}, clear=True),
                  patch.object(entry, 'launcher_main') as launcher, redirect_stderr(stderr)):
                with self.assertRaises(SystemExit) as raised:
                    entry.main(args)
                self.assertEqual(raised.exception.code, 2)
                self.assertIn(message, stderr.getvalue())
                launcher.assert_not_called()

    def test_runtime_delivers_resolved_preset_and_records_snapshot(self):
        original_init = ExplorationDriver.__init__
        for options, expected_name, expected_policy in (
            ([], None, None),
            (['--explore-terrain-change-preset', 'pure_locomotion'], None, None),
            (['--explore-terrain-change-budget', '5'], 'conservative',
             terrain.terrain_change_preset('conservative', placement_budget=5)),
            (['--explore-terrain-change-preset', 'direct', '--explore-terrain-change-budget', '10',
              '--explore-terrain-change-equiv', '.5', '--explore-place-ticks', '0',
              '--explore-unknown-detour-factor', '1.25', '--explore-terrain-change-empty-hotbar'],
             'direct', terrain.terrain_change_preset('direct', placement_budget=10,
                 block_cost_equiv_blocks=.5, place_ticks_per_block=0., unknown_detour_factor=1.25)),
        ):
            with self.subTest(options=options), TemporaryDirectory() as folder:
                seen = []

                def capture(driver, *args, **kwargs):
                    seen.append(kwargs['terrain_change_policy'])
                    original_init(driver, *args, **kwargs)

                with (patch.dict(os.environ, {}, clear=True),
                      patch.object(entry, 'launcher_main', return_value=0),
                      patch.object(fabric.ExplorationDriver, '__init__', new=capture)):
                    entry.main(['--explore', '--explore-scene', 'corner', *options])
                    (summary, _, _), _, _ = fabric_tests.ExplorationSmoke().run_scene(folder)
                self.assertEqual(seen, [expected_policy])
                recorded = summary['terrain_change_policy']
                if expected_policy is None:
                    self.assertIsNone(recorded)
                else:
                    self.assertEqual(recorded['preset'], expected_name)
                    self.assertEqual(recorded['placement']['task_budget'], expected_policy.placement.task_budget)
                    self.assertEqual(recorded['placement']['place_ticks_per_block'],
                                     expected_policy.placement.place_ticks_per_block)
                    self.assertEqual(recorded['unknown_detour_factor'], expected_policy.unknown_detour_factor)
                    self.assertIsNone(recorded['mining'])
