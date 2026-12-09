from dataclasses import replace
import math
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from mc2p.contracts import observation_v3
from mc2p.motion_nav import exploration_search as search, known_map_planner as planner
from mc2p.motion_nav.actions.registry import ACTION_REGISTRY
from mc2p.motion_nav.connection_cache import PlannerConnectionCache
from mc2p.motion_nav.motion_risk import TaskDamageBudget
from mc2p.motion_nav.navigation_session import NavigationSessionProfiles
from mc2p.motion_nav.runtime_adapter import NavigationFrame
from mc2p.motion_nav.world_model import Aabb, BlockGeometry, CellFact, CellKnowledge, WorldView
from mc2p.skills.exploration_decisions import ExplorationDecisions
from mc2p.skills.exploration_driver import ExplorationDriver
from scripts.exploration_fabric_runtime import route_backtracks, route_points
from scripts.exploration_gauge import compute_product_metrics, load_scene
from tests.motion_nav.test_exploration_search_client import FakeWorker
from tests.motion_nav.test_exploration_search_worker import worker_fixture
from tests.sim.continuity_courses import all_courses, course_scene
from tests.sim.explore_runner import run_exploration
from tests.sim.native_vision import NativeVisionBackend
from tests.sim.runner import _goal


def with_facts(world, facts):
    return WorldView.detached(world.session, world.geometry_revision + 1,
                              world.evidence_revision + 1, facts)


def expander(world, task, *, cache=None, bounds=None):
    specs = tuple(spec for spec in ACTION_REGISTRY.edge_generation_specs
                  if spec.kind_name in task.identity.enabled_actions)
    return planner._SurfaceExpander(world, bounds or search.planning_bounds(task),
        task.ground_profile, task.action_profiles, ground_mode_profile=task.ground_mode_profile,
        damage_budget=task.request_template.damage_budget, allow_partial_surfaces=True,
        options=search._SURFACE_OPTIONS, enabled_action_specs=specs, connection_cache=cache)


def boundary(graph, task, node, goal, *, has_entry=True):
    request = task.request_template
    walking = planner.seconds_to_planning_ticks(1. / task.ground_profile.maximum_speed_blocks_per_second)
    x, y, z = node.position
    terrain = search._OptimisticTerrain(graph, goal[1], walking, has_entry)
    target = math.floor(goal[0]), goal[1], math.floor(goal[2])
    for end, kind, _, _ in terrain.neighbors((math.floor(x), y, math.floor(z)),
            request.damage_budget.maximum_expected_damage_points, real_entry=True):
        if end == target:
            return search._prove_boundary(graph, planner.PlannerStateKey(node.node_id, None, None),
                request.initial_resources, walking, destination=end, kind=kind,
                excluded=frozenset(task.identity.excluded), stamp=task.body.stamp,
                minimum=request.minimum_resources, capacity=request.initial_resources)
    return None


class CrossHeightExplorationTests(unittest.TestCase):
    def test_unknown_high_goal_publishes_only_the_real_approach(self):
        world, task = worker_fixture(goal=(10.5, 5., .5))
        facts = dict(world.known_cells((-2, 2, -5, 8, -2, 2)))
        world = WorldView.detached(world.session, 2, 2, facts)
        task = replace(task, identity=replace(task.identity, enabled_actions=('walk',)))
        result = search.ExplorationSearchEngine().search(world, task)
        self.assertEqual(result.status, 'complete')
        self.assertFalse(result.all_known)
        self.assertTrue(result.questions)
        self.assertGreater(len(result.prefix_points), 1)
        self.assertEqual(result.route[-1], result.prefix_points[-1])
        self.assertTrue(all(not leg.synthetic_dependencies for leg in result.legs))
        self.assertTrue(all(world.cell(cell).knowledge is CellKnowledge.UNKNOWN
                            for cell, _ in result.questions))
        worker = FakeWorker()
        client = search.ExplorationSearchClient(worker)
        self.addCleanup(client.close)
        client.bind(world, task)
        flight = worker.submitted[-1]
        worker.deliver(replace(result, sequence=flight.sequence, version=flight.version))
        view = client.observe(world, task)
        self.assertFalse(view.all_known)
        self.assertLess(view.remaining_prefix_blocks, 12.)
        self.assertEqual(view.question_action, result.question_action)
        self.assertEqual(client.diagnostics['requests'][-1]['triggers'], ('short_prefix',))

        delivery = FakeWorker()
        decisions = ExplorationDecisions(goal=_goal(task.goal_position), search_worker=delivery,
            profiles=NavigationSessionProfiles.load(Path('config/motion-navigation')))
        self.addCleanup(decisions.close)
        frame = NavigationFrame(world.session, task.body, world, 'test')
        anchor = SimpleNamespace(physics_state=task.request_template.entry_physics_state)
        session = SimpleNamespace(active_route=None)
        decisions.bind(frame, state_anchor=anchor)
        delivery.deliver(search.ExplorationSearchEngine().search(world, delivery.submitted[-1]))
        submission = decisions.decide(frame, 1, session=session, state_anchor=anchor).submission
        self.assertFalse(submission.reaches_destination)
        self.assertEqual(submission.suggested_points[-1], decisions.view.prefix_points[-1].position)
        indexes = {point.surface_id for point in decisions.view.prefix_points}
        self.assertTrue(all(search.face_id(leg.end_node_id) in indexes for leg in submission.strict_legs))

    def test_body_height_changes_reuse_the_connection_cache_and_scope(self):
        world, original = worker_fixture(length=5)
        facts = {(x, y + 63, z): fact for (x, y, z), fact in world._snapshot_facts.items()}
        facts[1, 63, 0] = CellFact(CellKnowledge.BLOCK, original.body.stamp,
            BlockGeometry('minecraft:dirt_path', 'boxes', (Aabb(0., 0., 0., 1., 15/16, 1.),)))
        world = with_facts(world, facts)

        def task_at(position):
            dx, dy, dz = (a - b for a, b in zip(position, original.body.position))
            body = replace(original.body, position=position, body_box=original.body.body_box.moved(dx, dy, dz))
            return replace(original, body=body, goal_position=(12.5, 64., .5))

        grass = search._scope_for_task(task_at((.5, 64., .5)), None)
        path = search._scope_for_task(task_at((1.5, 63.9375, .5)), grass)
        back = search._scope_for_task(task_at((.5, 64., .5)), path)
        engine = search.ExplorationSearchEngine()
        engine.advance_facts(grass, facts)
        first = engine.search(world, grass)
        self.assertTrue(any(point.position[1] == 63.9375 for point in first.prefix_points))
        engine.connection_cache.stats['context_resets'] = 0
        for sequence, task in enumerate((path, back), 2):
            self.assertEqual(task.scope_bounds, grass.scope_bounds)
            self.assertEqual(search._scope_key(task), search._scope_key(grass))
            task = replace(task, sequence=sequence)
            engine.advance_facts(task, {})
            result = engine.search(world, task)
            self.assertEqual(result.status, 'complete')
            self.assertGreater(dict(result.metrics)['cache_hits'], 0)
        self.assertGreater(engine.connection_cache.stats['connection_hits'], 0)
        self.assertEqual(engine.connection_cache.stats['context_resets'], 0)

    def test_expansion_invalidates_cached_negative_columns_in_both_vertical_directions(self):
        world, task = worker_fixture(length=6)
        facts = dict(world._snapshot_facts)
        stone = world.cell((0, 0, 0))
        for x, y in ((1, 4), (2, -4)):
            facts[x, 0, 0] = world.cell((0, 1, 0))
            facts[x, y, 0] = stone
        # The lower platform has known clearance even when widened.
        world = with_facts(world, facts)
        bounds = planner.KnownMapBounds(-2, 8, 0, 2, -2, 2, True, 4)
        cache = PlannerConnectionCache()
        for axis, x, height in (('up', 1, 5.), ('down', 2, -3.)):
            small = expander(world, task, cache=cache, bounds=bounds)
            self.assertFalse(small.column(x, 0))
            same = expander(world, task, cache=cache, bounds=bounds)
            hits = cache.stats['column_hits']
            self.assertFalse(same.column(x, 0))
            self.assertGreater(cache.stats['column_hits'], hits)
            prior = cache.stats['context_resets']
            grown = expander(world, task, cache=cache, bounds=search._grow_scope(bounds, (axis,)))
            self.assertIn(height, tuple(node.position[1] for node in grown.column(x, 0)))
            self.assertEqual(cache.stats['context_resets'], prior + 1)

    def test_visible_air_and_low_roof_reject_incompatible_completion(self):
        world, task = worker_fixture(length=3)
        facts = dict(world._snapshot_facts)
        air, stone = world.cell((0, 1, 0)), world.cell((0, 0, 0))
        facts[1, 0, 0] = air
        del facts[1, 1, 0]
        task = replace(task, identity=replace(task.identity, enabled_actions=('walk',)))
        air_world = with_facts(world, facts)
        graph = expander(air_world, task)
        self.assertIsNone(boundary(graph, task, graph.column(0, 0)[0], (1.5, 1., .5), has_entry=False))

        facts[1, 1, 0] = stone
        del facts[1, 2, 0]
        jump_task = replace(task, identity=replace(task.identity, enabled_actions=('jump_up',)))
        open_world = with_facts(world, facts)
        graph = expander(open_world, jump_task)
        jump = boundary(graph, jump_task, graph.column(0, 0)[0], (1.5, 2., .5))
        self.assertEqual(jump.action[0], 'jump_up')
        self.assertEqual(jump.target, (1.5, 2., .5))
        self.assertIn((1, 2, 0), jump.questions)
        excluded = replace(jump_task, identity=replace(jump_task.identity,
                           excluded=((jump.action, jump.questions),)))
        self.assertIsNone(boundary(graph, excluded, graph.column(0, 0)[0], jump.target))
        facts[1, 3, 0] = stone
        roof = expander(with_facts(world, facts), jump_task)
        self.assertIsNone(boundary(roof, jump_task, roof.column(0, 0)[0], jump.target))

    def test_unknown_shortcut_competes_with_the_known_detour(self):
        world, task = worker_fixture(length=4)
        facts = dict(world._snapshot_facts)
        stone = world.cell((0, 0, 0))
        for x in (1, 2, 3):
            facts[x, 1, 0] = facts[x, 2, 0] = stone
        for x, z in ((1, -1), (2, -1), (3, -1)):
            facts[x, 1, z] = facts[x, 2, z] = stone
        del facts[2, 2, 1]
        world = with_facts(world, facts)
        task = replace(task, identity=replace(task.identity, enabled_actions=('walk',)))
        result = search.ExplorationSearchEngine().search(world, task)
        self.assertFalse(result.all_known)
        self.assertEqual(result.questions, (((2, 2, 1), (1, 1, 1, 0)),))
        metrics = dict(result.metrics)
        self.assertEqual(metrics['continuation'][-1], (4, 1., 0))
        self.assertEqual(metrics['boundary_validations'], 1)
        self.assertEqual(result.prefix_points[-1].position, (1.5, 1., 1.5))

    def test_unbounded_heuristic_is_consistent_on_real_and_optimistic_edges(self):
        names = tuple(spec.kind_name for spec in ACTION_REGISTRY.edge_generation_specs)
        world, initial = worker_fixture(length=7)
        facts = dict(world._snapshot_facts)
        stone = world.cell((0, 0, 0))
        for x, height in ((1, 1), (2, 2), (3, 1), (4, -2), (5, -2)):
            for y in range(-4, height + 1):
                facts[x, y, 0] = stone
            if height < 0:
                facts[x, 0, 0] = world.cell((0, 1, 0))
        for y in range(-5, 9):
            facts.pop((6, y, 0))
        world = with_facts(world, facts)
        for actions in (names, ('walk', 'step'), ('walk', 'controlled_drop'), ('jump_up',)):
            for points in (0., 2., 4.):
                with self.subTest(actions=actions, budget=points):
                    task = replace(initial, identity=replace(initial.identity, enabled_actions=actions),
                        request_template=replace(initial.request_template,
                                                 damage_budget=TaskDamageBudget('test', points)))
                    graph = expander(world, task)
                    walk = planner.seconds_to_planning_ticks(1. / task.ground_profile.maximum_speed_blocks_per_second)
                    nodes = [node for x in range(8) for node in graph.column(x, 0)]
                    for goal in ((6.5, 16., .5), (6.5, -14., .5)):
                        h = graph.exploration_heuristic(goal, True)
                        self.assertEqual(h(goal), 0.)
                        terrain = search._OptimisticTerrain(graph, goal[1], walk, True)
                        for node in nodes:
                            for edge in graph.outgoing(node.node_id):
                                cost = planner._surface_edge_planning_ticks(edge, walk)
                                self.assertLessEqual(h(node.position), cost + h(graph.nodes[edge.end].position) + 1.e-9)
                            x, y, z = node.position
                            for end, _, ticks, _ in terrain.neighbors(
                                    (math.floor(x), y, math.floor(z)), points, real_entry=True):
                                self.assertLessEqual(h(node.position), ticks + h(search._column_point(end)) + 1.e-9)
                    up = graph.exploration_heuristic((.5, 16., .5), True)
                    down = graph.exploration_heuristic((.5, -14., .5), True)
                    self.assertAlmostEqual(up((.5, 1., .5)), 15 * up((.5, 15., .5)))
                    self.assertAlmostEqual(down((.5, 1., .5)), 15 * down((.5, -13., .5)))
                    if 'controlled_drop' in actions:
                        self.assertLess(down((.5, 1., .5)), 15. * walk)

    def test_four_block_boundary_requires_damage_budget(self):
        world, task = worker_fixture(length=4, body_position=(.5, 4., .5), goal=(1.5, 0., .5))
        air = world.cell((0, 1, 0))
        facts = dict.fromkeys(world._snapshot_facts, air)
        stone = world.cell((0, 0, 0))
        facts[0, 3, 0] = stone
        del facts[1, -1, 0]
        world = with_facts(world, facts)
        task = replace(task, identity=replace(task.identity, enabled_actions=('controlled_drop',)))
        graph = expander(world, task)
        self.assertIsNone(boundary(graph, task, graph.column(0, 0)[0], task.goal_position))
        task = replace(task, request_template=replace(task.request_template,
            damage_budget=TaskDamageBudget('test', 2.)))
        graph = expander(world, task)
        drop = boundary(graph, task, graph.column(0, 0)[0], task.goal_position)
        self.assertEqual(drop.action[0], 'controlled_drop')
        self.assertEqual(drop.target, task.goal_position)
        self.assertEqual(drop.questions, ((1, -1, 0),))

    def test_drop_observation_requires_position_stability_and_admitted_aim(self):
        world, task = worker_fixture()
        profiles = NavigationSessionProfiles.load(Path('config/motion-navigation'))
        decisions = ExplorationDecisions(goal=_goal(task.goal_position), profiles=profiles)
        self.addCleanup(decisions.close)
        frame = NavigationFrame(world.session, task.body, world, 'test')
        questions = ((1, -3, 0), (1, -2, 0))
        action = ('controlled_drop', 'profile', (0, 0, 1, 0), (1, 0, -3, 0))
        probe = decisions._drop_observation_point(frame, action, task.body.position, questions)
        self.assertEqual(probe.position, (.8, 1., .5))
        pointed = replace(task.body, yaw_radians=-math.pi / 2.,
                          pitch_radians=math.atan2(4.62, .7))
        self.assertFalse(decisions._at_drop_observation(pointed, probe.position, questions, True, 1.62))
        at_edge = replace(pointed, position=probe.position)
        self.assertFalse(decisions._at_drop_observation(at_edge, probe.position, questions, False, 1.62))
        self.assertFalse(decisions._at_drop_observation(replace(at_edge, pitch_radians=0.),
                                                       probe.position, questions, True, 1.62))
        self.assertTrue(decisions._at_drop_observation(at_edge, probe.position, questions, True, 1.62))


class CrossHeightVisionTests(unittest.TestCase):
    def _wall_case(self, name, limit, baseline_backtracks, baseline_reversals, *, worker_mode):
        scene, start, goal, yaw, *_ = load_scene(name)
        boundaries = {}
        observed_boundaries = []
        refuted = []
        route_samples = {}
        original_tick = ExplorationDriver.tick

        def record_tick(driver, *args, **kwargs):
            result = original_tick(driver, *args, **kwargs)
            route = driver.navigation.session.active_route
            if route is not None and route.route_id not in route_samples:
                route_samples[route.route_id] = route_points(route)
            return result

        def frame_hook(tick, explorer, runtime, session, backend):
            plan = explorer._decisions._search._route
            frame = runtime.navigation_observation_adapter.latest_frame
            if frame is None or plan is None:
                return
            for position, expected in dict(plan.metrics).get('boundary_assumptions', ()):
                if frame.world.cell(position).knowledge is CellKnowledge.UNKNOWN:
                    boundaries.setdefault(position, (tick, plan.question_action, expected))
            for position, (selected, action, expected) in tuple(boundaries.items()):
                fact = frame.world.cell(position)
                actual = search.fact_value(fact)
                if fact.knowledge is not CellKnowledge.UNKNOWN:
                    del boundaries[position]
                    observation = selected, tick, action, position, expected, actual
                    observed_boundaries.append(observation)
                    if not search._fulfils_hypothesis(expected, fact, actual,
                                                      explorer._decisions._profiles.ground):
                        refuted.append(observation)

        with (patch.object(observation_v3, 'SIM_FULL_VIEW_AIR', True),
              patch.object(ExplorationDriver, 'tick', record_tick)):
            result = run_exploration(scene, start, goal, yaw_degrees=yaw, add_floor=False,
                max_ticks=limit, backend_factory=NativeVisionBackend, frame_hook=frame_hook,
                search_worker_mode=worker_mode)
        self.assertTrue(observed_boundaries, (result.reason, result.final_position))
        selected, observed, action, position, expected, actual = (refuted or observed_boundaries)[0]
        self.assertLess(selected, observed)
        self.assertIsNotNone(action)
        if refuted:
            self.assertNotEqual(expected, actual, position)
        movement = [dict(row, route_points=route_samples.get(row['route_id'], ()))
                    for row in result.trace if result.arrival_tick is None
                    or row['movement_tick'] <= result.arrival_tick]
        self.assertEqual(result.result, 'arrived', (result.reason, result.final_position, (refuted or observed_boundaries)[0]))
        self.assertLessEqual(route_backtracks(movement, start), baseline_backtracks)
        self.assertLessEqual(compute_product_metrics(movement, start, goal, result.arrival_tick)
                             ['direction_reversals'], baseline_reversals)

    def test_long_wall_checks_boundary_evidence_and_does_not_increase_backtracks(self):
        self._wall_case('long-wall', 1100, 1, 1, worker_mode='process')

    def test_u_trap_checks_boundary_evidence_and_does_not_increase_backtracks(self):
        # Symmetric U-trap baseline already reaches 3 route backtracks on async T332
        # (2 on deterministic T332 at 275t); keep backtracks bounded at 3 and reversals at 1.
        self._wall_case('u-trap', 320, 3, 1, worker_mode='deterministic')

    def _drop(self, budget):
        course = next(course for course in all_courses() if course.name == 'drop-4-budget')
        cells = ((0, 63, 4), (0, 64, 4))
        observed = []

        def frame_hook(tick, explorer, runtime, session, backend):
            frame = runtime.navigation_observation_adapter.latest_frame
            if frame is None:
                return
            sample = tuple(frame.world.cell(cell).knowledge for cell in cells)
            probe = explorer._decisions._drop_observation
            observed.append((tick, frame.body.position, frame.body.is_on_ground, sample, probe))

        with patch.object(observation_v3, 'SIM_FULL_VIEW_AIR', True):
            result = run_exploration(course_scene(course).with_floor(), course.start, course.goal,
                yaw_degrees=course.yaw_degrees, damage_points=budget, max_ticks=240,
                add_floor=False, backend_factory=NativeVisionBackend, frame_hook=frame_hook)
        self.assertTrue(result.trace[-1]['released'])
        self.assertTrue(all(row['navigation_contract_violation'] is None for row in result.trace))
        return result, observed

    def test_four_block_drop_with_zero_budget_releases_without_falling(self):
        result, observed = self._drop(0.)
        self.assertEqual(result.result, 'no_route')
        self.assertTrue(all(row['position'][1] == 68. and row['damage'] == 0. for row in result.trace))
        self.assertTrue(all(probe is None or probe.action[2][2] - probe.action[3][2] <= 3
                            for _, _, _, _, probe in observed))

    def test_four_block_drop_probes_on_source_and_finishes_within_budget(self):
        result, observed = self._drop(2.)
        observed_from_source = next(((tick, position) for tick, position, grounded, sample, _ in observed
            if grounded and position[1] == 68. and sample == (CellKnowledge.BLOCK, CellKnowledge.AIR)), None)
        self.assertIsNotNone(observed_from_source, (result.reason, result.final_position))
        _, position = observed_from_source
        self.assertGreater(position[2], 3.5)
        self.assertTrue(any(probe is not None for _, _, _, _, probe in observed))
        self.assertEqual(result.result, 'arrived')
        self.assertLessEqual(max(row['damage'] for row in result.trace), 2.)
        self.assertLess(sum(item['drop_observation_waiting'] for item in result.logic_timings), 10)

