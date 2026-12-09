"""D169 regressions for unobserved ground above and below the goal height."""

from dataclasses import replace
import math
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from mc2p.contracts import observation_v3
from mc2p.motion_nav import exploration_search as search
from mc2p.motion_nav.actions.registry import ACTION_REGISTRY
from mc2p.motion_nav.movement_transition import ResourceState
from mc2p.motion_nav.navigation_session import NavigationSessionProfiles
from mc2p.motion_nav.runtime_adapter import NavigationFrame
from mc2p.motion_nav.world_model import BlockGeometry, CellFact, CellKnowledge, WorldView
from mc2p.skills.exploration_decisions import ExplorationDecisions
from scripts.exploration_gauge import load_scene
from tests.motion_nav.test_exploration_search_client import FakeWorker
from tests.motion_nav.test_exploration_search_worker import worker_fixture
from tests.sim.continuity_courses import all_courses, course_scene
from tests.sim.explore_runner import run_exploration
from tests.sim.runner import _goal


_RIM = (12.5, -60., 10.5)
_PIT = (13.5, -63., 10.5)
_EXIT = ((13, -64, 11), (13, -63, 11), (13, -62, 11))
_ACTIONS = tuple(spec.kind_name for spec in ACTION_REGISTRY.edge_generation_specs)


def _pit(*, exit_facts=None):
    # Keep the frozen body, landing and wall coordinates. Only the competing
    # passages and the hidden south exit are needed to reproduce the choice.
    _, task = worker_fixture(facts={}, body_position=(12.56, -60., 10.63),
                             goal=(19.5, -60., 19.5))
    stamp = task.body.stamp
    stone = CellFact(CellKnowledge.BLOCK, stamp, BlockGeometry.full_cube('minecraft:stone'))
    air = CellFact(CellKnowledge.AIR, stamp)
    corridor = ({(x, 10) for x in range(10, 15)}
                | {(14, z) for z in range(-1, 10)}
                | {(x, -1) for x in range(15, 20)}
                | {(19, z) for z in range(0, 20)})
    facts = {(x, y, z): (stone if y < -60 or (x, z) not in corridor and y < -57 else air)
             for x in range(9, 22) for z in range(-3, 22) for y in range(-65, -54)}
    for y in range(-63, -60):
        facts[13, y, 10] = air
    for z in range(11, 18):
        for y in (-64, -63, -62):
            del facts[13, y, z]
    for x in range(13, 19):
        for z in (18, 19):
            for y in range(-64, -57):
                del facts[x, y, z]
    for y in (-61, -60, -59):
        del facts[15, y, -1]
    if exit_facts is not None:
        facts.update(zip(_EXIT, (stone, air, air) if exit_facts == 'tunnel' else (stone,) * 3))
    world = WorldView.detached(task.body.session, 1, 1, facts)
    request = replace(task.request_template, initial_resources=ResourceState((('food_points', 20.),)))
    return world, replace(task, identity=replace(task.identity, enabled_actions=_ACTIONS),
                          request_template=request)


class PitExplorationTests(unittest.TestCase):
    def test_uncertain_tunnel_loses_to_gap_crossing_without_drop_guard(self):
        world, task = _pit()
        with patch.object(search, '_deep_drop_boundary', return_value=None):
            result = search.ExplorationSearchEngine().search(world, task)
        self.assertEqual(result.status, 'complete')
        self.assertEqual(tuple(leg.action[0] for leg in result.legs if leg.action), ('jump_gap',),
                         (result.route, result.question_action, result.questions))
        self.assertEqual(tuple(p.position for p in result.prefix_points[1:3]),
                         (_RIM, (14.5, -60., 10.5)))

    def test_deep_drop_stops_at_the_rim_without_surcharge(self):
        world, task = _pit()
        with patch.object(search, '_OFF_GOAL_EXPLORATION_COST', 0.):
            result = search.ExplorationSearchEngine().search(world, task)
        self.assertEqual(result.status, 'complete')
        self.assertEqual(result.route[-1].position, _RIM)
        self.assertEqual(result.prefix_points[-1].position, _RIM)
        self.assertEqual(result.question_action[0], 'controlled_drop')
        self.assertEqual(tuple(p for p, _ in result.questions), _EXIT)
        self.assertEqual(tuple(p for _, p in result.questions), ((12, 10, -60, 0),) * 3)
        self.assertFalse(any(leg.action for leg in result.legs))
        self.assertEqual(dict(result.metrics)['boundary_step_ticks'], 14)

    def test_known_tunnel_allows_the_real_drop_and_exit_leg(self):
        world, task = _pit(exit_facts='tunnel')
        result = search.ExplorationSearchEngine().search(world, task)
        self.assertEqual(result.status, 'complete')
        self.assertIn(_PIT, tuple(p.position for p in result.route))
        self.assertIn((13.5, -63., 11.5), tuple(p.position for p in result.prefix_points))
        self.assertTrue(any(leg.action and leg.action[0] == 'controlled_drop' for leg in result.legs))
        self.assertEqual(dict(result.metrics)['route_cost_ticks'], 19)
        self.assertEqual(dict(result.metrics)['boundary_step_ticks'], 5)
        self.assertTrue(all(p[2] == 12 for p, _ in result.questions))

    def _observation(self, world, task):
        worker = FakeWorker()
        decisions = ExplorationDecisions(goal=_goal(task.goal_position), search_worker=worker,
            profiles=NavigationSessionProfiles.load(Path('config/motion-navigation')))
        self.addCleanup(decisions.close)
        engine = search.ExplorationSearchEngine()
        frame = NavigationFrame(world.session, task.body, world, 'test')
        anchor = SimpleNamespace(physics_state=task.request_template.entry_physics_state)
        session = SimpleNamespace(active_route=None)

        def decide(frame, tick, *, look_granted=False):
            return decisions.decide(frame, tick, session=session, state_anchor=anchor,
                                    look_granted=look_granted, eye_height=1.62)

        decisions.bind(frame, state_anchor=anchor)
        worker.deliver(engine.search(world, worker.active))
        first = decide(frame, 1).submission
        self.assertEqual(first.suggested_points[-1], (12.8, -60., 10.5))
        self.assertEqual(first.endpoint_half_width, .12)
        self.assertFalse(first.strict_legs)
        decisions.submitted(frame, 1, first)
        return worker, engine, decisions, frame, decide, first.source

    def test_probe_excludes_the_drop_after_ten_ticks_without_evidence(self):
        world, task = _pit()
        with patch.object(search, '_OFF_GOAL_EXPLORATION_COST', 0.):
            worker, engine, decisions, frame, decide, key = self._observation(world, task)
            x, y, z = (12.8, -60., 10.5)
            dx, dz = 13.5 - x, 11.5 - z
            body = replace(frame.body, position=(x, y, z),
                           body_box=frame.body.body_box.moved(x - frame.body.position[0], 0.,
                                                             z - frame.body.position[2]),
                           yaw_radians=math.atan2(-dx, dz),
                           pitch_radians=math.atan2(y + 1.62 - (-62.5), math.hypot(dx, dz)))
            frame = replace(frame, body=body)
            for tick in range(2, 12):
                decide(frame, tick, look_granted=True)
            self.assertFalse(decisions.exclusion_events)
            stopped = decide(frame, 12, look_granted=True).submission
            self.assertEqual(stopped.suggested_points, ())
            self.assertEqual(decisions.exclusion_events, [dict(tick=12, kind='excluded', source=key)])
            if worker.active is not None:
                worker.deliver(engine.search(world, worker.active))
            decide(frame, 13, look_granted=True)
            self.assertIn(key, worker.active.identity.excluded)
            worker.deliver(engine.search(world, worker.active))
            resumed = decide(frame, 14, look_granted=True).submission
            self.assertIn('jump_gap', tuple(leg.kind for leg in resumed.strict_legs))

    def test_probe_replans_as_soon_as_the_exit_is_observed(self):
        for exit_facts, expected in (('wall', 'jump_gap'), ('tunnel', 'controlled_drop')):
            with self.subTest(exit=exit_facts), patch.object(search, '_OFF_GOAL_EXPLORATION_COST', 0.):
                world, task = _pit()
                worker, engine, decisions, frame, decide, _ = self._observation(world, task)
                observed, _ = _pit(exit_facts=exit_facts)
                cells = dict(observed.known_cells((9, 21, -65, -55, -3, 21)))
                updated = WorldView.detached(world.session, 2, 2, cells)
                if worker.active is not None:
                    worker.deliver(engine.search(world, worker.active))
                frame = replace(frame, world=updated)
                decide(frame, 2)
                self.assertIsNotNone(worker.active)
                worker.deliver(engine.search(updated, worker.active))
                next_route = decide(frame, 3).submission
                self.assertIn(expected, tuple(leg.kind for leg in next_route.strict_legs))
                self.assertIsNone(next_route.endpoint_half_width)
                self.assertFalse(decisions.exclusion_events)




class SkybridgeExplorationTests(unittest.TestCase):
    def test_unknown_wall_top_support_loses_to_a_ground_route(self):
        _, task = worker_fixture(facts={}, body_position=(.5, -60., .5), goal=(9.5, -60., .5))
        stamp = task.body.stamp
        stone = CellFact(CellKnowledge.BLOCK, stamp, BlockGeometry.full_cube('minecraft:stone'))
        air = CellFact(CellKnowledge.AIR, stamp)
        ground = ({(0, z) for z in range(-3, 1)} | {(x, -3) for x in range(10)}
                  | {(9, z) for z in range(-3, 1)} | {(8, 0)})
        facts = {(x, y, z): (stone if y < -60 or (x, z) not in ground and y < -57 else air)
                 for x in range(-2, 12) for z in range(-5, 3) for y in range(-65, -54)}
        facts[1, -59, 0] = facts[1, -58, 0] = air
        for x in range(2, 8):
            del facts[x, -60, 0]
            for y in (-64, -63, -62, -61, -59, -58):
                facts[x, y, 0] = air
        world = WorldView.detached(task.body.session, 1, 1, facts)
        task = replace(task, identity=replace(task.identity,
                           enabled_actions=('walk', 'jump_up', 'controlled_drop')),
                       request_template=replace(task.request_template, entry_physics_state=None,
                           initial_resources=ResourceState((('food_points', 20.),))))

        with patch.object(search, '_OFF_GOAL_EXPLORATION_COST', 0.):
            unchecked = search.ExplorationSearchEngine().search(world, task)
        self.assertTrue(any(leg.action and leg.action[0] == 'jump_up' for leg in unchecked.legs),
                        (unchecked.route, unchecked.question_action))
        self.assertTrue(any(y == -59. and world.cell((x, -60, z)).knowledge is CellKnowledge.UNKNOWN
                            for x, y, z in dict(unchecked.metrics)['continuation']))

        scored = search.ExplorationSearchEngine().search(world, task)
        self.assertEqual(scored.status, 'complete')
        self.assertTrue(scored.all_known)
        self.assertTrue(all(p.position[1] == -60. for p in scored.prefix_points))
        self.assertFalse(scored.questions)
        self.assertFalse(dict(scored.metrics)['continuation'])


class CrossHeightSimulationTests(unittest.TestCase):
    def test_cross_height_and_goal_height_drops_arrive_within_budget(self):
        names = ('d169-second-floor-same-xz', 'd169-ridge-over-start-goal',
                 'd169-three-level-slope-b', 'a3', 'drop-4-budget')
        budget_course = next(course for course in all_courses() if course.name == 'drop-4-budget')
        with patch.object(observation_v3, 'SIM_FULL_VIEW_AIR', True):
            for name in names:
                with self.subTest(scene=name):
                    if name == budget_course.name:
                        scene = course_scene(budget_course).with_floor()
                        start, goal, yaw = budget_course.start, budget_course.goal, budget_course.yaw_degrees
                        budget = budget_course.damage_budget
                    else:
                        scene, start, goal, yaw, *_ = load_scene(name)
                        budget = 0.
                    result = run_exploration(scene, start, goal, yaw_degrees=yaw,
                        add_floor=False, max_ticks=300, damage_points=budget)
                    self.assertEqual(result.result, 'arrived', (result.reason, result.final_position))
                    self.assertTrue(result.trace[-1]['released'])
                    self.assertLessEqual(max(row['damage'] for row in result.trace), budget)
                    self.assertTrue(all(row['navigation_contract_violation'] is None for row in result.trace))
                    if name != budget_course.name:
                        self.assertFalse(any(row['drop_observation_waiting'] for row in result.logic_timings))
