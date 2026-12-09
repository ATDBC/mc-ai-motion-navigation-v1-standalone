"""D147 formal-path disturbances and strict air-entry checks.

Artifacts are evidence, including failed runs; no simulator/backend code is changed.
"""
from contextlib import nullcontext
from dataclasses import asdict, replace
import json
import math
from pathlib import Path
import unittest
from unittest.mock import patch

from mc2p.contracts.behavior import BehaviorProfileV0
from mc2p.motion_nav.ground_modes import NavigationUrgency
from tests.sim.backend import CalculatorBackend
from tests.sim.continuity_courses import ContinuityCourse, course_scene, sprint_courses
from tests.sim.runner import Event, LatencyMotionWorker, Scenario, run


ARTIFACTS = Path('.tmp/codex-T134/b-directed-disturbances')


def _long_air_course(name, tail_height, *, gap=False, gap_cells=1):
    heights = {(x, z): 63 for x in (-1, 0, 1) for z in range(21)}
    heights.update({(x, z): tail_height for x in (-1, 0, 1)
                    for z in range(21 + gap_cells if gap else 21, 29)})
    return ContinuityCourse(name, heights, (.5, 64., .5), (.5, tail_height + 1., 27.5))


class SprintDisturbanceTests(unittest.TestCase):
    def measured_run(self, course, *, events=(), initial_food=20, urgency=NavigationUrgency.DEFAULT):
        scenario = Scenario(course.name, course_scene(course), course.start, course.goal,
                            events=list(events), max_ticks=600, damage_points=course.damage_budget)
        backend = None
        air_entries = []
        previous_action = None
        actor_food = None
        issued_movement = []
        before_physics = None

        class ResourceObservingBackend(CalculatorBackend):
            # The common backend fixture projects its default food=20. This
            # test-local sensor must expose the changed physics resource too.
            def advance(self, movement, look_yaw=0.0, look_pitch=0.0):
                nonlocal before_physics
                before_physics = dict(movement_tick=self.movement_tick,
                    position=self.state.position, sprinting=self.state.sprinting,
                    velocity=self.state.velocity_blocks_per_tick)
                super().advance(movement, look_yaw, look_pitch)

            def observation(self, **kwargs):
                observation = super().observation(**kwargs)
                own = replace(observation.self_state.value, food_points=self.state.food_points)
                return replace(observation,
                    self_state=replace(observation.self_state, value=own),
                    food_points=replace(observation.food_points, value=self.state.food_points))

        def backend_factory(*args, **kwargs):
            nonlocal backend
            backend = ResourceObservingBackend(*args, **kwargs)
            backend.state = replace(backend.state, food_points=initial_food)
            return backend

        def control(context):
            nonlocal previous_action, actor_food, issued_movement
            before = backend.state
            actor_food = context.driver.runtime.observation.self_state.value.food_points
            issued_before = len(backend.actions)
            context.driver.tick(BehaviorProfileV0(), context.clock[0] + 500_000_000)
            issued_movement = [asdict(action.movement) for action in backend.actions[issued_before:]]
            kind = context.diagnostics.action_kind
            action = context.diagnostics.action_index
            label = None if kind is None else kind.removesuffix('Segment')
            if label in {'JumpGap', 'JumpUp', 'LongJump', 'ControlledDrop'} and action != previous_action:
                air_entries.append(dict(action_index=action, kind=label,
                    movement_tick=before.movement_tick_id, position=before.position,
                    sprinting=before.sprinting, on_ground=before.on_ground,
                    speed=math.hypot(before.velocity_blocks_per_tick[0],
                                     before.velocity_blocks_per_tick[2]) * 20))
            previous_action = action

        ARTIFACTS.mkdir(parents=True, exist_ok=True)
        attempt = 1
        directory = ARTIFACTS / f'{course.name}-{attempt:03d}'
        while directory.exists():
            attempt += 1
            directory = ARTIFACTS / f'{course.name}-{attempt:03d}'
        directory.mkdir()
        with (directory / f'{course.name}.jsonl').open('w', encoding='utf-8', newline='\n') as stream:
            def record(row):
                row['actor_food_before_decision'] = actor_food
                row['issued_movement'] = issued_movement
                row['actual_sprinting'] = backend.state.sprinting
                row['food_points'] = backend.state.food_points
                row['horizontal_collision'] = backend.state.horizontal_collision
                row['before_physics'] = before_physics
                stream.write(json.dumps(row, ensure_ascii=False) + '\n')
            result = run(scenario, urgency=urgency,
                         backend_factory=backend_factory, trace_sink=record,
                         control_step=control, motion_factory=LatencyMotionWorker)
        summary = dict(name=course.name, urgency=urgency.value, outcome=result.outcome, reason=result.reason,
                       ticks=result.ticks, damage=result.damage, violations=result.violations,
                       final_position=result.final_position, events=result.events,
                       applied_perturbations=result.applied_perturbations,
                       air_entries=air_entries,
                       sprint_ticks=[row['movement_tick'] for row in result.trace if row['actual_sprinting']],
                       collision_ticks=[row['movement_tick'] for row in result.trace if row['horizontal_collision']],
                       collisions=[{key: row[key] for key in (
                           'movement_tick', 'before_physics', 'position', 'actual_sprinting',
                           'sampled_input', 'sample_state', 'command_event', 'input_window')}
                           for row in result.trace if row['horizontal_collision']])
        (directory / f'{course.name}.json').write_text(
            json.dumps(summary, ensure_ascii=False, indent=2) + '\n', encoding='utf-8', newline='\n')
        return result, summary

    def assert_success_without_damage_or_violations(self, result):
        self.assertEqual(result.outcome, 'success', result.reason)
        self.assertEqual(result.damage, 0.)
        self.assertEqual(result.violations, [])
        self.assertTrue(any(row['actual_sprinting'] for row in result.trace), 'no actual sprint occurred')

    def test_food_10_to_9_during_sprint_continues_remaining_route_at_walk(self):
        course = replace(sprint_courses()[1], name='d147-food-10-to-9')
        drop_tick = []

        def drop(context):
            drop_tick.append(context.backend.movement_tick + 1)
            context.backend.state = replace(context.backend.state, food_points=9)

        event = Event('food-10-to-9',
                      lambda ctx: ctx.backend.state.sprinting and ctx.backend.state.position[2] >= 5.5,
                      drop)
        result, _ = self.measured_run(course, initial_food=10, events=(event,))
        self.assert_success_without_damage_or_violations(result)
        self.assertEqual(len(drop_tick), 1)
        remaining = [row for row in result.trace if row['movement_tick'] >= drop_tick[0]]
        self.assertTrue(remaining)
        observed = [row for row in remaining if row['actor_food_before_decision'] == 9]
        self.assertTrue(observed)
        self.assertTrue(all(not command['sprint'] for row in observed
                            for command in row['issued_movement']))
        after_lease = [row for row in remaining
                       if row['movement_tick'] >= observed[0]['movement_tick'] + 2]
        self.assertTrue(all(not row['sampled_input']['sprint'] for row in after_lease))
        self.assertTrue(all(not row['actual_sprinting'] for row in after_lease))

    def test_temporary_wall_collision_reports_actual_outcome_against_unhurried(self):
        outcomes = {}
        for urgency in (NavigationUrgency.UNHURRIED, NavigationUrgency.DEFAULT):
            course = replace(sprint_courses()[0], name=f'd147-wall-{urgency.value}')
            injection = []

            def wall(context):
                at = context.backend.movement_tick + 1
                z = math.ceil(context.backend.state.position[2] + .3)
                cells = {(x, y, z): 'minecraft:stone' for x in (-1, 0, 1) for y in range(64, 68)}
                context.backend.perturbations.world_edits[at] = cells
                context.backend.perturbations.world_edits[at + 4] = {cell: None for cell in cells}
                injection.append(at)

            def near_wall_plane(context):
                state = context.backend.state
                front_z = state.position[2] + .3
                # Insert a wall within the next step, rather than up to one
                # whole cell away where the controller can observe and brake.
                gap = math.ceil(front_z) - front_z
                return (state.position[2] >= 5.5 and 0.0 < gap <= .1
                        and (urgency is NavigationUrgency.UNHURRIED or state.sprinting))

            event = Event('temporary-wall', near_wall_plane, wall)
            result, summary = self.measured_run(course, events=(event,), urgency=urgency)
            self.assertEqual(len(injection), 1)
            self.assertEqual(result.damage, 0.)
            self.assertEqual(result.violations, [])
            self.assertIn(result.outcome, {'failed', 'success'}, result.reason)
            self.assertFalse(result.trace[-1]['source_bound'])
            self.assertTrue(result.trace[-1]['on_ground'])
            if urgency is NavigationUrgency.DEFAULT:
                self.assertTrue(summary['collision_ticks'], 'injection did not produce wall collision')
                hit = summary['collisions'][0]
                self.assertEqual(hit['movement_tick'], injection[0])
                self.assertTrue(hit['before_physics']['sprinting'])
                self.assertTrue(hit['actual_sprinting'])
                self.assertIsNotNone(hit['command_event']['accepted'])
                self.assertEqual(hit['sample_state'], 'leased')
                self.assertEqual(hit['sampled_input']['forward'], 1.)
                self.assertTrue(hit['sampled_input']['sprint'])
                self.assertLessEqual(hit['input_window']['requested_first_tick'], hit['movement_tick'])
                self.assertGreaterEqual(hit['input_window']['requested_last_tick'], hit['movement_tick'])
            outcomes[urgency] = result.outcome
        self.assertEqual(outcomes[NavigationUrgency.DEFAULT], outcomes[NavigationUrgency.UNHURRIED])

    def test_existing_knockback_impulse_during_sprint_recovers_without_stale_permission(self):
        from scripts.d142_disturbance_matrix import disturbance_impulse
        course = replace(sprint_courses()[1], name='d147-sprint-knockback')
        injection = []

        def knock(context):
            at = context.backend.movement_tick + 1
            context.backend.perturbations.impulses[at] = disturbance_impulse(course.start, course.goal, 'knock-back')
            injection.append(at)

        event = Event('sprint-knockback',
                      lambda ctx: ctx.backend.state.sprinting and ctx.backend.state.position[2] >= 5.5,
                      knock)
        result, _ = self.measured_run(course, events=(event,))
        self.assert_success_without_damage_or_violations(result)
        self.assertEqual(len(injection), 1)
        self.assertIn(('external_push_backward', injection[0]), result.applied_perturbations)
        self.assertTrue(any(row['recovery_total_starts'] > 0 for row in result.trace))

    def test_long_straight_releases_sprint_before_existing_air_entry_gates(self):
        for course in (_long_air_course('d147-sprint-gap', 63, gap=True),
                       _long_air_course('d147-sprint-long-jump', 63, gap=True, gap_cells=3),
                       _long_air_course('d147-sprint-up', 64),
                       _long_air_course('d147-sprint-drop', 61)):
            with self.subTest(course=course.name):
                # Keep this arm on the strict entry gate of a low drop when a
                # continuous ground traversal could bypass that gate.
                strict_drop = (
                    patch('mc2p.motion_nav.actions.controlled_drop.prove_low_descent', return_value=None)
                    if course.name == 'd147-sprint-drop' else nullcontext()
                )
                with strict_drop:
                    result, summary = self.measured_run(course)
                self.assert_success_without_damage_or_violations(result)
                self.assertTrue(summary['air_entries'], 'no air entry was observed')
                if course.name == 'd147-sprint-long-jump':
                    self.assertTrue(any(row['kind'] == 'LongJump' for row in summary['air_entries']))
                if course.name == 'd147-sprint-drop':
                    self.assertTrue(any(row['kind'] == 'ControlledDrop' for row in summary['air_entries']))
                self.assertTrue(all(not row['sprinting'] for row in summary['air_entries']))
                self.assertTrue(all(row['speed'] <= 3.0 for row in summary['air_entries']))


if __name__ == '__main__':
    unittest.main()
