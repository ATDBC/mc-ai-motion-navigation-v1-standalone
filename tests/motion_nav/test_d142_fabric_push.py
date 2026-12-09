"""D142 push probe: fake ports and synthetic body observations only."""
from contextlib import redirect_stderr
import hashlib
import io
import json
import os
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from scripts import d138_continuity_fabric_runtime as probe
from scripts import run_action_continuity_fabric as launcher
from tests.motion_nav import test_d138_fabric_runner as existing
from tests.sim.continuity_courses import all_courses

TEMP = Path.cwd() / '.tmp/codex-T58'


class D142PushOptionsTests(unittest.TestCase):
    def test_repeated_specs_keep_order_and_clear_stale_environment(self):
        specs = ['flat:20:damage-resist:back', 'flat:20:damage:left', 'flat:20:damage:left']
        with patch.dict(os.environ, {}, clear=True), patch.object(launcher, 'launcher_main', return_value=0) as run:
            args = ['--d138', '--timeout-seconds', '600']
            for spec in specs:
                args.extend(['--d142-push', spec])
            self.assertEqual(launcher.main(args), 0)
            self.assertEqual(json.loads(os.environ['MC2P_D142_PUSHES']), specs)
            self.assertEqual([p['spec'] for p in probe.selected_pushes()], specs)
            run.assert_called_once_with(['--r25-planning-information-probe', '--timeout-seconds', '600'])
            launcher.main(['--d138'])
            self.assertNotIn('MC2P_D142_PUSHES', os.environ)
            launcher.main([])
            self.assertNotIn('MC2P_D142_PUSHES', os.environ)

    def test_all_methods_directions_and_tick_zero(self):
        for method in ('damage', 'damage-resist'):
            for direction in ('fwd', 'back', 'left', 'right'):
                value = probe.parse_d142_push(f'flat:0:{method}:{direction}')
                self.assertEqual((value['course'], value['tick'], value['method'], value['direction']),
                                 ('flat', 0, method, direction))

    def test_invalid_and_conflicting_arguments_never_call_launcher(self):
        invalid = ['flat:20:damage', 'flat:20:damage:back:extra', 'unknown:20:damage:back',
                   'flat:-1:damage:back', 'flat:1.5:damage:back', 'flat::damage:back',
                   'flat:abc:damage:back', 'flat:20:tp:back', 'flat:20:damage:north']
        cases = [['--d138', '--d142-push', spec] for spec in invalid]
        cases += [['--d142-push', 'flat:20:damage:back'],
                  ['--d138', '--d138-course', 'flat', '--d142-push', 'flat:20:damage:back']]
        for args in cases:
            with self.subTest(args=args), patch.object(launcher, 'launcher_main') as run, \
                    redirect_stderr(io.StringIO()):
                with self.assertRaises(SystemExit) as raised:
                    launcher.main(args)
                self.assertEqual(raised.exception.code, 2)
                run.assert_not_called()


class D142PushGeometryTests(unittest.TestCase):
    def test_course_directions_match_matrix_convention(self):
        start, goal = (2., 64., -1.), (5., 70., 3.)
        expected = dict(fwd=(.6, 0., .8), back=(-.6, 0., -.8),
                        left=(.8, 0., -.6), right=(-.8, 0., .6))
        for direction, vector in expected.items():
            self.assertEqual(probe.d142_push_direction(start, goal, direction), vector)
        with self.assertRaises(ValueError):
            probe.d142_push_direction(start, start, 'fwd')

    def test_marker_uses_observed_position_minus_push_direction(self):
        commands = probe.d142_push_commands((1.23456, 100.12345, -2.34567), (.8, 0., -.6))
        self.assertEqual(commands, (
            'summon minecraft:marker 0.035 100.123 -1.446 '
            '{Tags:["mc2p_d142_push"]}',
            'damage MC2PProbe 1 minecraft:mob_attack by @e[tag=mc2p_d142_push,limit=1]',
            'kill @e[tag=mc2p_d142_push]'))


def frame(tick, velocity, health=20., sequence=None):
    return dict(movement_tick=tick, observation_sequence=tick if sequence is None else sequence,
                velocity=velocity, health=health)


def push_event(tick=100):
    return dict(spec='flat:20:damage:left', movement_tick=tick, observation_sequence=tick,
                velocity=[0., 0., 4.], health=20., push_direction=[1., 0., 0.])


class D142PushAnalysisTests(unittest.TestCase):
    trial = dict(outcome='failed', reason='test failure', damage=1.)

    def test_horizontal_change_latency_units_and_ten_tick_health_window(self):
        rows = [frame(99, [8., 0., 4.]), frame(100, [0., 0., 4.]),
                frame(101, [0., 0., 4.]), frame(103, [6., 7., 2.], 19.),
                frame(109, [3., 0., 2.], 18.), frame(113, [0., 0., 2.], 17.),
                frame(114, [0., 0., 2.], 10.)]
        result = probe.analyze_d142_push(rows, push_event(), self.trial)
        self.assertEqual(result['status'], 'velocity_change_observed')
        self.assertEqual(result['latency_ticks'], 3)
        self.assertEqual(result['velocity_before_blocks_per_second'], [0., 0., 4.])
        self.assertEqual(result['velocity_after_blocks_per_second'], [6., 7., 2.])
        self.assertEqual(result['velocity_delta_blocks_per_second'], [6., 7., -2.])
        self.assertEqual(result['velocity_delta_blocks_per_tick'], [.3, .35, -.1])
        self.assertEqual(result['minimum_health_10_ticks'], 17.)
        self.assertEqual(result['minimum_health_change_10_ticks'], -3.)
        self.assertTrue(result['health_window_complete'])
        self.assertEqual(result['velocity_observation_gap_ticks'], 2)
        for key in ('outcome', 'reason', 'damage'):
            self.assertEqual(result[key], self.trial[key])

    def test_horizontal_projection_alone_uses_both_axes(self):
        event = {**push_event(), 'push_direction': [.6, 0., .8]}
        # Each horizontal component is below one, but their projection is 1.26.
        rows = [frame(100, [0., 0., 4.]), frame(101, [.9, 0., 4.9])]
        result = probe.analyze_d142_push(rows, event, self.trial)
        self.assertEqual(result['status'], 'velocity_change_observed')
        self.assertEqual(result['latency_ticks'], 1)
        # A perpendicular acceleration must not count as a push in this direction.
        rows = [frame(100, [0., 0., 4.]), frame(101, [8., 0., -2.])]
        self.assertEqual(probe.analyze_d142_push(rows, event, self.trial)['status'],
                         'no_velocity_change_observed')

    def test_vertical_change_and_incomplete_health_window(self):
        result = probe.analyze_d142_push([frame(100, [0., 0., 4.]),
            frame(101, [-5., 2.01, 4.], 19.)], push_event(), self.trial)
        self.assertEqual(result['latency_ticks'], 1)
        self.assertFalse(result['health_window_complete'])

    def test_thresholds_are_strict_and_projection_keeps_its_sign(self):
        result = probe.analyze_d142_push([frame(100, [0., 0., 4.]),
            frame(101, [-8., 0., 4.]), frame(102, [-7., 2., 4.])], push_event(), self.trial)
        self.assertEqual(result['status'], 'no_velocity_change_observed')
        self.assertIsNone(result['latency_ticks'])

    def test_already_changed_command_frame_is_not_mistaken_for_command_effect(self):
        event = {**push_event(), 'velocity': [6., 7., 2.]}
        result = probe.analyze_d142_push([frame(99, [0., 0., 4.]),
            frame(100, [6., 7., 2.]), frame(101, [6., 7., 2.])], event, self.trial)
        self.assertEqual(result['status'], 'no_velocity_change_observed')


class D142PushRunnerTests(unittest.TestCase):
    def setUp(self):
        TEMP.mkdir(parents=True, exist_ok=True)

    def test_default_all_seventeen_course_command_bytes_match_original_snapshot(self):
        with patch.dict(os.environ, {}, clear=True), tempfile.TemporaryDirectory(dir=TEMP) as directory:
            (summary, _, _), _, commands, _ = existing.D138RunnerLifecycleTests().run_fake(
                directory, courses=all_courses())
            payload = ('\n'.join(commands) + '\n').encode('utf-8')
            self.assertEqual(len(commands), 1091)
            self.assertEqual(hashlib.sha256(payload).hexdigest(),
                             '7b0add4c15179dfe2884299c381178cc77a855245914aac28470d27c7751c913')
            self.assertNotIn('d142_push', summary)
            self.assertFalse((Path(directory) / 'd142-push-events.jsonl').exists())

    def test_order_duplicate_specs_timing_resistance_and_persisted_analysis(self):
        specs = ['flat:20:damage-resist:back', 'flat:20:damage:left', 'flat:20:damage:left']
        events, batches = [], []
        with patch.dict(os.environ, {'MC2P_D142_PUSHES': json.dumps(specs)}, clear=True), \
                tempfile.TemporaryDirectory(dir=TEMP) as directory:
            (summary, _, _), _, commands, _ = existing.D138RunnerLifecycleTests().run_fake(
                directory, events=events, navigation_frames=33, push_velocity=(8., 7., -4.),
                fixture_batches=batches)
            trials = summary['trials']
            self.assertEqual(summary['selected_courses'], ['flat'] * 3)
            self.assertEqual(len(set(t['id'] for t in trials)), 3)
            results = summary['d142_push']
            self.assertEqual([r['spec'] for r in results], specs)
            raw = (Path(directory) / 'd142-push-events.jsonl').read_bytes()
            self.assertNotIn(b'\r\n', raw)
            issued = [json.loads(line) for line in raw.splitlines()]
            self.assertEqual(len(issued), 3)
            push_batches = [b for b in batches if any(c.startswith('damage ') for c in b['commands'])]
            self.assertEqual(len(push_batches), 3)
            for batch, event in zip(push_batches, issued):
                for key in ('commands', 'movement_tick', 'observation_sequence'):
                    self.assertEqual(batch[key], event[key])
                self.assertEqual(len(batch['commands']), 3)
            rows = [json.loads(line) for line in
                    (Path(directory) / 'd138-continuity-frames.jsonl').read_text('utf-8').splitlines()]
            starts = [tick for name, tick in events if name == 'start']
            for trial, result, event, start in zip(trials, results, issued, starts):
                self.assertEqual(trial['d142_push'], result)
                self.assertEqual(event['movement_tick'] - start, 20)
                self.assertEqual(event['movement_tick_offset'], 20)
                self.assertEqual(result['latency_ticks'], 1)
                self.assertEqual(result['damage'], 1.)
                matching = [r for r in rows if r['trial'] == trial['id']
                            and r['observation_sequence'] == event['observation_sequence']]
                self.assertEqual(len(matching), 1)
                self.assertEqual(matching[0]['position'], event['position'])
                self.assertEqual(matching[0]['velocity'], event['velocity'])
                self.assertEqual(result['event'], event)
                self.assertTrue(result['health_window_complete'])
            resistance = 'effect give MC2PProbe minecraft:resistance 600 4 true'
            self.assertEqual(commands.count(resistance), 1)
            index = commands.index(resistance)
            self.assertEqual(commands[index - 1], 'effect clear MC2PProbe')
            self.assertEqual(commands.count('kill @e[tag=mc2p_d142_push]'), 9)
            saved = json.loads((Path(directory) / 'd138-continuity-summary.json').read_text('utf-8'))
            self.assertEqual(saved['d142_push'], results)

    def test_requested_four_spec_probe_order_and_fixture_failure_cleanup(self):
        specs = ['flat:20:damage-resist:back', 'flat:20:damage-resist:left',
                 'flat:20:damage:back', 'flat:20:damage:left']
        with patch.dict(os.environ, {'MC2P_D142_PUSHES': json.dumps(specs)}, clear=True), \
                tempfile.TemporaryDirectory(dir=TEMP) as directory:
            (summary, _, _), _, commands, _ = existing.D138RunnerLifecycleTests().run_fake(
                directory, navigation_frames=22, push_velocity=(8., 7., -4.), inconsistent_seeds=10)
            self.assertEqual([r['spec'] for r in summary['d142_push']], specs)
            self.assertEqual(summary['trials'][0]['outcome'], 'fixture_error')
            self.assertEqual(summary['d142_push'][0]['status'], 'push_not_issued')
            self.assertEqual(sum(c.startswith('damage ') for c in commands), 3)
            self.assertEqual(commands.count('kill @e[tag=mc2p_d142_push]'), 11)

    def test_skipped_tick_issues_once_on_first_observation_at_or_after_target(self):
        with patch.dict(os.environ, {'MC2P_D142_PUSHES': '["flat:20:damage:back"]'}, clear=True), \
                tempfile.TemporaryDirectory(dir=TEMP) as directory:
            (summary, _, _), _, commands, _ = existing.D138RunnerLifecycleTests().run_fake(
                directory, navigation_frames=10, control_tick_step=3)
            result, = summary['d142_push']
            self.assertEqual(result['event']['movement_tick_offset'], 21)
            self.assertEqual(result['status'], 'no_velocity_change_observed')
            self.assertEqual(sum(c.startswith('damage ') for c in commands), 1)

    def test_tick_zero_is_issued_before_first_control_frame(self):
        events = []
        with patch.dict(os.environ, {'MC2P_D142_PUSHES': '["flat:0:damage:back"]'}, clear=True), \
                tempfile.TemporaryDirectory(dir=TEMP) as directory:
            (summary, _, _), _, _, _ = existing.D138RunnerLifecycleTests().run_fake(directory, events=events)
            result, = summary['d142_push']
            self.assertEqual(result['event']['movement_tick_offset'], 0)
            start = next(i for i, (name, _) in enumerate(events) if name == 'start')
            fixture = next(i for i in range(start, len(events)) if events[i][0] == 'fixture')
            control = next(i for i in range(start, len(events)) if events[i][0] == 'control_frame')
            self.assertLess(fixture, control)

    def test_terminal_before_requested_tick_is_reported_without_firing_in_cleanup(self):
        with patch.dict(os.environ, {'MC2P_D142_PUSHES': '["flat:2:damage:back"]'}, clear=True), \
                tempfile.TemporaryDirectory(dir=TEMP) as directory:
            (summary, _, _), _, commands, _ = existing.D138RunnerLifecycleTests().run_fake(directory)
            result, = summary['d142_push']
            self.assertEqual(result['status'], 'push_not_issued')
            self.assertIsNone(result['event'])
            self.assertFalse(any(c.startswith('damage ') for c in commands))
            self.assertEqual(commands.count('kill @e[tag=mc2p_d142_push]'), 2)
            self.assertEqual((Path(directory) / 'd142-push-events.jsonl').read_bytes(), b'')
