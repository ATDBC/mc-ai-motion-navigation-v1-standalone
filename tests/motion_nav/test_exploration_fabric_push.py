"""Exploration damage push entry checks; no process or game is launched."""
from contextlib import redirect_stderr
import gzip
from io import StringIO
import json
import os
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from scripts import run_action_continuity_fabric as entry
from scripts.exploration_fabric_cli import parse_explore_push
from scripts.exploration_fabric_runtime import ExplorationPushProbe
from scripts.exploration_fabric_runtime import push_control_comparisons
from scripts.d138_continuity_fabric_runtime import d142_push_commands
from scripts.exploration_replay import render_replay


class PushEntryTests(unittest.TestCase):
    def reject(self, args):
        with patch.dict(os.environ, {}, clear=True), patch.object(entry, 'launcher_main') as launch, \
                redirect_stderr(StringIO()), self.assertRaises(SystemExit) as error:
            entry.main(args)
        self.assertEqual(error.exception.code, 2)
        launch.assert_not_called()

    def test_invalid_push_arguments_never_launch(self):
        self.reject(['--explore-push', 'corner:30:damage:left'])
        for spec in ('corner:30:damage', 'bad:30:damage:left', 'corner:-1:damage:left',
                     'corner:1.5:damage:left', 'corner:３０:damage:left',
                     'corner:30:velocity:left', 'corner:30:damage:north'):
            with self.subTest(spec=spec):
                self.reject(['--explore', '--explore-push', spec])

    def test_pushes_are_independent_runs_and_share_five_run_limit(self):
        spec = 'corner:80:damage:left'
        with patch.dict(os.environ, {}, clear=True), patch.object(entry, 'launcher_main', return_value=0):
            self.assertEqual(entry.main(['--explore', '--explore-scene', 'maze_02']
                + ['--explore-push', spec] * 4), 0)
            self.assertEqual(json.loads(os.environ['MC2P_EXPLORATION_SCENES']),
                             ['maze_02'] + ['corner'] * 4)
            pushes = json.loads(os.environ['MC2P_EXPLORATION_PUSHES'])
            self.assertEqual([p['run_index'] for p in pushes], [1, 2, 3, 4])
        self.reject(['--explore'] + ['--explore-push', spec] * 6)
        self.reject(['--explore', '--explore-scene', 'corner'] + ['--explore-push', spec] * 5)

    def test_no_push_clears_stale_environment(self):
        with patch.dict(os.environ, {'MC2P_EXPLORATION_PUSHES': '["stale"]'}, clear=True), \
                patch.object(entry, 'launcher_main', return_value=0):
            entry.main(['--explore', '--explore-scene', 'corner'])
            self.assertNotIn('MC2P_EXPLORATION_PUSHES', os.environ)


class PushProbeTests(unittest.TestCase):
    @staticmethod
    def body(tick, position=(2., 64., 4.)):
        return SimpleNamespace(movement_tick_id=tick, sequence_id=tick+10, position=position,
            velocity_blocks_per_second=(1., 0., 0.), health_points=20.,
            is_on_ground=True, horizontal_collision=False)

    def test_writer_is_silent_without_explicit_push_and_before_due_tick(self):
        commands = []
        probe = ExplorationPushProbe(None, commands.append, 100)
        probe.issue(self.body(180), [], ())
        self.assertEqual(commands, [])
        probe = ExplorationPushProbe(parse_explore_push('corner:30:damage:fwd'), commands.append, 100)
        probe.issue(self.body(129), [], ())
        probe.issue(self.body(130), [], (), phase='cleanup')
        self.assertEqual(commands, [])

    def test_at_requested_offset_reuses_d142_commands_once_and_current_motion(self):
        commands = []
        probe = ExplorationPushProbe(parse_explore_push('corner:30:damage:left'), commands.append, 100)
        rows = [dict(position=(2., 64., 4.), pre_position=(1.8, 64., 4.), displacement=.2)]
        probe.issue(self.body(130), rows, ((2., 64., 4.), (2., 64., 10.)))
        probe.issue(self.body(131), rows, ())
        self.assertEqual(commands, [d142_push_commands((2., 64., 4.), (0., 0., -1.))])
        self.assertEqual(probe.event['movement_tick_offset'], 30)
        self.assertEqual(probe.event['movement_tick'], 130)
        self.assertEqual(probe.event['push_direction'], (0., 0., -1.))

    def test_replay_marks_push_positions(self):
        html = render_replay(dict(push=dict(events=[dict(position=[2., 64., 4.], movement_tick=80)])),
                             [dict(position=[2., 64., 4.], movement_tick=80)])
        self.assertIn('P ${p.movement_tick??p.tick}', html)
        self.assertIn('施加推力的位置', html)

    def test_wall_contact_allows_motion_parallel_to_wall_and_requires_observed_flight(self):
        probe = ExplorationPushProbe(parse_explore_push('corner:30:damage:left'), lambda batch: None, 100)
        rows = [dict(position=(2., 64., 4.), pre_position=(1.8, 64., 4.), displacement=.2)]
        probe.issue(self.body(130), rows, ())
        world = SimpleNamespace(cell=lambda cell: SimpleNamespace(knowledge=SimpleNamespace(value='air')))
        ground = self.body(131, (2.1, 64., 4.))
        ground.horizontal_collision = True
        probe.observe(ground, world)
        self.assertIsNone(probe.event['landing'])
        air = self.body(132, (2.2, 64.3, 4.))
        air.is_on_ground = False
        probe.observe(air, world)
        probe.observe(self.body(140, (3.2, 64., 4.)), world)
        self.assertEqual(probe.event['landing']['category'], 'wall_contact')
        self.assertEqual(probe.event['landing_tick'], 140)

    def test_recording_fixture_writer_observes_only_push_after_start(self):
        from tests.motion_nav import test_exploration_fabric_runtime as fixtures
        helper = fixtures.ExplorationSmoke(methodName='runTest')
        with tempfile.TemporaryDirectory() as directory:
            (summary, _, _), batches, _ = helper.run_scene(directory,
                pushes=['corner:30:damage-resist:left'])
            trial = summary['trials'][0]
            self.assertEqual(trial['outcome'], 'arrived', trial['reason'])
            event, = trial['push']['events']
            self.assertEqual(event['movement_tick_offset'], 30)
            self.assertEqual(tuple(event['commands']),
                d142_push_commands(event['position'], event['push_direction']))
            self.assertTrue(any('difficulty normal' in commands for _, commands in batches))
            self.assertTrue(any('effect give MC2PProbe minecraft:resistance 600 4 true' in commands
                                for _, commands in batches))
            self.assertIn('pause_ticks', trial['push'])
            self.assertIn('analysis', trial['push'])
            with gzip.open(Path(directory)/trial['trace_file'], 'rt', encoding='utf8') as stream:
                self.assertTrue(all('health' in json.loads(line) for line in stream))

    def test_control_comparison_uses_relative_duration_and_displacement_distance(self):
        trials = [dict(id='control', scene='corner', outcome='arrived', arrival_tick=260,
                       exploration_start_movement_tick=100, distance=36.),
                  dict(id='pushed', scene='corner', outcome='arrived', arrival_tick=688,
                       exploration_start_movement_tick=500, distance=39., push={})]
        push_control_comparisons(trials)
        compared = trials[1]['push']['control_comparison']
        self.assertEqual(compared['extra_ticks'], 28)
        self.assertEqual(compared['extra_distance'], 3.)
        self.assertEqual(compared['control_ids'], ['control'])


if __name__ == '__main__':
    unittest.main()
