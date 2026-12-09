"""Explore CLI checks never launch a game or a subprocess."""
from contextlib import redirect_stderr
import ast
import inspect
import io
from io import StringIO
import json
import os
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from scripts import run_action_continuity_fabric as entry
from scripts import probe_fabric_deployment_observation as deployment


class ExplorationFabricEntryTests(unittest.TestCase):
    def reject(self, args):
        with patch.dict(os.environ, {}, clear=True), \
                patch.object(entry, 'launcher_main') as launch, \
                redirect_stderr(StringIO()), self.assertRaises(SystemExit) as error:
            entry.main(args)
        self.assertEqual(error.exception.code, 2)
        launch.assert_not_called()

    def test_requires_explicit_scene_and_valid_names(self):
        self.reject(['--explore'])
        self.reject(['--explore', '--explore-scene', 'typo'])
        self.reject(['--explore-scene', 'corner'])
        self.reject(['--explore-timeout-seconds', '120'])

    def test_scene_limit_counts_runs_including_duplicates(self):
        self.reject(['--explore'] + ['--explore-scene', 'corner'] * 6)

    def test_other_families_are_mutually_exclusive(self):
        for flag in ('--d138', '--start-delivery', '--flat-drop-view',
                     '--d143-resource', '--c1-moving-melee-probe',
                     '--r25-planning-information-probe', '--continuous-height-full-matrix'):
            with self.subTest(flag=flag):
                self.reject(['--explore', '--explore-scene', 'corner', flag])
        self.reject(['--explore', '--explore-scene', 'corner', '--direction', '0'])

    def test_invalid_scene_time_limits_are_rejected(self):
        for value in ('0', '-1', 'nan', 'inf', '601'):
            with self.subTest(value=value):
                self.reject(['--explore', '--explore-scene', 'corner',
                             '--explore-timeout-seconds', value])

    def test_forwards_launcher_configuration_and_sets_explore_environment(self):
        with patch.dict(os.environ, {'MC2P_D138_CONTINUITY_PROBE': '1'}, clear=True), \
                patch.object(entry, 'launcher_main', return_value=17) as launch:
            result = entry.main(['--explore', '--explore-scene', 'corner',
                                 '--explore-scene', 'maze_06', '--timeout-seconds', '600',
                                 '--explore-timeout-seconds', '90'])
            self.assertEqual(result, 17)
            self.assertEqual(os.environ['MC2P_EXPLORATION_PROBE'], '1')
            self.assertEqual(json.loads(os.environ['MC2P_EXPLORATION_SCENES']),
                             ['corner', 'maze_06'])
            self.assertEqual(float(os.environ['MC2P_EXPLORATION_TIMEOUT_SECONDS']), 90.)
            self.assertNotIn('MC2P_D138_CONTINUITY_PROBE', os.environ)
            launch.assert_called_once_with(['--r25-planning-information-probe',
                                             '--timeout-seconds', '600'])

    def test_default_scene_timeout_and_five_runs_are_accepted(self):
        with patch.dict(os.environ, {}, clear=True), \
                patch.object(entry, 'launcher_main', return_value=0):
            self.assertEqual(entry.main(['--explore'] +
                                       ['--explore-scene', 'corner'] * 5), 0)
            self.assertEqual(float(os.environ['MC2P_EXPLORATION_TIMEOUT_SECONDS']), 120.)

    def test_drop_scenes_are_available_for_a_paired_run(self):
        scenes = ['a1', 'a2', 'a3', 'c']
        with patch.dict(os.environ, {}, clear=True), \
                patch.object(entry, 'launcher_main', return_value=0):
            self.assertEqual(entry.main(['--explore', *(
                arg for scene in scenes for arg in ('--explore-scene', scene))]), 0)
            self.assertEqual(json.loads(os.environ['MC2P_EXPLORATION_SCENES']), scenes)

    def test_stall_arguments_reach_probe_configuration(self):
        from scripts.exploration_fabric_runtime import stall_configuration
        observed = []
        def launch(options):
            observed.append(stall_configuration())
            self.assertEqual(options, ['--r25-planning-information-probe',
                                       '--timeout-seconds', '600'])
            return 0
        with patch.dict(os.environ, {}, clear=True), patch.object(entry, 'launcher_main', side_effect=launch):
            entry.main(['--explore', '--explore-scene', 'long-wall',
                        '--explore-inject-stall-ms', '400',
                        '--explore-inject-stall-period-s', '10',
                        '--explore-inject-stall-delay-s', '3', '--timeout-seconds', '600'])
        self.assertEqual(observed, [dict(duration_ms=400., period_s=10., delay_s=3.)])

    def test_stall_options_require_exploration_and_valid_finite_values(self):
        self.reject(['--explore-inject-stall-ms', '400'])
        for flag, value in (('--explore-inject-stall-ms', '-1'),
                            ('--explore-inject-stall-ms', '10000'),
                            ('--explore-inject-stall-ms', 'nan'),
                            ('--explore-inject-stall-period-s', '0'),
                            ('--explore-inject-stall-delay-s', '-1'),
                            ('--explore-inject-stall-delay-s', 'inf')):
            with self.subTest(flag=flag, value=value):
                self.reject(['--explore', '--explore-scene', 'long-wall', flag, value])

    def test_non_explore_invocation_removes_stale_explore_environment(self):
        with patch.dict(os.environ, {'MC2P_EXPLORATION_PROBE': '1',
                                    'MC2P_EXPLORATION_SCENES': '["corner"]',
                                    'MC2P_EXPLORATION_TIMEOUT_SECONDS': '120'}, clear=True), \
                patch.object(entry, 'launcher_main', return_value=0):
            entry.main(['--d138'])
            self.assertFalse(any(key.startswith('MC2P_EXPLORATION_') for key in os.environ))

    def test_launcher_exploration_keeps_real_vision_and_action_v3(self):
        # Execute the launcher's backend construction in isolation. Creating a
        # backend is patched so no socket, process or game can be opened.
        nodes = ast.walk(ast.parse(inspect.getsource(deployment.run_worker)))
        call, = [node for node in nodes if isinstance(node, ast.Call)
                 and isinstance(node.func, ast.Name)
                 and node.func.id == 'create_deployment_backend']
        environment = dict(os=os, r25_planning_information_probe=True,
                           c1_moving_melee_probe=False,
                           c1_melee_jump_probe=False, c1_external_motion_probe=False, t263_probe=False,
                           b12b_partial_combat_probe=False, transport='transport',
                           identity='identity', token='a' * 64, server_port=25597,
                           create_deployment_backend=deployment.create_deployment_backend)
        with patch.dict(os.environ, {'MC2P_EXPLORATION_PROBE': '1'}, clear=True), \
                patch.object(deployment, 'FabricBehaviorBackendV1') as backend:
            eval(compile(ast.Expression(call), deployment.__file__, 'eval'), environment)
        self.assertEqual(backend.call_args.kwargs['requested_action_schema'],
                         'mc2p.client_action.v3')
        self.assertEqual(backend.call_args.kwargs['observation_schema_version'],
                         deployment.OBSERVATION_V3)

    def test_launcher_dispatches_exploration_with_real_fixture_writer(self):
        nodes = ast.walk(ast.parse(inspect.getsource(deployment.run_worker)))
        branch, = [node for node in nodes if isinstance(node, ast.If)
                   and isinstance(node.test, ast.Name)
                   and node.test.id == 'r25_planning_information_probe']
        console = io.BytesIO()

        def run(*args, **kwargs):
            kwargs['fixture_writer'](['say fixture-ready'])
            return 'stages', 'rows', 'checks'

        runner = Mock(side_effect=run)
        environment = dict(os=os, server=SimpleNamespace(stdin=console),
                           append_jsonl=Mock(), directory=Path('unused/client-0'),
                           runtime='runtime', backend='backend', episode='episode',
                           deadline=12345, time_diagnostics=False, runtime_probe=None)
        module = SimpleNamespace(run_exploration_fabric_runtime=runner)
        with patch.dict(os.environ, {'MC2P_EXPLORATION_PROBE': '1'}, clear=True), \
                patch.dict(sys.modules, {'scripts.exploration_fabric_runtime': module}):
            exec(compile(ast.Module(body=branch.body, type_ignores=[]),
                         deployment.__file__, 'exec'), environment)
        self.assertEqual(console.getvalue(), b'say fixture-ready\n')
        self.assertEqual(environment['stages'], 'stages')
        self.assertEqual(environment['episode_checks'], 'checks')
        runner.assert_called_once()


if __name__ == '__main__':
    unittest.main()
