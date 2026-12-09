"""Exploration diagnostic entrypoints use the current public search interface."""
import argparse
from contextlib import ExitStack
import importlib
import json
from pathlib import Path
from types import SimpleNamespace
import tempfile
import unittest
from unittest.mock import patch


class ExplorationScriptInterfaceTests(unittest.TestCase):
    def test_d154_configuration_overrides_apply_without_a_retired_gate_switch(self):
        from scripts import d154_round_report as report
        from scripts import exploration_gauge as gauge
        from mc2p.motion_nav import navigation_checkpoints
        self.assertEqual(report.config_overrides('off'), [])
        self.assertEqual(report.config_overrides('S8'), [
            'mc2p.motion_nav.navigation_checkpoints.CHECKPOINT_SPACING_BLOCKS=8'])
        for config in ('off', 'S8', 'S12+full-view-air'):
            with self.subTest(config=config), ExitStack() as stack:
                for value in report.config_overrides(config):gauge._override(stack, value)
        self.assertEqual(navigation_checkpoints.CHECKPOINT_SPACING_BLOCKS, 8)

    def test_air_timing_preserves_the_sensor_comparison_and_uses_only_valid_overrides(self):
        from scripts import t210_air_timing as subject
        from scripts import exploration_gauge as gauge
        from mc2p.contracts import observation_v3
        calls = []
        def run_case(group, scene, *, overrides):
            with ExitStack() as stack:
                for value in overrides:gauge._override(stack, value)
                calls.append((group, scene, tuple(overrides), observation_v3.SIM_FULL_VIEW_AIR))
            return {'scene': scene}
        with patch.object(subject.gauge, 'run_case', side_effect=run_case):
            for enabled in (False, True):
                output, observations = subject.capture('corner', enabled)
                self.assertEqual(output['result'], {'scene': 'corner'})
                self.assertEqual(observations, [])
        self.assertEqual(calls, [(1, 'corner', ('mc2p.contracts.observation_v3.SIM_FULL_VIEW_AIR=false',), False),
                                 (1, 'corner', ('mc2p.contracts.observation_v3.SIM_FULL_VIEW_AIR=true',), True)])

    def test_fabric_help_examples_name_a_live_override(self):
        from scripts import exploration_fabric_cli as subject
        parser = argparse.ArgumentParser()
        subject.add_exploration_arguments(parser)
        help_text = next(action.help for action in parser._actions if action.dest == 'explore_set')
        self.assertNotIn('EXPLORATION_GATES_ENABLED', help_text)
        self.assertIn('CHECKPOINT_SPACING_BLOCKS=8', help_text)

    def test_push_fixture_reports_worker_diagnostics_without_a_reach_budget(self):
        subject = importlib.import_module('scripts.exploration_push_gauge')
        config = subject.cases()[0]
        from mc2p.motion_nav.exploration_search import SearchIdentity
        diagnostics = {'submitted': 2, 'adopted': 1, 'rejected': 0,
                       'requests': [{'identity': SearchIdentity('script-test', ('goal',))}]}
        result = SimpleNamespace(result='arrived', reason='arrived', arrival_tick=1,
            total_ticks=1, final_position=(1., 64., 1.), first_movement_tick=1,
            driver_arrival_tick=1, distance=.1, submissions=[], same_task_continuations=0,
            trace=[], search_diagnostics=diagnostics)
        with tempfile.TemporaryDirectory() as folder, patch.object(subject, 'run_exploration', return_value=result) as run:
            summary = subject.run_case(config, Path(folder))
            persisted = json.loads((Path(folder)/'cases'/(config['id']+'.json')).read_text('utf-8'))
            self.assertEqual(persisted['search_diagnostics']['requests'][0]['identity']['world_session'], 'script-test')
        self.assertEqual(summary['search_diagnostics'], diagnostics)
        self.assertNotIn('query_budget_units', summary)
        self.assertEqual(summary['classification'], 'arrived')
        self.assertEqual(summary['config'], config)
        self.assertEqual(run.call_args.kwargs['max_ticks'], 2400)
        self.assertIn('trace_sink', run.call_args.kwargs)
        self.assertEqual([sum(c['suite'] == name for c in subject.cases()) for name in ('A', 'B', 'control')], [288, 20, 32])


if __name__ == '__main__':
    unittest.main()
