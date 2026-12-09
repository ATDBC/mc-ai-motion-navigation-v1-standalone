"""D143 resource fixture and offline evidence; fake observations, no Fabric."""
from contextlib import redirect_stderr
import io
import json
import os
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from scripts import d138_continuity_fabric_runtime as probe
from scripts import d143_resource_window_report as report
from scripts import run_action_continuity_fabric as launcher
from tests.motion_nav import test_d138_fabric_runner as existing

TEMP = Path.cwd() / '.tmp/codex-T100'


def body(tick, food=18, saturation=0., hunger=False):
    return SimpleNamespace(movement_tick_id=tick, food_points=food, saturation_points=saturation,
        status_effects=(SimpleNamespace(effect_id='minecraft:hunger', amplifier=99),) if hunger else ())


class ResourceOptionsTests(unittest.TestCase):
    def test_defaults_target_endpoints_and_course_selection(self):
        for target in (None, 8, 19):
            with self.subTest(target=target), patch.dict(os.environ, {}, clear=True), \
                    patch.object(launcher, 'launcher_main', return_value=0) as run:
                args = ['--d138', '--d143-resource', '--d138-course', 'flat', '--timeout-seconds', '600']
                if target is not None:
                    args += ['--d143-resource-food', str(target)]
                self.assertEqual(launcher.main(args), 0)
                self.assertEqual(probe.resource_configuration(), (True, target or 18))
                self.assertEqual(json.loads(os.environ['MC2P_D138_COURSES']), ['flat'])
                run.assert_called_once_with(['--r25-planning-information-probe', '--timeout-seconds', '600'])
                launcher.main(['--d138'])
                self.assertNotIn('MC2P_D143_RESOURCE', os.environ)
                self.assertNotIn('MC2P_D143_RESOURCE_FOOD', os.environ)
                self.assertEqual(probe.resource_configuration(), (False, 18))

    def test_invalid_options_do_not_launch(self):
        cases = [['--d143-resource'], ['--d138', '--d143-resource-food', '18'],
                 ['--d138', '--d143-resource', '--d142-push', 'flat:0:damage:back']]
        cases += [['--d138', '--d143-resource', '--d143-resource-food', value]
                  for value in ('7', '20', 'no', '18.5')]
        for args in cases:
            with self.subTest(args=args), patch.object(launcher, 'launcher_main') as run, \
                    redirect_stderr(io.StringIO()):
                with self.assertRaises(SystemExit) as error:
                    launcher.main(args)
                self.assertEqual(error.exception.code, 2)
                run.assert_not_called()

    def test_conflicting_runtime_environment_fails_before_worker_creation(self):
        with patch.dict(os.environ, {'MC2P_D143_RESOURCE': '1',
                'MC2P_D142_PUSHES': '["flat:0:damage:back"]'}, clear=True):
            with self.assertRaisesRegex(ValueError, 'cannot combine'):
                probe.resource_configuration()


class ResourceDrainTests(unittest.TestCase):
    def run_sequence(self, observations, *, target=18, max_ticks=600):
        current = body(0, food=20, saturation=20.)
        batches = []
        iterator = iter(observations)

        def observe():
            nonlocal current
            current = next(iterator)

        result = probe.drain_resources(lambda: current, observe, batches.append,
                                       target, max_ticks=max_ticks)
        return result, batches

    def test_commands_replace_only_environment_and_preserve_legacy_sequence(self):
        known = dict(commands=('fill a', 'fill b'))
        legacy = ('forceload add -16 -16 16 16', 'fill a', 'fill b', 'difficulty peaceful',
                  'gamerule naturalRegeneration false', 'gamemode survival MC2PProbe',
                  'effect give MC2PProbe minecraft:instant_health 1 8 true', 'effect clear MC2PProbe')
        self.assertEqual(probe.course_fixture_commands(known), legacy)
        self.assertEqual(probe.course_fixture_commands(known, resource=True), legacy[:3] + (
            'difficulty normal', 'gamerule doMobSpawning false', 'time set day',
            'gamerule doDaylightCycle false', 'gamerule doWeatherCycle false', 'weather clear') + legacy[4:])

    def test_reaches_target_clears_hunger_then_waits_five_full_stable_ticks(self):
        observations = [body(1, saturation=1., hunger=True), body(2, food=19, hunger=True),
                        body(3, hunger=True), body(4, hunger=True), body(5)]
        observations += [body(t) for t in range(6, 11)]
        result, batches = self.run_sequence(observations)
        self.assertEqual(batches, [('effect give MC2PProbe minecraft:hunger 30 99 true',),
                                  ('effect clear MC2PProbe minecraft:hunger',)])
        self.assertEqual(result, dict(ticks=10, timed_out=False, clear_movement_tick=3,
                                     food_points=18, saturation_points=0.))

    def test_resource_change_and_hunger_reappearance_reset_stability(self):
        observations = [body(1, hunger=True), body(2), body(3), body(4, food=17),
                        body(5, food=17, hunger=True), body(6, food=17)]
        observations += [body(t, food=17) for t in range(7, 12)]
        result, _ = self.run_sequence(observations)
        self.assertEqual(result['ticks'], 11)
        self.assertFalse(result['timed_out'])

    def test_never_reaches_target_times_out_and_clears_effect(self):
        result, batches = self.run_sequence([body(t, food=19, hunger=True) for t in range(1, 601)])
        self.assertTrue(result['timed_out'])
        self.assertEqual(result['ticks'], 600)
        self.assertIsNone(result['clear_movement_tick'])
        self.assertEqual(batches[-1], probe.resource_drain_commands(clear=True))

    def test_hunger_never_disappears_cannot_start_navigation(self):
        result, _ = self.run_sequence([body(t, hunger=True) for t in range(1, 601)])
        self.assertTrue(result['timed_out'])
        self.assertEqual(result['clear_movement_tick'], 1)
        self.assertEqual(result['ticks'], 600)

    def test_tick_gaps_and_repeated_ticks_cannot_count_as_five_consecutive_ticks(self):
        for ticks in ([1, 3, 5, 7, 9, 11, 13], [1] * 7):
            with self.subTest(ticks=ticks):
                result, _ = self.run_sequence([body(t) for t in ticks], max_ticks=7)
                self.assertTrue(result['timed_out'])

    def test_exact_600_tick_boundary_can_succeed(self):
        observations = [body(t, food=19, hunger=True) for t in range(1, 594)]
        observations += [body(594, hunger=True)] + [body(t) for t in range(595, 601)]
        result, _ = self.run_sequence(observations)
        self.assertFalse(result['timed_out'])
        self.assertEqual(result['ticks'], 600)


class ResourceRuntimeTests(unittest.TestCase):
    def setUp(self):
        TEMP.mkdir(parents=True, exist_ok=True)

    def test_drain_is_after_seed_before_session_and_fields_are_persisted(self):
        events = []

        def drain(read, observe, writer, target):
            self.assertEqual(events[-1][0], 'seed')
            self.assertEqual(target, 18)
            writer(probe.resource_drain_commands())
            observe()
            value = read()
            value.food_points, value.saturation_points = 18, 0.
            value.status_effects = (SimpleNamespace(effect_id='minecraft:resistance',
                                                    amplifier=4, duration_ticks=12000),)
            writer(probe.resource_drain_commands(clear=True))
            events.append(('drain_done', value.movement_tick_id))
            return dict(ticks=1, timed_out=False, food_points=18, saturation_points=0.)

        with patch.dict(os.environ, {'MC2P_D143_RESOURCE': '1'}, clear=True), \
                patch.object(probe, 'drain_resources', side_effect=drain), \
                tempfile.TemporaryDirectory(dir=TEMP) as directory:
            (summary, _, _), _, commands, _ = existing.D138RunnerLifecycleTests().run_fake(
                directory, events=events, succeed=True)
            frames = [json.loads(s) for s in (Path(directory) / 'd138-continuity-frames.jsonl')
                      .read_text(encoding='utf-8').splitlines()]
        self.assertTrue(summary['passed'])
        self.assertTrue(summary['d143_resource'])
        self.assertNotIn('difficulty peaceful', commands)
        self.assertEqual(commands.count('difficulty normal'), 2)
        names = [e[0] for e in events]
        for i, name in enumerate(names):
            if name == 'drain_done':
                self.assertEqual(names[i + 1], 'session_init')
        self.assertTrue(all(r['food_points'] == 18 and r['saturation_points'] == 0.
                            and r['status_effects'] == [dict(effect_id='minecraft:resistance', amplifier=4)]
                            for r in frames))
        self.assertTrue(all(t['resource_drain']['timed_out'] is False for t in summary['trials']))

    def test_drain_timeout_records_error_continues_next_course_and_never_starts_driver(self):
        result = dict(ticks=600, timed_out=True, food_points=19, saturation_points=0.)
        with patch.dict(os.environ, {'MC2P_D143_RESOURCE': '1'}, clear=True), \
                patch.object(probe, 'drain_resources', return_value=result) as drain, \
                tempfile.TemporaryDirectory(dir=TEMP) as directory:
            (summary, _, _), sessions, _, _ = existing.D138RunnerLifecycleTests().run_fake(directory)
        self.assertEqual(drain.call_count, 2)
        self.assertEqual(sessions, [])
        self.assertEqual([t['outcome'] for t in summary['trials']], ['error', 'error'])
        self.assertTrue(all(t['reason'] == 'resource_drain_timeout' for t in summary['trials']))
        self.assertTrue(all(t['source_released'] for t in summary['trials']))


def frame(tick, food=18, *, phase='navigation', grounded=True, action=None, **values):
    return dict(trial='test', movement_tick=tick, phase=phase, food_points=food,
        saturation_points=0., status_effects=[], on_ground=grounded,
        action_kind='JumpGapSegment', winning_activity=action or dict(route_id='route', action_index=1),
        input_samples=[], motion_solve_timing=[], **values)


def window_frames():
    identity = dict(scope=dict(world_session_id='world', task_id='test', generation=1),
                    owner_instance_id='owner', work_kind='motion_solve', subject_id='route/action-1', revision=1)
    key = repr(report.AsyncWorkIdentity(report.AsyncComputationScope(**identity['scope']),
        'owner', report.AsyncWorkKind.MOTION_SOLVE, 'route/action-1', 1).key)
    rows = [frame(t, 18 if t <= 10 else 17 if t <= 14 else 16,
                  phase='initial' if t == 8 else 'navigation', grounded=t < 13) for t in range(8, 16)]
    rows[2]['motion_solve_diagnostics'] = [dict(events=[dict(identity=identity)])]
    rows[2]['motion_solve_timing'] = [dict(event='worker_submit', identity=key,
        job_anchor_movement_tick=10, worker_submit_tick=11)]
    rows[4]['motion_solve_timing'] = [dict(event='coordinator_processed_result', identity=key,
        movement_tick=12, disposition='applied', reason='ready')]
    rows[5]['input_samples'] = [dict(movement_tick_id=13, jump=True)]
    return rows, key


class ResourceWindowReportTests(unittest.TestCase):
    def test_change_inside_and_outside_real_takeoff_window(self):
        rows, key = window_frames()
        trial = report.analyze_trial(dict(id='test', passed=True, movement_ticks=7, damage=0), rows)
        self.assertEqual([c['in_solve_window'] for c in trial['resource_changes']], [True, False])
        self.assertEqual(trial['resource_changes'][0]['action']['action_index'], 1)
        self.assertEqual(trial['solve_windows'][0]['basis_tick'], 10)  # Not submit tick 11.
        self.assertEqual(trial['solve_windows'][0]['takeoff_tick'], 13)
        self.assertEqual(trial['solve_windows'][0]['identity'], key)

    def test_window_boundaries_and_ambiguous_observation_gaps(self):
        window = dict(basis_tick=10, takeoff_tick=13)
        for lo, hi, expected in ((9, 10, False), (10, 11, True), (12, 13, True),
                                 (13, 14, False), (9, 11, None), (12, 14, None)):
            with self.subTest(lo=lo, hi=hi):
                self.assertIs(report.window_membership(
                    dict(previous_movement_tick=lo, movement_tick=hi), window), expected)

    def test_rejected_request_never_becomes_takeoff_window_and_uses_event_tick(self):
        rows, key = window_frames()
        rows[4]['motion_solve_timing'][0].update(disposition='revalidation_required', reason='entry_state_changed')
        rows[4]['reason'] = 'motion_retry_exhausted:entry_state_changed'
        result = report.analyze_trial(dict(id='test'), rows)
        self.assertEqual(result['solve_windows'], [])
        self.assertEqual(len(result['entry_rejections']), 1)
        self.assertEqual(result['entry_rejections'][0]['movement_tick'], 12)

    def test_missing_basis_or_actual_departure_stays_unknown(self):
        for field in ('job_anchor_movement_tick', 'departure'):
            rows, _ = window_frames()
            if field == 'departure':
                for row in rows:
                    row['on_ground'] = True
            else:
                rows[2]['motion_solve_timing'][0].pop(field)
            result = report.analyze_trial(dict(id='test'), rows)
            self.assertTrue(result['solve_windows'][0]['missing'])
            self.assertIsNone(result['resource_changes'][0]['in_solve_window'])

    def test_observation_gap_does_not_invent_takeoff_tick_from_jump_input(self):
        rows, _ = window_frames()
        rows.pop(4)  # No observed grounded body immediately before tick 13.
        rows[4]['motion_solve_timing'] = [dict(event='coordinator_processed_result',
            identity=rows[2]['motion_solve_timing'][0]['identity'], movement_tick=12,
            disposition='applied', reason='ready')]
        result = report.analyze_trial(dict(id='test'), rows)
        self.assertIsNone(result['solve_windows'][0]['takeoff_tick'])
        self.assertEqual(result['solve_windows'][0]['departure']['applied_jump_ticks'], [13])

    def test_other_entry_comparison_reasons_and_legacy_frame_reason_are_explicit(self):
        rows, _ = window_frames()
        rows[4]['motion_solve_timing'][0].update(disposition='rejected', reason='state_identity_changed')
        rows[7]['reason'] = 'motion_retry_exhausted:entry_state_changed'
        result = report.analyze_trial(dict(id='test'), rows)
        self.assertEqual([r['movement_tick'] for r in result['entry_rejections']], [12, None])
        self.assertEqual(result['entry_rejections'][1]['observed_tick'], 15)

    def test_cleanup_is_excluded_and_saturation_changes_are_recorded(self):
        rows = [frame(1, phase='initial'), frame(2), frame(3, phase='cleanup', food=15)]
        rows[1]['saturation_points'] = 1.
        changes = probe.resource_changes(rows)
        self.assertEqual(len(changes), 1)
        self.assertEqual(changes[0]['after']['saturation_points'], 1.)

    def test_old_run_in_client_subdirectory_reports_missing_fields(self):
        TEMP.mkdir(parents=True, exist_ok=True)
        with tempfile.TemporaryDirectory(dir=TEMP) as directory:
            root = Path(directory)
            client = root / 'client-0'
            client.mkdir()
            (client / 'd138-continuity-summary.json').write_text(json.dumps(dict(
                trials=[dict(id='old', passed=True)])), encoding='utf-8', newline='\n')
            (client / 'd138-continuity-frames.jsonl').write_text(json.dumps(dict(
                trial='old', movement_tick=1, phase='initial')) + '\n', encoding='utf-8', newline='\n')
            report.main([str(root), '--output-dir', str(root / 'output')])
            result = json.loads((root / 'output/d143-resource-window-report.json').read_text(encoding='utf-8'))
            self.assertIn('food_points', result['runs'][0]['trials'][0]['missing'])
            self.assertIn('缺失', (root / 'output/d143-resource-window-report.md').read_text(encoding='utf-8'))


if __name__ == '__main__':
    unittest.main()
