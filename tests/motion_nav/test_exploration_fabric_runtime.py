"""Fixture and measurement checks without starting Minecraft."""
from dataclasses import replace
import gc
import gzip
import json
from pathlib import Path
import tempfile
import time
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from mc2p.contracts.reset import ResetRequestV0
from mc2p.runtime.player_runtime_v1 import PlayerRuntimeV1
from scripts import exploration_fabric_runtime as subject
from tests.sim.backend import Scene
from tests.sim.explore_runner import complete_truth_halo
from tests.sim.native_vision import NativeVisionBackend
from tests.sim.runner import InlinePlannerWorker, LatencyMotionWorker
from tests.test_player_runtime import _RecordingTrace
from tools.navigation_replay import exploration_fabric


class ReplayCheckpointChecks(unittest.TestCase):
    def test_navigation_checkpoints_count_placements_and_show_deviations(self):
        trial = dict(scene='yard-64', offset=[0, 0, 0], exploration_start_movement_tick=10,
                     start_pose=dict(position=[.5, 64., .5], observation_sequence=1,
                                     yaw_degrees=0.), arrival_tick=11, outcome='arrived',
                     distance=.25, start=[.5, 64., .5], goal=[.5, 64., .75])
        start = dict(movement_tick=10, observation_sequence=1, position=trial['start'],
                     yaw_radians=0., navigation_checkpoint_id=7,
                     gate_events_new=[dict(gate_id=7, type='放下', point=[.5, 64., 1.5],
                                           direction=[0., 1.], half_width=[.5, .5])])
        finish = dict(start, movement_tick=11, observation_sequence=2, position=trial['goal'],
                      navigation_checkpoint_id=None,
                      gate_events_new=[dict(gate_id=7, type='偏离')])
        with tempfile.TemporaryDirectory() as directory:
            frames = Path(directory) / 'frames.json.gz'
            with gzip.open(frames, 'wt', encoding='utf-8', newline='\n') as stream:
                for row in (start, finish):
                    stream.write(json.dumps(row) + '\n')
            with patch.object(exploration_fabric, 'replay_knowledge'):
                scene = exploration_fabric.replay_scene(trial, None, frames)
        self.assertEqual(scene['stats']['checkpoints'], 1)
        self.assertEqual(scene['stats']['accidents'], 1)
        first, last = scene['frames']
        self.assertEqual(first['handed'], 7)
        self.assertIsNone(last['handed'])
        self.assertEqual(last['ev'][0]['kind'], 'accident')
        self.assertEqual(scene['checkpoint_snapshots'][last['cps']][0]['s'], 'superseded')


class HandoffDiagnosticChecks(unittest.TestCase):
    def diagnostic(self, *, offered=False, branch='input_responsibility_in_flight', sequence=7):
        return dict(offered=offered, branch=branch,
            blocking_records=(dict(control_sequence=sequence),))

    def ledger(self, records):
        calls = []
        def record(sequence):
            calls.append(sequence)
            return records.get(sequence)
        def forbidden():
            self.fail('probe diagnostics must not snapshot the ledger')
        return SimpleNamespace(record=record, snapshot=forbidden), calls

    def test_fresh_rejected_two_tick_blocker_uses_only_point_lookup(self):
        ledger, calls = self.ledger({7: SimpleNamespace(action=SimpleNamespace(valid_for_ticks=2))})
        self.assertTrue(subject.handoff_delayed_by_inflight_input(None, self.diagnostic(), ledger))
        self.assertEqual(calls, [7])

    def test_stale_or_absent_diagnostic_does_not_count_another_frame(self):
        ledger, calls = self.ledger({})
        cached = self.diagnostic()
        for before, after in ((cached, cached), (None, None), (cached, None)):
            self.assertFalse(subject.handoff_delayed_by_inflight_input(before, after, ledger))
        self.assertEqual(calls, [])

    def test_accepted_ground_lease_and_other_gate_rejections_do_not_count(self):
        ledger, calls = self.ledger({7: SimpleNamespace(action=SimpleNamespace(valid_for_ticks=2))})
        for offered, branch in ((True, 'sampled_ground_lease'), (True, 'accepted_gates'),
                (True, 'input_responsibility_in_flight'),
                (False, 'incumbent_requires_safe_handoff'), (False, 'missing_anchor')):
            with self.subTest(offered=offered, branch=branch):
                self.assertFalse(subject.handoff_delayed_by_inflight_input(None,
                    self.diagnostic(offered=offered, branch=branch), ledger))
        self.assertEqual(calls, [])

    def test_other_lease_missing_record_and_missing_ledger_do_not_count(self):
        for ticks in (1, 3, None):
            ledger, calls = self.ledger({} if ticks is None else
                {7: SimpleNamespace(action=SimpleNamespace(valid_for_ticks=ticks))})
            self.assertFalse(subject.handoff_delayed_by_inflight_input(None, self.diagnostic(), ledger))
            self.assertEqual(calls, [7])
        self.assertFalse(subject.handoff_delayed_by_inflight_input(None, self.diagnostic(), None))

    def test_each_new_rejected_offer_counts_even_with_equal_cached_content(self):
        ledger, calls = self.ledger({7: SimpleNamespace(action=SimpleNamespace(valid_for_ticks=2))})
        before, after = self.diagnostic(), self.diagnostic()
        self.assertTrue(subject.handoff_delayed_by_inflight_input(before, after, ledger))
        self.assertTrue(subject.handoff_delayed_by_inflight_input(after, self.diagnostic(), ledger))
        self.assertEqual(calls, [7, 7])


class GCTelemetryChecks(unittest.TestCase):
    def test_callback_buffers_timestamps_and_collection_phase_until_written(self):
        recorder = subject.ExplorationGCTelemetry()
        with patch.object(subject.time, 'perf_counter_ns', side_effect=(101, 109, 200, 211)):
            recorder.callback('start', dict(generation=0))
            recorder.callback('stop', dict(generation=0, collected=3))
            recorder.phase = 'control_frame'
            recorder.callback('start', dict(generation=2))
            recorder.callback('stop', dict(generation=2, collected=7))
        self.assertEqual(len(recorder.events), 4)
        with tempfile.TemporaryDirectory() as directory:
            path = recorder.write(directory)
            rows = [json.loads(line) for line in path.read_text(encoding='utf8').splitlines()]
        self.assertEqual(rows, [
            dict(generation=0, started_at_perf_counter_ns=101, completed_at_perf_counter_ns=109,
                 collected=3, start_phase='outside_control_frame', end_phase='outside_control_frame'),
            dict(generation=2, started_at_perf_counter_ns=200, completed_at_perf_counter_ns=211,
                 collected=7, start_phase='control_frame', end_phase='control_frame')])

    def test_probe_failure_removes_callback_and_writes_buffer_without_changing_gc(self):
        callbacks, thresholds, enabled = list(gc.callbacks), gc.get_threshold(), gc.isenabled()
        def fail(*args, gc_telemetry, **kwargs):
            self.assertIn(gc_telemetry.callback, gc.callbacks)
            gc_telemetry.callback('start', dict(generation=1))
            gc_telemetry.callback('stop', dict(generation=1, collected=9))
            raise ValueError('probe failure')
        with tempfile.TemporaryDirectory() as directory, \
                patch.object(subject, '_run_exploration_fabric_runtime', side_effect=fail):
            with self.assertRaisesRegex(ValueError, 'probe failure'):
                subject.run_exploration_fabric_runtime(None, None, 'episode', directory)
            rows = [json.loads(line) for line in
                    (Path(directory)/'exploration-gc-telemetry.jsonl').read_text(encoding='utf8').splitlines()]
        self.assertEqual(rows[-1]['collected'], 9)
        self.assertEqual(gc.callbacks, callbacks)
        self.assertEqual(gc.get_threshold(), thresholds)
        self.assertEqual(gc.isenabled(), enabled)


class FixtureChecks(unittest.TestCase):
    def test_drop_fixtures_build_with_the_simulation_pose_and_heading(self):
        from tests.sim.drop_scenes import DROP_SCENE_NAMES, drop_scenario

        for name in DROP_SCENE_NAMES:
            with self.subTest(name=name):
                case = drop_scenario(name)
                fixture = subject.build_fixture(name, offset=(0, 0, 0))
                self.assertEqual(subject.simulation_scene(name), (case.scene, case.start, case.goal))
                self.assertEqual((fixture.start, fixture.goal, fixture.yaw_degrees),
                                 (case.start, case.goal, case.yaw_degrees))
                self.assertIn('tests/sim/drop_scenes.py', subject._source_hashes())

    def test_long_wall_keeps_its_only_opening_at_the_far_from_goal_end(self):
        fixture = subject.build_fixture('long-wall', offset=(0, 0, 0))
        source, _, _ = subject.simulation_scene('long-wall')
        for point, material in source.with_floor().solids.items():
            self.assertEqual(fixture.scene.solids[point], material)
        for y in range(64, 67):
            self.assertNotIn((32, y, 5), fixture.scene.solids)
            for z in range(6, fixture.bounds[2][1] + 1):
                self.assertEqual(fixture.scene.solids.get((32, y, z)), 'minecraft:stone')

    def test_console_verification_uses_durable_fixture_only_replies(self):
        fixture = replace(subject.build_fixture('corner'), samples=(((4096, 159, 4096), 'minecraft:stone'),))
        with tempfile.TemporaryDirectory() as directory:
            log = Path(directory)/'server-console.log'
            commands = []
            def writer(batch):
                commands.extend(batch)
            def observe():
                token = commands[-1].split()[1].split(':')[0]
                # Console output remains available even if sampled much later.
                with log.open('a', encoding='utf8', newline='\n') as stream:
                    stream.write(f'[Server thread/INFO]: [Server] {token}:ok:0\n')
                    stream.write(f'[Server thread/INFO]: [Server] {token}:done\n')
            result = subject.ConsoleFixtureVerifier(log, writer)(fixture, observe, time.perf_counter_ns()+1_000_000_000)
            self.assertTrue(result['passed'])
            self.assertEqual(result['matched'], 1)
            self.assertTrue(any(c.startswith('execute unless block') for c in commands))
            def bad_writer(batch):
                token = batch[-1].split()[1].split(':')[0]
                with log.open('a', encoding='utf8', newline='\n') as stream:
                    stream.write(f'{token}:bad:0\n{token}:done\n')
            result = subject.ConsoleFixtureVerifier(log, bad_writer)(fixture, lambda: None, time.perf_counter_ns()+1_000_000_000)
            self.assertFalse(result['passed'])
            self.assertEqual(len(result['mismatches']), 1)

    def test_every_layout_block_and_padding_is_built(self):
        for name in subject.SCENE_NAMES:
            with self.subTest(name=name):
                fixture = subject.build_fixture(name)
                original, start, goal = subject.simulation_scene(name)
                for point, material in original.with_floor().solids.items():
                    translated = tuple(point[i]+fixture.offset[i] for i in range(3))
                    self.assertEqual(fixture.scene.solids[translated], material)
                self.assertEqual(fixture.start, tuple(start[i]+fixture.offset[i] for i in range(3)))
                self.assertEqual(fixture.goal, tuple(goal[i]+fixture.offset[i] for i in range(3)))
                # Replay fill commands independently, including clear-before-build.
                cells = {}
                for command in fixture.build_commands:
                    parts = command.split()
                    if parts[0] != 'fill':
                        continue
                    x0, y0, z0, x1, y1, z1 = map(int, parts[1:7])
                    self.assertLessEqual((x1-x0+1)*(y1-y0+1)*(z1-z0+1), 32768)
                    for x in range(x0, x1+1):
                        for y in range(y0, y1+1):
                            for z in range(z0, z1+1):
                                cells[x, y, z] = parts[7]
                for point, material in fixture.scene.solids.items():
                    self.assertEqual(cells.get(point), material, (name, point))
                self.assertTrue(all(cells.get(point, 'minecraft:air') == block
                                    for point, block in fixture.samples))
                self.assertGreaterEqual(fixture.padding, 16)
                self.assertLessEqual(fixture.forceload_chunks, 256)

    def test_known_cell_check_records_global_and_rejects_local_residue(self):
        fixture = subject.build_fixture('corner', offset=(0, 0, 0))
        from mc2p.motion_nav.world_model import WorldKnowledge, WorldSessionId, ObservationStamp
        world = WorldKnowledge(WorldSessionId('fixture-check'))
        self.assertEqual(subject.knowledge_audit(world, fixture)['scene_known_count'], 0)
        stamp = ObservationStamp(world.session, 1, 1, 'fixture', 1)
        world.confirm_air(stamp, ((-1000, 64, -1000),))
        audit = subject.knowledge_audit(world, fixture)
        self.assertEqual(audit['global_known_count'], 1)
        self.assertTrue(audit['empty'])
        world.confirm_air(stamp, (tuple(map(int, fixture.start)),))
        self.assertFalse(subject.knowledge_audit(world, fixture)['empty'])

    def test_metrics_use_displacement_and_keep_reversals(self):
        rows = []
        x = 0.
        for tick, displacement in enumerate([0., .1, .3, .1, .1, .1, 0., 0., .3, .3, -.3, -.3, 0., 0.], 1):
            previous = x
            x += displacement
            rows.append(dict(movement_tick=tick, position=(x, 64, 0),
                             pre_position=(previous, 64, 0), displacement=abs(displacement),
                             tick_delta=1, yaw_radians=-1.5707963267948966,
                             pitch_radians=1., horizontal_collision=False, phase='exploration'))
        metrics = subject.movement_metrics(rows)
        self.assertAlmostEqual(metrics['distance'], 1.9)
        self.assertEqual(metrics['slow_segments']['ticks'], 5)
        self.assertEqual(metrics['direction_reversals'], 1)
        self.assertEqual(metrics['stalls']['ticks'], 2)


class ExplorationSmoke(unittest.TestCase):
    def run_scene(self, directory, *, name='corner', contaminate=False, mismatch=False,
                  timeout=120., pushes=None):
        fixture = subject.build_fixture(name, offset=(0, 0, 0))
        clock = [time.perf_counter_ns()]

        class Backend(NativeVisionBackend):
            def _build_truth(self):
                super()._build_truth()
                complete_truth_halo(self)

        sx, sy, sz = map(int, fixture.staging)
        stage = Scene({(sx+dx, sy-1, sz+dz): 'minecraft:stone'
                       for dx in range(-2, 3) for dz in range(-2, 3)},
                      ((sx-3, sx+3), (sy-3, sy+5), (sz-3, sz+3)))
        backend = Backend(clock, stage, fixture.staging, action_timing_v3=True)
        runtime = PlayerRuntimeV1(backend, _RecordingTrace(), lambda: clock[0])
        self.assertTrue(runtime.reset(ResetRequestV0('reset', backend.episode, 'test', 0,
                                                    clock[0]+600_000_000_000)).succeeded)
        if contaminate:
            world = runtime.snapshot_world_port
            from mc2p.motion_nav.world_model import ObservationStamp
            world.confirm_air(ObservationStamp(world.session, 1, 1, 'sim', 1),
                              (tuple(map(int, fixture.start)),))
        batches, verifications = [], []
        exploration_started = False
        original_start = subject.ExplorationDriver.start

        def start(explorer, now_ns):
            nonlocal exploration_started
            exploration_started = True
            return original_start(explorer, now_ns)

        def writer(commands):
            if exploration_started:
                self.assertIsNotNone(pushes, 'fixture commands after exploration start')
                self.assertTrue(commands[0].startswith('summon minecraft:marker '))
                self.assertEqual(len(commands), 3)
            batches.append((backend.state.position, tuple(commands)))
            rebuilt = False
            for command in commands:
                parts = command.split()
                if parts[0] == 'fill':
                    x0, y0, z0, x1, y1, z1 = map(int, parts[1:7])
                    for x in range(x0, x1+1):
                        for y in range(y0, y1+1):
                            for z in range(z0, z1+1):
                                if parts[7] == 'minecraft:air':
                                    backend.scene.solids.pop((x, y, z), None)
                                else:
                                    backend.scene.solids[x, y, z] = parts[7]
                    rebuilt = True
                elif parts[0] == 'tp':
                    backend.state = backend._initial_state(tuple(map(float, parts[2:5])), float(parts[5]))
            if rebuilt:
                positions = list(backend.scene.solids)
                backend.scene = Scene(backend.scene.solids,
                                      tuple((min(p[i] for p in positions)-2,
                                             max(p[i] for p in positions)+5) for i in range(3)))
                backend._build_truth()

        def verify(active_fixture, observe, deadline):
            self.assertGreaterEqual(abs(backend.state.position[0]-fixture.start[0]), 64)
            bad = [p for p, material in active_fixture.samples
                   if backend.scene.solids.get(p, 'minecraft:air') != material]
            verifications.append(bad)
            return dict(passed=not bad and not mismatch, sample_count=len(active_fixture.samples),
                        mismatches=bad, method='recording_fixture_writer')

        try:
            with patch.object(subject, 'build_fixture', return_value=fixture), \
                    patch('scripts.d122_fabric_timing.seed_runtime_known_fixture_map',
                          side_effect=AssertionError('forbidden map seeding')), \
                    patch('mc2p.motion_nav.runtime_adapter.NavigationObservationAdapter.seed_test_oracle_memory',
                          side_effect=AssertionError('forbidden oracle memory')), \
                    patch.object(subject.ExplorationDriver, 'start', start):
                result = subject.run_exploration_fabric_runtime(
                    runtime, backend, backend.episode, directory, clock[0]+600_000_000_000,
                    writer, scenes=[] if pushes else [name], scene_timeout_seconds=timeout,
                    explore_pushes=pushes,
                    fixture_verifier=verify, planner_factory=InlinePlannerWorker,
                    motion_factory=LatencyMotionWorker, clock_ns=lambda: clock[0])
            return result, batches, verifications
        finally:
            runtime.close()

    def test_corner_full_path_has_summary_trace_and_empty_initial_scene(self):
        original_tick = subject.ExplorationDriver.tick
        def collect_then_tick(*args, **kwargs):
            gc.collect(0)
            return original_tick(*args, **kwargs)
        with tempfile.TemporaryDirectory() as directory:
            with patch.object(subject.ExplorationDriver, 'tick', collect_then_tick):
                (summary, _, checks), batches, verifications = self.run_scene(directory)
            gc_rows = [json.loads(line) for line in
                       (Path(directory)/'exploration-gc-telemetry.jsonl').read_text(encoding='utf8').splitlines()]
            self.assertTrue(any(row['start_phase'] == row['end_phase'] == 'control_frame'
                                for row in gc_rows))
            trial = summary['trials'][0]
            self.assertEqual(trial['outcome'], 'arrived', trial.get('reason'))
            self.assertTrue(trial['knowledge_before']['empty'])
            self.assertTrue(verifications)
            self.assertTrue(trial['released'])
            for submission in trial['submissions']:
                self.assertIn('position', submission)
                self.assertEqual(len(submission['navigation_position']), 3)
                if submission['is_final_goal']:
                    self.assertEqual(tuple(submission['navigation_position']), tuple(trial['goal']))
            self.assertTrue(summary['source_hashes_match'])
            self.assertTrue(any(c['name'] == 'exploration_source_hashes_unchanged' and c['passed'] for c in checks))
            for field in ('arrival_tick', 'elapsed_seconds', 'distance', 'first_movement_tick',
                          'stalls', 'slow_segments', 'direction_reversals', 'sprint_ratio',
                          'head_walk_angle_median_degrees', 'pitch_over_45_ratio',
                          'collision_frames', 'submission_count', 'same_task_continuations',
                          'excluded_count', 'final_position', 'reason', 'timings', 'delivery_latency'):
                self.assertIn(field, trial)
            with gzip.open(Path(directory)/trial['trace_file'], 'rt', encoding='utf8') as stream:
                frames = [json.loads(line) for line in stream]
            self.assertTrue(all(type(frame['handoff_delayed_by_inflight_input']) is bool for frame in frames))
            delayed = sum(frame['handoff_delayed_by_inflight_input'] for frame in frames)
            self.assertEqual(trial['handoff_delayed_by_inflight_input_count'], delayed)
            self.assertEqual(summary['handoff_delayed_by_inflight_input_count'], delayed)
            self.assertIn('route_points', frames[-1])
            self.assertTrue(any(frame['route_points'] for frame in frames))
            self.assertEqual(trial['goal_known_at_start'], [])
            self.assertIn('search_client_ns', frames[-1])
            # With D154 checkpoints on (default since 2026-11-09) the corner is solved by the
            # direct proof and background optimistic search, so the planner worker may stay idle.
            self.assertIn('planner_ms', trial['timings'])
            self.assertGreater(trial['timings']['control_frame_ms']['sample_count'], 0)
            for position, commands in batches:
                if any(c.startswith('fill ') and 'minecraft:stone' in c for c in commands):
                    self.assertGreaterEqual(abs(position[0]-trial['start'][0]), 64)

    def test_wall_foot_scene_accepts_goal_air_seen_at_start(self):
        with tempfile.TemporaryDirectory() as directory, \
                patch('mc2p.contracts.observation_v3.SIM_FULL_VIEW_AIR', True):
            (summary, _, _), _, _ = self.run_scene(directory, name='c')
            trial = summary['trials'][0]
            self.assertTrue(trial['knowledge_after_build']['empty'])
            self.assertIn((0, 63, 4), trial['goal_known_at_start'])
            self.assertEqual(trial['outcome'], 'arrived', trial['reason'])
            self.assertEqual(trial['damage'], 0.)
            with gzip.open(Path(directory)/trial['trace_file'], 'rt', encoding='utf8') as stream:
                frames = [json.loads(line) for line in stream]
            self.assertTrue(any(not row['on_ground'] for row in frames))
            self.assertTrue(all(row['strict_drop_input_ticks'] == [] for row in frames))

    def test_contaminated_new_scene_is_fixture_error_before_any_commands(self):
        with tempfile.TemporaryDirectory() as directory:
            (summary, _, _), batches, _ = self.run_scene(directory, contaminate=True)
            self.assertEqual(summary['trials'][0]['outcome'], 'error')
            failure = summary['trials'][0]['exception']
            self.assertIn('Traceback (most recent call last)', failure['traceback'])
            self.assertIn('ValueError: new scene already contains known cells', failure['traceback'])
            saved = json.loads((Path(directory)/'exploration-summary.json').read_text(encoding='utf-8'))
            self.assertEqual(saved['trials'][0]['exception'], failure)
            self.assertEqual(batches, [])

    def test_outer_probe_failure_saves_full_traceback_and_reraises(self):
        with tempfile.TemporaryDirectory() as directory, \
                patch.object(subject, '_run_exploration_fabric_runtime', side_effect=ValueError('probe failure')):
            with self.assertRaisesRegex(ValueError, 'probe failure'):
                subject.run_exploration_fabric_runtime(None, None, 'episode', directory)
            saved = json.loads((Path(directory)/'exploration-summary.json').read_text(encoding='utf-8'))
            self.assertFalse(saved['passed'])
            self.assertIn('ValueError: probe failure', saved['exception']['traceback'])

    def test_exploration_and_release_failures_keep_both_tracebacks(self):
        with tempfile.TemporaryDirectory() as directory, \
                patch.object(subject.ExplorationDriver, 'tick', side_effect=RuntimeError('tick failure')), \
                patch.object(subject.ExplorationDriver, 'stop', side_effect=RuntimeError('release failure')):
            (summary, _, _), _, _ = self.run_scene(directory)
            trial = summary['trials'][0]
            self.assertIn('RuntimeError: tick failure', trial['exception']['traceback'])
            self.assertIn('RuntimeError: release failure', trial['release_exception']['traceback'])
            saved = json.loads((Path(directory)/'exploration-summary.json').read_text(encoding='utf-8'))
            self.assertEqual(saved['trials'][0]['release_exception'], trial['release_exception'])

    def test_mismatched_fixture_is_error_and_never_teleports_to_start(self):
        with tempfile.TemporaryDirectory() as directory:
            (summary, _, _), batches, _ = self.run_scene(directory, mismatch=True)
            self.assertEqual(summary['trials'][0]['outcome'], 'error')
            self.assertFalse(any(c.startswith('tp ') and '0.5 64.0 1.5' in c
                                 for _, commands in batches for c in commands))

    def test_wall_clock_timeout_releases_and_is_not_arrival(self):
        with tempfile.TemporaryDirectory() as directory:
            (summary, _, _), _, _ = self.run_scene(directory, timeout=.000001)
            self.assertEqual(summary['trials'][0]['outcome'], 'timeout')
            self.assertTrue(summary['trials'][0]['released'])


if __name__ == '__main__':
    unittest.main()
