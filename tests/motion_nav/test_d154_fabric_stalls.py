"""D154 client cadence, confirmed rejection and stall-injection checks."""
from dataclasses import replace
import gzip
import json
from pathlib import Path
import tempfile
import threading
import time
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from mc2p.contracts.action_receipt import ClientInputApplicationV1
from scripts import exploration_fabric_runtime as subject


def sample(tick, ns, sequence=1):
    return ClientInputApplicationV1('mc2p.input-application.v1', tick, 'episode', sequence,
                                    ns, 'leased', 1., 0., False, False, False)


class ClientCadenceChecks(unittest.TestCase):
    def test_records_every_adjacent_client_gap_once_without_invalidating_trial(self):
        recorder = subject.ExplorationClientCadence()
        recorder.observe((sample(10, 0), sample(11, 50_000_000)), (1., 64., 2.), 11,
                         lambda sequence: 'walk')
        first = recorder.observe((sample(12, 180_000_000), sample(13, 340_000_000)),
                                 (2., 64., 2.), 13, lambda sequence: 'walk')
        recorder.observe((sample(13, 340_000_000), sample(14, 390_000_000)),
                         (3., 64., 2.), 14, lambda sequence: 'walk')
        self.assertEqual([event['movement_tick'] for event in first], [12, 13])
        self.assertEqual([event['interval_ms'] for event in first], [130., 160.])
        self.assertEqual(first[0]['position'], (2., 64., 2.))
        self.assertEqual(first[0]['position_movement_tick'], 13)
        self.assertEqual(first[0]['action_kind'], 'walk')
        self.assertEqual(recorder.summary()['count'], 2)
        self.assertEqual(recorder.summary()['maximum_ms'], 160.)

    def test_missing_tick_is_not_reported_as_one_tick_stall(self):
        recorder = subject.ExplorationClientCadence()
        recorder.observe((sample(10, 0), sample(12, 300_000_000)), (0., 64., 0.), 12,
                         lambda sequence: 'walk')
        self.assertEqual(recorder.summary()['count'], 0)


class StallInjectionChecks(unittest.TestCase):
    def make_process(self):
        begun, resumed = threading.Event(), threading.Event()
        process = SimpleNamespace(suspend=lambda: begun.set(), resume=lambda: resumed.set())
        return process, begun, resumed

    def test_close_interrupts_pause_and_resumes_before_returning(self):
        process, begun, resumed = self.make_process()
        state = dict(movement_tick=42, position=(1., 64., 2.), action_kind='walk')
        injector = subject.ExplorationStallInjector(process, 10_000., 20., 0., lambda: state)
        injector.start()
        self.assertTrue(begun.wait(1.))
        injector.close()
        self.assertTrue(resumed.is_set())
        self.assertFalse(injector.thread.is_alive())
        event = injector.events[0]
        self.assertEqual(event['start']['movement_tick'], 42)
        self.assertEqual(event['start']['action_kind'], 'walk')
        self.assertGreaterEqual(event['ended_at_unix_ns'], event['started_at_unix_ns'])
        self.assertGreaterEqual(event['duration_ms'], 0.)
        self.assertEqual(injector.summary()['count'], 1)

    def test_failure_during_suspend_still_resumes_and_reports_error(self):
        process, begun, resumed = self.make_process()
        def fail():
            begun.set()
            raise RuntimeError('suspend failed')
        process.suspend = fail
        injector = subject.ExplorationStallInjector(process, 1., 1., 0., lambda: {})
        injector.start()
        self.assertTrue(begun.wait(1.))
        injector.close()
        self.assertTrue(resumed.is_set())
        with self.assertRaisesRegex(RuntimeError, 'suspend failed'):
            injector.raise_if_failed()

    def test_completed_pause_records_wall_time_duration_and_context(self):
        process, begun, resumed = self.make_process()
        injector = subject.ExplorationStallInjector(process, 5., 10., 0.,
                    lambda: dict(movement_tick=9, position=(0., 64., 0.), action_kind='walk'))
        injector.start()
        self.assertTrue(resumed.wait(1.))
        injector.close()
        injector.raise_if_failed()
        self.assertGreaterEqual(injector.events[0]['duration_ms'], 5.)
        self.assertEqual(injector.summary()['total_duration_ms'], injector.events[0]['duration_ms'])


class ProbeRobustnessChecks(unittest.TestCase):
    def run_corner(self, directory):
        from tests.motion_nav.test_exploration_fabric_runtime import ExplorationSmoke
        return ExplorationSmoke().run_scene(directory, name='corner')

    def test_confirmed_rejection_is_recorded_and_corner_reaches_original_goal(self):
        from tests.sim.native_vision import NativeVisionBackend
        native_step = NativeVisionBackend.step
        rejected = []

        def reject_once(backend, action, deadline, *, observation_request=None):
            if rejected or not action.movement.forward:
                return native_step(backend, action, deadline, observation_request=observation_request)
            # V3's ordinary wire payload omits the internal selected window.
            # Restore that one-tick fixture window to generate the same proof
            # as the V2 reject_second transport fixture.
            from mc2p.contracts.action_v1 import MovementTickWindowV1
            action = replace(action, first_effect_window=MovementTickWindowV1(
                backend.movement_tick+1, backend.movement_tick+1))
            rejected.append(action.request_sequence_id)
            backend.actions.append(action)
            backend.sequence += 1
            backend._client_timing.reject_admission(
                action, backend.movement_tick+1, backend.clock[0], backend.sequence-1)
            while True:
                backend.clock[0] += 50_000_000
                _, _, sample_state = backend._sample_timed_command(None)
                if backend._client_timing.default_parent is None:
                    break
            return backend._step_response(action, observation_request, sample_state,
                status='rejected', reason='synthetic_stall_expired')

        with tempfile.TemporaryDirectory() as directory, \
                patch.object(NativeVisionBackend, 'step', reject_once):
            (summary, _, _), _, _ = self.run_corner(directory)
            trial = summary['trials'][0]
            self.assertTrue(trial['passed'], trial.get('exception', trial['reason']))
            self.assertEqual(summary['remote_rejection_count'], 1)
            self.assertEqual(trial['remote_rejections'][0]['request_sequence'], rejected[0])
            self.assertIn('synthetic_stall_expired', trial['remote_rejections'][0]['reason'])
            with gzip.open(Path(directory)/trial['trace_file'], 'rt', encoding='utf8') as stream:
                frames = [json.loads(line) for line in stream]
            self.assertEqual(sum(frame['remote_rejection'] is not None for frame in frames), 1)
            self.assertGreater(frames[-1]['movement_tick'], trial['remote_rejections'][0]['movement_tick'])

    def test_probe_starts_injector_for_verified_client_and_closes_it(self):
        from tests.sim.native_vision import NativeVisionBackend
        process = SimpleNamespace(create_time=lambda: 123., suspend=lambda: None, resume=lambda: None)
        original_start = subject.ExplorationStallInjector.start
        started = []
        def start(injector):
            started.append(injector)
            original_start(injector)
        with tempfile.TemporaryDirectory() as directory, \
                patch.dict('os.environ', {'MC2P_EXPLORATION_INJECT_STALL_MS': '5',
                    'MC2P_EXPLORATION_INJECT_STALL_PERIOD_S': '10',
                    'MC2P_EXPLORATION_INJECT_STALL_DELAY_S': '0'}), \
                patch.object(NativeVisionBackend, 'peer_identity_proof',
                    dict(pid=909, create_time=123.), create=True), \
                patch('psutil.Process', return_value=process) as factory, \
                patch.object(subject.ExplorationStallInjector, 'start', start):
            (summary, _, _), _, _ = self.run_corner(directory)
        factory.assert_called_once_with(909)
        self.assertTrue(summary['passed'])
        self.assertEqual(len(started), 1)
        self.assertFalse(started[0].thread.is_alive())
        self.assertGreaterEqual(summary['stall_injections']['count'], 1)
        self.assertEqual(summary['stall_injections']['count'], summary['trials'][0]['stall_injections']['count'])

    def test_client_timestamp_stall_is_recorded_without_changing_success(self):
        from tests.sim.native_vision import NativeVisionBackend
        native_step = NativeVisionBackend.step
        original_run = subject.run_exploration_fabric_runtime
        for phase in ('fixture', 'exploration'):
            with self.subTest(phase=phase):
                gap_tick, probe_started = [], []
                def with_stall(backend, action, deadline, *, observation_request=None):
                    if probe_started and not gap_tick and (phase == 'fixture' or action.movement.forward):
                        gap_tick.append(backend.movement_tick+1)
                    result = native_step(backend, action, deadline, observation_request=observation_request)
                    if gap_tick:
                        applications = tuple(replace(sample, sampled_at_jvm_ns=sample.sampled_at_jvm_ns+350_000_000)
                            if sample.movement_tick_id >= gap_tick[0] else sample
                            for sample in result.receipt.input_applications)
                        result = replace(result, receipt=replace(result.receipt, input_applications=applications))
                    return result
                def run_after_sample(runtime, backend, episode, directory, deadline, *args, **kwargs):
                    # Supply an ordinary observed tick before the scene, as is
                    # available after deployment prewarm or a preceding scene.
                    runtime.step(subject._task(deadline), subject.BehaviorProfileV0(), deadline)
                    probe_started.append(True)
                    return original_run(runtime, backend, episode, directory, deadline, *args, **kwargs)
                with tempfile.TemporaryDirectory() as directory, \
                        patch.object(NativeVisionBackend, 'step', with_stall), \
                        patch.object(subject, 'run_exploration_fabric_runtime', run_after_sample):
                    (summary, _, _), _, _ = self.run_corner(directory)
                    trial = summary['trials'][0]
                    self.assertTrue(trial['passed'], trial.get('exception', trial['reason']))
                    self.assertEqual(trial['client_stalls']['count'], 1)
                    self.assertEqual(summary['client_stalls']['count'], 1)
                    self.assertGreater(summary['client_stalls']['maximum_ms'], 350.)
                    event = trial['client_stalls']['events'][0]
                    self.assertEqual(summary['client_stalls']['maximum_ms'], event['interval_ms'])
                    self.assertEqual(event['movement_tick'], gap_tick[0])
                    if phase == 'fixture':
                        self.assertIsNone(event['action_kind'])
                    with gzip.open(Path(directory)/trial['trace_file'], 'rt', encoding='utf8') as stream:
                        frames = [json.loads(line) for line in stream]
                    self.assertEqual(sum(len(frame['client_stalls']) for frame in frames),
                                     int(phase == 'exploration'))

    def test_failure_without_complete_rejection_proof_interrupts_probe(self):
        from mc2p.contracts.report import ExecutionStatusV0, FailureCodeV0, FailureV0
        original_tick = subject.ExplorationDriver.tick
        injected = []
        def fail_once(explorer, *args, **kwargs):
            result = original_tick(explorer, *args, **kwargs)
            if result is not None and not injected:
                injected.append(True)
                failure = FailureV0(FailureCodeV0.BACKEND_IO, 'unproven rejection', False, 'fixture')
                return replace(result, report=replace(result.report, failure=failure, status=ExecutionStatusV0.FAILED))
            return result
        with tempfile.TemporaryDirectory() as directory, \
                patch.object(subject.ExplorationDriver, 'tick', fail_once):
            (summary, _, _), _, _ = self.run_corner(directory)
        trial = summary['trials'][0]
        self.assertEqual(trial['outcome'], 'failed')
        self.assertIn('unproven rejection', trial['reason'])
        self.assertEqual(summary['remote_rejection_count'], 0)
        self.assertTrue(trial['released'])


if __name__ == '__main__':
    unittest.main()

