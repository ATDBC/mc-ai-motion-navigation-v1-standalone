"""Probe storage preserves the recorded input's summaries and diagnostics."""
from copy import deepcopy
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
import weakref

from scripts import exploration_fabric_runtime as subject
from scripts.full_view_air_telemetry import ExplorationFrameTelemetry
from tests.motion_nav import test_full_view_air_telemetry as telemetry_tests


def frame_rows():
    rows, x = [], 0.
    for index, displacement in enumerate((0., .3, 0., 0., .12, .08, .08, .08,
                                          .3, -.3, -.3, .3, 0., 0., .12, 0.), 1):
        previous, x = x, x+displacement
        tick = index if index < 10 else index+2
        rows.append(dict(loop_tick=index, phase='cleanup' if index > 14 else 'exploration',
            movement_tick=tick, tick_delta=3 if index == 10 else 1,
            observation_sequence=index, position=(x, 64., 0.), pre_position=(previous, 64., 0.),
            displacement=abs(displacement), yaw_radians=1., pitch_radians=.8,
            horizontal_collision=index == 5, health=20.-(index >= 6),
            velocity=(displacement*20., 3. if index == 6 else 0., 0.),
            session_reason='moving', tick_ns=index*1000, search_client_ns=index*100,
            search_client_calls=index%2,
            air_ns=index*30, air_calls=index%2,
            observation_roundtrip_ns=None if index == 4 else index*500,
            observation_to_dispatch_ns=None if index == 5 else index*50,
            action_request_sequence=None if index == 2 else index,
            basis_movement_tick=None if index == 3 else tick-1,
            input_samples=[dict(request_sequence_id=index-1, movement_tick_id=tick,
                                state='leased')],
            outside_window_sequences=[2] if index in (3, 4) else [],
            late_neutral_sequences=[9] if index in (10, 11) else [],
            client_timing_events=[dict(request_sequence_id=6, status='window_missed')]
                if index in (7, 8) else [],
            unowned_active_input_ticks=[]))
    return rows


def legacy_row_summary(trial, rows, planner, push_probe=None):
    """Frozen row-derived fields from the pre-streaming probe contract."""
    trial.update(subject.movement_metrics(rows))
    trial['handoff_delayed_by_inflight_input_count'] = sum(
        bool(row.get('handoff_delayed_by_inflight_input', False)) for row in rows)
    health = [row['health'] for row in rows if row['health'] is not None]
    if trial.get('initial_health') is not None:
        health.append(trial['initial_health'])
    trial['minimum_health'] = min(health) if health else None
    trial['damage'] = (None if trial.get('initial_health') is None or trial['minimum_health'] is None
                       else max(0., trial['initial_health']-trial['minimum_health']))
    if push_probe is not None:
        trial['damage'] = max((push_probe.event['health']-row['health'] for row in rows), default=0.) \
            if push_probe.event is not None else 0.
        trial['push'] = push_probe.summary(rows, trial)
    trial['delivery_latency'] = subject.delivery_latency_metrics(rows)
    trial['observation_dispatch'] = subject.observation_dispatch_metrics(rows)
    trial['late_input_count'] = len({value for row in rows for value in row['outside_window_sequences']})
    trial['late_neutral_count'] = len({value for row in rows for value in row['late_neutral_sequences']})
    trial['missed_input_window_count'] = len({event['request_sequence_id'] for row in rows
        for event in row['client_timing_events'] if event['status'] == 'window_missed'})
    trial['delivery_latency']['late_sample_count'] = sum(sample['latency_ticks'] > 1
        for sample in trial['delivery_latency']['samples'])
    trial['engineering_valid'] = (trial['outcome'] != 'error' and trial['released']
                                and not any(row['unowned_active_input_ticks'] for row in rows))
    trial['timings'] = {name: subject.percentiles([row[key]/1e6 for row in rows
        if row[key] is not None and (key.replace('_ns', '_calls') not in row
                                    or row[key.replace('_ns', '_calls')] > 0)]) for name, key in (
            ('control_frame_ms', 'tick_ns'), ('search_client_ms', 'search_client_ns'),
            ('air_request_ms', 'air_ns'),
            ('observation_roundtrip_ms', 'observation_roundtrip_ns'))}
    finished = [job for job in planner.jobs if job['received_ns'] is not None]
    trial['timings'].update(planner_ms=subject.percentiles([job['elapsed_ms'] for job in finished]),
        planner_ticks=subject.percentiles([job['elapsed_ticks'] for job in finished]))
    trial['timing_scope'] = dict(
        control_frame='explorer.tick, including Runtime observation roundtrip; excludes trace serialization',
        observation_roundtrip='observation.received_at - request_started_at on the controller clock',
        planner='accepted submission until poll_available receives matching work identity; unresolved jobs retained',
        partial_frame_count=sum(row['observation_roundtrip_ns'] is None for row in rows),
        operations='advance/selection/air durations only in frames where called; per-frame call counts retained')


class FabricStreamingChecks(unittest.TestCase):
    def test_handoff_delay_counts_each_flagged_frame_in_the_trial(self):
        rows = frame_rows()
        cached = None
        rejected = dict(offered=False, branch='input_responsibility_in_flight',
            blocking_records=(dict(control_sequence=68),))
        accepted = dict(offered=True, branch='sampled_ground_lease', blocking_records=())
        ledger = SimpleNamespace(record=lambda sequence:
            SimpleNamespace(action=SimpleNamespace(valid_for_ticks=2)) if sequence == 68 else None)
        offers = (rejected, rejected, dict(rejected), accepted)
        for index, row in enumerate(rows):
            current = offers[index] if index < len(offers) else cached
            row['handoff_delayed_by_inflight_input'] = subject.handoff_delayed_by_inflight_input(
                cached, current, ledger)
            cached = current
        self.assertEqual([index for index, row in enumerate(rows)
            if row['handoff_delayed_by_inflight_input']], [0, 2])
        trial = dict(outcome='arrived', released=True, initial_health=20.)
        with subject.ExplorationTrialRows() as stored:
            for row in rows:
                stored.append(row)
            subject._summarize_trial_rows(trial, stored, SimpleNamespace(jobs=[]))
        self.assertEqual(trial['handoff_delayed_by_inflight_input_count'], 2)

    def test_identical_input_keeps_every_trial_summary_field_and_check(self):
        planner = SimpleNamespace(jobs=[dict(received_ns=7, elapsed_ms=2.5, elapsed_ticks=1),
                                       dict(received_ns=None)])
        for pushed, invalid, empty in ((False, False, False), (True, False, False),
                                       (False, True, False), (False, False, True)):
            with self.subTest(pushed=pushed, invalid=invalid, empty=empty):
                rows = [] if empty else frame_rows()
                if invalid:
                    rows[3]['unowned_active_input_ticks'] = [7]
                probe = subject.ExplorationPushProbe(None, None, 0) if pushed else None
                if probe is not None:
                    probe.event = dict(tick=4, movement_tick=4, observation_sequence=4,
                        velocity=(0., 0., 0.), health=20., push_direction=(1., 0., 0.),
                        landing_tick=7, landing=dict(category='known'))
                trial = dict(outcome='arrived', reason='goal', released=True, initial_health=20.)
                expected = deepcopy(trial)
                legacy_row_summary(expected, rows, planner, probe)
                with subject.ExplorationTrialRows() as stored:
                    for row in rows:
                        stored.append(row)
                    subject._summarize_trial_rows(trial, stored, planner, probe)
                self.assertEqual(trial, expected)
                self.assertEqual(trial['engineering_valid'] and trial['outcome'] == 'arrived',
                                 expected['engineering_valid'] and expected['outcome'] == 'arrived')

    def test_disk_sequence_preserves_nested_types_slices_and_interleaved_reads(self):
        expected = [dict(sequence=index, values=[(index, {'a': index})]) for index in range(12)]
        with subject.ExplorationDiskRows() as stored:
            for row in expected:
                stored.append(row)
            self.assertEqual(len(stored), len(expected))
            self.assertEqual(stored[-1], expected[-1])
            self.assertEqual(list(stored[1:]), expected[1:])
            self.assertEqual(list(zip(stored, stored[1:])), list(zip(expected, expected[1:])))
            self.assertEqual(list(stored), expected)

    def test_trial_storage_releases_full_diagnostic_payload_after_append(self):
        class Payload:
            pass
        with subject.ExplorationTrialRows() as stored:
            row = frame_rows()[0]
            payload = Payload()
            reference = weakref.ref(payload)
            row['route_points'] = payload
            stored.append(row)
            del row, payload
            self.assertIsNone(reference())
            self.assertNotIn('route_points', stored[0])

    def test_frame_telemetry_keeps_historical_basis_updates_and_clears_old_ingest_calls(self):
        helpers = telemetry_tests.FrameTelemetryTests()
        legacy, streamed = ExplorationFrameTelemetry(), subject.StreamingExplorationFrameTelemetry()
        adapters = [SimpleNamespace(_probe_ingest_timings={}) for _ in range(2)]
        for sequence in range(5):
            snapshot = helpers.snapshot(sequence=sequence, movement_tick=sequence+10,
                                        completed=(sequence+1)*100_000_000)
            python = None if sequence < 2 else dict(action_request_sequence=8,
                action_basis_observation_sequence=0)
            frame = helpers.frame(completed=(sequence+1)*100_000_000, samples=[
                dict(request_sequence=8, movement_tick=12, sampled_at_jvm_ns=150_000_000)])
            if sequence == 3:
                frame['clock_id'] = 'restarted-jvm'
            for recorder, adapter in zip((legacy, streamed), adapters):
                adapter._probe_ingest_timings[sequence] = [dict(elapsed_ns=sequence)]
                recorder.observe(snapshot, helpers.backend(frame, python), adapter)
                adapter._probe_ingest_timings[sequence].append(dict(elapsed_ns=sequence+1))
                recorder.observe(snapshot, helpers.backend(frame, python), adapter)
                adapter._probe_ingest_timings[sequence].append(dict(elapsed_ns=sequence+2))
        with tempfile.TemporaryDirectory() as directory:
            path = streamed.write(directory)
            observed = [json.loads(line) for line in path.read_text(encoding='utf8').splitlines()]
        self.assertEqual(observed, json.loads(json.dumps(legacy.rows)))
        self.assertEqual(set(adapters[1]._probe_ingest_timings), {4})
        self.assertFalse(streamed._by_sequence.pending)

    def test_gc_telemetry_appends_complete_batches_and_releases_callback_records(self):
        recorder = subject.ExplorationGCTelemetry()
        with tempfile.TemporaryDirectory() as directory:
            for generation in (0, 2):
                recorder.callback('start', dict(generation=generation))
                recorder.callback('stop', dict(generation=generation, collected=4))
                path = recorder.write(directory)
                self.assertEqual(recorder.events, [])
            rows = [json.loads(line) for line in path.read_text(encoding='utf8').splitlines()]
        self.assertEqual([row['generation'] for row in rows], [0, 2])
        self.assertEqual([row['collected'] for row in rows], [4, 4])

    def test_releasing_returned_diagnostics_closes_the_temporary_spool(self):
        stored = subject.ExplorationDiskRows()
        stream = stored.stream
        del stored
        self.assertTrue(stream.closed)


if __name__ == '__main__':
    unittest.main()
