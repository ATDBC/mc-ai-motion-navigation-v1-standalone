"""Probe timing attribution uses one clock per measured interval."""
from dataclasses import replace
import json
import os
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from mc2p.backends.fabric_behavior import (
    FabricBehaviorBackendV1, _JVM_PIPELINE_COUNTERS, _JVM_PIPELINE_V2_COUNTERS,
    _JVM_PIPELINE_V2_FLAGS, _JVM_PIPELINE_V2_ANGLES,
)
from mc2p.contracts.common import ContractViolation
from scripts.full_view_air_telemetry import ExplorationFrameTelemetry, install_adapter_timing
from scripts import run_action_continuity_fabric as entry
from tests.deployment_fixtures import sample_value
from tests.follow_v3_fixtures import follow_snapshot


class FrameTelemetryTests(unittest.TestCase):
    def backend(self, frame, python=None):
        return SimpleNamespace(last_diagnostics=dict(observation_pipeline=dict(
            frame_telemetry=frame)), last_observation_timing=python)

    def frame(self, *, clock='jvm-one', completed=100_000_000, samples=()):
        return dict(clock_id=clock, sample_started_at_jvm_ns=completed-1000,
            sample_completed_at_jvm_ns=completed,
            dispatch_started_at_jvm_ns=completed+1000, movement_samples=list(samples))

    def snapshot(self, sequence=0, *, movement_tick=10, completed=100_000_000):
        own = dict(movement_tick_id=movement_tick)
        if movement_tick is None:
            own['hurt_animation_ticks'] = None
        snapshot = follow_snapshot(sequence=sequence, self_changes=own)
        return replace(snapshot, client_sample=replace(snapshot.client_sample,
            clock_id='jvm-one', started_at_monotonic_ns=completed-1000,
            completed_at_monotonic_ns=completed))

    def test_next_consumed_input_uses_client_clock_and_matching_request(self):
        recorder = ExplorationFrameTelemetry()
        adapter = SimpleNamespace()
        first = self.snapshot()
        original = recorder.observe(first, self.backend(self.frame(completed=105_000_000)), adapter)
        second = self.snapshot(sequence=1, movement_tick=13, completed=210_000_000)
        samples = [dict(request_sequence=7, movement_tick=11, sampled_at_jvm_ns=120_000_000),
                   dict(request_sequence=8, movement_tick=12, sampled_at_jvm_ns=150_000_000),
                   dict(request_sequence=8, movement_tick=13, sampled_at_jvm_ns=200_000_000)]
        python = dict(clock_id='python-perf_counter_ns', action_request_sequence=8,
            action_basis_observation_sequence=0, action_send_started_at_perf_counter_ns=99_000_000_000)
        recorder.observe(second, self.backend(self.frame(completed=210_000_000, samples=samples), python), adapter)
        self.assertEqual(original['next_input']['elapsed_ms'], 50.)
        self.assertEqual(original['next_input']['movement_ticks'], 2)
        self.assertEqual(original['next_input']['action_request_sequence'], 8)
        with tempfile.TemporaryDirectory() as directory:
            path = recorder.write(directory)
            rows = [json.loads(line) for line in path.read_text(encoding='utf-8').splitlines()]
        self.assertEqual(len(rows), 2)
        self.assertEqual(rows[-1]['next_input']['status'], 'no_next_input_observed')

    def test_changed_jvm_clock_leaves_explicit_unresolved_status(self):
        recorder = ExplorationFrameTelemetry()
        adapter = SimpleNamespace()
        first = recorder.observe(follow_snapshot(), self.backend(self.frame()), adapter)
        recorder.observe(follow_snapshot(sequence=1),
            self.backend(self.frame(clock='new-jvm'), dict(action_basis_observation_sequence=0)), adapter)
        self.assertEqual(first['next_input']['status'], 'client_clock_changed_or_missing')

    def test_initial_observation_without_movement_tick_keeps_valid_elapsed_time(self):
        recorder = ExplorationFrameTelemetry()
        adapter = SimpleNamespace()
        first = recorder.observe(self.snapshot(movement_tick=None), self.backend(self.frame()), adapter)
        samples = [dict(request_sequence=1, movement_tick=1, sampled_at_jvm_ns=150_000_000)]
        python = dict(action_basis_observation_sequence=0, action_request_sequence=1)
        recorder.observe(self.snapshot(sequence=1, movement_tick=1, completed=160_000_000),
            self.backend(self.frame(completed=160_000_000, samples=samples), python), adapter)
        self.assertEqual(first['next_input']['status'], 'observed')
        self.assertEqual(first['next_input']['elapsed_ms'], 50.)
        self.assertIsNone(first['next_input']['movement_ticks'])
        self.assertEqual(first['next_input']['movement_tick_status'], 'basis_movement_tick_unavailable')

    def test_real_adapter_wrapper_preserves_result_and_measures_ingestion(self):
        calls = []
        adapter = SimpleNamespace(ingest=lambda snapshot: calls.append(snapshot.sequence_id) or 'frame')
        ticks = iter((100, 175))
        install_adapter_timing(adapter, clock_ns=lambda: next(ticks))
        self.assertEqual(adapter.ingest(follow_snapshot()), 'frame')
        self.assertEqual(calls, [0])
        self.assertEqual(adapter._probe_ingest_timings[0][0]['elapsed_ns'], 75)

    def test_pipeline_v2_accepts_and_validates_nested_movement_times(self):
        backend = FabricBehaviorBackendV1.__new__(FabricBehaviorBackendV1)
        backend._server_port, backend._diagnostics = 25599, None
        diagnostics = sample_value()['diagnostics']
        diagnostics['schema_version'] = 'mc2p.deployment_diagnostics.v2'
        pipeline = {key: 0 for key in _JVM_PIPELINE_COUNTERS | _JVM_PIPELINE_V2_COUNTERS}
        pipeline.update({key: False for key in _JVM_PIPELINE_V2_FLAGS})
        pipeline.update({key: None for key in _JVM_PIPELINE_V2_ANGLES})
        pipeline['air_automatic_budget'] = 0
        pipeline.update(schema_version='mc2p.jvm-observation-pipeline.v2',
                        cache_rebuilt=False, visibility_reused=True, frame_telemetry=self.frame())
        diagnostics['observation_pipeline'] = pipeline
        backend._validate_diagnostics(diagnostics)
        pipeline['frame_telemetry']['sample_completed_at_jvm_ns'] = 0
        with self.assertRaises(ContractViolation):
            backend._validate_diagnostics(diagnostics)

    def test_budget_pipeline_validates_deferred_angles_counts_and_first_frame(self):
        backend = FabricBehaviorBackendV1.__new__(FabricBehaviorBackendV1)
        backend._server_port, backend._diagnostics = 25599, None
        diagnostics = sample_value()['diagnostics']
        diagnostics['schema_version'] = 'mc2p.deployment_diagnostics.v2'
        pipeline = {key: 0 for key in _JVM_PIPELINE_COUNTERS | _JVM_PIPELINE_V2_COUNTERS}
        pipeline.update({key: False for key in _JVM_PIPELINE_V2_FLAGS})
        pipeline.update({key: None for key in _JVM_PIPELINE_V2_ANGLES})
        pipeline.update(schema_version='mc2p.jvm-observation-pipeline.v2', air_automatic_budget=4,
                        air_exact_count=4, air_deferred_count=12, air_limit_hit=True,
                        skipped_yaw_min_degrees=-55., skipped_yaw_max_degrees=57.,
                        skipped_abs_yaw_min_degrees=20., skipped_abs_yaw_max_degrees=57.)
        diagnostics['observation_pipeline'] = pipeline
        backend._validate_diagnostics(diagnostics)
        invalid = (
            {'air_exact_count': 5}, {'air_automatic_budget': -2}, {'air_automatic_budget': True},
            {'air_deferred_count': -1}, {'air_limit_hit': False}, {'air_limit_hit': 1},
            {'air_first_frame_unlimited': True}, {'skipped_yaw_min_degrees': None},
            {'skipped_yaw_min_degrees': float('nan')}, {'skipped_yaw_min_degrees': -181.},
            {'skipped_yaw_min_degrees': 58.}, {'skipped_abs_yaw_min_degrees': -1.},
            {'skipped_abs_yaw_min_degrees': 58.}, {'unknown_cost': 1},
        )
        for change in invalid:
            with self.subTest(change=change):
                diagnostics['observation_pipeline'] = {**pipeline, **change}
                with self.assertRaises(ContractViolation):
                    backend._validate_diagnostics(diagnostics)
        diagnostics['observation_pipeline'] = {key: value for key, value in pipeline.items()
                                               if key != 'air_limit_hit'}
        with self.assertRaises(ContractViolation):
            backend._validate_diagnostics(diagnostics)
        complete = {**pipeline, 'air_automatic_budget': -1, 'air_first_frame_unlimited': True,
                    'air_exact_count': 4000, 'air_deferred_count': 0, 'air_limit_hit': False,
                    **{key: None for key in _JVM_PIPELINE_V2_ANGLES}}
        diagnostics['observation_pipeline'] = complete
        backend._validate_diagnostics(diagnostics)
        diagnostics['observation_pipeline'] = {**complete, 'skipped_yaw_min_degrees': 0.}
        with self.assertRaises(ContractViolation):
            backend._validate_diagnostics(diagnostics)
        a1 = {**complete, 'air_a1_input_count': 7, 'air_a1_removed_count': 2,
              'air_a1_reachable_count': 5, 'air_a1_java_ns': 30, 'air_query_ns': 50, 'air_work_ns': 80}
        diagnostics['observation_pipeline'] = a1
        backend._validate_diagnostics(diagnostics)
        for change in ({'air_a1_input_count': 8}, {'air_a1_native_ns': 1},
                       {'air_work_ns': 81}, {'air_a1_reused': 0}):
            with self.subTest(a1=change):
                diagnostics['observation_pipeline'] = {**a1, **change}
                with self.assertRaises(ContractViolation):
                    backend._validate_diagnostics(diagnostics)

    def test_exploration_switch_only_maps_the_single_java_property(self):
        with patch.dict(os.environ, {}, clear=True), patch.object(entry, 'launcher_main', return_value=0):
            entry.main(['--explore', '--explore-scene', 'corner', '--explore-full-view-air', 'false'])
            self.assertEqual(json.loads(os.environ['MC2P_EXPLORATION_JVM_ARGS']),
                             ['-Dmc2p.surface.fullViewAir=false'])
            entry.main(['--explore', '--explore-scene', 'corner'])
            self.assertEqual(json.loads(os.environ['MC2P_EXPLORATION_JVM_ARGS']), [])

    def test_java_records_every_movement_and_preserves_interval_between_observations(self):
        from tests.test_visible_equipment_projection import VisibleEquipmentProjectionTests
        root = Path(__file__).resolve().parents[2]
        with patch.dict(os.environ, {'MC2P_EXPLORATION_PROBE': '1'}):
            VisibleEquipmentProjectionTests()._run_java_harness(
                'DeploymentFrameTelemetryTest', 'DEPLOYMENT_FRAME_TELEMETRY_OK',
                extra_sources=(root/'deployment/fabric-observation-probe/src/main/java/'
                               'com/mc2p/deployment/DeploymentFrameTelemetry.java',))


if __name__ == '__main__':
    unittest.main()
