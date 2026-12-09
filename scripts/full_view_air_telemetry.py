"""Exploration probe timings; JVM and Python clock domains remain separate."""
from __future__ import annotations

import json
from pathlib import Path
import time


def install_adapter_timing(adapter, *, clock_ns=time.perf_counter_ns):
    """Measure the real probe adapter, including reset's first map ingestion."""
    if hasattr(adapter, '_probe_ingest_timings'):
        return
    original = adapter.ingest
    timings = {}

    def ingest(snapshot):
        started = clock_ns()
        result = original(snapshot)
        completed = clock_ns()
        timings.setdefault(snapshot.sequence_id, []).append(dict(
            started_at_perf_counter_ns=started, completed_at_perf_counter_ns=completed,
            elapsed_ns=completed-started))
        return result

    adapter._probe_ingest_timings = timings
    adapter.ingest = ingest


class ExplorationFrameTelemetry:
    def __init__(self):
        self.rows = []
        self._by_sequence = {}

    def observe(self, snapshot, backend, adapter):
        sequence = snapshot.sequence_id
        if sequence in self._by_sequence:
            return self._by_sequence[sequence]
        diagnostics = getattr(backend, 'last_diagnostics', {}) or {}
        pipeline = diagnostics.get('observation_pipeline', {})
        frame = pipeline.get('frame_telemetry')
        python = getattr(backend, 'last_observation_timing', None)
        own = snapshot.self_state.value
        perception = snapshot.perception.value
        cells = getattr(perception, 'visible_air_cells', None)
        row = dict(observation_sequence=sequence,
            movement_tick=own.movement_tick_id,
            client_sample=dict(clock_id=snapshot.client_sample.clock_id,
                started_at_monotonic_ns=snapshot.client_sample.started_at_monotonic_ns,
                completed_at_monotonic_ns=snapshot.client_sample.completed_at_monotonic_ns),
            jvm_pipeline=pipeline, python_pipeline=python,
            python_map_ingest=dict(clock_id='python-perf_counter_ns',
                calls=getattr(adapter, '_probe_ingest_timings', {}).get(sequence, [])),
            compact_air_cell_count=0 if cells is None else len(cells.offsets),
            next_input=dict(status='no_next_input_observed'))
        self.rows.append(row)
        self._by_sequence[sequence] = row
        if frame is None or python is None:
            return row
        basis = self._by_sequence.get(python.get('action_basis_observation_sequence'))
        if basis is None:
            return row
        basis_frame = basis['jvm_pipeline'].get('frame_telemetry')
        if (basis_frame is None or basis_frame['clock_id'] != frame['clock_id']
                or basis_frame['clock_id'] != basis['client_sample']['clock_id']
                or frame['clock_id'] != snapshot.client_sample.clock_id):
            basis['next_input'] = dict(status='client_clock_changed_or_missing')
            return row
        request = python.get('action_request_sequence')
        completed = basis['client_sample']['completed_at_monotonic_ns']
        samples = [sample for sample in frame['movement_samples']
                   if sample['request_sequence'] == request
                   and sample['sampled_at_jvm_ns'] >= completed]
        if samples and basis['next_input']['status'] == 'no_next_input_observed':
            first = min(samples, key=lambda sample: sample['sampled_at_jvm_ns'])
            interval = first['sampled_at_jvm_ns'] - completed
            basis['next_input'] = dict(status='observed', clock_id=frame['clock_id'],
                origin='formal_client_sample_completed',
                action_request_sequence=request, sampled_at_jvm_ns=first['sampled_at_jvm_ns'],
                movement_tick=first['movement_tick'], elapsed_ns=interval,
                elapsed_ms=interval/1_000_000,
                movement_ticks=(None if basis['movement_tick'] is None else
                                first['movement_tick']-basis['movement_tick']),
                movement_tick_status=('basis_movement_tick_unavailable'
                                      if basis['movement_tick'] is None else 'observed'))
        return row

    def write(self, directory):
        path = Path(directory)/'exploration-frame-telemetry.jsonl'
        with path.open('w', encoding='utf-8', newline='\n') as stream:
            for row in self.rows:
                stream.write(json.dumps(row, ensure_ascii=False, separators=(',', ':'))+'\n')
        return path
