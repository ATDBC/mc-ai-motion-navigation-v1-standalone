"""Single-worker T210 paired sensor and Python observation timing.

Run from the repository root. Instrumentation is process local; native sensing
and observation construction finish before the adapter timer starts.
"""
from __future__ import annotations

import argparse
from collections import defaultdict
from contextlib import ExitStack
from dataclasses import replace
import gc
import gzip
import json
import pickle
from pathlib import Path
import statistics
import sys
import time
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from scripts import exploration_gauge as gauge
from mc2p.contracts import observation_v3 as contract
from mc2p.motion_nav import runtime_adapter
from tests.sim.native_vision import NativeVisionBackend
from mc2p.skills.exploration_driver import ExplorationDriver


def summary(values):
    return dict(n=len(values), p50=gauge._percentile(values, .5),
                p95=gauge._percentile(values, .95), maximum=max(values) if values else None)


def frame_kind(snapshot, requested):
    own = snapshot.self_state.value
    moving = any(abs(value) > 1e-6 for value in (own.velocity.x, own.velocity.z))
    return ('initial' if snapshot.sequence_id == 0 else
            ('requested' if requested else 'no-request') + ('-moving' if moving else '-stationary'))


def observation_key(snapshot):
    return snapshot.sequence_id, snapshot.request_sequence_id


def without_unsolicited(snapshot, requested):
    perception = snapshot.perception.value
    if perception is None:
        return snapshot
    blocks = tuple(block for block in perception.blocks
                   if 'air_query' not in block.sources or block.position in requested)
    results = tuple(result for result in perception.air_query_results if result.position in requested)
    value = replace(perception, blocks=blocks, air_query_results=results)
    return replace(snapshot, perception=replace(snapshot.perception, value=value))


def replay_receive(observations, rounds, *, disable_gc=False):
    """Same pose/frame streams, preserving each mode's accumulated world map."""
    paired = []
    for observation in observations:
        snapshot, requested, kind = pickle.loads(observation)
        paired.append((without_unsolicited(snapshot, requested), snapshot, kind))
    samples = [[[], []] for _ in paired]
    original = runtime_adapter.NavigationObservationAdapter.ingest
    gc_was_enabled = gc.isenabled()
    gc.disable() if disable_gc else gc.enable()
    try:
        with patch.object(contract, 'SIM_FULL_VIEW_AIR', True):
            for repetition in range(rounds):
                order = (0, 1) if repetition % 2 == 0 else (1, 0)
                for mode in order:
                    # Separate streams give GC the actual allocation history
                    # of each mode; collections cannot spill into its partner.
                    gc.collect()
                    if not disable_gc:
                        gc.freeze()
                    try:
                        adapter = runtime_adapter.NavigationObservationAdapter()
                        for index, (off, on, _) in enumerate(paired):
                            started = time.perf_counter_ns()
                            original(adapter, (off, on)[mode])
                            elapsed = time.perf_counter_ns() - started
                            samples[index][mode].append(elapsed)
                        del adapter
                    finally:
                        if not disable_gc:
                            gc.unfreeze()
    finally:
        gc.enable() if gc_was_enabled else gc.disable()
    return [dict(sequence=pair[1].sequence_id, kind=pair[2],
                 off_ns=statistics.median(sample[0]), on_ns=statistics.median(sample[1]),
                 off_samples_ns=sample[0], on_samples_ns=sample[1],
                 delta_ns=statistics.median(sample[1])-statistics.median(sample[0]))
            for pair, sample in zip(paired, samples)]


def capture(scene, enabled):
    observation_metadata, sensor_rows, receiver_rows, frames, observations = {}, [], [], [], []
    control_rows = []
    original_observation = NativeVisionBackend.observation
    original_ingest = runtime_adapter.NavigationObservationAdapter.ingest
    original_apply = runtime_adapter.apply_observed_blocks
    original_metrics = gauge.compute_metrics
    original_tick = ExplorationDriver.tick
    current_apply = [0]
    instrumentation_ns = [0]
    seen = set()

    def observation(backend, *args, **kwargs):
        snapshot = original_observation(backend, *args, **kwargs)
        recorded = time.perf_counter_ns()
        requested = frozenset(tuple(cell) for cell in kwargs.get('air_positions', ()))
        kind = frame_kind(snapshot, requested)
        stats = dict(backend.full_view_air_stats)
        stats.update(sequence=snapshot.sequence_id, kind=kind, requested_count=len(requested))
        stats['reported_air_count'] = sum('air_query' in block.sources
                                          for block in snapshot.perception.value.blocks)
        sensor_rows.append(stats)
        observation_metadata[observation_key(snapshot)] = requested, kind
        instrumentation_ns[0] += time.perf_counter_ns() - recorded
        return snapshot

    def apply(*args, **kwargs):
        started = time.perf_counter_ns()
        answer = original_apply(*args, **kwargs)
        current_apply[0] += time.perf_counter_ns() - started
        return answer

    def ingest(adapter, snapshot):
        key = id(adapter), snapshot.sequence_id, snapshot.world_time_ticks.value
        unique = key not in seen
        current_apply[0] = 0
        started = time.perf_counter_ns()
        answer = original_ingest(adapter, snapshot)
        elapsed = time.perf_counter_ns() - started
        recorded = time.perf_counter_ns()
        if unique:
            seen.add(key)
            requested, kind = observation_metadata.get(observation_key(snapshot),
                                                        (frozenset(), 'initial'))
            receiver_rows.append(dict(sequence=snapshot.sequence_id, kind=kind,
                                      receive_ns=elapsed, apply_ns=current_apply[0]))
            if enabled:
                # Bytes retain the replay corpus without retaining thousands of
                # tracked historical snapshots in the live GC generations.
                observations.append(pickle.dumps((snapshot, requested, kind), protocol=5))
        instrumentation_ns[0] += time.perf_counter_ns() - recorded
        return answer

    def metrics(rows, *args, **kwargs):
        frames.extend(dict(row) for row in rows)
        return original_metrics(rows, *args, **kwargs)

    def control_tick(explorer, *args, **kwargs):
        first = len(receiver_rows)
        overhead_before = instrumentation_ns[0]
        started = time.perf_counter_ns()
        answer = original_tick(explorer, *args, **kwargs)
        elapsed = time.perf_counter_ns() - started
        overhead = instrumentation_ns[0] - overhead_before
        observed = receiver_rows[first:]
        kind = observed[-1]['kind'] if observed else 'no-observation'
        control_rows.append(dict(kind=kind, control_ns=elapsed-overhead,
                                 raw_control_ns=elapsed, recorder_ns=overhead))
        return answer

    overrides = (f'mc2p.contracts.observation_v3.SIM_FULL_VIEW_AIR={str(enabled).lower()}',)
    with ExitStack() as stack:
        stack.enter_context(patch.object(NativeVisionBackend, 'observation', observation))
        stack.enter_context(patch.object(runtime_adapter.NavigationObservationAdapter, 'ingest', ingest))
        stack.enter_context(patch.object(runtime_adapter, 'apply_observed_blocks', apply))
        stack.enter_context(patch.object(gauge, 'compute_metrics', metrics))
        stack.enter_context(patch.object(ExplorationDriver, 'tick', control_tick))
        result = gauge.run_case(1, scene, overrides=overrides)
    # No report snapshots or replay export run inside the control timer.
    return dict(result=result, sensor=sensor_rows, receiver=receiver_rows, control=control_rows), observations


def type_pairs(off, on, field):
    grouped = [defaultdict(list), defaultdict(list)]
    for mode, rows in enumerate((off, on)):
        for row in rows:
            grouped[mode][row['kind']].append(row[field])
    deltas, types = [], {}
    for kind in sorted(set(grouped[0]) | set(grouped[1])):
        a, b = grouped[0][kind], grouped[1][kind]
        paired = [right-left for left, right in zip(a, b)]
        deltas.extend(paired)
        types[kind] = dict(off_count=len(a), on_count=len(b), paired=summary(paired))
    return dict(paired=summary(deltas), by_type=types)


def analyze(off, on, replay, replay_no_gc=()):
    result = dict(sensor={}, receiver_actual=type_pairs(off['receiver'], on['receiver'], 'receive_ns'),
                  world_apply_actual=type_pairs(off['receiver'], on['receiver'], 'apply_ns'),
                  control=type_pairs(off['control'], on['control'], 'control_ns'),
                  receiver_same_frame_delta_ns=summary([row['delta_ns'] for row in replay]),
                  receiver_same_frame_no_gc_delta_ns=summary([row['delta_ns'] for row in replay_no_gc]),
                  receiver_same_frame_by_type={})
    for field in ('candidate_count', 'submitted_candidate_count', 'delta_air_count', 'reported_air_count',
                  'native_ns', 'native_air_ns', 'native_calls'):
        result['sensor'][field] = dict(off=summary([row[field] for row in off['sensor']]),
                                      on=summary([row[field] for row in on['sensor']]))
    for kind in sorted({row['kind'] for row in replay}):
        result['receiver_same_frame_by_type'][kind] = summary(
            [row['delta_ns'] for row in replay if row['kind'] == kind])
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=ROOT / '.tmp/codex-T210/timing')
    parser.add_argument('--scenes', nargs='+', default=['yard-64', 'long-wall', 'maze_02', 'u-trap'])
    parser.add_argument('--replay-rounds', type=int, default=3)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    report = dict(method=dict(worker_count=1, replay_rounds=args.replay_rounds,
        receiver='NavigationObservationAdapter.ingest entry to return, including world update and frame projection; excludes sensing and contract construction',
        receiver_same_frame='On observation stream versus same snapshots stripped of unrequested air; two adapters maintain respective accumulated histories; main uses normal GC with immutable replay corpus frozen before adapter construction, auxiliary disables GC; median of alternating-order replay rounds, gc.collect before each stream',
        actual_pairing='Within initial/requested/no-request plus moving/stationary type, ordinal pairing; unmatched tails omitted and counts reported',
        control='Timer enclosing complete ExplorationDriver.tick, including synchronous sensor and Python work; observation/receiver recorder wall time subtracted, raw timer and subtraction retained',
        units='nanoseconds unless field name is a count; negative delta means on is faster'), scenes={})
    for scene in args.scenes:
        off, _ = capture(scene, False)
        on, observations = capture(scene, True)
        if any(run['result']['result'] == 'exception' for run in (off, on)):
            with gzip.open(args.output / f'{scene}-exception.json.gz', 'wt',
                           encoding='utf-8', newline='\n') as stream:
                json.dump(dict(off=off, on=on), stream, ensure_ascii=False)
            raise RuntimeError(f'{scene}: fixture exception; inspect runner output')
        replay = replay_receive(observations, args.replay_rounds)
        replay_no_gc = replay_receive(observations, args.replay_rounds, disable_gc=True)
        with gzip.open(args.output / f'{scene}.json.gz', 'wt', encoding='utf-8', newline='\n') as stream:
            json.dump(dict(off=off, on=on, receiver_same_frame=replay,
                           receiver_same_frame_no_gc=replay_no_gc), stream, ensure_ascii=False)
        report['scenes'][scene] = analyze(off, on, replay, replay_no_gc)
        (args.output / 'summary.json').write_text(json.dumps(report, ensure_ascii=False, indent=2),
                                                 encoding='utf-8', newline='\n')
        print(scene, json.dumps(report['scenes'][scene], ensure_ascii=False), flush=True)
        del observations, off, on, replay, replay_no_gc
        gc.collect()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
