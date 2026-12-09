"""T193: unknown-world exploration on the existing isolated Fabric launcher.

Layout data is fixture-only. The actor receives a coordinate goal and ordinary
V3 observations. Importing this module starts neither Minecraft nor workers.
"""
from __future__ import annotations

from array import array
from contextlib import ExitStack, closing
from dataclasses import asdict, dataclass, is_dataclass
import gc
import gzip
import hashlib
import json
import math
import os
from pathlib import Path
import pickle
import statistics
import tempfile
import threading
import time
import traceback
import types
import uuid
import weakref
from unittest.mock import patch

from mc2p.contracts.behavior import BehaviorProfileV0
from mc2p.motion_nav.motion_worker import MotionSolverWorker
from mc2p.motion_nav.navigation_session import NavigationSession, NavigationSessionProfiles
from mc2p.motion_nav.planner_worker import PlannerWorker
from mc2p.motion_nav.terrain_change_planner import terrain_change_preset
from mc2p.motion_nav.exploration_search import ExplorationSearchClient, ExplorationSearchWorker
from mc2p.skills import exploration_decisions as exploration_module
from mc2p.skills.exploration_driver import ExplorationDriver, ExplorationState
from mc2p.skills.navigation_session_driver import RuntimeNavigationDriver, remote_rejection_can_continue
from mc2p.runtime.player_runtime_v1 import RuntimeStateV1
from scripts.control_probe_core import write_json_atomic
from scripts.exploration_fabric_cli import GOAL_VISIBLE_AT_START_SCENES, SCENE_NAMES, parse_explore_push
from mc2p.motion_nav.route_admission import RouteAdmitter
from scripts.exploration_push_metrics import relative_push_direction, classify_landing, push_metrics
from scripts.d138_continuity_fabric_runtime import (
    _fill_rows, delivery_latency_metrics, observation_dispatch_metrics,
    D142_PUSH_CLEANUP, d142_push_commands, analyze_d142_push,
)
from mc2p.motion_nav.world_model import WorldView
from scripts.r25_planning_information_runtime import _task
from scripts.full_view_air_telemetry import ExplorationFrameTelemetry
from tests.sim.backend import Scene
from tests.sim.d156_scenes import D156_SCENE_NAMES, d156_scene
from tests.sim.d169_scenes import D169_EXPLORATION_SCENE_NAMES, d169_exploration_scene
from tests.sim.drop_scenes import DROP_SCENE_NAMES, drop_scenario
from tests.sim.material_scenes import (
    T326_SCENE_NAMES, T327_SCENE_NAMES, hidden_material_scene, thin_snow_scene,
)
from tests.sim.maze_scenes import (
    MAZE_NAMES, dead_end_scene, far_corridor_scene, long_dead_end_scene,
    long_wall_scene, maze_scene, open_yard_scene, scatter_scene, u_trap_scene,
)
from tests.sim.mountain_scenes import MOUNTAIN_SCENE_NAMES, mountain_scene
from tests.sim.runner import _goal


ROOT = Path(__file__).resolve().parents[1]
TERMINAL = {ExplorationState.ARRIVED, ExplorationState.NO_ROUTE, ExplorationState.FAILED}


class ExplorationClientCadence:
    """Inspect only newly received client samples, with one previous tick retained."""
    def __init__(self):
        self.previous = None
        self.events = []

    def observe(self, samples, position, position_tick, action_kind):
        events = []
        for sample in samples:
            previous = self.previous
            if previous is not None and sample.movement_tick_id <= previous.movement_tick_id:
                continue
            if previous is not None and sample.movement_tick_id == previous.movement_tick_id+1:
                interval_ms = (sample.sampled_at_jvm_ns-previous.sampled_at_jvm_ns)/1e6
                if interval_ms > 120.:
                    event = dict(movement_tick=sample.movement_tick_id, interval_ms=interval_ms,
                                 sampled_at_jvm_ns=sample.sampled_at_jvm_ns,
                                 position=position, position_movement_tick=position_tick,
                                 action_kind=action_kind(sample.request_sequence_id))
                    self.events.append(event)
                    events.append(event)
            self.previous = sample
        return events

    def summary(self):
        return dict(count=len(self.events), maximum_ms=max(
            (event['interval_ms'] for event in self.events), default=0.), events=self.events)


class ExplorationStallInjector:
    """Suspend a known client process from a separate, interruptible controller."""
    def __init__(self, process, duration_ms, period_s, delay_s, snapshot):
        self.process, self.duration_ms, self.period_s = process, duration_ms, period_s
        self.delay_s, self.snapshot = delay_s, snapshot
        self.stopped = threading.Event()
        self.events, self.error = [], None
        self.thread = threading.Thread(target=self._run, name='exploration-client-stall')

    def start(self):
        self.thread.start()

    def _run(self):
        try:
            if self.stopped.wait(self.delay_s):
                return
            while not self.stopped.is_set():
                event = dict(started_at_unix_ns=time.time_ns(), start=dict(self.snapshot()))
                begun = time.perf_counter_ns()
                try:
                    self.process.suspend()
                    self.stopped.wait(self.duration_ms/1000.)
                finally:
                    # Resume even if suspend partly succeeded and then raised.
                    try:
                        self.process.resume()
                    finally:
                        event.update(ended_at_unix_ns=time.time_ns(), end=dict(self.snapshot()),
                                     duration_ms=(time.perf_counter_ns()-begun)/1e6)
                        self.events.append(event)
                remaining = self.period_s-(time.perf_counter_ns()-begun)/1e9
                if self.stopped.wait(max(0., remaining)):
                    return
        except BaseException as error:
            self.error = error

    def close(self):
        self.stopped.set()
        if self.thread.ident is not None:
            self.thread.join()

    def raise_if_failed(self):
        if self.error is not None:
            raise RuntimeError(f'client stall injection failed: {self.error}') from self.error

    def summary(self):
        return dict(count=len(self.events), total_duration_ms=sum(
            event['duration_ms'] for event in self.events), events=self.events,
            error=None if self.error is None else f'{type(self.error).__name__}: {self.error}')


def _summarize_client_stalls(summary):
    trials = summary['trials']
    summary['client_stalls'] = dict(count=sum(t.get('client_stalls', {}).get('count', 0) for t in trials),
        maximum_ms=max((t.get('client_stalls', {}).get('maximum_ms', 0.) for t in trials), default=0.))
    summary['remote_rejection_count'] = sum(len(t.get('remote_rejections', ())) for t in trials)
    summary['stall_injections'] = dict(count=sum(t.get('stall_injections', {}).get('count', 0) for t in trials),
        total_duration_ms=sum(t.get('stall_injections', {}).get('total_duration_ms', 0.) for t in trials))


def stall_configuration(*, duration_ms=None, period_s=None, delay_s=None):
    values = dict(duration_ms=float(os.environ.get('MC2P_EXPLORATION_INJECT_STALL_MS', '0'))
                  if duration_ms is None else float(duration_ms),
                  period_s=float(os.environ.get('MC2P_EXPLORATION_INJECT_STALL_PERIOD_S', '10'))
                  if period_s is None else float(period_s),
                  delay_s=float(os.environ.get('MC2P_EXPLORATION_INJECT_STALL_DELAY_S', '10'))
                  if delay_s is None else float(delay_s))
    if (not all(math.isfinite(v) for v in values.values()) or values['duration_ms'] < 0
            or values['period_s'] <= 0 or values['delay_s'] < 0
            or values['duration_ms'] >= values['period_s']*1000):
        raise ValueError('stall duration and delay must be nonnegative, with duration shorter than positive period')
    return values


def handoff_delayed_by_inflight_input(before, after, ledger):
    """Read a fresh rejected offer's cached two-tick input blockers."""
    if (after is None or after is before or ledger is None
            or after['offered'] is not False
            or after['branch'] != 'input_responsibility_in_flight'):
        return False
    for blocker in after['blocking_records']:
        record = ledger.record(blocker['control_sequence'])
        if record is not None and record.action.valid_for_ticks == 2:
            return True
    return False


class ExplorationDiskRows:
    """Replayable fixture rows with only integer file offsets kept in memory."""
    def __init__(self):
        self.stream = tempfile.TemporaryFile(mode='w+b')
        self.offsets = array('Q')
        self._close = weakref.finalize(self, self.stream.close)

    def append(self, row):
        self.stream.seek(0, os.SEEK_END)
        self.offsets.append(self.stream.tell())
        pickle.dump(row, self.stream, protocol=pickle.HIGHEST_PROTOCOL)

    def replace(self, index, row):
        self.stream.seek(0, os.SEEK_END)
        self.offsets[index] = self.stream.tell()
        pickle.dump(row, self.stream, protocol=pickle.HIGHEST_PROTOCOL)

    def __len__(self):
        return len(self.offsets)

    def __getitem__(self, index):
        if isinstance(index, slice):
            return (self[item] for item in range(*index.indices(len(self))))
        self.stream.seek(self.offsets[index])
        return pickle.load(self.stream)

    def __iter__(self):
        return (self[index] for index in range(len(self)))

    def close(self):
        self._close()

    def __enter__(self):
        return self

    def __exit__(self, *args):
        self.close()


class ExplorationTrialRows(ExplorationDiskRows):
    """Accumulate scalar summaries and spool only ordered metric inputs."""
    TIMINGS = (('control_frame_ms', 'tick_ns'), ('search_client_ms', 'search_client_ns'), ('air_request_ms', 'air_ns'),
               ('observation_roundtrip_ms', 'observation_roundtrip_ns'))
    FIELDS = ('phase', 'movement_tick', 'tick_delta', 'observation_sequence',
              'position', 'pre_position', 'displacement', 'yaw_radians', 'pitch_radians',
              'horizontal_collision', 'health', 'velocity', 'session_reason',
              'action_request_sequence', 'basis_movement_tick', 'input_samples',
              'observation_to_dispatch_ns', 'loop_tick', 'exploration_state',
              'navigation_goal_revision', 'search_pending', 'search_submitted',
              'planning_in_progress', 'route_id', 'route_second_point')

    def __init__(self):
        super().__init__()
        self.minimum_health = None
        self.late_inputs, self.late_neutral, self.missed_windows = set(), set(), set()
        self.timings = {name: array('d') for name, _ in self.TIMINGS}
        self.partial_frames = 0
        self.unowned_input = False
        self.handoff_delayed_by_inflight_input_count = 0

    def append(self, row):
        health = row['health']
        if health is not None:
            self.minimum_health = health if self.minimum_health is None else min(self.minimum_health, health)
        self.late_inputs.update(row['outside_window_sequences'])
        self.late_neutral.update(row['late_neutral_sequences'])
        self.missed_windows.update(event['request_sequence_id'] for event in row['client_timing_events']
                                   if event['status'] == 'window_missed')
        self.unowned_input |= bool(row['unowned_active_input_ticks'])
        self.handoff_delayed_by_inflight_input_count += bool(row.get('handoff_delayed_by_inflight_input', False))
        self.partial_frames += row['observation_roundtrip_ns'] is None
        for name, key in self.TIMINGS:
            if row[key] is not None and row.get(key.replace('_ns', '_calls'), 1) > 0:
                self.timings[name].append(row[key]/1e6)
        super().append({key: row[key] for key in self.FIELDS if key in row})


class _FrameTelemetryDiskIndex:
    def __init__(self, rows):
        self.rows, self.indices, self.pending = rows, {}, {}

    def __contains__(self, sequence):
        return sequence in self.indices

    def __getitem__(self, sequence):
        if sequence not in self.pending:
            self.pending[sequence] = self.rows[self.indices[sequence]]
        return self.pending[sequence]

    def get(self, sequence, default=None):
        return self[sequence] if sequence in self.indices else default

    def __setitem__(self, sequence, row):
        self.indices[sequence] = len(self.rows)-1
        self.pending[sequence] = row

    def flush(self):
        for sequence, row in self.pending.items():
            self.rows.replace(self.indices[sequence], row)
        self.pending.clear()


class StreamingExplorationFrameTelemetry(ExplorationFrameTelemetry):
    """Use the existing telemetry rules with current/basis rows loaded on demand."""
    def __init__(self):
        self.rows = ExplorationDiskRows()
        self._by_sequence = _FrameTelemetryDiskIndex(self.rows)
        self._last_sequence = None
        self._ingest_timings = {}

    def _finish_ingest_calls(self):
        previous = self._by_sequence.get(self._last_sequence)
        if previous is not None:
            previous['python_map_ingest']['calls'] = self._ingest_timings.get(self._last_sequence, [])
        self._by_sequence.flush()

    def observe(self, snapshot, backend, adapter):
        self._finish_ingest_calls()
        self._ingest_timings = getattr(adapter, '_probe_ingest_timings', {})
        sequence = snapshot.sequence_id
        for old in tuple(self._ingest_timings):
            if old != sequence:
                del self._ingest_timings[old]
        try:
            return super().observe(snapshot, backend, adapter)
        finally:
            self._last_sequence = sequence
            self._by_sequence.flush()

    def write(self, directory):
        self._finish_ingest_calls()
        try:
            return super().write(directory)
        finally:
            self.rows.close()


def exploration_object_census(roots, *, excluded=(), boundaries=None, metadata=None):
    """Count a GC snapshot by ordered, named ownership roots, outside control.

    Root groups claim reachable snapshot objects in insertion order. Module,
    callable, class and execution-frame edges stop traversal, as do explicit
    boundary objects. Objects outside these root graphs belong to ``other``.
    Counts describe GC-tracked objects, not bytes or all Python allocations.
    """
    snapshot = gc.get_objects()
    tracked = {id(value): value for value in snapshot}
    blocked = {id(value) for value in excluded if value is not None}
    stops = (types.ModuleType, types.FunctionType, types.BuiltinFunctionType,
             types.MethodType, types.BuiltinMethodType, types.FrameType,
             types.CodeType, type, weakref.ReferenceType)
    claimed, groups, totals = set(), {}, {}

    def typename(value):
        cls = type(value)
        return f'{cls.__module__}.{cls.__qualname__}'

    def children(value):
        if isinstance(value, dict):
            for index, (key, item) in enumerate(value.items()):
                yield key, f'.<key:{index}>'
                yield item, (f'.{key}' if isinstance(key, str) and key.isidentifier()
                             else f'.<value:{index}>')
        elif isinstance(value, (list, tuple)):
            for index, item in enumerate(value):
                yield item, f'[{index}]'
        elif isinstance(value, (set, frozenset)):
            for index, item in enumerate(value):
                yield item, f'.<member:{index}>'
        else:
            own = getattr(value, '__dict__', None)
            for index, item in enumerate(gc.get_referents(value)):
                yield item, '.__dict__' if item is own else f'.<referent:{index}>'

    for group, named in roots.items():
        counts, owners, examples, root_counts = {}, {}, {}, {}
        reachable, shared, group_seen = {}, 0, set()
        group_blocked = blocked | {id(value) for value in (boundaries or {}).get(group, ())
                                   if value is not None}
        for name, root in named.items():
            pending, root_count = [(root, name)], 0
            while pending:
                value, path = pending.pop()
                identity = id(value)
                if identity in group_seen or identity in group_blocked:
                    continue
                group_seen.add(identity)
                if isinstance(value, stops):
                    continue
                if identity in tracked:
                    kind = typename(value)
                    reachable[kind] = reachable.get(kind, 0)+1
                    if identity in claimed:
                        shared += 1
                    else:
                        claimed.add(identity)
                        root_count += 1
                        counts[kind] = counts.get(kind, 0)+1
                    by_root = owners.setdefault(kind, {})
                    by_root[name] = by_root.get(name, 0)+1
                    sample = examples.setdefault(kind, [])
                    if len(sample) < 3:
                        sample.append(path)
                pending.extend((item, path+suffix) for item, suffix in children(value)
                               if id(item) not in group_seen and id(item) not in group_blocked)
            root_counts[name] = root_count
        groups[group] = dict(count=sum(counts.values()), by_type=counts,
            reachable_count=sum(reachable.values()), reachable_by_type=reachable,
            shared_with_prior_groups=shared,
            roots=root_counts, top_types=[dict(type=kind, count=count,
                owners=owners[kind], paths=examples[kind])
                for kind, count in sorted(reachable.items(), key=lambda pair: (-pair[1], pair[0]))[:10]],
            mc2p_top_types=[dict(type=kind, count=count,
                owners=owners[kind], paths=examples[kind])
                for kind, count in sorted(reachable.items(), key=lambda pair: (-pair[1], pair[0]))
                if kind.startswith('mc2p.')][:10])
    for identity, value in tracked.items():
        kind = typename(value)
        totals[kind] = totals.get(kind, 0)+1
    other = {}
    for identity, value in tracked.items():
        if identity not in claimed:
            kind = typename(value)
            other[kind] = other.get(kind, 0)+1
    groups['other'] = dict(count=sum(other.values()), by_type=other,
        top_types=[dict(type=kind, count=count) for kind, count in
                   sorted(other.items(), key=lambda pair: (-pair[1], pair[0]))[:10]])
    return dict(metadata=metadata or {}, tracked_objects=len(snapshot), by_type=totals,
                groups=groups, ownership_rule='ordered roots; global identity deduplication; '
                'module/callable/class/frame/code/weakref and explicit boundaries excluded')


def write_exploration_object_census(directory, roots, *, excluded=(), boundaries=None, metadata=None):
    """Append one independent census record; never called inside explorer.tick."""
    row = exploration_object_census(roots, excluded=excluded, boundaries=boundaries, metadata=metadata)
    path = Path(directory)/'exploration-object-census.jsonl'
    with path.open('a', encoding='utf-8', newline='\n') as stream:
        stream.write(json.dumps(row, ensure_ascii=False, separators=(',', ':'))+'\n')
    return path


class ExplorationGCTelemetry:
    """Buffer GC callbacks; format and write their samples outside control frames."""
    def __init__(self):
        self.events = []
        self.phase = 'outside_control_frame'
        self.starts = {}
        self.written = False

    def callback(self, event, info):
        self.events.append((event, info['generation'], time.perf_counter_ns(),
                            info.get('collected'), self.phase))

    def write(self, directory):
        path = Path(directory)/'exploration-gc-telemetry.jsonl'
        path.parent.mkdir(parents=True, exist_ok=True)
        events, self.events = self.events, []
        with path.open('a' if self.written else 'w', encoding='utf8', newline='\n') as stream:
            self.written = True
            for event, generation, timestamp, collected, phase in events:
                if event == 'start':
                    self.starts[generation] = timestamp, phase
                else:
                    started, start_phase = self.starts.pop(generation)
                    row = dict(generation=generation, started_at_perf_counter_ns=started,
                               completed_at_perf_counter_ns=timestamp, collected=collected,
                               start_phase=start_phase, end_phase=phase)
                    stream.write(json.dumps(row, separators=(',', ':'))+'\n')
        return path


class ExplorationPushProbe:
    """Fixture-only push scheduling; the actor sees ordinary observations only."""
    def __init__(self, config, writer, start_tick):
        self.config, self.writer, self.start_tick = config, writer, start_tick
        self.event = None
        self.airborne = self.wall_contact = False
        self.maximum_push_displacement = 0.

    def issue(self, body, rows, route, *, phase='exploration'):
        if (self.config is None or self.event is not None or phase != 'exploration'
                or body.movement_tick_id-self.start_tick < self.config['tick']):
            return
        direction_rows = rows or [dict(position=body.position, pre_position=body.position,
                                      yaw_radians=getattr(body, 'yaw_radians', 0.))]
        dx, dz = relative_push_direction(self.config['direction'], direction_rows, body.position, route)
        direction = (dx, 0., dz)
        commands = d142_push_commands(body.position, direction)
        self.event = dict(spec=self.config['spec'], requested_tick=self.config['tick'],
            exploration_start_movement_tick=self.start_tick, tick=body.movement_tick_id,
            movement_tick=body.movement_tick_id,
            movement_tick_offset=body.movement_tick_id-self.start_tick,
            observation_sequence=body.sequence_id, commands=list(commands),
            push_direction=direction, position=body.position, velocity=body.velocity_blocks_per_second,
            health=body.health_points, landing_tick=None, landing=None,
            wall_contact_rule='horizontal collision and maximum absolute displacement along push axis <0.1 blocks; parallel travel allowed',
            timing='console batch after observing requested movement offset, before next exploration tick')
        self.writer(commands)

    def before_tick(self, owner):
        if self.event is None or self.event['landing'] is not None:
            return None
        # Live WorldViews expire on assimilation. Freeze existing facts before
        # the landing observation, so newly seen landing cells cannot leak in.
        view = owner.view()
        return WorldView.detached(owner.session, view.geometry_revision, view.evidence_revision,
            {p: fact for section in owner._sections.values() for p, fact in section.items()})

    def observe(self, body, world_before):
        if self.event is None or self.event['landing'] is not None or world_before is None:
            return
        self.airborne |= not body.is_on_ground
        self.wall_contact |= bool(body.horizontal_collision)
        dx = body.position[0]-self.event['position'][0]
        dz = body.position[2]-self.event['position'][2]
        projection = dx*self.event['push_direction'][0]+dz*self.event['push_direction'][2]
        self.maximum_push_displacement = max(self.maximum_push_displacement, abs(projection))
        self.event['max_push_axis_displacement'] = self.maximum_push_displacement
        self.event['horizontal_displacement_at_last_observation'] = math.hypot(dx, dz)
        if self.airborne and body.is_on_ground:
            self.event['landing_tick'] = body.movement_tick_id
            self.event['landing'] = classify_landing(body.position, world_before,
                wall_contact=self.wall_contact and self.maximum_push_displacement < .1)

    def summary(self, rows, trial):
        events = [] if self.event is None else [self.event]
        return dict(config=self.config, events=events,
            landing_category=(None if self.event is None or self.event['landing'] is None else
                              self.event['landing']['category']),
            landing_evidence=('push_not_issued' if self.event is None else
                              'observed_airborne_then_ground' if self.event['landing'] is not None else
                              'no_airborne_to_ground_transition_observed'),
            analysis=analyze_d142_push(rows, self.event, trial), **push_metrics(rows, events))


def _source_hashes():
    paths = set((ROOT / 'mc2p').rglob('*.py'))
    for folder in ('config/motion-navigation', 'experiments/navigation-mazes-v1/layouts',
                   'experiments/navigation-maze-boundaries-v1/layouts'):
        paths.update((ROOT / folder).rglob('*.json'))
    paths.update(ROOT / name for name in (
        'scripts/exploration_fabric_runtime.py', 'scripts/full_view_air_telemetry.py', 'scripts/exploration_replay.py',
        'scripts/exploration_push_metrics.py',
        'scripts/run_action_continuity_fabric.py', 'scripts/probe_fabric_deployment_observation.py',
        'scripts/d138_continuity_fabric_runtime.py', 'tests/sim/maze_scenes.py',
        'tests/sim/backend.py', 'tests/sim/d169_scenes.py', 'tests/sim/drop_scenes.py',
        'tests/sim/material_scenes.py', 'tests/sim/mountain_scenes.py',
        'tests/sim/runner.py', 'tests/sim/t287_scenes.py',
        'tests/motion_nav/test_exploration_driver.py'))
    cli = ROOT / 'scripts/exploration_fabric_cli.py'
    if cli.exists():
        paths.add(cli)
    return {path.relative_to(ROOT).as_posix(): hashlib.sha256(path.read_bytes()).hexdigest()
            for path in sorted(paths)}


def legacy_maze_scene(name):
    """Load one legacy layout exactly as the exploration gauge does."""
    from scripts.exploration_gauge import _replay_modules, scene_catalog
    legacy, _ = _replay_modules()
    _, path = scene_catalog()[name]
    layout, scene, start, goal, _ = legacy.load_maze(path)
    return scene, start, goal, layout['proposed_initial_pose'].get('yaw', 0.)


def simulation_scene(name):
    """Reuse the simulation definitions, including T190's original corner."""
    from scripts.exploration_fabric_cli import LEGACY_EXTRA_MAZES
    from tests.sim.material_scenes import (
        MATERIAL_SWAPS, VEGETATION, VEGETATION_BARE, material_swap, vegetation_scene,
    )
    if name in D156_SCENE_NAMES:
        return d156_scene(name)[:3]
    if name in D169_EXPLORATION_SCENE_NAMES:
        return d169_exploration_scene(name)[:3]
    if name in MOUNTAIN_SCENE_NAMES:
        return mountain_scene(name)[:3]
    if name in T326_SCENE_NAMES:
        return hidden_material_scene(name)[:3]
    if name in T327_SCENE_NAMES:
        return thin_snow_scene(name)[:3]
    if name in MATERIAL_SWAPS:
        baseline, material = MATERIAL_SWAPS[name]
        scene, start, goal = simulation_scene(baseline)
        return material_swap(scene, material), start, goal
    if name in (VEGETATION, VEGETATION_BARE):
        return vegetation_scene(covered=name == VEGETATION)
    if name in DROP_SCENE_NAMES:
        case = drop_scenario(name)
        return case.scene, case.start, case.goal
    if name in LEGACY_EXTRA_MAZES:
        return legacy_maze_scene(name)[:3]
    if name == 'corner':
        from tests.motion_nav.test_exploration_driver import _corner
        return _corner()
    if name in MAZE_NAMES:
        return maze_scene(name)
    factories = {'dead-end': dead_end_scene, 'long-dead-end-45': lambda: long_dead_end_scene(45),
                 'far-corridor-60': lambda: far_corridor_scene(60),
                 'yard-64': lambda: open_yard_scene(64),
                 'scatter-5-s1': lambda: scatter_scene(5, 1),
                 'long-wall': long_wall_scene, 'u-trap': u_trap_scene}
    if name not in factories:
        raise ValueError(f'unknown exploration scene: {name}')
    return factories[name]()


def _fill(low, high, material):
    return tuple('fill ' + ' '.join(map(str, (*r['low'], *r['high'])))
                 + f' {material} replace' for r in _fill_rows('fixture', material, low, high))


def _solid_runs(solids):
    # Merge each X row. This covers every block but avoids thousands of commands.
    groups = {}
    for (x, y, z), material in solids.items():
        groups.setdefault((y, z, material), []).append(x)
    for (y, z, material), xs in sorted(groups.items()):
        ordered = sorted(xs)
        low = previous = ordered[0]
        for x in ordered[1:]:
            if x != previous + 1:
                yield (low, y, z), (previous, y, z), material
                low = x
            previous = x
        yield (low, y, z), (previous, y, z), material


@dataclass(frozen=True)
class ExplorationFixture:
    name: str
    scene: Scene
    start: tuple
    goal: tuple
    yaw_degrees: float
    staging: tuple
    bounds: tuple
    load_bounds: tuple
    forceload_chunks: int
    build_commands: tuple
    samples: tuple
    offset: tuple
    padding: int = 16


def build_fixture(name, index=0, *, offset=None):
    from scripts.exploration_fabric_cli import LEGACY_EXTRA_MAZES
    if name in D156_SCENE_NAMES:
        source, start, goal, yaw = d156_scene(name)
        return build_fixture_from_scene(name, source, start, goal, index, offset=offset,
                                        yaw_degrees=yaw)
    if name in D169_EXPLORATION_SCENE_NAMES:
        source, start, goal, yaw = d169_exploration_scene(name)
        return build_fixture_from_scene(name, source, start, goal, index, offset=offset,
                                        yaw_degrees=yaw)
    if name in MOUNTAIN_SCENE_NAMES:
        source, start, goal, yaw = mountain_scene(name)
        return build_fixture_from_scene(name, source, start, goal, index, offset=offset,
                                        yaw_degrees=yaw)
    if name in T326_SCENE_NAMES:
        source, start, goal, yaw = hidden_material_scene(name)
        return build_fixture_from_scene(name, source, start, goal, index, offset=offset,
                                        yaw_degrees=yaw)
    if name in LEGACY_EXTRA_MAZES:
        source, start, goal, yaw = legacy_maze_scene(name)
        return build_fixture_from_scene(name, source, start, goal, index, offset=offset,
                                        yaw_degrees=yaw)
    source, start, goal = simulation_scene(name)
    return build_fixture_from_scene(name, source, start, goal, index, offset=offset)


def build_fixture_from_scene(name, source, start, goal, index=0, *, offset=None,
                             yaw_degrees=0.):
    """Apply the actual Fabric floor, air bounds and wall-end construction."""
    source = source.with_floor()
    offset = (4096 + 512 * index, 96, 4096) if offset is None else offset
    move = lambda point: tuple(point[i] + offset[i] for i in range(3))
    (x0, x1), (y0, y1), (z0, z1) = source.volume
    floor_y = y0 + offset[1]
    low, high = move((x0-16, y0-2, z0-16)), move((x1+16, y1+8, z1+16))
    solids = {move(point): block for point, block in source.solids.items()}
    for x in range(low[0], high[0]+1):
        for z in range(low[2], high[2]+1):
            for y in range(floor_y-2, floor_y+1):
                solids.setdefault((x, y, z), 'minecraft:stone')
    if name == 'long-wall':
        # The padded floor must not create a second opening beside the goal.
        wall = [(point, material) for point, material in source.solids.items() if point[1] > y0]
        end = max(point[2] for point, _ in wall)
        for (x, y, z), material in wall:
            if z == end:
                for next_z in range(end + 1, high[2] - offset[2] + 1):
                    solids[move((x, y, next_z))] = material
    bounds = tuple((low[i], high[i]) for i in range(3))
    scene = Scene(solids, bounds)
    staging = (float(low[0]-80)+.5, float(floor_y+1), float(low[2]-80)+.5)
    load = (math.floor(staging[0])-2, math.floor(staging[2])-2, high[0], high[2])
    chunks = (load[2]//16-load[0]//16+1)*(load[3]//16-load[1]//16+1)
    if chunks > 256:
        raise ValueError(f'fixture needs {chunks} forceload chunks, maximum 256')
    commands = [*_fill(low, high, 'minecraft:air')]
    for first, last, material in _solid_runs(solids):
        commands.extend(_fill(first, last, material))
    # Deterministic stratified samples: every material and height, open air,
    # floor corners, wall ends and the support/headroom at both task endpoints.
    strata = {}
    for point, material in sorted(solids.items()):
        strata.setdefault((point[1], material), []).append(point)
    samples = {}
    for (_, material), points in strata.items():
        stride = max(1, len(points)//24)
        for point in points[::stride][:24] + points[-1:]:
            samples[point] = material
    for point in (move(start), move(goal)):
        x, y, z = map(math.floor, point)
        for position in ((x, y-1, z), (x, y, z), (x, y+1, z)):
            samples[position] = solids.get(position, 'minecraft:air')
    for x in (low[0], high[0]):
        for z in (low[2], high[2]):
            samples[x, floor_y, z] = 'minecraft:stone'
            samples[x, floor_y+1, z] = 'minecraft:air'
    return ExplorationFixture(name, scene, move(start), move(goal), yaw_degrees, staging,
                              bounds, load, chunks, tuple(commands), tuple(sorted(samples.items())), offset)


def slab_substrate_knowledge(fixture, world, position):
    """Sample the actor's map beneath nearby fixture slabs, for trace comparison."""
    cx, _, cz = map(math.floor, position)
    y = 63 + fixture.offset[1]
    return [
        dict(position=(x, y, z), knowledge=world.cell((x, y, z)).knowledge.value)
        for x in range(cx - 1, cx + 2)
        for z in range(cz - 1, cz + 2)
        if fixture.scene.solids.get((x, y + 1, z)) == 'minecraft:smooth_stone_slab[type=bottom]'
    ]


def thin_cover_knowledge(scene, world, position, *, support_y=63):
    """Trace nearby fixture covers alongside the actor's observed geometry."""
    cx, _, cz = map(math.floor, position)
    samples = []
    for x in range(cx - 1, cx + 2):
        for z in range(cz - 1, cz + 2):
            support_position = (x, support_y, z)
            cover_position = (x, support_y + 1, z)
            state = scene.solids.get(cover_position, '')
            if not (state.startswith('minecraft:snow[') or state == 'minecraft:white_carpet'):
                continue
            cover, support = world.cell(cover_position), world.cell(support_position)
            samples.append(dict(
                position=cover_position, fixture_state=state,
                knowledge=cover.knowledge.value,
                collision_top=(None if cover.block is None else
                               max((box.max_y for box in cover.block.boxes), default=0.)),
                support_position=support_position, support_knowledge=support.knowledge.value,
                support_material=None if support.block is None else support.block.material_key,
            ))
    return samples


def knowledge_audit(world, fixture):
    """Read only: enumerate existing owner sections, never import fixture facts."""
    points = [] if world is None else [p for section in world._sections.values() for p in section]
    local = [p for p in points if all(lo <= value <= hi for value, (lo, hi) in zip(p, fixture.bounds))]
    limits = lambda values: (None if not values else
                             [[min(p[i] for p in values), max(p[i] for p in values)] for i in range(3)])
    return dict(method='512_block_scene_isolation', global_known_count=len(points),
                global_bounds=limits(points), scene_known_count=len(local), scene_bounds=limits(local),
                fixture_bounds=fixture.bounds, empty=not local,
                scope='new scene including 16-block perimeter; global historical facts remain')


def _pose_matches(body, position, yaw_degrees):
    angle = (math.degrees(body.yaw_radians)-yaw_degrees+180.) % 360. - 180.
    return (math.dist(body.position, position) < .08 and body.is_on_ground
            and abs(angle) < 2. and abs(body.pitch_radians) < math.radians(2.))


def wait_for_pose(runtime, position, yaw, observe, deadline_ns):
    # A persistent state predicate across updated observations, not a transient
    # teleport message. Two consecutive fresh frames establish settled support.
    stable, previous_tick = 0, None
    while time.perf_counter_ns() < deadline_ns:
        observe()
        body = runtime.navigation_observation_adapter.latest_frame.body
        perception = runtime.observation.perception.value
        visible = (() if perception is None else [block for block in perception.blocks
                   if math.hypot(block.position[0]-position[0], block.position[2]-position[2]) <= 16.])
        if body.movement_tick_id != previous_tick:
            stable = stable + 1 if _pose_matches(body, position, yaw) and visible else 0
            previous_tick = body.movement_tick_id
        if stable >= 2:
            return dict(position=body.position, movement_tick=body.movement_tick_id,
                        observation_sequence=body.sequence_id, yaw_degrees=math.degrees(body.yaw_radians),
                        on_ground=body.is_on_ground, fresh_stable_frames=stable,
                        visible_nearby_blocks=len(visible))
    raise TimeoutError('fixture pose did not settle with updated observations')


class ConsoleFixtureVerifier:
    """Read durable server-console replies; nothing enters Runtime knowledge."""
    def __init__(self, path, writer):
        self.path, self.writer = Path(path), writer

    def __call__(self, fixture, observe, deadline_ns):
        token = 'T193_' + uuid.uuid4().hex
        offset = self.path.stat().st_size if self.path.exists() else 0
        commands = []
        for index, (position, material) in enumerate(fixture.samples):
            xyz = ' '.join(map(str, position))
            commands.extend((f'execute if block {xyz} {material} run say {token}:ok:{index}',
                             f'execute unless block {xyz} {material} run say {token}:bad:{index}'))
        commands.append(f'say {token}:done')
        self.writer(tuple(commands))
        text = ''
        while time.perf_counter_ns() < deadline_ns:
            if self.path.exists():
                with self.path.open('rb') as stream:
                    stream.seek(offset)
                    text = stream.read().decode('utf8', errors='replace')
            if token + ':done' in text:
                break
            observe()
        good = [i for i in range(len(fixture.samples)) if f'{token}:ok:{i}\n' in text
                or f'{token}:ok:{i}\r' in text]
        bad = [i for i in range(len(fixture.samples)) if f'{token}:bad:{i}\n' in text
               or f'{token}:bad:{i}\r' in text]
        missing = sorted(set(range(len(fixture.samples)))-set(good)-set(bad))
        return dict(passed=not bad and not missing and token+':done' in text,
                    method='server_execute_if_block_persistent_console', sample_count=len(fixture.samples),
                    matched=len(good), mismatches=[dict(index=i, position=fixture.samples[i][0],
                        expected=fixture.samples[i][1]) for i in bad], missing_indices=missing,
                    token=token, console_path=str(self.path), console_offset=offset)


def percentiles(values):
    ordered = sorted(values)
    at = lambda q: None if not ordered else ordered[max(0, math.ceil(q*len(ordered))-1)]
    return dict(sample_count=len(ordered), p50=at(.5), p95=at(.95), p99=at(.99),
                maximum=None if not ordered else ordered[-1])


def _plain(value):
    """JSON-safe copy of a gate event (dicts, sequences, numbers, strings)."""
    if is_dataclass(value) and not isinstance(value, type):
        return _plain(asdict(value))
    if isinstance(value, dict):
        return {str(key): _plain(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [_plain(item) for item in value]
    if isinstance(value, (int, float, str, bool)) or value is None:
        return value
    return str(value)


def suggested_route_record(route):
    """The explorer's suggested route as the viewer needs it: known and optimistic polylines."""
    if route is None:
        return None
    return dict(mode='direct' if route.direct else 'search',
                known=[[p[0], p[2]] for p in route.known],
                opt=[[p[0], p[2]] for p in route.optimistic], cost=route.length,
                search_failed=route.search_failed, gate_won=route.gate_won)


def route_points(route):
    if route is None:
        return ()
    paths = ([route.fixed_route] if route.fixed_route is not None else
             [action.fixed_route for action in route.action_route.actions if hasattr(action, 'fixed_route')])
    return tuple((point.x, point.y, point.z) for path in paths for point in path.points)


def segment_geometry(action):
    """Describe one executable action for an event record."""
    from mc2p.motion_nav.actions.registry import action_spec

    spec = action_spec(action)
    if hasattr(action, 'fixed_route'):
        points = tuple((p.x, p.y, p.z) for p in action.fixed_route.points)
    elif hasattr(action, 'start_surface'):
        points = (action.start_surface.position, action.end_surface.position)
    else:
        points = (spec.solve_geometry(action, None).start,
                  spec.following_motion_base_position(action))
    mode = None if action.transition is None else action.transition.mode.value
    entry, _ = spec.route_entry_window(action)
    return dict(kind=spec.kind_name, points=points, mode=mode,
                profile_id=None if entry is None else entry.profile_id)


def _segments(rows, predicate, minimum, *, tick_key='movement_tick'):
    segments, active, previous = [], [], None
    def tick_of(row):
        return row.get(tick_key, row['movement_tick'])

    def finish():
        if len(active) >= minimum:
            segments.append(dict(start_tick=tick_of(active[0]),
                                 end_tick=tick_of(active[-1]), ticks=len(active)))
        active.clear()
    for row in rows:
        tick = tick_of(row)
        if previous is not None and tick != previous+1:
            finish()
        if (tick_key == 'loop_tick' or row.get('tick_delta', 1) == 1) and predicate(row):
            active.append(row)
        else:
            finish()
        previous = tick
    finish()
    return dict(count=len(segments), ticks=sum(s['ticks'] for s in segments),
                longest=max((s['ticks'] for s in segments), default=0), segments=segments)


def route_backtracks(rows, start):
    """Count a new route that points against the body's last two displacements."""
    seen, count = set(), 0
    for i, row in enumerate(rows):
        if 'route_id' not in row:
            return None
        route_id = row['route_id']
        if route_id is None or route_id in seen:
            continue
        seen.add(route_id)
        if i < 1:
            continue
        old = start if i == 1 else rows[i - 2]['position']
        body = row['position']
        dx, dz = body[0] - old[0], body[2] - old[2]
        length = math.hypot(dx, dz)
        if length < .08 - 1.e-12:
            continue
        points = row.get('route_points') or ()
        second = row.get('route_second_point', points[1] if len(points) > 1 else None)
        if second is None:
            return None
        ex, ez = second[0] - body[0], second[2] - body[2]
        direction_length = math.hypot(ex, ez)
        if direction_length and (dx * ex + dz * ez) / (length * direction_length) < -.5 - 1.e-12:
            count += 1
    return count


def _stuck_segments(frames):
    previous = None

    def quiet(row):
        nonlocal previous
        basis = row.get('navigation_goal_revision'), row.get('search_submitted')
        submitted = previous is not None and basis != previous
        previous = basis
        return (row.get('exploration_state') == 'exploring' and row['displacement'] <= 1.e-6
                and row.get('search_pending') is False and not row.get('planning_in_progress')
                and not submitted)

    return _segments(frames, quiet, 40, tick_key='loop_tick')


def movement_metrics(rows, *, start=None, goal=None):
    frames = [r for r in rows if r.get('phase') == 'exploration']
    rows = [r for r in frames if r.get('tick_delta', 1) > 0]
    moving = [i for i, r in enumerate(rows) if r['displacement'] > 1e-6]
    interior = [] if not moving else rows[moving[0]:moving[-1]+1]
    cruising = [i for i, row in enumerate(rows) if row['displacement']/row.get('tick_delta', 1) >= .108]
    slow_scope = [] if not cruising else rows[cruising[0]:cruising[-1]+1]
    angles, directions = [], []
    segment_dx = segment_dz = segment_length = 0.
    segment_heading = None
    for row in rows:
        dx = row['position'][0]-row['pre_position'][0]
        dz = row['position'][2]-row['pre_position'][2]
        if math.hypot(dx, dz) > 1e-6:
            heading = math.atan2(-dx, dz)
            angles.append(abs(math.degrees((row['yaw_radians']-heading+math.pi)%(2*math.pi)-math.pi)))
            direction = math.atan2(dz, dx)
            # Consecutive headings within 30 degrees form one direction run.
            # Ignore runs shorter than half a block when comparing reversals.
            if (segment_heading is not None
                    and abs((direction-segment_heading+math.pi)%(2*math.pi)-math.pi) > math.pi/6):
                if segment_length >= .5:
                    directions.append(math.atan2(segment_dz, segment_dx))
                segment_dx = segment_dz = segment_length = 0.
                segment_heading = None
            if segment_heading is None:
                segment_heading = direction
            segment_dx += dx
            segment_dz += dz
            segment_length += math.hypot(dx, dz)
    if segment_length >= .5:
        directions.append(math.atan2(segment_dz, segment_dx))
    reversals = sum(abs((b-a+math.pi)%(2*math.pi)-math.pi) > math.radians(120)
                    for a, b in zip(directions, directions[1:]))
    single_ticks = [r for r in rows if r.get('tick_delta', 1) == 1]
    distance = sum(r['displacement'] for r in rows)
    straight = 0. if start is None or goal is None else math.hypot(goal[0] - start[0], goal[2] - start[2])
    return dict(distance=distance, straight_distance_ratio=distance / straight if straight else None,
                elapsed_ticks=sum(r.get('tick_delta', 1) for r in rows),
                stuck=_stuck_segments(frames), route_backtracks=route_backtracks(
                    rows, rows[0]['pre_position'] if rows else start),
                first_movement_tick=None if not moving else rows[moving[0]]['movement_tick'],
                stalls=_segments(interior, lambda r: r['displacement'] < .03, 2),
                slow_segments=_segments(slow_scope, lambda r: r['displacement'] < .108, 3),
                direction_reversals=reversals,
                sprint_ratio=(None if not single_ticks else
                              sum(r['displacement'] > .24 for r in single_ticks)/len(single_ticks)),
                head_walk_angle_median_degrees=None if not angles else statistics.median(angles),
                pitch_over_45_ratio=(None if not rows else
                                     sum(r['pitch_radians'] > math.pi/4 for r in rows)/len(rows)),
                collision_frames=sum(bool(r['horizontal_collision']) for r in rows),
                observed_single_ticks=len(single_ticks),
                unobserved_ticks=sum(max(0, r.get('tick_delta', 1)-1) for r in rows),
                measurement_scope='observed positions; no invented sub-tick positions across gaps',
                slow_scope='between first and last observed >=0.108 block/tick displacement',
                direction_scope='heading runs within 30 degrees, length >=0.5 block; adjacent turn >120 degrees')


def push_control_comparisons(trials):
    """Compare only observed same-launch, same-scene unpushed controls."""
    for trial in trials:
        if 'push' not in trial:
            continue
        controls = [t for t in trials if t['scene'] == trial['scene'] and 'push' not in t
                    and t.get('outcome') == 'arrived' and t.get('arrival_tick') is not None]
        ticks = [t['arrival_tick']-t['exploration_start_movement_tick'] for t in controls]
        baseline_ticks = statistics.median(ticks) if ticks else None
        baseline_distance = statistics.median([t['distance'] for t in controls]) if controls else None
        elapsed = (None if trial['arrival_tick'] is None else
                   trial['arrival_tick']-trial['exploration_start_movement_tick'])
        trial['push']['control_comparison'] = dict(control_ids=[t['id'] for t in controls],
            baseline_ticks=baseline_ticks, baseline_distance=baseline_distance,
            extra_ticks=None if elapsed is None or baseline_ticks is None else elapsed-baseline_ticks,
            extra_distance=None if baseline_distance is None else trial['distance']-baseline_distance,
            status='same_launch_control' if controls else 'no_same_scene_unpushed_control')


def _summarize_trial_rows(trial, rows, planner, push_probe=None):
    """Finish ordered metrics from disk; scalar statistics were accumulated at write."""
    trial.update(movement_metrics(rows, start=trial.get('start'), goal=trial.get('goal')))
    trial['handoff_delayed_by_inflight_input_count'] = rows.handoff_delayed_by_inflight_input_count
    health = [value for value in (rows.minimum_health, trial.get('initial_health')) if value is not None]
    trial['minimum_health'] = min(health) if health else None
    trial['damage'] = (None if trial.get('initial_health') is None or trial['minimum_health'] is None
                       else max(0., trial['initial_health']-trial['minimum_health']))
    if push_probe is not None:
        trial['damage'] = max((push_probe.event['health']-row['health'] for row in rows), default=0.) \
            if push_probe.event is not None else 0.
        trial['push'] = push_probe.summary(rows, trial)
    trial['delivery_latency'] = delivery_latency_metrics(rows)
    trial['observation_dispatch'] = observation_dispatch_metrics(rows)
    trial['late_input_count'] = len(rows.late_inputs)
    trial['late_neutral_count'] = len(rows.late_neutral)
    trial['missed_input_window_count'] = len(rows.missed_windows)
    trial['delivery_latency']['late_sample_count'] = sum(sample['latency_ticks'] > 1
        for sample in trial['delivery_latency']['samples'])
    trial['engineering_valid'] = trial['outcome'] != 'error' and trial['released'] and not rows.unowned_input
    trial['timings'] = {name: percentiles(values) for name, values in rows.timings.items()}
    finished = [job for job in planner.jobs if job['received_ns'] is not None]
    trial['timings'].update(planner_ms=percentiles([job['elapsed_ms'] for job in finished]),
        planner_ticks=percentiles([job['elapsed_ticks'] for job in finished]))
    trial['timing_scope'] = dict(
        control_frame='explorer.tick, including Runtime observation roundtrip; excludes trace serialization',
        observation_roundtrip='observation.received_at - request_started_at on the controller clock',
        planner='accepted submission until poll_available receives matching work identity; unresolved jobs retained',
        partial_frame_count=rows.partial_frames,
        operations='advance/selection/air durations only in frames where called; per-frame call counts retained')


class MeasuredPlanner:
    def __init__(self, worker, body):
        self.worker, self.body = worker, body
        self.jobs, self.pending, self.received = [], {}, []

    def __getattr__(self, name):
        return getattr(self.worker, name)

    def submit_surface_snapshot(self, *args, **kwargs):
        request = args[3]
        begun, tick = time.perf_counter_ns(), self.body().movement_tick_id
        status = self.worker.submit_surface_snapshot(*args, **kwargs)
        if status:
            record = dict(request_id=request.request_id, identity=str(request.work_identity),
                          submitted_tick=tick, submitted_ns=begun, received_tick=None, received_ns=None)
            self.jobs.append(record)
            self.pending[request.work_identity] = record
        return status

    def poll_available(self):
        results = self.worker.poll_available()
        for result in results:
            record = self.pending.pop(result.work_identity, None)
            if record is not None:
                record.update(received_tick=self.body().movement_tick_id, received_ns=time.perf_counter_ns(),
                              status=result.status.value)
                record.update(elapsed_ticks=record['received_tick']-record['submitted_tick'],
                              elapsed_ms=(record['received_ns']-record['submitted_ns'])/1e6)
                self.received.append(dict(status=result.status.value, reasons=result.reasons,
                                          goal_revision=result.goal_revision, nodes=len(result.path),
                                          information_need=(None if result.information_need is None
                                                            else asdict(result.information_need))))
        return results

    def poll_latest(self):
        values = self.poll_available()
        return values[-1] if values else None

    def is_alive(self):
        return self.worker.is_alive()

    def close(self):
        pass  # Borrowed: the outer runner closes the shared real worker.


def _terrain_change_policy_from_environment():
    prefix = 'MC2P_EXPLORATION_'
    preset = os.environ.get(prefix + 'TERRAIN_CHANGE_PRESET')
    placement_budget = os.environ.get(prefix + 'TERRAIN_CHANGE_BUDGET')
    mining_budget = os.environ.get(prefix + 'MINING_BUDGET')
    allow_place = os.environ.get(prefix + 'ALLOW_PLACE')
    allow_dig = os.environ.get(prefix + 'ALLOW_DIG')
    dig_equiv = os.environ.get(prefix + 'DIG_EQUIV')
    if all(value is None for value in (preset, placement_budget, mining_budget,
                                       allow_place, allow_dig, dig_equiv)):
        return None, None
    placement_equiv = os.environ.get(prefix + 'TERRAIN_CHANGE_EQUIV')
    place_ticks = os.environ.get(prefix + 'PLACE_TICKS')
    detour_factor = os.environ.get(prefix + 'UNKNOWN_DETOUR_FACTOR')
    preset = preset or 'conservative'
    return preset, terrain_change_preset(
        preset,
        allow_place=None if allow_place is None else allow_place == 'true',
        allow_dig=None if allow_dig is None else allow_dig == 'true',
        placement_budget=int(placement_budget or '0') or None,
        mining_budget=int(mining_budget or '0') or None,
        block_cost_equiv_blocks=None if placement_equiv is None else float(placement_equiv),
        place_ticks_per_block=None if place_ticks is None else float(place_ticks),
        dig_equiv_blocks=None if dig_equiv is None else float(dig_equiv),
        unknown_detour_factor=None if detour_factor is None else float(detour_factor),
    )


def _run_exploration_fabric_runtime(runtime, backend, episode, directory, deadline_ns,
                                   fixture_writer, *, trace_owns_diagnostics=False,
                                   scenes=None, scene_timeout_seconds=None, fixture_verifier=None,
                                   explore_pushes=None,
                                   rolling_ground=False,
                                   inject_stall_ms=None, inject_stall_period_s=None,
                                   inject_stall_delay_s=None,
                                   planner_factory=PlannerWorker, motion_factory=MotionSolverWorker,
                                   gc_telemetry,
                                   clock_ns=time.perf_counter_ns):
    if explore_pushes is not None:
        scenes, pushes = list(scenes or []), []
        for spec in explore_pushes:
            push = parse_explore_push(spec)
            pushes.append(dict(push, run_index=len(scenes)))
            scenes.append(push['scene'])
    else:
        pushes = json.loads(os.environ.get('MC2P_EXPLORATION_PUSHES', '[]')) if scenes is None else []
        scenes = json.loads(os.environ.get('MC2P_EXPLORATION_SCENES', '[]')) if scenes is None else scenes
    for push in pushes:
        if (not isinstance(push, dict) or 'spec' not in push or 'run_index' not in push
                or type(push['run_index']) is not int or not 0 <= push['run_index'] < len(scenes)
                or parse_explore_push(push['spec']) != {k: v for k, v in push.items() if k != 'run_index'}
                or scenes[push['run_index']] != push['scene']):
            raise ValueError('invalid exploration push run configuration')
    timeout = (float(os.environ.get('MC2P_EXPLORATION_TIMEOUT_SECONDS', '120'))
               if scene_timeout_seconds is None else scene_timeout_seconds)
    if not isinstance(scenes, (list, tuple)) or not 1 <= len(scenes) <= 5 or any(n not in SCENE_NAMES for n in scenes):
        raise ValueError('select between 1 and 5 known exploration scenes')
    if not math.isfinite(timeout) or not 0 < timeout <= 600:
        raise ValueError('scene timeout must be finite, positive and at most 600 seconds')
    stall_config = stall_configuration(duration_ms=inject_stall_ms, period_s=inject_stall_period_s,
                                       delay_s=inject_stall_delay_s)
    tc_preset, terrain_change_policy = _terrain_change_policy_from_environment()
    tc_empty_hotbar = os.environ.get('MC2P_EXPLORATION_TERRAIN_CHANGE_EMPTY_HOTBAR') == '1'
    client_process = None
    if stall_config['duration_ms']:
        import psutil
        identity = backend.peer_identity_proof
        client_process = psutil.Process(identity['pid'])
        if client_process.create_time() != identity['create_time']:
            raise RuntimeError('client stall injection process identity changed')
    directory = Path(directory)
    directory.mkdir(parents=True, exist_ok=True)
    summary = dict(probe='t193-exploration-fabric', trials=[], sources=_source_hashes(),
                   handoff_delayed_by_inflight_input_count=0,
                   source_hashes_match=False, passed=False, selected_scenes=list(scenes),
                   scene_timeout_seconds=timeout, test_oracle=False, pre_observation=False,
                   action_schema=getattr(backend, 'negotiated_action_schema', None),
                   observation_source=runtime.observation.source_backend,
                   stall_injection_configuration=stall_config,
                   terrain_change_policy=(
                       None if terrain_change_policy is None else dict(
                           asdict(terrain_change_policy),
                           preset=tc_preset,
                           empty_hotbar=tc_empty_hotbar,
                       )
                   ),
                   world_isolation='512 blocks between scenes; no public clear API',
                   timing_clock='perf_counter_ns actual wall time; control clock injectable for simulation')
    diagnostic_rows, previous_fixture = ExplorationDiskRows(), None
    frame_telemetry = StreamingExplorationFrameTelemetry()
    profiles = NavigationSessionProfiles.load(ROOT/'config/motion-navigation')
    profile, task = BehaviorProfileV0(), _task(deadline_ns)
    body = lambda: runtime.navigation_observation_adapter.latest_frame.body
    control_deadline = lambda: min(deadline_ns, clock_ns()+5_000_000_000)
    verifier = fixture_verifier or ConsoleFixtureVerifier(directory.parent/'server-console.log', fixture_writer)

    def diagnostic():
        # The launcher requires exactly one row per observation, fixture frames included.
        sequence = runtime.observation.sequence_id
        if not diagnostic_rows or diagnostic_rows[-1]['observation_sequence_id'] != sequence:
            diagnostic_rows.append(dict(episode_id=episode, observation_sequence_id=sequence,
                                        diagnostics=getattr(backend, 'last_diagnostics', {})))
            frame_telemetry.observe(runtime.observation, backend,
                                    runtime.navigation_observation_adapter)
        gc_telemetry.write(directory)

    diagnostic()

    def observe():
        before = body()
        result = runtime.step(task, profile, control_deadline())
        current = body()
        # Fixture frames may arrive before the client has a movement tick.
        if (current.movement_tick_id is not None and before.movement_tick_id is not None
                and current.movement_tick_id > before.movement_tick_id):
            samples = runtime.input_ledger.samples_between(before.movement_tick_id+1, current.movement_tick_id)
            cadence.observe(samples, current.position, current.movement_tick_id, lambda sequence: None)
        diagnostic()
        if runtime.state is not RuntimeStateV1.READY:
            raise RuntimeError(f'fixture Runtime is {runtime.state.value}')
        if result.report.failure is not None and remote_rejection_can_continue(runtime, result):
            trial['remote_rejections'].append(dict(movement_tick=current.movement_tick_id,
                request_sequence=result.transport_fact.request_sequence_id, reason=str(result.report.failure)))
        elif result.report.failure is not None:
            raise RuntimeError(f'fixture observation failed: {result.report.failure}')

    with (
        closing(planner_factory()) as real_planner,
        closing(motion_factory()) as motion,
        closing(ExplorationSearchWorker()) as search_worker,
    ):
        search_worker.start()
        for index, name in enumerate(scenes):
            push = next((p for p in pushes if p['run_index'] == index), None)
            fixture = build_fixture(name, index)
            identifier = name if scenes.count(name) == 1 else f'{index+1:02d}-{name}'
            trial = dict(id=identifier, scene=name, outcome='error', product_result=None,
                         reason='fixture_not_ready', passed=False, released=True,
                         start=fixture.start, goal=fixture.goal, offset=fixture.offset,
                         padding_blocks=fixture.padding,
                         perimeter_may_be_used=name in {'yard-64', 'scatter-5-s1', 'long-wall', 'u-trap'},
                         forceload_chunks=fixture.forceload_chunks, submissions=[], planner_jobs=[],
                         excluded_count=0, same_task_continuations=0, arrival_tick=None,
                         elapsed_seconds=0., trace_file=f'exploration-{identifier}-frames.jsonl.gz')
            summary['trials'].append(trial)
            cadence, injector = ExplorationClientCadence(), None
            # Before the first sampled tick of a scene the body has no movement tick yet.
            initial_tick = body().movement_tick_id
            initial_sample = None if initial_tick is None else runtime.input_ledger.sample(initial_tick)
            if initial_sample is not None:
                cadence.observe((initial_sample,), body().position, body().movement_tick_id, lambda sequence: None)
            trial['client_stalls'] = cadence.summary()
            trial['remote_rejections'] = []
            trial['stall_injections'] = dict(count=0, total_duration_ms=0., events=[])
            injection_snapshot = dict(movement_tick=body().movement_tick_id,
                                      position=body().position, action_kind=None)
            explorer, started, rows, observation_ticks = None, None, ExplorationTrialRows(), {}
            gate_events_seen = [0]   # gate events already copied into frame rows
            push_probe = None
            planner = MeasuredPlanner(real_planner, body)
            trial['planner_jobs'] = planner.jobs
            timing = dict(search_client_ns=0, air_ns=0, search_client_calls=0, air_calls=0)
            excluded, violations, activity_by_sequence = set(), [], {}
            action_kind_by_sequence = {}
            uncompressed_bytes = 0
            path = directory/trial['trace_file']
            stream = gzip.open(path, 'wt', encoding='utf8', newline='\n')

            def record(row):
                nonlocal uncompressed_bytes
                rows.append(row)
                line = json.dumps(row, ensure_ascii=False, allow_nan=False)+'\n'
                uncompressed_bytes += len(line.encode('utf8'))
                stream.write(line)

            def census(stage):
                adapter = runtime.navigation_observation_adapter
                write_exploration_object_census(directory, dict(
                    fixture=dict(rows=rows, diagnostic_rows=diagnostic_rows,
                        frame_telemetry=frame_telemetry, fixture=fixture,
                        summary=summary, planner_jobs=planner.jobs,
                        planner_received=planner.received,
                        runtime_trace=getattr(runtime, '_trace', None),
                        adapter_probe_timings=getattr(adapter, '_probe_ingest_timings', {}),
                        gc_telemetry=gc_telemetry, observation_ticks=observation_ticks,
                        activity_by_sequence=activity_by_sequence),
                    actor=dict(runtime=runtime, explorer=explorer)), excluded=(backend,),
                    boundaries=dict(actor=(getattr(runtime, '_trace', None),
                        getattr(adapter, '_probe_ingest_timings', None))),
                    metadata=dict(scene=identifier, stage=stage, frames=len(rows),
                        known_cells=adapter._world.known_cell_count,
                        route_submissions=len(trial['submissions']),
                        sampling_rule='scene end only, before explorer/session close; never while the body moves'))

            def timed(original, key):
                def call(*args, **kwargs):
                    begun = time.perf_counter_ns()
                    try:
                        return original(*args, **kwargs)
                    finally:
                        timing[key] += time.perf_counter_ns()-begun
                        timing[key.replace('_ns', '_calls')] += 1
                return call

            original_replace = RuntimeNavigationDriver.replace_goal
            def record_replace(driver, goal_id, revision, goal, now_ns, **kwargs):
                accepted = original_replace(driver, goal_id, revision, goal, now_ns, **kwargs)
                bounds = goal.region.as_tuple()
                navigation_position = tuple((bounds[i] + bounds[i + 3]) / 2 for i in range(3))
                trial['submissions'].append(dict(tick=body().movement_tick_id, revision=revision,
                    target=None if explorer._current is None else str(explorer._current),
                    position=explorer._current_position, navigation_position=navigation_position,
                    accepted=accepted, is_final_goal=goal == explorer.goal,
                    scope_columns=kwargs.get('scope_columns')))
                return accepted

            def tick(phase):
                nonlocal injection_snapshot
                if injector is not None:
                    injector.raise_if_failed()
                before, own_observation = body(), runtime.observation
                if push_probe is not None:
                    if explorer.state not in TERMINAL and not explorer._stop_requested:
                        push_probe.issue(before, rows, route_points(explorer.navigation.session.active_route), phase=phase)
                    world_before = push_probe.before_tick(runtime.snapshot_world_port)
                else:
                    world_before = None
                substrate_before = (
                    slab_substrate_knowledge(
                        fixture, runtime.navigation_observation_adapter.latest_frame.world,
                        before.position,
                    )
                    if name in T326_SCENE_NAMES else ()
                )
                cover_before = (
                    thin_cover_knowledge(
                        fixture.scene, runtime.navigation_observation_adapter.latest_frame.world,
                        before.position, support_y=63 + fixture.offset[1],
                    )
                    if name in T327_SCENE_NAMES else ()
                )
                observation_ticks[own_observation.sequence_id] = before.movement_tick_id
                if hasattr(motion, 'observe_simulated_movement_tick'):
                    motion.observe_simulated_movement_tick(before.movement_tick_id)
                if hasattr(real_planner, 'begin_propose'):
                    real_planner.begin_propose()
                pending_before = explorer.navigation.session.planning_in_progress
                offer_before = explorer.navigation.session._supervisor.last_offer_diagnostic
                handoff = explorer._terrain_handoff
                interaction = None if handoff is None else handoff.active_driver
                interaction_source = None if interaction is None else interaction.source
                mining = handoff is not None and handoff.mining is not None
                for key in timing:
                    timing[key] = 0
                planner.received.clear()
                io_before = runtime.backend_blocking_io_ns_total
                begun = time.perf_counter_ns()
                gc_telemetry.phase = 'control_frame'
                try:
                    result = explorer.tick(profile, control_deadline())
                finally:
                    gc_telemetry.phase = 'outside_control_frame'
                finished = time.perf_counter_ns()
                if interaction_source is None and handoff is not None and handoff.active_driver is not None:
                    interaction_source = handoff.active_driver.source
                    mining = handoff.mining is not None
                current = body()
                if push_probe is not None:
                    push_probe.observe(current, world_before)
                session = explorer.navigation.session
                handoff_delayed = handoff_delayed_by_inflight_input(
                    offer_before, session._supervisor.last_offer_diagnostic, runtime.input_ledger)
                report, diagnostics = session.report, session.diagnostics
                perception = runtime.observation.perception.value
                view = explorer._view
                fd = explorer.navigation.last_frame_diagnostics
                action = None if result is None or result.decision is None else result.decision.action
                basis = None if action is None else action.observation_sequence_id
                if action is not None:
                    if fd.action_request_sequence == action.request_sequence_id:
                        activity_by_sequence[fd.action_request_sequence] = fd.movement_activity
                        action_kind_by_sequence[fd.action_request_sequence] = diagnostics.action_kind
                    elif (interaction_source is not None and any(
                        intent_id.startswith(interaction_source.source_id + '/')
                        for _, intent_id in result.decision.selected_intents
                    )):
                        activity_by_sequence[action.request_sequence_id] = 'block_mining' if mining else 'block_placement'
                        action_kind_by_sequence[action.request_sequence_id] = 'BlockMining' if mining else 'BlockPlacement'
                samples = (() if current.movement_tick_id <= before.movement_tick_id else
                           runtime.input_ledger.samples_between(before.movement_tick_id+1, current.movement_tick_id))
                injection_snapshot = dict(movement_tick=current.movement_tick_id,
                                          position=current.position, action_kind=diagnostics.action_kind)
                client_stalls = cadence.observe(samples, current.position, current.movement_tick_id,
                    lambda sequence: action_kind_by_sequence.get(sequence, diagnostics.action_kind))
                confirmed_rejection = (result is not None and result.report.failure is not None
                                       and remote_rejection_can_continue(runtime, result))
                rejection_event = None
                if confirmed_rejection:
                    rejection_event = dict(movement_tick=current.movement_tick_id,
                        request_sequence=result.transport_fact.request_sequence_id,
                        reason=str(result.report.failure))
                    trial['remote_rejections'].append(rejection_event)
                unowned = [s.movement_tick_id for s in samples
                           if any((s.forward, s.strafe, s.jump, s.sneak, s.sprint))
                           and activity_by_sequence.get(s.request_sequence_id) is None]
                # Preserve D138's distinction: late neutral input moves nothing.
                late, late_neutral = set(), set()
                for sample in samples:
                    entry = (None if sample.request_sequence_id is None else
                             runtime.input_ledger.record(sample.request_sequence_id))
                    if entry is not None and entry.status.value == 'applied_outside_window':
                        active = any((sample.forward, sample.strafe, sample.jump, sample.sneak, sample.sprint))
                        (late if active else late_neutral).add(entry.control_sequence)
                late, late_neutral = sorted(late), sorted(late_neutral)
                if late:
                    violations.extend(late)
                receipt = getattr(getattr(result, 'backend_result', None), 'receipt', None)
                timing_events = [asdict(e) for e in getattr(receipt, 'timing_events', ())]
                route = session.active_route
                points = route_points(route)
                world = runtime.navigation_observation_adapter.latest_frame.world
                unknowns = (() if view is None else tuple(p for p, source in view.questions if source == explorer._current
                              if world.cell(p).knowledge.value == 'unknown'))
                excluded.update(str(p) for p in explorer._excluded)
                displacement = math.hypot(current.position[0]-before.position[0], current.position[2]-before.position[2])
                search_diagnostics = explorer.search_diagnostics
                row = dict(loop_tick=len(rows)+1, phase=phase, movement_tick=current.movement_tick_id,
                    movement_tick_before=before.movement_tick_id, tick_delta=current.movement_tick_id-before.movement_tick_id,
                    observation_sequence=current.sequence_id, position=current.position, pre_position=before.position,
                    handoff_delayed_by_inflight_input=handoff_delayed,
                    velocity=current.velocity_blocks_per_second, velocity_unit='blocks_per_second',
                    horizontal_speed=(None if current.movement_tick_id == before.movement_tick_id else
                                      displacement*20/(current.movement_tick_id-before.movement_tick_id)),
                    displacement=displacement, horizontal_collision=current.horizontal_collision,
                    applied_movement=None if not samples else asdict(samples[-1]), applied_impulses=(),
                    yaw_radians=current.yaw_radians, pitch_radians=current.pitch_radians,
                    on_ground=current.is_on_ground, exploration_state=explorer.state.value,
                    health=current.health_points,
                    exploration_reason=explorer.reason, released=explorer.released,
                    session_state=report.state.value, session_reason=str(report.reason),
                    report_state=report.state.value, report_reason=str(report.reason),
                    session_id=report.session_id, session_terminal=report.terminal, missing_cells=report.missing_cells,
                    driver_state=explorer.navigation.state.value, driver_reason=explorer.navigation.reason,
                    runtime_failure=explorer.navigation.last_runtime_failure,
                    navigation_contract_violation=explorer.navigation.last_contract_violation,
                    goal_revision=diagnostics.goal_revision, navigation_goal_revision=diagnostics.goal_revision,
                    exploration_goal_revision=explorer._revision, source_bound=explorer.navigation.source is not None,
                    planning_in_progress_before=pending_before, planning_in_progress=session.planning_in_progress,
                    planning_results=tuple(planner.received), s=None if explorer._current is None else str(explorer._current),
                    s_position=explorer._current_position, s_unknown=unknowns,
                    submitted=None if explorer._submitted is None else str(explorer._submitted),
                    submitted_position=explorer._submitted_position,
                    excluded=[dict(node=str(node), questions=_plain(cells)) for node, cells in explorer._excluded.items()],
                    watching=[dict(node=str(node), since=v[0], questions=v[1]) for node, v in explorer._watch.items()],
                    same_task_continuations=explorer._generation,
                    search_status=None if view is None else view.status,
                    search_all_known=False if view is None else view.all_known,
                    search_prefix_faces=0 if view is None else len(view.prefix_faces),
                    search_pending=search_diagnostics['pending'],
                    search_submitted=search_diagnostics['submitted'],
                    route_id=diagnostics.route_id, action_kind=diagnostics.action_kind,
                    route_points=points, route_second_point=points[1] if len(points) > 1 else None,
                    active_waits=diagnostics.active_waits,
                    suggested_route=suggested_route_record(explorer._suggested_route),
                    navigation_checkpoint_id=next((gate.gate_id for gate in
                                                   session.checkpoint_snapshot.pending), None),
                    gate_events_new=[_plain(event) for event in explorer.gate_events[gate_events_seen[0]:]],
                    world_sources=(() if perception is None else sorted({s for b in perception.blocks for s in b.sources})),
                    observed_goal_status=None if report.observed_goal_status is None else report.observed_goal_status.value,
                    observed_air_answers=(() if perception is None else [dict(position=a.position, status=a.status)
                                                                        for a in perception.air_query_results]),
                    tick_ns=finished-begun, **timing,
                    observation_roundtrip_ns=(None if result is None else
                        runtime.observation.received_at_monotonic_ns-runtime.observation.request_started_at_monotonic_ns),
                    socket_blocking_ns=runtime.backend_blocking_io_ns_total-io_before,
                    observation_pipeline=getattr(backend, 'last_observation_timing', None),
                    basis_movement_tick=observation_ticks.get(basis),
                    action_request_sequence=None if action is None else fd.action_request_sequence,
                    input_samples=[asdict(s) for s in samples], outside_window_sequences=late,
                    late_neutral_sequences=late_neutral,
                    unowned_active_input_ticks=unowned, client_timing_events=timing_events,
                    client_receipt=None if receipt is None else dict(status=receipt.status, reason=receipt.reason),
                    client_stalls=client_stalls, remote_rejection=rejection_event,
                    observation_to_dispatch_ns=(None if result is None or result.dispatched_monotonic_ns is None
                        else result.dispatched_monotonic_ns-own_observation.received_at_monotonic_ns))
                if name in T326_SCENE_NAMES:
                    row.update(
                        pre_velocity=before.velocity_blocks_per_second,
                        slab_substrate_before=substrate_before,
                        slab_substrate_after=slab_substrate_knowledge(fixture, world, current.position),
                    )
                if name in T327_SCENE_NAMES:
                    row.update(thin_cover_before=cover_before, thin_cover_after=thin_cover_knowledge(
                        fixture.scene, world, current.position, support_y=63 + fixture.offset[1]))
                if name in DROP_SCENE_NAMES:
                    # Attribute sampled input to the request that supplied it, including held input.
                    row['strict_drop_input_ticks'] = [
                        sample.movement_tick_id for sample in samples
                        if (activity_by_sequence.get(sample.request_sequence_id) is not None
                            and action_kind_by_sequence[sample.request_sequence_id] == 'ControlledDropSegment')
                    ]
                record(row)
                gate_events_seen[0] = len(explorer.gate_events)
                diagnostic()
                # No census while the body moves: a full gc.get_objects() walk froze the
                # main thread for 50-76 movement ticks on Fabric (T225 runs 1106T0405).
                if explorer.state is ExplorationState.ARRIVED and trial['arrival_tick'] is None:
                    trial['arrival_tick'] = current.movement_tick_id
                if runtime.state is not RuntimeStateV1.READY:
                    raise RuntimeError(f'Runtime is {runtime.state.value}')
                if result is not None and result.report.failure is not None and not confirmed_rejection:
                    raise RuntimeError(str(result.report.failure))
                if unowned:
                    raise RuntimeError(f'active input has no owning movement activity: {unowned}')

            try:
                trial['knowledge_before'] = knowledge_audit(runtime.snapshot_world_port, fixture)
                if not trial['knowledge_before']['empty']:
                    raise ValueError('new scene already contains known cells')
                if time.perf_counter_ns()+8_000_000_000 >= deadline_ns:
                    raise TimeoutError('insufficient launcher deadline for fixture and release')
                # Move offsite BEFORE touching this or the previous terrain.
                sx, sy, sz = map(math.floor, fixture.staging)
                # Staging support may be created while already there in a simulator;
                # it lies at least 80 blocks beyond the actual terrain perimeter.
                fixture_writer((f'forceload add {sx-2} {sz-2} {sx+2} {sz+2}',
                    *_fill((sx-2, sy-1, sz-2), (sx+2, sy-1, sz+2), 'minecraft:stone'),
                    f'tp MC2PProbe {fixture.staging[0]} {fixture.staging[1]} {fixture.staging[2]} 0 0',
                    'difficulty normal' if push is not None else 'difficulty peaceful',
                    'gamerule doMobSpawning false', 'time set day',
                    'gamerule doDaylightCycle false', 'gamerule doWeatherCycle false', 'weather clear',
                    'gamerule naturalRegeneration false', 'gamemode survival MC2PProbe',
                    'effect give MC2PProbe minecraft:instant_health 1 8 true', 'effect clear MC2PProbe'))
                if terrain_change_policy is not None:
                    hotbar_commands = [
                        'clear MC2PProbe',
                        'item replace entity MC2PProbe hotbar.0 with minecraft:iron_pickaxe 1',
                        'item replace entity MC2PProbe hotbar.2 with minecraft:iron_shovel 1',
                        'item replace entity MC2PProbe hotbar.3 with minecraft:iron_axe 1',
                    ]
                    if terrain_change_policy.placement is not None and not tc_empty_hotbar:
                        hotbar_commands.extend((
                            'item replace entity MC2PProbe hotbar.1 with minecraft:cobblestone 64',
                            'item replace entity MC2PProbe hotbar.8 with minecraft:dirt 64',
                        ))
                    fixture_writer(tuple(hotbar_commands))
                if push is not None:
                    fixture_writer((D142_PUSH_CLEANUP,))
                    if push['method'] == 'damage-resist':
                        fixture_writer(('effect give MC2PProbe minecraft:resistance 600 4 true',))
                trial['staging_pose'] = wait_for_pose(runtime, fixture.staging, 0., observe,
                    min(deadline_ns-5_000_000_000, time.perf_counter_ns()+20_000_000_000))
                if previous_fixture is not None:
                    old_low = tuple(b[0] for b in previous_fixture.bounds)
                    old_high = tuple(b[1] for b in previous_fixture.bounds)
                    ox, oy, oz = map(math.floor, previous_fixture.staging)
                    fixture_writer((*_fill(old_low, old_high, 'minecraft:air'),
                        *_fill((ox-2, oy-1, oz-2), (ox+2, oy-1, oz+2), 'minecraft:air'),
                        'forceload remove ' + ' '.join(map(str, previous_fixture.load_bounds))))
                fixture_writer(('forceload add ' + ' '.join(map(str, fixture.load_bounds)),))
                fixture_writer(fixture.build_commands)
                previous_fixture = fixture
                trial['fixture_verification'] = verifier(fixture, observe,
                    min(deadline_ns-5_000_000_000, time.perf_counter_ns()+30_000_000_000))
                if not trial['fixture_verification']['passed']:
                    raise ValueError('fixture terrain verification failed')
                trial['knowledge_after_build'] = knowledge_audit(runtime.snapshot_world_port, fixture)
                if not trial['knowledge_after_build']['empty']:
                    raise ValueError('scene observed before teleport to start')
                fixture_writer((f'tp MC2PProbe {fixture.start[0]} {fixture.start[1]} {fixture.start[2]} {fixture.yaw_degrees} 0',))
                trial['start_pose'] = wait_for_pose(runtime, fixture.start, fixture.yaw_degrees, observe,
                    min(deadline_ns-5_000_000_000, time.perf_counter_ns()+20_000_000_000))
                trial['knowledge_at_start'] = knowledge_audit(runtime.snapshot_world_port, fixture)
                target = tuple(map(math.floor, fixture.goal))
                target_cells = [(target[0], target[1]+dy, target[2]) for dy in (-1, 0, 1)]
                world = runtime.navigation_observation_adapter.latest_frame.world
                trial['goal_known_at_start'] = [p for p in target_cells if world.cell(p).knowledge.value != 'unknown']
                if trial['goal_known_at_start'] and name not in GOAL_VISIBLE_AT_START_SCENES:
                    raise ValueError('goal support or body cells are already visible from the start')
                admitter = RouteAdmitter(rolling_ground=rolling_ground)
                session = NavigationSession(f'explore-{index}-{name}', profiles, planner_worker=planner,
                    owns_planner_worker=False, motion_worker=motion,
                    route_admitter=admitter,
                    observation_adapter=runtime.navigation_observation_adapter, clock_ns=clock_ns)
                explorer = ExplorationDriver(RuntimeNavigationDriver(runtime, session, clock_ns=clock_ns),
                    task_id=f'explore-{index}', goal_id=name, goal=_goal(fixture.goal), profiles=profiles,
                    clock_ns=clock_ns, search_worker=search_worker,
                    terrain_change_policy=terrain_change_policy)
                # Only an explicitly selected push may write commands after start.
                with ExitStack() as instrumentation:
                    instrumentation.enter_context(patch.object(ExplorationSearchClient, 'observe',
                        timed(ExplorationSearchClient.observe, 'search_client_ns')))
                    instrumentation.enter_context(patch.object(ExplorationDriver, '_request_air',
                        timed(ExplorationDriver._request_air, 'air_ns')))
                    instrumentation.enter_context(patch.object(RuntimeNavigationDriver, 'replace_goal', record_replace))
                    started = time.perf_counter_ns()
                    end = min(started+int(timeout*1e9), deadline_ns-5_000_000_000)
                    trial['initial_health'] = body().health_points
                    explorer.start(clock_ns())
                    trial['exploration_start_movement_tick'] = body().movement_tick_id
                    injection_snapshot = dict(movement_tick=body().movement_tick_id,
                                              position=body().position, action_kind=session.diagnostics.action_kind)
                    if client_process is not None:
                        injector = ExplorationStallInjector(client_process, stall_config['duration_ms'],
                            stall_config['period_s'], stall_config['delay_s'], lambda: injection_snapshot)
                        injector.start()
                    if push is not None:
                        push_probe = ExplorationPushProbe(push, fixture_writer, body().movement_tick_id)
                        trial['push_environment'] = dict(difficulty='normal', naturalRegeneration=False,
                            damage_source='minecraft:marker', resistance=push['method'] == 'damage-resist')
                    timed_out = False
                    while not explorer.released:
                        if time.perf_counter_ns() >= end and not timed_out and explorer.state not in TERMINAL:
                            timed_out = True
                            if injector is not None:
                                injector.close()
                            explorer.stop('scene_wall_clock_timeout')
                        if time.perf_counter_ns() >= deadline_ns:
                            raise TimeoutError('input release exceeded launcher deadline')
                        tick('cleanup' if explorer._stop_requested else 'exploration')
                        if injector is not None and explorer.state in TERMINAL:
                            injector.close()
                    trial.update(outcome='timeout' if timed_out else explorer.state.value,
                                 product_result='timeout' if timed_out else explorer.state.value,
                                 reason=explorer.reason)
            except Exception as error:
                if injector is not None:
                    injector.close()
                trial.update(outcome='error' if started is None else 'failed',
                             product_result=None if started is None else 'failed',
                             reason=f'{type(error).__name__}: {error}',
                             exception=dict(type=type(error).__name__, message=str(error),
                                            traceback=traceback.format_exc()))
                write_json_atomic(directory/'exploration-summary.json', summary)
            finally:
                if injector is not None:
                    injector.close()
                    trial['stall_injections'] = injector.summary()
                    if injector.error is not None:
                        trial.update(outcome='failed', product_result='failed',
                                     reason=f'client stall injection failed: {injector.error}')
                if explorer is not None:
                    try:
                        explorer.stop('exploration_probe_exception' if 'exception' in trial else trial['reason'])
                        while not explorer.released and time.perf_counter_ns() < deadline_ns:
                            tick('cleanup')
                    except Exception as error:
                        trial['release_error'] = f'{type(error).__name__}: {error}'
                        trial['release_exception'] = dict(type=type(error).__name__, message=str(error),
                                                         traceback=traceback.format_exc())
                        write_json_atomic(directory/'exploration-summary.json', summary)
                    trial.update(released=explorer.released, same_task_continuations=explorer._generation,
                                 confirmed_placements=explorer.confirmed_placements,
                                 remaining_placement_budget=explorer.remaining_placement_budget,
                                 confirmed_minings=explorer.confirmed_minings,
                                 remaining_mining_budget=explorer.remaining_mining_budget)
                    trial['search_diagnostics'] = _plain(explorer.search_diagnostics)
                    census('end')
                    try:
                        explorer.close()
                        explorer.navigation.session.close()
                    except Exception as error:
                        trial['session_close_exception'] = dict(type=type(error).__name__, message=str(error),
                                                               traceback=traceback.format_exc())
                        trial['released'] = False
                        write_json_atomic(directory/'exploration-summary.json', summary)
                stream.close()
                trial.update(elapsed_seconds=0. if started is None else (time.perf_counter_ns()-started)/1e9,
                             final_position=body().position, excluded_count=len(excluded),
                             submission_count=sum(s['accepted'] for s in trial['submissions']))
                _summarize_trial_rows(trial, rows, planner, push_probe)
                trial['client_stalls'] = cadence.summary()
                _summarize_client_stalls(summary)
                summary['handoff_delayed_by_inflight_input_count'] = sum(
                    item.get('handoff_delayed_by_inflight_input_count', 0) for item in summary['trials'])
                rows.close()
                trial['passed'] = trial['engineering_valid'] and trial['outcome'] == 'arrived'
                trial['trace_bytes'] = path.stat().st_size
                trial['trace_uncompressed_bytes'] = uncompressed_bytes
                trial['trace_over_20_mb'] = max(trial['trace_bytes'], uncompressed_bytes) > 20*1024*1024
                if trial['trace_over_20_mb']:
                    trial['trace_size_note'] = 'Complete success/failure trace retained; see compressed and uncompressed byte counts.'
                summary['sources_after'] = _source_hashes()
                push_control_comparisons(summary['trials'])
                summary['source_hashes_match'] = summary['sources'] == summary['sources_after']
                summary['passed'] = len(summary['trials']) == len(scenes) and all(t['passed'] for t in summary['trials']) \
                    and summary['source_hashes_match']
                write_json_atomic(directory/'exploration-summary.json', summary)
            if not trial['released']:
                summary['stop_reason'] = 'input_source_not_released'
                break
    summary['sources_after'] = _source_hashes()
    summary['source_hashes_match'] = summary['sources'] == summary['sources_after']
    summary['passed'] = summary['passed'] and summary['source_hashes_match']
    write_json_atomic(directory/'exploration-summary.json', summary)
    checks = [dict(name=t['id'], passed=t['passed']) for t in summary['trials']]
    checks.append(dict(name='exploration_source_hashes_unchanged', passed=summary['source_hashes_match']))
    frame_telemetry.write(directory)
    return summary, diagnostic_rows, checks


def run_exploration_fabric_runtime(runtime, backend, episode, directory, *args, **kwargs):
    """Run the probe with the launcher's `--explore-set` module overrides applied."""
    from scripts.exploration_gauge import _override
    path = Path(directory)/'exploration-summary.json'
    gc_telemetry = ExplorationGCTelemetry()
    gc.callbacks.append(gc_telemetry.callback)
    try:
        overrides = json.loads(os.environ.get('MC2P_EXPLORATION_OVERRIDES', '[]'))
        if not isinstance(overrides, list) or any(type(item) is not str for item in overrides):
            raise ValueError('invalid exploration override configuration')
        with ExitStack() as stack:
            for assignment in overrides:
                _override(stack, assignment)
            summary, diagnostic_rows, checks = _run_exploration_fabric_runtime(
                runtime, backend, episode, directory, *args, gc_telemetry=gc_telemetry, **kwargs)
        summary['overrides'] = overrides
        write_json_atomic(path, summary)
        return summary, diagnostic_rows, checks
    except BaseException as error:
        exception = dict(type=type(error).__name__, message=str(error), traceback=traceback.format_exc())
        saved = json.loads(path.read_text(encoding='utf-8')) if path.is_file() else {}
        saved.update(passed=False, exception=exception)
        write_json_atomic(path, saved)
        raise
    finally:
        gc.callbacks.remove(gc_telemetry.callback)
        gc_telemetry.write(directory)
