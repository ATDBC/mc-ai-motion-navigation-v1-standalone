"""T194 exploration push matrix; fixture-only impulses, current search worker diagnostics.

Run with the project Python: scripts/exploration_push_gauge.py --jobs 8.
No game is launched and no actor code is modified.
"""
from __future__ import annotations

import argparse
from collections import Counter, defaultdict
from concurrent.futures import ProcessPoolExecutor, as_completed
from dataclasses import asdict
import gzip
import hashlib
import json
import math
from pathlib import Path
import statistics
import sys
import time
import traceback
from types import SimpleNamespace
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from scripts.exploration_fabric_runtime import simulation_scene, route_points
from scripts.exploration_push_metrics import classify_landing, relative_push_direction, push_metrics
from mc2p.motion_nav.navigation_session import NavigationSession
from mc2p.skills.exploration_driver import ExplorationDriver
from mc2p.skills.navigation_session_driver import RuntimeNavigationDriver
from tests.sim.explore_runner import run_exploration
from tests.sim.native_vision import NativeVisionBackend

SCENES = ('corner', 'maze_02', 'maze_05', 'dead-end', 'far-corridor-60',
          'yard-64', 'scatter-5-s1', 'u-trap')
DIRECTIONS = ('fwd', 'back', 'left', 'right')
LEVELS = {'light': (.15, 0.), 'knock': (.4, .36), 'knock2': (.4, .36)}


class GaugeObservationLimit(RuntimeError):
    """Recording bound, including a terminal driver that never releases."""


def write_json(path, value):
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open('w', encoding='utf-8', newline='\n') as stream:
        json.dump(value, stream, ensure_ascii=False, indent=2, default=asdict)
        stream.write('\n')


def continuation_snapshot(session):
    """Mirror every None guard, without changing the production implementation."""
    ledger, risk = session._retry_ledger, session._risk_ledger
    from mc2p.motion_nav.motion_risk import RiskActionState
    tests = dict(not_terminal=not session.report.terminal, closed=session._closed,
                 source_present=session._source is not None,
                 ledger_missing=ledger is None, risk_missing=risk is None,
                 ledger_cannot_resume=ledger is not None and (
                     ledger._limit_status.value != 'allowed'
                     or ledger.active_recovery_id is not None or bool(ledger.active_waits())),
                 active_recovery=ledger is not None and ledger.active_recovery_id is not None,
                 active_waits=ledger is not None and bool(ledger.active_waits()),
                 risk_held=risk is not None and risk.held_points > 1e-9,
                 risk_action_unsettled=risk is not None and any(
                     a.state is not RiskActionState.SETTLED for a in risk.snapshot_actions()),
                 retained_route=session._supervisor.route is not None,
                 edge_probe=session._edge_probe is not None)
    return dict(guards=tests, rejected_by=[key for key, value in tests.items() if value],
                ledger_limit_status=None if ledger is None else str(ledger._limit_status),
                ledger_demand_state=None if ledger is None else str(ledger._demand_state),
                active_recovery_id=None if ledger is None else ledger.active_recovery_id,
                waits=None if ledger is None else list(ledger.active_waits()),
                held_points=None if risk is None else risk.held_points)


class WalkingImpulse:
    """Backend event callback, also records the pre-observation landing evidence."""
    def __init__(self, config, actor):
        self.config, self.actor = config, actor
        self.first = None
        self.history, self.pushes = [], []

    def observe(self, tick, previous, next_state, *, enabled=True):
        position = next_state.position
        displacement = math.hypot(position[0]-previous.position[0], position[2]-previous.position[2])
        if self.first is None and displacement > 1e-6:
            self.first = tick
        explorer = self.actor[0] if self.actor else None
        world = None if explorer is None else explorer.navigation.runtime.navigation_observation_adapter.latest_frame.world
        current_row = dict(movement_tick=tick, position=position, pre_position=previous.position,
                           displacement=displacement, yaw_radians=next_state.yaw_radians)
        for push in self.pushes:
            if not push['applied'] or push.get('landing_tick') is not None:
                continue
            push['max_displacement'] = max(push['max_displacement'], math.hypot(
                position[0]-push['position'][0], position[2]-push['position'][2]))
            ix, _, iz = push['impulse']
            magnitude = math.hypot(ix, iz)
            push['max_push_axis_displacement'] = max(push['max_push_axis_displacement'], abs((
                (position[0]-push['position'][0])*ix + (position[2]-push['position'][2])*iz)/magnitude))
            push['collision'] |= next_state.horizontal_collision
            if tick > push['tick'] and next_state.on_ground:
                push.update(landing_tick=tick, landing_position=position,
                            landing=classify_landing(position, world, wall_contact=(
                                push['collision'] and push['max_push_axis_displacement'] < .1)))
        impulse = None
        active = explorer is not None and explorer.state.value in {'ready', 'exploring'}
        if self.first is not None and self.config['level'] != 'control' and active:
            due = self.first + self.config['timing']
            second = self.config['level'] == 'knock2' and tick == due+12
            if tick == due or second:
                if second and self.pushes:
                    impulse = tuple(self.pushes[0]['impulse'])
                else:
                    points = () if explorer is None else route_points(explorer.navigation.session.active_route)
                    dx, dz = relative_push_direction(self.config['direction'], [*self.history, current_row],
                                                    position, points)
                    magnitude, vertical = LEVELS.get(self.config['level'], (self.config.get('magnitude'), .36))
                    impulse = (dx*magnitude, vertical, dz*magnitude)
                self.pushes.append(dict(tick=tick, position=position, before_velocity=next_state.velocity_blocks_per_tick,
                                        impulse=impulse, applied=enabled, landing_tick=None,
                                        max_displacement=0., max_push_axis_displacement=0., collision=False,
                                        wall_contact_rule='horizontal_collision and max absolute push-axis displacement < 0.1 block'))
        self.history.append(current_row)
        return impulse if enabled else None


def classify_result(result, scene):
    if result.result == 'arrived':
        return 'arrived', 'driver ARRIVED'
    x, y, z = result.final_position
    (x0, x1), (y0, y1), (z0, z1) = scene.volume
    if x0 <= x <= x1+1 and z0 <= z <= z1+1 and y >= y0:
        return 'true_failure', 'final body inside flat scene; no evidence of an unsolvable goal'
    # Merely leaving the original bounds does not prove that returning is impossible.
    if y < y0-3:
        return 'expected_failure', 'body fell below scene floor; no supported route back'
    return 'undetermined', 'outside original scene; return feasibility not established'


def run_case(config, output):
    actor, guards, backends, observed, accepted_submissions = [], [], [], [], []
    event = WalkingImpulse(config, actor)
    original_tick = ExplorationDriver.tick
    original_evidence = NavigationSession.same_task_continuation_evidence
    original_replace = RuntimeNavigationDriver.replace_goal
    class PushBackend(NativeVisionBackend):
        def __init__(self, *args, **kwargs):
            super().__init__(*args, **kwargs)
            self.perturbations.event_impulses = event
            backends.append(self)
    def capture_tick(explorer, *args, **kwargs):
        actor[:] = [explorer]
        return original_tick(explorer, *args, **kwargs)
    def evidence(session):
        value = original_evidence(session)
        frame = session._adapter.latest_frame
        snapshot = continuation_snapshot(session)
        guards.append(dict(tick=None if frame is None else frame.body.movement_tick_id,
                           returned_none=value is None, **snapshot))
        return value
    def replace_goal(driver, *args, **kwargs):
        accepted = original_replace(driver, *args, **kwargs)
        if accepted:
            accepted_submissions.append(True)
        return accepted
    def record(row):
        observed.append(row)
        if row['loop_tick'] >= 2600:
            raise GaugeObservationLimit('2600 exploration/release observations exhausted')
    scene, start, goal = simulation_scene(config['scene'])
    begun = time.perf_counter()
    exception = None
    bounded = False
    try:
        with patch.object(ExplorationDriver, 'tick', capture_tick), \
                patch.object(NavigationSession, 'same_task_continuation_evidence', evidence), \
                patch.object(RuntimeNavigationDriver, 'replace_goal', replace_goal):
            result = run_exploration(scene, start, goal, max_ticks=2400, backend_factory=PushBackend,
                                     trace_sink=record)
    except Exception as error:
        exception = traceback.format_exc()
        backend = backends[-1]
        bounded = isinstance(error, GaugeObservationLimit)
        raw = observed[-1] if observed else {}
        result = SimpleNamespace(result=(raw.get('exploration_state') if bounded and raw.get('exploration_state') == 'failed'
                                         else 'timeout' if bounded else 'incomplete'),
            reason=raw.get('exploration_reason') if bounded else f'{type(error).__name__}: {error}',
            arrival_tick=None, driver_arrival_tick=None, total_ticks=backend.movement_tick,
            final_position=backend.state.position, first_movement_tick=event.first,
            trace=observed, distance=sum(r['displacement'] for r in observed),
            submissions=[], same_task_continuations=observed[-1]['same_task_continuations'] if observed else 0)
    category, basis = (classify_result(result, scene) if exception is None or bounded else
                       ('undetermined', 'calculation incomplete; last recorded body is not a terminal outcome'))
    measured = [row for row in result.trace if result.arrival_tick is None or row['movement_tick'] <= result.arrival_tick]
    metrics = push_metrics(measured, event.pushes)
    summary = dict(config=config, result=result.result, reason=result.reason,
                   arrival_tick=result.arrival_tick, total_ticks=result.total_ticks,
                   final_position=result.final_position, classification=category, classification_basis=basis,
                   first_movement_tick=result.first_movement_tick, pushes=event.pushes,
                   driver_arrival_tick=result.driver_arrival_tick,
                   pushed=any(p['applied'] for p in event.pushes), distance=result.distance,
                   planned_push_count=2 if config['level'] == 'knock2' else (0 if config['level'] == 'control' else 1),
                   applied_push_count=sum(p['applied'] for p in event.pushes),
                   submissions=len([s for s in result.submissions if s['accepted']]),
                   same_task_continuations=result.same_task_continuations,
                   metrics=metrics, continuation_checks=guards,
                   wall_seconds=time.perf_counter()-begun,
                   search_diagnostics=getattr(result, 'search_diagnostics', {}))
    summary['exception'] = exception
    summary['measurements_complete'] = exception is None
    if exception is not None:
        summary['submissions'] = len(accepted_submissions)
        summary['last_observed_exploration_state'] = observed[-1]['exploration_state'] if observed else None
        summary['last_observed_released'] = observed[-1]['released'] if observed else None
    # Every failure stays verbatim; success retention is selected after the batch.
    trace_path = Path(output)/'traces'/f"{config['id']}.jsonl.gz"
    trace_path.parent.mkdir(parents=True, exist_ok=True)
    with gzip.open(trace_path, 'wt', encoding='utf-8', newline='\n') as stream:
        for row in result.trace:
            stream.write(json.dumps(row, ensure_ascii=False)+'\n')
    summary['trace'] = str(trace_path)
    write_json(Path(output)/'cases'/f"{config['id']}.json", summary)
    return summary


def cases():
    pushes = []
    for scene in SCENES:
        for level in LEVELS:
            for direction in DIRECTIONS:
                for timing in (30, 80, 150):
                    pushes.append(dict(suite='A', scene=scene, level=level, direction=direction, timing=timing))
    boundary = [dict(suite='B', scene=scene, level='boundary', magnitude=magnitude,
                     direction=direction, timing=80)
                for magnitude in (1, 2, 4, 8, 16) for scene in ('yard-64', 'far-corridor-60')
                for direction in ('fwd', 'left')]
    # Spread 32 controls throughout the pushes, rather than running a control block.
    controls = [dict(suite='control', scene=scene, level='control', direction='fwd', timing=0,
                     repetition=repeat) for repeat in range(4) for scene in SCENES]
    interleaved = []
    for i, item in enumerate(pushes):
        if i % 9 == 0:
            interleaved.append(controls.pop(0))
        interleaved.append(item)
    interleaved.extend(boundary)
    for index, item in enumerate(interleaved):
        item.update(id=f"{index:04d}-{item['scene']}-{item['level']}-{item['direction']}-{item['timing']}", attempt=0)
    return interleaved


def aggregate(results):
    controls = defaultdict(list)
    for row in results:
        if row['config']['suite'] == 'control':
            controls[row['config']['scene']].append(row)
    baselines = {scene: dict(ticks=statistics.median(r['arrival_tick'] for r in rows if r['arrival_tick'] is not None),
                             distance=statistics.median(r['distance'] for r in rows))
                 for scene, rows in controls.items()}
    for row in results:
        base = baselines.get(row['config']['scene'])
        row['extra_ticks'] = None if base is None or row['arrival_tick'] is None else row['arrival_tick']-base['ticks']
        row['extra_distance'] = None if base is None else row['distance']-base['distance']
    return dict(baselines=baselines, results=results)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--jobs', type=int, default=8)
    parser.add_argument('--output', type=Path, default=ROOT/'.tmp/codex-T194/gauge')
    parser.add_argument('--smoke', action='store_true')
    parser.add_argument('--resume', action='store_true', help='reuse existing completed case summaries')
    parser.add_argument('--suite', choices=('all', 'A', 'B'), default='all')
    args = parser.parse_args()
    configs = cases()
    if args.suite != 'all':
        configs = [config for config in configs if config['suite'] in (
            ('A', 'control') if args.suite == 'A' else ('B',))]
    if args.smoke:
        configs = [dict(configs[1], scene='corner', timing=30)]
    if (args.output/'manifest.json').exists() and not args.resume:
        parser.error('output already contains a run; choose a fresh output or use --resume')
    args.output.mkdir(parents=True, exist_ok=True)
    manifest_path = args.output/'manifest.json'
    previous = json.loads(manifest_path.read_text(encoding='utf8')) if args.resume and manifest_path.exists() else None
    write_json(manifest_path, dict(jobs=args.jobs, cases=configs, search_worker_mode='deterministic',
               timing='first nonzero physical displacement tick + offset',
               resumed_manifest=previous,
               source_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest()))
    results = ([json.loads(p.read_text(encoding='utf8')) for p in (args.output/'cases').glob('*.json')]
               if args.resume else [])
    existing = {row['config']['id'] for row in results}
    needed = [config for config in configs if config['id'] not in existing]
    for row in results:
        if row['pushed'] and row['result'] != 'arrived' and row['config']['attempt'] == 0:
            for repeat in (1, 2, 3):
                config = row['config']
                repeated = dict(config, id=f"{config['id']}-repeat{repeat}", attempt=repeat)
                if repeated['id'] not in existing:
                    needed.append(repeated)
    with ProcessPoolExecutor(max_workers=args.jobs) as pool:
        pending = {pool.submit(run_case, c, str(args.output)): c for c in needed}
        while pending:
            future = next(as_completed(pending))
            config = pending.pop(future)
            row = future.result()
            results.append(row)
            print(f"{len(results)} {config['id']} {row['result']} {row['reason']}", flush=True)
            if row['pushed'] and row['result'] != 'arrived' and config['attempt'] == 0:
                for repeat in (1, 2, 3):
                    repeated = dict(config, id=f"{config['id']}-repeat{repeat}", attempt=repeat)
                    pending[pool.submit(run_case, repeated, str(args.output))] = repeated
    summary = aggregate(results)
    retained = set()
    for row in sorted(results, key=lambda r: r['config']['id']):
        config = row['config']
        key = (config['suite'], config['scene'], config['level'], config.get('magnitude'))
        if row['trace'] is None:
            continue
        path = Path(row['trace'])
        if row['result'] == 'arrived' and key in retained:
            path.unlink()
            row['trace'] = None
        elif row['result'] == 'arrived':
            retained.add(key)
        if config['id'] not in existing:
            write_json(args.output/'cases'/f"{config['id']}.json", row)
    write_json(args.output/'summary.json', summary)
    print(json.dumps(Counter(r['classification'] for r in results)), flush=True)


if __name__ == '__main__':
    main()
