"""Reusable D154 exploration gauge; metric definitions are versioned here.

Normalized rows describe consecutive *completed movement ticks*. Position belongs
to the end of that tick; ``sampled_input`` is the input sampled for that movement.
``resolved_exploration`` describes the submitted target during that movement,
sampled by the fixture wrapping ExplorationDriver.tick. Distances never use the
reported velocity. Minecraft yaw zero faces +Z and -pi/2 faces +X.

CLI: --groups 1 3 4 2 --scenes NAME ... --workers 8 --output DIRECTORY.
Known-map groups use --known-planning-margin 64 by default; exploration uses 1.
Use --set mc2p.motion_nav.navigation_checkpoints.CHECKPOINT_SPACING_BLOCKS=8 for a
process-local comparison. JSON values also support frozen dataclass configs.
Scenes use the Fabric fixture construction at offset zero. Additional legacy
scenes retain their own geometry and receive the same Fabric floor perimeter.
The baseline planner_factory fixture is loaded from tests/sim/exploration_gauge_fixtures.
"""
from __future__ import annotations

from collections.abc import Iterable
import math
from typing import NamedTuple


METRIC_VERSION = "d154-v1"
MOVING_EPSILON = 1e-6

FACT_CHANGE_SEARCH_TRIGGERS = frozenset({
    'known_prefix_changed', 'known_suffix_changed', 'synthetic_dependency_changed',
    'missing_information_known', 'scope_facts_changed', 'prefix_changed_inflight',
})


class NeedWaitSplit(NamedTuple):
    compute_boundary_ns: int
    information_wait_ns: int
    compute_wait_ns: int
    end_to_end_ns: int


def split_need_wait(
    need_started_ns: int,
    delivered_ns: int,
    last_dependency_observed_ns: int | None,
    *,
    trigger_fact_observations: Iterable[tuple[str, int]] = (),
) -> NeedWaitSplit:
    """Split a need using the route's facts and facts that triggered its delivered search."""
    boundary = need_started_ns
    if last_dependency_observed_ns is not None:
        boundary = max(boundary, last_dependency_observed_ns)
    for trigger, observed_ns in trigger_fact_observations:
        if trigger in FACT_CHANGE_SEARCH_TRIGGERS:
            boundary = max(boundary, observed_ns)
    if delivered_ns < boundary:
        raise ValueError('need delivery predates a required observation')
    return NeedWaitSplit(
        compute_boundary_ns=boundary,
        information_wait_ns=boundary - need_started_ns,
        compute_wait_ns=delivered_ns - boundary,
        end_to_end_ns=delivered_ns - need_started_ns,
    )


def _percentile(values, fraction):
    """Linear interpolation between adjacent sorted samples (including endpoints)."""
    if not values:
        return None
    ordered = sorted(values)
    index = (len(ordered) - 1) * fraction
    lower = math.floor(index)
    upper = math.ceil(index)
    return ordered[lower] + (ordered[upper] - ordered[lower]) * (index - lower)


def compute_need_episodes(events):
    """Close legacy and navigation needs using the same verified input dispatch."""
    results = {basis: dict(delivered=[], unfinished=[])
               for basis in ('legacy', 'navigation')}
    pending = {}
    event_times = {'need': 'started_ns', 'takeover': 'dispatch_ns', 'need_cancelled': 'at_ns'}
    indexed = []
    last = 0
    for event in events:
        when = event.get(event_times.get(event['kind']))
        if when is not None:
            last = max(last, when)
        indexed.append((last if when is None else when, event))
    for _, event in sorted(indexed, key=lambda row: row[0]):
        kind = event['kind']
        if kind == 'need':
            pending.setdefault((event['basis'], event['need_id']), event)
        elif kind == 'need_cancelled':
            key = event['basis'], event['need_id']
            need = pending.pop(key, None)
            if need is not None:
                results[key[0]]['unfinished'].append(dict(need, end_reason=event['reason']))
        elif kind == 'takeover':
            dispatch_ns = event.get('dispatch_ns')
            if dispatch_ns is None or event.get('control_sequence') is None:
                continue
            for key, need in tuple(pending.items()):
                if (event['session_id'] != need['session_id']
                        or event['route_id'] == need['incumbent_route_id']
                        or dispatch_ns < need['started_ns']):
                    continue
                if key[0] == 'navigation' and event['goal_revision'] != need['goal_revision']:
                    continue
                if key[0] == 'legacy' and event['goal_revision'] < need['goal_revision']:
                    continue
                if (need.get('reason') == 'checkpoint_lead'
                        and event['goal_revision'] == need['goal_revision']):
                    continue
                if event.get('need_id') is not None and key[0] == 'navigation' and event['need_id'] != key[1]:
                    continue
                del pending[key]
                triggers = event.get('trigger_fact_observations', ())
                if (event.get('fact_provenance_complete') is False
                        or any(name in FACT_CHANGE_SEARCH_TRIGGERS and at is None for name, at in triggers)):
                    results[key[0]]['unfinished'].append(dict(
                        need, end_reason='missing_fact_provenance', delivery=event))
                    continue
                try:
                    waits = split_need_wait(
                        need['started_ns'], dispatch_ns, event.get('last_dependency_observed_ns'),
                        trigger_fact_observations=triggers)
                except ValueError:
                    results[key[0]]['unfinished'].append(dict(
                        need, end_reason='fact_observation_after_dispatch', delivery=event))
                    continue
                results[key[0]]['delivered'].append(dict(
                    need, **waits._asdict(), route_id=event['route_id'], dispatch_ns=dispatch_ns,
                    confirmed_ns=event['confirmed_ns'], control_sequence=event['control_sequence']))
    for (basis, _), need in pending.items():
        results[basis]['unfinished'].append(dict(need, end_reason='not_delivered'))
    for result in results.values():
        result['compute_p95_ms'] = _percentile(
            [sample['compute_wait_ns'] / 1_000_000 for sample in result['delivered']], .95)
        result['by_executable_prefix'] = {}
        for name, executable in (('with_prefix', True), ('without_prefix', False)):
            delivered = [sample for sample in result['delivered']
                         if sample.get('has_executable_prefix') is executable]
            unfinished = [sample for sample in result['unfinished']
                          if sample.get('has_executable_prefix') is executable]
            result['by_executable_prefix'][name] = dict(
                delivered_count=len(delivered), unfinished_count=len(unfinished),
                compute_p95_ms=_percentile(
                    [sample['compute_wait_ns'] / 1_000_000 for sample in delivered], .95))
    return results


def _angle(a, b):
    length = math.hypot(*a) * math.hypot(*b)
    if length <= 0.:
        return None
    cosine = max(-1., min(1., (a[0] * b[0] + a[1] * b[1]) / length))
    return math.degrees(math.acos(cosine))


def compute_metrics(frames, start, goal, arrival_tick, *, submissions=(),
                    prefix_events=(), measure_main_thread=False):
    """Compute fixed D154 metrics from normalized fixture rows.

    All movement metrics include the arrival movement tick and exclude release
    ticks after it. Damage and tick timing cover the whole run. A failed run is
    measured through its last recorded tick. ``None`` plus an explanation in
    ``insufficient_evidence`` denotes unavailable measurements.

    A moving tick has horizontal displacement >1e-6 blocks. Stalls are maximal
    consecutive runs of >=2 ticks below .03 blocks, strictly after first movement
    and strictly before arrival. A full 12-tick stop-go window has displacement
    sum <1 block and >=2 sampled-input off->on transitions; its first tick may
    compare to the preceding tick. Count the union of all matching windows.

    A newly observed route is backtracking when displacement over the two ending
    ticks is >=.08 blocks and its cosine with body->route-second-point is <-.5.
    A route id is counted only at its first appearance in this run. Initial route
    appearances without two recorded ticks are excluded.

    A turn is a moving tick whose direction differs by >30 degrees from another
    moving tick in the previous five movement ticks. Union its +/-3 tick windows.
    Time deficit is sum((P90(displacement)-displacement)/P90) over that union;
    this is a diagnostic relative to this run's moving-tick speed reference.
    Threshold comparisons allow 1e-12 block / 1e-9 degree arithmetic roundoff.
    """
    all_rows = list(frames)
    rows = [r for r in all_rows if arrival_tick is None or r['movement_tick'] <= arrival_tick]
    evidence = {}
    vectors, distances = [], []
    previous = start
    for row in rows:
        position = row['position']
        vector = (position[0] - previous[0], position[2] - previous[2])
        vectors.append(vector)
        distances.append(math.hypot(*vector))
        previous = position
    moving = [i for i, distance in enumerate(distances) if distance > MOVING_EPSILON]
    distance = sum(distances)
    straight = math.hypot(goal[0] - start[0], goal[2] - start[2])
    result = dict(metric_version=METRIC_VERSION, arrival_tick=arrival_tick,
                  distance=distance, distance_ratio=distance / straight if straight else None,
                  goal_submissions={purpose: sum(r.get('accepted') is True and r.get('purpose') == purpose
                                                for r in submissions)
                                    for purpose in ('exploration', 'segment', 'final')},
                  prefix_acceptances=len(prefix_events))
    if not straight:
        evidence['distance_ratio'] = 'Start and goal have zero horizontal separation.'

    stalls, active = [], []

    def finish_stall():
        if len(active) >= 2:
            stalls.append([active[0], active[-1]])
        active.clear()

    first = moving[0] if moving else None
    for i, row in enumerate(rows):
        if (first is not None and i > first and
                (arrival_tick is None or row['movement_tick'] < arrival_tick) and
                distances[i] < .03 - 1e-12):
            active.append(row['movement_tick'])
        else:
            finish_stall()
    finish_stall()
    result.update(stall_count=len(stalls), stall_ticks=sum(b - a + 1 for a, b in stalls),
                  stall_intervals=stalls)

    if rows and all('applied_route_input' in row for row in rows):
        braking = [row['movement_tick'] for row in rows
                   if (command := row['applied_route_input']) is not None
                   and command['braking'] and not command['destination']]
        result.update(nonterminal_braking_frames=len(braking), nonterminal_braking_tick_ids=braking)
    else:
        result.update(nonterminal_braking_frames=None, nonterminal_braking_tick_ids=None)
        evidence['nonterminal_braking_frames'] = 'Missing control-sequence evidence for applied route input.'

    input_complete = all(isinstance(r.get('sampled_input'), dict) and
                         all(k in r['sampled_input'] for k in ('forward', 'strafe', 'sprint')) for r in rows)
    stop_go = set()
    if input_complete:
        inputs = [bool(r['sampled_input']['forward'] or r['sampled_input']['strafe']) for r in rows]
        transitions = [i > 0 and inputs[i] and not inputs[i - 1] for i in range(len(rows))]
        for end in range(11, len(rows)):
            begin = end - 11
            if sum(distances[begin:end + 1]) < 1. - 1e-12 and sum(transitions[begin:end + 1]) >= 2:
                stop_go.update(r['movement_tick'] for r in rows[begin:end + 1])
        result.update(stop_go_ticks=len(stop_go), stop_go_tick_ids=sorted(stop_go),
                      sprint_ratio=(sum(bool(rows[i]['sampled_input']['sprint']) for i in moving)
                                    / len(moving) if moving else None))
    else:
        result.update(stop_go_ticks=None, stop_go_tick_ids=None, sprint_ratio=None)
        evidence['stop_go_ticks'] = evidence['sprint_ratio'] = 'Missing sampled movement input.'
    if not moving:
        evidence['sprint_ratio'] = 'No moving tick.'

    from scripts.exploration_fabric_runtime import route_backtracks

    result['route_backtracks'] = route_backtracks(rows, start)
    if result['route_backtracks'] is None:
        evidence['route_backtracks'] = 'Missing route id or new route second point.'

    result['collision_frames'] = (sum(bool(r['horizontal_collision']) for r in rows)
                                  if all('horizontal_collision' in r for r in rows) else None)
    if result['collision_frames'] is None:
        evidence['collision_frames'] = 'Missing horizontal_collision.'
    result['damage'] = (all_rows[-1]['damage'] if all_rows and all('damage' in r for r in all_rows) else None)
    if result['damage'] is None:
        evidence['damage'] = 'Missing cumulative damage.'

    resolved_complete = all(isinstance(r.get('resolved_exploration'), bool) for r in rows)
    if resolved_complete:
        selected = [i for i, row in enumerate(rows) if row['resolved_exploration']]
        result.update(resolved_exploration_distance=sum(distances[i] for i in selected),
                      resolved_exploration_ticks=len(selected))
    else:
        result.update(resolved_exploration_distance=None, resolved_exploration_ticks=None)
        evidence['resolved_exploration_distance'] = evidence['resolved_exploration_ticks'] = 'Missing submitted exploration-target knowledge sample.'

    window = set()
    for i in moving:
        tick = rows[i]['movement_tick']
        if any(0 < tick - rows[j]['movement_tick'] <= 5 and _angle(vectors[i], vectors[j]) > 30. + 1e-9
               for j in moving if j < i):
            window.update(r['movement_tick'] for r in rows if abs(r['movement_tick'] - tick) <= 3)
    p90 = _percentile([distances[i] for i in moving], .9)
    deficit = (sum((p90 - distances[i]) / p90 for i, row in enumerate(rows)
                   if row['movement_tick'] in window) if p90 else None)
    result.update(turn_window_tick_ids=sorted(window), turn_window_ticks=len(window),
                  turn_window_time_deficit_ticks=deficit,
                  moving_speed_p90_blocks_per_second=p90 * 20. if p90 else None)
    if p90 is None:
        evidence['turn_window_time_deficit_ticks'] = 'No moving tick for the P90 reference.'

    if all('yaw_radians' in rows[i] for i in moving) and moving:
        angles = [_angle((-math.sin(rows[i]['yaw_radians']), math.cos(rows[i]['yaw_radians'])), vectors[i])
                  for i in moving]
        result.update(head_movement_angle_median_degrees=_percentile(angles, .5),
                      head_movement_angle_p90_degrees=_percentile(angles, .9))
    else:
        result.update(head_movement_angle_median_degrees=None, head_movement_angle_p90_degrees=None)
        evidence['head_movement_angle_median_degrees'] = evidence['head_movement_angle_p90_degrees'] = 'Missing moving-tick yaw or no moving tick.'

    result['main_thread_ms'] = None
    if measure_main_thread:
        if all_rows and all('driver_tick_ns' in r for r in all_rows):
            times = [r['driver_tick_ns'] / 1_000_000 for r in all_rows]
            result['main_thread_ms'] = dict(p50=_percentile(times, .5), p95=_percentile(times, .95), maximum=max(times))
        else:
            evidence['main_thread_ms'] = 'Missing perf_counter_ns samples around ExplorationDriver.tick.'
    result['insufficient_evidence'] = evidence
    return result


def compute_product_metrics(frames, start, goal, arrival_tick):
    """Measure simulated observations with the same product rules as Fabric."""
    from scripts.exploration_fabric_runtime import _segments, movement_metrics

    rows = []
    position, tick = start, 0
    for frame in frames:
        next_tick = frame['movement_tick']
        if arrival_tick is not None and next_tick > arrival_tick:
            break
        current = frame['position']
        rows.append(dict(frame, phase='exploration', pre_position=position,
            loop_tick=frame.get('loop_tick', next_tick),
            tick_delta=next_tick - tick, displacement=math.hypot(current[0] - position[0], current[2] - position[2]),
            pitch_radians=frame.get('pitch_radians', 0.)))
        position, tick = current, next_tick
        if frame.get('exploration_state') in ('arrived', 'no_route', 'failed'):
            break
    product = movement_metrics(rows, start=start, goal=goal)
    if rows and all('strict_execution' in row for row in rows):
        # Classify only the ticks already included by the original slow-run rule.
        slow_ticks = {tick for segment in product['slow_segments']['segments']
                      for tick in range(segment['start_tick'], segment['end_tick'] + 1)}
        slow_rows = [row for row in rows if row['movement_tick'] in slow_ticks]
        product['slow_segments_strict'] = _segments(
            slow_rows, lambda row: bool(row['strict_execution']), 1)
        product['slow_segments_outside_strict'] = _segments(
            slow_rows, lambda row: not row['strict_execution'], 1)
    return product


# Everything below is evaluator/test-fixture code. Production modules are only
# read or temporarily instrumented within one isolated worker process.
import argparse
from collections import deque
from concurrent.futures import ProcessPoolExecutor, as_completed
from contextlib import ExitStack
from dataclasses import asdict, is_dataclass, replace
import gzip
import hashlib
import importlib
import importlib.util
import json
from pathlib import Path
import subprocess
import sys
import time
import traceback
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
FIXTURE_ROOT = ROOT / 'tests/sim/exploration_gauge_fixtures'
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))
REPLAY_ROOT = ROOT / 'experiments/rolling-ground-route-v1'
EXTRA_SCENES = ('yard-64', 'yard-64-side', 'long-wall', 'u-trap', 'dead-end',
                'long-dead-end-45', 'bent-dead-end-30', 'scatter-5-s1', 'scatter-15-s1')
GROUPS = {1: 'exploration', 2: 'exploration_process', 3: 'known', 4: 'known_straightened'}
MAX_TICKS = 3500


def _load_module(name, path):
    if name not in sys.modules:
        spec = importlib.util.spec_from_file_location(name, path)
        module = importlib.util.module_from_spec(spec)
        sys.modules[name] = module
        spec.loader.exec_module(module)
    return sys.modules[name]


def _replay_modules():
    if str(REPLAY_ROOT) not in sys.path:
        sys.path.insert(0, str(REPLAY_ROOT))
    return importlib.import_module('run_legacy_maze_replays'), importlib.import_module('run_simulation_replay')


def scene_catalog():
    """Keep each legacy layout's own id, original start, goal and yaw."""
    legacy, _ = _replay_modules()
    catalog = {}
    for category, family in legacy.CATALOG:
        for path in sorted((ROOT / 'experiments' / family / 'layouts').glob('*.json')):
            layout = json.loads(path.read_text(encoding='utf-8'))
            catalog[layout['id']] = (category, path)
    if len(catalog) != 19:
        raise ValueError(f'Expected 19 distinct legacy layouts, found {len(catalog)}')
    return catalog


def load_scene(name):
    from scripts.exploration_fabric_cli import SCENE_NAMES
    from scripts.exploration_fabric_runtime import build_fixture, build_fixture_from_scene
    from tests.sim import t272e_scenes, t287_scenes
    from tests.sim.material_scenes import T326_SCENE_NAMES

    if name in t287_scenes.SCENES and name not in T326_SCENE_NAMES:
        return t287_scenes.load_scene(name)
    if name in t272e_scenes.EXTRA_SCENES:
        return t272e_scenes.load_scene(name)

    catalog = scene_catalog()
    if name in catalog:
        legacy, _ = _replay_modules()
        category, source = catalog[name]
        layout, scene, start, goal, pits = legacy.load_maze(source)
        yaw = layout['proposed_initial_pose'].get('yaw', 0.)
        source = str(source.relative_to(ROOT))
    else:
        layout, pits, category = dict(id=name, title=name), [], '扩展场景'
        # Keep the fixture's provenance label stable across storage locations.
        source = ('scripts/exploration_fabric_runtime.py:build_fixture(offset=(0,0,0))'
                  if name in SCENE_NAMES else '.tmp/codex-T190e/measure.py:scene_for')
        if name not in SCENE_NAMES:
            from tests.sim.maze_scenes import open_yard_scene, bent_dead_end_scene, scatter_scene
            factories = {
                'yard-64-side': lambda: open_yard_scene(64, 20),
                'bent-dead-end-30': lambda: bent_dead_end_scene(30),
                'scatter-15-s1': lambda: scatter_scene(15, 1),
            }
            scene, start, goal = factories[name]()
            yaw = 0.
    if name in SCENE_NAMES:
        fixture = build_fixture(name, offset=(0, 0, 0))
    else:
        # Same implementation as Fabric: source closure, 16-column perimeter,
        # three floor layers and air to y1+8 (exploration_fabric_runtime.py:196-206).
        fixture = build_fixture_from_scene(name, scene, start, goal, offset=(0, 0, 0),
                                           yaw_degrees=yaw)
    return (fixture.scene, fixture.start, fixture.goal, fixture.yaw_degrees,
            layout, pits, source, category)


def _override(stack, assignment):
    """Override a module constant or a dataclass config field, process locally."""
    path, separator, literal = assignment.partition('=')
    if not separator or not path.startswith('mc2p.'):
        raise ValueError('--set requires mc2p.module.attribute=JSON')
    value = json.loads(literal)
    parts = path.split('.')
    module = None
    for end in range(len(parts) - 1, 0, -1):
        try:
            module = importlib.import_module('.'.join(parts[:end]))
        except ModuleNotFoundError as error:
            if error.name != '.'.join(parts[:end]) and not '.'.join(parts[:end]).startswith(error.name + '.'):
                raise
            continue
        break
    if module is None:
        raise ValueError(f'Unknown override module: {path}')
    owner = module
    parent = None
    parent_attribute = None
    for attribute in parts[end:-1]:
        parent, parent_attribute = owner, attribute
        owner = getattr(owner, attribute)
    attribute = parts[-1]
    if isinstance(owner, type) and is_dataclass(owner) and attribute in owner.__dataclass_fields__:
        original = owner.__post_init__

        def configured(instance):
            object.__setattr__(instance, attribute, value)
            original(instance)

        stack.enter_context(patch.object(owner, '__post_init__', configured))
    elif is_dataclass(owner) and not isinstance(owner, type):
        if parent is None:
            raise ValueError(f'No configuration owner for {path}')
        stack.enter_context(patch.object(parent, parent_attribute, replace(owner, **{attribute: value})))
    else:
        stack.enter_context(patch.object(owner, attribute, value))


def _classify(scene, start, goal, final, arrived, error=False):
    """Use final position and full evaluator geometry, never reason-string rules.

    All 28 fixtures have a connected ground route at the original feet level.
    A body still supported on that level is a true failure. A body resting in
    an archived deep pit is expected only if its bottom component has no exit
    with <=1-block upward steps. Other endpoints need further evidence.
    """
    if arrived:
        return None, '进入原终点区域，水平速度不超过0.6格/秒。'
    if error or final is None:
        return 'undetermined', '夹具执行异常；保留异常和已采集轨迹。'
    x, y, z = final
    cell = math.floor(x), math.floor(z)
    floor = round(start[1]) - 1
    inside = (scene.volume[0][0] <= x < scene.volume[0][1] + 1 and
              scene.volume[2][0] <= z < scene.volume[2][1] + 1)
    if inside and abs(y - start[1]) < .1 and (cell[0], floor, cell[1]) in scene.solids:
        return 'true_failure', '终点仍在原课程支撑层；夹具有连通地面路线，运行未到达。'
    bottom = round(y) - 1
    if (inside and start[1] - y > 1.1 and abs(y - round(y)) < .1
            and (cell[0], bottom, cell[1]) in scene.solids):
        seen, todo, escape = {cell}, deque([cell]), False
        while todo:
            cx, cz = todo.popleft()
            for dx, dz in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                nx, nz = cx + dx, cz + dz
                if not (scene.volume[0][0] <= nx <= scene.volume[0][1]
                        and scene.volume[2][0] <= nz <= scene.volume[2][1]):
                    escape = True
                    continue
                # A step at most one block above the pit floor is an escape
                # candidate; do not label such endpoints unsolvable.
                if ((nx, bottom + 1, nz) in scene.solids
                        and (nx, bottom + 2, nz) not in scene.solids):
                    escape = True
                if ((nx, bottom, nz) in scene.solids
                        and all((nx, yy, nz) not in scene.solids for yy in (bottom + 1, bottom + 2))
                        and (nx, nz) not in seen):
                    seen.add((nx, nz))
                    todo.append((nx, nz))
        if not escape:
            return 'expected_failure', '身体落在低于原课程超过一格的封闭坑底；坑底连通分量无一格上升出口，当前地面探索无法返回。'
    return 'undetermined', '终点偏离原课程支撑层，现有结构检查未完成可解性判定；保留轨迹。'


FULL_VIEW_AIR_OVERRIDE = 'mc2p.contracts.observation_v3.SIM_FULL_VIEW_AIR=true'


def run_case(group, scene_name, repeat=0, output=None, overrides=(), metadata=None,
             known_planning_margin=64, search_worker_mode=None, full_view_air=True):
    """Run one case, returning one JSON-compatible metrics row; never launch MC.

    Full-view visual air is the formal baseline and is on unless the caller
    passes ``full_view_air=False`` or sets the attribute explicitly.
    """
    if metadata is not None and 'production_root' in metadata:
        import mc2p

        if Path(mc2p.__file__).resolve().parents[1] != Path(metadata['production_root']):
            raise RuntimeError('Gauge worker loaded a different production source root.')
    overrides = list(overrides)
    if full_view_air and not any(item.startswith('mc2p.contracts.observation_v3.SIM_FULL_VIEW_AIR=')
                                 for item in overrides):
        overrides.append(FULL_VIEW_AIR_OVERRIDE)
    from mc2p.motion_nav.goal_planning_policy import GoalPlanningPolicy
    from mc2p.motion_nav.planner_worker import PlannerWorker
    from mc2p.motion_nav import navigation_session as session_module
    from mc2p.skills.exploration_driver import ExplorationDriver
    from mc2p.skills.navigation_session_driver import RuntimeNavigationDriver
    from scripts.exploration_fabric_runtime import thin_cover_knowledge
    from tests.sim import explore_runner, runner
    from tests.sim.material_scenes import T327_SCENE_NAMES
    from tests.sim.native_vision import NativeVisionBackend

    trace_thin_cover = scene_name in T327_SCENE_NAMES and group in (1, 2)

    if type(known_planning_margin) is not int or known_planning_margin < 0:
        raise ValueError('Known planning margin must be a nonnegative integer.')
    if search_worker_mode is None:
        search_worker_mode = 'process' if group == 2 else 'deterministic'
    if search_worker_mode not in ('deterministic', 'process'):
        raise ValueError('search_worker_mode must be deterministic or process')
    began = time.perf_counter()
    if output is not None:
        output = Path(output).resolve()
    frames, backends, latest, prefixes = [], [], {}, []
    submissions = []
    scene = start = goal = final = None
    replay_path = None
    bridge = _load_module('_exploration_gauge_bridge', FIXTURE_ROOT / 'codex-T189/control_bridge.py')
    row = dict(metadata or {}, group=group, group_name=GROUPS[group], scene=scene_name,
               repeat=repeat, max_ticks=MAX_TICKS,
               planner_delay_ticks=1 if group == 1 else 0, overrides=list(overrides),
               planner_worker_mode='process' if group == 2 else 'deterministic',
               planning_margin_cells=1 if group in (1, 2) else known_planning_margin,
               search_worker_mode=search_worker_mode,
               damage_allowance=0., replay=None, violations=[])
    original_tick = ExplorationDriver.tick
    original_replace = RuntimeNavigationDriver.replace_goal
    original_driver_tick = RuntimeNavigationDriver.tick
    _, replay = _replay_modules()

    class RecordingBackend(NativeVisionBackend):
        def __init__(self, *args, **kwargs):
            super().__init__(*args, **kwargs)
            backends.append(self)

        def _build_truth(self):
            super()._build_truth()
            # Exploration runner adds the identical halo itself.
            if group in (3, 4):
                self.fixture_truth_padding = explore_runner.complete_truth_halo(self)

    def route_sample(session):
        points = replay.route_points(session.active_route)
        coordinator = session._planning_coordinator
        row['planning_margin_cells'] = session._planning_margin
        latest.update(route_points=points, route_second_point=points[1] if len(points) > 1 else None,
                      navigation_config=dict(rolling_ground=session._admitter.rolling_ground,
                          planning_policy=session.report.planning_policy.value,
                          planning_margin_cells=session._planning_margin,
                          coordinator_planning_margin_cells=(None if coordinator is None
                                                             else coordinator._planning_margin)))

    def replace_goal(driver, goal_id, revision, subgoal, now_ns, **kwargs):
        explorer = latest.get('explorer')
        if explorer is not None:
            position = tuple((a + b) / 2 for a, b in zip(
                subgoal.region.as_tuple()[:3], subgoal.region.as_tuple()[3:]))
            purpose = ('final' if position == tuple(goal) else 'exploration'
                       if explorer._information is not None and position == explorer._current_position else 'segment')
        accepted = original_replace(driver, goal_id, revision, subgoal, now_ns, **kwargs)
        if explorer is not None and accepted:
            latest['submitted_purpose'] = purpose
        return accepted

    def explorer_tick(explorer, *args, **kwargs):
        latest['explorer'] = explorer
        adapter = explorer.navigation.runtime.navigation_observation_adapter
        if trace_thin_cover:
            before = adapter.latest_frame
            latest['thin_cover_before'] = ([] if before is None else
                thin_cover_knowledge(scene, before.world, before.body.position))
        started = time.perf_counter_ns()
        answer = original_tick(explorer, *args, **kwargs)
        latest['driver_tick_ns'] = time.perf_counter_ns() - started
        frame = adapter.latest_frame
        if trace_thin_cover:
            latest['thin_cover_after'] = ([] if frame is None else
                thin_cover_knowledge(scene, frame.world, frame.body.position))
        latest['resolved_exploration'] = bool(
            latest.get('submitted_purpose') == 'exploration' and frame is not None
            and explorer._submitted is not None
            and not explorer._unknowns(frame.world, explorer._submitted))
        route_sample(explorer.navigation.session)
        return answer

    def known_tick(driver, *args, **kwargs):
        answer = original_driver_tick(driver, *args, **kwargs)
        route_sample(driver.session)
        progress = driver.session.ground_progress
        identity = (driver.session.report.session_id, progress.accepted_prefix_id)
        if progress.accepted_prefix_id is not None and identity != latest.get('last_prefix'):
            prefixes.append(dict(prefix_id=identity[1], tick=progress.accepted_tick))
            latest['last_prefix'] = identity
        return answer

    def capture(frame):
        backend = backends[0]
        frame.update({key: latest.get(key) for key in
                      ('route_points', 'route_second_point', 'driver_tick_ns')})
        if trace_thin_cover:
            frame.update(thin_cover_before=latest.get('thin_cover_before', []),
                         thin_cover_after=latest.get('thin_cover_after', []))
        frame.update(resolved_exploration=latest.get('resolved_exploration', False),
                     horizontal_collision=backend.state.horizontal_collision,
                     damage=backend.damage_taken, health=backend.health,
                     sampled_input=asdict(backend.sampled_inputs[-1]))
        frames.append(frame)
        if frame['loop_tick'] > MAX_TICKS + 100:
            raise RuntimeError('exploration fixture release exceeded 100 extra ticks')

    try:
        with ExitStack() as stack:
            for assignment in overrides:
                _override(stack, assignment)
            scene, start, goal, yaw, layout, pits, source, category = load_scene(scene_name)
            row.update(start=start, goal=goal, layout_source=source, category=category)
            from scripts.exploration_fabric_cli import SCENE_NAMES
            row['geometry_source'] = ('scripts/exploration_fabric_runtime.py:build_fixture(long-wall)'
                if scene_name == 'long-wall-fabric' else 'scripts/exploration_fabric_runtime.py:'
                + ('build_fixture(offset=(0,0,0))' if scene_name in SCENE_NAMES
                   else 'build_fixture_from_scene(offset=(0,0,0))'))
            if group in (1, 2):
                if scene_name == 'sealed-body':
                    from tests.sim.t272e_scenes import seed_enclosed_start

                    original_start = ExplorationDriver.start

                    def start_enclosed(explorer, *args, **kwargs):
                        navigation = explorer.navigation
                        frame = seed_enclosed_start(navigation.runtime, scene, goal)
                        navigation.session.observe(frame, frame.changed_cells)
                        return original_start(explorer, *args, **kwargs)

                    stack.enter_context(patch.object(ExplorationDriver, 'start', start_enclosed))
                stack.enter_context(patch.object(ExplorationDriver, 'tick', explorer_tick))
                stack.enter_context(patch.object(RuntimeNavigationDriver, 'replace_goal', replace_goal))
                result = explore_runner.run_exploration(scene, start, goal, yaw_degrees=yaw,
                    max_ticks=MAX_TICKS,
                    planner_factory=PlannerWorker if group == 2 else bridge.planner_factory(1),
                    backend_factory=RecordingBackend,
                    trace_sink=capture, add_floor=False, search_worker_mode=search_worker_mode,
                    capture_navigation=True)
                arrival, status, reason = result.arrival_tick, result.result, result.reason
                submissions, prefixes = result.submissions, result.prefix_events
                final = result.final_position
                row['fixture_truth_padding'] = result.fixture_truth_padding
                from scripts.exploration_fabric_runtime import _plain
                row['search_diagnostics'] = _plain(result.search_diagnostics)
                events = [event for frame in frames for event in frame['navigation_events']]
                row.update(need_timing=compute_need_episodes(events),
                           advice_versions=sum(event['kind'] == 'route_advice' for event in events),
                           route_takeover_count=sum(event['kind'] == 'takeover' for event in events),
                           handover_count=sum(event['kind'] == 'takeover'
                                              and event['previous_route_id'] is not None for event in events))
                row['strict_action_events'] = [
                    event for event in events if event['kind'] in ('strict_start', 'strict_end')]
                if group == 2:
                    samples = [frame['new_logic_ns'] + frame['advice_control_ns'] for frame in frames]
                    row['exploration_main_thread_ns'] = samples
                    row['exploration_main_thread_p95_ms'] = _percentile(samples, .95) / 1_000_000
                replay_result = vars(result).copy()
                replay_result['damage_taken'] = backends[0].damage_taken
            else:
                base_session = runner.NavigationSession

                class KnownSession(base_session):
                    def __init__(self, *args, **kwargs):
                        # Production constructors accept at most 16. This
                        # evaluator widens only the full-map planning scope
                        # after ordinary initialization; actor rules stay intact.
                        kwargs['planning_margin_cells'] = min(known_planning_margin, 16)
                        super().__init__(*args, **kwargs)
                        self._planning_margin = known_planning_margin
                        self.enable_ground_route_optimization()

                coordinator_type = session_module.PlanningCoordinator
                original_coordinator_init = coordinator_type.__init__

                def init_known_coordinator(coordinator, *args, **kwargs):
                    kwargs['planning_margin_cells'] = min(known_planning_margin, 16)
                    original_coordinator_init(coordinator, *args, **kwargs)
                    coordinator._planning_margin = known_planning_margin

                original_bounds = coordinator_type._bounds

                def known_bounds(coordinator, request):
                    bounds = original_bounds(coordinator, request)
                    # The omniscient comparison owns exactly this finite map.
                    # Avoid spending its snapshot ticks on unknown outside
                    # columns when extending beyond the production limit.
                    if known_planning_margin > 16:
                        bounds = replace(bounds,
                            min_x=max(bounds.min_x, scene.volume[0][0]),
                            max_x=min(bounds.max_x, scene.volume[0][1]),
                            min_z=max(bounds.min_z, scene.volume[2][0]),
                            max_z=min(bounds.max_z, scene.volume[2][1]))
                    row['known_planning_bounds'] = asdict(bounds)
                    row['known_scope_covers_scene'] = (
                        bounds.min_x <= scene.volume[0][0] and bounds.max_x >= scene.volume[0][1]
                        and bounds.min_z <= scene.volume[2][0] and bounds.max_z >= scene.volume[2][1])
                    return bounds

                original_start = RuntimeNavigationDriver.start

                def start_known(driver, *args, **kwargs):
                    kwargs['planning_policy'] = GoalPlanningPolicy.PROVED_LOCAL_DIRECT_THEN_BACKGROUND
                    return original_start(driver, *args, **kwargs)

                stack.enter_context(patch.object(runner, 'NavigationSession', KnownSession))
                stack.enter_context(patch.object(coordinator_type, '__init__', init_known_coordinator))
                stack.enter_context(patch.object(coordinator_type, '_bounds', known_bounds))
                stack.enter_context(patch.object(RuntimeNavigationDriver, 'start', start_known))
                stack.enter_context(patch.object(RuntimeNavigationDriver, 'tick', known_tick))
                result = runner.run(runner.Scenario(scene_name, scene, start, goal, yaw_degrees=yaw,
                    max_ticks=MAX_TICKS, preload_map=True), backend_factory=RecordingBackend,
                    planner_factory=bridge.planner_factory(0), motion_factory=runner.LatencyMotionWorker,
                    trace_sink=capture, add_floor=False)
                region = runner._goal(goal).region
                arrival = next((frame['movement_tick'] for frame in frames
                    if explore_runner._inside(frame['position'], region)
                    and math.hypot(frame['velocity'][0], frame['velocity'][2]) * 20 <= .6), None)
                status = 'arrived' if arrival is not None else result.outcome
                reason, final = result.reason, frames[-1]['position']
                row.update(violations=result.violations, fixture_truth_padding=backends[0].fixture_truth_padding)
            row.update(compute_metrics(frames, start, goal, arrival, submissions=submissions,
                                       prefix_events=prefixes, measure_main_thread=group == 2))
            product = compute_product_metrics(frames, start, goal, arrival)
            row.update(product_metrics=product, sampled_sprint_ratio=row['sprint_ratio'],
                       sprint_ratio=product['sprint_ratio'], stop_go_count=product['slow_segments']['count'],
                       direction_reversals=product['direction_reversals'], stuck=product['stuck'])
            row.update(result=status, reason=reason, final_position=final,
                       total_ticks=frames[-1]['movement_tick'],
                       navigation_config=latest.get('navigation_config'),
                       compliant_arrived=(status == 'arrived' and row['damage'] == 0))
            row['failure_class'], row['classification_basis'] = _classify(
                scene, start, goal, final, status == 'arrived')
            if status != 'arrived' and scene_name in ('sealed-body', 'sealed-goal'):
                from tests.sim.t272e_scenes import enclosure_failure_evidence

                explanation = enclosure_failure_evidence(scene, start, goal, final)
                if explanation is not None:
                    row.update(failure_class='expected_failure', classification_basis=explanation)
            if (group in (3, 4) and scene_name == 'maze_08' and status != 'arrived'
                    and 'contact_material_motion_rule_not_supported' in reason):
                row.update(failure_class='undetermined',
                           limitation='已知地图导航的现有限制',
                           classification_basis='身体仍在原课程支撑层，存在地面路径；已知地图导航的动作预测被接触材质规则阻断，当前能力边界列为未判定。')
            if group == 1 and output is not None:
                replay_path = Path(output) / 'replay' / scene_name / 'index.html'
                record = replay.replay_record(layout, scene, start, goal, replay_result,
                    max_ticks=MAX_TICKS, source=Path(output) / 'runs.jsonl')
                record['pits'] = pits
                legacy, _ = _replay_modules()
                legacy.write_page(record, replay_path, time.perf_counter() - began)
                replay_path.write_text(replay_path.read_text(encoding='utf-8'),
                                       encoding='utf-8', newline='\n')
                row['replay'] = str(replay_path.relative_to(ROOT))
    except Exception:
        row.update(result='exception', reason=traceback.format_exc(), arrival_tick=None,
                   final_position=frames[-1]['position'] if frames else final,
                   total_ticks=frames[-1]['movement_tick'] if frames else 0,
                   failure_class='undetermined', classification_basis='量尺或夹具异常，保留堆栈和采集到的轨迹。',
                   compliant_arrived=False)
        if start is not None:
            row.update(compute_metrics(frames, start, goal, None, submissions=submissions,
                                       prefix_events=prefixes, measure_main_thread=group == 2))
        print(row['reason'], flush=True)
    if row['result'] != 'arrived' and output is not None:
        path = Path(output) / 'failures' / f'g{group}-{scene_name}-r{repeat}.json.gz'
        path.parent.mkdir(parents=True, exist_ok=True)
        with gzip.open(path, 'wt', encoding='utf-8', newline='\n') as stream:
            json.dump(dict(row=row, frames=frames, submissions=submissions, prefix_events=prefixes),
                      stream, ensure_ascii=False, default=str)
        row['failure_trace'] = str(path.relative_to(ROOT))
    row['wall_seconds'] = time.perf_counter() - began
    print(f'g{group} {scene_name} r{repeat}: {row["result"]} tick={row["arrival_tick"]} '
          f'distance={row.get("distance", 0):.3f}', flush=True)
    return row


def _hash_paths(paths, *, root=ROOT):
    digest = hashlib.sha256()
    for path in sorted(paths):
        digest.update(path.relative_to(root).as_posix().encode() + b'\0')
        digest.update(path.read_bytes())
        digest.update(b'\0')
    return digest.hexdigest()


def main():
    parser = argparse.ArgumentParser(description='D154 fixed exploration metrics; run from repository root.')
    parser.add_argument('--groups', nargs='+', type=int, choices=GROUPS, default=[1, 3, 4, 2])
    parser.add_argument('--scenes', nargs='+')
    parser.add_argument('--workers', type=int, default=8)
    parser.add_argument('--known-planning-margin', type=int, default=64,
                        help='Known-map groups only: planning rectangle margin in cells (default: 64).')
    parser.add_argument('--set', dest='overrides', action='append', default=[], metavar='mc2p.module.attribute=JSON')
    parser.add_argument('--full-view-air', action=argparse.BooleanOptionalAction, default=True,
                        help='Simulation full-view incremental visual air (default on, the formal '
                             'baseline; --no-full-view-air reproduces runs made before 2026-11-18).')
    parser.add_argument('--search-worker', choices=('deterministic', 'process'), default=None,
                        help='Default: delayed deterministic for group 1, real process for group 2.')
    parser.add_argument('--output', type=Path, default=ROOT / '.tmp/codex-T198')
    parser.add_argument('--resume', action='store_true')
    parser.add_argument('--list-scenes', action='store_true')
    args = parser.parse_args()
    if args.full_view_air:
        args.overrides.append(FULL_VIEW_AIR_OVERRIDE)
    if args.workers < 1:
        parser.error('--workers must be positive')
    if args.known_planning_margin < 0:
        parser.error('--known-planning-margin must be nonnegative')
    catalog = scene_catalog()
    names = args.scenes or [*catalog, *EXTRA_SCENES]
    from tests.sim.t272e_scenes import EXTRA_SCENES as ENCLOSURE_AND_WALL_SCENES

    if args.list_scenes:
        from tests.sim.material_scenes import T326_SCENE_NAMES, T327_SCENE_NAMES

        print('\n'.join([*catalog, *EXTRA_SCENES, *ENCLOSURE_AND_WALL_SCENES,
                         *T326_SCENE_NAMES, *T327_SCENE_NAMES]))
        return
    if Path.cwd().resolve() != ROOT:
        parser.error('Run the gauge from the repository root.')
    args.output = args.output.resolve()
    args.output.mkdir(parents=True, exist_ok=True)
    import mc2p

    production_root = Path(mc2p.__file__).resolve().parent.parent
    production_git = ['git', '-c', f'safe.directory={production_root.as_posix()}']
    production_files = [production_root / p for p in subprocess.check_output(
        [*production_git, 'ls-files', 'mc2p'], cwd=production_root, text=True).splitlines()
        if (production_root / p).is_file()]
    fixtures = list(FIXTURE_ROOT.rglob('*.py'))
    fixtures.append(ROOT / 'tests/sim/t272e_scenes.py')
    fixtures.append(ROOT / 'tests/sim/t287_scenes.py')
    fixtures.append(ROOT / 'tests/sim/material_scenes.py')
    metadata = dict(command=subprocess.list2cmdline([sys.executable, *sys.argv]),
        production_root=str(production_root),
        git_commit=subprocess.check_output(
            [*production_git, 'rev-parse', 'HEAD'], cwd=production_root, text=True).strip(),
        git_status=subprocess.check_output(
            [*production_git, 'status', '--short'], cwd=production_root, text=True),
        production_sha256=_hash_paths(production_files, root=production_root),
        gauge_sha256=_hash_paths([Path(__file__).resolve()]),
        fixture_sha256=_hash_paths(fixtures),
        interference='计数预算；并发数见 workers，墙钟只记录耗时。')
    results_path = args.output / 'runs.jsonl'
    if results_path.exists() and not args.resume:
        parser.error(f'{results_path} already exists; use --resume or another output directory')
    done = set()
    if args.resume and results_path.exists():
        for line in results_path.read_text(encoding='utf-8').splitlines():
            item = json.loads(line)
            if any(item.get(key) != metadata[key] for key in ('production_sha256', 'gauge_sha256', 'fixture_sha256')) or item['overrides'] != args.overrides:
                parser.error('Resume requires the same production, gauge, fixtures and overrides.')
            expected_margin = 1 if item['group'] in (1, 2) else args.known_planning_margin
            if item.get('planning_margin_cells', 1) != expected_margin:
                parser.error('Resume requires the same actual planning margin.')
            expected_worker = args.search_worker or ('process' if item['group'] == 2 else 'deterministic')
            if item.get('search_worker_mode') != expected_worker:
                parser.error('Resume requires the same search worker mode.')
            done.add((item['group'], item['scene'], item['repeat']))
    groups = [g for g in dict.fromkeys(args.groups) if g != 2]
    if 2 in args.groups:
        groups.append(2)
    with results_path.open('a', encoding='utf-8', newline='\n') as stream:
        for group in groups:
            workers = 1 if group == 2 else min(args.workers, 16)
            group_names = (*names, *ENCLOSURE_AND_WALL_SCENES) if group in (1, 2) and not args.scenes else names
            tasks = [(group, name, repeat) for repeat in range(3 if group == 2 else 1)
                     for name in group_names if (group, name, repeat) not in done]
            print(f'GROUP {group} tasks={len(tasks)} workers={workers}', flush=True)
            if not tasks:
                continue
            with ProcessPoolExecutor(max_workers=workers, max_tasks_per_child=1) as pool:
                futures = [pool.submit(run_case, g, name, repeat, args.output, args.overrides,
                                       dict(metadata, workers=workers), args.known_planning_margin,
                                       args.search_worker, args.full_view_air)
                           for g, name, repeat in tasks]
                for future in as_completed(futures):
                    row = future.result()
                    stream.write(json.dumps(row, ensure_ascii=False, allow_nan=False, default=str) + '\n')
                    stream.flush()


if __name__ == '__main__':
    main()
