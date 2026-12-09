"""D138 ordinary terrain measurement on the isolated Fabric Runtime path.

Fixture truth enters only through TEST_ORACLE. Importing this module starts no
game, workers or trials; the existing Fabric launcher calls the runner explicitly.
"""
from __future__ import annotations

import sys
from pathlib import Path
if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from scripts.risk_tiered_tracking import (
    fabric_tracking_setting, tracking_admitter,
)

from contextlib import closing, nullcontext
from dataclasses import asdict
import csv
import hashlib
import json
import math
import os
from pathlib import Path
import time
from unittest.mock import patch

from mc2p.contracts.behavior import BehaviorProfileV0
from mc2p.motion_nav.async_work import AsyncComputationScope, AsyncWorkIdentity, AsyncWorkKind
from mc2p.motion_nav.motion_risk import TaskDamageBudget
from mc2p.motion_nav.ground_modes import observed_ground_mode
from mc2p.motion_nav.motion_worker import MotionSolverWorker
from mc2p.motion_nav.navigation_session import NavigationSession, NavigationSessionProfiles
from mc2p.motion_nav.planner_worker import PlannerWorker
from mc2p.motion_nav.world_model import CellKnowledge, COLLISION_OWNER_BELOW_REACH_CELLS
from mc2p.skills.navigation_session_driver import RuntimeNavigationDriver, RuntimeNavigationDriverState, remote_rejection_can_continue
from scripts.action_continuity_fabric_runtime import ROOT, _hashes
from scripts.d122_fabric_timing import seed_runtime_known_fixture_map
from scripts.d138_continuity_baseline import continuity_metrics
from scripts.r25_planning_information_runtime import _task
from tests.sim.continuity_courses import (
    ContinuityCourse, all_courses, course_scene, long_jump_courses, sprint_courses,
)
from tests.sim.runner import _goal


TERMINAL = {RuntimeNavigationDriverState.SUCCESS,
            RuntimeNavigationDriverState.FAILED,
            RuntimeNavigationDriverState.CANCELLED,
            RuntimeNavigationDriverState.STOPPED,
            RuntimeNavigationDriverState.INTERACTION_REQUIRED}


def selected_courses():
    names = json.loads(os.environ.get('MC2P_D138_COURSES', '[]'))
    courses = all_courses() + long_jump_courses() + sprint_courses() if names else all_courses()
    if not isinstance(names, list) or any(name not in {c.name for c in courses} for name in names):
        raise ValueError('unknown D138 course selection')
    return tuple(c for c in courses if not names or c.name in names)


D142_PUSH_CLEANUP = 'kill @e[tag=mc2p_d142_push]'


def resource_configuration():
    enabled = os.environ.get('MC2P_D143_RESOURCE') == '1'
    food = int(os.environ.get('MC2P_D143_RESOURCE_FOOD', '18'))
    if not 8 <= food <= 19:
        raise ValueError('D143 resource food target must be between 8 and 19')
    if enabled and selected_pushes():
        raise ValueError('--d143-resource cannot combine with --d142-push')
    return enabled, food


def course_fixture_commands(known, *, resource=False):
    environment = ('difficulty normal', 'gamerule doMobSpawning false', 'time set day',
                   'gamerule doDaylightCycle false', 'gamerule doWeatherCycle false',
                   'weather clear') if resource else ('difficulty peaceful',)
    load = known.get('forceload_bounds', (-16, -16, 16, 16))
    return ('forceload add ' + ' '.join(str(value) for value in load), *known['commands'], *environment,
            'gamerule naturalRegeneration false', 'gamemode survival MC2PProbe',
            'effect give MC2PProbe minecraft:instant_health 1 8 true', 'effect clear MC2PProbe')


def resource_drain_commands(*, clear=False):
    return (('effect clear MC2PProbe minecraft:hunger' if clear else
             'effect give MC2PProbe minecraft:hunger 30 99 true'),)


def body_resources(body):
    return dict(food_points=body.food_points, saturation_points=body.saturation_points)


def drain_resources(read_body, observe, fixture_writer, target_food=18, *, max_ticks=600):
    """Wait with the fixture's neutral observation path, before creating navigation.

    Five stable ticks start at the first hunger-free observation after clear.
    Observation gaps cannot establish consecutive stable ticks. The call bound
    also prevents a stalled movement clock from waiting forever.
    """
    start = read_body().movement_tick_id
    cleared = False
    previous = None
    stable_ticks = 0
    result = dict(ticks=0, timed_out=True, clear_movement_tick=None,
                  **body_resources(read_body()))
    fixture_writer(resource_drain_commands())
    try:
        for _ in range(max_ticks):
            observe()
            body = read_body()
            resources = body_resources(body)
            elapsed = body.movement_tick_id - start
            result.update(ticks=elapsed, **resources)
            if elapsed > max_ticks:
                break
            if not cleared:
                if body.saturation_points == 0 and body.food_points <= target_food:
                    fixture_writer(resource_drain_commands(clear=True))
                    cleared = True
                    result['clear_movement_tick'] = body.movement_tick_id
            elif not any(e.effect_id == 'minecraft:hunger' for e in body.status_effects):
                if (previous is not None and resources == previous[1]
                        and body.movement_tick_id == previous[0] + 1):
                    stable_ticks += 1
                else:
                    stable_ticks = 0
                previous = (body.movement_tick_id, resources)
                if (stable_ticks >= 5 and body.saturation_points == 0
                        and body.food_points <= target_food):
                    result['timed_out'] = False
                    break
            else:
                previous = None
                stable_ticks = 0
            if elapsed >= max_ticks:
                break
    finally:
        if not cleared or result['timed_out']:
            fixture_writer(resource_drain_commands(clear=True))
    return result


def resource_changes(rows):
    """Observed navigation deltas only; never attribute them to skipped ticks."""
    changes, previous = [], None
    for row in rows:
        if row.get('phase') not in {'initial', 'navigation'}:
            continue
        values = {key: row.get(key) for key in ('food_points', 'saturation_points')}
        if previous is not None and values != previous[1]:
            changes.append(dict(movement_tick=row['movement_tick'],
                previous_movement_tick=previous[0], before=previous[1], after=values))
        previous = (row['movement_tick'], values)
    return changes


def parse_d142_push(spec):
    """Validate a single independent trial; tick is a nonnegative movement offset."""
    parts = spec.split(':') if isinstance(spec, str) else ()
    if len(parts) != 4:
        raise ValueError('--d142-push expects course:tick:method:direction')
    course, tick, method, direction = parts
    if course not in {c.name for c in all_courses()}:
        raise ValueError(f'unknown D142 push course: {course}')
    if not tick.isascii() or not tick.isdigit():
        raise ValueError('D142 push tick must be a nonnegative integer')
    if method not in {'damage', 'damage-resist'}:
        raise ValueError(f'unknown D142 push method: {method}')
    if direction not in {'fwd', 'back', 'left', 'right'}:
        raise ValueError(f'unknown D142 push direction: {direction}')
    return dict(spec=spec, course=course, tick=int(tick), method=method, direction=direction)


def selected_pushes():
    specs = json.loads(os.environ.get('MC2P_D142_PUSHES', '[]'))
    if not isinstance(specs, list):
        raise ValueError('D142 push selection must be a list of SPEC strings')
    return tuple(parse_d142_push(spec) for spec in specs)


D151_REVISION_SCENES = frozenset(('air-gap', 'edge-longjump', 'edge-jumpgap', 'edge-drop'))


def parse_d151_revise(spec):
    """One independent revision trial, with a movement-tick result delay."""
    parts = spec.split(':') if isinstance(spec, str) else ()
    if len(parts) not in (2, 3):
        raise ValueError('--d151-revise expects angle:delay[:scene]')
    angle, delay = parts[:2]
    if angle not in {'90', '180'}:
        raise ValueError('D151 revise angle must be 90 or 180')
    if not delay.isascii() or not delay.isdigit():
        raise ValueError('D151 revise delay must be a nonnegative integer')
    result = dict(spec=spec, angle=int(angle), delay=int(delay))
    if len(parts) == 3:
        if parts[2] not in D151_REVISION_SCENES:
            raise ValueError(f'unknown D151 revise scene: {parts[2]}')
        result['scene'] = parts[2]
    return result


def selected_revisions():
    specs = json.loads(os.environ.get('MC2P_D151_REVISIONS', '[]'))
    if not isinstance(specs, list):
        raise ValueError('D151 revise selection must be a list of SPEC strings')
    revisions = tuple(parse_d151_revise(spec) for spec in specs)
    if revisions and (selected_pushes() or json.loads(os.environ.get('MC2P_D138_COURSES', '[]'))):
        raise ValueError('--d151-revise cannot combine with --d138-course or --d142-push')
    return revisions


def d151_revision_course(scene=None):
    """An independent field; existing continuity-course collections stay frozen."""
    if scene is not None:
        if scene not in D151_REVISION_SCENES:
            raise ValueError(f'unknown D151 revise scene: {scene}')
        # Eighteen blocks before the edge allow sprint to settle before revision.
        heights = {(x, z): 63 for x in range(-14, 15) for z in range(-14, 18)}
        landing_start = 19 if scene == 'edge-jumpgap' else 18 if scene == 'edge-drop' else 21
        landing_top = 60 if scene == 'edge-drop' else 63
        heights.update({(x, z): landing_top for x in range(-14, 15)
                        for z in range(landing_start, 49)})
        return ContinuityCourse(f'revise-{scene}', heights,
            (.5, 64., .5), (.5, landing_top + 1., 42.5))
    return ContinuityCourse('revise-field',
        {(x, z): 63 for x in range(-14, 15) for z in range(-4, 31)},
        (.5, 64., .5), (.5, 64., 28.5))


def d151_revision_goal(position, angle, scene=None):
    x, y, z = position
    if scene == 'air-gap':
        # The landing lane is x=.5, z=23.5; move eight blocks sideways on its platform.
        return (8.5, 100., 23.5)
    if scene in D151_REVISION_SCENES:
        return (x, y, z - 9.)
    return (x, y, z - 9.) if angle == 180 else (x + 10., y, z)


def d151_revision_ready(body, course, scene=None, previous_body=None):
    """Trigger from observed movement: first airborne frame, or three blocks before edge."""
    if scene == 'air-gap':
        return (previous_body is not None and previous_body.is_on_ground
                and not body.is_on_ground)
    if scene in D151_REVISION_SCENES:
        return body.is_on_ground and 15. <= body.position[2] <= 18.
    origin = course.start
    return math.hypot(body.position[0] - origin[0], body.position[2] - origin[2]) >= 10.


def _d151_body_evidence(body):
    mode = observed_ground_mode(body)
    return dict(movement_tick=body.movement_tick_id, observation_sequence=body.sequence_id,
                position=list(body.position), velocity=list(body.velocity_blocks_per_second),
                mode=None if mode is None else mode.value, on_ground=body.is_on_ground)


class D151DelayedPlannerWorker:
    """Hold only revised results from the borrowed real worker, without waiting."""

    def __init__(self, worker, read_tick, delay_ticks, record_event):
        self.worker, self.read_tick = worker, read_tick
        self.delay_ticks, self.record_event = delay_ticks, record_event
        self._due = {}
        self._held = []
        self._diagnostic_deliveries = []

    @property
    def pid(self):
        return self.worker.pid

    @property
    def outstanding_identities(self):
        return (*self.worker.outstanding_identities,
                *(result.work_identity for _, result in self._held))

    def is_alive(self):
        return self.worker.is_alive()

    def submit_surface_snapshot(self, snapshot, ground_profile, action_profiles, request, *,
                                ground_mode_profile=None):
        submitted_tick = self.read_tick()
        result = self.worker.submit_surface_snapshot(snapshot, ground_profile, action_profiles, request,
            ground_mode_profile=ground_mode_profile)
        if result:
            due = submitted_tick + (self.delay_ticks if request.goal_revision > 1 else 0)
            self._due[request.request_id, request.sequence] = due
            self.record_event(dict(kind='planner_submit', movement_tick=submitted_tick,
                request_id=request.request_id, revision=request.goal_revision, due_movement_tick=due))
        return result

    def poll_available(self):
        current = self.read_tick()
        for candidate in self.worker.poll_available():
            due = self._due.pop((candidate.request_id, candidate.request_sequence), current)
            self._held.append((due, candidate))
        ready = []
        pending = []
        for due, candidate in self._held:
            if current < due:
                pending.append((due, candidate))
            else:
                ready.append(candidate)
                self.record_event(dict(kind='planner_delivery', movement_tick=current,
                    request_id=candidate.request_id, revision=candidate.goal_revision,
                    due_movement_tick=due))
        self._held = pending
        return tuple(ready)

    def poll_latest(self):
        if not self._diagnostic_deliveries:
            self._diagnostic_deliveries.extend(self.poll_available())
        return self._diagnostic_deliveries.pop(0) if self._diagnostic_deliveries else None

    def close(self):
        # The runner owns the real worker across trials; this wrapper borrows it.
        self._due.clear()
        self._held.clear()
        self._diagnostic_deliveries.clear()


def analyze_d151_revision(rows, events, trial):
    """Use observed adjacent ticks and the handoff ruler's .005-block stop rule."""
    revision = next((event for event in events if event['kind'] == 'revision'), None)
    result = dict(status='revision_not_issued' if revision is None else 'revision_issued',
        event=revision, selector_calls=[event for event in events if event['kind'] == 'selector'],
        acceptance_frames=[event for event in events if event['kind'] == 'route_accepted'],
        first_new_input_tick=None, handoff_ticks=None, stop_ticks_total=0,
        stopped_movement_ticks=[], stop_ticks_before_handoff=None, stop_unknown_intervals=[],
        outcome=trial['outcome'], reason=trial['reason'], damage=trial['damage'],
        final_position=trial['final_position'], takeoffs_after_revision=[], final_support_y=None)
    body_observed = [row for row in rows if row['phase'] in {'initial', 'navigation', 'cleanup'}]
    if body_observed and body_observed[-1].get('on_ground') is True:
        # Grounded feet report the observed support surface, including slabs.
        result['final_support_y'] = body_observed[-1]['position'][1]
    if revision is None:
        return result
    for previous, row in zip(body_observed, body_observed[1:]):
        if (row['movement_tick'] - previous['movement_tick'] == 1
                and row['movement_tick'] > revision['movement_tick']
                and previous.get('on_ground') is True and row.get('on_ground') is False):
            result['takeoffs_after_revision'].append(row['movement_tick'])
    applied = [event['movement_tick'] for event in events if event['kind'] == 'new_route_input']
    first_input = min(applied) if applied else None
    stopped, unknown = [], []
    observed = [row for row in rows if row['phase'] in {'initial', 'navigation'}]
    for previous, row in zip(observed, observed[1:]):
        if row['movement_tick'] < revision['movement_tick']:
            continue
        gap = row['movement_tick'] - previous['movement_tick']
        if gap > 1:
            unknown.append([max(revision['movement_tick'], previous['movement_tick'] + 1),
                            row['movement_tick']])
        elif gap == 1 and math.hypot(row['position'][0] - previous['position'][0],
                                    row['position'][2] - previous['position'][2]) <= .005:
            stopped.append(row['movement_tick'])
    result.update(first_new_input_tick=first_input,
        handoff_ticks=None if first_input is None else first_input - revision['movement_tick'],
        stop_ticks_total=len(stopped), stopped_movement_ticks=stopped,
        stop_ticks_before_handoff=None if first_input is None else sum(t <= first_input for t in stopped),
        stop_unknown_intervals=unknown)
    return result


def observe_d151_selector(original, record_event):
    """Script-only observer; the selector's arguments and return value pass through."""
    def select(candidate, frame, *args, **kwargs):
        result = original(candidate, frame, *args, **kwargs)
        record_event(dict(kind='selector', **_d151_body_evidence(frame.body),
            revision=candidate.goal_revision, success=result is not None,
            selected_node=None if result is None else list(result.following.position),
            path_index=None if result is None else result.path_index,
            connection_length=None if result is None else result.length_blocks))
        return result
    return select


def d142_push_direction(start, goal, direction):
    """Course forward and left=(fz, 0, -fx), matching the D142 simulation ruler."""
    dx, dz = goal[0] - start[0], goal[2] - start[2]
    length = math.hypot(dx, dz)
    if not length:
        raise ValueError('course needs a horizontal direction')
    fx, fz = dx / length, dz / length
    x, z = dict(fwd=(fx, fz), back=(-fx, -fz), left=(fz, -fx), right=(-fz, fx))[direction]
    return tuple(v if v else 0. for v in (x, 0., z))


def d142_push_commands(position, direction):
    x, y, z = (p - 1.5 * d for p, d in zip(position, direction))
    return (f'summon minecraft:marker {x:.3f} {y:.3f} {z:.3f} '
            '{Tags:["mc2p_d142_push"]}',
            'damage MC2PProbe 1 minecraft:mob_attack by @e[tag=mc2p_d142_push,limit=1]',
            D142_PUSH_CLEANUP)


def analyze_d142_push(frames, event, trial):
    """Measure observed velocity deltas (blocks/s), without inventing skipped ticks.

    The command-frame velocity is the baseline, not an effect of the command.
    A detected change is an observation, not proof that damage caused the change.
    Health delta uses the last observation before the change as its baseline.
    """
    result = dict(status='push_not_issued' if event is None else 'no_velocity_change_observed',
        latency_ticks=None, velocity_change_movement_tick=None, velocity_observation_gap_ticks=None,
        velocity_before_blocks_per_second=None, velocity_after_blocks_per_second=None,
        velocity_delta_blocks_per_second=None, velocity_delta_blocks_per_tick=None,
        health_before_velocity_change=None, minimum_health_10_ticks=None,
        minimum_health_change_10_ticks=None, health_window_end_tick=None,
        health_observed_through_tick=None, health_window_complete=False,
        outcome=trial['outcome'], reason=trial['reason'], damage=trial['damage'])
    if event is None:
        return result
    previous = event
    for row in frames:
        if (row['movement_tick'] < event['movement_tick']
                or row['observation_sequence'] <= event['observation_sequence']):
            continue
        delta = [b - a for a, b in zip(previous['velocity'], row['velocity'])]
        projection = delta[0] * event['push_direction'][0] + delta[2] * event['push_direction'][2]
        if projection > 1.0 or delta[1] > 2.0:
            tick, health = row['movement_tick'], previous['health']
            window = [r for r in frames if tick <= r['movement_tick'] <= tick + 10]
            lowest = min(r['health'] for r in window)
            result.update(status='velocity_change_observed',
                latency_ticks=tick - event['movement_tick'], velocity_change_movement_tick=tick,
                velocity_observation_gap_ticks=tick - previous['movement_tick'],
                velocity_before_blocks_per_second=list(previous['velocity']),
                velocity_after_blocks_per_second=list(row['velocity']),
                velocity_delta_blocks_per_second=delta,
                velocity_delta_blocks_per_tick=[v / 20 for v in delta],
                health_before_velocity_change=health, minimum_health_10_ticks=lowest,
                minimum_health_change_10_ticks=lowest - health, health_window_end_tick=tick + 10,
                health_observed_through_tick=max(r['movement_tick'] for r in window),
                health_window_complete=any(r['movement_tick'] >= tick + 10 for r in frames))
            break
        previous = row
    return result


def _digest(payload):
    return hashlib.sha256(json.dumps(payload, sort_keys=True, separators=(',', ':')).encode('utf-8')).hexdigest()


def _source_hashes():
    return {**_hashes(), **{name: hashlib.sha256((ROOT / name).read_bytes()).hexdigest() for name in (
        'scripts/d138_continuity_fabric_runtime.py', 'scripts/d138_continuity_baseline.py',
        'scripts/d122_fabric_timing.py', 'tests/sim/continuity_courses.py', 'tests/sim/runner.py')}}


def _fill_rows(phase, material, low, high):
    """Tile a cuboid into legal /fill volumes; preserve legacy layer order."""
    x0, y0, z0 = low
    x1, y1, z1 = high
    rows = []
    for x in range(x0, x1 + 1, 32768):
        end_x = min(x + 32767, x1)
        z_span = 32768 // (end_x - x + 1)
        for z in range(z0, z1 + 1, z_span):
            end_z = min(z + z_span - 1, z1)
            layers = 32768 // ((end_x - x + 1) * (end_z - z + 1))
            rows.extend(dict(phase=phase, material=material, low=(x, y, z),
                             high=(end_x, min(y + layers - 1, y1), end_z))
                        for y in range(y0, y1 + 1, layers))
    return rows


# These ten fixtures are frozen measurement baselines, including the old air
# clipping at +/-18. New fixtures cover their complete ten-cell course margin.
_FROZEN_FIXTURE_NAMES = frozenset((
    'flat', 'gap-walk-gap', 'gap-gap-2', 'gap-gap-1', 'steps-up', 'gap-then-up',
    'up-then-gap', 'down-then-gap', 'hill-switchback', 'hill-pyramid'))


def known_course_fixture(course):
    """Derive server commands and oracle facts from these ordered cuboid rows."""
    profiles = NavigationSessionProfiles.load(ROOT / 'config/motion-navigation')
    extra_top = max((math.ceil(max((point[1] for point in profile.reference_positions), default=0.))
                     for profile in profiles.action_profiles.values() if hasattr(profile, 'mode')), default=0)
    # Match the coordinator's expanded feet bounds (+/-4), snapshot support and
    # two body cells, then leave two known cells beyond both vertical limits.
    y_min = min(math.floor(course.start[1]), math.floor(course.goal[1])) + 36 - 4 - 1 \
        - COLLISION_OWNER_BELOW_REACH_CELLS - 2
    y_max = max(math.floor(course.start[1]), math.floor(course.goal[1])) + 36 + 4 + 1 + extra_top + 2
    is_long_jump = course.name in {c.name for c in long_jump_courses()}
    scene = course_scene(course).with_floor() if is_long_jump else course_scene(course)
    if is_long_jump:
        y_min = min(y_min, scene.volume[1][0] + 36)
        y_max = max(y_max, scene.volume[1][1] + 36)
    floor_low = min(y for _, y, _ in scene.solids) + 36 if is_long_jump else 88
    clear_low, clear_high = min(floor_low, y_min), max(111, y_max)
    xs, zs = zip(*course.heights)
    x_min, x_max = min(xs) - 10, max(xs) + 10
    z_min, z_max = min(zs) - 10, max(zs) + 10
    cx0, cx1, cz0, cz1 = (-18, 18, -18, 18) if course.name in _FROZEN_FIXTURE_NAMES \
        else (x_min, x_max, z_min, z_max)
    rows = _fill_rows('clear', 'minecraft:air', (cx0, clear_low, cz0), (cx1, clear_high, cz1))
    if is_long_jump:
        # The new courses share the simulator's exact solids, including its
        # three-layer pit floor. Existing 17 fixtures retain their frozen rows.
        columns = {}
        for (x, y, z), material in sorted(scene.solids.items()):
            column = columns.setdefault((x, z), [])
            if column and column[-1][2] == material and column[-1][1] + 1 == y:
                low, _, _ = column[-1]
                column[-1] = (low, y, material)
            else:
                column.append((y, y, material))
        for (x, z), spans in columns.items():
            rows.extend(dict(phase='terrain', material=material,
                             low=(x, low + 36, z), high=(x, high + 36, z))
                        for low, high, material in spans)
    else:
        rows.extend(_fill_rows('floor', 'minecraft:stone', (cx0, 89, cz0), (cx1, 89, cz1)))
        for (x, z), top in sorted(course.heights.items()):
            rows.append(dict(phase='terrain', material='minecraft:stone',
                             low=(x, 96, z), high=(x, top + 36, z)))
        for x, z in sorted(course.top_slabs):
            position = (x, course.heights[x, z] + 36, z)
            rows.append(dict(phase='terrain', material='minecraft:smooth_stone_slab[type=bottom]',
                             low=position, high=position))
    final, commands = {}, []
    for row in rows:
        x0, y0, z0 = row['low']
        x1, y1, z1 = row['high']
        commands.append(f"fill {x0} {y0} {z0} {x1} {y1} {z1} {row['material']} replace")
        for x in range(x0, x1 + 1):
            for y in range(y0, y1 + 1):
                for z in range(z0, z1 + 1):
                    final[x, y, z] = None if row['phase'] == 'clear' else row['material']
    blocks = {p: scene.geometry(material) for p, material in final.items() if material is not None}
    # Keep only cleared air inside the planning margin; the rest stays unknown.
    air = tuple(sorted(p for p, material in final.items() if material is None
                       and x_min <= p[0] <= x_max and z_min <= p[2] <= z_max
                       and y_min <= p[1] <= y_max))
    facts = dict(blocks=[[*p, b.material_key] for p, b in sorted(blocks.items())], air=air)
    shapes = [[*p, b.collision_kind, [box.as_tuple() for box in b.boxes], b.fluid]
              for p, b in sorted(blocks.items()) if b.collision_kind != 'full_cube']
    if shapes:
        facts['shapes'] = shapes
    known = dict(server_rows=rows, commands=tuple(commands), blocks=blocks, air=air,
                 rows_sha256=_digest(rows), facts_sha256=_digest(facts))
    if course.name == 'revise-field' or course.name in {f'revise-{scene}' for scene in D151_REVISION_SCENES}:
        known['forceload_bounds'] = (cx0, cz0, cx1, cz1)
    return known


def _known_map_mismatches(world, known):
    """Read the Runtime world view; unknown cells cannot confirm fixture truth."""
    mismatches = [p for p in known['air'] if world.cell(p).knowledge is not CellKnowledge.AIR]
    for position, expected in known['blocks'].items():
        fact = world.cell(position)
        if fact.knowledge is not CellKnowledge.BLOCK or fact.block != expected:
            mismatches.append(position)
    return sorted(mismatches)


def _motion_solve_diagnostics(session):
    """Freeze existing read-only evidence, without estimating missing endpoints.

    active_window / begin describe the coordinator's request registration, which
    can precede worker submission. Admissions carry monotonic time, not a tick.
    """
    rows = []
    for diagnostics in session.async_work_diagnostics:
        active = diagnostics.active_identity
        if active is not None and active.work_kind is not AsyncWorkKind.MOTION_SOLVE:
            active = None
        events = [asdict(event) for event in diagnostics.events
                  if event.identity.work_kind is AsyncWorkKind.MOTION_SOLVE]
        admissions = [asdict(record) for record in diagnostics.admissions
                      if record.identity.work_kind is AsyncWorkKind.MOTION_SOLVE]
        if active is not None or events or admissions:
            rows.append(dict(owner_instance_id=diagnostics.owner_instance_id,
                active_identity=None if active is None else asdict(active),
                active_window=None if active is None else asdict(diagnostics.active_window),
                events=events, admissions=admissions))
    return rows


def _motion_solve_timing(session, movement_tick):
    """Drain only new timing events; publishing a tick never polls the worker."""
    session.publish_motion_solve_diagnostic_tick(movement_tick)
    return session.drain_motion_solve_timing()


def solve_timing_rows(frames):
    """Join incremental events into one row per request, retaining missing endpoints.

    Receiver ticks label the latest published observation. Only processed_movement_tick
    is the actual coordinator decision tick. Wall-clock durations always use perf_counter_ns.
    Legacy results with completion=0 have no measured worker endpoints.
    """
    requests = {}

    def request(trial, identity):
        return requests.setdefault((trial, identity), dict(trial=trial, identity=identity,
            begin_monotonic_ns=None, worker_submit_monotonic_ns=None,
            worker_started_monotonic_ns=None, worker_completed_monotonic_ns=None,
            receiver_monotonic_ns=None, processed_monotonic_ns=None,
            worker_submit_tick=None, receiver_observation_tick=None, processed_movement_tick=None,
            disposition=None, reason=None, solve_status=None, candidates_evaluated=None,
            earliest_start_tick=None, latest_start_tick=None, entry_prefix_length=None))

    for frame in frames:
        trial = frame.get('trial')
        for diagnostics in frame.get('motion_solve_diagnostics', ()):
            for event in diagnostics['events']:
                if event['operation'] == 'begin':
                    identity = event['identity']
                    # Recreate the same key used by existing inbox diagnostics.
                    scope = AsyncComputationScope(**identity['scope'])
                    key = repr(AsyncWorkIdentity(scope, identity['owner_instance_id'],
                        AsyncWorkKind(identity['work_kind']), identity['subject_id'], identity['revision']).key)
                    row = request(trial, key)
                    if row['begin_monotonic_ns'] is None:
                        row['begin_monotonic_ns'] = event['monotonic_ns']
        for event in frame.get('motion_solve_timing', ()):
            row = request(trial, event['identity'])
            for key in ('earliest_start_tick', 'latest_start_tick', 'entry_prefix_length'):
                if event.get(key) is not None:
                    row[key] = event[key]
            if event['event'] == 'worker_submit' and row['worker_submit_monotonic_ns'] is None:
                row.update(worker_submit_monotonic_ns=event['monotonic_ns'],
                           worker_submit_tick=event['worker_submit_tick'])
            elif event['event'] == 'receiver_observed_result' and row['receiver_monotonic_ns'] is None:
                completed, elapsed = event.get('worker_completed_monotonic_ns'), event.get('worker_elapsed_ns')
                measured = completed is not None and completed > 0 and elapsed is not None
                row.update(receiver_monotonic_ns=event['monotonic_ns'],
                    receiver_observation_tick=event['movement_tick'],
                    worker_completed_monotonic_ns=completed if measured else None,
                    worker_started_monotonic_ns=completed - elapsed if measured else None,
                    solve_status=event.get('solve_status'), candidates_evaluated=event.get('candidates_evaluated'))
            elif event['event'] == 'coordinator_processed_result' and row['processed_monotonic_ns'] is None:
                row.update(processed_monotonic_ns=event['monotonic_ns'],
                    processed_movement_tick=event['movement_tick'], disposition=event['disposition'],
                    reason=event['reason'])
    for row in requests.values():
        for name, start, end in (
                ('begin_to_submit_ms', 'begin_monotonic_ns', 'worker_submit_monotonic_ns'),
                ('submit_to_start_ms', 'worker_submit_monotonic_ns', 'worker_started_monotonic_ns'),
                ('compute_ms', 'worker_started_monotonic_ns', 'worker_completed_monotonic_ns'),
                ('complete_to_receive_ms', 'worker_completed_monotonic_ns', 'receiver_monotonic_ns'),
                ('receive_to_process_ms', 'receiver_monotonic_ns', 'processed_monotonic_ns'),
                ('submit_to_process_ms', 'worker_submit_monotonic_ns', 'processed_monotonic_ns')):
            row[name] = None if row[start] is None or row[end] is None else (row[end] - row[start]) / 1_000_000
        row['missing_endpoints'] = ','.join(key for key in (
            'worker_submit_monotonic_ns', 'worker_started_monotonic_ns', 'worker_completed_monotonic_ns',
            'receiver_monotonic_ns', 'processed_monotonic_ns') if row[key] is None)
    return list(requests.values())


def write_solve_timing_report(frames_path, output_path):
    """Read a frames JSONL file and write a UTF-8 CSV, one row per request."""
    with Path(frames_path).open(encoding='utf-8') as stream:
        rows = solve_timing_rows(json.loads(line) for line in stream if line.strip())
    with Path(output_path).open('w', encoding='utf-8', newline='\n') as stream:
        if rows:
            writer = csv.DictWriter(stream, fieldnames=list(rows[0]), lineterminator='\n')
            writer.writeheader()
            writer.writerows(rows)
    return rows


def frames_to_movement_ticks(rows):
    """Expand (previous observation tick, current tick], preserving actual inputs.

    Initial rows anchor the first interval and are not emitted. Intermediate
    ticks hold the previous observed body and diagnostics; only the final tick
    receives the new observation. This is a marked estimate, not a physics replay.
    """
    trace, previous = [], None
    for row in rows:
        if row['phase'] == 'initial':
            previous = row
            continue
        end = row['movement_tick']
        samples = {s['movement_tick_id']: s for s in row['input_samples']}
        before = previous['movement_tick'] if previous is not None else row.get(
            'movement_tick_before', min(samples, default=end) - 1)
        if end < before:
            raise ValueError('movement tick moved backwards')
        for tick in range(before + 1, end + 1):
            interpolated = tick != end
            if interpolated and previous is None:
                raise ValueError('multi-tick first frame needs an initial body observation')
            source = previous if interpolated else row
            value = {key: source[key] for key in (
                'position', 'velocity', 'on_ground', 'pose', 'controller_ids',
                'body_control_activities', 'planning_work_owned', 'source_bound',
                'action_kind', 'controller_phase', 'goal_satisfied', 'driver_state') if key in source}
            value.update(movement_tick=tick, velocity=[v / 20 for v in source['velocity']],
                         sampled_input=dict(samples.get(tick, {})), interpolated=interpolated,
                         input_sample_missing=tick not in samples)
            trace.append(value)
        previous = row
    return trace


def delivery_latency_metrics(rows):
    """Pair request ids across frames; use first actual application minus basis tick.

    Same tick ruler as T1. All navigation/cleanup requests are retained here,
    including solve-first requests; no artificial delays are injected by D138.
    Requests without application evidence do not become zero-latency samples.
    """
    requests, first_application = {}, {}
    for row in rows:
        sequence = row.get('action_request_sequence')
        if sequence is not None:
            requests.setdefault(sequence, row)
        for sample in row['input_samples']:
            sequence = sample.get('request_sequence_id')
            # Neutral input can be a deliberately applied request (T1).
            if sequence is not None and sample.get('state') in {'default_active', 'leased', 'neutral'}:
                tick = sample['movement_tick_id']
                first_application[sequence] = min(tick, first_application.get(sequence, tick))
    samples, histogram, missing_basis, no_application = [], {}, [], []
    for sequence, row in requests.items():
        basis = row.get('basis_movement_tick')
        if basis is None:
            missing_basis.append(sequence)
        elif sequence not in first_application:
            no_application.append(sequence)
        else:
            applied = first_application[sequence]
            latency = applied - basis
            histogram[str(latency)] = histogram.get(str(latency), 0) + 1
            samples.append(dict(request_sequence_id=sequence, basis_movement_tick=basis,
                                first_application_tick=applied, latency_ticks=latency, phase=row['phase']))
    values = sorted(s['latency_ticks'] for s in samples)
    return dict(scope='all navigation and cleanup requests, including solve-first requests',
                request_count=len(requests), samples=samples, histogram_ticks=histogram,
                sample_count=len(values), min_ticks=min(values) if values else None,
                p50_ticks=values[math.ceil(.5 * len(values))-1] if values else None,
                p95_ticks=values[math.ceil(.95 * len(values))-1] if values else None,
                max_ticks=max(values) if values else None,
                missing_basis_requests=missing_basis,
                no_observed_application_requests=no_application)


def observation_dispatch_metrics(rows):
    """All dispatched navigation/cleanup requests, nearest-rank percentiles."""
    values = sorted(row['observation_to_dispatch_ns'] for row in rows
                    if row.get('action_request_sequence') is not None
                    and row.get('observation_to_dispatch_ns') is not None)
    return dict(sample_count=len(values),
                p50_ns=values[math.ceil(.5 * len(values))-1] if values else None,
                p95_ns=values[math.ceil(.95 * len(values))-1] if values else None,
                max_ns=max(values) if values else None,
                missing_timing_requests=[row['action_request_sequence'] for row in rows
                    if row.get('action_request_sequence') is not None
                    and row.get('observation_to_dispatch_ns') is None])


def sync_takeoff_timing_metrics(rows):
    """Join first program input to client evidence; never infer missing success.

    Retry linkage requires the same coordinator/action. Replanning leaves delay
    unknown. Program start can precede the program's jump input.
    """
    applications, missed = {}, set()
    for row in rows:
        for sample in (*row.get('input_samples', ()), *row.get('client_input_applications', ())):
            sequence = sample.get('request_sequence_id')
            if sequence is not None and sample.get('state') in {'default_active', 'leased', 'neutral'}:
                tick = sample['movement_tick_id']
                applications[sequence] = min(tick, applications.get(sequence, tick))
        for event in row.get('client_timing_events', ()):
            sequence, status = event['request_sequence_id'], event['status']
            if status == 'window_applied':
                tick = event['movement_tick_id']
                applications[sequence] = min(tick, applications.get(sequence, tick))
            elif status == 'window_missed':
                missed.add(sequence)
    starts = []
    for row in rows:
        decision = row.get('program_input', {})
        if decision.get('verified_command_index') != 0:
            continue
        for check in row.get('sync_takeoff_checks', ()):
            if check.get('admission_status') != 'ready' or check['action_index'] != decision['action_index']:
                continue
            sequence = row.get('action_request_sequence')
            expected = decision['expected_movement_tick']
            receipt = row.get('client_receipt') or {}
            expired = sequence in missed or (receipt.get('status') == 'rejected'
                and receipt.get('reason') in {'first_effect_window_expired', 'window_expired', 'window_missed'})
            selected = decision.get('request_matches_program', False)
            starts.append(dict(**check, coordinator=row['sync_takeoff_coordinator'],
                request_sequence_id=sequence, expected_movement_tick=expected,
                actual_first_application_tick=applications.get(sequence) if selected else None,
                request_matches_program=selected,
                observation_to_dispatch_ns=row.get('observation_to_dispatch_ns'),
                client_receipt=receipt, client_window_expired=expired,
                program_input_jump=decision.get('jump'),
                selected_movement_intent=dict(row.get('selected_intents', ())).get('movement')))
    for start in starts:
        actual = start['actual_first_application_tick']
        if actual is None and start['client_window_expired']:
            actual = next((candidate['actual_first_application_tick'] for candidate in starts
                if candidate['coordinator'] == start['coordinator']
                and candidate['action_index'] == start['action_index']
                and candidate['expected_movement_tick'] > start['expected_movement_tick']
                and candidate['actual_first_application_tick'] is not None), None)
        delay = None if actual is None else max(0, actual - start['expected_movement_tick'])
        start.update(eventual_first_application_tick=actual, delay_ticks=delay,
                     delayed=None if delay is None else delay > 0)
    return starts


def run_d138_continuity_runtime(runtime, backend, episode, directory, deadline_ns,
                                fixture_writer, *, trace_owns_diagnostics=False, risk_tiered_tracking=None):
    from mc2p.motion_nav.actions.contracts import SolveTiming
    from mc2p.motion_nav.actions.registry import ACTION_REGISTRY
    sync_takeoff_kinds = frozenset(spec.kind_name for spec in ACTION_REGISTRY.specs
                                   if spec.solve_timing is SolveTiming.SYNC_TAKEOFF)
    risk_tiered_tracking = fabric_tracking_setting(risk_tiered_tracking)
    route_admitter = tracking_admitter(risk_tiered_tracking)
    resource, resource_food = resource_configuration()
    pushes = selected_pushes()
    revisions = selected_revisions()
    if revisions:
        courses = tuple(d151_revision_course(revision.get('scene')) for revision in revisions)
    elif pushes:
        if json.loads(os.environ.get('MC2P_D138_COURSES', '[]')):
            raise ValueError('--d142-push cannot combine with --d138-course')
        by_name = {c.name: c for c in all_courses()}
        courses = tuple(by_name[p['course']] for p in pushes)
    else:
        courses = selected_courses()
    directory = Path(directory)
    directory.mkdir(parents=True, exist_ok=True)
    profile, task = BehaviorProfileV0(), _task(deadline_ns)
    profiles = NavigationSessionProfiles.load(ROOT / 'config/motion-navigation')
    trials, diagnostic_rows, observation_ticks = [], [], {}
    summary = dict(risk_tiered_tracking=risk_tiered_tracking, probe='d138-continuity-formal-fabric', trials=trials, passed=False,
                   selected_courses=[c.name for c in courses], stopped=False, stop_reason=None,
                   action_schema=getattr(backend, 'negotiated_action_schema', None),
                   sync_takeoff_kinds=sorted(sync_takeoff_kinds),
                   shared_workers=True, worker_readiness=dict(method='is_alive',
                       planner_alive_before_first_course=False, motion_alive_before_first_course=False,
                       compute_readiness_verified=False),
                   sources=_source_hashes(), simulation_is_not_fabric=True,
                   d143_resource=resource, d143_resource_food=resource_food)

    if pushes:
        summary['d142_push'] = []
    if revisions:
        summary['d151_revise'] = []

    def next_deadline():
        return min(deadline_ns, time.perf_counter_ns() + 5_000_000_000)

    def diagnostic():
        observation_ticks[runtime.observation.sequence_id] = (
            runtime.navigation_observation_adapter.latest_frame.body.movement_tick_id)
        diagnostic_rows.append(dict(episode_id=episode,
            observation_sequence_id=runtime.observation.sequence_id,
            diagnostics=backend.last_diagnostics))

    def observe():
        result = runtime.step(task, profile, next_deadline())
        diagnostic()
        if result.report.failure is not None:
            raise RuntimeError(result.report.failure)

    def teleport(position):
        x, y, z = position
        # The client can push the body out of the previous course's blocks
        # before their removal arrives, so a missed teleport is re-sent.
        for _ in range(3):
            fixture_writer((f'tp MC2PProbe {x} {y} {z} 0 0',))
            for _ in range(10):
                observe()
                body = runtime.navigation_observation_adapter.latest_frame.body
                if math.dist(body.position, position) < .08 and body.is_on_ground:
                    return
        raise RuntimeError('fixture teleport was not observed on its support')

    diagnostic()
    # D139/T36: a resident bot borrows the same workers for successive goals.
    # closing also covers fixture errors and a failed second worker construction.
    with closing(PlannerWorker()) as planner_worker, \
            closing(MotionSolverWorker(max_pending=4)) as motion_worker, \
            (directory / 'd138-continuity-frames.jsonl').open('a', encoding='utf-8', newline='\n') as stream, \
            ((directory / 'd142-push-events.jsonl').open('a', encoding='utf-8', newline='\n')
             if pushes else nullcontext(None)) as push_stream, \
            ((directory / 'd151-revise-events.jsonl').open('a', encoding='utf-8', newline='\n')
             if revisions else nullcontext(None)) as revise_stream:
        ready_deadline = min(deadline_ns, time.perf_counter_ns() + 10_000_000_000)
        readiness = summary['worker_readiness']
        while True:
            readiness.update(planner_alive_before_first_course=planner_worker.is_alive(),
                             motion_alive_before_first_course=motion_worker.is_alive())
            if readiness['planner_alive_before_first_course'] and readiness['motion_alive_before_first_course']:
                break
            if time.perf_counter_ns() >= ready_deadline:
                raise TimeoutError('D138 worker process liveness check timed out')
            time.sleep(.01)
        # is_alive confirms process liveness, not completion of Windows imports.
        # No planning warmup is performed; the summary preserves this boundary.
        for index, course in enumerate(courses):
            push = pushes[index] if pushes else None
            revision = revisions[index] if revisions else None
            name = (f'd151-revise-{index + 1:03d}-{revision["angle"]}-{revision["delay"]}'
                    + (f'-{revision["scene"]}' if revision.get('scene') else '')
                    if revision else course.name if push is None
                    else f'd142-push-{index + 1:03d}-{course.name}')
            push_event = navigation_start_tick = None
            revision_event = selector_patch = previous_revision_body = None
            revision_events, revised_route_ids = [], set()
            written_revision_events = 0
            push_direction = None if push is None else d142_push_direction(
                course.start, course.goal, push['direction'])
            session = driver = None
            rows, activity_by_sequence, coordinator_ids = [], {}, {}
            started = time.perf_counter_ns()
            trial = dict(id=name, outcome='not_started', reason=None, passed=False,
                         damage=None, damage_budget=course.damage_budget, movement_ticks=None,
                         resource_drain=None, resource_changes=[],
                         known_map_consistency=dict(attempts=0, mismatches_first=None, mismatches_last=None))

            def record(row):
                rows.append(row)
                stream.write(json.dumps(row, ensure_ascii=False, allow_nan=False) + '\n')
                stream.flush()

            def emit_revision(event):
                revision_events.append(dict(trial=name, **event))

            def flush_revision_events():
                nonlocal written_revision_events
                if revise_stream is None:
                    return
                for event in revision_events[written_revision_events:]:
                    revise_stream.write(json.dumps(event, ensure_ascii=False, allow_nan=False) + '\n')
                revise_stream.flush()
                written_revision_events = len(revision_events)

            def body_row(phase):
                body = runtime.navigation_observation_adapter.latest_frame.body
                diagnostics = session.diagnostics
                return dict(trial=name, phase=phase, frame=len(rows),
                    observation_sequence=body.sequence_id, movement_tick=body.movement_tick_id,
                    position=body.position, velocity=body.velocity_blocks_per_second,
                    on_ground=body.is_on_ground, pose=body.pose, yaw=body.yaw_radians,
                    health=body.health_points, state=driver.state.value, reason=driver.reason,
                    **body_resources(body),
                    status_effects=[dict(effect_id=e.effect_id, amplifier=e.amplifier)
                                    for e in body.status_effects],
                    driver_state=driver.state.value, action_kind=diagnostics.action_kind,
                    controller_phase=diagnostics.controller_phase,
                    goal_satisfied=all(lo <= v <= hi for lo, v, hi in zip(
                        goal.region.as_tuple()[:3], body.position, goal.region.as_tuple()[3:])),
                    controller_ids=diagnostics.controller_ids, source_bound=driver.source is not None,
                    body_control_activities=[asdict(a) for a in diagnostics.body_control_activities],
                    planning_work_owned=diagnostics.planning_work_owned,
                    motion_solve_diagnostics=_motion_solve_diagnostics(session),
                    motion_solve_timing=_motion_solve_timing(session, body.movement_tick_id))

            def issue_push(body):
                nonlocal push_event
                offset = body.movement_tick_id - navigation_start_tick
                if push_event is not None or offset < push['tick']:
                    return
                commands = d142_push_commands(body.position, push_direction)
                event = dict(trial=name, spec=push['spec'], requested_tick=push['tick'],
                    navigation_start_movement_tick=navigation_start_tick,
                    observation_sequence=body.sequence_id, movement_tick=body.movement_tick_id,
                    movement_tick_offset=offset, commands=list(commands), push_direction=list(push_direction),
                    position=list(body.position), velocity=list(body.velocity_blocks_per_second),
                    health=body.health_points)
                # One console batch, immediately after observing the target tick.
                fixture_writer(commands)
                push_event = event
                push_stream.write(json.dumps(event, ensure_ascii=False, allow_nan=False) + '\n')
                push_stream.flush()

            def issue_revision(body):
                nonlocal revision_event, goal, previous_revision_body
                ready = d151_revision_ready(body, course, revision.get('scene'), previous_revision_body)
                previous_revision_body = body
                if revision_event is not None or not ready:
                    return
                position = d151_revision_goal(body.position, revision['angle'], revision.get('scene'))
                revised_goal = _goal(position, policy)
                accepted = driver.replace_goal(name, 2, revised_goal, time.perf_counter_ns(),
                                               damage_budget=damage_budget)
                revision_event = dict(kind='revision', spec=revision['spec'], angle=revision['angle'],
                    delay=revision['delay'], revision=2, accepted=accepted,
                    navigation_start_movement_tick=navigation_start_tick,
                    movement_tick_offset=body.movement_tick_id - navigation_start_tick,
                    new_goal=list(position), **_d151_body_evidence(body))
                emit_revision(revision_event)
                if accepted:
                    goal = revised_goal

            def tick(phase):
                # Capture the anchor now, but keep disk I/O after the first frame.
                initial = body_row('initial') if not rows else None
                if initial is not None:
                    initial.update(input_samples=[])
                before = runtime.navigation_observation_adapter.latest_frame.body
                if push is not None and phase == 'navigation' and initial is not None:
                    issue_push(before)  # Offset zero uses the navigation anchor.
                if revision is not None and phase == 'navigation':
                    issue_revision(before)
                previous_route = None if revision is None else session.active_route
                received_ns = getattr(runtime.observation, 'received_at_monotonic_ns', None)
                begun = time.perf_counter_ns()
                controls = driver.prepare_proposals(next_deadline())
                prepared = time.perf_counter_ns()
                if revision is not None:
                    route = session.active_route
                    if (route is not None and route.goal_revision == 2
                            and (previous_route is None or route.route_id != previous_route.route_id)):
                        revised_route_ids.add(route.route_id)
                        emit_revision(dict(kind='route_accepted', movement_tick=before.movement_tick_id,
                            observation_sequence=before.sequence_id, route_id=route.route_id,
                            revision=route.goal_revision, prepare_ns=prepared - begun))
                coordinator = getattr(session, '_coordinator', None)
                coordinator_key = None if coordinator is None else coordinator_ids.setdefault(
                    coordinator, len(coordinator_ids) + 1)
                checks = [dict(check) for check in getattr(coordinator, 'sync_takeoff_checks', ())
                          if check['movement_tick'] == before.movement_tick_id]
                decision = getattr(session, '_last_decision', None)
                program_input = {} if decision is None else dict(
                    action_index=decision.action_index, verified_command_index=decision.verified_command_index,
                    expected_movement_tick=decision.expected_movement_tick, jump=decision.movement.jump)
                result = runtime.control_frame(task, profile, next_deadline(), proposals=controls)
                driver.adopt_result(result)
                finished = time.perf_counter_ns()
                if push is not None and phase == 'navigation':
                    issue_push(runtime.navigation_observation_adapter.latest_frame.body)
                if initial is not None:
                    record(initial)
                diagnostic()
                body = runtime.navigation_observation_adapter.latest_frame.body
                fd = driver.last_frame_diagnostics
                if fd.action_request_sequence is not None:
                    activity_by_sequence[fd.action_request_sequence] = fd.movement_activity
                samples = runtime.input_ledger.samples_between(before.movement_tick_id + 1, body.movement_tick_id)
                unowned, outside, late_neutral, records = [], [], [], []
                for sample in samples:
                    activity = activity_by_sequence.get(sample.request_sequence_id)
                    if (revision is not None and phase == 'navigation' and activity is not None
                            and activity.route_id in revised_route_ids
                            and any((sample.forward, sample.strafe, sample.jump, sample.sneak, sample.sprint))
                            and not any(event['kind'] == 'new_route_input' for event in revision_events)):
                        emit_revision(dict(kind='new_route_input', movement_tick=sample.movement_tick_id,
                            route_id=activity.route_id, request_sequence_id=sample.request_sequence_id))
                    if any((sample.forward, sample.strafe, sample.jump, sample.sneak, sample.sprint)) and activity_by_sequence.get(sample.request_sequence_id) is None:
                        unowned.append(sample.movement_tick_id)
                    entry = None if sample.request_sequence_id is None else runtime.input_ledger.record(sample.request_sequence_id)
                    if entry is not None:
                        records.append(asdict(entry))
                        if entry.status.value == 'applied_outside_window':
                            # A neutral input arriving late moves nothing, so it is only counted.
                            active = any((sample.forward, sample.strafe, sample.jump, sample.sneak, sample.sprint))
                            (outside if active else late_neutral).append(entry.control_sequence)
                row = body_row(phase)
                action = None if result.decision is None else result.decision.action
                basis_sequence = None if action is None else action.observation_sequence_id
                if decision is not None:
                    window = getattr(action, 'first_effect_window', None)
                    program_input['request_matches_program'] = (action is not None
                        and action.movement == decision.movement and window is not None
                        and window.earliest_tick == decision.expected_movement_tick)
                dispatched_ns = getattr(result, 'dispatched_monotonic_ns', None)
                receipt = getattr(getattr(result, 'backend_result', None), 'receipt', None)
                row.update(movement_tick_before=before.movement_tick_id,
                    basis_observation_sequence=basis_sequence,
                    basis_movement_tick=observation_ticks.get(basis_sequence),
                    action_request_sequence=fd.action_request_sequence,
                    input_samples=[asdict(s) for s in samples], input_records=records,
                    winning_activity=None if fd.movement_activity is None else asdict(fd.movement_activity),
                    selected_intents=fd.selected_intents, suppressed_intents=fd.suppressed_intents,
                    prepare_ns=prepared-begun, roundtrip_ns=finished-begun,
                    observation_received_monotonic_ns=received_ns, dispatched_monotonic_ns=dispatched_ns,
                    observation_to_dispatch_ns=(None if received_ns is None or dispatched_ns is None
                                                else dispatched_ns-received_ns),
                    sync_takeoff_coordinator=coordinator_key, sync_takeoff_checks=checks,
                    sync_takeoff_check_count=getattr(coordinator, 'sync_takeoff_check_count', 0),
                    sync_takeoff_checks_dropped=getattr(coordinator, 'sync_takeoff_checks_dropped', 0),
                    program_input=program_input,
                    client_receipt=None if receipt is None else dict(status=receipt.status, reason=receipt.reason),
                    client_timing_events=[asdict(event) for event in getattr(receipt, 'timing_events', ())],
                    client_input_applications=[asdict(sample) for sample in getattr(receipt, 'input_applications', ())],
                    unowned_active_input_ticks=unowned, outside_window_sequences=outside,
                    late_neutral_sequences=late_neutral,
                    runtime_failure=None if result.report.failure is None else str(result.report.failure))
                record(row)
                flush_revision_events()
                if ((result.report.failure is not None
                        and not remote_rejection_can_continue(runtime, result)) or unowned or outside):
                    raise RuntimeError(row['runtime_failure'] or 'input ownership/window violation')

            try:
                if deadline_ns - started < 15_000_000_000:
                    raise TimeoutError('insufficient deadline for fixture and safe cleanup')
                if push is not None:
                    fixture_writer((D142_PUSH_CLEANUP,))
                known = known_course_fixture(course)
                fixture_writer(course_fixture_commands(known, resource=resource))
                if push is not None and push['method'] == 'damage-resist':
                    fixture_writer(('effect give MC2PProbe minecraft:resistance 600 4 true',))
                x, y, z = course.start
                teleport((x, y + 36, z))
                seed_ns = 0
                for attempt in range(1, 11):
                    seed_started = time.perf_counter_ns()
                    _, trial['known_map'] = seed_runtime_known_fixture_map(runtime, known)
                    seed_ns += time.perf_counter_ns() - seed_started
                    trial['known_map_seed_ms'] = seed_ns / 1_000_000
                    mismatches = _known_map_mismatches(
                        runtime.navigation_observation_adapter.latest_frame.world, known)
                    consistency = trial['known_map_consistency']
                    consistency.update(attempts=attempt, mismatches_last=len(mismatches))
                    if attempt == 1:
                        consistency['mismatches_first'] = len(mismatches)
                    if not mismatches:
                        break
                    if attempt < 10:
                        observe()
                if mismatches:
                    trial.update(outcome='fixture_error',
                        reason=f'known map inconsistent: {len(mismatches)} cells; first 5: {mismatches[:5]}')
                    continue
                if resource:
                    trial['resource_drain'] = drain_resources(
                        lambda: runtime.navigation_observation_adapter.latest_frame.body,
                        observe, fixture_writer, resource_food)
                    if trial['resource_drain']['timed_out']:
                        trial.update(outcome='error', reason='resource_drain_timeout')
                        continue
                x, y, z = course.goal
                policy = 'd138-course-budget' if course.damage_budget else 'no_expected_damage'
                goal = _goal((x, y + 36, z), policy)
                trial_planner = (D151DelayedPlannerWorker(planner_worker,
                    lambda: runtime.navigation_observation_adapter.latest_frame.body.movement_tick_id,
                    revision['delay'], emit_revision) if revision is not None and revision['delay'] else planner_worker)
                if revision is not None:
                    from mc2p.motion_nav import route_docking
                    selector_patch = patch.object(route_docking, 'select_connection_fallback_entry',
                        observe_d151_selector(route_docking.select_connection_fallback_entry, emit_revision))
                    selector_patch.start()
                session = NavigationSession(name, profiles, planner_worker=trial_planner,
                    route_admitter=route_admitter,
                    owns_planner_worker=False, motion_worker=motion_worker,
                    observation_adapter=runtime.navigation_observation_adapter)
                driver = RuntimeNavigationDriver(runtime, session)
                damage_budget = TaskDamageBudget(policy, course.damage_budget)
                # Map seeding and session initialization may span client ticks.
                for _ in range(4):
                    observe()
                if deadline_ns - time.perf_counter_ns() < 8_000_000_000:
                    raise TimeoutError('deadline reserved for cleanup')
                if push is not None or revision is not None:
                    navigation_start_tick = runtime.navigation_observation_adapter.latest_frame.body.movement_tick_id
                driver.start(name, 1, goal, time.perf_counter_ns(),
                             damage_budget=damage_budget)
                tick('navigation')
                for _ in range(399):
                    if driver.state in TERMINAL:
                        break
                    if deadline_ns - time.perf_counter_ns() < 8_000_000_000:
                        raise TimeoutError('deadline reserved for cleanup')
                    tick('navigation')
                trial.update(outcome=driver.state.value if driver.state in TERMINAL else 'frame_limit',
                             reason=driver.reason if driver.state in TERMINAL else '400 navigation frames exhausted',
                             passed=driver.state == RuntimeNavigationDriverState.SUCCESS,
                             movement_ticks=runtime.navigation_observation_adapter.latest_frame.body.movement_tick_id-rows[0]['movement_tick'])
            except Exception as error:
                trial.update(outcome='timeout' if isinstance(error, TimeoutError) else 'error',
                             reason=f'{type(error).__name__}:{error}', passed=False)
            finally:
                if driver is not None and driver.source is not None:
                    try:
                        if driver.has_prepared_frame:
                            driver.discard_prepared()
                        driver.release('d138_continuity_probe_end')
                        for _ in range(120):
                            if driver.source is None:
                                break
                            tick('cleanup')
                        if driver.source is not None:
                            raise RuntimeError('body owner did not release within cleanup limit')
                    except Exception as error:
                        trial.update(passed=False, cleanup_error=f'{type(error).__name__}:{error}')
                released = driver is None or driver.source is None
                if session is not None and released:
                    try:
                        session.close()
                    except Exception as error:
                        trial.update(passed=False, cleanup_error=f'{type(error).__name__}:{error}')
                if push is not None:
                    try:
                        fixture_writer((D142_PUSH_CLEANUP,))
                    except Exception as error:
                        trial.update(passed=False, cleanup_error=f'{type(error).__name__}:{error}')
                if selector_patch is not None:
                    selector_patch.stop()
                trace = frames_to_movement_ticks(rows)
                damage = None if not rows else sum(max(0., a['health']-b['health']) for a, b in zip(rows, rows[1:]))
                trial.update(metrics=continuity_metrics(trace), delivery_latency=delivery_latency_metrics(rows),
                             observation_to_dispatch=observation_dispatch_metrics(rows),
                             sync_takeoff_timing=sync_takeoff_timing_metrics(rows),
                             resource_changes=resource_changes(rows),
                             damage=damage, source_released=released,
                             elapsed_ns=time.perf_counter_ns()-started,
                             interpolated_ticks=sum(r['interpolated'] for r in trace),
                             missing_input_sample_ticks=[r['movement_tick'] for r in trace if r['input_sample_missing']],
                             final_position=runtime.navigation_observation_adapter.latest_frame.body.position)
                trial['passed'] = (trial['passed'] and released and damage is not None
                                   and damage <= course.damage_budget and not trial.get('cleanup_error'))
                if push is not None:
                    result = dict(**push, trial=name, event=push_event,
                                  **analyze_d142_push(rows, push_event, trial))
                    trial['d142_push'] = result
                    summary['d142_push'].append(result)
                if revision is not None:
                    result = dict(**revision, trial=name,
                        **analyze_d151_revision(rows, revision_events, trial), events=revision_events)
                    trial['d151_revise'] = result
                    summary['d151_revise'].append(result)
                    trial['passed'] = (trial['passed'] and revision_event is not None
                        and revision_event['accepted'] and result['first_new_input_tick'] is not None)
                    emit_revision(dict(kind='trial_result',
                        movement_tick=runtime.navigation_observation_adapter.latest_frame.body.movement_tick_id,
                        outcome=trial['outcome'], reason=trial['reason'], passed=trial['passed'],
                        damage=trial['damage'], final_position=list(trial['final_position']),
                        first_new_input_tick=result['first_new_input_tick'],
                        stop_ticks_total=result['stop_ticks_total'],
                        stop_unknown_intervals=result['stop_unknown_intervals']))
                    flush_revision_events()
                trials.append(trial)
                if not released:
                    summary.update(stopped=True, stop_reason=f'{name}: driver source not released')
                summary['passed'] = len(trials) == len(courses) and all(t['passed'] for t in trials)
                summary['sources_after'] = _source_hashes()
                if summary['sources_after'] != summary['sources']:
                    summary.update(passed=False, source_changed_during_run=True)
                (directory / 'd138-continuity-summary.json').write_text(
                    json.dumps(summary, ensure_ascii=False, allow_nan=False, indent=2) + '\n',
                    encoding='utf-8', newline='\n')
            if not released:
                break
    return summary, diagnostic_rows, [dict(name=t['id'], passed=t['passed']) for t in trials]


def main(argv=None):
    """Use the isolated Fabric launcher and its off/full argument."""
    from scripts.run_action_continuity_fabric import main as launch
    return launch(["--d138", *(sys.argv[1:] if argv is None else argv)])


if __name__ == "__main__":
    raise SystemExit(main())
