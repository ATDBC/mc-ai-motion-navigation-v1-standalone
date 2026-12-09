"""T266 native-vision navigation cases and per-attempt cost observations.

The actor receives ordinary Runtime observations only. A fixed-target caller
first tries direct navigation and explicitly hands information/scope requests
to the existing exploration driver. Reach owns its own handoff.
"""
from __future__ import annotations

import argparse
from collections import defaultdict
from contextlib import ExitStack
from contextvars import ContextVar
from dataclasses import asdict
import json
import math
import sys
import time
from unittest.mock import patch

from mc2p.contracts.action import ActionPriorityV0
from mc2p.contracts.action_v1 import ActionIntentV1, LookV1, MovementV1
from mc2p.contracts.behavior import BehaviorProfileV0
from mc2p.contracts.intent_source import ControlFrameProposalV1, OrderedIntentV1, ordered_intent_id
from mc2p.contracts.observation import Vec3V0
from mc2p.contracts.reset import ResetRequestV0
from mc2p.motion_nav import known_map_planner, planner_worker, support_surfaces
from mc2p.motion_nav.navigation_session import NavigationSession, NavigationSessionProfiles
from mc2p.motion_nav.planning_coordinator import PlanningCoordinator
from mc2p.motion_nav.world_model import CellKnowledge
from mc2p.runtime.player_runtime_v1 import PlayerRuntimeV1
from mc2p.runtime.trace import NullTraceWriterV0
from mc2p.skills.entity_frame import EntityFrame
from mc2p.skills.exploration_driver import ExplorationDriver
from mc2p.skills.gaze_arbiter import GazeArbiter
from mc2p.skills.navigation_session_driver import RuntimeNavigationDriver
from mc2p.skills.reach import Destination, Reach, ReachStatus, WAITING_STATUSES
from mc2p.skills.standoff import StandoffHeight, standoff_goal
from tests.sim.approach_follow_scenes import FixedDelaySearchWorker, _motion_delivery_barrier
from tests.sim.backend import Scene
from tests.sim.explore_runner import complete_truth_halo
from tests.sim.native_vision import NativeVisionBackend
from tests.sim.runner import CONFIG, InlinePlannerWorker, LatencyMotionWorker, Scenario, _goal


def cases():
    volume = ((-8, 18), (63, 70), (-30, 30))
    stone = "minecraft:stone"
    glass = "minecraft:glass"
    def wall(name, low, high):
        solids = {(x, y, z): stone for x in (1,)
                  for y in range(64, 68) for z in range(low, high+1)}
        return Scenario(name, Scene(solids, volume), (.5, 64., .5),
                        (8.5, 64., .5), yaw_degrees=-90., max_ticks=1400,
                        preload_map=False)
    result = {name: wall(name, low, high) for name, low, high in (
        ("wall_detour", -2, 5), ("long_wall_seen", -10, 10),
        ("long_wall_unseen", -24, 24), ("hidden_ground", -10, 10))}
    # A solid step is the sole passage through two high side walls.
    step = {(x, y, z): glass for x in range(-2, 10)
            for y in range(64, 69) for z in (-1, 1)}
    step.update({(x, y, 0): glass for x in (-2, 9) for y in range(64, 69)})
    step.update({(2, 64, 0): stone})
    result["step_up_down"] = Scenario("step_up_down",
        Scene(step, ((-3, 10), (63, 70), (-3, 3))), (.5, 64., .5),
        (6.5, 64., .5), yaw_degrees=-90., max_ticks=700, preload_map=False)
    enclosure = {(x, y, z): glass for x in range(-4, 6) for z in range(6, 16)
                 for y in range(64, 68) if x in (-4, 5) or z in (6, 15)}
    result["sealed_target"] = Scenario("sealed_target",
        Scene(enclosure, ((-8, 12), (63, 70), (-8, 22))),
        (.5, 64., .5), (.5, 64., 10.5), max_ticks=1400, preload_map=False)
    return result


def percentiles(values):
    values = sorted(values)
    return dict(count=len(values), p50_ns=values[max(0, math.ceil(len(values)*.5)-1)] if values else 0,
                p95_ns=values[max(0, math.ceil(len(values)*.95)-1)] if values else 0,
                max_ns=max(values, default=0))


class Costs:
    def __init__(self, backend):
        self.backend = backend
        self.builders = []
        self.planning = []
        self.queries = defaultdict(lambda: dict(ns=0, calls=0))
        self.query_sides = {side: defaultdict(lambda: dict(ns=0, calls=0, slowest_call=None))
                            for side in ('main_thread', 'planner')}
        self.query_aliases = []
        self._planner_depth = ContextVar('t266_planner_depth', default=0)
        self._planner_request = ContextVar('t266_planner_request', default=None)
        self.updates = []
        self._builder_ids = {}
        self._pending = {}

    def install(self, stack):
        owner = self
        self.start_tick = self.backend.movement_tick
        builder = known_map_planner.KnownMapSnapshotBuilder
        init, advance = builder.__init__, builder.advance
        def begin(obj, *args, **kwargs):
            before = time.perf_counter_ns()
            init(obj, *args, **kwargs)
            init_ns = time.perf_counter_ns()-before
            row = dict(start_tick=owner.backend.movement_tick, cells=obj._total,
                       bounds=asdict(obj._bounds), build_ns=init_ns, init_ns=init_ns,
                       build_ticks=[], status=None)
            owner.builders.append(row)
            owner._builder_ids[id(obj)] = row
        def build(obj, *args, **kwargs):
            if id(obj) not in owner._builder_ids:
                row = dict(start_tick=owner.backend.movement_tick, cells=obj._total,
                           bounds=asdict(obj._bounds), build_ns=0, build_ticks=[], status=None)
                owner.builders.append(row)
                owner._builder_ids[id(obj)] = row
            before = time.perf_counter_ns()
            progress = advance(obj, *args, **kwargs)
            row = owner._builder_ids[id(obj)]
            row['build_ns'] += time.perf_counter_ns()-before
            row['build_ticks'].append(owner.backend.movement_tick)
            row['status'] = progress.status.value
            row['scanned_cells'] = obj._index
            return progress
        stack.enter_context(patch.object(builder, '__init__', begin))
        stack.enter_context(patch.object(builder, 'advance', build))
        execute_job = planner_worker._execute_job
        def planned(job, *args, **kwargs):
            depth = owner._planner_depth.set(owner._planner_depth.get()+1)
            request = owner._planner_request.set(job.request.request_id)
            try:
                return execute_job(job, *args, **kwargs)
            finally:
                owner._planner_request.reset(request)
                owner._planner_depth.reset(depth)
        stack.enter_context(patch.object(planner_worker, '_execute_job', planned))
        query = support_surfaces.query_support_surfaces
        def surfaces(*args, **kwargs):
            side = 'planner' if owner._planner_depth.get() else 'main_thread'
            tick = owner.backend.movement_tick
            before = time.perf_counter_ns()
            try:
                return query(*args, **kwargs)
            finally:
                elapsed = time.perf_counter_ns()-before
                row = owner.queries[tick]
                row['ns'] += elapsed
                row['calls'] += 1
                sided = owner.query_sides[side][tick]
                sided['ns'] += elapsed
                sided['calls'] += 1
                if sided['slowest_call'] is None or elapsed > sided['slowest_call']['ns']:
                    parameters = ('world', 'column_x', 'column_z',
                                  'minimum_feet_y', 'maximum_feet_y')
                    details = {key: args[index] if index < len(args) else kwargs.get(key)
                               for index, key in enumerate(parameters) if key != 'world'}
                    sided['slowest_call'] = dict(ns=elapsed, **details,
                        request_id=owner._planner_request.get())
        # Patch every loaded actor alias, including admission and standing
        # queries. Later imports receive the patched public function normally.
        for name, module in tuple(sys.modules.items()):
            if module is None or not name.startswith('mc2p.'):
                continue
            for attribute, value in tuple(vars(module).items()):
                if value is query:
                    stack.enter_context(patch.object(module, attribute, surfaces))
                    owner.query_aliases.append(name+'.'+attribute)
        submit, update = PlanningCoordinator._submit, PlanningCoordinator._advance_work
        def submitted(obj, request, snapshot, frame, *args, **kwargs):
            result = submit(obj, request, snapshot, frame, *args, **kwargs)
            if result:
                row = dict(request_id=request.request_id, submit_tick=owner.backend.movement_tick,
                           accepted_tick=None, outcome=None, submit_to_accept_ticks=None)
                owner.planning.append(row)
                owner._pending[request.request_id] = row
            return result
        def updated(obj, *args, **kwargs):
            result = update(obj, *args, **kwargs)
            tick = owner.backend.movement_tick
            owner.updates.append(dict(tick=tick, kind=result.kind.value, reason=result.reason))
            row = owner._pending.get(result.request_id)
            if row is not None and result.kind.value in ('route_ready', 'failed', 'needs_information'):
                row['outcome'] = result.reason
                if result.kind.value == 'route_ready':
                    row['accepted_tick'] = tick
                    row['submit_to_accept_ticks'] = tick-row['submit_tick']
            return result
        stack.enter_context(patch.object(PlanningCoordinator, '_submit', submitted))
        stack.enter_context(patch.object(PlanningCoordinator, '_advance_work', updated))

    def summary(self, frames):
        builders = []
        for row in self.builders:
            row = dict(row)
            row['build_tick_count'] = len(set(row.pop('build_ticks')))
            builders.append(row)
        pauses, current = [], None
        for row in frames:
            stopped = math.hypot(row['velocity'][0], row['velocity'][2]) <= .03
            switching = row['state'] in ('planning', 'needs_information')
            if stopped and switching:
                if current is None:
                    current = dict(start_tick=row['tick'], ticks=0)
                current['ticks'] += 1
            elif current is not None:
                pauses.append(current)
                current = None
        if current is not None:
            pauses.append(current)
        ticks = range(getattr(self, 'start_tick', self.backend.movement_tick),
                      self.backend.movement_tick+1)
        query_frames = [dict(movement_tick=tick, **self.queries[tick], **{
            side: dict(self.query_sides[side][tick]) for side in self.query_sides})
            for tick in ticks]
        query_summaries = {}
        for side in self.query_sides:
            peak = max(query_frames, key=lambda row: row[side]['ns'], default=None)
            query_summaries[side] = dict(
                per_frame=percentiles([row[side]['ns'] for row in query_frames]),
                total_ns=sum(row[side]['ns'] for row in query_frames),
                calls=sum(row[side]['calls'] for row in query_frames),
                peak_frame=(None if peak is None else
                            dict(movement_tick=peak['movement_tick'], **peak[side])))
        return dict(snapshots=builders, planning=self.planning,
                    snapshot_restarts=sum(row['reason']=='snapshot_restarted' for row in self.updates),
                    planning_restarts=sum(row['reason'].endswith('_retry_started') or
                        row['reason'] in ('planning_world_progressed', 'planning_information_updated')
                        for row in self.updates),
                    column_query_per_frame=percentiles([row['ns'] for row in query_frames]),
                    column_query_calls=sum(row['calls'] for row in self.queries.values()),
                    column_query_by_side=query_summaries,
                    column_query_frames=query_frames,
                    column_query_aliases=sorted(self.query_aliases),
                    route_change_pauses=pauses, updates=self.updates)


class HaloBackend(NativeVisionBackend):
    def _build_truth(self):
        super()._build_truth()
        self.fixture_truth_padding = complete_truth_halo(self)


def survey(runtime, clock, navigation, *, enabled, scenario):
    """Turn in place through the input arbiter; never seed actor knowledge."""
    if not enabled:
        return
    source = runtime.register_ordered_source('t266-survey')
    sequence = 0
    def control(look=LookV1(), movement=MovementV1()):
        nonlocal sequence
        sequence += 1
        observation = runtime.observation
        deadline = clock[0]+500_000_000
        intent = ActionIntentV1(ordered_intent_id(source, sequence), source.source_id,
            source.episode_id, observation.sequence_id, ActionPriorityV0.TASK, clock[0],
            deadline, look=look, movement=movement, valid_for_ticks=1)
        runtime.control_frame(navigation._task(deadline), BehaviorProfileV0(), deadline,
            proposals=(ControlFrameProposalV1((OrderedIntentV1(source, sequence, intent),)),))
    try:
        for _ in range(12):
            control(LookV1(30., 0.))
        if scenario.name in ('wall_detour', 'long_wall_seen', 'sealed_target'):
            if scenario.name == 'sealed_target':
                path = ((.5, 64., 4.5), scenario.start)
            else:
                edge_z = -3.5 if scenario.name == 'wall_detour' else -11.5
                path = ((.5, 64., edge_z), (8.5, 64., edge_z), scenario.goal,
                        (8.5, 64., edge_z), (.5, 64., edge_z), scenario.start)
            for target in path:
                for _ in range(140):
                    own = runtime.observation.self_state.value
                    dx, dz = target[0]-own.position.x, target[2]-own.position.z
                    if math.hypot(dx, dz) < .14:
                        break
                    yaw = math.degrees(math.atan2(-dx, dz))
                    delta = (yaw-own.yaw_degrees+180.) % 360.-180.
                    control(LookV1(delta, 0.), MovementV1(forward=1))
                else:
                    raise AssertionError('visual survey failed to walk to '+str(target))
                for _ in range(8):
                    control()
        elif scenario.name == 'step_up_down':
            def aimed(forward=0, jump=False, yaw=-90., pitch=0.):
                own = runtime.observation.self_state.value
                delta = (yaw-own.yaw_degrees+180.) % 360.-180.
                control(LookV1(delta, pitch-own.pitch_degrees), MovementV1(forward=forward, jump=jump))
            for _ in range(30):
                if runtime.observation.self_state.value.position.x >= 1.35:
                    break
                aimed(1)
            aimed(1, jump=True)
            for _ in range(30):
                if runtime.observation.self_state.value.position.x >= 2.3:
                    break
                aimed(1)
            for _ in range(10):
                aimed(pitch=65.)
            for _ in range(60):
                if runtime.observation.self_state.value.position.x <= .62:
                    break
                aimed(1, yaw=90.)
            for _ in range(16):
                aimed()
    finally:
        runtime.cancel_source(source.source_id)
        runtime.unregister_ordered_source(source)


def run_case(name, mode, *, max_ticks=None, measure=True, retain_frames=False):
    scenario = cases()[name]
    assert not scenario.preload_map
    clock = [100_000_000]
    backend = HaloBackend(clock, scenario.scene.with_floor(), scenario.start,
                          scenario.yaw_degrees, full_view_air=True)
    runtime = PlayerRuntimeV1(backend, NullTraceWriterV0(), lambda: clock[0])
    profiles = NavigationSessionProfiles.load(CONFIG)
    sessions, motions = [], []
    def new_navigation():
        motion = LatencyMotionWorker()
        session = NavigationSession('t266-'+str(len(sessions)), profiles,
            planner_worker=InlinePlannerWorker(), motion_worker=motion,
            planning_margin_cells=1, clock_ns=lambda: clock[0])
        _motion_delivery_barrier(session)
        sessions.append(session)
        motions.append(motion)
        return RuntimeNavigationDriver(runtime, session, clock_ns=lambda: clock[0])
    fixed = explorer = entry = entity_frame = gaze = None
    costs = Costs(backend)
    measurement = ExitStack()
    frames, handoffs = [], []
    reached = False
    result, reason = 'timeout', 'tick_limit'
    try:
        reset = runtime.reset(ResetRequestV0('t266-reset', backend.episode, 'test', 1, 10_000_000_000))
        if not reset.succeeded:
            raise RuntimeError('native scenario reset failed')
        fixed = new_navigation()
        survey(runtime, clock, fixed, enabled=name not in ('hidden_ground', 'long_wall_unseen'),
               scenario=scenario)
        initial_world = runtime.navigation_observation_adapter.latest_frame.world
        underground = initial_world.cell((0, 61, 0)).knowledge.value
        goal_support_known = initial_world.cell((math.floor(scenario.goal[0]), 63,
                                                 math.floor(scenario.goal[2]))).knowledge.value
        ends = (-10, 10) if name in ('long_wall_seen', 'hidden_ground') else (-24, 24)
        end_knowledge = [initial_world.cell((1, 65, z)).knowledge.value for z in ends]
        enclosure_cells = [cell for cell in scenario.scene.solids if cell[1] == 64]
        enclosure_known = sum(initial_world.cell(cell).knowledge is CellKnowledge.BLOCK
                              for cell in enclosure_cells)
        if measure:
            costs.install(measurement)
        if mode == 'direct':
            fixed.start('t266-goal', 1, _goal(scenario.goal), clock[0])
        elif mode == 'reach':
            entry = Reach(fixed, task_id='t266-reach', goal_id='t266-goal', profiles=profiles,
                          search_worker=FixedDelaySearchWorker(2))
            gaze = GazeArbiter('t266-gaze')
            entity_frame = EntityFrame(entry, gaze)
            own = runtime.observation.self_state.value.position
            dest_vec = Vec3V0(*scenario.goal)
            rel = Vec3V0(dest_vec.x - own.x, dest_vec.y - own.y, dest_vec.z - own.z)
            _, goal = standoff_goal(own, rel, distance_blocks=2.5, half_extent_blocks=.5,
                                    height=StandoffHeight.AT_STAND)
            entry.set_destination(Destination(goal, dest_vec, 'stand_line', 'start', urgent=True),
                                  clock[0])
        else:
            raise ValueError(mode)
        with measurement:
            for _ in range(max_ticks or scenario.max_ticks):
                navigation = entry.navigation if entry else explorer.navigation if explorer else fixed
                for motion in motions:
                    motion.observe_simulated_movement_tick(backend.movement_tick)
                report = navigation.session.report
                if entry is None and explorer is None:
                    needs_handoff = (bool(handoffs) or report.state.value == 'needs_information' or
                                     report.reason == 'planning_scope_too_small')
                    if needs_handoff:
                        if not handoffs:
                            handoffs.append(dict(tick=backend.movement_tick, reason=report.reason,
                                state=report.state.value, missing_cells=report.missing_cells))
                        if not navigation.release('t266_exploration_handoff'):
                            navigation.tick(BehaviorProfileV0(), clock[0]+500_000_000)
                            continue
                        navigation = new_navigation()
                        explorer = ExplorationDriver(navigation, task_id='t266-fixed',
                            goal_id='t266-goal', goal=_goal(scenario.goal), profiles=profiles,
                            clock_ns=lambda: clock[0], search_worker=FixedDelaySearchWorker(2))
                        explorer.start(clock[0])
                    elif report.terminal:
                        result = 'success' if report.state.value == 'complete' else 'no_route'
                        reason = report.reason
                        reached = result == 'success'
                        break
                before_tick = backend.movement_tick
                if entry:
                    entity_frame.step(BehaviorProfileV0(), clock[0]+500_000_000)
                    navigation = entry.navigation
                elif explorer:
                    explorer.tick(BehaviorProfileV0(), clock[0]+500_000_000)
                    navigation = explorer.navigation
                else:
                    navigation.tick(BehaviorProfileV0(), clock[0]+500_000_000)
                report = navigation.session.report
                frames.append(dict(tick=backend.movement_tick, position=backend.state.position,
                    velocity=backend.state.velocity_blocks_per_tick, state=report.state.value,
                    reason=report.reason, mode=entry.mode if entry else 'exploring' if explorer else 'direct'))
                if entry:
                    pos = backend.state.position
                    reg = None if entry.destination is None else entry.destination.goal.region
                    inside = (reg is not None
                              and reg.min_x <= pos[0] <= reg.max_x
                              and reg.min_y <= pos[1] <= reg.max_y
                              and reg.min_z <= pos[2] <= reg.max_z)
                    reached = bool(entry.mode == 'direct' and inside
                        and report.observed_goal_status
                        and report.observed_goal_status.value == 'satisfied')
                    if reached:
                        result, reason = 'success', report.reason
                        break
                    if entry.status in WAITING_STATUSES or entry.status is ReachStatus.ENDED:
                        result, reason = 'no_route', entry.wait_reason or report.reason
                        break
                elif explorer and explorer.state.value in ('arrived', 'no_route', 'failed'):
                    reached = explorer.state.value == 'arrived'
                    result, reason = ('success' if reached else 'no_route'), explorer.reason
                    break
                if name in ('hidden_ground', 'long_wall_unseen'):
                    transferred = bool(handoffs) if entry is None else any(
                        row['direction']=='direct->exploring' for row in entry.mode_transitions)
                    if transferred:
                        result, reason = 'exploration_handoff', (handoffs[0]['reason'] if entry is None
                                                               else entry.mode_transitions[0]['reason'])
                        break
                if backend.movement_tick == before_tick:
                    # The fixture must advance one legal observation frame
                    # while an owner finishes a lifecycle-only transition.
                    navigation.idle_tick(BehaviorProfileV0(), clock[0]+500_000_000)
        return dict(name=name, mode=mode, result=result, reason=reason,
            ticks=len(frames), movement_ticks=backend.movement_tick,
            final_position=backend.state.position, reached=reached,
            underground_knowledge=underground, initial_goal_support=goal_support_known,
            initial_wall_end_knowledge=end_knowledge,
            enclosure_required=len(enclosure_cells), enclosure_known=enclosure_known,
            handoffs=handoffs, mode_transitions=[] if entry is None else list(entry.mode_transitions),
            max_y=max([scenario.start[1]]+[row['position'][1] for row in frames]),
            min_z=min([scenario.start[2]]+[row['position'][2] for row in frames]),
            max_z=max([scenario.start[2]]+[row['position'][2] for row in frames]),
            cost=costs.summary(frames), frames=frames if retain_frames else [])
    finally:
        measurement.close()
        if explorer:
            explorer.close()
        if gaze:
            gaze.release(runtime)
        if entry:
            entry.close_resources_only()
        for active in (entry.navigation if entry else None,
                       explorer.navigation if explorer else None):
            if active is not None and all(active.session is not item for item in sessions):
                sessions.append(active.session)
        for session in sessions:
            session.close()
        runtime.close()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--scene', choices=cases(), required=True)
    parser.add_argument('--mode', choices=('direct', 'reach'), required=True)
    parser.add_argument('--max-ticks', type=int)
    parser.add_argument('--frames', action='store_true')
    parser.add_argument('--no-measure', action='store_true')
    args = parser.parse_args()
    print(json.dumps(run_case(args.scene, args.mode, max_ticks=args.max_ticks, measure=not args.no_measure,
                              retain_frames=args.frames), ensure_ascii=False))


if __name__ == '__main__':
    main()
