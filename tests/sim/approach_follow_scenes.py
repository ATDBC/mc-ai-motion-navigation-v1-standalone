"""D157 approach exploration scenarios with native sight and an empty actor map.

The calculator owns collision truth. Entity facts use the same range, view and
occlusion tests as the simulated sensor; navigation receives ordinary V3 only.
The fixed-delay search worker computes the production search and delays delivery
by a configured number of movement ticks, independent of machine scheduling.
"""
from __future__ import annotations

import argparse
from collections import Counter
from dataclasses import asdict, dataclass, replace
import json
import math
from pathlib import Path
import time
import traceback
from unittest.mock import patch

from mc2p.contracts.behavior import BehaviorProfileV0
from mc2p.contracts.intent_source import ControlFrameProposalV1
from mc2p.contracts.observation import Vec3V0
from mc2p.contracts.observation_request_v3 import ObservationRequestV3
from mc2p.contracts.observation_v2 import ObservationGroupV2
from mc2p.contracts.observation_v3 import PlayerNameplateV3, TrackedEntityStateV3
from mc2p.contracts.reset import ResetRequestV0
from mc2p.motion_nav import exploration_route
from mc2p.motion_nav.navigation_session import NavigationSession, NavigationSessionProfiles
from tests.sim.exploration_search_worker import DeterministicExplorationSearchWorker
from mc2p.motion_nav.world_model import CellKnowledge
from mc2p.runtime.player_runtime_v1 import PlayerRuntimeV1
from mc2p.skills.known_world_follow_driver import KnownWorldFollowDriver, KnownWorldFollowState
from mc2p.skills.navigation_session_driver import RuntimeNavigationDriver
from mc2p.skills.standoff import StandoffHeight, standoff_point, standoff_region
from tests.sim.backend import Scene
from tests.sim.explore_runner import complete_truth_halo
from tests.sim.native_vision import NativeVisionBackend, _opaque
from tests.sim.runner import CONFIG, InlineMotionWorker, InlinePlannerWorker, Scenario, _goal
from tests.test_player_runtime import _RecordingTrace, _task


ROOT = Path(__file__).resolve().parents[2]
TRACK_ID = "approach-visible-player"
REVERSE_ENDPOINT = (5.5, 0., 8.5)
EXPLORATION_REASONS = frozenset(("goal_surface_requires_information",
                               "no_known_route_requires_information",
                               "planning_scope_too_small"))


class FixedDelaySearchWorker(DeterministicExplorationSearchWorker):
    """Production search algorithm with an explicit delivery barrier."""

    def __init__(self, delay_ticks=2):
        super().__init__()
        self.delay_ticks = delay_ticks
        self.submissions = []

    def submit(self, task, world, changed_cells=None):
        accepted = super().submit(task, world, changed_cells)
        if accepted:
            self._delay = self.delay_ticks
            self.submissions.append(dict(tick=task.body.movement_tick_id,
                                         target=task.goal_position,
                                         request_id=task.sequence))
        return accepted


def _point_along(points, distance):
    for first, last in zip(points, points[1:]):
        length = math.dist(first, last)
        if distance <= length:
            fraction = distance / length if length else 0.
            return tuple(a + fraction * (b-a) for a, b in zip(first, last))
        distance -= length
    return points[-1]


@dataclass(frozen=True)
class FollowScene:
    name: str
    scenario: Scenario
    player_path: tuple
    player_speed: float = .20
    resume_after_arrival: bool = False
    reverse_during_search: bool = False
    enclosed: bool = False
    dynamic_new_region: bool = False
    target_sneaking: bool = False


def scene_catalog(max_ticks=600):
    # One-block walls hide support and foot cells, while a player's upper body
    # remains visible. There is a normal floor route around either endpoint.
    wall = {(x, 0, 8): "minecraft:stone" for x in range(-3, 4)}
    common = Scene(wall, ((-10, 20), (-1, 5), (-12, 26)))
    path = ((.5, 0., 6.5), (4.5, 0., 6.5),
            (4.5, 0., 12.5), (.5, 0., 12.5))
    # A one-block passage separates the long low wall from its short return.
    # Following starts on the visible side. The player's legal walk around the
    # long wall's endpoint leaves the previous known route inside the passage,
    # where the wall still hides the new region's floor.
    dynamic_wall = {(x, 0, 8): "minecraft:stone" for x in range(-5, 7) if x != 4}
    dynamic_scene = Scene(dynamic_wall, common.volume)
    dynamic_path = ((.5, 0., 6.5), (4.5, 0., 6.5),
                    (4.5, 0., 9.5), (2.5, 0., 9.5))
    def scenario(name, scene=common, target=path[0], start=(.5, 0., .5)):
        return Scenario(name, scene, start, target,
                        max_ticks=max_ticks, preload_map=False)
    # Keep the complete 2.5-block stand region inside the sealed boundary.
    enclosure = {(x, y, z): "minecraft:glass"
                 for x in range(-4, 6) for z in range(6, 16) for y in range(3)
                 if x in (-4, 5) or z in (6, 15)}
    return {
        "low_wall_new_region": FollowScene("low_wall_new_region",
            scenario("low_wall_new_region", dynamic_scene, dynamic_path[0]), dynamic_path,
            player_speed=.28, dynamic_new_region=True),
        "arrive_then_move": FollowScene("arrive_then_move",
            scenario("arrive_then_move", dynamic_scene, dynamic_path[0]), dynamic_path,
            player_speed=.28, resume_after_arrival=True, dynamic_new_region=True),
        "reverse_pending_search": FollowScene("reverse_pending_search",
            scenario("reverse_pending_search", target=(.5, 0., 12.5)), ((.5, 0., 12.5),),
            reverse_during_search=True),
        "unknown_goal_support": FollowScene("unknown_goal_support",
            scenario("unknown_goal_support", target=(.5, 0., 12.5)), ((.5, 0., 12.5),)),
        "sealed_target": FollowScene("sealed_target", scenario("sealed_target",
            Scene(enclosure, ((-10, 16), (-1, 5), (-10, 24))), (.5, 0., 10.5)),
            ((.5, 0., 10.5),), enclosed=True),
    }


class FollowingVisionBackend(NativeVisionBackend):
    """Native terrain observations plus a legally visible scripted entity."""

    target_entity_type = "minecraft:player"

    def __init__(self, *args, follow_scene, target_sneaking=None, **kwargs):
        self.follow_scene = follow_scene
        self.target_sneaking = follow_scene.target_sneaking if target_sneaking is None else target_sneaking
        self.player_tick = 0
        self.player_motion_enabled = False
        self.resume_tick = None
        self.resume_endpoint = None
        self.reverse_tick = None
        self.reverse_origin = None
        self.requested_track_id = TRACK_ID
        self.last_player_visible = False
        super().__init__(*args, full_view_air=True, **kwargs)

    def _build_truth(self):
        super()._build_truth()
        self.fixture_truth_padding = complete_truth_halo(self)

    def player_position(self, tick=None):
        tick = self.player_tick if tick is None else tick
        spec = self.follow_scene
        if self.reverse_tick is not None and tick >= self.reverse_tick:
            # Reverse toward the robot along the low wall's right endpoint.
            # Keep the destination in front of the current gaze so this scene
            # isolates pending-search replacement before follow gaze exists.
            points = (self.reverse_origin, (5.5, 0., 12.5),
                      REVERSE_ENDPOINT)
            return _point_along(points, (tick-self.reverse_tick)*.30)
        if self.resume_tick is not None and tick >= self.resume_tick:
            # Eight blocks along the fixture's legal visible departure path.
            return _point_along((spec.player_path[-1], self.resume_endpoint),
                                (tick-self.resume_tick)*spec.player_speed)
        return _point_along(spec.player_path, tick*spec.player_speed)

    def advance(self, movement, look_yaw=0., look_pitch=0.):
        super().advance(movement, look_yaw, look_pitch)
        if self.player_motion_enabled:
            self.player_tick += 1

    def _entity_ray_clear(self, eye, point):
        length = math.dist(eye, point)
        for index in range(1, max(2, math.ceil(length/.05))):
            fraction = index / max(2, math.ceil(length/.05))
            sample = tuple(a+fraction*(b-a) for a, b in zip(eye, point))
            cell = tuple(math.floor(value) for value in sample)
            block = self.scene.solids.get(cell)
            if block is not None and _opaque(block) and self._blocked(sample):
                return False
        return True

    def observation(self, *, request_sequence_id=None, air_positions=()):
        snapshot = super().observation(request_sequence_id=request_sequence_id,
                                       air_positions=air_positions)
        own, perception = snapshot.self_state.value, snapshot.perception.value
        target = self.player_position()
        eye = self._eye()
        points = tuple((target[0]+dx, target[1]+dy, target[2]+dz)
                       for dx in (-.25, 0., .25) for dy in (.2, .9, 1.7)
                       for dz in (-.25, 0., .25))
        visible = any(math.dist(eye, point) <= 16. and self._in_view(eye, point)
                      and self._entity_ray_clear(eye, point) for point in points)
        self.last_player_visible = visible
        previous = self.player_position(max(0, self.player_tick-1))
        velocity = tuple(target[i]-previous[i] for i in range(3))
        relative = Vec3V0(*(target[i]-(own.position.x, own.position.y, own.position.z)[i]
                            for i in range(3)))
        relative_velocity = Vec3V0(*(velocity[i]-self.state.velocity_blocks_per_tick[i]
                                     for i in range(3)))
        entity = replace(perception.visible_entities[0], track_id=TRACK_ID,
            entity_type=self.target_entity_type, display_name="Approach target",
            relative_position=relative, relative_velocity=relative_velocity,
            bounding_box_size=Vec3V0(.6, 1.8, .6))
        tracked = TrackedEntityStateV3(TRACK_ID, self.target_entity_type, relative,
            relative_velocity, 0., 0., Vec3V0(.6, 1.8, .6), "standing", True,
            True, False, 20., 20.)
        nameplates = ()
        if (self.target_entity_type == "minecraft:player" and not self.target_sneaking
                and math.dist(eye, target) < 64.
                and self._in_view(eye, (target[0], target[1] + .9, target[2]))):
            nameplates = (PlayerNameplateV3(TRACK_ID, entity.entity_type, entity.display_name, relative),)
        return replace(snapshot, perception=replace(snapshot.perception,
            value=replace(perception, visible_entities=(entity,) if visible else (),
                          visible_player_nameplates=nameplates)),
            tracked_entity=ObservationGroupV2.valid(snapshot.world_time_ticks.value,
                "client_registered_entity", tracked))


def _percentiles(values):
    ordered = sorted(values)
    def value(fraction):
        return ordered[max(0, math.ceil(len(ordered)*fraction)-1)] if ordered else None
    return dict(count=len(ordered), p50_ns=value(.5), p95_ns=value(.95),
                max_ns=max(ordered) if ordered else None)


def _surface_diagnostics(session):
    diagnostics = session.diagnostics
    values = {name: getattr(diagnostics, name, None) for name in (
        "goal_surface_selected", "goal_surface_missing_count",
        "goal_surface_selection_tick", "goal_surface_selection_region")}
    selected = values["goal_surface_selected"]
    region = values["goal_surface_selection_region"]
    values["goal_surface_selected"] = None if selected is None else asdict(selected)
    values["goal_surface_selection_region"] = None if region is None else region.as_tuple()
    return values


def _inside(position, goal):
    region = goal.region.as_tuple()
    return all(lo <= value <= hi for lo, value, hi in zip(region[:3], position, region[3:]))


def _motion_metrics(rows, start):
    previous_position, previous_direction = start, None
    was_moving = False
    reversals = stops = 0
    for row in rows:
        displacement = (row["position"][0]-previous_position[0],
                        row["position"][2]-previous_position[2])
        previous_position = row["position"]
        if math.hypot(*displacement) > 1.e-9:
            if previous_direction is not None and sum(a*b for a, b in zip(previous_direction, displacement)) < -1.e-12:
                reversals += 1
            previous_direction = displacement
        if row["speed"] > .1:
            was_moving = True
        elif row["speed"] < .02 and was_moving:
            stops += 1
            was_moving = False
    return dict(displacement_direction_reversals=reversals, stop_start_count=stops)


def _invalidates(cell, points):
    x, y, z = cell
    if not points or not points[0][1]-.01 <= y <= points[0][1]+1.99:
        return False
    center = x+.5, z+.5
    for first, last in zip(points, points[1:]):
        dx, dz = last[0]-first[0], last[2]-first[2]
        squared = dx*dx+dz*dz
        fraction = max(0., min(1., ((center[0]-first[0])*dx+(center[1]-first[2])*dz)/squared)) if squared else 0.
        if math.hypot(center[0]-first[0]-fraction*dx, center[1]-first[2]-fraction*dz) <= 1.01:
            return True
    return False


def _withdrawals(events, context):
    submitted = {}
    withdrawals = []
    counted = set()
    for event in events:
        if event["type"] == "提交":
            submitted[event["gate_id"]] = event
        elif event["type"] in ("意外", "被取代"):
            # A clear emits both records for the same checkpoint. Count the
            # withdrawn checkpoint once, while retaining the raw event counts.
            old = submitted.get(event["gate_id"])
            identity = event["gate_id"], None if old is None else old["tick"]
            if identity in counted:
                continue
            counted.add(identity)
            old_context = context.get(old["tick"]) if old else None
            current = context.get(event["tick"])
            if old_context is None or current is None:
                kind, new = "undetermined", ()
            else:
                new = set(current["known_blocks"])-set(old_context["known_blocks"])
                points = old_context["route_points"] or (old["body_position"], old["point"])
                new = tuple(sorted(cell for cell in new if _invalidates(cell, points)))
                progress = any(other["tick"] == event["tick"]
                    and other["type"] in ("到达", "穿过")
                    and other["gate_id"] != event["gate_id"] for other in events)
                kind = ("necessary_reroute" if new else "normal_progress" if progress
                        else "invalid_withdrawal")
            withdrawals.append(dict(event, submitted_tick=identity[1], classification=kind,
                                    newly_observed_route_obstacles=new))
    counts = Counter(row["classification"] for row in withdrawals)
    return dict(total=len(withdrawals)-counts["normal_progress"],
        legacy_unexpected_events=sum(event["type"] == "意外" for event in events),
        supersession_events=sum(event["type"] == "被取代" for event in events),
        normal_progress=counts["normal_progress"], necessary_reroute=counts["necessary_reroute"],
        invalid_withdrawal=counts["invalid_withdrawal"], undetermined=counts["undetermined"],
        basis="同时检查意外与被取代，按gate_id去重；跨过/到达后续检查点导致前点被取代单列正常进展；提交后新增实心障碍与原路线/检查点通道相交为必要换路，其余为无效撤回；保留T241意外原始计数。",
        events=withdrawals)


def _install_runtime_recording(runtime):
    calls = [0]
    active_sources = {}
    original_control = runtime.control_frame
    original_register = runtime.register_ordered_source
    original_unregister = runtime.unregister_ordered_source
    def control(*args, **kwargs):
        calls[0] += 1
        return original_control(*args, **kwargs)
    def register(label):
        source = original_register(label)
        active_sources[source.source_id] = label
        return source
    def unregister(source):
        result = original_unregister(source)
        active_sources.pop(source.source_id, None)
        return result
    runtime.control_frame, runtime.register_ordered_source = control, register
    runtime.unregister_ordered_source = unregister
    return calls, active_sources


def _motion_delivery_barrier(session):
    inbox = session._motion_result_inbox
    original = inbox.drain_once
    def drain(worker, sequence):
        inbox.attach_worker(worker)
        if not inbox.wait_for_receiver(timeout=10.):
            raise AssertionError("motion fixture receiver did not deliver")
        return original(worker, sequence)
    inbox.drain_once = drain


def _record_context(entry, backend, tick):
    frame = entry.navigation.session.ingest(entry.navigation.runtime.observation)
    decisions = entry._decisions
    route = None if decisions is None else decisions._suggested_route
    return dict(known_blocks=tuple(cell for cell in backend.scene.solids
                                  if frame.world.cell(cell).knowledge is CellKnowledge.BLOCK),
                geometry_revision=frame.world.geometry_revision,
                route_points=() if route is None else route.points)


def _known_departure(entry, backend, start):
    """Choose a legal fixture path and report how much the actor already knows."""
    frame = entry.navigation.session.ingest(entry.navigation.runtime.observation)
    for dx, dz in ((1., 0.), (-1., 0.), (0., 1.), (0., -1.)):
        endpoint = start[0]+8*dx, start[1], start[2]+8*dz
        eye = backend._eye()
        if not all(backend._in_view(eye, (start[0]+index*.1*dx, start[1]+1.7,
                                        start[2]+index*.1*dz))
                   and math.dist(eye, (start[0]+index*.1*dx, start[1]+1.7,
                                      start[2]+index*.1*dz)) <= 16.
                   for index in range(81)):
            continue
        cells = set()
        for index in range(81):
            point = start[0]+index*.1*dx, start[1], start[2]+index*.1*dz
            for x in range(math.floor(point[0]-.3), math.ceil(point[0]+.3)):
                for z in range(math.floor(point[2]-.3), math.ceil(point[2]+.3)):
                    cells.update((x, math.floor(start[1])+dy, z) for dy in (-1, 0, 1))
        # Collision truth chooses only the test player's script. The actor
        # learns this path through ordinary native observations as it follows.
        legal = all((cell in backend.scene.solids) == (cell[1] < start[1]) for cell in cells)
        known = all(frame.world.cell(cell).knowledge is (CellKnowledge.BLOCK if cell[1] < start[1]
                                                       else CellKnowledge.AIR) for cell in cells)
        if legal:
            return endpoint, tuple(sorted(cells)), known
    return None, (), False


def run_follow_scene(spec, *, exploration=True):
    """Return complete evidence; product failures remain ordinary result rows."""
    assert not spec.scenario.preload_map
    clock = [100_000_000]
    backend = FollowingVisionBackend(clock, spec.scenario.scene.with_floor(),
        spec.scenario.start, spec.scenario.yaw_degrees, follow_scene=spec)
    runtime = PlayerRuntimeV1(backend, _RecordingTrace(), lambda: clock[0])
    profiles = NavigationSessionProfiles.load(CONFIG)
    search = FixedDelaySearchWorker(10 if spec.reverse_during_search else 2)
    session = NavigationSession("approach/"+spec.name, profiles,
        planner_worker=InlinePlannerWorker(), motion_worker=InlineMotionWorker(),
        planning_margin_cells=1, clock_ns=lambda: clock[0])
    _motion_delivery_barrier(session)
    rows, context, arrivals = [], {}, []
    follow = None
    try:
        reset = runtime.reset(ResetRequestV0("approach-reset", backend.episode, "test", 1, 10_000_000_000))
        if not reset.succeeded:
            raise RuntimeError("approach fixture reset failed")
        request = ObservationRequestV3("navigation_v1", entity_track_id=TRACK_ID)
        deadline = clock[0]+500_000_000
        runtime.control_frame(_task(deadline), BehaviorProfileV0(), deadline,
            proposals=(ControlFrameProposalV1(observation_request=request),))
        navigation = RuntimeNavigationDriver(runtime, session, clock_ns=lambda: clock[0],
                                               observation_request=request)
        follow = KnownWorldFollowDriver(navigation, task_id="approach-task", goal_id="approach-goal",
            target_track_id=TRACK_ID, target_entity_type="minecraft:player",
            profiles=profiles if exploration else None, search_worker=search)
        # Reset and the entity-request frame observe a stationary player. Its
        # script clock starts only after F1 has accepted that visible target.
        prelude = []
        follow_start_tick = backend.movement_tick
        started = follow.start(clock[0])
        if started.status.value != "started":
            raise RuntimeError("approach target was not visible at fixture start: "+started.status.value)
        entry = follow.reach
        control_calls, sources = _install_runtime_recording(runtime)
        backend.player_motion_enabled = True
        end_calls = []
        original_end = follow._end
        def record_end(status, reason):
            end_calls.append(dict(tick=backend.movement_tick, status=status.value, reason=reason,
                                  navigation_reason=entry.report.reason))
            return original_end(status, reason)
        follow._end = record_end
        previous_rebuilds = entry.diagnostics()["generation"]
        rebuild_rows, cleanup_rows = [], []
        departure_precondition = None
        reversal_precondition = None
        initial_frame = entry.navigation.session.ingest(runtime.observation)
        initial_target = backend.player_position()
        target_column = math.floor(initial_target[0]), math.floor(initial_target[2])
        target_y = math.floor(initial_target[1])
        initial_target_cells = dict(
            (name, dict(position=(target_column[0], target_y+dy, target_column[1]),
                        knowledge=initial_frame.world.cell(
                            (target_column[0], target_y+dy, target_column[1])).knowledge.value))
            for name, dy in (("support", -1), ("feet", 0), ("head", 1)))
        boundary = tuple(cell for cell in backend.scene.solids
                         if backend.scene.solids[cell] == "minecraft:glass" and cell[1] in (0, 1))
        known_enclosure = dict(required_cells=len(boundary),
            known_cells=sum(initial_frame.world.cell(cell).knowledge is CellKnowledge.BLOCK for cell in boundary))
        if spec.enclosed:
            extent = follow.stand_distance_blocks + follow.arrival_half_extent_blocks
            interior = (-3., 7., 5., 15.)
            goal_bounds = (initial_target[0]-extent, initial_target[2]-extent,
                           initial_target[0]+extent, initial_target[2]+extent)
            clearances = (goal_bounds[0]-interior[0], goal_bounds[1]-interior[1],
                          interior[2]-goal_bounds[2], interior[3]-goal_bounds[3])
            known_enclosure.update(
                all_stand_regions_inside_enclosure=min(clearances) >= .3,
                all_stand_region_horizontal_bounds=goal_bounds,
                minimum_wall_clearance_blocks=min(clearances),
                required_body_half_width_blocks=.3)
        for ordinal in range(spec.scenario.max_ticks):
            before_navigation = follow.navigation
            before_report = before_navigation.session.report
            before_recovery = before_navigation.session.diagnostics.recovery_total_starts
            tick = backend.movement_tick
            context[tick] = _record_context(entry, backend, tick)
            update = follow.update(clock[0])
            if follow.state is KnownWorldFollowState.ENDED:
                break
            if spec.reverse_during_search and backend.reverse_tick is None and search._pending is not None:
                pending_delivery, pending_result = search._pending
                reversal_precondition = dict(search_pending=True, request_id=pending_result.request_id,
                    submitted_tick=pending_result.submitted_tick, delivery_tick=pending_delivery,
                    reverse_movement_tick=backend.movement_tick,
                    final_new_destination=REVERSE_ENDPOINT)
                backend.reverse_tick = backend.player_tick
                backend.reverse_origin = backend.player_position(backend.player_tick-1)
            count = control_calls[0]
            transition_count = len(entry.mode_transitions)
            started_ns = time.perf_counter_ns()
            tick_mode = entry.mode
            follow.tick(BehaviorProfileV0(), clock[0]+500_000_000)
            elapsed = time.perf_counter_ns()-started_ns
            tick_transitions = entry.mode_transitions[transition_count:]
            navigation = follow.navigation
            report = navigation.session.report
            after_recovery = navigation.session.diagnostics.recovery_total_starts
            position = backend.state.position
            speed = math.hypot(backend.state.velocity_blocks_per_tick[0],
                               backend.state.velocity_blocks_per_tick[2])*20
            target = backend.player_position()
            relative = Vec3V0(*(target[index] - position[index] for index in range(3)))
            if math.hypot(relative.x, relative.z) >= 1.e-6:
                own = Vec3V0(*position)
                stand = standoff_point(own, relative, follow.stand_distance_blocks)
                goal = standoff_region(stand, own,
                    half_extent_blocks=follow.arrival_half_extent_blocks,
                    height=StandoffHeight.AT_STAND)
                satisfied = _inside(position, goal) and speed <= .6
            else:
                satisfied = False
            script_done = target == spec.player_path[-1]
            if backend.resume_tick is not None:
                script_done = target == backend.resume_endpoint
            if backend.reverse_tick is not None:
                script_done = target == REVERSE_ENDPOINT
            if satisfied and script_done and (not arrivals or backend.resume_tick is not None):
                if not arrivals or arrivals[-1]["phase"] != (2 if backend.resume_tick is not None else 1):
                    arrivals.append(dict(tick=backend.movement_tick-follow_start_tick,
                                         movement_tick=backend.movement_tick,
                                         seconds=(backend.movement_tick-follow_start_tick)/20,
                                         phase=2 if backend.resume_tick is not None else 1))
                if spec.resume_after_arrival and backend.resume_tick is None:
                    endpoint, known_cells, ground_known = _known_departure(entry, backend, spec.player_path[-1])
                    departure_precondition = dict(known_ground=ground_known,
                        legal_fixture_ground=endpoint is not None,
                        player_path_in_current_view=endpoint is not None,
                        start=spec.player_path[-1], endpoint=endpoint, distance_blocks=8.,
                        checked_cells=known_cells, checked_at_tick=backend.movement_tick)
                    if endpoint is not None:
                        backend.resume_endpoint = endpoint
                        backend.resume_tick = backend.player_tick+10
            generation = entry.diagnostics()["generation"]
            if generation != previous_rebuilds:
                rebuild_rows.append(dict(tick=tick, before=before_recovery, after=after_recovery))
                previous_rebuilds = generation
            for transition in tick_transitions:
                if transition["direction"] == "exploring->direct":
                    cleanup_rows.append(dict(tick=tick,
                        exploration_look_sources=sum(label == "exploration-look" for label in sources.values()),
                        parent_air_positions=navigation._parent_air_positions))
            anchor = entry.destination.anchor if entry.destination is not None else follow.track.estimate.anchor
            rows.append(dict(tick=tick, movement_tick=backend.movement_tick,
                position=position, velocity=backend.state.velocity_blocks_per_tick, speed=speed,
                target=target, player_tick=backend.player_tick, player_visible=backend.last_player_visible,
                latest_target=None if anchor is None else (anchor.x, anchor.y, anchor.z),
                mode_before=tick_mode, mode_after=entry.mode, follow_status=update.status.value,
                tick_mode_transitions=tick_transitions,
                mode_measured=("exploring" if tick_transitions or "exploring" in (tick_mode, entry.mode)
                               else "ended" if "ended" in (tick_mode, entry.mode) else "direct"),
                report_state=report.state.value, report_reason=report.reason,
                pre_report_state=before_report.state.value, pre_report_reason=before_report.reason,
                revision=entry.revision, runtime_control_calls=control_calls[0]-count,
                recovery_total_starts=after_recovery, tick_elapsed_ns=elapsed,
                satisfied=satisfied, script_done=script_done,
                goal_surface_diagnostics=_surface_diagnostics(navigation.session),
                source_labels=tuple(sources.values()), parent_air_positions=navigation._parent_air_positions))
            if follow.state is KnownWorldFollowState.ENDED:
                break
            if arrivals and not spec.resume_after_arrival and backend.movement_tick >= arrivals[-1]["movement_tick"]+15:
                break
            if len(arrivals) == 2 and backend.movement_tick >= arrivals[-1]["movement_tick"]+15:
                break
        events = list(entry.gate_events)
        withdrawal = _withdrawals(events, context)
        switches = list(entry.mode_transitions)
        expected_arrivals = 2 if spec.resume_after_arrival else 1
        arrived = len(arrivals) == expected_arrivals
        no_route_reasons = {call["reason"] for call in end_calls}
        no_route_reasons.update(str(row["report_reason"]) for row in rows)
        no_route_reasons.update(call["navigation_reason"] for call in end_calls)
        no_route_reasons.add(entry.wait_reason)
        no_route = (follow.state is KnownWorldFollowState.ENDED and any(
            reason is not None and ("no_route" in reason or reason in
                                    ("known_range_exhausted", "planning_no_known_route"))
            for reason in no_route_reasons))
        control_bad = [row["tick"] for row in rows if row["runtime_control_calls"] != 1]
        ledger_bad = [item for item in rebuild_rows if item["after"] < item["before"]]
        cleanup_bad = [item for item in cleanup_rows if item["exploration_look_sources"] or item["parent_air_positions"]]
        product_pass = ((no_route and len(switches) <= 2) if spec.enclosed else arrived)
        product_pass &= not control_bad and not ledger_bad and not cleanup_bad
        if spec.reverse_during_search:
            origin = backend.reverse_origin
            displacement = tuple(REVERSE_ENDPOINT[index]-origin[index] for index in range(3))
            approach = tuple(origin[index]-spec.scenario.start[index] for index in range(3))
            approach_length = math.hypot(approach[0], approach[2])
            projection = sum(displacement[index]*approach[index] for index in (0, 2))/approach_length
            reverse_rows = [row for row in rows if row["player_tick"] >= backend.reverse_tick]
            negative_z_ticks = [last["movement_tick"] for first, last in zip(reverse_rows, reverse_rows[1:])
                                if last["target"][2] < first["target"][2] - 1.e-9]
            reversal_precondition.update(
                reverse_origin=origin, reverse_displacement=displacement,
                projection_along_original_approach_blocks=projection,
                reverse_motion_tick_count=len(negative_z_ticks),
                first_reverse_motion_tick=negative_z_ticks[0] if negative_z_ticks else None,
                last_reverse_motion_tick=negative_z_ticks[-1] if negative_z_ticks else None,
                target_visible_after_reverse=all(row["player_visible"] for row in reverse_rows),
                passed=(projection < 0 and bool(negative_z_ticks)
                        and all(row["player_visible"] for row in reverse_rows)))
            product_pass &= (reversal_precondition is not None
                             and reversal_precondition["passed"]
                             and entry.search_diagnostics.get("destination_mismatch", 0) > 0)
        classification = "success" if product_pass else "genuine_failure"
        if spec.enclosed and product_pass:
            classification = "expected_failure"
        trigger_rows = [row for row in rows if row["pre_report_reason"] in EXPLORATION_REASONS
                        and (row["pre_report_state"] == "needs_information" or
                             row["pre_report_state"] == "failed" and
                             row["pre_report_reason"] == "planning_scope_too_small")]
        stopped_rows = ([row for row in rows if row["tick"] >= trigger_rows[0]["tick"]]
                        if trigger_rows else [])
        stopped_position = stopped_rows[0]["position"] if stopped_rows else None
        direct_blocked = (not exploration and not arrived and len(stopped_rows) >= 20
                          and all(math.dist(row["position"], stopped_position) < 1.e-3
                                  and row["speed"] <= .6 for row in stopped_rows))
        dynamic_precondition = None
        if spec.dynamic_new_region:
            revised = [row for row in rows if row["follow_status"] == "revised"]
            behind = [row for row in rows if row["target"][2] >= 9.]
            information = [row for row in rows if row["report_state"] == "needs_information"
                           and row["report_reason"] in EXPLORATION_REASONS]
            first_revised = revised[0]["tick"] if revised else None
            first_behind = behind[0]["movement_tick"] if behind else None
            first_information = information[0]["movement_tick"] if information else None
            initially_known = all(item["knowledge"] == expected for item, expected in zip(
                initial_target_cells.values(), ("block", "air", "air")))
            dynamic_precondition = dict(
                passed=bool(initially_known and first_revised is not None
                    and first_behind is not None and first_revised < first_behind
                    and (first_information is None or first_information >= first_behind)),
                original_information_premise_reference=".tmp/T246/cont2-approach-scenes/summary.json",
                information_required_in_this_run=False,
                current_information_observed=first_information is not None,
                current_direct_blocked=bool(direct_blocked),
                follow_start_movement_tick=follow_start_tick,
                initial_player_position=initial_target, initial_target_cells_known=initially_known,
                stationary_bootstrap_frames=follow_start_tick,
                bootstrap_reason="正式实体观察请求需先由 Runtime 执行一帧；此前玩家静止。",
                first_revised_tick=first_revised,
                player_entered_wall_back_movement_tick=first_behind,
                first_information_movement_tick=first_information,
                first_information_reason=information[0]["report_reason"] if information else None,
                direct_stopped_position=stopped_position if not exploration else None,
                direct_stopped_ticks=len(stopped_rows) if not exploration else None)
        if direct_blocked:
            classification = "expected_failure"
        row_by_tick = {row["tick"]: row for row in rows}
        if departure_precondition is not None and backend.resume_tick is not None:
            departing_rows = [row for row in rows if row["player_tick"] >= backend.resume_tick]
            departure_precondition["actual_entity_visible_frames"] = sum(
                row["player_visible"] for row in departing_rows)
            departure_precondition["actual_entity_invisible_ticks"] = [
                row["movement_tick"] for row in departing_rows if not row["player_visible"]]
            departure_precondition["visibility_basis"] = "正式实体观测：16格范围、120度视角、形状射线遮挡。"
        transition_context = [dict(event,
            latest_target=row_by_tick[event["tick"]]["latest_target"],
            geometry_revision=context[event["tick"]]["geometry_revision"])
            for event in switches]
        reverse_tick = backend.reverse_tick
        facing_tick = None
        if reverse_tick is not None:
            for row in rows:
                if row["player_tick"] < reverse_tick:
                    continue
                dx, dz = 5.5-row["position"][0], -6.5-row["position"][2]
                vx, _, vz = row["velocity"]
                if math.hypot(vx, vz)*20 > .1 and vx*dx+vz*dz > 1.e-9:
                    facing_tick = row["player_tick"]-reverse_tick
                    break
        summary = dict(scenario=spec.name, exploration_enabled=exploration,
            classification=classification, classification_basis=("四面已知玻璃墙围住目标；有界报告无路。" if spec.enclosed else
                "profiles=None 对照先正常跟随，目标进入墙后后正式导航报告目标/通路缺信息，身体持续停止。" if direct_blocked else
                "玩家脚本终点区域内且水平速度≤0.6格/秒；未到达、控制次数、账本、退出清理逐项记录。"),
            arrived=arrived, arrivals=arrivals,
            arrival_tick=arrivals[-1]["tick"] if arrived else None,
            arrival_seconds=arrivals[-1]["seconds"] if arrived else None,
            total_ticks=backend.movement_tick-follow_start_tick,
            follow_start_movement_tick=follow_start_tick, final_movement_tick=backend.movement_tick,
            final_position=backend.state.position,
            final_target=backend.player_position(), final_distance=math.hypot(
                backend.state.position[0]-backend.player_position()[0], backend.state.position[2]-backend.player_position()[2]),
            no_route=no_route, final_reason=entry.report.reason,
            ended_reason=entry.wait_reason, end_calls=list(end_calls),
            checkpoint_withdrawals=withdrawal["total"], necessary_reroutes=withdrawal["necessary_reroute"],
            invalid_withdrawals=withdrawal["invalid_withdrawal"], undetermined_withdrawals=withdrawal["undetermined"],
            checkpoint_supersessions=sum(event["type"] == "被取代" for event in events),
            switches=len(switches), destination_replacements=len(entry.destination_log),
            navigation_rebuilds=entry.diagnostics()["generation"],
            runtime_control_call_violations=control_bad, recovery_ledger_regressions=ledger_bad,
            cleanup_violations=cleanup_bad, cleanup_checks=cleanup_rows,
            exploration_trigger_count=len(trigger_rows), exploration_trigger_reasons=sorted(set(row["pre_report_reason"] for row in trigger_rows)),
            first_exploration_trigger_tick=trigger_rows[0]["tick"] if trigger_rows else None,
            direct_control_blocked=bool(direct_blocked),
            dynamic_follow_precondition=dynamic_precondition,
            initial_target_cells=initial_target_cells,
            reverse_tick=reverse_tick, reverse_to_velocity_toward_latest_ticks=facing_tick,
            destination_mismatch=entry.search_diagnostics.get("destination_mismatch", 0),
            departure_precondition=departure_precondition, reversal_precondition=reversal_precondition,
            departure_phase_status=("completed" if len(arrivals) == 2 else
                "undetermined_first_arrival_failed" if not arrivals else "not_arrived")
                if spec.resume_after_arrival else None,
            enclosure_precondition=known_enclosure,
            tick_performance={mode: _percentiles([row["tick_elapsed_ns"] for row in rows if row["mode_measured"] == mode])
                              for mode in ("direct", "exploring", "ended")}, **_motion_metrics(rows, spec.scenario.start))
        return dict(summary=summary, rows=rows, gate_events=events, withdrawal_classification=withdrawal,
            mode_transitions=switches, destination_changes=list(entry.destination_log),
            mode_transition_context=transition_context,
            search_diagnostics=entry.search_diagnostics, search_submissions=search.submissions,
            observation_prelude=prelude,
            recovery_rebuilds=rebuild_rows, fixture=dict(backend="NativeVisionBackend", preload_map=False,
                full_view_air=True, search_delivery_ticks=search.delay_ticks,
                following_started_before_player_motion=True,
                scripted_player_path=spec.player_path,
                entity_visibility="16-block, 120-degree, ray occlusion; transparent glass passes sight",
                fixture_truth_padding=backend.fixture_truth_padding))
    except Exception:
        return dict(summary=dict(scenario=spec.name, exploration_enabled=exploration,
            classification="undetermined", classification_basis="模拟异常，保留完整堆栈和已采集轨迹。",
            exception=traceback.format_exc(), arrived=False, total_ticks=backend.movement_tick), rows=rows,
            search_submissions=search.submissions)
    finally:
        if follow is not None:
            follow.cancel()
            follow.reach.close_resources_only()
            follow.navigation.session.close()
        else:
            session.close()
        search.close()
        runtime.close()


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scenario", action="append", choices=tuple(scene_catalog()))
    parser.add_argument("--mode", choices=("exploring", "direct", "both"), default="both")
    parser.add_argument("--max-ticks", type=int, default=600)
    parser.add_argument("--output", type=Path, default=ROOT/".tmp/T246/approach-scenes")
    args = parser.parse_args(argv)
    args.output.mkdir(parents=True, exist_ok=True)
    summaries = []
    with patch("mc2p.motion_nav.exploration_search.ExplorationSearchWorker", FixedDelaySearchWorker):
        for name, spec in scene_catalog(args.max_ticks).items():
            if args.scenario and name not in args.scenario:
                continue
            for enabled in ((False, True) if args.mode == "both" else (args.mode == "exploring",)):
                report = run_follow_scene(spec, exploration=enabled)
                path = args.output/f"{name}-{'exploring' if enabled else 'direct'}.json"
                path.write_text(json.dumps(report, ensure_ascii=False, indent=2)+"\n", encoding="utf-8", newline="\n")
                summaries.append(report["summary"])
                print(json.dumps(report["summary"], ensure_ascii=False), flush=True)
    (args.output/"summary.json").write_text(json.dumps(summaries, ensure_ascii=False, indent=2)+"\n",
                                            encoding="utf-8", newline="\n")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
