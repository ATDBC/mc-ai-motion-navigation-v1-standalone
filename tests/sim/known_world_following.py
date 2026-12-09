"""F1-C formal known-world following scenarios and frozen metrics."""
from __future__ import annotations

from dataclasses import asdict, dataclass, replace
from functools import lru_cache
import math
from typing import Iterable
from pathlib import Path

from mc2p.contracts.action_v1 import ActionSnapshotV1, MovementV1
from mc2p.contracts.behavior import BehaviorProfileV0
from mc2p.contracts.intent_source import ControlFrameProposalV1
from mc2p.contracts.observation import Vec3V0
from mc2p.contracts.observation_request_v3 import ObservationRequestV3
from mc2p.contracts.observation_v2 import ObservationGroupV2
from mc2p.contracts.observation_v3 import TrackedEntityStateV3
from mc2p.contracts.reset import ResetRequestV0
from mc2p.motion_nav.movement_transition import GoalState
from mc2p.motion_nav.navigation_session import NavigationSession, NavigationSessionProfiles
from mc2p.motion_nav.world_model import CellKnowledge
from scripts.risk_tiered_tracking import tracking_admitter
from mc2p.motion_nav.goal_observation import ObservedGoalStatus
from mc2p.runtime.player_runtime_v1 import PlayerRuntimeV1
from mc2p.skills.known_world_follow_driver import (
    FOLLOW_STAND_DISTANCE_BLOCKS, FOLLOW_ARRIVAL_HALF_EXTENT_BLOCKS,
    FOLLOW_RESUME_DISTANCE_BLOCKS, FOLLOW_RETREAT_DISTANCE_BLOCKS,
    FOLLOW_TARGET_STILL_DISPLACEMENT_BLOCKS, FOLLOW_STANDOFF_SOURCE,
    FOLLOW_FALLBACK_ARRIVAL_HALF_EXTENT_BLOCKS,
    KnownWorldFollowState,
    KnownWorldFollowStatus,
)
from mc2p.skills.interaction_selection import (
    CapabilityUnavailable, InteractionDependencies, InteractionRequest,
    InteractionTask, select_interaction,
)
from mc2p.skills.navigation_session_driver import RuntimeNavigationDriver, RuntimeNavigationDriverState
from mc2p.skills.reach import WAITING_STATUSES
from mc2p.skills.standoff import StandoffHeight, standoff_point, standoff_region
from tests.sim.backend import CalculatorBackend, Perturbations, SLAB_ID
from tests.sim.exploration_search_worker import DeterministicExplorationSearchWorker
from tests.sim.monitor import InvariantMonitor, TickEvidence
from tests.sim.product_metrics import RevisionResponseMode, revision_responses
from tests.sim.runner import (
    CONFIG, InlineMotionWorker, InlinePlannerWorker, lane, seed_memory,
)
from tests.test_player_runtime import _RecordingTrace, _task


SCHEMA_VERSION = "mc2p.f1-known-world-following.v2"
TARGET_TRACK_ID = "f1-visible-player"
TICK_SECONDS = .05
STABLE_WARMUP_TICKS = 40
MAX_STABLE_MEAN_LAG_BLOCKS = .75
MAX_STABLE_P95_LAG_BLOCKS = 1.5
MAX_PLANNING_SUBMISSIONS_PER_REVISION = 1.25
MAX_REVISION_RESPONSE_P95_TICKS = 5.0
SAFETY_VIOLATION_LIMIT = 0
INITIAL_TARGET_DISTANCE_BLOCKS = 4.0
_START = (.5, 64.0, .5)
_TARGET_START = (.5, 64.0, _START[2] + INITIAL_TARGET_DISTANCE_BLOCKS)
SETTLE_TICKS = 160


@lru_cache(maxsize=2)
def _height_target_trajectory(path: str):
    """Known terrain target, .1 horizontal blocks/tick and vanilla vertical motion."""
    rows = [(_TARGET_START, True)]
    y, z, vy = 64.0, _TARGET_START[2], 0.0
    grounded = True
    end = 26.5 if path == "slab_step_up_down" else 24.5
    for tick in range(1, 381):
        old_z = z
        if tick > SETTLE_TICKS:
            z = min(end, round(_TARGET_START[2] + (tick - SETTLE_TICKS) * .1, 10))
        surface = (64.5 if 13.7 < z < 22.3 else 64.0) if path == "slab_step_up_down" else (65.0 if z > 13.7 else 64.0)
        if path == "jump_up_platform" and old_z <= 13.5 < z:
            vy, grounded = .42, False
        if grounded and surface > y and surface - y <= .6:
            y = surface
        elif grounded and surface < y:
            grounded = False
        if not grounded:
            y += vy
            vy = (vy - .08) * .98
            if vy <= 0.0 and y <= surface:
                y, vy, grounded = surface, 0.0, True
        rows.append(((.5, y, z), grounded))
    return tuple(rows)


def _height_target_position(path: str, tick: int):
    trajectory = _height_target_trajectory(path)
    return trajectory[min(max(tick, 0), len(trajectory) - 1)][0]


def _height_target_grounded(path: str, tick: int):
    trajectory = _height_target_trajectory(path)
    return trajectory[min(max(tick, 0), len(trajectory) - 1)][1]


@lru_cache(maxsize=1)
def _pillar_wait_resume_trajectory():
    """Target stands on a 3-block pillar for 200 ticks, then drops to ground."""
    rows = []
    # Ticks 0..200: standing on 3-block pillar at (0.5, 67.0, 4.5)
    for _ in range(201):
        rows.append(((.5, 67.0, 4.5), True))
    # Tick 201+: step off pillar to z=5.5 and fall under vanilla gravity to y=64.0
    y, vy = 67.0, 0.0
    grounded = False
    for _ in range(201, 460):
        if not grounded:
            y += vy
            vy = (vy - .08) * .98
            if vy <= 0.0 and y <= 64.0:
                y, vy, grounded = 64.0, 0.0, True
        rows.append(((.5, y, 5.5), grounded))
    return tuple(rows)


def _pillar_target_position(tick: int):
    trajectory = _pillar_wait_resume_trajectory()
    return trajectory[min(max(tick, 0), len(trajectory) - 1)][0]


def _pillar_target_grounded(tick: int):
    trajectory = _pillar_wait_resume_trajectory()
    return trajectory[min(max(tick, 0), len(trajectory) - 1)][1]


EVENT_PATHS = frozenset({
    "approach_robot", "wobble_near", "jump_in_place", "slow_walk_away",
    "long_run_120s", "slow_uniform_0_8", "wobble_then_leave",
    "unstandable_wait_recover", "doorway_turn", "walk_back", "zigzag",
    "circle_120s", "walk_run_stop", "sprint_doorway",
})


@dataclass(frozen=True, slots=True)
class FollowScenario:
    name: str
    speed_blocks_per_second: float
    path: str = "straight"
    move_ticks: int = 120
    pause_ticks: int = 0
    resume_ticks: int = 0
    final_hold_ticks: int = 160
    update_calls_per_tick: int = 1
    missing_observation_ticks: tuple[int, ...] = ()
    delay_first_input: bool = False
    cancel_tick: int | None = None
    in_scope_speed: bool = True
    initial_unknown_cells: tuple[tuple[int, int, int], ...] = ()

    @property
    def motion_end_tick(self) -> int:
        return self.move_ticks + self.pause_ticks + self.resume_ticks

    @property
    def scheduled_cancel_tick(self) -> int:
        return self.cancel_tick or self.motion_end_tick + self.final_hold_ticks

    @property
    def maximum_ticks(self) -> int:
        return self.scheduled_cancel_tick + 40

    def moving_tick_count(self, tick: int) -> int:
        first = min(max(tick, 0), self.move_ticks)
        if self.resume_ticks == 0:
            return first
        resumed = min(
            max(tick - self.move_ticks - self.pause_ticks, 0),
            self.resume_ticks,
        )
        return first + resumed

    def target_position(self, tick: int) -> tuple[float, float, float]:
        if self.path == "pillar_wait_resume":
            return _pillar_target_position(tick)
        if self.path in {"slab_step_up_down", "jump_up_platform"}:
            return _height_target_position(self.path, tick)
        if self.path in EVENT_PATHS:
            elapsed = min(max(tick - SETTLE_TICKS, 0), self.move_ticks - SETTLE_TICKS)
            x, y, z = _TARGET_START
            if self.path == "jump_in_place" and elapsed < 120:
                airborne_tick = elapsed % 24
                y += max(0.0, .42 * airborne_tick - .04 * airborne_tick ** 2)
            elif self.path in {"slow_walk_away", "slow_uniform_0_8"}:
                z += elapsed * self.speed_blocks_per_second * TICK_SECONDS
            elif self.path == "unstandable_wait_recover":
                x += elapsed * self.speed_blocks_per_second * TICK_SECONDS
            elif self.path in {"doorway_turn", "sprint_doorway"}:
                step = self.speed_blocks_per_second * TICK_SECONDS
                turn_tick = 36 if self.path == "sprint_doorway" else 90
                z += min(elapsed, turn_tick) * step
                x += max(elapsed - turn_tick, 0) * step
            elif self.path == "walk_run_stop":
                z += min(elapsed, 100) * 2.0 * TICK_SECONDS
                z += max(elapsed - 100, 0) * 5.6 * TICK_SECONDS
            elif self.path == "walk_back":
                step = self.speed_blocks_per_second * TICK_SECONDS
                z += (min(elapsed, 80) - max(elapsed - 80, 0)) * step
            elif self.path == "zigzag":
                step = self.speed_blocks_per_second * TICK_SECONDS / math.sqrt(2)
                remainder = elapsed % 40
                z += elapsed * step
                x += (min(remainder, 20) - max(remainder - 20, 0)) * step
            elif self.path == "long_run_120s":
                # A bounded rectangular walk keeps every leg inside the known lane.
                remainder = elapsed % 336
                speed = self.speed_blocks_per_second * TICK_SECONDS
                z += speed * (min(remainder, 80) - min(max(remainder - 168, 0), 80))
                x += speed * (min(max(remainder - 80, 0), 48) - min(max(remainder - 248, 0), 48))
            elif self.path == "circle_120s":
                angle = elapsed * self.speed_blocks_per_second * TICK_SECONDS / 6.0
                x += 6.0 * math.sin(angle)
                z += 6.0 * (1.0 - math.cos(angle))
            return x, y, z
        moving = self.moving_tick_count(tick)
        forward_speed = self.speed_blocks_per_second
        x = _TARGET_START[0]
        if self.path == "lateral":
            amplitude, period_ticks = .5, 120.0
            lateral_peak_speed = amplitude * 2.0 * math.pi / (
                period_ticks * TICK_SECONDS
            )
            forward_speed = math.sqrt(
                self.speed_blocks_per_second ** 2 - lateral_peak_speed ** 2
            )
            phase_tick = min(tick, self.move_ticks)
            x += amplitude * math.sin(2.0 * math.pi * phase_tick / period_ticks)
        initial_z = _START[2] + 8.0 if self.path == "lag_start_8" else _TARGET_START[2]
        z = initial_z + moving * forward_speed * TICK_SECONDS
        return x, _TARGET_START[1], z

    def target_velocity(self, tick: int) -> tuple[float, float, float]:
        if tick <= 0:
            return 0.0, 0.0, 0.0
        before, after = self.target_position(tick - 1), self.target_position(tick)
        return tuple(after[index] - before[index] for index in range(3))

    def stable_tick(self, tick: int) -> bool:
        if self.path in EVENT_PATHS:
            return SETTLE_TICKS + STABLE_WARMUP_TICKS <= tick <= self.move_ticks
        if STABLE_WARMUP_TICKS <= tick <= self.move_ticks:
            return True
        resumed_at = self.move_ticks + self.pause_ticks
        return (self.resume_ticks > STABLE_WARMUP_TICKS
                and resumed_at + STABLE_WARMUP_TICKS <= tick
                    <= resumed_at + self.resume_ticks)


SCENARIOS = (
    FollowScenario("straight_2_0", 2.0),
    FollowScenario("straight_3_3", 3.3),
    FollowScenario("straight_4_0", 4.0),
    FollowScenario("lateral_3_3", 3.3, path="lateral"),
    FollowScenario(
        "move_stop_800_resume", 3.3,
        move_ticks=80, pause_ticks=800, resume_ticks=80,
    ),
    FollowScenario("high_frequency_throttle", .8),
    FollowScenario("normal_cancel", 3.3, final_hold_ticks=0, cancel_tick=100),
    FollowScenario(
        "one_missing_observation", 3.3,
        missing_observation_ticks=(60,),
    ),
    FollowScenario("first_input_late_one_tick", 3.3, delay_first_input=True),
    FollowScenario(
        "straight_5_0_out_of_scope", 5.0,
        final_hold_ticks=220, in_scope_speed=False,
    ),
    FollowScenario("approach_robot", 1.5, path="approach_robot", move_ticks=200),
    FollowScenario("wobble_near", 0.0, path="wobble_near", move_ticks=360),
    FollowScenario("jump_in_place", 0.0, path="jump_in_place", move_ticks=280),
    FollowScenario("slow_walk_away", 1.5, path="slow_walk_away", move_ticks=560),
    FollowScenario("long_run_120s", 3.3, path="long_run_120s", move_ticks=2760),
    FollowScenario("slow_uniform_0_8", .8, path="slow_uniform_0_8", move_ticks=560),
    FollowScenario("wobble_then_leave", 2.0, path="wobble_then_leave", move_ticks=460),
    FollowScenario("unstandable_wait_recover", 2.0, path="unstandable_wait_recover", move_ticks=240),
    FollowScenario("doorway_turn", 2.0, path="doorway_turn", move_ticks=330),
    FollowScenario("walk_back", 2.0, path="walk_back", move_ticks=280),
    FollowScenario("zigzag", 2.0, path="zigzag", move_ticks=400),
    FollowScenario(
        "pillar_wait_resume", 0.0, path="pillar_wait_resume",
        move_ticks=210, final_hold_ticks=200, in_scope_speed=False,
    ),
)
SCENARIO_BY_NAME = {scenario.name: scenario for scenario in SCENARIOS}
SPRINT_SCENARIOS = (
    FollowScenario("straight_5_0", 5.0, move_ticks=200),
    FollowScenario("sprint_5_6", 5.6, move_ticks=200),
    FollowScenario("walk_run_stop", 5.6, path="walk_run_stop", move_ticks=267),
    FollowScenario("lag_start_8", 4.3, path="lag_start_8", move_ticks=200),
    FollowScenario("sprint_doorway", 5.0, path="sprint_doorway", move_ticks=228),
)
SPRINT_SCENARIO_BY_NAME = {scenario.name: scenario for scenario in SPRINT_SCENARIOS}
REPRESENTATIVE_SCENARIOS = (
    "straight_2_0", "move_stop_800_resume", "first_input_late_one_tick",
)


class FollowingBackend(CalculatorBackend):
    """Calculator world plus one legal visible and registered player fact."""

    def __init__(self, clock, scene, start, yaw_degrees=0.0, *,
                 scenario: FollowScenario, robot_food_points: int = 20,
                 robot_food_drop_tick: int | None = None,
                 robot_food_points_after_drop: int = 9):
        super().__init__(clock, scene, start, yaw_degrees,
                         perturbations=Perturbations())
        self.follow_scenario = scenario
        self.robot_food_points = robot_food_points
        self.robot_food_drop_tick = robot_food_drop_tick
        self.robot_food_points_after_drop = robot_food_points_after_drop
        if self.state.food_points != robot_food_points:
            self.state = replace(self.state, food_points=robot_food_points)
        self.target_tick = 0
        self.target_motion_enabled = False
        self.requested_track_id: str | None = None
        self.first_delayed_input_tick: int | None = None
        self.settled_position = None

    def target_position(self, tick):
        scenario = self.follow_scenario
        target = scenario.target_position(tick)
        if self.settled_position is None or tick <= SETTLE_TICKS:
            return target
        if scenario.path not in {"approach_robot", "wobble_near", "wobble_then_leave"}:
            return target
        own = self.settled_position
        delta = (_TARGET_START[0] - own[0], _TARGET_START[2] - own[2])
        length = math.hypot(*delta)
        direction = tuple(value / length for value in delta)
        elapsed = min(tick - SETTLE_TICKS, scenario.move_ticks - SETTLE_TICKS)
        if scenario.path == "approach_robot":
            distance = max(1.0, length - elapsed * scenario.speed_blocks_per_second * TICK_SECONDS)
        elif scenario.path == "wobble_then_leave" and elapsed > 100:
            distance = 2.5 + (elapsed - 100) * scenario.speed_blocks_per_second * TICK_SECONDS
        else:
            distance = 2.5 + .3 * math.sin(2.0 * math.pi * elapsed / 40.0)
        return own[0] + direction[0] * distance, target[1], own[2] + direction[1] * distance

    def target_velocity(self, tick):
        if tick <= 0:
            return (0.0, 0.0, 0.0)
        before, after = self.target_position(tick - 1), self.target_position(tick)
        return tuple(after[index] - before[index] for index in range(3))

    def target_is_on_ground(self, tick):
        if self.follow_scenario.path == "pillar_wait_resume":
            return _pillar_target_grounded(tick)
        if self.follow_scenario.path in {"slab_step_up_down", "jump_up_platform"}:
            return _height_target_grounded(self.follow_scenario.path, tick)
        return self.target_position(tick)[1] == _TARGET_START[1]

    def enable_target_motion(self) -> None:
        self.target_motion_enabled = True

    def _robot_food_at(self, target_tick: int) -> int:
        if (self.robot_food_drop_tick is not None
                and target_tick >= self.robot_food_drop_tick):
            return self.robot_food_points_after_drop
        return self.robot_food_points

    def advance(self, movement: MovementV1, look_yaw: float = 0.0,
                look_pitch: float = 0.0) -> None:
        food = self._robot_food_at(self.target_tick + int(self.target_motion_enabled))
        if self.state.food_points != food:
            self.state = replace(self.state, food_points=food)
        super().advance(movement, look_yaw, look_pitch)
        if self.target_motion_enabled:
            self.target_tick += 1
            if self.target_tick == SETTLE_TICKS:
                self.settled_position = self.state.position

    def _sample_command(self, action: ActionSnapshotV1 | None):
        if (action is not None and self.target_motion_enabled
                and self.follow_scenario.delay_first_input
                and self.first_delayed_input_tick is None
                and action.movement != MovementV1()):
            delayed_tick = self.movement_tick + 1
            self.perturbations.late_ticks = frozenset({delayed_tick})
            self.first_delayed_input_tick = delayed_tick
        return super()._sample_command(action)

    def step(self, action, deadline, *, observation_request=None):
        self.requested_track_id = (
            None if observation_request is None
            else observation_request.entity_track_id
        )
        return super().step(
            action, deadline, observation_request=observation_request,
        )

    def observation(self, *, request_sequence_id=None, air_positions=()):
        snapshot = super().observation(
            request_sequence_id=request_sequence_id,
            air_positions=air_positions,
        )
        if snapshot.self_state.value.food_points != self.state.food_points:
            snapshot = replace(snapshot,
                self_state=replace(snapshot.self_state,
                    value=replace(snapshot.self_state.value, food_points=self.state.food_points)),
                food_points=replace(snapshot.food_points, value=float(self.state.food_points)))
        perception = snapshot.perception.value
        own = snapshot.self_state.value
        assert perception is not None and own is not None
        target = self.target_position(self.target_tick)
        target_velocity = self.target_velocity(self.target_tick)
        observer_velocity = self.state.velocity_blocks_per_tick
        relative_velocity = tuple(
            target_velocity[index] - observer_velocity[index]
            for index in range(3)
        )
        own_position = (own.position.x, own.position.y, own.position.z)
        relative = Vec3V0(*(target[index] - own_position[index]
                            for index in range(3)))
        missing = self.target_tick in self.follow_scenario.missing_observation_ticks
        template = perception.visible_entities[0]
        visible = () if missing else (replace(
            template,
            track_id=TARGET_TRACK_ID,
            entity_type="minecraft:player",
            display_name="F1 target",
            relative_position=relative,
            relative_velocity=Vec3V0(*relative_velocity),
            bounding_box_size=Vec3V0(.6, 1.8, .6),
        ),)
        snapshot = replace(
            snapshot,
            perception=replace(
                snapshot.perception,
                value=replace(perception, visible_entities=visible),
            ),
        )
        if not missing and self.requested_track_id == TARGET_TRACK_ID:
            tracked = TrackedEntityStateV3(
                TARGET_TRACK_ID, "minecraft:player", relative,
                Vec3V0(*relative_velocity), 0.0, 0.0, Vec3V0(.6, 1.8, .6),
                "standing", self.target_is_on_ground(self.target_tick), True, False, 20.0, 20.0,
            )
            snapshot = replace(
                snapshot,
                tracked_entity=ObservationGroupV2.valid(
                    snapshot.world_time_ticks.value,
                    "client_registered_entity",
                    tracked,
                ),
            )
        return snapshot


def _percentile(values: Iterable[float], percentile: float) -> float | None:
    ordered = sorted(values)
    if not ordered:
        return None
    rank = (len(ordered) - 1) * percentile
    low, high = math.floor(rank), math.ceil(rank)
    if low == high:
        return float(ordered[low])
    fraction = rank - low
    return ordered[low] * (1.0 - fraction) + ordered[high] * fraction


def _nearest_rank(values: Iterable[float], percentile: float) -> float | None:
    ordered = sorted(values)
    if not ordered:
        return None
    return ordered[max(0, math.ceil(percentile * len(ordered)) - 1)]


def _rounded(value: float | None) -> float | None:
    return None if value is None else round(float(value), 6)


def _distance_summary(values: list[float]) -> dict:
    return {
        "sample_count": len(values),
        "mean_blocks": _rounded(sum(values) / len(values) if values else None),
        "p95_blocks": _rounded(_percentile(values, .95)),
        "max_blocks": _rounded(max(values) if values else None),
        "final_blocks": _rounded(values[-1] if values else None),
    }


def _horizontal_distance(first, second) -> float:
    return math.hypot(first[0] - second[0], first[2] - second[2])


def _fixture_premises(scenario, scene, world, wall_cells):
    if scenario.path in {"slab_step_up_down", "jump_up_platform"}:
        from mc2p.motion_nav.known_map_planner import KnownMapBounds, SurfacePlanningRequest
        from mc2p.motion_nav.planning_reference import build_surface_graph, astar_surface_plan
        world = world.view()
        profiles = NavigationSessionProfiles.load(CONFIG)
        end_z = 26 if scenario.path == "slab_step_up_down" else 24
        graph = build_surface_graph(world, KnownMapBounds(-1, 1, 64, 65, 0, end_z + 1, True),
                                    profiles.ground, profiles.action_profiles)
        start = next(node.node_id for node in graph.nodes if node.surface.position == _START)
        goal_y = 64.0 if scenario.path == "slab_step_up_down" else 65.0
        goal = next(node.node_id for node in graph.nodes if node.surface.position == (.5, goal_y, end_z + .5))
        candidate = astar_surface_plan(graph, SurfacePlanningRequest(
            1, "height-fixture", "height-fixture-goal", 1, world.session.value, start, goal,
            maximum_planning_seconds=60.0))
        trajectory = _height_target_trajectory(scenario.path)
        terrain = [(x, 64, z) for x in range(-12, 13)
                   for z in (range(14, 22) if scenario.path == "slab_step_up_down" else range(14, 72))]
        grounded = [position for position, on_ground in trajectory if on_ground]
        jump_motion_valid = True
        if scenario.path == "jump_up_platform":
            first_air = next(index for index, (_, on_ground) in enumerate(trajectory) if not on_ground)
            predicted_y, vertical_speed = 64.0, .42
            for index in range(first_air, len(trajectory)):
                position, on_ground = trajectory[index]
                predicted_y += vertical_speed
                vertical_speed = (vertical_speed - .08) * .98
                if on_ground:
                    jump_motion_valid = vertical_speed < 0.0 and predicted_y <= 65.0 and position[1] == 65.0
                    break
                if abs(position[1] - predicted_y) > 1e-10:
                    jump_motion_valid = False
                    break
        premises = {
            "terrain_known": all(world.cell(cell).knowledge is CellKnowledge.BLOCK for cell in terrain),
            "grounded_player_touches_surface": all(
                abs(y - (64.5 if 13.7 < z < 22.3 else 64.0)) < 1e-8
                if scenario.path == "slab_step_up_down" else abs(y - (65.0 if z > 13.7 else 64.0)) < 1e-8
                for _, y, z in grounded),
            "airborne_flags_present": any(not on_ground for _, on_ground in trajectory),
            "speed_is_2_blocks_per_second": scenario.speed_blocks_per_second == 2.0,
            "final_hold_at_least_80_ticks": scenario.final_hold_ticks >= 80,
            "route_planned": candidate.status.value == "complete",
            "vanilla_vertical_motion": jump_motion_valid,
        }
        if not all(premises.values()):
            raise AssertionError(f"F1 height fixture premises failed: {scenario.name}: {premises}")
        return {**premises, "planned_segment_kinds": [type(edge).__name__ for edge in candidate.segments],
                "planner_status": candidate.status.value, "player_motion_start_tick": SETTLE_TICKS + 1}
    if scenario.path not in {"doorway_turn", "sprint_doorway", "walk_back", "zigzag"}:
        return {}
    world = world.view()
    positions = [scenario.target_position(tick)
                 for tick in range(scenario.scheduled_cancel_tick + 1)]
    known_wall = all(world.cell(cell).knowledge is CellKnowledge.BLOCK
                     for cell in wall_cells)
    player_outside_wall = all(
        (math.floor(x), math.floor(y), math.floor(z)) not in wall_cells
        for x, y, z in positions
    )
    # Each scripted step is a straight segment. Its swept body bounds must
    # clear the wall; the only turn by the doorway happens beyond the wall.
    path_clear = all(not (
        min(first[0], second[0]) - .3 < cell[0] + 1
        and max(first[0], second[0]) + .3 > cell[0]
        and min(first[1], second[1]) < cell[1] + 1
        and max(first[1], second[1]) + 1.8 > cell[1]
        and min(first[2], second[2]) - .3 < cell[2] + 1
        and max(first[2], second[2]) + .3 > cell[2]
    ) for first, second in zip(positions, positions[1:]) for cell in wall_cells)
    flat_ground = all(y == 64.0 and (math.floor(x), 63, math.floor(z)) in scene.solids
                      for x, y, z in positions)
    premises = {
        "wall_known": known_wall,
        "player_outside_wall_cells": player_outside_wall,
        "player_path_clears_wall": path_clear,
        "flat_ground_at_y63": flat_ground,
        ("speed_is_5_blocks_per_second" if scenario.path == "sprint_doorway"
         else "speed_is_2_blocks_per_second"): scenario.speed_blocks_per_second == (
            5.0 if scenario.path == "sprint_doorway" else 2.0),
        "final_hold_at_least_80_ticks": scenario.final_hold_ticks >= 80,
    }
    if not all(premises.values()):
        raise AssertionError(f"F1 fixture premises failed: {scenario.name}: {premises}")
    return premises


def _tick_evidence(
    *, tick: int, clock: list[int], backend: FollowingBackend,
    session: NavigationSession, driver: RuntimeNavigationDriver,
    goal_state: GoalState, goal_position: tuple[float, float, float],
    frame_diagnostics, command_activities: dict,
) -> TickEvidence:
    diagnostics = session.diagnostics
    report = session.report
    applied_request = (
        backend.applied_commands[-1][1]
        if backend.applied_commands[-1][0] == backend.movement_tick else None
    )
    if (frame_diagnostics is not None
            and frame_diagnostics.action_request_sequence is not None):
        command_activities[frame_diagnostics.action_request_sequence] = (
            frame_diagnostics.movement_activity
        )
    applied_activity = command_activities.get(applied_request)
    return TickEvidence(
        tick=backend.movement_tick,
        now_ns=clock[0],
        position=backend.state.position,
        on_ground=backend.state.on_ground,
        controller_ids=diagnostics.controller_ids,
        source_bound=diagnostics.source_bound and driver.source is not None,
        state=diagnostics.state.value,
        reason=diagnostics.reason,
        damage=backend.damage_taken,
        damage_limit=0.0,
        committed_damage=diagnostics.damage_spent,
        request_generation=diagnostics.request_generation,
        goal_revision=diagnostics.goal_revision,
        wait_frames=diagnostics.information_wait_frames,
        applied_request=applied_request,
        applied_movement=backend.applied[-1],
        issued_commands=tuple(backend.submitted_commands),
        proposed_movement_intents=(
            () if frame_diagnostics is None
            else frame_diagnostics.proposed_movement_intents
        ),
        selected_intents=(
            () if frame_diagnostics is None else frame_diagnostics.selected_intents
        ),
        action_movement=(
            None if frame_diagnostics is None else frame_diagnostics.action_movement
        ),
        goal_position=goal_position,
        goal_state=goal_state,
        velocity=backend.state.velocity_blocks_per_tick,
        pose=backend.state.pose,
        yaw_radians=backend.state.yaw_radians,
        risk_policy_id=goal_state.risk_policy_id,
        action_index=diagnostics.action_index,
        retry_attempt_id=diagnostics.retry_last_failure_attempt_id,
        observation_sequence=backend.sequence,
        route_id=diagnostics.route_id,
        submitted_request=(
            None if frame_diagnostics is None
            else frame_diagnostics.action_request_sequence
        ),
        handoff=diagnostics.handoff,
        risk_actions=diagnostics.risk_actions,
        retry_round_failures=diagnostics.retry_round_failures,
        retry_total_failures=diagnostics.retry_total_failures,
        retry_cause_counts=tuple(
            (cause.value, count) for cause, count in diagnostics.retry_cause_counts
        ),
        retry_progress_version=diagnostics.retry_progress_version,
        retry_progress_evidence=diagnostics.retry_progress_evidence,
        retry_approved_round=diagnostics.retry_approved_round,
        retry_approved_total=diagnostics.retry_approved_total,
        retry_approved_cause_counts=tuple(
            (cause.value, count)
            for cause, count in diagnostics.retry_approved_cause_counts
        ),
        support_fraction=diagnostics.support_fraction,
        illegal_transition_count=diagnostics.illegal_transition_count,
        body_control_progress=diagnostics.body_control_progress,
        task_demand_state=session.task_demand_state,
        goal_motion_active=(session._frame is not None
                            and session._goal_motion_is_valid(session._frame)),
        active_waits=diagnostics.active_waits,
        planning_work_owned=diagnostics.planning_work_owned,
        planning_work_identity_valid=diagnostics.planning_work_identity_valid,
        planning_permit_identity_valid=diagnostics.planning_permit_identity_valid,
        planning_information_identity_valid=(
            diagnostics.planning_information_identity_valid
        ),
        async_work_diagnostics=session.async_work_diagnostics,
        active_motion_mailboxes=session.active_motion_mailboxes,
        applied_body_activity=applied_activity,
        recovery_budget_kind=diagnostics.recovery_budget_kind,
        recovery_maximum_starts=diagnostics.recovery_maximum_starts,
        recovery_window_starts=diagnostics.recovery_window_starts,
        recovery_total_starts=diagnostics.recovery_total_starts,
        recovery_limit_status=diagnostics.recovery_limit_status,
        recovery_limit_window_starts=diagnostics.recovery_limit_window_starts,
        reach_policy=report.reach_policy,
        observed_goal_status=report.observed_goal_status,
        body_control_activities=diagnostics.body_control_activities,
        recovery_wait_status=diagnostics.recovery_wait_status,
        session_state=report.state,
    )


@lru_cache(maxsize=None)
def run_scenario(scenario: FollowScenario, *, risk_tiered_tracking="off",
                 standoff_source=FOLLOW_STANDOFF_SOURCE) -> dict:
    return _run_scenario(scenario, _RecordingTrace(), risk_tiered_tracking=risk_tiered_tracking,
                         standoff_source=standoff_source)


def run_scenario_with_trace(
    scenario: FollowScenario,
    trace_writer,
    *,
    cancel_when=None,
    after_tick=None,
    control_path_started=None,
    control_path_finished=None,
    harness_frame_started=None,
    harness_frame_finished=None,
    trajectory_sink=None,
    risk_tiered_tracking="off",
    standoff_source=FOLLOW_STANDOFF_SOURCE,
    robot_food_points=20,
    robot_food_drop_tick=None,
    robot_food_points_after_drop=9,
) -> dict:
    if cancel_when is not None and not callable(cancel_when):
        raise TypeError("long-session cancel predicate must be callable")
    if after_tick is not None and not callable(after_tick):
        raise TypeError("long-session tick callback must be callable")
    if ((control_path_started is None) != (control_path_finished is None)
            or (control_path_started is not None
                and not callable(control_path_started))
            or (control_path_finished is not None
                and not callable(control_path_finished))):
        raise TypeError("long-session control-path callbacks must be callable")
    if ((harness_frame_started is None) != (harness_frame_finished is None)
            or (harness_frame_started is not None
                and not callable(harness_frame_started))
            or (harness_frame_finished is not None
                and not callable(harness_frame_finished))):
        raise TypeError("long-session harness-frame callbacks must be callable")
    return _run_scenario(
        scenario, trace_writer,
        cancel_when=cancel_when, after_tick=after_tick,
        control_path_started=control_path_started,
        control_path_finished=control_path_finished,
        harness_frame_started=harness_frame_started,
        harness_frame_finished=harness_frame_finished,
        trajectory_sink=trajectory_sink,
        risk_tiered_tracking=risk_tiered_tracking,
        standoff_source=standoff_source,
        robot_food_points=robot_food_points,
        robot_food_drop_tick=robot_food_drop_tick,
        robot_food_points_after_drop=robot_food_points_after_drop,
    )


def _run_scenario(
    scenario: FollowScenario,
    trace_writer,
    *,
    cancel_when=None,
    after_tick=None,
    control_path_started=None,
    control_path_finished=None,
    harness_frame_started=None,
    harness_frame_finished=None,
    trajectory_sink=None,
    risk_tiered_tracking="off",
    standoff_source=FOLLOW_STANDOFF_SOURCE,
    robot_food_points=20,
    robot_food_drop_tick=None,
    robot_food_points_after_drop=9,
) -> dict:
    if type(scenario) is not FollowScenario:
        raise TypeError("F1-C requires a frozen FollowScenario")
    clock = [100_000_000]
    scene = lane([[63]] * 72, width=25)
    wall_cells = frozenset()
    if scenario.path in {"doorway_turn", "sprint_doorway"}:
        wall_cells = frozenset((x, y, 12) for x in range(-12, 13)
                               if x != 0 for y in (64, 65))
        scene = replace(scene, solids={**scene.solids,
                                      **{cell: "minecraft:stone" for cell in wall_cells}})
    if scenario.path == "unstandable_wait_recover":
        # The target walks along row z=4 on ordinary ground. Only the ideal
        # stand and its expanded arrival region lie over this three-block pit.
        missing_floor = {(x, 63, z) for x in range(-1, 2) for z in range(1, 4)}
        scene = replace(scene, solids={cell: block for cell, block in scene.solids.items()
                                      if cell not in missing_floor})
    if scenario.path == "pillar_wait_resume":
        # Sealed known room (x in [-5, 5], z in [-3, 10], y in [63, 72]) with a
        # 3-block freestanding stone pillar at (0, 64..66, 4) so the planner can
        # prove the pillar top unreachable without exploring outside the room.
        room = {}
        for x in range(-5, 6):
            for z in range(-3, 11):
                room[(x, 63, z)] = "minecraft:stone"
                room[(x, 72, z)] = "minecraft:stone"
                if x in (-5, 5) or z in (-3, 10):
                    for y in range(64, 72):
                        room[(x, y, z)] = "minecraft:stone"
        for y in (64, 65, 66):
            room[(0, y, 4)] = "minecraft:stone"
        from tests.sim.backend import Scene
        scene = Scene(room, ((-5, 5), (63, 72), (-3, 10)))
    if scenario.path in {"slab_step_up_down", "jump_up_platform"}:
        cells = {(x, 64, z): SLAB_ID if scenario.path == "slab_step_up_down" else "minecraft:stone"
                 for x in range(-12, 13)
                 for z in (range(14, 22) if scenario.path == "slab_step_up_down" else range(14, 72))}
        scene = replace(scene, solids={**scene.solids, **cells})
    backend = FollowingBackend(clock, scene.with_floor(), _START,
                               scenario=scenario, robot_food_points=robot_food_points,
                               robot_food_drop_tick=robot_food_drop_tick,
                               robot_food_points_after_drop=robot_food_points_after_drop)
    runtime = PlayerRuntimeV1(backend, trace_writer, lambda: clock[0])
    planner = InlinePlannerWorker()
    motion = InlineMotionWorker()
    session = None
    try:
        reset = runtime.reset(ResetRequestV0(
            "f1-follow-reset", backend.episode, "test", 1, 20_000_000_000,
        ))
        if not reset.succeeded:
            raise RuntimeError("F1 following reset failed")
        if scenario.initial_unknown_cells:
            seed_memory(
                runtime,
                backend.scene,
                exclude=frozenset(scenario.initial_unknown_cells),
            )
        else:
            seed_memory(runtime, backend.scene)
        fixture_premises = _fixture_premises(scenario, backend.scene,
                                           runtime.navigation_observation_adapter.snapshot_world_port,
                                           wall_cells)
        bootstrap_deadline = clock[0] + 500_000_000
        runtime.control_frame(
            _task(bootstrap_deadline), BehaviorProfileV0(), bootstrap_deadline,
            proposals=(ControlFrameProposalV1(
                observation_request=ObservationRequestV3(
                    "navigation_v1", entity_track_id=TARGET_TRACK_ID,
                ),
            ),),
        )
        profiles = NavigationSessionProfiles.load(CONFIG)
        session = NavigationSession(
            f"f1/{scenario.name}", profiles,
            planner_worker=planner, motion_worker=motion,
            route_admitter=tracking_admitter(risk_tiered_tracking),
            clock_ns=lambda: clock[0],
        )
        driver = RuntimeNavigationDriver(
            runtime, session, clock_ns=lambda: clock[0],
            observation_request=ObservationRequestV3(
                "navigation_v1", entity_track_id=TARGET_TRACK_ID,
            ),
        )
        backend.set_external_perturbation_guard(lambda: follow.navigation.source is not None)
        backend.set_external_impulse_guard(lambda: follow.navigation.session.has_owned_body_control)
        selection = select_interaction(
            InteractionRequest(
                task=InteractionTask.FOLLOW, target_track_id=TARGET_TRACK_ID,
                target_entity_type=runtime.observation.tracked_entity.value.entity_type,
                task_id=f"f1-task/{scenario.name}", goal_id=f"f1-goal/{scenario.name}",
                overrides={"standoff_source": standoff_source},
            ),
            InteractionDependencies(
                navigation=driver, profiles=profiles,
                search_worker=DeterministicExplorationSearchWorker(),
            ),
        )
        if isinstance(selection, CapabilityUnavailable):
            raise RuntimeError(f"F1 simulation interaction unavailable: {selection.reason}")
        follow = selection.skill
        started = follow.start(clock[0])
        standoff_submissions = []

        def record_standoff_submission():
            stand = follow.last_submitted_stand_position
            assert stand is not None
            standoff_submissions.append({
                "movement_tick": backend.movement_tick,
                "target_movement_tick": backend.target_tick,
                "source": follow.last_standoff_source,
                "stand_position": (stand.x, stand.y, stand.z),
                "target_position": backend.target_position(backend.target_tick),
            })

        if follow.revision > 0:
            record_standoff_submission()
        if started.status not in {
            KnownWorldFollowStatus.STARTED, KnownWorldFollowStatus.HOLDING_POSITION,
            KnownWorldFollowStatus.WAITING_FOR_ROUTE, KnownWorldFollowStatus.FOLLOWING,
            KnownWorldFollowStatus.NEEDS_TARGET_OBSERVATION,
        }:
            raise RuntimeError(f"F1 following did not start: {started.status}")
        initial_goal_surface_statuses = None
        if scenario.path == "unstandable_wait_recover":
            own = Vec3V0(*backend.state.position)
            relative = Vec3V0(*(_TARGET_START[index] - backend.state.position[index]
                               for index in range(3)))
            stand = standoff_point(own, relative, follow.stand_distance_blocks)
            initial_goal_surface_statuses = {
                name: driver.goal_surface_status(standoff_region(
                    stand, own, half_extent_blocks=extent, height=StandoffHeight.AT_STAND,
                )) for name, extent in (("arrival", follow.arrival_half_extent_blocks),
                                       ("expanded", follow.fallback_arrival_half_extent_blocks))
            }
        backend.enable_target_motion()

        monitor = InvariantMonitor()
        command_activities: dict = {}
        goal_position = _TARGET_START
        goal_state = driver.goal
        accepted_revisions = follow.revision
        rejected_revisions = 0
        throttled_revisions = 0
        unchanged_updates = 0
        duplicate_updates = 0
        fresh_observation_updates = 0
        observation_gaps = 0
        update_status_counts: dict[str, int] = {}
        response_frames: list[dict] = []
        measurement_start_tick = backend.movement_tick
        measurement_start_position = backend.state.position
        last_follow_observation_sequence = runtime.observation.sequence_id
        overall_excess_lags = [max(
            0.0, INITIAL_TARGET_DISTANCE_BLOCKS - FOLLOW_RESUME_DISTANCE_BLOCKS,
        )]
        stable_excess_lags: list[float] = []
        overall_raw_distances = [INITIAL_TARGET_DISTANCE_BLOCKS]
        stable_raw_distances: list[float] = []
        last_owner = ()
        controller_switches = 0
        zero_intervals: list[list[int]] = []
        zero_start: int | None = None
        recoveries = 0
        cancellation_requested = False
        observed_ticks = 0
        state_history: list[dict] = []
        last_state_reason = None
        revision_information_waits: list[dict] = []
        revision_information_movement_gap_ticks: list[int] = []
        revision_pre_control_states: list[dict] = []
        follow_metric_samples: list[dict] = []
        waiting_violations = []

        for tick in range(1, scenario.maximum_ticks + 1):
            driver = follow.navigation
            session = driver.session
            observed_ticks = tick
            actions_before = len(backend.actions)
            position_before = backend.state.position
            target_position_before = backend.target_position(backend.target_tick)
            velocity_before = backend.state.velocity_blocks_per_tick
            request_movement_tick = backend.movement_tick
            revision_requests = []
            primary_follow_result = None
            revision_before_update = revision_after_update = follow.revision
            pending_follow_result = None
            fresh_follow_observation = False
            benchmark_cancel = (
                cancel_when(tick) if cancel_when is not None else False
            )
            if harness_frame_started is not None:
                harness_frame_started(tick, runtime.backend_elapsed_ns_total)
            if control_path_started is not None:
                control_path_started(tick)

            should_cancel = (
                tick == scenario.scheduled_cancel_tick
                or benchmark_cancel
            )
            if should_cancel and not cancellation_requested:
                primary_follow_result = follow.cancel()
                cancellation_requested = True
            elif follow.state in {
                KnownWorldFollowState.FOLLOWING,
                KnownWorldFollowState.NEEDS_TARGET_OBSERVATION,
            } and runtime.observation.sequence_id != last_follow_observation_sequence:
                if scenario.update_calls_per_tick != 1:
                    raise AssertionError(
                        "F1-C only updates once for each fresh Runtime observation"
                    )
                last_follow_observation_sequence = runtime.observation.sequence_id
                fresh_follow_observation = True
                revision_before_update = follow.revision
                primary_follow_result = follow.update(clock[0])
                revision_after_update = follow.revision

            if follow.state is KnownWorldFollowState.STOPPING:
                pending_follow_result = follow.update(clock[0])

            # D170: Reach owns revision timing; a revision bump marks a submission.
            submitted_this_tick = (
                primary_follow_result is not None
                and revision_after_update > revision_before_update
            )
            revised_this_tick = submitted_this_tick and revision_before_update > 0
            if submitted_this_tick:
                record_standoff_submission()
            pre_control_missing = len(session.report.missing_cells)
            pre_control_has_incumbent = session.body_route_snapshot is not None
            if revised_this_tick:
                revision_pre_control_states.append({
                    "tick": tick,
                    "revision": primary_follow_result.revision,
                    "state": session.report.state.value,
                    "terminal": session.report.terminal,
                    "missing_cell_count": pre_control_missing,
                    "incumbent_route_id": (
                        session.diagnostics.incumbent_route_id
                    ),
                })

            deadline_ns = None
            if driver.source is not None or follow.state is KnownWorldFollowState.FOLLOWING:
                deadline_ns = clock[0] + 500_000_000
                follow.tick(BehaviorProfileV0(), deadline_ns)
                driver = follow.navigation
                session = driver.session
            else:
                backend.free_tick()
            if control_path_finished is not None:
                control_path_finished(tick, deadline_ns, clock[0])

            if fresh_follow_observation:
                fresh_observation_updates += 1
            if primary_follow_result is not None:
                status = primary_follow_result.status
                update_status_counts[status.value] = (
                    update_status_counts.get(status.value, 0) + 1
                )
                if submitted_this_tick:
                    accepted_revisions += 1
                    assert (primary_follow_result.submitted_target_position
                            is not None)
                    submitted = primary_follow_result.submitted_target_position
                    goal_position = (submitted.x, submitted.y, submitted.z)
                    goal_state = driver.goal
                    if revised_this_tick:
                        revision_requests.append({
                            "revision": primary_follow_result.revision,
                            "movement_tick": request_movement_tick,
                        })
                elif status is KnownWorldFollowStatus.FOLLOWING:
                    dest = follow.reach.destination
                    sub = follow.reach.submitted
                    if (dest is not None and sub is not None
                            and math.dist((dest.anchor.x, dest.anchor.y, dest.anchor.z),
                                          (sub.anchor.x, sub.anchor.y, sub.anchor.z)) > 1.0e-4):
                        throttled_revisions += 1
                    else:
                        unchanged_updates += 1
                elif status is KnownWorldFollowStatus.DUPLICATE_OBSERVATION:
                    duplicate_updates += 1
                elif status in {
                    KnownWorldFollowStatus.NEEDS_TARGET_OBSERVATION,
                    KnownWorldFollowStatus.OBSERVATION_UNAVAILABLE,
                }:
                    observation_gaps += 1
                elif status in {
                    KnownWorldFollowStatus.TARGET_INVALID,
                    KnownWorldFollowStatus.TARGET_DEAD,
                    KnownWorldFollowStatus.SESSION_CHANGED,
                    KnownWorldFollowStatus.OBSERVATION_REWRITTEN,
                }:
                    rejected_revisions += 1
            if pending_follow_result is not None:
                status = pending_follow_result.status
                update_status_counts[status.value] = (
                    update_status_counts.get(status.value, 0) + 1
                )

            frame_diagnostics = (
                driver.last_frame_diagnostics
                if len(backend.actions) > actions_before else None
            )
            if goal_state is not None and follow.reach.mode == "direct":
                monitor.check(_tick_evidence(
                    tick=tick, clock=clock, backend=backend,
                    session=session, driver=driver,
                    goal_state=goal_state, goal_position=goal_position,
                    frame_diagnostics=frame_diagnostics,
                    command_activities=command_activities,
                ))
            elif backend.damage_taken:
                waiting_violations.append([
                    backend.movement_tick, "F1_DAMAGE",
                    "non-direct follow phase must remain damage-free",
                ])
            diagnostics = session.diagnostics
            missing_for_wait = pre_control_missing or len(session.report.missing_cells)
            information_wait_with_incumbent = (
                missing_for_wait > 0
                and (pre_control_has_incumbent or session.body_route_snapshot is not None)
            )
            if revised_this_tick and information_wait_with_incumbent:
                revision_information_waits.append({
                    "tick": tick,
                    "revision": primary_follow_result.revision,
                    "missing_cell_count": missing_for_wait,
                })
            state_reason = (session.report.state.value, session.report.reason)
            if state_reason != last_state_reason:
                state_history.append({
                    "tick": tick,
                    "state": state_reason[0],
                    "reason": state_reason[1],
                    "goal_revision": session.report.goal_revision,
                })
                last_state_reason = state_reason
            recoveries = max(recoveries, diagnostics.recovery_total_starts)
            owner = tuple(
                (item, diagnostics.route_id if item == "route_executor" else None)
                for item in diagnostics.controller_ids
            )
            if owner and last_owner and owner != last_owner:
                controller_switches += 1
            if owner:
                last_owner = owner

            position_after = backend.state.position
            moved = _horizontal_distance(position_after, position_before)
            target_after = backend.target_position(backend.target_tick)
            applied_movement = backend.applied[-1]
            if goal_state is None and not cancellation_requested:
                if applied_movement != MovementV1() or moved > .001 or backend.damage_taken:
                    waiting_violations.append([
                        backend.movement_tick, "F1_WAIT",
                        "no-goal standoff wait must stay neutral, stationary and damage-free",
                    ])
                if follow.state not in {KnownWorldFollowState.FOLLOWING,
                                        KnownWorldFollowState.NEEDS_TARGET_OBSERVATION}:
                    waiting_violations.append([
                        backend.movement_tick, "F1_WAIT", "standoff wait ended the follow task",
                    ])
            follow_metric_samples.append({
                "movement_tick": backend.movement_tick,
                "target_movement_tick": backend.target_tick,
                "robot_position": position_after,
                "target_position": target_after,
                "robot_step_blocks": moved,
                "target_step_blocks": _horizontal_distance(target_after, target_position_before),
                "standoff_source": follow.last_standoff_source,
                "target_speed_blocks_per_second": math.hypot(
                    *backend.target_velocity(backend.target_tick)[::2],
                ) / TICK_SECONDS,
                "robot_speed_blocks_per_tick": math.hypot(
                    *backend.state.velocity_blocks_per_tick[::2],
                ),
                "robot_speed_blocks_per_second": math.hypot(
                    *backend.state.velocity_blocks_per_tick[::2],
                ) / TICK_SECONDS,
                "robot_speed_before_blocks_per_second": math.hypot(
                    *velocity_before[::2],
                ) / TICK_SECONDS,
                "has_movement_input": bool(
                    applied_movement.forward or applied_movement.strafe
                ),
                "in_goal_region": (
                    goal_state is not None
                    and goal_state.region.min_x <= position_after[0] <= goal_state.region.max_x
                    and goal_state.region.min_y <= position_after[1] <= goal_state.region.max_y
                    and goal_state.region.min_z <= position_after[2] <= goal_state.region.max_z
                ),
                "recovery_total_starts": diagnostics.recovery_total_starts,
                "recovery_limit_status": (
                    None if diagnostics.recovery_limit_status is None
                    else diagnostics.recovery_limit_status.value
                ),
                "revision": follow.revision,
                "phase": ("settling" if backend.target_tick <= SETTLE_TICKS else
                          "event" if backend.target_tick <= scenario.move_ticks else "final_hold")
                         if scenario.path in EVENT_PATHS
                         else "original",
                "phase_start_tick": SETTLE_TICKS,
                "target_is_on_ground": backend.target_is_on_ground(backend.target_tick),
                "navigation_state": session.report.state.value,
                "navigation_reason": session.report.reason,
                "follow_state": follow.state.value,
                "follow_status": None if primary_follow_result is None else primary_follow_result.status.value,
                "reach_status": follow.reach.status.value,
                "target_is_still": follow.target_is_still,
                "effective_hold_distance_blocks": (follow.resume_distance_blocks
                                                   if follow.target_is_still else follow.stand_distance_blocks),
                "navigation_goal_active": goal_state is not None,
                "damage_taken": backend.damage_taken,
                "goal_satisfied": session.report.observed_goal_status is ObservedGoalStatus.SATISFIED,
                "submitted_stand_position": None if goal_state is None else (
                    (goal_state.region.min_x + goal_state.region.max_x) / 2,
                    (goal_state.region.min_y + goal_state.region.max_y) / 2,
                    (goal_state.region.min_z + goal_state.region.max_z) / 2,
                ),
            })
            if (information_wait_with_incumbent
                    and applied_movement == MovementV1()):
                revision_information_movement_gap_ticks.append(tick)
            response_frames.append({
                "movement_tick": backend.movement_tick,
                "position": position_after,
                "driver_state": driver.state.value,
                "source_bound": driver.source is not None,
                "goal_satisfied": (
                    session.report.observed_goal_status
                    is ObservedGoalStatus.SATISFIED
                ),
                "goal_revision": session.report.goal_revision,
                "goal_revision_requests": revision_requests,
                "goal_position": follow_metric_samples[-1]["submitted_stand_position"],
                "applied_movement": asdict(applied_movement),
            })
            if trajectory_sink is not None:
                trajectory_sink({
                    **response_frames[-1],
                    "velocity": backend.state.velocity_blocks_per_tick,
                    "on_ground": backend.state.on_ground,
                    "controller_ids": diagnostics.controller_ids,
                    "body_handoff": (None if diagnostics.handoff is None else asdict(diagnostics.handoff)),
                    "planning_submissions": sum(item.operation == "submit" for item in planner.activity),
                    "motion_submissions": sum(item.operation == "submit" for item in motion.activity),
                })


            if moved <= .005 and driver.source is not None:
                if zero_start is None:
                    zero_start = tick
            elif zero_start is not None:
                if tick - zero_start >= 3:
                    zero_intervals.append([zero_start, tick - 1])
                zero_start = None

            raw_distance = _horizontal_distance(position_after, target_after)
            lag = max(0.0, raw_distance - FOLLOW_RESUME_DISTANCE_BLOCKS)
            overall_raw_distances.append(raw_distance)
            overall_excess_lags.append(lag)
            if scenario.stable_tick(backend.target_tick):
                stable_raw_distances.append(raw_distance)
                stable_excess_lags.append(lag)
            if harness_frame_finished is not None:
                harness_frame_finished(
                    tick,
                    revised_this_tick,
                    runtime.backend_elapsed_ns_total,
                )
            if after_tick is not None:
                after_tick(tick)
            if cancellation_requested and driver.source is None:
                break

        if zero_start is not None and observed_ticks - zero_start + 1 >= 3:
            zero_intervals.append([zero_start, observed_ticks])

        product_responses = revision_responses(
            response_frames,
            start_tick=measurement_start_tick,
            start_position=measurement_start_position,
            mode=(RevisionResponseMode
                  .MOVEMENT_OR_MATCHING_SATISFACTION),
        )
        response_details = [
            {**item, "evidence": item["end"], "end": (
                "effective" if item["end"] in {"movement", "satisfied"}
                else item["end"]
            )}
            for item in product_responses
        ]
        response_outcomes = {
            end: sum(item["end"] == end for item in response_details)
            for end in ("effective", "superseded", "unanswered")
        }

        planning_submissions = sum(
            item.operation == "submit" for item in planner.activity
        )
        planning_ratio = planning_submissions / accepted_revisions if accepted_revisions else None
        response_values = [
            item["response_ticks"] for item in response_details
            if item["end"] == "effective"
        ]
        unanswered = response_outcomes["unanswered"]
        response_p95 = _nearest_rank(response_values, .95)
        violations = [list(item) for item in monitor.violations] + waiting_violations
        overall_raw = _distance_summary(overall_raw_distances)
        stable_raw = _distance_summary(stable_raw_distances)
        overall_excess = _distance_summary(overall_excess_lags)
        stable_excess = _distance_summary(stable_excess_lags)
        final_raw = overall_raw_distances[-1]
        final_lag = overall_excess_lags[-1]
        capability_gates_apply = scenario.cancel_tick is None
        stable_gate = (
            None if (not capability_gates_apply
                     or not scenario.in_scope_speed) else bool(
                stable_excess["mean_blocks"] is not None
                and stable_excess["p95_blocks"] is not None
                and stable_excess["mean_blocks"] <= MAX_STABLE_MEAN_LAG_BLOCKS
                and stable_excess["p95_blocks"] <= MAX_STABLE_P95_LAG_BLOCKS
            )
        )
        scenario_checks = _scenario_checks(
            scenario, follow_metric_samples, final_raw,
            start_status=started.status.value,
            initial_surface_statuses=initial_goal_surface_statuses,
        )
        final_hold_required = scenario.cancel_tick is None
        gates = {
            "stable_lag": stable_gate,
            "final_within_standoff_band": (
                None if not final_hold_required
                else FOLLOW_RETREAT_DISTANCE_BLOCKS <= final_raw <= FOLLOW_RESUME_DISTANCE_BLOCKS
            ),
            "planning_ratio": (
                None if not capability_gates_apply else
                planning_ratio is not None and planning_ratio <= MAX_PLANNING_SUBMISSIONS_PER_REVISION
            ),
            "safety": len(violations) == SAFETY_VIOLATION_LIMIT,
            "revision_response": (
                None if (scenario.name in {"straight_2_0", "pillar_wait_resume"}
                         or not capability_gates_apply or (
                    scenario.path in {"wobble_near", "jump_in_place"}
                    and not response_details)) else
                unanswered == 0 and response_p95 is not None
                and response_p95 <= MAX_REVISION_RESPONSE_P95_TICKS
            ),
            "terminal": (
                session.report.state.value == "cancelled"
                and driver.source is None
            ),
        }
        if scenario.path == "pillar_wait_resume":
            gates["pillar_wait_resume"] = all(
                scenario_checks[key] for key in (
                    "wait_all_following", "wait_task_not_ended",
                    "wait_stationary_ge_90pct", "wait_reach_waiting_or_stopped",
                    "resumed_within_200_ticks", "final_within_standoff_band",
                    "damage_free",
                )
            )
        applicable = [value for value in gates.values() if value is not None]
        return {
            "schema_version": SCHEMA_VERSION,
            "scenario": scenario.name,
            "standoff_source": standoff_source,
            "standoff_source_counts": dict(follow.standoff_source_counts),
            "standoff_source_switches": sum(
                first["source"] != second["source"]
                for first, second in zip(standoff_submissions, standoff_submissions[1:])
            ),
            "standoff_submissions": standoff_submissions,
            "fixture_premises": fixture_premises,
            "formal_chain": (
                "PlayerRuntimeV1->RuntimeNavigationDriver->"
                "KnownWorldFollowDriver"
            ),
            "configuration": {
                **asdict(scenario),
                "stand_distance_blocks": follow.stand_distance_blocks,
                "arrival_half_extent_blocks": follow.arrival_half_extent_blocks,
                "resume_distance_blocks": follow.resume_distance_blocks,
                "retreat_distance_blocks": follow.retreat_distance_blocks,
                "target_still_displacement_blocks": follow.target_still_displacement_blocks,
                "fallback_arrival_half_extent_blocks": follow.fallback_arrival_half_extent_blocks,
            },
            "start_status": started.status.value,
            "initial_goal_surface_statuses": initial_goal_surface_statuses,
            "scenario_checks": scenario_checks,
            "event_window": {"start_target_tick": SETTLE_TICKS + 1,
                             "end_target_tick": scenario.move_ticks},
            "target_speed_semantics": (
                "scripted event after 160 stationary settling ticks"
                if scenario.path in EVENT_PATHS else
                "maximum horizontal speed with sinusoidal lateral drift"
                if scenario.path == "lateral" else
                "constant straight-line speed during moving phases"
            ),
            "excess_lag_definition": (
                "max(0,horizontal_target_distance-resume_distance_blocks)"
            ),
            "distance_sampling_windows": {
                "overall": {
                    "definition": (
                        "initial pre-control distance through the final "
                        "observed movement tick"
                    ),
                    "includes_initial_distance": True,
                    "sample_count": len(overall_raw_distances),
                },
                "stable": {
                    "definition": (
                        "scripted event after a 40-tick warmup, including scripted pauses"
                        if scenario.path in EVENT_PATHS else
                        "moving target phases after a 40-tick warmup; "
                        "pause and final hold samples excluded"
                    ),
                    "includes_initial_distance": False,
                    "sample_count": len(stable_raw_distances),
                },
            },
            "risk_tiered_tracking": risk_tiered_tracking,
            "initial_raw_distance_blocks": INITIAL_TARGET_DISTANCE_BLOCKS,
            "overall_raw_distance": overall_raw,
            "stable_raw_distance": stable_raw,
            "overall_excess_lag": overall_excess,
            "stable_excess_lag": stable_excess,
            "final_raw_distance_blocks": _rounded(final_raw),
            "final_excess_lag_blocks": _rounded(final_lag),
            "revision_response_details": response_details,
            "revision_response_outcomes": response_outcomes,
            "revision_response_p95_ticks": response_p95,
            "unanswered_revisions": unanswered,
            "accepted_revisions": accepted_revisions,
            "rejected_revisions": rejected_revisions,
            "throttled_revisions": throttled_revisions,
            "unchanged_updates": unchanged_updates,
            "duplicate_updates": duplicate_updates,
            "fresh_observation_updates": fresh_observation_updates,
            "observation_gap_updates": observation_gaps,
            "update_status_counts": dict(sorted(update_status_counts.items())),
            "planning_submissions": planning_submissions,
            "planning_submissions_per_accepted_revision": _rounded(planning_ratio),
            "task_recoveries": recoveries,
            "controller_switches": controller_switches,
            "zero_displacement_intervals": zero_intervals,
            "zero_displacement_ticks": sum(
                end - begin + 1 for begin, end in zero_intervals
            ),
            "i4_violations": sum(item[1] == "I4" for item in violations),
            "safety_violations": violations,
            "terminal_session_state": session.report.state.value,
            "terminal_session_reason": session.report.reason,
            "terminal_driver_state": driver.state.value,
            "terminal_driver_reason": driver.reason,
            "source_released": driver.source is None,
            "approach_diagnostics": {
                "mode": follow.reach.mode,
                "mode_transitions": tuple(follow.reach.mode_transitions),
                "navigation_rebuilds": follow.reach.diagnostics()["generation"],
                "destination_replacements": len(follow.reach.destination_log),
                "target_ground_y_fallbacks": follow.target_ground_y_fallbacks,
            },
            "first_delayed_input_tick": backend.first_delayed_input_tick,
            "applied_perturbations": [list(item)
                                      for item in backend.applied_perturbations],
            "observed_ticks": observed_ticks,
            "state_history": state_history,
            "revision_information_waits": revision_information_waits,
            "revision_information_movement_gap_ticks": (
                revision_information_movement_gap_ticks
            ),
            "revision_pre_control_states": revision_pre_control_states,
            "follow_metric_samples": follow_metric_samples,
            "gates": gates,
            "passed": all(applicable),
        }
    finally:
        if session is not None:
            session.close()
        runtime.close()


def _scenario_checks(scenario, samples, final_distance, *, start_status=None,
                     initial_surface_statuses=None):
    if scenario.path == "pillar_wait_resume":
        waiting_values = {status.value for status in WAITING_STATUSES}
        wait_samples = [row for row in samples if 1 <= row["target_movement_tick"] <= 200]
        stationary_ticks = sum(row["robot_speed_blocks_per_tick"] <= .02 for row in wait_samples)
        stationary_ratio = stationary_ticks / len(wait_samples) if wait_samples else 0.0
        post_ground = [row for row in samples
                       if row["target_movement_tick"] > 200
                       and row["target_is_on_ground"]
                       and row["target_position"][1] == 64.0]
        entered_tick = next(
            (row["target_movement_tick"] - post_ground[0]["target_movement_tick"]
             for row in post_ground
             if FOLLOW_RETREAT_DISTANCE_BLOCKS
             <= _horizontal_distance(row["robot_position"], row["target_position"])
             <= FOLLOW_RESUME_DISTANCE_BLOCKS),
            None,
        )
        return {
            "wait_sample_count": len(wait_samples),
            "wait_all_following": bool(wait_samples) and all(
                row["follow_state"] == "following" for row in wait_samples),
            "wait_task_not_ended": bool(wait_samples) and all(
                row["follow_state"] != "ended" for row in wait_samples),
            "wait_stationary_ticks": stationary_ticks,
            "wait_stationary_ratio": round(stationary_ratio, 6),
            "wait_stationary_ge_90pct": stationary_ratio >= .9,
            "wait_reach_statuses": sorted({row["reach_status"] for row in wait_samples}),
            "wait_reach_waiting_or_stopped": bool(wait_samples) and all(
                row["reach_status"] in waiting_values
                or row["robot_speed_blocks_per_tick"] <= .02
                or row["goal_satisfied"]
                for row in wait_samples),
            "wait_saw_waiting_or_stopped": any(
                row["reach_status"] in waiting_values
                or (row["robot_speed_blocks_per_tick"] <= .02 and row["navigation_goal_active"])
                for row in wait_samples),
            "post_ground_ticks": len(post_ground),
            "entered_standoff_after_ground_ticks": entered_tick,
            "resumed_within_200_ticks": entered_tick is not None and entered_tick <= 200,
            "final_distance_blocks": final_distance,
            "final_within_standoff_band": (
                FOLLOW_RETREAT_DISTANCE_BLOCKS <= final_distance <= FOLLOW_RESUME_DISTANCE_BLOCKS
            ),
            "damage_free": all(row["damage_taken"] == 0. for row in samples),
        }
    if scenario.path not in EVENT_PATHS:
        return {}
    settled = [row for row in samples if SETTLE_TICKS - 20 < row["target_movement_tick"] <= SETTLE_TICKS]
    event = [row for row in samples if row["phase"] == "event"]
    anchor = settled[-1]["robot_position"]
    initial_revision = settled[-1]["revision"]
    checks = {
        "settled_before_event": len(settled) == 20 and all(
            row["robot_speed_blocks_per_second"] <= .02
            and (row["goal_satisfied"] or scenario.path == "unstandable_wait_recover")
            for row in settled),
        "event_ticks": len(event),
        "event_revisions": event[-1]["revision"] - initial_revision,
        "event_robot_displacement_max_blocks": max(_horizontal_distance(row["robot_position"], anchor) for row in event),
    }
    distances = [_horizontal_distance(row["robot_position"], row["target_position"]) for row in event]
    if scenario.path == "approach_robot":
        entered = next((row for row, distance in zip(event, distances) if distance <= 1.5), None)
        retreat = None
        if entered is not None:
            previous = next(row["robot_position"] for row in samples if row["target_movement_tick"] == entered["target_movement_tick"] - 1)
            for row in event:
                if row["target_movement_tick"] < entered["target_movement_tick"]:
                    continue
                position, target = row["robot_position"], row["target_position"]
                away = sum((position[index] - previous[index]) * (position[index] - target[index]) for index in (0, 2))
                if away > 1e-6:
                    retreat = row["target_movement_tick"] - entered["target_movement_tick"]
                    break
                previous = position
        checks.update(player_entered_retreat_distance=entered is not None,
                      target_stopped_one_block_from_initial_robot=abs(_horizontal_distance(event[-1]["target_position"], anchor) - 1.0) < 1e-6,
                      retreat_started_after_ticks=retreat,
                      retreat_within_10_ticks=retreat is not None and retreat <= 10,
                      final_distance_at_least_2_blocks=final_distance >= 2.0)
    elif scenario.path == "wobble_near":
        checks.update(player_stayed_in_2_to_3_band=all(2.0 <= distance <= 3.0 for distance in distances),
                      wobble_span_blocks=max(distances) - min(distances),
                      no_event_revisions=checks["event_revisions"] == 0,
                      robot_displacement_within_point_1=checks["event_robot_displacement_max_blocks"] <= .1)
    elif scenario.path == "jump_in_place":
        airborne = [row for row in event if not row["target_is_on_ground"]]
        jumps = sum(not row["target_is_on_ground"] and (index == 0 or event[index - 1]["target_is_on_ground"])
                    for index, row in enumerate(event))
        checks.update(player_airborne_ticks=len(airborne), player_jumped_five_times=jumps == 5,
                      no_event_revisions=checks["event_revisions"] == 0,
                      following_through_jumps=all(row["follow_state"] == "following" for row in event),
                      no_navigation_failure=all(row["navigation_state"] not in {"failed", "blocked"} for row in event))
    elif scenario.path in {"slow_walk_away", "slow_uniform_0_8"}:
        speed = scenario.speed_blocks_per_second
        checks.update(player_walked_20_seconds=len(event) == 400,
                      player_speed_blocks_per_second=speed,
                      player_speed_matches_script=all(abs(row["target_speed_blocks_per_second"] - speed) < 1e-6 for row in event))
        if scenario.path == "slow_walk_away":
            checks["player_speed_is_1_point_5"] = checks["player_speed_matches_script"]
    elif scenario.path == "wobble_then_leave":
        wobble = [row for row in event if row["target_movement_tick"] <= SETTLE_TICKS + 100]
        leave = [row for row in event if row["target_movement_tick"] > SETTLE_TICKS + 100]
        initial_position = wobble[-1]["robot_position"]
        started = next((row for row in leave
                        if _horizontal_distance(row["robot_position"], initial_position) > .005
                        and row["has_movement_input"]), None)
        response = None if started is None else started["target_movement_tick"] - (SETTLE_TICKS + 100)
        checks.update(wobble_ticks=len(wobble), leave_ticks=len(leave),
                      wobble_span_blocks=max(distances[:len(wobble)]) - min(distances[:len(wobble)]),
                      wobble_revisions=wobble[-1]["revision"] - initial_revision,
                      wobble_robot_displacement_max_blocks=max(_horizontal_distance(row["robot_position"], anchor) for row in wobble),
                      leave_speed_is_2=all(abs(row["target_speed_blocks_per_second"] - 2.) < 1e-6 for row in leave),
                      chase_started_after_ticks=response,
                      chase_started_within_10_ticks=response is not None and response <= 10)
    elif scenario.path == "unstandable_wait_recover":
        # D170: StandPolicy selects a standable ring/side candidate around the
        # pit instead of waiting with no navigation goal.
        final = samples[-21:-1]
        final_distances = [_horizontal_distance(row["robot_position"], row["target_position"])
                           for row in final]
        checks.update(
            initial_surface_statuses=initial_surface_statuses,
            initial_both_regions_unavailable=initial_surface_statuses is not None
                and all(status == "unavailable" for status in initial_surface_statuses.values()),
            initial_follow_status=start_status,
            standoff_sources_used=sorted({row["standoff_source"] for row in samples
                                          if row["standoff_source"] is not None}),
            reached_standable_position=any(row["goal_satisfied"] for row in samples),
            damage_free=all(row["damage_taken"] == 0. for row in samples),
            follow_active_until_cancel=all(row["follow_state"] == "following" for row in samples[:-1]),
            recovered_and_settled=bool(final) and all(row["goal_satisfied"]
                and row["robot_speed_blocks_per_second"] <= .02 for row in final),
            recovery_settled_sample_count=len(final),
            recovery_settled_distance_p50=_nearest_rank(final_distances, .5),
            recovery_settled_distance_p95=_nearest_rank(final_distances, .95),
            final_distance_blocks=final_distance,
        )
    elif scenario.path in {"doorway_turn", "walk_back", "zigzag"}:
        checks.update(
            player_speed_is_2=all(abs(row["target_speed_blocks_per_second"] - 2.) < 1e-6
                                  for row in event),
            final_hold_ticks=sum(row["phase"] == "final_hold" for row in samples),
            final_robot_position=samples[-1]["robot_position"],
            final_target_position=samples[-1]["target_position"],
        )
    elif scenario.path == "circle_120s":
        checks.update(event_duration_seconds=len(event) * TICK_SECONDS,
                      ran_at_least_120_seconds=len(event) * TICK_SECONDS >= 120,
                      target_stayed_on_radius_6=all(abs(math.hypot(row["target_position"][0] - .5,
                          row["target_position"][2] - 10.5) - 6.0) < 1e-8 for row in event),
                      player_pause_ticks=sum(row["target_speed_blocks_per_second"] < .001 for row in event),
                      recovery_budget_exhausted=any((row["recovery_limit_status"] or "").endswith("_exhausted") for row in event))
    else:
        moving_axes = set()
        for before, after in zip(event, event[1:]):
            delta = tuple(after["target_position"][index] - before["target_position"][index] for index in (0, 2))
            if max(map(abs, delta)) > 1e-6:
                moving_axes.add(0 if abs(delta[0]) > abs(delta[1]) else 2)
        checks.update(event_duration_seconds=len(event) * TICK_SECONDS,
                      ran_at_least_120_seconds=len(event) * TICK_SECONDS >= 120,
                      straight_legs_and_turns=len(moving_axes) == 2,
                      player_pause_ticks=sum(row["target_speed_blocks_per_second"] < .001 for row in event),
                      recovery_starts=event[-1]["recovery_total_starts"],
                      recovery_budget_exhausted=any((row["recovery_limit_status"] or "").endswith("_exhausted") for row in event))
    return checks


def run_manifest(names: Iterable[str] | None = None, *, risk_tiered_tracking="off",
                 standoff_source=FOLLOW_STANDOFF_SOURCE) -> dict:
    selected = tuple(SCENARIO_BY_NAME[name] for name in names) if names else SCENARIOS
    results = [run_scenario(scenario, risk_tiered_tracking=risk_tiered_tracking,
                            standoff_source=standoff_source) for scenario in selected]
    failures = [result["scenario"] for result in results if not result["passed"]]
    return {
        "schema_version": SCHEMA_VERSION,
        "risk_tiered_tracking": risk_tiered_tracking,
        "thresholds": {
            "stable_mean_lag_blocks_max": MAX_STABLE_MEAN_LAG_BLOCKS,
            "stable_p95_lag_blocks_max": MAX_STABLE_P95_LAG_BLOCKS,
            "planning_submissions_per_revision_max":
                MAX_PLANNING_SUBMISSIONS_PER_REVISION,
            "revision_response_p95_ticks_max":
                MAX_REVISION_RESPONSE_P95_TICKS,
            "safety_violations_max": SAFETY_VIOLATION_LIMIT,
            "stand_distance_blocks": FOLLOW_STAND_DISTANCE_BLOCKS,
            "arrival_half_extent_blocks": FOLLOW_ARRIVAL_HALF_EXTENT_BLOCKS,
            "resume_distance_blocks": FOLLOW_RESUME_DISTANCE_BLOCKS,
            "retreat_distance_blocks": FOLLOW_RETREAT_DISTANCE_BLOCKS,
            "target_still_displacement_blocks": FOLLOW_TARGET_STILL_DISPLACEMENT_BLOCKS,
            "fallback_arrival_half_extent_blocks": FOLLOW_FALLBACK_ARRIVAL_HALF_EXTENT_BLOCKS,
        },
        "scenario_order": [scenario.name for scenario in selected],
        "results": results,
        "failed_scenarios": failures,
        "f1_c_complete": not failures,
    }


def main(argv=None):
    import argparse
    import json
    from scripts.risk_tiered_tracking import add_risk_tiered_tracking_argument
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scenario", action="append", choices=tuple(SCENARIO_BY_NAME))
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--standoff-source", choices=("line", "trail"), default=FOLLOW_STANDOFF_SOURCE)
    add_risk_tiered_tracking_argument(parser)
    args = parser.parse_args(argv)
    report = run_manifest(args.scenario, risk_tiered_tracking=args.risk_tiered_tracking,
                          standoff_source=args.standoff_source)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, ensure_ascii=False, indent=2)+"\n", encoding="utf-8", newline="\n")
    return int(bool(report["failed_scenarios"]))


# ---------------------------------------------------------------------------
# D172 terrain-change follow scenarios
# ---------------------------------------------------------------------------


@dataclass(frozen=True, slots=True)
class TerrainFollowScenario:
    name: str
    terrain_change: str
    min_blocks_needed: int
    max_ticks: int = 420
    cobble: int = 64
    has_pickaxe: bool = False


TERRAIN_SCENARIOS: tuple[TerrainFollowScenario, ...] = (
    TerrainFollowScenario("terrain_gap_bridge", "place", min_blocks_needed=1),
    TerrainFollowScenario("terrain_platform_pillar", "place", min_blocks_needed=2),
    TerrainFollowScenario("terrain_sealed_door_dig", "place_dig", min_blocks_needed=2, has_pickaxe=True),
    TerrainFollowScenario("terrain_sealed_door_nodig", "place", min_blocks_needed=0, max_ticks=220, has_pickaxe=True),
    TerrainFollowScenario("terrain_turnaround", "place", min_blocks_needed=2, max_ticks=480),
    TerrainFollowScenario("terrain_short_materials", "place", min_blocks_needed=4, max_ticks=540, cobble=2),
    TerrainFollowScenario("terrain_off", "off", min_blocks_needed=0, max_ticks=220),
)
TERRAIN_SCENARIO_BY_NAME: dict[str, TerrainFollowScenario] = {
    s.name: s for s in TERRAIN_SCENARIOS
}


def _terrain_follow_scene(name: str):
    from tests.sim.backend import Scene

    if name in {"terrain_gap_bridge", "terrain_turnaround", "terrain_short_materials", "terrain_off"}:
        # Sealed corridor (x in [-2, 2], z in [-5, 12], floor y=63, roof y=66..70)
        # split by a 4-block wide, 5-block deep trench at z=2..5 (pit bottom y=58).
        # For terrain_short_materials and terrain_turnaround, a 2-block-high
        # ceiling (y=66) prevents jumping across the trench so the robot must
        # bridge block-by-block across all 4 cells.
        roof_y = 66 if name in {"terrain_short_materials", "terrain_turnaround"} else 70
        z_lo = -5 if name == "terrain_turnaround" else -2
        z_hi = 12
        solids = {}
        for x in range(-2, 3):
            for z in range(z_lo, z_hi + 1):
                solids[(x, 58, z)] = "minecraft:stone"
                solids[(x, roof_y, z)] = "minecraft:stone"
                if not (2 <= z <= 5):
                    solids[(x, 63, z)] = "minecraft:stone"
                if x in (-2, 2) or z in (z_lo, z_hi):
                    for y in range(59, roof_y):
                        solids[(x, y, z)] = "minecraft:stone"
        return Scene(solids, ((-2, 2), (58, roof_y), (z_lo, z_hi)))
    if name == "terrain_platform_pillar":
        # Sealed room (x in [-3, 3], z in [-2, 10], floor y=63, roof y=72) with
        # a 3-block-high wide platform (z=4..9, y=64..66, standing y=67).
        solids = {}
        for x in range(-3, 4):
            for z in range(-2, 11):
                solids[(x, 63, z)] = "minecraft:stone"
                solids[(x, 72, z)] = "minecraft:stone"
                if x in (-3, 3) or z in (-2, 10):
                    for y in range(64, 72):
                        solids[(x, y, z)] = "minecraft:stone"
                elif 4 <= z <= 9:
                    for y in range(64, 67):
                        solids[(x, y, z)] = "minecraft:stone"
        return Scene(solids, ((-3, 3), (63, 72), (-2, 10)))
    if name in {"terrain_sealed_door_dig", "terrain_sealed_door_nodig"}:
        # Sealed house (x in [-2, 2], z in [-2, 9], floor y=63, roof y=68) split
        # by a 1-block-thick stone wall at z=3 (y=64..67), no detour or climb.
        solids = {}
        for x in range(-2, 3):
            for z in range(-2, 10):
                solids[(x, 63, z)] = "minecraft:stone"
                solids[(x, 68, z)] = "minecraft:stone"
                if x in (-2, 2) or z in (-2, 9) or z == 3:
                    for y in range(64, 68):
                        solids[(x, y, z)] = "minecraft:stone"
        return Scene(solids, ((-2, 2), (63, 68), (-2, 9)))
    raise ValueError(f"unknown terrain follow scenario: {name}")


class _TerrainFollowBackend:
    """Factory returning a PlacementCalculatorBackend extended with mining and leader observation."""


def _make_terrain_follow_backend(
    clock, scene, start, *, scenario: TerrainFollowScenario,
    hotbar: dict[int, tuple[str, int]], selected_hotbar_slot: int = 0,
):
    from mc2p.contracts.action_v1 import LookV1, MineBlockV1
    from mc2p.contracts.observation_v2 import ItemStackV2
    from mc2p.motion_nav.block_mining_traits import estimate_break_ticks
    from tests.sim.backend import Scene
    from tests.sim.placement_backend import PlacementCalculatorBackend

    class TerrainFollowBackendImpl(PlacementCalculatorBackend):
        def __init__(self):
            super().__init__(
                clock, scene, start, yaw_degrees=0.0,
                episode=f"d172-{scenario.name}",
                hotbar=hotbar, selected_hotbar_slot=selected_hotbar_slot,
            )
            if scenario.has_pickaxe and self.hotbar is not None and not self.hotbar[0].empty:
                self.hotbar[0] = replace(self.hotbar[0], damageable=True, max_damage=250)
            self.scenario = scenario
            self.requested_track_id: str | None = None
            self.mined: list[tuple[int, int, int]] = []
            self.mining_target: tuple[int, int, int] | None = None
            self.mining_ticks = 0
            self.leader_position: tuple[float, float, float] = (
                (0.5, 67.0, 6.5) if scenario.name == "terrain_platform_pillar"
                else (0.5, 64.0, 6.5) if scenario.name in {"terrain_sealed_door_dig", "terrain_sealed_door_nodig"}
                else (0.5, 64.0, 9.5)
            )
            self.leader_on_ground = True
            self.turnaround_applied = False

        def cobble_count(self) -> int:
            if self.hotbar is None:
                return 0
            return sum(
                s.count for s in self.hotbar
                if not s.empty and s.item_id == "minecraft:cobblestone"
            )

        def add_cobble(self, extra: int) -> None:
            assert self.hotbar is not None
            for i, stack in enumerate(self.hotbar):
                if not stack.empty and stack.item_id == "minecraft:cobblestone":
                    self.hotbar[i] = replace(stack, count=stack.count + extra)
                    return
            for i, stack in enumerate(self.hotbar):
                if stack.empty:
                    self.hotbar[i] = ItemStackV2(False, "minecraft:cobblestone", extra, 0, 0, False, None)
                    return
            raise RuntimeError("no free hotbar slot to add cobblestone")

        def step(self, action, deadline, **kwargs):
            request = kwargs.get("observation_request")
            self.requested_track_id = None if request is None else request.entity_track_id
            operation = action.operation
            receipt = None
            if type(operation) is MineBlockV1:
                cell = (operation.block_x, operation.block_y, operation.block_z)
                target = self._target()
                if target is None or target[1:3] != (cell, operation.face) or cell not in self.scene.solids:
                    receipt = ("operation_rejected", "wrong_target")
                    self.mining_target = None
                else:
                    if self.mining_target != cell:
                        self.mining_target, self.mining_ticks = cell, 0
                    self.mining_ticks += 1
                    block = self.scene.solids[cell]
                    held = self._current_hotbar()[self.selected_hotbar_slot]
                    duration = estimate_break_ticks(block, held.item_id)
                    if duration is not None and self.mining_ticks >= duration:
                        solids = dict(self.scene.solids)
                        del solids[cell]
                        self.scene = Scene(solids, self.scene.volume)
                        self._build_truth()
                        self.mined.append(cell)
                        if held.damageable and self.hotbar is not None:
                            self.hotbar[self.selected_hotbar_slot] = replace(held, damage=held.damage + 1)
                        receipt = ("operation_rejected", "target_unavailable")
                    else:
                        receipt = ("pending_confirmation", "mining_in_progress")
            else:
                self.mining_target = None
            placements_before = len(self.placements)
            result = super().step(action, deadline, **kwargs)
            if (self.scenario.name == "terrain_turnaround"
                    and not self.turnaround_applied
                    and len(self.placements) >= 2
                    and len(self.placements) > placements_before):
                self.leader_position = (0.5, 64.0, -2.5)
                self.turnaround_applied = True
                result = replace(result, observation=self.observation(
                    request_sequence_id=action.request_sequence_id,
                    air_positions=() if request is None else request.air_positions,
                ))
            if receipt is not None:
                result = replace(result, receipt=replace(
                    result.receipt, status=receipt[0], reason=receipt[1],
                ))
            return result

        def observation(self, **kwargs):
            snapshot = super().observation(**kwargs)
            perception = snapshot.perception.value
            own = snapshot.self_state.value
            assert perception is not None and own is not None
            own_pos = (own.position.x, own.position.y, own.position.z)
            rel = Vec3V0(*(self.leader_position[i] - own_pos[i] for i in range(3)))
            rel_vel = Vec3V0(*(-v for v in self.state.velocity_blocks_per_tick))
            template = perception.visible_entities[0]
            visible = (replace(
                template,
                track_id=TARGET_TRACK_ID,
                entity_type="minecraft:player",
                display_name="D172 Leader",
                relative_position=rel,
                relative_velocity=rel_vel,
                bounding_box_size=Vec3V0(.6, 1.8, .6),
            ),)
            snapshot = replace(
                snapshot,
                perception=replace(
                    snapshot.perception,
                    value=replace(perception, visible_entities=visible),
                ),
            )
            if self.requested_track_id == TARGET_TRACK_ID:
                tracked = TrackedEntityStateV3(
                    TARGET_TRACK_ID, "minecraft:player", rel, rel_vel,
                    0.0, 0.0, Vec3V0(.6, 1.8, .6), "standing",
                    self.leader_on_ground, True, False, 20.0, 20.0,
                )
                snapshot = replace(
                    snapshot,
                    tracked_entity=ObservationGroupV2.valid(
                        snapshot.world_time_ticks.value,
                        "client_registered_entity",
                        tracked,
                    ),
                )
            return snapshot

    return TerrainFollowBackendImpl()


def _terrain_motion_quality(samples: list[dict]) -> dict:
    """Compute stop_go, reversals, stall_frames, static_extreme_pitch per entity_follow_metrics.py."""
    stall = stop_go = reversals = extreme_pitch = 0
    stopped_run = 0
    was_moving = False
    headings: list[float | None] = []
    for index, row in enumerate(samples):
        vel = row["vel"]
        speed = math.hypot(vel[0], vel[2])
        robot = row["robot"]
        leader = row["leader"]
        far = (math.hypot(robot[0] - leader[0], robot[2] - leader[2]) > 3.5
               or abs(robot[1] - leader[1]) > 1.0)
        moving, stopped = speed >= 0.05, speed < 0.01
        if stopped and row["ground"] and far:
            stall += 1
        if stopped and row["ground"] and abs(row["pitch"]) > 40.0:
            extreme_pitch += 1
        if stopped:
            stopped_run += 1
            if stopped_run == 2 and was_moving and far:
                stop_go += 1
        else:
            stopped_run = 0
        if moving:
            was_moving = True
        elif stopped and stopped_run >= 2:
            was_moving = False
        heading = math.atan2(vel[2], vel[0]) if moving else None
        headings.append(heading)
        if heading is not None and index >= 5 and headings[index - 5] is not None:
            delta = abs((heading - headings[index - 5] + math.pi) % (2 * math.pi) - math.pi)
            if delta > math.radians(135):
                reversals += 1
    return {
        "stop_go": stop_go,
        "reversals": reversals,
        "stall_frames": stall,
        "static_extreme_pitch_frames": extreme_pitch,
    }


def run_terrain_scenario(scenario: TerrainFollowScenario | str) -> dict:
    if isinstance(scenario, str):
        scenario = TERRAIN_SCENARIO_BY_NAME[scenario]
    clock = [100_000_000]
    scene = _terrain_follow_scene(scenario.name)
    hotbar: dict[int, tuple[str, int]] = {}
    if scenario.has_pickaxe:
        hotbar[0] = ("minecraft:iron_pickaxe", 1)
        if scenario.cobble > 0:
            hotbar[1] = ("minecraft:cobblestone", scenario.cobble)
    elif scenario.cobble > 0:
        hotbar[0] = ("minecraft:cobblestone", scenario.cobble)
    backend = _make_terrain_follow_backend(
        clock, scene, (0.5, 64.0, 0.5), scenario=scenario,
        hotbar=hotbar, selected_hotbar_slot=0,
    )
    runtime = PlayerRuntimeV1(backend, _RecordingTrace(), lambda: clock[0])
    profiles = NavigationSessionProfiles.load(CONFIG)
    session = None
    try:
        reset = runtime.reset(ResetRequestV0(
            f"d172-reset-{scenario.name}", backend.episode, "test", 1, 20_000_000_000,
        ))
        if not reset.succeeded:
            raise RuntimeError(f"terrain follow reset failed: {reset.failure}")
        seed_memory(runtime, backend.scene)
        bootstrap_deadline = clock[0] + 500_000_000
        runtime.control_frame(
            _task(bootstrap_deadline), BehaviorProfileV0(), bootstrap_deadline,
            proposals=(ControlFrameProposalV1(
                observation_request=ObservationRequestV3(
                    "navigation_v1", entity_track_id=TARGET_TRACK_ID,
                ),
            ),),
        )
        session = NavigationSession(
            f"d172/{scenario.name}",
            profiles,
            planner_worker=InlinePlannerWorker(),
            motion_worker=InlineMotionWorker(),
            planning_margin_cells=6,
            clock_ns=lambda: clock[0],
        )
        nav = RuntimeNavigationDriver(
            runtime, session, clock_ns=lambda: clock[0],
            observation_request=ObservationRequestV3(
                "navigation_v1", entity_track_id=TARGET_TRACK_ID,
            ),
        )
        selection = select_interaction(
            InteractionRequest(
                task=InteractionTask.FOLLOW,
                target_track_id=TARGET_TRACK_ID,
                target_entity_type="minecraft:player",
                task_id=f"d172-task/{scenario.name}",
                goal_id=f"d172-goal/{scenario.name}",
                overrides={"terrain_change": scenario.terrain_change},
            ),
            InteractionDependencies(
                navigation=nav,
                profiles=profiles,
                search_worker=DeterministicExplorationSearchWorker(),
            ),
        )
        if isinstance(selection, CapabilityUnavailable):
            raise RuntimeError(f"terrain follow selection unavailable: {selection.reason}")
        follow = selection.skill
        follow.start(clock[0])

        initial_cobble = backend.cobble_count()
        added_cobble = 0
        turnaround_tick: int | None = None
        turnaround_old_key = None
        turnaround_dispatches_before = 0
        wait_ticks_before_resupply = 0
        resupplied = False
        resupply_tick: int | None = None
        placements_before_resupply: int | None = None
        min_y = backend.state.position[1]
        catch_up_ticks: int | None = None
        band_streak = 0
        samples: list[dict] = []
        yaw_errors_waiting: list[float] = []

        for tick in range(1, scenario.max_ticks + 1):
            clock[0] += 50_000_000
            if (scenario.name == "terrain_turnaround"
                    and turnaround_tick is None
                    and backend.turnaround_applied):
                turnaround_tick = tick
                turnaround_old_key = None if follow.reach.destination is None else follow.reach.destination.key
                turnaround_dispatches_before = len(follow.reach.terrain_dispatches)
                band_streak = 0
                catch_up_ticks = None

            if (scenario.name == "terrain_short_materials"
                    and not resupplied
                    and follow.reach.status in WAITING_STATUSES):
                wait_ticks_before_resupply += 1
                if wait_ticks_before_resupply >= 20:
                    placements_before_resupply = len(backend.placements)
                    backend.add_cobble(4)
                    added_cobble += 4
                    resupplied = True
                    resupply_tick = tick

            follow.update(clock[0])
            follow.tick(BehaviorProfileV0(), clock[0] + 500_000_000)
            session = follow.navigation.session
            pos = backend.state.position
            min_y = min(min_y, pos[1])
            leader = backend.leader_position
            hdist = math.hypot(pos[0] - leader[0], pos[2] - leader[2])
            dy = abs(pos[1] - leader[1])
            speed = math.hypot(backend.state.velocity_blocks_per_tick[0],
                               backend.state.velocity_blocks_per_tick[2])
            yaw_deg = math.degrees(backend.state.yaw_radians)
            pitch_deg = math.degrees(backend.state.pitch_radians)
            samples.append({
                "tick": tick,
                "robot": pos,
                "vel": backend.state.velocity_blocks_per_tick,
                "ground": backend.state.on_ground,
                "pitch": pitch_deg,
                "yaw": yaw_deg,
                "leader": leader,
                "hdist": hdist,
                "dy": dy,
                "reach_status": follow.reach.status.value,
                "follow_state": follow.state.value,
            })
            if follow.reach.status in WAITING_STATUSES:
                dx_l, dz_l = leader[0] - pos[0], leader[2] - pos[2]
                desired_yaw = math.degrees(math.atan2(-dx_l, dz_l))
                err = abs((desired_yaw - yaw_deg + 180.0) % 360.0 - 180.0)
                yaw_errors_waiting.append(err)

            in_band = (FOLLOW_RETREAT_DISTANCE_BLOCKS <= hdist <= FOLLOW_RESUME_DISTANCE_BLOCKS
                       and dy <= 0.15 and backend.state.on_ground and speed <= 0.05)
            if in_band:
                band_streak += 1
                if catch_up_ticks is None and band_streak >= 3:
                    if scenario.name != "terrain_turnaround" or turnaround_tick is not None:
                        if scenario.name != "terrain_short_materials" or resupplied:
                            catch_up_ticks = tick
            else:
                band_streak = 0

            if catch_up_ticks is not None and tick >= catch_up_ticks + 15:
                break

        # Clean cancellation and release check.
        follow_state_before_cancel = follow.state.value
        reach_status_before_cancel = follow.reach.status.value
        follow.cancel()
        for _ in range(15):
            if follow.state is KnownWorldFollowState.ENDED:
                break
            clock[0] += 50_000_000
            follow.tick(BehaviorProfileV0(), clock[0] + 500_000_000)
            follow.update(clock[0])
        session = follow.navigation.session

        final_pos = backend.state.position
        final_leader = backend.leader_position
        final_hdist = math.hypot(final_pos[0] - final_leader[0], final_pos[2] - final_leader[2])
        final_dy = abs(final_pos[1] - final_leader[1])

        confirmed_p = follow.reach.confirmed_placements
        confirmed_m = follow.reach.confirmed_minings
        policy = follow.reach.terrain_change_policy
        init_p_budget = 0 if policy is None else policy.initial_placement_budget()
        init_m_budget = 0 if policy is None else policy.initial_mining_budget()
        ledger = session.terrain_ledger
        ledger_p_spent = init_p_budget - ledger.placement_remaining if init_p_budget > 0 else 0
        ledger_m_spent = init_m_budget - ledger.mining_remaining if init_m_budget > 0 else 0
        inv_p_delta = initial_cobble + added_cobble - backend.cobble_count()

        extra_old_dispatches = 0
        if turnaround_tick is not None:
            for item in follow.reach.terrain_dispatches[turnaround_dispatches_before:]:
                if item["destination_key"] == turnaround_old_key:
                    extra_old_dispatches += 1

        fell = min_y < 63.5
        ledger_ok = (
            confirmed_p == ledger_p_spent == inv_p_delta == len(backend.placements)
            and confirmed_m == ledger_m_spent == len(backend.mined)
        )
        released_ok = (
            follow.state is KnownWorldFollowState.ENDED
            and runtime.ordered_source_stats["active_sources"] == 0
        )
        in_stand_band = (
            FOLLOW_RETREAT_DISTANCE_BLOCKS <= final_hdist <= FOLLOW_RESUME_DISTANCE_BLOCKS
            and final_dy <= 0.15
        )
        motion_quality = _terrain_motion_quality(samples)

        checks: dict[str, bool] = {
            "damage_free": backend.damage_taken == 0.0,
            "no_fall": not fell,
            "ledger_reconciled": ledger_ok,
            "sources_released": released_ok,
            "zero_extra_old_dispatches": extra_old_dispatches == 0,
        }
        if scenario.name == "terrain_gap_bridge":
            checks["reached_stand_band"] = in_stand_band
            checks["placements_le_6"] = 1 <= len(backend.placements) <= 6
        elif scenario.name == "terrain_platform_pillar":
            checks["reached_platform_stand_band"] = in_stand_band and final_pos[1] >= 66.9
            checks["placements_le_4"] = 1 <= len(backend.placements) <= 4
        elif scenario.name == "terrain_sealed_door_dig":
            checks["reached_inside_stand_band"] = in_stand_band and final_pos[2] > 3.5
            checks["minings_le_2"] = 1 <= len(backend.mined) <= 2
        elif scenario.name == "terrain_sealed_door_nodig":
            tail = samples[len(samples) // 2:]
            stationary_ratio = (
                sum(math.hypot(r["vel"][0], r["vel"][2]) <= 0.02 for r in tail) / len(tail)
                if tail else 0.0
            )
            mean_wait_yaw_err = (
                sum(yaw_errors_waiting) / len(yaw_errors_waiting) if yaw_errors_waiting else 999.0
            )
            checks["zero_minings"] = len(backend.mined) == 0
            checks["zero_placements"] = len(backend.placements) == 0
            checks["not_repeatedly_bumping"] = stationary_ratio >= 0.85 and final_pos[2] < 3.0
            checks["waiting_and_looking_at_leader"] = (
                reach_status_before_cancel in {s.value for s in WAITING_STATUSES}
                and mean_wait_yaw_err <= 25.0
            )
            checks["task_not_ended"] = follow_state_before_cancel == KnownWorldFollowState.FOLLOWING.value
        elif scenario.name == "terrain_turnaround":
            checks["turnaround_triggered"] = turnaround_tick is not None
            checks["returned_to_leader_band"] = in_stand_band and final_pos[2] < 1.5
        elif scenario.name == "terrain_short_materials":
            checks["waited_with_le_2_blocks"] = (
                resupplied and placements_before_resupply is not None
                and placements_before_resupply <= 2
            )
            checks["crossed_after_resupply"] = in_stand_band and final_pos[2] > 5.5
        elif scenario.name == "terrain_off":
            checks["zero_placements"] = len(backend.placements) == 0
            checks["zero_minings"] = len(backend.mined) == 0
            checks["waiting_and_not_ended"] = (
                reach_status_before_cancel in {s.value for s in WAITING_STATUSES}
                and follow_state_before_cancel == KnownWorldFollowState.FOLLOWING.value
            )

        return {
            "scenario": scenario.name,
            "terrain_change": scenario.terrain_change,
            "passed": all(checks.values()),
            "checks": checks,
            "failed_checks": [k for k, v in checks.items() if not v],
            "ticks": len(samples),
            "catch_up_ticks": catch_up_ticks,
            "placements": len(backend.placements),
            "minings": len(backend.mined),
            "min_blocks_needed": scenario.min_blocks_needed,
            "extra_dispatches_for_old_destination": extra_old_dispatches,
            "ledger_check": {
                "confirmed_placements": confirmed_p,
                "ledger_placement_spent": ledger_p_spent,
                "inventory_placement_delta": inv_p_delta,
                "backend_placements": len(backend.placements),
                "confirmed_minings": confirmed_m,
                "ledger_mining_spent": ledger_m_spent,
                "backend_minings": len(backend.mined),
            },
            "damage_taken": backend.damage_taken,
            "fell": fell,
            "min_y": round(min_y, 3),
            "final_robot_position": tuple(round(v, 3) for v in final_pos),
            "final_leader_position": final_leader,
            "final_hdist": round(final_hdist, 3),
            "turnaround_tick": turnaround_tick,
            "resupply_tick": resupply_tick,
            "placements_before_resupply": placements_before_resupply,
            "motion_quality": motion_quality,
        }
    finally:
        if session is not None:
            session.close()
        runtime.close()


def run_terrain_manifest(names: Iterable[str] | None = None) -> dict:
    selected = tuple(TERRAIN_SCENARIO_BY_NAME[n] for n in names) if names else TERRAIN_SCENARIOS
    results = [run_terrain_scenario(s) for s in selected]
    failed = [r["scenario"] for r in results if not r["passed"]]
    return {
        "results": results,
        "failed_scenarios": failed,
        "all_passed": not failed,
    }


if __name__ == "__main__":
    raise SystemExit(main())
