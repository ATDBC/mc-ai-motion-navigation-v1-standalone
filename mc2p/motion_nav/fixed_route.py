"""B03 fixed-route walking over the shared world and ground-motion contracts."""
from __future__ import annotations

from dataclasses import dataclass, replace
from enum import StrEnum
import math
import time
from typing import TYPE_CHECKING, Iterator, NamedTuple

if TYPE_CHECKING:
    from mc2p.motion_nav.ground_traversal import GroundTraversalPlan

from mc2p.contracts.action_v1 import LookV1, MovementV1
from mc2p.contracts.common import ContractViolation, require_identifier
from mc2p.motion_nav.block_motion_traits import BlockMotionCatalog, MotionEffect, default_block_motion_catalog
from mc2p.motion_nav.route_docking import (
    RelaxedEntryProbe, corner_brake_replaceable, corner_brake_replacements,
    strict_entry_within_release,
)
from mc2p.motion_nav.geometry import (
    QueryStatus, SupportResult, _rectangle_union_area, occupied_cells_for_sweep, query_support, sweep,
)
from mc2p.motion_nav.ground_motion import (
    GroundControl, GroundMotionProfile, PlanarBodyState, predict_ground,
    _step as _step_ground, control_world_direction, world_direction_control,
)
from mc2p.motion_nav.ground_modes import (
    GroundModeProfile, ModeReadiness, evaluate_ground_mode, item_use_allows_sprint,
    movement_for_ground_mode,
    observed_ground_mode,
)
from mc2p.motion_nav.ground_route_execution import (
    GroundCompletionRegion, GroundRouteExecutionContract,
)
from mc2p.motion_nav.goal_motion import (
    GoalMotion, GoalMotionRefreshStatus, GoalMotionSprintState, TRACKING_FORWARD_ONLY_SPEED,
)
from mc2p.motion_nav.motion_risk import landing_damage_points
from mc2p.motion_nav.movement_transition import MovementMode, GoalState
from mc2p.motion_nav.online_motion import (
    InputApplicationLedger, InputApplicationStatus, ProjectionStatus, StateAnchor,
    input_application_has_finished, project_movement_command,
)
from mc2p.motion_nav.physics_1_21 import _vanilla_yaw_sin_cos, scale_item_use_axes, step as physics_step
from mc2p.motion_nav.physics_adapter import PhysicsWorldView, build_physics_state
from mc2p.motion_nav.physics_types import (
    CalculationStatus, JAVA_1_21_RULESET, PhysicsState, StateBuildStatus,
)
from mc2p.motion_nav.runtime_adapter import NavigationFrame
from mc2p.motion_nav.safety import (
    VerifiedGroundRouteCandidate, ground_route_state_matches, verified_ground_route_candidate,
    evaluate_ground_rollout, GroundMaterialProof, RecoveryPhysicsContext,
    ground_material_maybe_needed, subblock_walk_state_matches, verify_ground_material_window,
    verified_subblock_walk_candidate,
)
from mc2p.motion_nav.segment_entry import (
    MotionContinuationRequirement, SegmentEntryWindow, body_fits_segment_entry,
)
from mc2p.motion_nav.thin_snow import (
    ThinSnowFoundation, thin_snow_foundation, thin_snow_foundations_along, thin_snow_ground_view,
)
from mc2p.motion_nav.world_model import Aabb, BlockPos, CellFact, CellKnowledge, WorldQueryCache, WorldView


_EPSILON = 1.0e-9
FLAT_KNOCKBACK_MAX_TICKS = 12
_FLAT_KNOCKBACK_FORBIDDEN_EFFECTS = frozenset({
    MotionEffect.HAZARD, MotionEffect.FLUID, MotionEffect.CLIMBABLE,
    MotionEffect.VOLUME_SLOWING,
})


@dataclass(frozen=True, slots=True)
class FlatKnockbackRecovery:
    route_level: float
    start_tick: int
    max_landing_tick: int
    landing: PhysicsState
    goal_region: Aabb | None
    verified_sequence: int
    verified_geometry_revision: int


def observed_knockback_physics_state(frame: NavigationFrame) -> PhysicsState | None:
    from mc2p.motion_nav.motion_residual import _ORDINARY_PLAYER_ASSUMPTIONS

    tick = frame.body.movement_tick_id
    if tick is None:
        return None
    built = build_physics_state(frame, JAVA_1_21_RULESET, _ORDINARY_PLAYER_ASSUMPTIONS)
    return None if built.state is None else replace(built.state, movement_tick_id=tick)


def flat_knockback_landing_cells(position: tuple[float, float, float], level: float) -> tuple[BlockPos, ...]:
    x, _, z = position
    ly = math.floor(level + 1.e-6)
    return tuple((lx, height, lz)
                 for lx in range(math.floor(x) - 1, math.floor(x) + 2)
                 for lz in range(math.floor(z) - 1, math.floor(z) + 2)
                 for height in (ly - 1, ly, ly + 1))


def _flat_landing_cell_rejection(cell: CellFact, catalog: BlockMotionCatalog) -> str | None:
    if cell.knowledge is CellKnowledge.UNKNOWN:
        return "flat_knockback_neighborhood_unknown"
    if cell.block is not None and (
            cell.block.fluid
            or catalog.classify(cell.block).effects & _FLAT_KNOCKBACK_FORBIDDEN_EFFECTS):
        return "flat_knockback_neighborhood_hazard"
    return None


def _flat_landing_rejection(
    position: tuple[float, float, float], body: Aabb, level: float,
    frame: NavigationFrame, cache: WorldQueryCache, profile: GroundMotionProfile,
) -> str | None:
    y = position[1]
    if abs(y - level) > .10:
        return "flat_knockback_landing_height_changed"
    ly = math.floor(level + 1.e-6)
    if abs(level - ly) > 1.e-6:
        return "flat_knockback_route_level_not_full_block"
    catalog = default_block_motion_catalog()
    positions = flat_knockback_landing_cells(position, level)
    for start in range(0, len(positions), 3):
        floor_position, feet_position, head_position = positions[start:start + 3]
        feet_cell = cache.cell(feet_position)
        head_cell = cache.cell(head_position)
        for cell in (feet_cell, head_cell):
            rejection = _flat_landing_cell_rejection(cell, catalog)
            if rejection is not None:
                return rejection
        feet, head = feet_cell.block, head_cell.block
        if feet is not None and feet.collision_kind == "full_cube":
            # A safe wall blocks lateral access to its buried floor cell.
            continue
        floor_cell = cache.cell(floor_position)
        rejection = _flat_landing_cell_rejection(floor_cell, catalog)
        if rejection is not None:
            return rejection
        floor = floor_cell.block
        if (floor is None or floor.collision_kind != "full_cube"
                or not profile.allows_support_materials((floor.material_key,))
                or any(block is not None and (block.collision_kind != "empty"
                       or not profile.allows_occupancy(block)) for block in (feet, head))):
            return "flat_knockback_neighborhood_not_level"
    support = query_support(
        body, frame.world, query_cache=cache, support_height_range=(level, level),
    )
    if (support.status is not QueryStatus.FEASIBLE or support.support_fraction < .99
            or not profile.allows_support_materials(support.support_materials)):
        return "flat_knockback_landing_support_unproven"
    if sweep(body, (0., 0., 0.), frame.world, query_cache=cache).status is not QueryStatus.FEASIBLE:
        return "flat_knockback_landing_clearance_unproven"
    return None
# D149 first experiment retains the existing deviation weight; no tuning.
_CROSS_TRACK_SCORE_WEIGHT = 5.0
# T113: reuse the 0.005-block progress cutoff for motion toward takeoff.
_SYNC_TAKEOFF_MINIMUM_PROGRESS_BLOCKS = 0.005
_MOVEMENTS = tuple(
    MovementV1(forward=forward, strafe=strafe)
    for forward in (-1, 0, 1)
    for strafe in (-1, 0, 1)
)


def _matches_observed_ground_state(frame: NavigationFrame, state: PhysicsState | None) -> bool:
    body = frame.body
    return (state is not None and state.session == frame.session
            and state.on_ground and body.is_on_ground and state.position == body.position
            and state.pose == body.pose and state.sneaking == body.is_sneaking
            and state.sprinting == body.is_sprinting
            and state.yaw_radians == body.yaw_radians and state.pitch_radians == body.pitch_radians
            and (body.movement_tick_id is None or state.movement_tick_id == body.movement_tick_id)
            and all(abs(v * 20. - observed) <= 1.e-9 for v, observed in
                    zip(state.velocity_blocks_per_tick, body.velocity_blocks_per_second)))


def _thin_snow_motion_foundations(
    state: PhysicsState, movement: MovementV1, world: WorldView, ticks: int,
    *, prior_state: PhysicsState | None = None, prior_movements: tuple[MovementV1, ...] = (),
) -> tuple[ThinSnowFoundation, ...]:
    """Bound possible observed snow under the lease and its neutral release."""
    x, y, z = state.position
    vx, _, vz = state.velocity_blocks_per_tick
    scale = max(.026, state.movement_speed_attribute * 1.300001)

    def acceleration(command, yaw):
        sine, cosine = _vanilla_yaw_sin_cos(yaw)
        return (scale * (command.strafe * cosine - command.forward * sine),
                scale * (command.forward * cosine + command.strafe * sine))

    ax, az = acceleration(movement, state.yaw_radians)
    prior_accelerations = () if prior_state is None else tuple(
        acceleration(prior, prior_state.yaw_radians) for prior in prior_movements)
    # Use the airborne drag bound for a neutral tail that can drop by 1/8.
    control_ticks = min(2, ticks)
    distance_factor = control_ticks + bool(prior_accelerations) + 1. / (1. - .91)

    def extent(axis, speed, accel, sign):
        prior = max((sign * value[axis] for value in prior_accelerations), default=0.)
        return distance_factor * (max(0., sign * speed)
                                  + control_ticks * max(0., sign * accel) + max(0., prior))

    return thin_snow_foundations_along(
        world, (x - extent(0, vx, ax, -1), y, z - extent(1, vz, az, -1)),
        (x + extent(0, vx, ax, 1), y, z + extent(1, vz, az, 1)), half_width=state.body_width / 2.,
    )


def ground_release_distance(body: PlanarBodyState, target_speed: float,
                            profile: GroundMotionProfile, maximum_ticks: int) -> float:
    state = body
    distance = 0.0
    neutral = GroundControl(0, 0, body.yaw_radians)
    for _ in range(maximum_ticks):
        if math.hypot(state.velocity_x, state.velocity_z) <= target_speed:
            break
        next_state = predict_ground(state, (neutral,), profile)[-1]
        distance += math.hypot(next_state.x - state.x, next_state.z - state.z)
        state = next_state
    return distance


def _finite(value: float, name: str) -> float:
    if type(value) not in (int, float) or not math.isfinite(float(value)):
        raise ContractViolation(f"{name} must be finite")
    return float(value)


@dataclass(frozen=True, slots=True)
class RoutePoint:
    x: float
    y: float
    z: float

    def __post_init__(self) -> None:
        for name in ("x", "y", "z"):
            _finite(getattr(self, name), f"route point {name}")


@dataclass(frozen=True, slots=True)
class RiskTieredTrackingConfig:
    """Opt-in D149 experiment; each treatment also requires the master switch."""
    enabled: bool = False
    admission: bool = False
    deviation_scoring: bool = False
    lookahead: bool = False

    def __post_init__(self) -> None:
        if any(type(getattr(self, name)) is not bool for name in (
                "enabled", "admission", "deviation_scoring", "lookahead")):
            raise ContractViolation("risk-tiered tracking switches must be bool")


FULL_RISK_TIERED_TRACKING = RiskTieredTrackingConfig(True, True, True, True)
DEFAULT_RISK_TIERED_TRACKING = RiskTieredTrackingConfig()


@dataclass(frozen=True, slots=True)
class FixedRoute:
    route_id: str
    points: tuple[RoutePoint, ...]
    execution_contract: GroundRouteExecutionContract | None = None
    risk_tiered_tracking: RiskTieredTrackingConfig = RiskTieredTrackingConfig()
    strict_entry_distance_blocks: float | None = None
    sprint_entry_inertia: bool = False

    def __post_init__(self) -> None:
        require_identifier(self.route_id, "fixed route id")
        if type(self.risk_tiered_tracking) is not RiskTieredTrackingConfig:
            raise ContractViolation("risk-tiered tracking configuration must be typed")
        if type(self.sprint_entry_inertia) is not bool:
            raise ContractViolation("sprint entry inertia must be bool")
        if self.strict_entry_distance_blocks is not None:
            if _finite(self.strict_entry_distance_blocks, "strict entry distance") < 0:
                raise ContractViolation("strict entry distance must be nonnegative")
        if type(self.points) is not tuple or not self.points or any(
                type(point) is not RoutePoint for point in self.points):
            raise ContractViolation("fixed route requires immutable typed points")
        if self.execution_contract is not None:
            if type(self.execution_contract) is not GroundRouteExecutionContract:
                raise ContractViolation("fixed route execution contract must be typed")
            completion = self.execution_contract.completion_region
            if completion is not None and (self.points[-1].x, self.points[-1].y, self.points[-1].z) != completion.reference_point:
                raise ContractViolation("fixed route endpoint differs from completion reference")


@dataclass(frozen=True, slots=True)
class FixedRouteConfig:
    endpoint_tolerance_blocks: float = 0.25
    traversal_endpoint_tolerance_blocks: float = 0.35
    stopped_speed_blocks_per_second: float = 0.1
    minimum_support_fraction: float = 0.15
    preferred_support_fraction: float = 0.80
    wall_soft_margin_blocks: float = 0.15
    motion_prediction_margin_blocks: float = 0.03
    speed_model_tolerance_blocks_per_second: float = 0.10
    maximum_cross_track_blocks: float = 0.45
    lookahead_min_blocks: float = 0.65
    lookahead_max_blocks: float = 1.40
    corner_braking_lookahead_blocks: float = 1.60
    corner_speed_blocks_per_second: float = 9.0
    prediction_ticks: int = 6
    maximum_recovery_ticks: int = 30
    input_lease_ticks: int = 2
    handoff_speed_blocks_per_second: float | None = None
    handoff_entry_window: SegmentEntryWindow | None = None
    successor_entry_lookahead_blocks: float | None = None

    def __post_init__(self) -> None:
        for name in (
            "endpoint_tolerance_blocks", "traversal_endpoint_tolerance_blocks",
            "stopped_speed_blocks_per_second",
            "minimum_support_fraction", "preferred_support_fraction",
            "wall_soft_margin_blocks", "maximum_cross_track_blocks",
            "motion_prediction_margin_blocks",
            "speed_model_tolerance_blocks_per_second",
            "lookahead_min_blocks", "lookahead_max_blocks",
            "corner_braking_lookahead_blocks", "corner_speed_blocks_per_second",
        ):
            value = _finite(getattr(self, name), name)
            if value < 0:
                raise ContractViolation(f"{name} must be nonnegative")
        if self.successor_entry_lookahead_blocks is not None:
            value = _finite(self.successor_entry_lookahead_blocks,
                            "successor entry lookahead")
            if value < 0:
                raise ContractViolation("successor entry lookahead must be nonnegative")
        if not 0 < self.minimum_support_fraction <= self.preferred_support_fraction <= 1:
            raise ContractViolation("invalid support fractions")
        if self.lookahead_min_blocks > self.lookahead_max_blocks:
            raise ContractViolation("invalid lookahead range")
        if self.corner_braking_lookahead_blocks < self.lookahead_min_blocks:
            raise ContractViolation("corner braking lookahead is too short")
        if type(self.prediction_ticks) is not int or not 1 <= self.prediction_ticks <= 20:
            raise ContractViolation("prediction ticks must be within 1..20")
        if type(self.maximum_recovery_ticks) is not int or not 1 <= self.maximum_recovery_ticks <= 100:
            raise ContractViolation("recovery ticks must be within 1..100")
        if type(self.input_lease_ticks) is not int or not 1 <= self.input_lease_ticks <= 20:
            raise ContractViolation("input lease ticks must be within 1..20")
        if self.handoff_speed_blocks_per_second is not None:
            value = _finite(
                self.handoff_speed_blocks_per_second, "handoff speed",
            )
            if value < self.stopped_speed_blocks_per_second:
                raise ContractViolation(
                    "handoff speed cannot be below the stopped threshold"
                )
        if (self.handoff_entry_window is not None
                and type(self.handoff_entry_window) is not SegmentEntryWindow):
            raise ContractViolation("handoff entry window must be typed")


def terminal_route_config(config: FixedRouteConfig, profile: GroundMotionProfile,
                          goal: GoalState, endpoint: RoutePoint,
                          execution_contract: GroundRouteExecutionContract | None = None) -> FixedRouteConfig:
    """Use the same final stop domain during screening and actual tracking."""
    if execution_contract is not None and execution_contract.completion_region is not None:
        return replace(config, stopped_speed_blocks_per_second=min(
            config.stopped_speed_blocks_per_second, goal.maximum_terminal_speed_blocks_per_second))
    margin = min(endpoint.x-goal.region.min_x, goal.region.max_x-endpoint.x,
                 endpoint.z-goal.region.min_z, goal.region.max_z-endpoint.z)
    if margin < 0:
        return config
    tolerance = max(1.e-4, margin-config.stopped_speed_blocks_per_second*profile.tick_seconds)
    return replace(config, endpoint_tolerance_blocks=min(config.endpoint_tolerance_blocks,tolerance),
                   traversal_endpoint_tolerance_blocks=min(config.traversal_endpoint_tolerance_blocks,tolerance),
                   stopped_speed_blocks_per_second=min(config.stopped_speed_blocks_per_second,
                                                       goal.maximum_terminal_speed_blocks_per_second))


class FixedRouteState(StrEnum):
    IDLE = "idle"
    RUNNING = "running"
    BRAKING = "braking"
    NEEDS_INFORMATION = "needs_information"
    BLOCKED = "blocked"
    CANCELLING = "cancelling"
    CANCELLED = "cancelled"
    SUCCEEDED = "succeeded"
    INPUT_LOST = "input_lost"
    FAILED = "failed"
    UNSUPPORTED = "unsupported"
    NEEDS_REPLAN = "needs_replan"


class SyncTakeoffApproachState(StrEnum):
    NOT_ACTIVE = "not_active"
    APPROACHING = "approaching"
    STOPPED = "stopped"
    BLOCKED = "blocked"


class GroundHandoffDisposition(StrEnum):
    NOT_REQUESTED = "not_requested"
    CONSUMED = "consumed"
    REJECTED = "rejected"


@dataclass(frozen=True, slots=True)
class FixedRouteDecision:
    state: FixedRouteState
    movement: MovementV1
    progress_blocks: float
    cross_track_error_blocks: float
    missing_cells: tuple[BlockPos, ...]
    control_time_ns: int
    input_lease_ticks: int
    reason: str
    handoff_disposition: GroundHandoffDisposition = GroundHandoffDisposition.NOT_REQUESTED
    full_candidates: int = 0
    physics_steps: int = 0
    movement_yaw_radians: float | None = None
    material_proof: GroundMaterialProof | None = None

    @property
    def goal_motion_error_blocks(self): return None
    @property
    def goal_motion_neutral(self): return False
    @property
    def goal_motion_endpoint_wait(self): return False
    @property
    def goal_motion_endpoint_wait_reason(self): return None
    @property
    def goal_motion_candidate_scores(self): return ()
    @property
    def goal_motion_candidates_validated(self): return 0
    @property
    def goal_motion_expired(self): return False
    @property
    def goal_motion_desired_mode(self): return 'walk'
    @property
    def goal_motion_actual_sprinting(self): return False
    @property
    def goal_motion_sprint_available(self): return False
    @property
    def goal_motion_sprint_change_reason(self): return None
    @property
    def goal_motion_sprint_changed(self): return False
    @property
    def goal_motion_sprint_endpoint_veto(self): return False
    @property
    def goal_motion_formal_rollouts(self): return 0
    @property
    def goal_motion_frame_kind(self): return 'ordinary'


@dataclass(frozen=True, slots=True)
class GoalMotionFixedRouteDecision(FixedRouteDecision):
    goal_motion_error_blocks: float | None = None
    goal_motion_neutral: bool = False
    goal_motion_endpoint_wait: bool = False
    goal_motion_endpoint_wait_reason: str | None = None
    goal_motion_candidate_scores: tuple[dict, ...] = ()
    goal_motion_candidates_validated: int = 0
    goal_motion_expired: bool = False
    goal_motion_desired_mode: str = 'walk'
    goal_motion_actual_sprinting: bool = False
    goal_motion_sprint_available: bool = False
    goal_motion_sprint_change_reason: str | None = None
    goal_motion_sprint_changed: bool = False
    goal_motion_sprint_endpoint_veto: bool = False
    goal_motion_formal_rollouts: int = 0
    goal_motion_frame_kind: str = 'ordinary'


@dataclass(frozen=True, slots=True)
class _Projection:
    progress: float
    distance: float
    segment_index: int


@dataclass(frozen=True, slots=True)
class _WalkFinish:
    entry_matches: bool | None
    route_complete: bool
    at_goal: bool
    completion: GroundCompletionRegion | None
    complete: bool
    completion_tail_braking: bool
    braking: bool
    score_entry: bool
    remaining: float


class _SubblockFrame(NamedTuple):
    frame: NavigationFrame
    state: PhysicsState | None
    cache: WorldQueryCache
    segments: tuple[tuple[RoutePoint, RoutePoint, float, float], ...]
    foundations: tuple[ThinSnowFoundation, ...]
    recovery_state: PhysicsState | None
    remaining_damage_points: float
    preferred_supports: frozenset[BlockPos]


def inside_ground_traversal_corridor(
    state: PhysicsState, corridor: tuple[Aabb, ...],
) -> bool:
    x, y, z = state.position
    return any(
        box.min_x <= x <= box.max_x
        and box.min_y <= y <= box.max_y
        and box.min_z <= z <= box.max_z
        for box in corridor
    )


def _covers_material_foot_extent(corridor, minimum, maximum) -> bool:
    left, low, bottom = minimum
    right, high, top = maximum
    # A straight or stopped lease can have no spread on one axis.
    right, top = max(right, left + 1.e-7), max(top, bottom + 1.e-7)
    rectangles = []
    for box in corridor:
        if box.min_y > low or box.max_y < high:
            continue
        x0, x1 = max(left, box.min_x), min(right, box.max_x)
        z0, z1 = max(bottom, box.min_z), min(top, box.max_z)
        if x0 < x1 and z0 < z1:
            rectangles.append((x0, z0, x1, z1))
    return _rectangle_union_area(rectangles) >= (right - left) * (top - bottom) * (1. - 1.e-9)


def inside_ground_traversal_envelope(
    state: PhysicsState, corridor: tuple[Aabb, ...],
    projection: _Projection, maximum_cross_track: float,
) -> bool:
    return (projection.distance <= maximum_cross_track
            and inside_ground_traversal_corridor(state, corridor))


class _RouteGeometry:
    def __init__(self, route: FixedRoute) -> None:
        points: list[RoutePoint] = []
        for point in route.points:
            if not points or math.dist((point.x, point.y, point.z),
                                       (points[-1].x, points[-1].y, points[-1].z)) > _EPSILON:
                points.append(point)
        self.points = tuple(points)
        self.lengths: tuple[float, ...] = tuple(
            math.hypot(b.x - a.x, b.z - a.z) for a, b in zip(self.points, self.points[1:])
        )
        cumulative = [0.0]
        for length in self.lengths:
            cumulative.append(cumulative[-1] + length)
        self.cumulative = tuple(cumulative)
        self.total_length = cumulative[-1]

    @property
    def goal(self) -> RoutePoint:
        return self.points[-1]

    def point_at(self, progress: float) -> tuple[float, float]:
        if len(self.points) == 1 or self.total_length <= _EPSILON:
            return self.goal.x, self.goal.z
        progress = min(self.total_length, max(0.0, progress))
        for index, length in enumerate(self.lengths):
            end = self.cumulative[index + 1]
            if progress <= end + _EPSILON:
                if length <= _EPSILON:
                    continue
                ratio = (progress - self.cumulative[index]) / length
                a, b = self.points[index], self.points[index + 1]
                return a.x + (b.x - a.x) * ratio, a.z + (b.z - a.z) * ratio
        return self.goal.x, self.goal.z

    def project(self, x: float, z: float, previous_progress: float,
                segment_index: int, advance_radius: float,
                prefer_next_segment: bool = False,
                max_segment_index: int | None = None) -> _Projection:
        if len(self.points) == 1 or self.total_length <= _EPSILON:
            return _Projection(0.0, math.hypot(x - self.goal.x, z - self.goal.z), 0)
        if type(segment_index) is not int or not 0 <= segment_index < len(self.lengths):
            raise ContractViolation("fixed route segment index is invalid")
        best: _Projection | None = None
        current_end = self.points[segment_index + 1]
        distance_to_end = math.hypot(x - current_end.x, z - current_end.z)
        indices = [segment_index]
        if (distance_to_end <= advance_radius and segment_index + 1 < len(self.lengths)
                and (max_segment_index is None or segment_index + 1 <= max_segment_index)):
            indices.append(segment_index + 1)
        for index in indices:
            a, b = self.points[index], self.points[index + 1]
            dx, dz = b.x - a.x, b.z - a.z
            length2 = dx * dx + dz * dz
            if length2 <= _EPSILON:
                continue
            ratio = min(1.0, max(0.0, ((x - a.x) * dx + (z - a.z) * dz) / length2))
            px, pz = a.x + dx * ratio, a.z + dz * ratio
            candidate = _Projection(
                self.cumulative[index] + self.lengths[index] * ratio,
                math.hypot(x - px, z - pz), index,
            )
            if candidate.progress + 0.20 < previous_progress:
                continue
            if best is None or (candidate.distance, -candidate.progress) < (best.distance, -best.progress):
                best = candidate
            # A safe lateral approach to the outgoing leg is genuine progress.
            # Use it only after tracking stalls, near the immediate corner;
            # collision, support and release-tail checks still apply normally.
            if (prefer_next_segment and index == segment_index + 1
                    and candidate.distance <= advance_radius
                    and best is not candidate and candidate.progress > best.progress):
                best = candidate
        if best is None:
            px, pz = self.point_at(previous_progress)
            return _Projection(previous_progress, math.hypot(x - px, z - pz), segment_index)
        return best

    def continuation_projection(
        self, projection: _Projection, x: float, z: float,
        continuation: MotionContinuationRequirement | None,
        previous_progress: float, segment_index: int, endpoint_tolerance: float,
    ) -> _Projection:
        """Keep following the proved successor lane after the old reference end."""
        if continuation is None:
            return projection
        last_segment = len(self.lengths) - 1
        if ((projection.segment_index != last_segment and segment_index != last_segment)
                or max(projection.progress, previous_progress)
                < self.total_length - endpoint_tolerance):
            return projection
        window = continuation.entry_window
        dx, dz = window.horizontal_approach_direction
        offset_x, offset_z = x - window.reference_point[0], z - window.reference_point[2]
        longitudinal = continuation.progress((x, window.reference_point[1], z))
        outside = max(window.minimum_longitudinal_offset_blocks - longitudinal,
                      longitudinal - window.maximum_longitudinal_offset_blocks, 0.0)
        distance = min(projection.distance, math.hypot(outside, -offset_x * dz + offset_z * dx))
        goal = self.goal
        successor_progress = (self.total_length + longitudinal
                              - continuation.progress((goal.x, goal.y, goal.z)))
        return _Projection(max(projection.progress, successor_progress), distance, last_segment)

    def project_current(self, x: float, z: float) -> _Projection:
        """Nearest physical route location, without task-progress hysteresis."""
        if len(self.points) == 1 or self.total_length <= _EPSILON:
            return _Projection(0.0, math.hypot(x-self.goal.x, z-self.goal.z), 0)
        best = None
        for index, length in enumerate(self.lengths):
            if length <= _EPSILON:
                continue
            a, b = self.points[index], self.points[index+1]
            dx, dz = b.x-a.x, b.z-a.z
            ratio = min(1., max(0., ((x-a.x)*dx + (z-a.z)*dz)/(length*length)))
            projection = _Projection(self.cumulative[index] + length*ratio,
                                     math.hypot(x-a.x-dx*ratio, z-a.z-dz*ratio), index)
            if best is None or projection.distance < best.distance - _EPSILON:
                best = projection
        assert best is not None
        return best

    def project_forward(self, x: float, z: float, progress: float) -> _Projection:
        """Nearest remaining polyline position, without the old node gate."""
        best = None
        for index, length in enumerate(self.lengths):
            if length <= _EPSILON or self.cumulative[index + 1] < progress - _EPSILON:
                continue
            a, b = self.points[index:index + 2]
            ratio = min(1.0, max(0.0, (progress - self.cumulative[index]) / length,
                ((x-a.x)*(b.x-a.x)+(z-a.z)*(b.z-a.z))/(length*length)))
            candidate = _Projection(self.cumulative[index]+length*ratio,
                math.hypot(x-a.x-(b.x-a.x)*ratio, z-a.z-(b.z-a.z)*ratio), index)
            if best is None or (candidate.distance, -candidate.progress) < (best.distance, -best.progress):
                best = candidate
        if best is None:
            return _Projection(self.total_length,
                math.hypot(x-self.goal.x, z-self.goal.z), max(0, len(self.lengths)-1))
        return best

    def next_sharp_corner_distance(self, progress: float, segment_index: int) -> float | None:
        if segment_index+1>=len(self.lengths):return None
        first=self.points[segment_index];corner=self.points[segment_index+1]
        third=self.points[segment_index+2]
        incoming=(corner.x-first.x,corner.z-first.z)
        outgoing=(third.x-corner.x,third.z-corner.z)
        first_length=math.hypot(*incoming);second_length=math.hypot(*outgoing)
        if first_length<=_EPSILON or second_length<=_EPSILON:return None
        cosine=(incoming[0]*outgoing[0]+incoming[1]*outgoing[1])/(first_length*second_length)
        if cosine>math.cos(math.radians(30.0)):return None
        return max(0.0,self.cumulative[segment_index+1]-progress)


@dataclass(frozen=True, slots=True)
class _Candidate:
    movement: MovementV1
    score: float
    missing: tuple[BlockPos, ...]
    blocked: bool
    unsupported: bool
    progress_gain: float
    full_replay_eligible: bool = False
    relaxed_eligible: bool = False
    relaxed_reason: str = "disabled"
    wall_score: float = 0.0


@dataclass(frozen=True, slots=True)
class _CandidateRollout:
    movement: MovementV1
    states: tuple[PlanarBodyState, ...]
    tracking_end: PlanarBodyState
    base_score: float
    progress_gain: float
    raw_progress_gain: float
    cross_track_blocked: bool
    unsupported: bool


@dataclass(slots=True)
class _EdgeEscape:
    program_id: int
    movement: MovementV1
    remaining_ticks: int
    minimum_support: float


def _worst_support_fraction(box: Aabb, support_fraction: float, margin: float) -> float:
    width = box.max_x - box.min_x
    depth = box.max_z - box.min_z
    shift_x, shift_z = min(margin, width), min(margin, depth)
    maximum_lost_area = width * depth - (width - shift_x) * (depth - shift_z)
    return max(0.0, support_fraction - maximum_lost_area / (width * depth))


def _horizontal_wall_penalty(
    body: Aabb,
    world: WorldView,
    margin: float,
    query_cache: WorldQueryCache,
) -> float:
    """Return a smooth known-wall proximity cost without changing collision truth."""
    if margin <= 0:
        return 0.0
    penalty = 0.0
    for x in range(math.floor(body.min_x - margin), math.floor(body.max_x + margin) + 1):
        for y in range(math.floor(body.min_y + _EPSILON), math.floor(body.max_y - _EPSILON) + 1):
            for z in range(math.floor(body.min_z - margin), math.floor(body.max_z + margin) + 1):
                position = (x, y, z)
                fact = query_cache.cell(position)
                if fact.block is None or fact.block.fluid or fact.block.collision_kind == "unsupported":
                    continue
                for obstacle in query_cache.collision_boxes(position):
                    if body.max_y <= obstacle.min_y + _EPSILON or body.min_y >= obstacle.max_y - _EPSILON:
                        continue
                    gap_x = max(obstacle.min_x - body.max_x, body.min_x - obstacle.max_x, 0.0)
                    gap_z = max(obstacle.min_z - body.max_z, body.min_z - obstacle.max_z, 0.0)
                    distance = math.hypot(gap_x, gap_z)
                    if distance < margin:
                        penalty += ((margin - distance) / margin) ** 2
    return penalty


def _directional_prediction_box(
    body: Aabb,
    delta: tuple[float, float, float],
    margin: float,
) -> Aabb:
    """Expand prediction uncertainty without inventing a trailing collision.

    The observed body box is authoritative at the start of each predicted
    step.  Position uncertainty still covers the leading and lateral sides,
    where it can turn a nominally clear movement into a collision.  The side
    that is moving away from an obstacle uses the observed boundary; otherwise
    a safely landed body within ``margin`` of the wall would overlap the wall
    only after expansion and could never move away from it.
    """
    delta_x, _, delta_z = delta
    return Aabb(
        body.min_x if delta_x > _EPSILON else body.min_x - margin,
        body.min_y,
        body.min_z if delta_z > _EPSILON else body.min_z - margin,
        body.max_x if delta_x < -_EPSILON else body.max_x + margin,
        body.max_y,
        body.max_z if delta_z < -_EPSILON else body.max_z + margin,
    )


@dataclass(frozen=True, slots=True)
class GroundHandoffTarget:
    position: tuple[float, float, float]
    first_tick: int
    movements: tuple[MovementV1, ...]
    latest_tick: int
    movement_yaws_radians: tuple[float, ...] = ()
    mode: MovementMode | None = None

    def __post_init__(self) -> None:
        if (type(self.position) is not tuple or len(self.position) != 3
                or any(type(value) not in (int, float) or not math.isfinite(value)
                       for value in self.position)
                or type(self.first_tick) is not int or self.first_tick < 0
                or type(self.latest_tick) is not int
                or not self.first_tick <= self.latest_tick < self.first_tick + 20
                or type(self.movements) is not tuple
                or not 1 <= len(self.movements) <= 5
                or any(type(value) is not MovementV1 for value in self.movements)
                or type(self.movement_yaws_radians) is not tuple
                or (self.movement_yaws_radians
                    and len(self.movement_yaws_radians) != len(self.movements))
                or any(type(value) not in (int, float) or not math.isfinite(value)
                       for value in self.movement_yaws_radians)
                or (self.mode is not None and type(self.mode) is not MovementMode)):
            raise ContractViolation("ground handoff target requires a bounded typed prefix")


class FixedRouteController:
    """Owns one fixed route and proposes one safe ordinary-ground input per frame."""

    def __init__(self, profile: GroundMotionProfile,
                 config: FixedRouteConfig = FixedRouteConfig(), *,
                 mode_profile: GroundModeProfile | None = None,
                 fallback_mode_profile: GroundModeProfile | None = None,
                 entry_mode_profile: GroundModeProfile | None = None,
                 handoff_route: FixedRoute | None = None,
                 successor_route: FixedRoute | None = None,
                 goal_motion: GoalMotion | None = None,
                 goal_motion_sprint_state: GoalMotionSprintState | None = None,
                 tracking_sprint_profile: GroundModeProfile | None = None) -> None:
        if type(profile) is not GroundMotionProfile or type(config) is not FixedRouteConfig:
            raise ContractViolation("fixed route controller requires typed motion configuration")
        if mode_profile is not None and type(mode_profile) is not GroundModeProfile:
            raise ContractViolation("fixed route ground mode profile must be typed")
        if mode_profile is not None and mode_profile.motion != profile:
            raise ContractViolation("fixed route ground mode and motion profiles disagree")
        if fallback_mode_profile is not None and (
                type(fallback_mode_profile) is not GroundModeProfile
                or fallback_mode_profile.mode is not MovementMode.WALK
                or mode_profile is None or mode_profile.mode is not MovementMode.SPRINT):
            raise ContractViolation("sprint fallback requires a Walk ground profile")
        if entry_mode_profile is not None and (
                type(entry_mode_profile) is not GroundModeProfile
                or entry_mode_profile.mode is not MovementMode.SPRINT
                or mode_profile is None or mode_profile.mode is not MovementMode.WALK):
            raise ContractViolation("moving Walk entry requires a Sprint source profile")
        if handoff_route is not None and (
                type(handoff_route) is not FixedRoute
                or mode_profile is None or mode_profile.mode is not MovementMode.SPRINT):
            raise ContractViolation("Sprint scoring continuation requires a typed ground route")
        if successor_route is not None and type(successor_route) is not FixedRoute:
            raise ContractViolation("ground successor requires a typed fixed route")
        if goal_motion_sprint_state is not None and type(goal_motion_sprint_state) is not GoalMotionSprintState:
            raise ContractViolation("tracking sprint state must be request-ledger owned")
        if tracking_sprint_profile is not None and (
                type(tracking_sprint_profile) is not GroundModeProfile
                or tracking_sprint_profile.mode is not MovementMode.SPRINT
                or mode_profile is None or mode_profile.mode is not MovementMode.WALK):
            raise ContractViolation("tracking sprint requires Walk and Sprint profiles")
        self._handoff_route = handoff_route
        self._successor_route = successor_route
        self._handoff_scoring_geometry: _RouteGeometry | None = None
        self.profile = profile
        self.config = config
        self._frame_lease_ticks = config.input_lease_ticks
        self._material_proofs: dict[MovementV1, GroundMaterialProof] = {}
        self._level_material_checks: dict[tuple[MovementV1, int], VerifiedGroundRouteCandidate | None] = {}
        self._level_material_frame: tuple[NavigationFrame, PhysicsState | None, WorldQueryCache] | None = None
        self._level_snow_frame: tuple[NavigationFrame, PhysicsState | None, WorldQueryCache] | None = None
        self._subblock_frame: _SubblockFrame | None = None
        self._subblock_checks: dict[tuple[MovementV1, int], VerifiedGroundRouteCandidate] = {}
        self._entry_window_scoring = False
        self.mode_profile = mode_profile
        self._fallback_mode_profile = fallback_mode_profile
        self._entry_mode_profile = entry_mode_profile
        self._tracking_walk_profile = mode_profile
        self._tracking_sprint_profile = tracking_sprint_profile
        self.goal_motion_sprint_state = goal_motion_sprint_state
        self.state = FixedRouteState.IDLE
        self._route: FixedRoute | None = None
        self._geometry: _RouteGeometry | None = None
        self._session = None
        self._last_sequence: int | None = None
        self._progress = 0.0
        self._cross_track = 0.0
        self._cancel_requested = False
        self._previous_movement = MovementV1()
        self._handoff_target_hint: GroundHandoffTarget | None = None
        self._sync_takeoff_target: tuple[float, float] | None = None
        self._sync_takeoff_direction: tuple[int, int] | None = None
        self._sync_takeoff_stopped = False
        self._progress_anchor = 0.0
        self._no_progress_frames = 0
        self._stall_detected = False
        self._segment_index = 0
        self._mode_pending_frames = 0
        self._mode_confirmation_sequence: int | None = None
        self._geometric_support_frames = 0
        self._traversal_plan: GroundTraversalPlan | None = None
        self._varying_height = False
        self._traversal_tick_index = 0
        self._traversal_replan_pending = False
        self.flat_knockback: FlatKnockbackRecovery | None = None
        self.flat_knockback_rejection: str | None = None
        self._traversal_confirmed_landings = 0
        self._traversal_departure_height: float | None = None
        self._continuation: MotionContinuationRequirement | None = None
        self._full_candidates = 0
        self._physics_steps = 0
        self._edge_escape: _EdgeEscape | None = None
        self._ordinary_replays: dict[MovementV1, VerifiedGroundRouteCandidate] = {}
        self._goal_motion: GoalMotion | None = None
        self._goal_motion_expired = False
        self._goal_motion_resubmit_pending = False
        self._goal_motion_reference_progress: float | None = None
        self._goal_motion_endpoint_wait = False
        self._goal_motion_errors: dict[MovementV1, float] = {}
        self._goal_motion_scores: dict[MovementV1, dict] = {}
        self._goal_motion_stable = False
        self._goal_motion_sprint_changed = False
        self._goal_motion_sprint_endpoint_veto = False
        self._goal_motion_actual_sprinting = False
        self._goal_motion_current_error = 0.
        self._goal_motion_reference_speed = 0.
        self._goal_motion_traversal_rollouts = 0
        self._last_movement_tick: int | None = None
        self.update_goal_motion(goal_motion)

    @property
    def goal_motion(self) -> GoalMotion | None:
        return self._goal_motion

    @property
    def goal_motion_expired(self) -> bool:
        return self._goal_motion_expired

    def set_goal_motion_resubmit_pending(self, pending: bool) -> None:
        self._goal_motion_resubmit_pending = pending

    def update_goal_motion(self, motion: GoalMotion | None, *,
                           resubmit_pending: bool = False) -> GoalMotionRefreshStatus:
        if motion is not None and type(motion) is not GoalMotion:
            raise ContractViolation('fixed route goal motion must be typed')
        if motion is not None and self._goal_motion_expired:
            return GoalMotionRefreshStatus.EXPIRED
        previous_motion = self._goal_motion
        self._goal_motion = motion
        if motion is None and previous_motion is not None and self.goal_motion_sprint_state is not None:
            self.goal_motion_sprint_state.reset('motion_removed')
            self._select_tracking_mode(self._tracking_walk_profile)
        self._goal_motion_resubmit_pending = resubmit_pending
        return GoalMotionRefreshStatus.APPLIED

    def _uses_goal_motion(self) -> bool:
        return (self._goal_motion is not None and not self._goal_motion_expired
                and self._route is not None
                and not self._cancel_requested
                and self.config.handoff_entry_window is None
                and self.config.handoff_speed_blocks_per_second is None
                and self._route.strict_entry_distance_blocks is None
                and self._sync_takeoff_target is None and self._continuation is None)

    @staticmethod
    def _movement_tick(frame: NavigationFrame) -> int:
        tick = frame.body.movement_tick_id
        return frame.body.sequence_id if tick is None else tick

    def _beyond_goal(self, x: float, z: float) -> bool:
        geometry = self._geometry
        if geometry.total_length <= _EPSILON:
            return math.hypot(x-geometry.goal.x, z-geometry.goal.z) > _EPSILON
        before, endpoint = geometry.points[-2], geometry.points[-1]
        return ((x-endpoint.x)*(endpoint.x-before.x)
                + (z-endpoint.z)*(endpoint.z-before.z) > _EPSILON
                and geometry.project_current(x, z).progress >= geometry.total_length-_EPSILON)

    def _goal_motion_projection(self, movement_tick: int) -> tuple[_Projection, bool]:
        x, _, z = self._goal_motion.reference_at(movement_tick)
        return self._geometry.project_current(x, z), self._beyond_goal(x, z)

    def goal_motion_error_at(self, frame: NavigationFrame) -> tuple[float, bool] | None:
        if (not self._uses_goal_motion()
                or self._goal_motion.is_expired(self._movement_tick(frame))):
            return None
        reference, wait = self._goal_motion_projection(self._movement_tick(frame))
        actual = self._geometry.project_current(frame.body.position[0], frame.body.position[2])
        return reference.progress-actual.progress, wait

    def _prepare_goal_motion_reference(self, frame: NavigationFrame) -> None:
        self._last_movement_tick = self._movement_tick(frame)
        self._goal_motion_actual_sprinting = frame.body.is_sprinting
        if self._goal_motion is not None and self._goal_motion.is_expired(self._last_movement_tick):
            self._goal_motion_expired = True
            if self.goal_motion_sprint_state is not None:
                self._goal_motion_sprint_changed = self.goal_motion_sprint_state.reset('motion_expired')
                self._select_tracking_mode(self._tracking_walk_profile)
        if self._uses_goal_motion():
            reference, self._goal_motion_endpoint_wait = self._goal_motion_projection(self._last_movement_tick+1)
            self._goal_motion_reference_progress = reference.progress
            self._goal_motion_current_error = self.goal_motion_error_at(frame)[0]
            vx, _, vz = self._goal_motion.velocity_blocks_per_tick
            self._goal_motion_reference_speed = math.hypot(vx, vz) / self.profile.tick_seconds
            if self.goal_motion_sprint_state is not None:
                if item_use_allows_sprint(frame.body):
                    self._goal_motion_sprint_changed = self.goal_motion_sprint_state.update(
                        error=self._goal_motion_current_error,
                        speed=self._goal_motion_reference_speed, food_points=frame.body.food_points)
                else:
                    self._goal_motion_sprint_changed = self.goal_motion_sprint_state.reset("item_use")
                if not self.goal_motion_sprint_state.available:
                    self._select_tracking_mode(self._tracking_walk_profile)

    def _select_tracking_mode(self, profile: GroundModeProfile | None) -> None:
        if profile is None or self.mode_profile is profile:
            return
        if self.mode_profile is not None and self.mode_profile.mode is MovementMode.SPRINT:
            self._entry_mode_profile = self.mode_profile
        self.mode_profile = profile
        self.profile = profile.motion
        self._mode_pending_frames = 0
        self._mode_confirmation_sequence = None

    def _mixed_goal_motion_tracking(self, frame: NavigationFrame) -> bool:
        return (not self._varying_height and self._goal_motion_reference_progress is not None
            and self._tracking_sprint_profile is not None
            and ((self.goal_motion_sprint_state is not None
                    and self.goal_motion_sprint_state.available)
                or self.mode_profile.mode is MovementMode.SPRINT
                or self._needs_walking_deceleration(frame)))

    def _fast_goal_motion_tracking(self) -> bool:
        return (self.goal_motion_sprint_state is not None
            and self.goal_motion_sprint_state.available
            and self._goal_motion_reference_speed > TRACKING_FORWARD_ONLY_SPEED)

    def _goal_motion_candidate_allowed(self, candidate: _Candidate) -> bool:
        if candidate.movement.sprint and candidate.progress_gain <= .005:
            return False
        if not self._fast_goal_motion_tracking():
            return True
        if candidate.movement == MovementV1():
            return self._goal_motion_current_error < -.25
        return candidate.progress_gain > .005

    def _select_goal_motion_candidate(self, candidates: list[_Candidate]) -> _Candidate | None:
        eligible = [candidate for candidate in candidates
            if not candidate.blocked and not candidate.unsupported and not candidate.missing
            and self._goal_motion_candidate_allowed(candidate)]
        if not self._fast_goal_motion_tracking():
            neutral = next((c for c in eligible if c.movement == MovementV1()), None)
            if neutral is not None and abs(self._goal_motion_errors[MovementV1()]) <= .25:
                return neutral
        return min(eligible, key=lambda c: (*self._candidate_key(c), c.movement.sprint)) if eligible else None

    def _goal_motion_ranked_rollouts(self, body, target):
        """Compute both profiles' cheap scores before any formal verification."""
        original_mode, original_profile = self.mode_profile, self.profile
        modes = [self._tracking_walk_profile]
        if self.goal_motion_sprint_state is not None and self.goal_motion_sprint_state.available:
            modes.append(self._tracking_sprint_profile)
        rollouts = []
        try:
            for mode in modes:
                self.mode_profile, self.profile = mode, mode.motion
                movements = (_MOVEMENTS if mode.mode is MovementMode.WALK else
                    tuple(MovementV1(forward=1, strafe=strafe, sprint=True) for strafe in (-1, 0, 1)))
                for movement in movements:
                    rollout = self._prepare_candidate_rollout(body, movement, target, braking=False)
                    if movement.sprint and any(self._beyond_goal(s.x, s.z) for s in rollout.states[1:]):
                        self._goal_motion_sprint_endpoint_veto = True
                    rollouts.append((mode, rollout))
            return tuple(sorted(rollouts, key=lambda item: (
                item[1].base_score, item[1].movement.forward, item[1].movement.strafe,
                item[1].movement.sprint)))
        finally:
            self.mode_profile, self.profile = original_mode, original_profile

    def _goal_motion_mode_candidates(self, frame, body, target, query_cache, physics_state,
                                     *, require_relaxed_control=False):
        """Select the first safe cheap-ranked candidate, preserving neutral priority."""
        ordered = self._goal_motion_ranked_rollouts(body, target)
        original_mode, original_profile = self.mode_profile, self.profile
        evaluated = {}

        def usable(candidate):
            return (not candidate.blocked and not candidate.unsupported and not candidate.missing
                and self._goal_motion_candidate_allowed(candidate)
                and (not require_relaxed_control
                    or bool(corner_brake_replacements([candidate]))))

        def evaluate(mode, rollout):
            candidate = evaluated.get(rollout.movement)
            if candidate is None:
                self.mode_profile, self.profile = mode, mode.motion
                decelerating = self._needs_walking_deceleration(frame) and physics_state is not None
                candidate = self._evaluate_candidate(frame, body, rollout.movement,
                    target, braking=False, query_cache=query_cache, rollout=rollout)
                if decelerating:
                    candidate = self._verify_walking_deceleration(frame, physics_state, [candidate],
                                                                query_cache=query_cache)[0]
                if mode.mode is MovementMode.WALK:
                    candidate = self._replay_rejected_candidates(
                        [candidate], frame, body, target, physics_state, query_cache)[0]
                if not decelerating:
                    authorized = self._authorized_level_material_candidate(candidate)
                    if authorized is not None:
                        candidate = authorized
                self._record_goal_motion_candidate(candidate)
                evaluated[rollout.movement] = candidate
            return candidate

        try:
            if not self._fast_goal_motion_tracking():
                neutral_mode, neutral_rollout = next(item for item in ordered
                    if item[1].movement == MovementV1())
                neutral = evaluate(neutral_mode, neutral_rollout)
                if usable(neutral) and abs(self._goal_motion_errors[MovementV1()]) <= .25:
                    return list(evaluated.values()), neutral
            for mode, rollout in ordered:
                if not self._goal_motion_candidate_allowed(_Candidate(rollout.movement,
                        rollout.base_score, (), False, False, rollout.progress_gain)):
                    continue
                candidate = evaluate(mode, rollout)
                if usable(candidate):
                    return list(evaluated.values()), candidate
            return list(evaluated.values()), None
        finally:
            self.mode_profile, self.profile = original_mode, original_profile

    def _track_goal_motion_modes(self, frame, body, target, query_cache, physics_state,
                                 started, preview_missing, *, corner_neutral=False):
        candidates, selected = self._goal_motion_mode_candidates(frame, body, target, query_cache, physics_state,
            require_relaxed_control=corner_neutral)
        if corner_neutral and selected is None:
            self._select_tracking_mode(self._tracking_walk_profile)
            self.state = FixedRouteState.RUNNING
            return self._decision(started, MovementV1(), 'corner_speed_control', preview_missing)
        if selected is not None:
            self._select_tracking_mode(self._tracking_sprint_profile if selected.movement.sprint
                else self._tracking_walk_profile)
            mode_pending = evaluate_ground_mode(self.mode_profile, frame.body) is ModeReadiness.PENDING
            self.state = FixedRouteState.RUNNING
            return self._goal_motion_decision(started, selected.movement, 'goal_motion_tracking',
                preview_missing, mode_confirmation=mode_pending)
        missing = tuple(cell for candidate in candidates for cell in candidate.missing)
        if missing:
            self.state = FixedRouteState.NEEDS_INFORMATION
            return self._decision(started, MovementV1(), 'local_motion_requires_information', missing)
        if any(candidate.unsupported for candidate in candidates):
            self.state = FixedRouteState.UNSUPPORTED
            return self._decision(started, MovementV1(), 'local_geometry_unsupported')
        self.state = FixedRouteState.BLOCKED
        return self._decision(started, MovementV1(), 'no_safe_ground_candidate')

    def _goal_motion_score(self, movement: MovementV1, x: float, z: float) -> float:
        projection = self._geometry.project_current(x, z)
        error = self._goal_motion_reference_progress-projection.progress
        lateral = projection.distance*_CROSS_TRACK_SCORE_WEIGHT
        score = abs(error)*2.+lateral
        self._goal_motion_errors[movement] = error
        previous = self._goal_motion_scores.get(movement, {})
        self._goal_motion_scores[movement] = dict(
            movement=dict(forward=movement.forward, strafe=movement.strafe), e=error,
            mode='sprint' if movement.sprint else 'walk',
            lateral_penalty=lateral, safety_passed=previous.get('safety_passed'),
            score=previous.get('score'), validated=previous.get('validated', False),
            lower_bound_score=score)
        return score

    def _record_goal_motion_candidate(self, candidate: _Candidate) -> None:
        if self._goal_motion_reference_progress is None:
            return
        row = self._goal_motion_scores.get(candidate.movement)
        if row is not None:
            row.update(validated=True, safety_passed=not (
                candidate.blocked or candidate.unsupported or candidate.missing),
                score=candidate.score if math.isfinite(candidate.score) else None)

    def _goal_motion_decision(self, started: int, movement: MovementV1, reason: str,
                              missing: tuple[BlockPos, ...] = (), *,
                              scoring_movement: MovementV1 | None = None,
                              **options) -> FixedRouteDecision:
        scoring = movement if scoring_movement is None else scoring_movement
        if self._goal_motion_reference_progress is None:
            return self._decision(started, movement, reason, missing, **options)
        error = self._goal_motion_errors[scoring]
        stable = (scoring == MovementV1() and error <= .25
                  and not self._goal_motion_endpoint_wait)
        self._goal_motion_stable = stable
        if stable:
            self._no_progress_frames = 0
            self._stall_detected = False
        return self._decision(started, movement,
            'goal_motion_neutral' if scoring == MovementV1() else 'goal_motion_tracking', missing,
            goal_motion_error_blocks=error, goal_motion_neutral=stable, **options)

    def sync_takeoff_approach_state(self) -> SyncTakeoffApproachState:
        """Read the existing controller state without duplicating its latch."""
        if self._sync_takeoff_target is None:
            return SyncTakeoffApproachState.NOT_ACTIVE
        if self.state is FixedRouteState.BLOCKED:
            return SyncTakeoffApproachState.BLOCKED
        if self._sync_takeoff_stopped:
            return SyncTakeoffApproachState.STOPPED
        return SyncTakeoffApproachState.APPROACHING

    def remaining_ground_length(self, frame: NavigationFrame, *,
                                include_cross_track: bool = True) -> float:
        """Query current geometric distance without advancing route progress."""
        if self._traversal_plan is not None:
            from mc2p.motion_nav.exploration_route import RouteProjection

            points = self._traversal_plan.route.points[max(0, self._segment_index - 1):]
            geometry = RouteProjection(tuple((point.x, point.y, point.z) for point in points))
            projected = geometry.project(frame.body.position)
            if projected is None:
                return 0.
            distance, _, _, progress = projected
            remaining = geometry.distances[-1] - progress
            return remaining + distance if include_cross_track else remaining
        x, _, z = frame.body.position
        projection = self._geometry.project(
            x, z, self._progress, self._segment_index,
            self.config.maximum_cross_track_blocks,
            prefer_next_segment=self._no_progress_frames >= 3)
        along = max(0., self._geometry.total_length - max(self._progress, projection.progress))
        return along + projection.distance if include_cross_track else along

    def ground_traversal_ready_for_direct(self, frame: NavigationFrame) -> bool:
        plan = self._traversal_plan
        return (plan is not None and bool(plan.drop_landing)
                and self._traversal_confirmed_landings == len(plan.drop_landing)
                and frame.body.is_on_ground
                and all(abs(point.y - frame.body.position[1]) <= .10
                        for point in self._geometry.points[self._segment_index + 1:]))

    def ground_traversal_owns_landing(self, frame: NavigationFrame) -> bool:
        """Return whether a verified drop traversal has begun leaving the ledge with its proof intact."""
        plan = self._traversal_plan
        if (plan is None or not plan.drop_landing
                or self._traversal_confirmed_landings >= len(plan.drop_landing)
                or self._traversal_replan_pending
                or self._cancel_requested
                or self.state not in {FixedRouteState.RUNNING, FixedRouteState.BRAKING}
                or frame.body.pose != "standing"
                or not frame.world._is_current()):
            return False
        changed = set(frame.changed_cells).intersection(plan.dependencies)
        if any(not plan.preserves_snow_foundation(frame.world, cell) for cell in changed):
            return False
        state = self._traversal_physics_state(frame, None)
        if state is None or not inside_ground_traversal_corridor(state, plan.corridor):
            return False
        drop_index, _ = plan.drop_landing[self._traversal_confirmed_landings]
        landing_point = plan.route.points[drop_index]
        departure_point = plan.route.points[drop_index - 1]
        if frame.body.is_on_ground:
            if (abs(frame.body.position[1] - landing_point.y) <= .10
                    or plan.matches_drop_landing(state, drop_index)):
                return False
            if abs(frame.body.position[1] - departure_point.y) > .10:
                return False
            if math.hypot(frame.body.position[0] - landing_point.x,
                          frame.body.position[2] - landing_point.z) > 1.6:
                return False
            support = query_support(frame.body.body_box, frame.world)
            return (support.status is not QueryStatus.FEASIBLE
                    or support.support_fraction < .5)
        return state.position[1] > landing_point.y - .10

    def start(
        self, route: FixedRoute, frame: NavigationFrame, *,
        traversal_plan: GroundTraversalPlan | None = None,
        continuation: MotionContinuationRequirement | None = None,
    ) -> None:
        from mc2p.motion_nav.ground_traversal import GroundTraversalPlan
        if type(route) is not FixedRoute or type(frame) is not NavigationFrame:
            raise ContractViolation("starting fixed route requires a route and navigation frame")
        if route.execution_contract is not None:
            if route.execution_contract.profile_id != self.profile.profile_id:
                raise ContractViolation("fixed route execution profile does not match controller")
            from mc2p.motion_nav.actions.registry import ACTION_REGISTRY
            from mc2p.motion_nav.action_route import WalkSegment
            spec = ACTION_REGISTRY.for_type(WalkSegment)
            if not spec.allows_completion_execution(traversal_plan, self.mode_profile):
                raise ContractViolation("completion region requires ordinary fixed ground execution")
        if traversal_plan is None and any(
                abs(b.y - a.y) > .6 + _EPSILON for a, b in zip(route.points, route.points[1:])):
            raise ContractViolation(
                "varying-height fixed route requires a traversal proof"
            )
        if (traversal_plan is not None
                and (type(traversal_plan) is not GroundTraversalPlan
                     or (not traversal_plan.surface_node_path
                         and route.points[-len(traversal_plan.route.points):]
                         != traversal_plan.route.points))):
            raise ContractViolation(
                "fixed route traversal proof does not match the route"
            )
        if continuation is not None and type(continuation) is not MotionContinuationRequirement:
            raise ContractViolation("fixed route continuation must be typed")
        if traversal_plan is not None and traversal_plan.continuation != continuation:
            raise ContractViolation("fixed route continuation must match its new traversal proof")
        if self.state not in {
            FixedRouteState.IDLE, FixedRouteState.CANCELLED, FixedRouteState.SUCCEEDED,
            FixedRouteState.INPUT_LOST, FixedRouteState.FAILED, FixedRouteState.UNSUPPORTED,
        }:
            raise ContractViolation("fixed route controller is already active")
        geometry = _RouteGeometry(route)
        if (self._successor_route is not None
                and self._successor_route.points[0] != geometry.goal):
            raise ContractViolation("ground successor must share the ground endpoint")
        handoff_scoring_geometry = None
        if self._handoff_route is not None:
            if self._handoff_route.points[0] != geometry.goal:
                raise ContractViolation("Sprint scoring continuation must share the ground endpoint")
            points = list(geometry.points)
            if len(points) >= 2:
                first, last = points[-2:]
                dx, dz = last.x - first.x, last.z - first.z
                length = math.hypot(dx, dz)
                if length > _EPSILON:
                    dx, dz = dx / length, dz / length
                    for point in self._handoff_route.points[1:]:
                        previous = points[-1]
                        along = (point.x - previous.x) * dx + (point.z - previous.z) * dz
                        across = -(point.x - previous.x) * dz + (point.z - previous.z) * dx
                        if (abs(point.y - previous.y) > .6 + _EPSILON or abs(across) > _EPSILON
                                or along <= _EPSILON):
                            break
                        points.append(point)
                    if len(points) > len(geometry.points):
                        handoff_scoring_geometry = _RouteGeometry(FixedRoute(
                            f"{route.route_id}-handoff-score", tuple(points)))
        self._route = route
        self._geometry = geometry
        self._varying_height = (max(point.y for point in geometry.points)
                                - min(point.y for point in geometry.points) > 1.e-6)
        self._handoff_scoring_geometry = handoff_scoring_geometry
        self._session = frame.session
        self._last_sequence = None
        self._edge_escape = None
        self._progress = 0.0
        self._cross_track = 0.0
        self._cancel_requested = False
        self._previous_movement = MovementV1()
        self._handoff_target_hint = None
        self._sync_takeoff_target = None
        self._sync_takeoff_direction = None
        self._sync_takeoff_stopped = False
        self._progress_anchor = 0.0
        self._no_progress_frames = 0
        self._stall_detected = False
        self._segment_index = 0
        self._mode_pending_frames = 0
        self._mode_confirmation_sequence = None
        self._geometric_support_frames = 0
        self._traversal_plan = traversal_plan
        self._traversal_tick_index = 0
        self._traversal_replan_pending = False
        self.flat_knockback = None
        self.flat_knockback_rejection = None
        self._traversal_confirmed_landings = 0
        self._traversal_departure_height = None
        self._continuation = continuation
        self.state = FixedRouteState.RUNNING

    def set_handoff_target(self, target: GroundHandoffTarget | None) -> None:
        """Guide tracking toward a conditional entry; never authorize an action."""
        if target is not None and type(target) is not GroundHandoffTarget:
            raise ContractViolation("ground handoff target must be typed")
        self._handoff_target_hint = target

    def set_sync_takeoff_approach(self, target: tuple[float, float],
                                  direction: tuple[int, int]) -> None:
        """Arm an approach; extend tracking only on the final Walk segment."""
        if self._sync_takeoff_target == target:
            return
        if self._geometry is None or self._route is None:
            raise ContractViolation("sync approach requires a started route")
        self._sync_takeoff_target = target
        self._sync_takeoff_direction = direction

    def _sync_takeoff_approach_active(self) -> bool:
        """An armed target changes Walk semantics only after its final leg begins."""
        return (self._sync_takeoff_target is not None
                and self._geometry.points != self._route.points)

    def _enter_sync_takeoff_approach(self) -> None:
        if (self._sync_takeoff_target is None
                or self._sync_takeoff_approach_active()):
            return
        # Use the existing projection's segment index, with no new proximity
        # threshold. Ignore repeated endpoint points when finding the last leg.
        final_segment = next((index for index in reversed(range(len(self._geometry.lengths)))
                              if self._geometry.lengths[index] > _EPSILON), None)
        if final_segment is None or self._segment_index < final_segment:
            return
        last = self._geometry.goal
        target = self._sync_takeoff_target
        self._geometry = _RouteGeometry(FixedRoute(self._route.route_id,
            (*self._geometry.points[:final_segment + 2],
             RoutePoint(target[0], last.y, target[1]))))

    def _sync_takeoff_advances(self, candidate: _Candidate, body: PlanarBodyState,
                               target: tuple[float, float]) -> bool:
        """Measure leased displacement along the air action, including neutral drift."""
        replay = self._ordinary_replays.get(candidate.movement)
        if replay is not None and replay.tracking_end is not None:
            x, _, z = replay.tracking_end.position
        else:
            end = self._prepare_candidate_rollout(
                body, candidate.movement, target, braking=False).tracking_end
            x, z = end.x, end.z
        dx, dz = self._sync_takeoff_direction
        return (x - body.x) * dx + (z - body.z) * dz > _SYNC_TAKEOFF_MINIMUM_PROGRESS_BLOCKS

    def cancel(self) -> None:
        self._edge_escape = None
        if self.flat_knockback is not None:
            self.abort_flat_knockback("flat_knockback_route_cancelled")
        if self.state in {FixedRouteState.RUNNING, FixedRouteState.BRAKING,
                          FixedRouteState.NEEDS_INFORMATION, FixedRouteState.BLOCKED}:
            self._cancel_requested = True
            self.state = FixedRouteState.CANCELLING

    def relaxed_entry_probes(self, frame: NavigationFrame, *,
                             project_progress: bool) -> Iterator[RelaxedEntryProbe]:
        """Roll out the eight non-neutral inputs in order; callers may stop after accepting one."""
        body = self._planar(frame)
        geometry = self._geometry
        vx, _, vz = frame.body.velocity_blocks_per_second
        speed = math.hypot(vx, vz)
        lookahead = min(self.config.lookahead_max_blocks,
            self.config.lookahead_min_blocks + speed*.18)
        projection = geometry.project_forward(body.x, body.z, 0.)
        progress = projection.progress if project_progress else 0.
        target = geometry.point_at(progress + lookahead)
        for forward in (-1, 0, 1):
            for strafe in (-1, 0, 1):
                movement = MovementV1(forward=forward, strafe=strafe)
                if movement == MovementV1():
                    continue
                # A rejected candidate must not extend the accepted proof.
                query_cache = WorldQueryCache(frame.world)
                rollout = self._prepare_candidate_rollout(body, movement, target, braking=False)
                checked = self._evaluate_candidate(frame, body, movement, target,
                    braking=False, query_cache=query_cache, rollout=rollout)
                touched_cells = tuple(sorted(query_cache.touched_cells))
                end = rollout.tracking_end
                approach_gain = (math.hypot(body.x-target[0], body.z-target[1])
                                 - math.hypot(end.x-target[0], end.z-target[1]))
                yield RelaxedEntryProbe(movement, checked.relaxed_eligible, checked.blocked,
                    checked.unsupported, bool(checked.missing), checked.progress_gain,
                    approach_gain, touched_cells)

    @staticmethod
    def _planar(frame: NavigationFrame) -> PlanarBodyState:
        body = frame.body
        return PlanarBodyState(
            body.position[0], body.position[2],
            body.velocity_blocks_per_second[0], body.velocity_blocks_per_second[2],
            body.yaw_radians, body.is_using_item,
        )

    def _lookahead_distance(self, speed: float) -> float:
        return min(self.config.lookahead_max_blocks,
                   self.config.lookahead_min_blocks + speed * 0.18)

    def _tracking_target(self, frame: NavigationFrame) -> tuple[float, float]:
        """Read this frame's ordinary tracking target without advancing state."""
        body = self._planar(frame)
        projection = self._geometry.project(
            body.x, body.z, self._progress, self._segment_index,
            self.config.maximum_cross_track_blocks,
            prefer_next_segment=self._no_progress_frames >= 3,
        )
        progress = max(self._progress, projection.progress)
        return self._geometry.point_at(progress + self._lookahead_distance(
            math.hypot(body.velocity_x, body.velocity_z)))

    def _decision(self, started: int, movement: MovementV1, reason: str,
                  missing: tuple[BlockPos, ...] = (), *,
                  handoff_disposition: GroundHandoffDisposition | None = None,
                  apply_ground_mode: bool = True,
                  movement_yaw_radians: float | None = None,
                  input_lease_ticks: int | None = None,
                  mode_confirmation: bool = False,
                  goal_motion_error_blocks: float | None = None,
                  goal_motion_neutral: bool = False) -> FixedRouteDecision:
        if self._goal_motion_reference_progress is not None and goal_motion_error_blocks is None:
            goal_motion_error_blocks = self._goal_motion_errors.get(movement)
        if (apply_ground_mode and self.mode_profile is not None
                and not (self.mode_profile.mode is MovementMode.SPRINT
                         and self.state in {
                             FixedRouteState.BRAKING, FixedRouteState.CANCELLING,
                         })
                and self.state not in {
                    FixedRouteState.CANCELLED, FixedRouteState.SUCCEEDED,
                    FixedRouteState.INPUT_LOST, FixedRouteState.FAILED,
                    FixedRouteState.UNSUPPORTED,
                }):
            movement = movement_for_ground_mode(self.mode_profile, movement)
        material_proof = self._material_proofs.get(movement)
        if (self._subblock_frame is not None and not self._traversal_replan_pending
                and self.state is not FixedRouteState.NEEDS_REPLAN
                and movement_yaw_radians is None):
            ticks = self._frame_lease_ticks if input_lease_ticks is None else input_lease_ticks
            result, input_lease_ticks = self._subblock_input(movement, ticks)
            material_proof = result.material_proof
            if result.status is not QueryStatus.FEASIBLE:
                context = self._subblock_frame
                if not context.frame.body.is_on_ground:
                    return self._ground_deviation(
                        context.frame, started, "ordinary_ground_state_lost", context.recovery_state,
                        remaining_damage_points=context.remaining_damage_points,
                        preferred_supports=context.preferred_supports,
                    )
                self.state = (FixedRouteState.NEEDS_INFORMATION if result.missing_cells
                              else FixedRouteState.BLOCKED)
                missing = (*missing, *result.missing_cells)
                reason = result.reason
                movement = MovementV1()
        elif (self._level_material_frame is not None
                and self.state in {FixedRouteState.RUNNING, FixedRouteState.BRAKING,
                                   FixedRouteState.CANCELLING}):
            ticks = self._frame_lease_ticks if input_lease_ticks is None else input_lease_ticks
            result = self._authorize_level_material(movement, ticks)
            if result is not None:
                material_proof = result.material_proof
                if material_proof is None:
                    if result.missing_cells:
                        self.state = FixedRouteState.NEEDS_INFORMATION
                        missing = (*missing, *result.missing_cells)
                    neutral = MovementV1()
                    if movement != neutral:
                        brake = self._authorize_level_material(neutral, 1)
                        if brake is not None:
                            material_proof = brake.material_proof
                    movement = neutral
                    reason = result.reason
        if material_proof is not None:
            input_lease_ticks = material_proof.control_ticks
        self._previous_movement = movement
        self._mode_confirmation_sequence = self._last_sequence if mode_confirmation else None
        if handoff_disposition is None:
            handoff_disposition = (
                GroundHandoffDisposition.REJECTED
                if self._handoff_target_hint is not None
                else GroundHandoffDisposition.NOT_REQUESTED
            )
        diagnostic = (dict(
            goal_motion_error_blocks=goal_motion_error_blocks,
            goal_motion_neutral=goal_motion_neutral,
            goal_motion_endpoint_wait=self._goal_motion_endpoint_wait,
            goal_motion_endpoint_wait_reason=(
                'coverage_resubmit_pending' if self._goal_motion_resubmit_pending else 'coverage_short')
                if self._goal_motion_endpoint_wait else None,
            goal_motion_candidate_scores=tuple(self._goal_motion_scores.values()),
            goal_motion_candidates_validated=sum(row['validated'] for row in self._goal_motion_scores.values()),
            goal_motion_expired=self._goal_motion_expired,
            goal_motion_desired_mode='sprint' if movement.sprint else 'walk',
            goal_motion_actual_sprinting=self._goal_motion_actual_sprinting,
            goal_motion_sprint_available=bool(self.goal_motion_sprint_state
                and self.goal_motion_sprint_state.available),
            goal_motion_sprint_change_reason=(None if self.goal_motion_sprint_state is None
                else self.goal_motion_sprint_state.change_reason),
            goal_motion_sprint_changed=self._goal_motion_sprint_changed,
            goal_motion_sprint_endpoint_veto=self._goal_motion_sprint_endpoint_veto,
            goal_motion_formal_rollouts=self._full_candidates + self._goal_motion_traversal_rollouts,
            goal_motion_frame_kind=('upshift' if movement.sprint and not self._goal_motion_actual_sprinting
                else 'downshift' if not movement.sprint and self._goal_motion_actual_sprinting
                else 'ordinary' if self._goal_motion_reference_progress is None
                else 'sprint_available' if self.goal_motion_sprint_state
                    and self.goal_motion_sprint_state.available else 'walk_tracking'),
        ) if self._goal_motion is not None else {})
        decision_type = GoalMotionFixedRouteDecision if diagnostic else FixedRouteDecision
        return decision_type(
            self.state, movement, self._progress, self._cross_track,
            tuple(sorted(set(missing))), time.perf_counter_ns() - started,
            self._frame_lease_ticks if input_lease_ticks is None else input_lease_ticks,
            reason, handoff_disposition,
            self._full_candidates, self._physics_steps, movement_yaw_radians,
            material_proof=material_proof, **diagnostic,
        )

    def _recovery_decision(
        self, frame: NavigationFrame, started: int, reason: str,
        physics_state: PhysicsState | None, *,
        remaining_damage_points: float,
        preferred_supports: frozenset[BlockPos],
    ) -> FixedRouteDecision:
        """Use only the first input freshly checked from this observation."""
        state = physics_state
        if state is None and self._traversal_plan is not None:
            state = self._traversal_physics_state(frame, None)
        movement, yaw = MovementV1(), None
        if state is not None and frame.body.health_points is not None:
            from mc2p.motion_nav.recovery import recovery_tick_input

            movement, yaw, _ = recovery_tick_input(
                state, frame.world, remaining_damage_points=remaining_damage_points,
                current_health_points=frame.body.health_points,
                preferred_supports=preferred_supports,
            )
            # A route-entry look may already have been prepared by the
            # adapter. Recovery must retain the actual yaw when no turn is
            # requested, rather than inherit that stale route preference.
            if yaw is None:
                yaw = state.yaw_radians
        return self._decision(
            started, movement, reason, apply_ground_mode=False,
            movement_yaw_radians=yaw, input_lease_ticks=1,
        )

    def _prepared_handoff_movement(self, frame: NavigationFrame) -> MovementV1 | None:
        """Accept the original projected input, without changing its yaw or mode."""
        hint = self._handoff_target_hint
        tick = frame.body.movement_tick_id
        if hint is None or tick is None or self._cancel_requested:
            return None
        index = tick + 1 - hint.first_tick
        if index < 0 or tick + 1 > hint.latest_tick:
            return None
        mode = self.mode_profile.mode if self.mode_profile is not None else MovementMode.WALK
        if (observed_ground_mode(frame.body) is not mode
                or (hint.mode is not None and hint.mode is not mode)):
            return None
        if hint.movement_yaws_radians:
            yaw = hint.movement_yaws_radians[min(index, len(hint.movements) - 1)]
            delta = (frame.body.yaw_radians - yaw + math.pi) % (2.0 * math.pi) - math.pi
            if abs(delta) > 1.0e-7:
                return None
        movement = hint.movements[index] if index < len(hint.movements) else MovementV1()
        if movement.jump:
            return None
        if (self.mode_profile is not None
                and movement_for_ground_mode(self.mode_profile, movement) != movement):
            return None
        return movement

    def _continuation_projection(self, projection: _Projection, x: float, z: float) -> _Projection:
        if self._continuation is None:
            return projection
        assert self._geometry is not None
        return self._geometry.continuation_projection(
            projection, x, z, self._continuation, self._progress,
            self._segment_index, self.config.endpoint_tolerance_blocks,
        )

    @staticmethod
    def _axis(value: float) -> int:
        if abs(value) < 0.35:
            return 0
        return 1 if value > 0 else -1

    def _traversal_movement(self, frame: NavigationFrame, index: int) -> MovementV1:
        assert self._traversal_plan is not None
        sampled = self._traversal_plan.inputs[index]
        sine = math.sin(sampled.movement_yaw_radians)
        cosine = math.cos(sampled.movement_yaw_radians)
        direction_x = sampled.strafe * cosine - sampled.forward * sine
        direction_z = sampled.forward * cosine + sampled.strafe * sine
        control = world_direction_control(
            direction_x, direction_z, frame.body.yaw_radians,
        )
        return MovementV1(
            forward=self._axis(control.forward),
            strafe=self._axis(-control.strafe),
            jump=sampled.jump,
            sneak=sampled.sneak,
            sprint=sampled.sprint,
        )

    def _traversal_physics_state(
        self, frame: NavigationFrame, provided: PhysicsState | None,
    ) -> PhysicsState | None:
        assert self._traversal_plan is not None
        if provided is not None:
            if (type(provided) is not PhysicsState
                    or provided.session != frame.session):
                raise ContractViolation(
                    "ground traversal physics state belongs to another frame"
                )
            return provided
        template = self._traversal_plan.trajectory[0]
        built = build_physics_state(
            frame, JAVA_1_21_RULESET, {
                "jumping_cooldown_ticks": template.jumping_cooldown_ticks,
                "movement_speed_attribute": template.movement_speed_attribute,
                "step_height_blocks": template.step_height_blocks,
                "gravity_attribute": template.gravity_attribute,
                "jump_strength_attribute": template.jump_strength_attribute,
            },
        )
        return built.state if built.status is StateBuildStatus.READY else None

    def _pending_traversal_drop_index(self, state: PhysicsState) -> int | None:
        """Keep grounded tracking aimed at the next unconfirmed drop landing."""
        plan = self._traversal_plan
        if (plan is None or self._geometry is None
                or self._traversal_confirmed_landings >= len(plan.drop_landing)
                or not state.on_ground):
            return None
        plan_index, _ = plan.drop_landing[self._traversal_confirmed_landings]
        plan_points = plan.route.points
        geom_points = self._geometry.points
        offset = len(geom_points) - len(plan_points)
        if offset >= 0 and geom_points[offset:] == plan_points:
            geom_index = plan_index + offset
        else:
            target_point = plan_points[plan_index]
            geom_index = next(
                (i for i, point in enumerate(geom_points)
                 if math.dist((point.x, point.y, point.z),
                              (target_point.x, target_point.y, target_point.z)) <= _EPSILON),
                None,
            )
        if geom_index is None or geom_index < 1:
            return None
        if state.position[1] <= geom_points[geom_index].y + 0.15:
            return None
        return geom_index

    def _verified_traversal_movement(
        self,
        frame: NavigationFrame,
        state: PhysicsState,
        target: tuple[float, float],
        *,
        braking: bool,
        max_segment_index: int | None = None,
    ) -> tuple[MovementV1 | None, tuple[BlockPos, ...], bool]:
        """Choose one command from the current state inside the proven corridor."""
        assert self._traversal_plan is not None
        if not braking and self._mixed_goal_motion_tracking(frame):
            return self._goal_motion_traversal_movement(frame, state, target)
        body = self._planar(frame)
        rollouts = sorted(
            (self._prepare_candidate_rollout(
                body, movement, target, braking=braking,
                max_segment_index=max_segment_index,
            ) for movement in _MOVEMENTS),
            key=self._rollout_key,
        )
        missing: set[BlockPos] = set()
        saw_unsupported = False
        motion_scores = {} if self._goal_motion_reference_progress is not None else None
        speed = math.hypot(
            state.velocity_blocks_per_tick[0],
            state.velocity_blocks_per_tick[2],
        ) * 20.0
        forbid_stationary_neutral = (
            not braking and motion_scores is None and state.on_ground
            and speed <= self.config.stopped_speed_blocks_per_second
        )
        # Air drag and landing friction differ from the planar ground model.
        # Rank the proved stop of each full lease on the final descent.
        stop_positions = {} if (braking and not state.on_ground
            and self._traversal_plan.drop_landing
            and self._walk_entry_window() is None
            and self.config.handoff_speed_blocks_per_second is None) else None
        safe_movements = []
        for rollout in rollouts:
            if forbid_stationary_neutral and rollout.movement == MovementV1():
                continue
            if rollout.unsupported or rollout.cross_track_blocked:
                if motion_scores is not None:
                    self._record_goal_motion_candidate(_Candidate(rollout.movement,
                        math.inf, (), True, rollout.unsupported, rollout.progress_gain))
                continue
            safe, candidate_missing, unsupported = self._traversal_movement_safety(
                frame, state, rollout.movement, motion_scores=motion_scores,
                stop_positions=stop_positions,
            )
            missing.update(candidate_missing)
            saw_unsupported = saw_unsupported or unsupported
            if motion_scores is not None:
                score = motion_scores.get(rollout.movement, rollout.base_score)
                self._record_goal_motion_candidate(_Candidate(rollout.movement,
                    score, candidate_missing, not safe, unsupported, rollout.progress_gain))
            if safe:
                if motion_scores is None and stop_positions is None:
                    return rollout.movement, tuple(sorted(missing)), saw_unsupported
                safe_movements.append(rollout.movement)
        if safe_movements:
            if stop_positions is not None:
                selected = min(safe_movements, key=lambda m: math.dist(stop_positions[m], target))
                return selected, tuple(sorted(missing)), saw_unsupported
            neutral = MovementV1()
            selected = (neutral if neutral in safe_movements
                        and abs(self._goal_motion_errors[neutral]) <= .25 else
                        min(safe_movements, key=lambda m: (motion_scores[m], m.forward, m.strafe)))
            return selected, tuple(sorted(missing)), saw_unsupported
        return None, tuple(sorted(missing)), saw_unsupported

    def _goal_motion_traversal_movement(self, frame, state, target):
        ordered = self._goal_motion_ranked_rollouts(self._planar(frame), target)
        original_mode, original_profile = self.mode_profile, self.profile
        evaluated, missing = {}, set()
        saw_unsupported = False

        def evaluate(mode, rollout):
            nonlocal saw_unsupported
            candidate = evaluated.get(rollout.movement)
            if candidate is None:
                self.mode_profile, self.profile = mode, mode.motion
                scores = {}
                safe, candidate_missing, unsupported = self._traversal_movement_safety(
                    frame, state, rollout.movement, motion_scores=scores)
                missing.update(candidate_missing)
                saw_unsupported = saw_unsupported or unsupported
                candidate = _Candidate(rollout.movement, scores.get(rollout.movement, rollout.base_score),
                    candidate_missing, not safe, unsupported, rollout.progress_gain)
                self._record_goal_motion_candidate(candidate)
                evaluated[rollout.movement] = candidate
            return candidate

        def usable(candidate):
            return (not candidate.blocked and not candidate.unsupported and not candidate.missing
                and self._goal_motion_candidate_allowed(candidate))

        selected = None
        try:
            if not self._fast_goal_motion_tracking():
                neutral_mode, neutral_rollout = next(item for item in ordered
                    if item[1].movement == MovementV1())
                neutral = evaluate(neutral_mode, neutral_rollout)
                if usable(neutral) and abs(self._goal_motion_errors[MovementV1()]) <= .25:
                    selected = neutral
            if selected is None:
                for mode, rollout in ordered:
                    if not self._goal_motion_candidate_allowed(_Candidate(rollout.movement,
                            rollout.base_score, (), False, False, rollout.progress_gain)):
                        continue
                    candidate = evaluate(mode, rollout)
                    if usable(candidate):
                        selected = candidate
                        break
        finally:
            self.mode_profile, self.profile = original_mode, original_profile
        if selected is None:
            return None, tuple(sorted(missing)), saw_unsupported
        self._select_tracking_mode(self._tracking_sprint_profile if selected.movement.sprint
            else self._tracking_walk_profile)
        return selected.movement, tuple(sorted(missing)), saw_unsupported

    def _traversal_movement_safety(
        self, frame: NavigationFrame, state: PhysicsState, movement: MovementV1,
        *, motion_scores: dict[MovementV1, float] | None = None,
        stop_positions: dict[MovementV1, tuple[float, float]] | None = None,
    ) -> tuple[bool, tuple[BlockPos, ...], bool]:
        """Prove the actual lease and every remaining neutral drift tick."""
        assert self._traversal_plan is not None
        if self._goal_motion_reference_progress is not None:
            self._goal_motion_traversal_rollouts += 1
        world = PhysicsWorldView(frame.world, JAVA_1_21_RULESET)
        allow_thin_snow = (not self._traversal_plan.drop_landing and self._continuation is None
                           and self._sync_takeoff_target is None
                           and _matches_observed_ground_state(frame, state))
        simulated = state
        commands = ((movement,) * self._frame_lease_ticks
                    + (MovementV1(),) * self.config.maximum_recovery_ticks)
        for command_index, command in enumerate(commands):
            if (command_index == self._frame_lease_ticks
                    and self._continuation is not None
                    and self._continuation.accepts(state)):
                from mc2p.motion_nav.ground_traversal import (
                    GroundTraversalStatus, verify_ground_continuation_stop_tail,
                )
                status, _, _, missing = verify_ground_continuation_stop_tail(
                    simulated, world, self._traversal_plan.corridor, self._continuation,
                )
                return (status is GroundTraversalStatus.VERIFIED, missing,
                        status is GroundTraversalStatus.UNSUPPORTED)
            if (command_index >= self._frame_lease_ticks and simulated.on_ground
                    and math.hypot(simulated.velocity_blocks_per_tick[0],
                                   simulated.velocity_blocks_per_tick[2]) <= _EPSILON):
                break
            projected = project_movement_command(simulated, command)
            if projected.status is not ProjectionStatus.READY:
                return False, (), True
            assert projected.tick_input is not None
            calculated = physics_step(simulated, projected.tick_input, world, JAVA_1_21_RULESET)
            if calculated.status is CalculationStatus.NEEDS_WORLD:
                if allow_thin_snow and any(
                        thin_snow_foundation(frame.world, cell) is not None
                        for cell in calculated.missing_cells):
                    return self._traversal_material_safety(
                        state, movement, world, motion_scores=motion_scores, allow_thin_snow=True)
                if (calculated.missing_material_cells and not self._traversal_plan.drop_landing
                        and not (self._continuation is not None and self._continuation.accepts(state))):
                    return self._traversal_material_safety(
                        state, movement, world, motion_scores=motion_scores,
                        allow_thin_snow=allow_thin_snow,
                    )
                return False, calculated.missing_cells, False
            if calculated.status is not CalculationStatus.OK:
                return False, (), calculated.status is CalculationStatus.UNSUPPORTED
            assert calculated.next_state is not None
            if (landing_damage_points(simulated, calculated.next_state) > 0.
                    or not self._traversal_plan.preserves_drop_landing(simulated, calculated.next_state)):
                return False, (), False
            simulated = calculated.next_state
            if command_index == 0 and motion_scores is not None:
                motion_scores[movement] = self._goal_motion_score(
                    movement, simulated.position[0], simulated.position[2])
            if (motion_scores is not None
                    and self._beyond_goal(simulated.position[0], simulated.position[2])):
                if movement.sprint:
                    self._goal_motion_sprint_endpoint_veto = True
                return False, (), False
            if not inside_ground_traversal_corridor(simulated, self._traversal_plan.corridor):
                return False, (), False
        stopped = (simulated.on_ground
                   and math.hypot(simulated.velocity_blocks_per_tick[0],
                                  simulated.velocity_blocks_per_tick[2]) <= _EPSILON)
        if stopped and stop_positions is not None:
            stop_positions[movement] = simulated.position[0], simulated.position[2]
        return stopped, (), False

    def _traversal_material_safety(
        self, state: PhysicsState, movement: MovementV1, world: PhysicsWorldView, *,
        motion_scores: dict[MovementV1, float] | None, allow_thin_snow: bool = False,
    ) -> tuple[bool, tuple[BlockPos, ...], bool]:
        assert self._traversal_plan is not None
        command = (movement if self.mode_profile is None
                   or self.state is FixedRouteState.CANCELLING
                   else movement_for_ground_mode(self.mode_profile, movement))

        foundations = (_thin_snow_motion_foundations(
            state, command, world._world, self._frame_lease_ticks) if allow_thin_snow else ())
        result = self._material_route_proof(
            state, command, world, self._traversal_plan.corridor,
            self._frame_lease_ticks, limit_goal=motion_scores is not None,
            thin_snow_foundations=foundations)
        self._physics_steps += result.physics_steps
        if result.material_proof is None:
            return False, result.missing_cells, result.status is QueryStatus.UNSUPPORTED
        self._material_proofs[command] = result.material_proof
        if motion_scores is not None:
            first = result.trajectory[1]
            motion_scores[movement] = self._goal_motion_score(
                movement, first.position[0], first.position[2])
        return True, (), False

    def _material_route_proof(self, state, command, world, corridor, ticks, *, limit_goal,
                              thin_snow_foundations=(), on_time_proof=None,
                              prior_state=None, prior_movements=()):
        def allows_transition(previous, outcome):
            return (landing_damage_points(previous, outcome) == 0.
                    and inside_ground_traversal_corridor(outcome, corridor)
                    and (not limit_goal or not self._beyond_goal(
                        outcome.position[0], outcome.position[2])))

        contract = self._route.execution_contract
        intermediate = (not limit_goal and self._continuation is None
                        and self.config.handoff_entry_window is None
                        and (contract is None or contract.completion_region is None))

        def allows_bounds(minimum, maximum):
            release_corridor = (self._prefix_neutral_corridor(corridor, minimum, maximum)
                                if intermediate else corridor)
            if not _covers_material_foot_extent(release_corridor, minimum, maximum):
                return False
            return (not limit_goal or all(not self._beyond_goal(x, z)
                    for x in (minimum[0], maximum[0]) for z in (minimum[2], maximum[2])))

        proof_steps = 0
        leases = (ticks,) if on_time_proof is not None else range(min(2, ticks), 0, -1)
        for lease_ticks in leases:
            result = verify_ground_material_window(
                state, command, world, control_ticks=lease_ticks, profile=self.profile,
                allows_transition=allows_transition, allows_bounds=allows_bounds,
                thin_snow_foundations=thin_snow_foundations, on_time_proof=on_time_proof,
                prior_state=prior_state, prior_movements=prior_movements)
            proof_steps += result.physics_steps
            if result.material_proof is not None:
                break
        return replace(result, physics_steps=proof_steps)

    def _prefix_neutral_corridor(self, corridor, minimum, maximum):
        """An intermediate known prefix can share its tangent with a safe stop."""
        if not corridor or len(self._geometry.points) < 2:
            return corridor
        before, last = self._geometry.points[-2:]
        dx, dz = last.x - before.x, last.z - before.z
        box = corridor[-1]
        if abs(dx) <= 1.e-6 and dz != 0.:
            box = replace(box,
                min_z=min(box.min_z, minimum[2]) if dz < 0. else box.min_z,
                max_z=max(box.max_z, maximum[2]) if dz > 0. else box.max_z)
        elif abs(dz) <= 1.e-6 and dx != 0.:
            box = replace(box,
                min_x=min(box.min_x, minimum[0]) if dx < 0. else box.min_x,
                max_x=max(box.max_x, maximum[0]) if dx > 0. else box.max_x)
        return (*corridor[:-1], box)

    def _level_ground_geometry(self, frame, minimum, maximum, query_cache):
        if self._level_snow_frame is None:
            return frame.world, query_cache
        foundations = thin_snow_foundations_along(
            frame.world, minimum, maximum,
            half_width=(frame.body.body_box.max_x - frame.body.body_box.min_x) / 2.
            + self.config.motion_prediction_margin_blocks,
        )
        if not foundations:
            return frame.world, query_cache
        self._level_material_frame = self._level_snow_frame
        feet_y = frame.body.position[1]
        lowered = frozenset(source.floor_cell for source in foundations
            if source.layers == 1 and source.minimum_feet_y <= feet_y < source.nominal_floor_y)
        world = thin_snow_ground_view(frame.world, foundations, lowered=lowered)
        return world, WorldQueryCache(world)

    def _level_material_inertia(self) -> bool:
        if self._level_material_frame is None:
            return False
        frame, state, cache = self._level_material_frame
        return state is not None and ground_material_maybe_needed(
            state, MovementV1(), PhysicsWorldView(frame.world, JAVA_1_21_RULESET, query_cache=cache), 1)

    def _level_material_corridor(self):
        from mc2p.motion_nav.ground_traversal import _corridor

        route = self._route
        if (self._handoff_scoring_geometry is not None
                and self._goal_motion_reference_progress is None
                and self._continuation is None
                and self.config.handoff_entry_window is None
                and len(self._geometry.points) >= 2):
            level = self._geometry.points[0].y
            extension = None
            for point in self._handoff_scoring_geometry.points[len(self._geometry.points):]:
                if abs(point.y - level) > 1.e-6:
                    break
                extension = point
            if extension is not None:
                route = FixedRoute(
                    f"{route.route_id}-handoff-corridor",
                    (*self._geometry.points[:-1], extension),
                )
        return _corridor(route, self.config.maximum_cross_track_blocks)

    def _authorize_level_material(self, movement, ticks):
        key = movement, ticks
        if key in self._level_material_checks:
            return self._level_material_checks[key]
        frame, state, cache = self._level_material_frame
        result = None
        if state is None:
            result = VerifiedGroundRouteCandidate(QueryStatus.NEEDS_INFORMATION, (), None, 0.,
                (), (), 0, "hidden_material_observed_state_required")
        else:
            world = PhysicsWorldView(frame.world, JAVA_1_21_RULESET, query_cache=cache)
            foundations = (_thin_snow_motion_foundations(state, movement, frame.world, ticks)
                           if self._level_snow_frame is self._level_material_frame else ())
            if foundations or ground_material_maybe_needed(state, movement, world, ticks):
                corridor = self._level_material_corridor()
                result = self._material_route_proof(state, movement, world, corridor, ticks,
                    limit_goal=self._goal_motion_reference_progress is not None,
                    thin_snow_foundations=foundations)
                self._physics_steps += result.physics_steps
                if result.material_proof is not None:
                    self._material_proofs[movement] = result.material_proof
        self._level_material_checks[key] = result
        return result

    def _authorized_level_material_candidate(self, candidate):
        if (self._level_material_frame is None
                or candidate.blocked or candidate.unsupported or candidate.missing):
            return None
        result = self._authorize_level_material(candidate.movement, self._frame_lease_ticks)
        if result is None:
            return None
        score = candidate.score
        if self._goal_motion_reference_progress is not None and result.material_proof is not None:
            first = result.trajectory[1]
            original = self._goal_motion_scores[candidate.movement]['lower_bound_score']
            score += self._goal_motion_score(candidate.movement, first.position[0], first.position[2]) - original
        return replace(candidate, score=score, blocked=result.material_proof is None,
                       unsupported=result.status is QueryStatus.UNSUPPORTED, missing=result.missing_cells)

    def _level_material_tracking_selection(self, selected, candidates, frame, body, target, query_cache):
        def authorize(candidate):
            movement = candidate.movement
            if self.mode_profile is not None:
                movement = movement_for_ground_mode(self.mode_profile, movement)
            return self._authorize_level_material(movement, self._frame_lease_ticks)

        result = authorize(selected)
        if result is None or result.status is not QueryStatus.BLOCKED:
            return selected

        # A geometrically safe winner can prune controls with a safer release.
        # Finish the existing geometry checks before proving the next lease.
        checked = {candidate.movement: candidate for candidate in candidates}
        for movement in _MOVEMENTS:
            if movement not in checked:
                checked[movement] = self._evaluate_candidate(
                    frame, body, movement, target, braking=False, query_cache=query_cache)
        alternatives = sorted((candidate for candidate in checked.values()
            if candidate.movement != selected.movement and candidate.progress_gain > .005
            and not candidate.blocked and not candidate.unsupported and not candidate.missing),
            key=self._candidate_key)
        for candidate in alternatives:
            result = authorize(candidate)
            if result is None or result.material_proof is not None:
                return candidate
        return selected

    def _walk_entry_window(self) -> SegmentEntryWindow | None:
        if self._traversal_plan is not None and self._continuation is not None:
            return self._traversal_plan.exit_window
        return self.config.handoff_entry_window

    def _prepare_subblock_frame(
        self, frame, state, cache, recovery_state, *, reach, remaining_damage_points, preferred_supports,
    ):
        points = self._geometry.points[max(0, self._segment_index - 1):]
        x, y, z = frame.body.position
        successor = self._successor_route
        if (successor is not None and self._varying_height
                and self.mode_profile is not None and self.mode_profile.mode is MovementMode.SPRINT
                and all(abs(point.y - points[-1].y) <= _EPSILON for point in successor.points[1:])):
            geometry = self._geometry
            goal_y = geometry.goal.y
            last_step = next(i for i in range(len(geometry.points) - 2, -1, -1)
                             if abs(geometry.points[i].y - goal_y) > _EPSILON)
            landing_runway = geometry.total_length - geometry.cumulative[last_step + 1]
            if (geometry.points[last_step].y > goal_y
                    and landing_runway <= self.config.endpoint_tolerance_blocks):
                # At a handoff on the landing tread itself, the descending
                # lease retains its own landing corridor until touchdown.
                successor = None
        if successor is not None:
            for point in successor.points[1:]:
                previous = points[-1]
                if (abs(point.y - previous.y) > .6 + _EPSILON
                        or x < min(previous.x, point.x) - reach
                        or x > max(previous.x, point.x) + reach
                        or z < min(previous.z, point.z) - reach
                        or z > max(previous.z, point.z) + reach):
                    break
                points += (point,)
        width = self.config.maximum_cross_track_blocks
        segments = tuple((a, b) for a, b in zip(points, points[1:])
                         if min(a.x, b.x) - reach <= x <= max(a.x, b.x) + reach
                         and min(a.z, b.z) - reach <= z <= max(a.z, b.z) + reach)
        foundations = thin_snow_foundations_along(frame.world,
            (x - reach, y, z - reach), (x + reach, y, z + reach), half_width=0.)
        segments = tuple((a, b, min(a.y, b.y) - (.125 + 1.e-6 if any(
            source.layers == 1
            and min(a.y, b.y) - _EPSILON <= source.nominal_feet_y <= max(a.y, b.y) + _EPSILON
            and min(a.x, b.x) - width <= source.snow_cell[0] + .5 <= max(a.x, b.x) + width
            and min(a.z, b.z) - width <= source.snow_cell[2] + .5 <= max(a.z, b.z) + width
            for source in foundations) else .10), max(a.y, b.y) + .10)
            for a, b in segments)
        # The intersection of the height bands is valid through the entire
        # joined capsule of consecutive collinear legs.
        shared_bands = []
        for index, (a, end, low, high) in enumerate(segments[:-1]):
            dx, dz = end.x - a.x, end.z - a.z
            for start, next_end, next_low, next_high in segments[index + 1:]:
                sx, sz = next_end.x - start.x, next_end.z - start.z
                low, high = max(low, next_low), min(high, next_high)
                if (end != start or low > high or dx * sx + dz * sz <= 0.
                        or abs(dx * sz - dz * sx) > _EPSILON):
                    break
                shared_bands.append((a, next_end, low, high))
                end = next_end
        self._subblock_frame = _SubblockFrame(frame, state, cache, segments + tuple(shared_bands), foundations,
                                              recovery_state, remaining_damage_points, preferred_supports)

    def _subblock_matching_lows(self, minimum, maximum):
        assert self._subblock_frame is not None
        width_squared = (self.config.maximum_cross_track_blocks + _EPSILON) ** 2
        point = minimum == maximum
        for a, b, low, high in self._subblock_frame.segments:
            if minimum[1] < low or maximum[1] > high:
                continue
            dx, dz = b.x - a.x, b.z - a.z
            length_squared = dx * dx + dz * dz
            if length_squared <= _EPSILON:
                continue

            def within(x, z):
                along = min(1., max(0., ((x - a.x) * dx + (z - a.z) * dz) / length_squared))
                return (x - a.x - along * dx) ** 2 + (z - a.z - along * dz) ** 2 <= width_squared

            # The capsule is convex, so all four corner tests cover a rectangle.
            if (within(minimum[0], minimum[2]) if point else
                    all(within(x, z) for x in (minimum[0], maximum[0])
                        for z in (minimum[2], maximum[2]))):
                yield low

    def _subblock_bounds_allow(self, minimum, maximum):
        return next(self._subblock_matching_lows(minimum, maximum), None) is not None

    def _subblock_support_floor(self, position):
        return min(self._subblock_matching_lows(position, position))

    def _spend_subblock_release_step(self) -> bool:
        if self._subblock_release_budget == 0:
            return False
        self._subblock_release_budget -= 1
        return True

    def _verify_subblock_walk(self, command, ticks, foundations, *, on_time_proof=None,
                              prior_state=None, prior_movements=()):
        context = self._subblock_frame
        assert context is not None
        return verified_subblock_walk_candidate(
            context.frame, context.state, command, control_ticks=ticks,
            tail_ticks=self.config.maximum_recovery_ticks,
            minimum_support=self.config.minimum_support_fraction,
            profile=self.profile, query_cache=context.cache,
            allows_position=lambda position: self._subblock_bounds_allow(position, position),
            allows_bounds=self._subblock_bounds_allow,
            support_floor=self._subblock_support_floor,
            thin_snow_foundations=foundations,
            spend_release_step=self._spend_subblock_release_step if on_time_proof is None else None,
            on_time_proof=on_time_proof, prior_state=prior_state, prior_movements=prior_movements,
        )

    def _authorize_subblock_walk(self, command: MovementV1, ticks: int):
        assert self._subblock_frame is not None
        key = command, ticks
        if key not in self._subblock_checks:
            result = self._verify_subblock_walk(command, ticks, self._subblock_frame.foundations)
            self._subblock_checks[key] = result
            self._physics_steps += result.physics_steps
            if result.material_proof is not None:
                self._material_proofs[command] = result.material_proof
        return self._subblock_checks[key]

    def _subblock_input(self, command, ticks):
        requested = self._authorize_subblock_walk(command, ticks)
        if ticks == 2 and requested.status is not QueryStatus.FEASIBLE:
            return self._authorize_subblock_walk(command, 1), 1
        return requested, ticks

    def _walk_finish(
        self, frame: NavigationFrame, body: PlanarBodyState, speed: float,
        *, goal_support: SupportResult | None = None,
        support_world: WorldView | None = None,
        query_cache: WorldQueryCache | None = None,
    ) -> _WalkFinish:
        assert self._geometry is not None and self._route is not None
        goal = self._geometry.goal
        goal_distance = math.hypot(body.x - goal.x, body.z - goal.z)
        completion = (None if self._route.execution_contract is None else
                      self._route.execution_contract.completion_region)
        route_complete = (self._geometry.total_length <= _EPSILON
                          or self._progress >= self._geometry.total_length
                             - self.config.endpoint_tolerance_blocks)
        entry_window = self._walk_entry_window()
        entry_matches = (
            body_fits_segment_entry(entry_window, frame.body, observed_ground_mode(frame.body))
            if entry_window is not None else None
        )
        if goal_support is None and (route_complete or completion is not None):
            goal_support = query_support(frame.body.body_box, frame.world, query_cache=query_cache)
        supported = (goal_support is not None and goal_support.status is QueryStatus.FEASIBLE
                     and goal_support.support_fraction >= self.config.minimum_support_fraction)
        successor_entry = (
            route_complete and self.config.handoff_speed_blocks_per_second is not None
            and self._route.execution_contract is None and self._successor_entry_contains(body.x, body.z)
        )
        height_matches = abs(frame.body.position[1] - goal.y) <= .10
        if successor_entry and self._subblock_frame is not None:
            first, second = self._successor_route.points[:2]
            feet_y = frame.body.position[1]
            height_matches = min(first.y, second.y) - .10 <= feet_y <= max(first.y, second.y) + .10
            allowed_contact = (goal_support is not None and goal_support.status is QueryStatus.FEASIBLE
                               and goal_support.support_fraction > 0.
                               and self.profile.allows_support_materials(goal_support.support_materials))
            supported &= allowed_contact
            if height_matches and frame.body.is_on_ground and not supported and allowed_contact:
                floor = self._subblock_support_floor(frame.body.position)
                step_height = self._subblock_frame.state.step_height_blocks
                support = query_support(frame.body.body_box,
                    frame.world if support_world is None else support_world, query_cache=query_cache,
                    allows_support=self.profile.allows_support,
                    support_height_range=(max(feet_y - step_height - .05, floor), feet_y + .05))
                supported = (support.status is QueryStatus.FEASIBLE
                             and support.support_fraction >= self.config.minimum_support_fraction
                             and self.profile.allows_support_materials(support.support_materials))
        at_goal = (
            route_complete
            and (entry_matches if entry_matches is not None else (
                (goal_distance <= self.config.endpoint_tolerance_blocks
                 or successor_entry)
                and height_matches
            ))
            and supported
        )
        if completion is not None:
            at_goal = (completion.contains(frame.body.position)
                       and (entry_matches is not False)
                       and supported and frame.body.is_on_ground)
        stopping_fits_entry = (
            route_complete
            and (completion is None or completion.contains(frame.body.position))
            and entry_matches is False
            and frame.body.is_on_ground
            and supported
            and body_fits_segment_entry(
                entry_window,
                replace(frame.body, velocity_blocks_per_second=(
                    0.0, frame.body.velocity_blocks_per_second[1], 0.0,
                )),
                observed_ground_mode(frame.body),
            )
        )
        completion_speed = (
            entry_window.maximum_speed_blocks_per_second
            if entry_window is not None
            else self.config.handoff_speed_blocks_per_second
            if self.config.handoff_speed_blocks_per_second is not None
            else self.config.stopped_speed_blocks_per_second
        )
        finish_enabled = (self._goal_motion_reference_progress is None
                          and not self._sync_takeoff_approach_active())
        complete = finish_enabled and at_goal and speed <= completion_speed
        completion_tail_braking = False
        if complete and completion is not None:
            stopped = self._prepare_candidate_rollout(
                body, MovementV1(), (goal.x, goal.z), braking=True,
            ).states
            completion_tail_braking = not all(
                completion.contains((s.x, frame.body.position[1], s.z)) for s in stopped
            )
            complete = not completion_tail_braking
        remaining = max(0.0, self._geometry.total_length - self._progress)
        braking = finish_enabled and (at_goal or stopping_fits_entry
            or (completion is None and speed > completion_speed
                and remaining <= self._release_distance(body, completion_speed)
                + self.config.endpoint_tolerance_blocks * 0.65))
        score_entry = stopping_fits_entry and (
            self.mode_profile is None or self.mode_profile.mode is not MovementMode.SPRINT
        )
        return _WalkFinish(entry_matches, route_complete, at_goal, completion, complete,
                           completion_tail_braking, braking, score_entry, remaining)

    def _observe_traversal_landing(self, state: PhysicsState) -> None:
        plan = self._traversal_plan
        assert plan is not None
        if self._traversal_confirmed_landings == len(plan.drop_landing):
            return
        if not state.on_ground:
            self._traversal_departure_height = state.position[1] + state.fall_distance_blocks
            return
        departure = self._traversal_departure_height
        self._traversal_departure_height = None
        index, _ = plan.drop_landing[self._traversal_confirmed_landings]
        if (departure is not None and abs(departure - plan.route.points[index - 1].y) <= .10
                and plan.matches_drop_landing(state, index)):
            self._traversal_confirmed_landings += 1

    def _decide_traversal(
        self, frame: NavigationFrame, started: int,
        physics_state: PhysicsState | None,
        *, remaining_damage_points: float,
        preferred_supports: frozenset[BlockPos],
        recovery_physics_state: PhysicsState | None = None,
        query_cache: WorldQueryCache | None = None,
        had_decision: bool = True,
    ) -> FixedRouteDecision:
        assert self._traversal_plan is not None
        assert self._geometry is not None
        plan = self._traversal_plan

        def recovery(reason: str) -> FixedRouteDecision:
            return self._recovery_decision(
                frame, started, reason,
                physics_state if recovery_physics_state is None else recovery_physics_state,
                remaining_damage_points=remaining_damage_points,
                preferred_supports=preferred_supports,
            )

        changed = set(frame.changed_cells).intersection(plan.dependencies)
        if any(not plan.preserves_snow_foundation(frame.world, cell) for cell in changed):
            if not frame.body.is_on_ground:
                self._traversal_replan_pending = True
                self.state = FixedRouteState.RUNNING
                return recovery("ground_traversal_dependency_changed_awaiting_landing")
            self.state = FixedRouteState.NEEDS_REPLAN
            return recovery("ground_traversal_dependency_changed")
        if self._traversal_replan_pending and frame.body.is_on_ground:
            self.state = FixedRouteState.NEEDS_REPLAN
            return recovery("ground_traversal_replan_after_landing")
        state = self._traversal_physics_state(frame, physics_state)
        if state is None or frame.body.pose != "standing":
            self.state = FixedRouteState.NEEDS_REPLAN
            return recovery("ground_traversal_state_unavailable")
        previous_landings = self._traversal_confirmed_landings
        self._observe_traversal_landing(state)
        landed = self._traversal_confirmed_landings > previous_landings
        pending_drop_index = self._pending_traversal_drop_index(state)
        max_segment_index = (
            None if pending_drop_index is None
            else max(self._segment_index, pending_drop_index - 1)
        )
        projection = self._geometry.project(
            frame.body.position[0], frame.body.position[2],
            self._progress, self._segment_index,
            self.config.maximum_cross_track_blocks,
            max_segment_index=max_segment_index,
        )
        projection = self._continuation_projection(projection, state.position[0], state.position[2])
        self._progress = max(self._progress, projection.progress)
        self._segment_index = max(self._segment_index, projection.segment_index)
        self._cross_track = projection.distance
        if not inside_ground_traversal_envelope(
            state, plan.corridor, projection, plan.maximum_cross_track_blocks,
        ):
            if frame.body.is_on_ground:
                self.state = FixedRouteState.NEEDS_REPLAN
                return recovery("ground_traversal_left_verified_envelope")
            self._traversal_replan_pending = True
            self.state = FixedRouteState.RUNNING
            return recovery("ground_traversal_left_envelope_awaiting_landing")
        if self._progress >= self._progress_anchor + 0.10 or landed:
            self._progress_anchor = self._progress
            self._no_progress_frames = 0
        elif (not self._cancel_requested
              and self.state in {FixedRouteState.RUNNING, FixedRouteState.BRAKING}
              and (self._previous_movement != MovementV1()
                   or (had_decision and self._goal_motion_reference_progress is None
                       and frame.body.is_on_ground)
                   or (self._goal_motion_reference_progress is not None
                       and not self._goal_motion_stable))):
            self._no_progress_frames += 1
        if self._no_progress_frames >= 20 and frame.body.is_on_ground:
            self.state = FixedRouteState.NEEDS_REPLAN
            return recovery("ground_traversal_stalled")
        speed = math.hypot(
            frame.body.velocity_blocks_per_second[0],
            frame.body.velocity_blocks_per_second[2],
        )
        if self._cancel_requested and frame.body.is_on_ground:
            if speed <= self.config.stopped_speed_blocks_per_second:
                self.state = FixedRouteState.CANCELLED
                return self._decision(
                    started, MovementV1(), "cancelled_after_traversal_stop",
                )
            self.state = FixedRouteState.CANCELLING
            self._traversal_movement_safety(frame, state, MovementV1())
            return self._decision(
                started, MovementV1(), "traversal_cancel_release",
            )
        goal = self._geometry.goal
        body = self._planar(frame)
        finish = self._walk_finish(frame, body, speed, query_cache=query_cache)
        if (frame.body.is_on_ground and finish.complete
                and (self._continuation is None or (
                    self._continuation.accepts(state)
                    and self._traversal_movement_safety(frame, state, MovementV1())[0]
                ))):
            self.state = FixedRouteState.SUCCEEDED
            self._progress = self._geometry.total_length
            return self._decision(
                started, MovementV1(), "verified_ground_traversal_complete",
            )
        remaining, braking = finish.remaining, finish.braking
        lookahead = min(
            self.config.lookahead_max_blocks,
            max(self.config.lookahead_min_blocks,
                self.config.lookahead_min_blocks + speed * 0.18),
        )
        lookahead_progress = self._progress + lookahead
        if pending_drop_index is not None:
            lookahead_progress = min(
                lookahead_progress,
                self._geometry.cumulative[pending_drop_index],
            )
        target = (
            (goal.x, goal.z) if braking
            else self._geometry.point_at(lookahead_progress)
        )
        if (self._continuation is not None and not braking
                and self._segment_index == len(self._geometry.lengths) - 1
                and remaining <= lookahead + self.config.endpoint_tolerance_blocks):
            window = self._continuation.entry_window
            dx, dz = window.horizontal_approach_direction
            target = (window.reference_point[0] + dx * window.maximum_longitudinal_offset_blocks,
                      window.reference_point[2] + dz * window.maximum_longitudinal_offset_blocks)
        if not braking and remaining <= lookahead + self.config.endpoint_tolerance_blocks:
            prepared = self._prepared_handoff_movement(frame)
            if prepared is not None:
                safe, _, _ = self._traversal_movement_safety(frame, state, prepared)
                if safe:
                    self.state = FixedRouteState.RUNNING
                    return self._decision(
                        started, prepared, "tracking_conditional_motion_entry",
                        handoff_disposition=GroundHandoffDisposition.CONSUMED,
                    )
        self._entry_window_scoring = braking and finish.score_entry
        try:
            movement, missing, unsupported = self._verified_traversal_movement(
                frame, state, target, braking=braking,
                max_segment_index=max_segment_index,
            )
            if (movement is None and not missing and not unsupported
                    and self._frame_lease_ticks > 1):
                self._frame_lease_ticks = 1
                movement, missing, unsupported = self._verified_traversal_movement(
                    frame, state, target, braking=braking,
                    max_segment_index=max_segment_index,
                )
        finally:
            self._entry_window_scoring = False
        if movement is None:
            if missing:
                self.state = FixedRouteState.NEEDS_INFORMATION
                return self._decision(
                    started, MovementV1(),
                    "ground_traversal_requires_information", missing,
                )
            if not frame.body.is_on_ground:
                self._traversal_replan_pending = True
                self.state = FixedRouteState.RUNNING
                return recovery("ground_traversal_no_candidate_awaiting_landing")
            self.state = FixedRouteState.NEEDS_REPLAN
            return recovery("ground_traversal_model_unsupported"
                            if unsupported else "ground_traversal_no_safe_candidate")
        self.state = (
            FixedRouteState.CANCELLING
            if self._cancel_requested else FixedRouteState.RUNNING
        )
        return self._goal_motion_decision(
            started,
            movement,
            ("braking_verified_ground_traversal"
             if braking else "tracking_verified_ground_traversal"),
        )

    def _ground_deviation(
        self, frame: NavigationFrame, started: int, reason: str,
        physics_state: PhysicsState | None, *,
        remaining_damage_points: float,
        preferred_supports: frozenset[BlockPos],
    ) -> FixedRouteDecision:
        self._edge_escape = None
        if not frame.body.is_on_ground:
            self._traversal_replan_pending = True
            self.state = FixedRouteState.RUNNING
            reason += "_awaiting_landing"
        else:
            self.state = FixedRouteState.NEEDS_REPLAN
        return self._recovery_decision(
            frame, started, reason, physics_state,
            remaining_damage_points=remaining_damage_points,
            preferred_supports=preferred_supports,
        )

    def has_current_ground_lease_proof(self, observation_sequence_id: int) -> bool:
        """Read the ordinary successful-input invariant, without diagnostic counters.

        Ordinary RUNNING non-neutral returns occur only after a conditional
        handoff candidate or the selected tracking candidate passes its complete
        lease and release rollout. Recovery uses a different controller state.
        """
        return (self._last_sequence == observation_sequence_id
                and self._traversal_plan is None
                and not self._traversal_replan_pending
                and self.state is FixedRouteState.RUNNING
                and self._previous_movement != MovementV1())

    def _widen_ground_material_window(
        self, decision: FixedRouteDecision, state_anchor: StateAnchor | None,
        input_ledger: InputApplicationLedger | None,
    ) -> GroundMaterialProof:
        proof = decision.material_proof
        assert proof is not None
        if (state_anchor is None or input_ledger is None or self._traversal_plan is not None
                or decision.state not in {FixedRouteState.RUNNING, FixedRouteState.BRAKING}
                or decision.movement_yaw_radians is not None
                or decision.movement.jump or decision.movement.sneak
                or decision.movement != proof.command):
            return proof
        prior_state = state_anchor.physics_state
        if (prior_state.session != proof.session
                or prior_state.movement_tick_id != proof.start_movement_tick):
            return proof

        first_tick = proof.start_movement_tick + 1
        movements = dict.fromkeys((MovementV1(),))
        for record in input_ledger.snapshot():
            if record.session != proof.session:
                continue
            action = record.action
            if (record.status is InputApplicationStatus.AMBIGUOUS
                    or (action.safe_default is not None
                        and record.default_resolved_at_tick is None
                        and not input_application_has_finished(record))):
                return proof
            if record.status is InputApplicationStatus.PARTIALLY_APPLIED:
                if (not record.applied_ticks
                        or record.applied_ticks[0] + action.valid_for_ticks - 1 < first_tick):
                    continue
            elif record.status is InputApplicationStatus.IN_FLIGHT:
                if not record.requested_first_tick <= first_tick <= record.latest_allowed_first_tick:
                    continue
                if action.look != LookV1() or action.operation is not None:
                    return proof
            else:
                continue
            if action.movement.jump or action.movement.sneak:
                return proof
            movements[action.movement] = None

        prior_movements = tuple(movements)
        delayed = dict(on_time_proof=proof, prior_state=prior_state, prior_movements=prior_movements)
        if self._subblock_frame is not None:
            context = self._subblock_frame
            state, world = context.state, context.frame.world
            assert state is not None
            foundations = _thin_snow_motion_foundations(state, proof.command, world,
                proof.control_ticks, prior_state=prior_state, prior_movements=prior_movements)
            result = self._verify_subblock_walk(proof.command, proof.control_ticks,
                tuple(dict.fromkeys((*context.foundations, *foundations))), **delayed)
        elif self._level_material_frame is not None:
            frame, state, cache = self._level_material_frame
            assert state is not None
            foundations = _thin_snow_motion_foundations(state, proof.command, frame.world,
                proof.control_ticks, prior_state=prior_state, prior_movements=prior_movements)
            corridor = self._level_material_corridor()
            result = self._material_route_proof(state, proof.command,
                PhysicsWorldView(frame.world, JAVA_1_21_RULESET, query_cache=cache),
                corridor, proof.control_ticks, limit_goal=self._goal_motion_reference_progress is not None,
                thin_snow_foundations=foundations, **delayed)
        else:
            return proof
        self._physics_steps += result.physics_steps
        return result.material_proof or proof

    def _extend_ordinary_input_lease(
        self, frame: NavigationFrame, decision: FixedRouteDecision,
        physics_state: PhysicsState | None, query_cache: WorldQueryCache,
    ) -> FixedRouteDecision:
        """Keep the selected short input, extending only its complete safe proof."""
        if self._subblock_frame is not None:
            if (decision.input_lease_ticks == 1 and self.config.input_lease_ticks == 2
                    and decision.state is FixedRouteState.RUNNING
                    and decision.movement != MovementV1()
                    and decision.movement_yaw_radians is None
                    and not self._traversal_replan_pending and not self._cancel_requested):
                result = self._authorize_subblock_walk(decision.movement, 2)
                if result.status is QueryStatus.FEASIBLE:
                    return replace(decision, input_lease_ticks=2, material_proof=result.material_proof,
                                   physics_steps=self._physics_steps)
            return decision
        if (decision.input_lease_ticks != 1 or self.config.input_lease_ticks < 2
                or decision.material_proof is not None
                or decision.state is not FixedRouteState.RUNNING
                or decision.movement == MovementV1()
                or decision.movement_yaw_radians is not None
                or self._edge_escape is not None
                or self._traversal_plan is not None or self._cancel_requested
                or not frame.body.is_on_ground):
            return decision
        sprint = self.mode_profile is not None and self.mode_profile.mode is MovementMode.SPRINT
        if sprint and physics_state is None:
            return decision
        lease_ticks, replays = self._frame_lease_ticks, self._ordinary_replays
        full_candidates, physics_steps = self._full_candidates, self._physics_steps
        self._frame_lease_ticks = 2
        self._ordinary_replays = {}
        self._full_candidates = 0
        try:
            body = self._planar(frame)
            target = self._tracking_target(frame)
            candidate = self._evaluate_candidate(
                frame, body, decision.movement, target, braking=False,
                query_cache=query_cache,
            )
            if (sprint or self._needs_walking_deceleration(frame)) and physics_state is not None:
                candidate = self._verify_walking_deceleration(
                    frame, physics_state, [candidate], query_cache=query_cache,
                )[0]
            candidate = self._replay_rejected_candidates(
                [candidate], frame, body, target, physics_state, query_cache,
            )[0]
            safe = (not candidate.blocked and not candidate.unsupported and not candidate.missing
                    and (self._level_snow_frame is None
                         or self._level_material_frame is not self._level_snow_frame)
                    and (self._level_material_frame is None
                         or self._level_material_checks.get((decision.movement, 2)) is None))
            extension_rollouts = self._full_candidates
        finally:
            self._frame_lease_ticks = lease_ticks
            self._ordinary_replays = replays
            self._full_candidates = full_candidates
            self._physics_steps = physics_steps
        if self._goal_motion is not None:
            decision = replace(decision,
                goal_motion_formal_rollouts=decision.goal_motion_formal_rollouts + extension_rollouts)
        return replace(decision, input_lease_ticks=2) if safe else decision

    def register_submission(self, command_index: int, *, control_sequence: int,
                            requested_movement_tick: int,
                            requested_latest_movement_tick: int | None = None) -> None:
        """Count this controller's current confirmation input after selection."""
        if (self._mode_confirmation_sequence is not None
                and self._mode_confirmation_sequence == self._last_sequence):
            self._mode_pending_frames += 1
            self._mode_confirmation_sequence = None

    def verify_flat_knockback(
        self, frame: NavigationFrame, state: PhysicsState | None, goal_region: Aabb | None,
        *, query_cache: WorldQueryCache | None = None,
    ) -> str | None:
        armed = self.flat_knockback
        rejection = None
        if (self._traversal_plan is not None or self._varying_height
                or self._traversal_replan_pending or self._cancel_requested
                or (self.mode_profile is not None
                    and self.mode_profile.mode not in {MovementMode.WALK, MovementMode.SPRINT})):
            rejection = "flat_knockback_route_not_ordinary_level_ground"
        elif (state is None or state.on_ground or state.pose != "standing" or state.sneaking
              or state.swimming or state.submerged_in_water or state.climbing
              or state.fall_flying or state.flying):
            rejection = "flat_knockback_body_unsupported"
        else:
            cache = WorldQueryCache(frame.world) if query_cache is None else query_cache
            start = state.movement_tick_id if armed is None else armed.start_tick
            if state.movement_tick_id < start:
                rejection = "flat_knockback_movement_tick_regressed"
                self.abort_flat_knockback(rejection)
                return rejection
            limit = start + FLAT_KNOCKBACK_MAX_TICKS
            level = self._geometry.points[0].y if armed is None else armed.route_level
            landing, rejection = self._neutral_flat_landing(
                state, frame, level, limit, goal_region, cache,
            )
            if landing is not None:
                self.flat_knockback = FlatKnockbackRecovery(
                    level, start, limit, landing, goal_region, frame.body.sequence_id,
                    frame.world.geometry_revision,
                )
                self.flat_knockback_rejection = None
                return None
        self.abort_flat_knockback(rejection)
        return rejection

    def _neutral_flat_landing(
        self, state: PhysicsState, frame: NavigationFrame, level: float, limit: int,
        goal_region: Aabb | None, cache: WorldQueryCache,
    ) -> tuple[PhysicsState | None, str | None]:
        from mc2p.motion_nav.hazards import HazardAccumulator, HazardGrade

        recovery_world = RecoveryPhysicsContext(frame.world, query_cache=cache)
        hazards = HazardAccumulator(
            frame.world, remaining_damage_points=0.,
            current_health_points=frame.body.health_points or 20.,
            recovery_world=recovery_world,
        )
        hazards.append(state)
        while (not state.on_ground and state.movement_tick_id < limit
               and hazards.grade == HazardGrade.SAFE):
            command = project_movement_command(state, MovementV1())
            if command.tick_input is None:
                return None, "flat_knockback_neutral_input_unsupported"
            calculated = physics_step(state, command.tick_input, recovery_world.physics_world,
                                      JAVA_1_21_RULESET)
            if calculated.next_state is None or calculated.missing_cells:
                return None, "flat_knockback_neutral_" + calculated.status.value
            state = calculated.next_state
            hazards.append(state)
        if hazards.grade != HazardGrade.SAFE or hazards.prior_damage_points > 0.:
            return None, "flat_knockback_neutral_hazard"
        if not state.on_ground:
            return None, "flat_knockback_landing_tick_budget"
        rejection = _flat_landing_rejection(
            state.position, state.body_box, level, frame, cache, self.profile,
        )
        if rejection is not None:
            return None, rejection
        if not self._flat_knockback_within_route(state.position, goal_region):
            return None, "flat_knockback_landing_outside_route"
        return state, None

    def _flat_knockback_within_route(self, position, goal_region: Aabb | None) -> bool:
        x, _, z = position
        distance = self._geometry.project_current(x, z).distance
        if goal_region is not None:
            distance = min(distance, math.hypot(
                max(0., goal_region.min_x - x, x - goal_region.max_x),
                max(0., goal_region.min_z - z, z - goal_region.max_z),
            ))
        return distance <= 3.

    def abort_flat_knockback(self, reason: str) -> None:
        self.flat_knockback = None
        self.flat_knockback_rejection = reason

    def revalidate_flat_knockback(
        self, frame: NavigationFrame, *, query_cache: WorldQueryCache | None = None,
    ) -> str | None:
        armed = self.flat_knockback
        assert armed is not None
        if (armed.verified_sequence == frame.body.sequence_id
                and armed.verified_geometry_revision == frame.world.geometry_revision):
            return None
        return self.verify_flat_knockback(
            frame, observed_knockback_physics_state(frame), armed.goal_region,
            query_cache=query_cache,
        )

    def flat_knockback_landing_projection(
        self, frame: NavigationFrame, recovery: FlatKnockbackRecovery,
        query_cache: WorldQueryCache,
    ) -> tuple[_Projection | None, str | None]:
        tick = frame.body.movement_tick_id
        if tick is None or tick > recovery.max_landing_tick:
            return None, "flat_knockback_landing_tick_budget"
        if tick <= recovery.start_tick:
            return None, "flat_knockback_movement_tick_regressed"
        rejection = _flat_landing_rejection(
            frame.body.position, frame.body.body_box, recovery.route_level, frame,
            query_cache, self.profile,
        )
        if rejection is not None:
            return None, rejection
        if not self._flat_knockback_within_route(frame.body.position, recovery.goal_region):
            return None, "flat_knockback_landing_outside_route"
        x, _, z = frame.body.position
        projection = self._geometry.project_current(x, z)
        return projection, None

    def can_resume_flat_knockback(self, frame: NavigationFrame, projection: _Projection) -> bool:
        return (projection.distance <= self.config.maximum_cross_track_blocks
                and math.hypot(*frame.body.velocity_blocks_per_second[::2])
                <= self.profile.maximum_speed_blocks_per_second
                    + self.config.speed_model_tolerance_blocks_per_second)

    def flat_knockback_preserves_progress(self, projection: _Projection) -> bool:
        return (projection.progress + .20 >= self._progress
                and self._segment_index <= projection.segment_index <= self._segment_index + 1)

    def reanchor_flat_knockback(self, projection: _Projection) -> None:
        self._progress = self._progress_anchor = projection.progress
        self._segment_index = projection.segment_index
        self._no_progress_frames = 0
        self._stall_detected = False

    def queue_ground_deviation(self) -> None:
        self._traversal_replan_pending = True

    def decide(self, frame: NavigationFrame, *, input_confirmed: bool = True,
               physics_state: PhysicsState | None = None,
               query_cache: WorldQueryCache | None = None,
               remaining_damage_points: float = 0.,
               preferred_supports: frozenset[BlockPos] = frozenset(),
               recovery_physics_state: PhysicsState | None = None,
               heading_bound_input: bool = False) -> FixedRouteDecision:
        started = time.perf_counter_ns()
        self._mode_confirmation_sequence = None
        self._frame_lease_ticks = 1 if heading_bound_input else self.config.input_lease_ticks
        self._material_proofs.clear()
        self._level_material_checks.clear()
        self._level_material_frame = None
        self._level_snow_frame = None
        self._subblock_frame = None
        self._subblock_checks.clear()
        # All ranked inputs share the exact-release budget for this decision.
        # Independent rectangle proofs and ordinary exact replays remain available.
        self._subblock_release_budget = 8
        self._full_candidates = 0
        self._physics_steps = 0
        self._ordinary_replays = {}
        self._goal_motion_reference_progress = None
        self._goal_motion_endpoint_wait = False
        self._goal_motion_errors = {}
        self._goal_motion_scores = {}
        self._goal_motion_sprint_changed = False
        self._goal_motion_sprint_endpoint_veto = False
        self._goal_motion_traversal_rollouts = 0
        if type(frame) is not NavigationFrame or type(input_confirmed) is not bool:
            raise ContractViolation("fixed route decision requires a navigation frame and confirmation")
        if self._route is None or self._geometry is None or self._session is None:
            raise ContractViolation("fixed route controller has not started")
        if frame.session != self._session:
            self.state = FixedRouteState.FAILED
            return self._decision(started, MovementV1(), "world_session_changed")
        had_decision = self._last_sequence is not None
        if self._last_sequence is not None and frame.body.sequence_id <= self._last_sequence:
            raise ContractViolation("fixed route frame did not advance")
        self._last_sequence = frame.body.sequence_id
        if not frame.body.is_on_ground:
            self._edge_escape = None
        self._prepare_goal_motion_reference(frame)
        if self.state in {
            FixedRouteState.CANCELLED, FixedRouteState.SUCCEEDED,
            FixedRouteState.INPUT_LOST, FixedRouteState.FAILED, FixedRouteState.UNSUPPORTED,
        }:
            return self._decision(started, MovementV1(), self.state.value)
        if not input_confirmed:
            self.state = FixedRouteState.INPUT_LOST
            return self._decision(started, MovementV1(), "input_application_unconfirmed")
        recovery_options = dict(
            remaining_damage_points=remaining_damage_points,
            preferred_supports=preferred_supports,
        )
        if self._traversal_plan is not None:
            return self._decide_traversal(
                frame, started, physics_state,
                recovery_physics_state=recovery_physics_state,
                query_cache=query_cache, had_decision=had_decision, **recovery_options,
            )
        actual_state = physics_state if recovery_physics_state is None else recovery_physics_state
        armed = self.flat_knockback
        if armed is not None and not frame.body.is_on_ground:
            rejection = self.revalidate_flat_knockback(frame, query_cache=query_cache)
            if rejection is None:
                self.state = FixedRouteState.RUNNING
                self._frame_lease_ticks = 1
                return self._decision(started, MovementV1(), "flat_knockback_airborne_neutral",
                                      apply_ground_mode=False)
            return self._ground_deviation(
                frame, started, rejection, actual_state, **recovery_options,
            )
        if self._traversal_replan_pending:
            return self._ground_deviation(
                frame, started,
                ("ordinary_ground_replan_after_landing" if frame.body.is_on_ground
                 else "ordinary_ground_state_lost" if self.mode_profile is None
                 else "ground_mode_ground_state_lost"),
                actual_state, **recovery_options,
            )
        if query_cache is None:
            query_cache = WorldQueryCache(frame.world)
        else:
            query_cache.validate_for(frame.world)
        route_level = self._geometry.points[0].y
        feet_y = frame.body.position[1]
        speed = math.hypot(*frame.body.velocity_blocks_per_second[::2])
        # Include both active inputs and the neutral tail with air retention.
        subblock_reach = 2. + speed * .65
        subblock = self._varying_height or (
            self._handoff_scoring_geometry is not None
            and math.hypot(frame.body.position[0] - self._geometry.goal.x,
                           frame.body.position[2] - self._geometry.goal.z) <= subblock_reach
            and any(abs(point.y - route_level) > 1.e-6 for point in
                    self._handoff_scoring_geometry.points[len(self._geometry.points):])
        )
        if subblock:
            self._prepare_subblock_frame(frame, physics_state, query_cache, actual_state,
                                         reach=subblock_reach, **recovery_options)
            if (not subblock_walk_state_matches(frame, physics_state)
                    or not self._subblock_bounds_allow(frame.body.position, frame.body.position)
                    or (not frame.body.is_on_ground and (
                        frame.body.velocity_blocks_per_second[1] > _EPSILON
                        or frame.body.fall_distance_blocks > .65))):
                return self._ground_deviation(frame, started, "ordinary_ground_state_lost",
                                              actual_state, **recovery_options)
        if (not subblock and frame.body.is_on_ground and frame.body.pose == "standing"
                and self.profile.motion_catalog is not None
                and math.floor(feet_y - .500001) < math.floor(feet_y - _EPSILON)):
            self._level_material_frame = frame, physics_state, query_cache
        if (not subblock and frame.body.is_on_ground and frame.body.pose == "standing"
                and not frame.body.is_sneaking and self.profile.motion_catalog is not None
                and self._sync_takeoff_target is None
                and (self.mode_profile is None
                     or self.mode_profile.mode in {MovementMode.WALK, MovementMode.SPRINT})):
            observed = physics_state
            if recovery_physics_state is not None:
                observed = replace(recovery_physics_state, yaw_radians=frame.body.yaw_radians,
                                   pitch_radians=frame.body.pitch_radians)
            if not _matches_observed_ground_state(frame, observed):
                observed = None
            self._level_snow_frame = frame, observed, query_cache
        support_world, support_cache = self._level_ground_geometry(
            frame, frame.body.position, frame.body.position, query_cache)
        if self._subblock_frame is not None:
            x, _, z = frame.body.position
            half_width = (frame.body.body_box.max_x - frame.body.body_box.min_x) * .5
            foundations = tuple(source for source in self._subblock_frame.foundations
                if abs(x - source.floor_cell[0] - .5) <= .5 + half_width
                and abs(z - source.floor_cell[2] - .5) <= .5 + half_width)
            if foundations:
                lowered = frozenset(source.floor_cell for source in foundations
                    if source.layers == 1 and source.minimum_feet_y <= feet_y < source.nominal_floor_y)
                support_world = thin_snow_ground_view(frame.world, foundations, lowered=lowered)
                support_cache = WorldQueryCache(support_world)
        current_support = query_support(
            frame.body.body_box, support_world, query_cache=support_cache,
        )
        mode_pending = False
        geometric_ground_support = False
        if self.mode_profile is None:
            if frame.body.pose != "standing":
                return self._ground_deviation(frame, started, "ordinary_ground_state_lost",
                                              actual_state, **recovery_options)
            if not frame.body.is_on_ground and not subblock:
                geometric_ground_support = (
                    abs(frame.body.position[1] - route_level) <= 0.10
                    and frame.body.velocity_blocks_per_second[1] <= 0.0
                    and current_support.status is QueryStatus.FEASIBLE
                    and current_support.support_fraction
                    >= self.config.preferred_support_fraction
                    and self._geometric_support_frames == 0
                )
                if not geometric_ground_support:
                    return self._ground_deviation(frame, started, "ordinary_ground_state_lost",
                                                  actual_state, **recovery_options)
                self._geometric_support_frames = 1
            else:
                self._geometric_support_frames = 0
        else:
            subblock_descent = subblock and not frame.body.is_on_ground
            mode_body = replace(frame.body, is_on_ground=True) if subblock_descent else frame.body
            readiness = evaluate_ground_mode(self.mode_profile, mode_body)
            if (self._fallback_mode_profile is not None
                    and readiness is ModeReadiness.RESOURCE_UNAVAILABLE):
                # This segment permanently gives up Sprint when it becomes unavailable.
                # Profile, prediction and emitted input change together.
                self._entry_mode_profile = self.mode_profile
                self.mode_profile = self._fallback_mode_profile
                self.profile = self.mode_profile.motion
                self._mode_pending_frames = 0
                readiness = evaluate_ground_mode(self.mode_profile, mode_body)
            if subblock_descent and self.mode_profile.mode is MovementMode.WALK:
                readiness = ModeReadiness.READY
            if readiness is ModeReadiness.GROUND_STATE_LOST:
                return self._ground_deviation(frame, started, "ground_mode_ground_state_lost",
                                              actual_state, **recovery_options)
            if readiness is ModeReadiness.RESOURCE_UNAVAILABLE:
                self.state = FixedRouteState.UNSUPPORTED
                return self._decision(started, MovementV1(), "ground_mode_resource_unavailable")
            if readiness is ModeReadiness.INVALID_ENTRY:
                self.state = FixedRouteState.UNSUPPORTED
                return self._decision(started, MovementV1(), "ground_mode_invalid_entry")
            if readiness is ModeReadiness.PENDING:
                if (self.mode_profile.mode is MovementMode.SPRINT
                        and self.state is FixedRouteState.BRAKING):
                    # Releasing sprint is part of the verified endpoint brake.
                    # Do not accelerate again merely to re-confirm a mode that
                    # this segment is deliberately leaving.
                    pass
                elif self._mode_pending_frames >= self.mode_profile.confirmation_ticks:
                    self.state = FixedRouteState.UNSUPPORTED
                    return self._decision(started, MovementV1(),
                                          "ground_mode_confirmation_timeout")
                else:
                    mode_pending = True
                if (mode_pending and not self.mode_profile.request_sprint
                        and observed_ground_mode(frame.body) is not MovementMode.SPRINT):
                    if (self.mode_profile.mode is MovementMode.WALK
                            and observed_ground_mode(frame.body) in {
                                MovementMode.CROUCH, MovementMode.CRAWL,
                            }):
                        standing = Aabb(
                            frame.body.body_box.min_x, frame.body.body_box.min_y,
                            frame.body.body_box.min_z, frame.body.body_box.max_x,
                            frame.body.body_box.min_y + 1.8, frame.body.body_box.max_z,
                        )
                        clearance = sweep(
                            standing, (0.0, 0.0, 0.0), frame.world,
                            query_cache=query_cache,
                        )
                        if clearance.status is QueryStatus.NEEDS_INFORMATION:
                            self.state = FixedRouteState.NEEDS_INFORMATION
                            return self._decision(
                                started, MovementV1(), "ground_mode_exit_requires_information",
                                clearance.missing_cells,
                            )
                        if clearance.status is QueryStatus.BLOCKED:
                            self.state = FixedRouteState.BLOCKED
                            return self._decision(
                                started, MovementV1(), "ground_mode_exit_clearance_blocked",
                            )
                        if clearance.status is QueryStatus.UNSUPPORTED:
                            self.state = FixedRouteState.UNSUPPORTED
                            return self._decision(
                                started, MovementV1(), "ground_mode_exit_clearance_unsupported",
                            )
                    return self._decision(started, MovementV1(),
                                          "ground_mode_confirmation_pending",
                                          mode_confirmation=True)
            else:
                self._mode_pending_frames = 0
        snow_level = (support_world is not frame.world and current_support.status is QueryStatus.FEASIBLE
                      and route_level - .125 - _EPSILON <= feet_y < route_level)
        if not subblock and abs(feet_y - route_level) > 0.10 and not snow_level:
            return self._ground_deviation(frame, started, "fixed_route_level_mismatch",
                                          actual_state, **recovery_options)

        body = self._planar(frame)
        if (not subblock and speed > self.profile.maximum_speed_blocks_per_second
                    + self.config.speed_model_tolerance_blocks_per_second
                and not self._level_material_inertia()):
            return self._ground_deviation(frame, started, "ordinary_ground_speed_outside_model",
                                          actual_state, **recovery_options)
        if (self.profile.motion_catalog is not None
                and not self.profile.allows_occupancy_cells(
                    frame.world, occupied_cells_for_sweep(frame.body.body_box, (0., 0., 0.)),
                    query_cache)):
            self.state = FixedRouteState.UNSUPPORTED
            return self._decision(started, MovementV1(), "ordinary_ground_motion_trait_unsupported")
        if current_support.status is QueryStatus.UNSUPPORTED:
            self.state = FixedRouteState.UNSUPPORTED
            return self._decision(started, MovementV1(), "ordinary_ground_support_shape_unsupported")
        if (current_support.status is QueryStatus.FEASIBLE
                and (not self.profile.support_materials
                     or not self.profile.allows_support_materials(current_support.support_materials))):
            self.state = FixedRouteState.UNSUPPORTED
            return self._decision(started, MovementV1(), "ordinary_ground_material_unsupported")
        projection = self._geometry.project(
            body.x, body.z, self._progress, self._segment_index,
            self.config.maximum_cross_track_blocks,
            prefer_next_segment=self._no_progress_frames >= 3,
        )
        self._progress = max(self._progress, projection.progress)
        self._segment_index = max(self._segment_index, projection.segment_index)
        self._cross_track = projection.distance
        self._enter_sync_takeoff_approach()
        preview_missing = self._route_preview_missing(frame, query_cache)
        if self._progress >= self._progress_anchor + 0.10:
            self._progress_anchor = self._progress
            self._no_progress_frames = 0
        elif not self._cancel_requested and (
            (self.state is FixedRouteState.RUNNING and (
                self._previous_movement != MovementV1()
                or (self._goal_motion_reference_progress is not None and not self._goal_motion_stable)
            ))
            or (had_decision and self.state is FixedRouteState.BRAKING
                and frame.body.is_on_ground
                and speed <= self.config.stopped_speed_blocks_per_second)
        ):
            self._no_progress_frames += 1
        if self._no_progress_frames >= 20:
            self._stall_detected = True

        if self._cancel_requested:
            if speed <= self.config.stopped_speed_blocks_per_second:
                self.state = FixedRouteState.CANCELLED
                return self._decision(started, MovementV1(), "cancelled_after_stop")
            self.state = FixedRouteState.CANCELLING
            return self._brake(
                frame, body, started, hold_position=True,
                reason="cancel_braking", query_cache=query_cache,
            )

        active_escape = self._edge_escape
        if active_escape is not None:
            full_candidates, physics_steps = self._full_candidates, self._physics_steps
            escape_decision = self._continue_edge_escape(frame, physics_state, query_cache, started)
            if escape_decision is not None:
                return escape_decision
            self._full_candidates, self._physics_steps = full_candidates, physics_steps

        goal = self._geometry.goal
        finish = self._walk_finish(frame, body, speed, goal_support=current_support,
                                   support_world=support_world, query_cache=support_cache)
        completion = finish.completion
        if finish.completion_tail_braking:
            self.state = FixedRouteState.BRAKING
            return self._brake(frame, body, started, hold_position=False,
                reason="completion_region_tail_braking", query_cache=query_cache,
                physics_state=physics_state)
        if finish.complete and (not subblock or frame.body.is_on_ground):
            self.state = FixedRouteState.SUCCEEDED
            self._progress = self._geometry.total_length
            return self._decision(
                started, MovementV1(),
                ("goal_reached_for_handoff"
                 if (self.config.handoff_entry_window is not None
                     or self.config.handoff_speed_blocks_per_second is not None)
                 else "goal_reached_and_stopped"),
            )

        if self._stall_detected:
            if speed <= self.config.stopped_speed_blocks_per_second:
                self.state = FixedRouteState.BLOCKED
                return self._decision(started, MovementV1(), "fixed_route_stalled")
            self.state = FixedRouteState.BRAKING
            return self._brake(
                frame, body, started, hold_position=True,
                reason="fixed_route_stall_braking", query_cache=query_cache,
            )

        remaining = finish.remaining
        if finish.braking:
            self.state = FixedRouteState.BRAKING
            # Only the stop has to fit: a reverse tap toward the old brake target
            # can overshoot back out of the corridor and restart the alignment.
            self._entry_window_scoring = finish.score_entry
            try:
                return self._brake(
                    frame, body, started, hold_position=False,
                    reason="goal_braking", query_cache=query_cache, physics_state=physics_state,
                )
            finally:
                self._entry_window_scoring = False

        if self._sync_takeoff_stopped:
            self.state = FixedRouteState.BRAKING
            return self._brake(frame, body, started, hold_position=True,
                reason="sync_takeoff_no_safe_approach", query_cache=query_cache,
                physics_state=physics_state)

        corner_neutral = False
        corner_distance=self._geometry.next_sharp_corner_distance(
            self._progress,self._segment_index)
        if (corner_distance is not None
                and corner_distance<=self.config.corner_braking_lookahead_blocks
                and speed>self.config.corner_speed_blocks_per_second):
            corner_target=self._geometry.point_at(
                min(self._geometry.total_length,self._progress+self.config.lookahead_min_blocks))
            neutral=self._evaluate_candidate(
                frame, body, MovementV1(), corner_target, braking=True,
                query_cache=query_cache,
            )
            if not neutral.blocked and not neutral.unsupported and not neutral.missing:
                if corner_brake_replaceable(self._route.risk_tiered_tracking):
                    corner_neutral = True
                else:
                    self.state=FixedRouteState.RUNNING
                    return self._decision(started,MovementV1(),"corner_speed_control",preview_missing)

        lookahead = self._lookahead_distance(speed)
        target = self._geometry.point_at(self._progress + lookahead)
        if (self._handoff_target_hint is not None
                and remaining <= lookahead + self.config.endpoint_tolerance_blocks):
            hint = self._handoff_target_hint
            movement = self._prepared_handoff_movement(frame)
            if movement is not None:
                target = (hint.position[0], hint.position[2])
                # Admission separately verifies the applied prefix. This proposal
                # must preserve its original projection and full release tail.
                preferred = self._evaluate_candidate(
                    frame, body, movement, target, braking=False,
                    query_cache=query_cache,
                )
                if (not preferred.blocked and not preferred.unsupported
                        and not preferred.missing):
                    self.state = FixedRouteState.RUNNING
                    return self._decision(
                        started, movement, "tracking_conditional_motion_entry",
                        handoff_disposition=GroundHandoffDisposition.CONSUMED,
                    )
        if (self.config.handoff_entry_window is not None and finish.route_complete
                and finish.entry_matches is False and frame.body.is_on_ground
                and not self._sync_takeoff_approach_active()
                and (self.mode_profile is None
                     or self.mode_profile.mode is not MovementMode.SPRINT)
                and self._entry_window_distance(body.x, body.z, 0.0) > 0.0):
            # The route is complete; control the remaining entry-corridor error.
            self.state = FixedRouteState.RUNNING
            self._entry_window_scoring = True
            try:
                aligned = self._brake(
                    frame, body, started, hold_position=False,
                    reason="entry_window_alignment", query_cache=query_cache,
                    physics_state=physics_state,
                )
            finally:
                self._entry_window_scoring = False
            if not (aligned.movement == MovementV1()
                    and speed <= self.config.stopped_speed_blocks_per_second):
                return aligned
        if self._mixed_goal_motion_tracking(frame):
            return self._track_goal_motion_modes(frame, body, target, query_cache,
                physics_state, started, preview_missing, corner_neutral=corner_neutral)
        walking_deceleration = self._needs_walking_deceleration(frame)
        tracking_options = ({"require_relaxed_control": corner_neutral}
            if self._route.risk_tiered_tracking.enabled
            and self._route.risk_tiered_tracking.lookahead else {})
        replay_tracking_options = ({**tracking_options, "replay_state": physics_state}
                                   if tracking_options else {})
        sprint = self.mode_profile is not None and self.mode_profile.mode is MovementMode.SPRINT
        if sprint and subblock:
            candidates = self._ranked_tracking_candidates(
                frame, body, target, query_cache, forward_only=True)
        elif sprint and mode_pending:
            candidates = [self._evaluate_candidate(
                              frame, body, movement, target, braking=False,
                              query_cache=query_cache,
                          )
                          for movement in _MOVEMENTS]
        elif walking_deceleration:
            candidates = self._ranked_tracking_candidates(
                frame, body, target, query_cache, deceleration_state=physics_state,
                **tracking_options,
            )
        else:
            candidates = self._ranked_tracking_candidates(
                frame, body, target, query_cache,
                **replay_tracking_options,
            )
            candidates = self._replay_rejected_candidates(
                candidates, frame, body, target, physics_state, query_cache,
            )
        if self._sync_takeoff_approach_active():
            advancing = [candidate for candidate in candidates
                         if not candidate.blocked and not candidate.unsupported
                         and not candidate.missing
                         and self._sync_takeoff_advances(candidate, body, target)]
            if not advancing:
                self._sync_takeoff_stopped = True
                self.state = FixedRouteState.BRAKING
                return self._brake(frame, body, started, hold_position=True,
                    reason="sync_takeoff_no_safe_approach", query_cache=query_cache,
                    physics_state=physics_state)
        feasible = [candidate for candidate in candidates
                    if not candidate.blocked and not candidate.unsupported and not candidate.missing]
        if corner_neutral:
            # Only proven relaxed controls can replace the existing corner brake.
            feasible = corner_brake_replacements(feasible)
            if not feasible:
                self.state = FixedRouteState.RUNNING
                return self._decision(started, MovementV1(), "corner_speed_control", preview_missing)
        if self._sync_takeoff_approach_active():
            feasible = advancing
        walking_alignment = False
        if ((self._subblock_frame is not None or (feasible and mode_pending))
                and self.mode_profile is not None
                and self.mode_profile.mode is MovementMode.SPRINT
                and self._fallback_mode_profile is not None
                and not any(candidate.movement.forward > 0
                            and candidate.progress_gain > .005 for candidate in feasible)):
            # Borrow the existing Walk fallback for this input only. The next
            # observation still evaluates the segment's original Sprint mode.
            sprint_mode, sprint_profile = self.mode_profile, self.profile
            self.mode_profile = self._fallback_mode_profile
            self.profile = self.mode_profile.motion
            try:
                candidates = self._ranked_tracking_candidates(
                    frame, body, target, query_cache,
                    deceleration_state=(physics_state
                        if self._needs_walking_deceleration(frame) else None),
                    **replay_tracking_options,
                )
                candidates = self._replay_rejected_candidates(
                    candidates, frame, body, target, physics_state, query_cache,
                )
            finally:
                self.mode_profile, self.profile = sprint_mode, sprint_profile
            feasible = [candidate for candidate in candidates
                        if not candidate.blocked and not candidate.unsupported and not candidate.missing
                        and (not self._sync_takeoff_approach_active()
                             or self._sync_takeoff_advances(candidate, body, target))]
            walking_alignment = True
            mode_pending = False
            self._mode_pending_frames = 0
        if corner_neutral:
            feasible = corner_brake_replacements(feasible)
            if not feasible:
                self.state = FixedRouteState.RUNNING
                return self._decision(started, MovementV1(), "corner_speed_control", preview_missing)
        if feasible:
            terminal_completion_recovery = (
                completion is not None and not completion.contains(frame.body.position)
                and self._progress >= self._geometry.total_length - _EPSILON
                and self.config.handoff_entry_window is None
                and not self._sync_takeoff_approach_active()
            )

            def approaches_completion(candidate):
                if self._candidate_approaches_completion(candidate, body, target):
                    return True
                if not terminal_completion_recovery:
                    return False
                replay = self._ordinary_replays.get(candidate.movement)
                if replay is not None:
                    x, _, z = replay.trajectory[1].position
                else:
                    first = self._prepare_candidate_rollout(
                        body, candidate.movement, target, braking=False).states[1]
                    x, z = first.x, first.z
                return (self._completion_distance(x, z) + _EPSILON
                        < self._completion_distance(body.x, body.z))

            if (mode_pending and self.mode_profile is not None
                    and self.mode_profile.mode is MovementMode.SPRINT):
                activation = [candidate for candidate in feasible
                              if candidate.movement.forward > 0
                              and candidate.progress_gain > .005]
                if not activation:
                    self.state = FixedRouteState.UNSUPPORTED
                    return self._decision(
                        started, MovementV1(), "sprint_requires_forward_alignment",
                    )
                selected = min(activation, key=lambda candidate: (
                    candidate.score, candidate.movement.strafe,
                ))
            else:
                selected = min(feasible, key=lambda candidate: (
                    candidate.score, candidate.movement.forward, candidate.movement.strafe,
                ))
                # Wall proximity alone must not make a safe tracking input stop.
                if (self._goal_motion_reference_progress is not None
                        and not (corner_neutral or mode_pending)):
                    neutral = next((c for c in feasible if c.movement == MovementV1()), None)
                    if neutral is not None and abs(self._goal_motion_errors[MovementV1()]) <= .25:
                        selected = neutral
                if (self._goal_motion_reference_progress is None
                        and not (corner_neutral or mode_pending) and selected.movement == MovementV1()):
                    advancing_without_wall = [
                        candidate for candidate in feasible
                        if candidate.progress_gain > .005
                        and candidate.score - candidate.wall_score
                        < selected.score - selected.wall_score
                    ]
                    if advancing_without_wall:
                        selected = min(advancing_without_wall, key=self._candidate_key)
                # A completion region must remain reachable by safe ordinary
                # input despite neutral's support preference.
                if (self._goal_motion_reference_progress is None
                        and selected.progress_gain <= .005 and self._route.execution_contract is not None):
                    entering = [c for c in feasible
                                if (c.progress_gain > .005 or terminal_completion_recovery)
                                and completion is not None and not finish.at_goal
                                and approaches_completion(c)]
                    if entering:
                        selected = min(entering, key=self._candidate_key)
            deferred = [candidate for candidate in candidates
                        if candidate.missing and candidate.progress_gain > selected.progress_gain + 0.005]
            intentional_neutral = (self._goal_motion_reference_progress is not None
                                   and selected.movement == MovementV1()
                                   and self._goal_motion_errors[MovementV1()] <= .25
                                   and not self._goal_motion_endpoint_wait)
            if selected.progress_gain <= 0.005 and deferred and not intentional_neutral:
                self.state = FixedRouteState.NEEDS_INFORMATION
                missing = tuple(cell for candidate in deferred for cell in candidate.missing)
                return self._decision(started, MovementV1(),
                                      "forward_candidate_requires_information",
                                      (*missing, *preview_missing))
            if (self._goal_motion_reference_progress is None
                    and selected.movement == MovementV1()
                    and selected.progress_gain <= 0.005
                    and speed <= self.config.stopped_speed_blocks_per_second):
                advancing = [candidate for candidate in feasible
                             if candidate.progress_gain > .005
                             or (terminal_completion_recovery
                                 and approaches_completion(candidate))]
                if advancing:
                    selected = min(advancing, key=self._candidate_key)
                else:
                    if any(candidate.unsupported for candidate in candidates):
                        self.state = FixedRouteState.UNSUPPORTED
                        return self._decision(
                            started, MovementV1(), "forward_ground_material_unsupported",
                        )
                    return self._blocked_walk(
                        frame, physics_state, query_cache, started, finish, speed,
                        current_support, active_escape, "fixed_route_has_no_forward_control",
                    )
            self.state = FixedRouteState.RUNNING
            if (self._level_material_frame is not None
                    and self._goal_motion_reference_progress is None
                    and self.config.handoff_entry_window is None
                    and not self._sync_takeoff_approach_active()
                    and not (corner_neutral or mode_pending or walking_alignment or walking_deceleration)):
                selected = self._level_material_tracking_selection(
                    selected, candidates, frame, body, target, query_cache)
            if (selected.relaxed_eligible and self._route.risk_tiered_tracking.lookahead):
                actual = self._geometry.project_forward(body.x, body.z, self._progress)
                self._progress = max(self._progress, actual.progress)
                self._segment_index = max(self._segment_index, actual.segment_index)
                self._cross_track = actual.distance
            movement = (movement_for_ground_mode(self._fallback_mode_profile, selected.movement)
                        if walking_alignment else selected.movement)
            return self._goal_motion_decision(started, movement,
                                  ("ground_mode_confirmation_pending" if mode_pending
                                   else ("tracking_fixed_route_geometric_support"
                                         if geometric_ground_support
                                         else "tracking_fixed_route")),
                                  preview_missing, apply_ground_mode=not walking_alignment,
                                  scoring_movement=selected.movement,
                                  mode_confirmation=mode_pending)
        missing = tuple(cell for candidate in candidates for cell in candidate.missing)
        if subblock and not frame.body.is_on_ground:
            return self._ground_deviation(frame, started, "ordinary_ground_state_lost",
                                          actual_state, **recovery_options)
        if missing:
            self.state = FixedRouteState.NEEDS_INFORMATION
            return self._decision(started, MovementV1(), "local_motion_requires_information", missing)
        if any(candidate.unsupported for candidate in candidates):
            self.state = FixedRouteState.UNSUPPORTED
            return self._decision(started, MovementV1(), "local_geometry_unsupported")
        return self._blocked_walk(
            frame, physics_state, query_cache, started, finish, speed,
            current_support, active_escape, "no_safe_ground_candidate",
        )

    def _blocked_walk(
        self, frame: NavigationFrame, physics_state: PhysicsState | None,
        query_cache: WorldQueryCache, started: int, finish: _WalkFinish, speed: float,
        support: SupportResult, active_escape: _EdgeEscape | None, reason: str,
    ) -> FixedRouteDecision:
        if (not self._varying_height and active_escape is None
                and not finish.route_complete and frame.body.is_on_ground
                and speed <= self.config.stopped_speed_blocks_per_second
                and support.support_fraction < self.config.minimum_support_fraction
                and (self.mode_profile is None or self.mode_profile.mode is MovementMode.WALK)):
            escape = self._find_edge_escape(frame, physics_state, query_cache, support.support_fraction)
            if escape is not None:
                self._edge_escape = escape
                return self._edge_escape_hold(escape, started)
        self.state = FixedRouteState.BLOCKED
        return self._decision(started, MovementV1(), reason)

    def _find_edge_escape(
        self, frame: NavigationFrame, physics_state: PhysicsState | None,
        query_cache: WorldQueryCache, minimum_support: float,
    ) -> _EdgeEscape | None:
        assert self._geometry is not None
        neutral = MovementV1()
        for ticks in range(1, 7):
            best_movement = None
            best_progress = -math.inf
            for movement in _MOVEMENTS:
                if movement == neutral:
                    continue
                end = self._verified_edge_escape_end(
                    frame, physics_state, query_cache, movement, ticks, minimum_support,
                )
                if end is None:
                    continue
                progress = self._geometry.project(
                    end.position[0], end.position[2], self._progress, self._segment_index,
                    self.config.maximum_cross_track_blocks,
                ).progress
                if progress > best_progress:
                    best_progress = progress
                    best_movement = movement
            if best_movement is not None:
                return _EdgeEscape(frame.body.sequence_id, best_movement, ticks, minimum_support)
        return None

    def _verified_edge_escape_end(
        self, frame: NavigationFrame, physics_state: PhysicsState | None,
        query_cache: WorldQueryCache, movement: MovementV1, ticks: int, minimum_support: float,
    ) -> PhysicsState | None:
        result = verified_ground_route_candidate(
            frame, physics_state, movement, control_ticks=ticks,
            tail_ticks=self.config.maximum_recovery_ticks, minimum_support=minimum_support,
            profile=self.profile, query_cache=query_cache,
        )
        self._full_candidates += 1
        self._physics_steps += result.physics_steps
        if result.status is not QueryStatus.FEASIBLE:
            return None
        stopped = result.trajectory[-1]
        box = stopped.body_box
        support = query_support(box, frame.world, query_cache=query_cache)
        if _worst_support_fraction(box, support.support_fraction,
                                   self.config.motion_prediction_margin_blocks
                                   ) >= self.config.minimum_support_fraction:
            return stopped
        return None

    def _continue_edge_escape(
        self, frame: NavigationFrame, physics_state: PhysicsState | None,
        query_cache: WorldQueryCache, started: int,
    ) -> FixedRouteDecision | None:
        escape = self._edge_escape
        assert escape is not None
        end = self._verified_edge_escape_end(
            frame, physics_state, query_cache, escape.movement, escape.remaining_ticks,
            escape.minimum_support,
        )
        if end is None or end is physics_state:
            # With zero control ticks, the replay returns its input state once settled.
            self._edge_escape = None
            return None
        if escape.remaining_ticks:
            return self._edge_escape_hold(escape, started)
        return self._decision(started, MovementV1(), "edge_escape_release", input_lease_ticks=1)

    def _edge_escape_hold(self, escape: _EdgeEscape, started: int) -> FixedRouteDecision:
        escape.remaining_ticks -= 1
        self.state = FixedRouteState.RUNNING
        return self._decision(started, escape.movement, "edge_escape_hold", input_lease_ticks=1)

    def _successor_entry_contains(self, x: float, z: float) -> bool:
        """Accept observed entry onto the successor's first ground leg."""
        if self._successor_route is None or len(self._successor_route.points) < 2:
            return False
        first, second = self._successor_route.points[:2]
        dx, dz = second.x - first.x, second.z - first.z
        length_squared = dx * dx + dz * dz
        along = (x - first.x) * dx + (z - first.z) * dz
        if length_squared <= _EPSILON or not 0.0 <= along <= length_squared:
            return False
        geometry = _RouteGeometry(FixedRoute(self._successor_route.route_id, (first, second)))
        return geometry.project_current(x, z).distance <= self.config.endpoint_tolerance_blocks

    def _route_preview_missing(
        self, frame: NavigationFrame, query_cache: WorldQueryCache,
    ) -> tuple[BlockPos, ...]:
        """Ask for near-future headroom while the already-proven prefix keeps moving."""
        assert self._geometry is not None
        if self._subblock_frame is not None:
            return ()
        target_x, target_z = self._geometry.point_at(self._progress + 2.0)
        world, cache = self._level_ground_geometry(
            frame, frame.body.position, (target_x, frame.body.position[1], target_z), query_cache)
        result = sweep(
            frame.body.body_box,
            (target_x - frame.body.position[0], 0.0,
             target_z - frame.body.position[2]),
            world,
            query_cache=cache,
        )
        return result.missing_cells

    def _release_distance(self, body: PlanarBodyState,
                          target_speed_blocks_per_second: float) -> float:
        return ground_release_distance(body, target_speed_blocks_per_second, self.profile,
                                       self.config.maximum_recovery_ticks)

    def _needs_walking_deceleration(self, frame: NavigationFrame) -> bool:
        if (self._subblock_frame is not None or self.mode_profile is None or self.mode_profile.mode is not MovementMode.WALK
                or (self._entry_mode_profile is None and self._fallback_mode_profile is None
                    and self._tracking_sprint_profile is None)):
            return False
        # The planar Walk model clips to its calibrated speed. During the
        # Sprint tail, prove the actual inherited inertia with formal physics.
        walking_inertia = (self.profile.maximum_speed_blocks_per_second
                           * self.profile.velocity_retention_per_tick)
        vx, _, vz = frame.body.velocity_blocks_per_second
        return (frame.body.is_sprinting
                or math.hypot(vx, vz) > walking_inertia * 1.01)

    def _verify_walking_deceleration(
        self, frame: NavigationFrame, state: PhysicsState,
        candidates: list[_Candidate], *,
        query_cache: WorldQueryCache | None = None,
    ) -> list[_Candidate]:
        world = RecoveryPhysicsContext(frame.world, query_cache=query_cache)
        checked = []
        for candidate in candidates:
            if candidate.blocked or candidate.unsupported or candidate.missing:
                checked.append(candidate)
                continue
            authorized = self._authorized_level_material_candidate(candidate)
            if authorized is not None:
                checked.append(authorized)
                continue
            result = evaluate_ground_rollout(
                frame, state, candidate.movement,
                control_ticks=self._frame_lease_ticks,
                tail_ticks=self.config.maximum_recovery_ticks,
                minimum_support=self.config.minimum_support_fraction,
                recovery_world=world,
            )
            self._full_candidates += 1
            self._physics_steps += result.physics_steps
            if (self._goal_motion_reference_progress is not None and candidate.movement.sprint
                    and any(self._beyond_goal(point.position[0], point.position[2])
                            for point in result.trajectory)):
                self._goal_motion_sprint_endpoint_veto = True
            follows_route = all(
                abs(point.position[1] - frame.body.position[1]) <= .10
                and self._geometry.project_current(
                    point.position[0], point.position[2],
                ).distance <= self.config.maximum_cross_track_blocks
                and (self._goal_motion_reference_progress is None
                    or not self._beyond_goal(point.position[0], point.position[2]))
                for point in result.trajectory
            )
            adjusted_score = candidate.score
            if self._goal_motion_reference_progress is not None and len(result.trajectory) > 1:
                first = result.trajectory[1]
                original = self._goal_motion_scores[candidate.movement]['lower_bound_score']
                score = self._goal_motion_score(candidate.movement, first.position[0], first.position[2])
                adjusted_score = candidate.score - original + score
            checked.append(_Candidate(
                candidate.movement, adjusted_score, result.missing_cells,
                not result.completed or not follows_route,
                result.failure in ("invalid_start_state", "unsupported_physics"),
                candidate.progress_gain, candidate.full_replay_eligible,
                candidate.relaxed_eligible, candidate.relaxed_reason, candidate.wall_score,
            ))
        return checked

    @staticmethod
    def _candidate_key(candidate: _Candidate) -> tuple[float, int, int]:
        return (
            candidate.score,
            candidate.movement.forward,
            candidate.movement.strafe,
        )

    def _replay_rejected_candidates(
        self, candidates: list[_Candidate], frame: NavigationFrame,
        body: PlanarBodyState, target: tuple[float, float],
        physics_state: PhysicsState | None, query_cache: WorldQueryCache,
    ) -> list[_Candidate]:
        from mc2p.motion_nav.actions.registry import ACTION_REGISTRY
        from mc2p.motion_nav.action_route import WalkSegment
        if (not ground_route_state_matches(frame, physics_state)
                or not ACTION_REGISTRY.for_type(WalkSegment).permits_rejected_candidate_replay(
                    self.mode_profile)):
            return candidates
        assert self._geometry is not None
        feasible = [c for c in candidates if not c.blocked and not c.unsupported and not c.missing
                    and (not self._sync_takeoff_approach_active()
                         or self._sync_takeoff_advances(c, body, target))]
        winner = min(feasible, key=self._candidate_key) if feasible else None
        rejected = sorted((self._prepare_candidate_rollout(body, c.movement, target, braking=False)
                           for c in candidates if c.full_replay_eligible and not c.missing
                           and not c.unsupported), key=self._rollout_key)
        replacements = {}
        completion = (None if self._route.execution_contract is None else
                      self._route.execution_contract.completion_region)
        for rollout in rejected:
            if self._full_candidates >= 3:
                break
            region_approach = (completion is not None and not completion.contains(frame.body.position)
                               and self._completion_distance(rollout.tracking_end.x,
                                                             rollout.tracking_end.z) + _EPSILON
                                   < self._completion_distance(body.x, body.z))
            if (winner is not None and self._rollout_key(rollout) >= self._candidate_key(winner)
                    and not region_approach):
                if completion is not None:
                    continue
                break
            self._full_candidates += 1
            result = verified_ground_route_candidate(
                frame, physics_state, rollout.movement,
                control_ticks=self._frame_lease_ticks,
                tail_ticks=self.config.maximum_recovery_ticks,
                minimum_support=self.config.minimum_support_fraction,
                profile=self.profile, query_cache=query_cache,
            )
            self._physics_steps += result.physics_steps
            self._ordinary_replays[rollout.movement] = result
            if result.status is not QueryStatus.FEASIBLE or result.tracking_end is None:
                continue
            projections = [self._geometry.project(
                state.position[0], state.position[2], self._progress,
                self._segment_index, self.config.maximum_cross_track_blocks,
            ) for state in result.trajectory]
            if any(p.distance > self.config.maximum_cross_track_blocks for p in projections):
                continue
            # Contact must still advance on each leased tick. A head-on wall
            # cannot buy another lease by approaching it on only the first tick.
            if any(state.horizontal_collision and after.progress <= before.progress + _EPSILON
                   and not (completion is not None and completion.contains(state.position))
                   for state, before, after in zip(result.trajectory[1:self._frame_lease_ticks+1],
                                                    projections, projections[1:])):
                continue
            end = result.tracking_end
            projection = projections[self._frame_lease_ticks]
            gain = projection.progress - self._progress
            region_gain = (0. if completion is None else
                           self._completion_distance(body.x, body.z)
                           - self._completion_distance(end.position[0], end.position[2]))
            enters_region = completion is not None and completion.contains(end.position)
            if gain <= .005 and region_gain <= .005 and not enters_region:
                continue
            gain = max(gain, region_gain, .006 if enters_region else 0.)
            input_switch = (rollout.movement.forward != self._previous_movement.forward
                            or rollout.movement.strafe != self._previous_movement.strafe)
            score = (math.hypot(end.position[0] - target[0], end.position[2] - target[1]) * 2
                     + projection.distance * 5 - gain * 7 + (.04 if input_switch else 0)
                     + max(0., self.config.preferred_support_fraction - result.minimum_support)**2 * 10)
            candidate = _Candidate(rollout.movement, score, (), False, False, gain)
            if self._goal_motion_reference_progress is not None:
                first = result.trajectory[1]
                if any(self._beyond_goal(s.position[0], s.position[2]) for s in result.trajectory[1:]):
                    continue
                score = (self._goal_motion_score(rollout.movement, first.position[0], first.position[2])
                         + max(0., self.config.preferred_support_fraction-result.minimum_support)**2*10)
                candidate = replace(candidate, score=score)
                self._record_goal_motion_candidate(candidate)
            replacements[rollout.movement] = candidate
            if ((not self._sync_takeoff_approach_active()
                    or self._sync_takeoff_advances(candidate, body, target))
                    and (winner is None
                         or self._candidate_key(candidate) < self._candidate_key(winner))):
                winner = candidate
        return [replacements.get(c.movement, c) for c in candidates]


    def _candidate_approaches_completion(self, candidate, body, target) -> bool:
        replay = self._ordinary_replays.get(candidate.movement)
        if replay is not None and replay.tracking_end is not None:
            x, _, z = replay.tracking_end.position
        else:
            end = self._prepare_candidate_rollout(body, candidate.movement, target,
                                                 braking=False).tracking_end
            x, z = end.x, end.z
        return self._completion_distance(x, z)+_EPSILON < self._completion_distance(body.x, body.z)

    def _completion_distance(self, x: float, z: float) -> float:
        b = self._route.execution_contract.completion_region.bounds
        return math.hypot(max(b.min_x-x, x-b.max_x, 0.),
                          max(b.min_z-z, z-b.max_z, 0.))


    @staticmethod
    def _rollout_key(rollout: _CandidateRollout) -> tuple[float, int, int]:
        return (
            rollout.base_score,
            rollout.movement.forward,
            rollout.movement.strafe,
        )

    def _ranked_tracking_candidates(
        self,
        frame: NavigationFrame,
        body: PlanarBodyState,
        target: tuple[float, float],
        query_cache: WorldQueryCache,
        *, deceleration_state: PhysicsState | None = None,
        require_relaxed_control: bool = False,
        replay_state: PhysicsState | None = None,
        forward_only: bool = False,
    ) -> list[_Candidate]:
        """Validate only candidates that can still beat the proven safe winner.

        Geometry penalties are nonnegative. With lookahead enabled the minimum
        of the strict and forward geometric scores bounds ordinary final scores.
        Only candidates eligible for final selection can justify pruning. Keep
        the existing progress, information and formal-replay preferences covered
        separately; formal replay does not obey this geometric lower bound.
        """
        rollouts = tuple(
            self._prepare_candidate_rollout(body, movement, target, braking=False)
            for movement in _MOVEMENTS if not forward_only or movement.forward > 0
        )
        lookahead = (self._route.risk_tiered_tracking.enabled
                     and self._route.risk_tiered_tracking.lookahead)
        replay_possible = False
        if lookahead and ground_route_state_matches(frame, replay_state):
            from mc2p.motion_nav.actions.registry import ACTION_REGISTRY
            from mc2p.motion_nav.action_route import WalkSegment
            replay_possible = ACTION_REGISTRY.for_type(WalkSegment).permits_rejected_candidate_replay(
                self.mode_profile)
        if lookahead and replay_possible and deceleration_state is not None:
            # In the Walk fallback, each formal deceleration verification also
            # consumes the existing replay budget. Preserve that budget exactly.
            candidates = [self._evaluate_candidate(frame, body, rollout.movement,
                target, braking=False, query_cache=query_cache, rollout=rollout)
                for rollout in rollouts]
            return self._verify_walking_deceleration(frame, deceleration_state, candidates,
                                                    query_cache=query_cache)
        forward_scores = ({rollout.movement: self._lookahead_tracking_score(body, rollout)
                           for rollout in rollouts} if lookahead else {})

        def lower_key(rollout: _CandidateRollout) -> tuple[float, int, int]:
            if not lookahead:
                return self._rollout_key(rollout)
            return (min(rollout.base_score, forward_scores[rollout.movement][0]),
                    rollout.movement.forward, rollout.movement.strafe)

        ordered = tuple(sorted(rollouts, key=lower_key))
        evaluated: dict[tuple[int, int], _Candidate] = {}

        def evaluate(rollout: _CandidateRollout) -> _Candidate:
            key = (rollout.movement.forward, rollout.movement.strafe)
            candidate = evaluated.get(key)
            if candidate is None:
                candidate = self._evaluate_candidate(
                    frame, body, rollout.movement, target, braking=False,
                    query_cache=query_cache, rollout=rollout,
                )
                if deceleration_state is not None:
                    # A planar winner is usable only after the inherited inertia
                    # passes the complete formal lease and release-tail proof.
                    candidate = self._verify_walking_deceleration(
                        frame, deceleration_state, [candidate], query_cache=query_cache,
                    )[0]
                evaluated[key] = candidate
                self._record_goal_motion_candidate(candidate)
            return candidate

        if self._goal_motion_reference_progress is not None:
            evaluate(next(rollout for rollout in rollouts if rollout.movement == MovementV1()))

        selected: _Candidate | None = None
        for rollout in ordered:
            if (selected is not None
                    and lower_key(rollout) >= self._candidate_key(selected)):
                break
            candidate = evaluate(rollout)
            if (not candidate.blocked and not candidate.unsupported
                    and not candidate.missing
                    and (not require_relaxed_control
                         or (candidate.relaxed_eligible and candidate.movement != MovementV1()))
                    and (not self._sync_takeoff_approach_active()
                         or self._sync_takeoff_advances(candidate, body, target))
                    and (selected is None
                         or self._candidate_key(candidate) < self._candidate_key(selected))):
                selected = candidate

        if selected is None:
            for rollout in ordered:
                evaluate(rollout)
        else:
            neutral_selected = selected.movement == MovementV1()
            if selected.progress_gain <= 0.005 or neutral_selected:
                for rollout in ordered:
                    possible_gain = (max(rollout.progress_gain, forward_scores[rollout.movement][1])
                                     if lookahead else rollout.progress_gain)
                    # Completion and stopped-neutral preferences use an absolute
                    # .005 threshold; information deferral uses winner + .005.
                    # Coasting on zero input still needs every safe advancing
                    # option used by the wall-penalty replacement preference.
                    required_gain = (.005 if neutral_selected else
                        min(.005, selected.progress_gain + .005)
                        if lookahead else selected.progress_gain + .005)
                    if possible_gain > required_gain:
                        evaluate(rollout)
            if (selected.movement == MovementV1()
                    and selected.progress_gain <= 0.005
                    and math.hypot(body.velocity_x, body.velocity_z)
                    <= self.config.stopped_speed_blocks_per_second):
                for rollout in ordered:
                    evaluate(rollout)

        if self._sync_takeoff_approach_active() and not any(
                not c.blocked and not c.unsupported and not c.missing
                and self._sync_takeoff_advances(c, body, target)
                for c in evaluated.values()):
            for rollout in ordered:
                evaluate(rollout)
        if lookahead and replay_possible and selected is not None:
            # Formal replay can change both score and gain, so the two-score
            # lower bound does not apply to it. Discover every unvalidated
            # rejection that the unchanged replay loop could consider. A replay
            # winner only improves, hence this initial winner is conservative.
            feasible = [c for c in evaluated.values()
                        if not c.blocked and not c.unsupported and not c.missing
                        and (not self._sync_takeoff_approach_active()
                             or self._sync_takeoff_advances(c, body, target))]
            winner = min(feasible, key=self._candidate_key) if feasible else None
            completion = (None if self._route.execution_contract is None else
                          self._route.execution_contract.completion_region)
            for rollout in ordered:
                region_approach = (completion is not None
                    and not completion.contains(frame.body.position)
                    and self._completion_distance(rollout.tracking_end.x,
                                                  rollout.tracking_end.z) + _EPSILON
                        < self._completion_distance(body.x, body.z))
                if (winner is None or self._rollout_key(rollout) < self._candidate_key(winner)
                        or region_approach):
                    evaluate(rollout)
        return [
            evaluated[(movement.forward, movement.strafe)]
            for movement in _MOVEMENTS
            if (movement.forward, movement.strafe) in evaluated
        ]

    def _entry_window_distance(self, x: float, z: float, inset: float = 0.02) -> float:
        window = self._walk_entry_window()
        assert window is not None
        dx, dz = window.horizontal_approach_direction
        offset_x = x - window.reference_point[0]
        offset_z = z - window.reference_point[2]
        longitudinal = offset_x * dx + offset_z * dz
        lateral = abs(-offset_x * dz + offset_z * dx)
        along = max(window.minimum_longitudinal_offset_blocks + inset - longitudinal,
                    longitudinal - window.maximum_longitudinal_offset_blocks + inset, 0.0)
        across = max(lateral - window.maximum_lateral_offset_blocks + inset, 0.0)
        return math.hypot(along, across)

    def _brake(self, frame: NavigationFrame, body: PlanarBodyState, started: int,
               *, hold_position: bool, reason: str,
               query_cache: WorldQueryCache,
               physics_state: PhysicsState | None = None) -> FixedRouteDecision:
        target = (body.x, body.z) if hold_position else (
            self._geometry.goal.x, self._geometry.goal.z  # type: ignore[union-attr]
        )
        if not hold_position and self.config.handoff_entry_window is not None:
            window = self.config.handoff_entry_window
            dx, dz = window.horizontal_approach_direction
            offset_x = body.x - window.reference_point[0]
            offset_z = body.z - window.reference_point[2]
            lateral = max(
                -window.maximum_lateral_offset_blocks,
                min(window.maximum_lateral_offset_blocks,
                    -offset_x * dz + offset_z * dx),
            )
            longitudinal = min(
                0.0,
                (window.minimum_longitudinal_offset_blocks
                 + window.maximum_longitudinal_offset_blocks) * 0.5,
            )
            # The next action accepts a corridor, not one exact centre point.
            # Preserve an already-valid lateral lane while braking along the
            # approach direction, otherwise tiny centring corrections create
            # sideways velocity and can prevent the handoff forever.
            target = (
                window.reference_point[0] + dx * longitudinal - dz * lateral,
                window.reference_point[2] + dz * longitudinal + dx * lateral,
            )
        candidates = self._ranked_braking_candidates(
            frame, body, target, query_cache,
        )
        if self._needs_walking_deceleration(frame) and physics_state is not None:
            candidates = self._verify_walking_deceleration(frame, physics_state, candidates,
                                                           query_cache=query_cache)
        completion = (None if self._route.execution_contract is None else
                      self._route.execution_contract.completion_region)
        neutral = next((c for c in candidates if c.movement == MovementV1()), None)
        if self._entry_window_scoring:
            if neutral is None:
                neutral = self._evaluate_candidate(frame, body, MovementV1(), target,
                    braking=True, query_cache=query_cache)
            stop = self._prepare_candidate_rollout(
                body, MovementV1(), target, braking=True).states[-1]
            if (not neutral.blocked and not neutral.unsupported and not neutral.missing
                    and self._entry_window_distance(stop.x, stop.z, 0.0) <= 0.0
                    and (completion is None
                         or completion.contains((stop.x, frame.body.position[1], stop.z)))):
                return self._decision(started, MovementV1(), reason)
        if not hold_position and completion is not None:
            if neutral is None:
                neutral = self._evaluate_candidate(frame, body, MovementV1(), target,
                    braking=True, query_cache=query_cache)
            stopped = self._prepare_candidate_rollout(body, MovementV1(), target, braking=True).states
            if (not neutral.blocked and not neutral.unsupported and not neutral.missing
                    and all(completion.contains((s.x, frame.body.position[1], s.z)) for s in stopped)):
                return self._decision(started, MovementV1(), reason)
        if (not hold_position and completion is not None and neutral is not None
                and neutral.full_replay_eligible and not neutral.missing and not neutral.unsupported
                and self._full_candidates < 3 and ground_route_state_matches(frame, physics_state)):
            self._full_candidates += 1
            reviewed = verified_ground_route_candidate(frame, physics_state, MovementV1(),
                control_ticks=self._frame_lease_ticks, tail_ticks=self.config.maximum_recovery_ticks,
                minimum_support=self.config.minimum_support_fraction, profile=self.profile,
                query_cache=query_cache)
            self._physics_steps += reviewed.physics_steps
            if (reviewed.status is QueryStatus.FEASIBLE
                    and all(self._geometry.project_current(s.position[0], s.position[2]).distance
                            <= self.config.maximum_cross_track_blocks for s in reviewed.trajectory)
                    and completion.contains(reviewed.trajectory[-1].position)):
                return self._decision(started, MovementV1(), reason)
        feasible = [candidate for candidate in candidates
                    if not candidate.blocked and not candidate.unsupported and not candidate.missing]
        if feasible:
            selected = min(feasible, key=lambda candidate: (candidate.score, candidate.movement.forward,
                                                              candidate.movement.strafe))
            return self._decision(started, selected.movement, reason)
        missing = tuple(cell for candidate in candidates for cell in candidate.missing)
        if missing:
            # Releasing input is the bounded fallback when a more forceful brake cannot be proven.
            return self._decision(started, MovementV1(), "braking_release_requires_information", missing)
        if any(candidate.unsupported for candidate in candidates):
            self.state = FixedRouteState.UNSUPPORTED
            return self._decision(started, MovementV1(), "braking_release_unsupported_geometry")
        return self._decision(started, MovementV1(), "braking_release_no_safe_reverse")

    def _ranked_braking_candidates(
        self,
        frame: NavigationFrame,
        body: PlanarBodyState,
        target: tuple[float, float],
        query_cache: WorldQueryCache,
    ) -> list[_Candidate]:
        """Validate only braking controls that can still win the safe ranking."""
        rollouts = tuple(
            self._prepare_candidate_rollout(body, movement, target, braking=True)
            for movement in _MOVEMENTS
        )
        ordered = tuple(sorted(rollouts, key=self._rollout_key))
        evaluated: list[_Candidate] = []
        selected: _Candidate | None = None
        for rollout in ordered:
            if (selected is not None
                    and self._rollout_key(rollout) >= self._candidate_key(selected)):
                break
            candidate = self._evaluate_candidate(
                frame, body, rollout.movement, target, braking=True,
                query_cache=query_cache, rollout=rollout,
            )
            evaluated.append(candidate)
            if (not candidate.blocked and not candidate.unsupported
                    and not candidate.missing
                    and (selected is None
                         or self._candidate_key(candidate)
                         < self._candidate_key(selected))):
                selected = candidate
        if selected is None:
            evaluated_movements = {
                (candidate.movement.forward, candidate.movement.strafe)
                for candidate in evaluated
            }
            for rollout in ordered:
                key = (rollout.movement.forward, rollout.movement.strafe)
                if key not in evaluated_movements:
                    evaluated.append(self._evaluate_candidate(
                        frame, body, rollout.movement, target, braking=True,
                        query_cache=query_cache, rollout=rollout,
                    ))
        return evaluated

    def _prepare_candidate_rollout(
        self,
        body: PlanarBodyState,
        movement: MovementV1,
        target: tuple[float, float],
        *,
        braking: bool,
        max_segment_index: int | None = None,
    ) -> _CandidateRollout:
        forward, strafe = movement.forward, movement.strafe
        if body.is_using_item:
            forward, strafe = scale_item_use_axes(forward, strafe)
        control = GroundControl(forward, -strafe, body.yaw_radians)
        # A stream interruption can leave the selected input active for its full
        # lease. Validate every leased tick, then neutral input until the model
        # reaches the same stopped threshold used by completion.
        neutral = GroundControl(0, 0, body.yaw_radians)
        lease_controls = (control,) * self._frame_lease_ticks
        lease_states = predict_ground(body, lease_controls, self.profile)
        tracking_end = lease_states[-1]
        released = tracking_end
        states = list(lease_states)
        neutral_direction = control_world_direction(neutral)
        for _ in range(self.config.maximum_recovery_ticks):
            if math.hypot(released.velocity_x, released.velocity_z) <= (
                    self.config.stopped_speed_blocks_per_second):
                break
            released = _step_ground(released, neutral, self.profile, direction=neutral_direction)
            states.append(released)
        released_speed = math.hypot(released.velocity_x, released.velocity_z)
        if released_speed > self.config.stopped_speed_blocks_per_second:
            return _CandidateRollout(
                movement, tuple(states), tracking_end, math.inf,
                -math.inf, -math.inf, False, True,
            )
        # Completion may report stopped at 0.1 block/s, but collision safety must
        # still cover all remaining neutral-input drift. The calibrated model has
        # geometric decay, so its infinite tail has a closed-form displacement.
        retention = self.profile.velocity_retention_per_tick
        if released_speed > _EPSILON:
            if retention >= 1.0:
                return _CandidateRollout(
                    movement, tuple(states), tracking_end, math.inf,
                    -math.inf, -math.inf, False, True,
                )
            scale = self.profile.tick_seconds / (1.0 - retention)
            states.append(PlanarBodyState(
                released.x + released.velocity_x * scale,
                released.z + released.velocity_z * scale,
                0.0, 0.0, released.yaw_radians,
            ))
        end = states[-1] if braking else tracking_end
        sprint_tracking = (not braking and self.mode_profile is not None
                           and self.mode_profile.mode is MovementMode.SPRINT)
        scoring_geometry = self._geometry
        if sprint_tracking and self._handoff_scoring_geometry is not None:
            # A moving ground interface is not a stopping target. Use only the
            # admitted successor's straight prefix for tracking;
            # the current action's endpoint and handoff timing remain unchanged.
            scoring_geometry = self._handoff_scoring_geometry
            if target == (self._geometry.goal.x, self._geometry.goal.z):
                speed = math.hypot(body.velocity_x, body.velocity_z)
                lookahead = min(self.config.lookahead_max_blocks,
                    max(self.config.lookahead_min_blocks,
                        self.config.lookahead_min_blocks + speed * .18))
                target = scoring_geometry.point_at(self._progress + lookahead)
        end_speed = math.hypot(end.velocity_x, end.velocity_z)
        distance_to_target = math.hypot(end.x - target[0], end.z - target[1])
        if (braking and self._route.execution_contract is not None
                and self._route.execution_contract.completion_region is not None
                and target == (self._geometry.goal.x, self._geometry.goal.z)):
            distance_to_target = self._completion_distance(end.x, end.z)
        if braking and self._entry_window_scoring:
            distance_to_target = self._entry_window_distance(end.x, end.z)
        if sprint_tracking:
            # Feed each leased tick through the existing neighbor gate. A
            # two-tick Sprint endpoint can already be beyond the old node's
            # advance radius even though the first tick legally entered it.
            projection = _Projection(self._progress, self._cross_track, self._segment_index)
            for leased in lease_states[1:]:
                projection = scoring_geometry.project(
                    leased.x, leased.z, projection.progress, projection.segment_index,
                    self.config.maximum_cross_track_blocks)
        else:
            projection = self._geometry.project(
                end.x, end.z, self._progress, self._segment_index,
                self.config.maximum_cross_track_blocks,
                max_segment_index=max_segment_index,
            )  # type: ignore[union-attr]
        projection = self._continuation_projection(projection, end.x, end.z)
        raw_progress_gain = projection.progress - self._progress
        cross_track_blocked = (
            not braking
            and projection.distance > self.config.maximum_cross_track_blocks
        )
        progress_gain = (
            raw_progress_gain if braking else max(-0.25, raw_progress_gain)
        )
        if braking:
            base_score = end_speed * 8.0 + distance_to_target * 12.0
        else:
            base_score = self._tracking_base_score(
                movement, distance_to_target, projection.distance, progress_gain)
            if self._goal_motion_reference_progress is not None:
                first = lease_states[1]
                base_score = self._goal_motion_score(movement, first.x, first.z)
                cross_track_blocked = cross_track_blocked or any(
                    self._beyond_goal(state.x, state.z) for state in states[1:])
        return _CandidateRollout(
            movement, tuple(states), tracking_end, base_score,
            progress_gain, raw_progress_gain, cross_track_blocked, False,
        )

    def _tracking_base_score(self, movement: MovementV1, distance_to_target: float,
                             cross_track: float, progress_gain: float) -> float:
        switched = (movement.forward != self._previous_movement.forward
                    or movement.strafe != self._previous_movement.strafe)
        return (distance_to_target * 2.0 + cross_track * _CROSS_TRACK_SCORE_WEIGHT
                - progress_gain * 7.0 + (0.04 if switched else 0.0)
                + (0.30 if movement == MovementV1() else 0.0))

    def _lookahead_tracking_score(
        self, body: PlanarBodyState, rollout: _CandidateRollout,
    ) -> tuple[float, float]:
        """Geometric score and gain shared by final scoring and lazy bounds."""
        if self._goal_motion_reference_progress is not None:
            return rollout.base_score, rollout.progress_gain
        scoring_geometry = (self._handoff_scoring_geometry
            if self.mode_profile is not None and self.mode_profile.mode is MovementMode.SPRINT
            and self._handoff_scoring_geometry is not None else self._geometry)
        actual = scoring_geometry.project_forward(body.x, body.z, self._progress)
        speed = math.hypot(body.velocity_x, body.velocity_z)
        lookahead = min(self.config.lookahead_max_blocks,
            max(self.config.lookahead_min_blocks, self.config.lookahead_min_blocks + speed * .18))
        forward_target = scoring_geometry.point_at(actual.progress + lookahead)
        end = rollout.tracking_end
        projection = scoring_geometry.project_forward(end.x, end.z, actual.progress)
        progress_gain = max(-.25, projection.progress - actual.progress)
        return (self._tracking_base_score(rollout.movement,
            math.hypot(end.x-forward_target[0], end.z-forward_target[1]),
            projection.distance, progress_gain), progress_gain)

    def _full_cube_support_reason(self, box: Aabb, query_cache: WorldQueryCache) -> str | None:
        """Require every swept foot cell to be a known, same-height full cube."""
        y = math.floor(box.min_y - _EPSILON)
        if abs(y + 1.0 - box.min_y) > _EPSILON:
            return "non_integer_support_height"
        for x in range(math.floor(box.min_x + _EPSILON), math.floor(box.max_x - _EPSILON) + 1):
            for z in range(math.floor(box.min_z + _EPSILON), math.floor(box.max_z - _EPSILON) + 1):
                fact = query_cache.cell((x, y, z))
                if fact.block is None:
                    return "support_unknown_or_edge"
                if fact.block.fluid or fact.block.collision_kind != "full_cube":
                    return "support_not_full_cube"
                if fact.block.material_key not in self.profile.support_materials:
                    return "support_material_unsupported"
                if not self.profile.allows_support(fact.block):
                    return "support_motion_trait_unsupported"
        return None

    def _evaluate_candidate(self, frame: NavigationFrame, body: PlanarBodyState,
                            movement: MovementV1, target: tuple[float, float],
                            *, braking: bool,
                            query_cache: WorldQueryCache,
                            rollout: _CandidateRollout | None = None) -> _Candidate:
        if rollout is None:
            rollout = self._prepare_candidate_rollout(
                body, movement, target, braking=braking,
            )
        if rollout.unsupported:
            return _Candidate(movement, math.inf, (), False, True, -math.inf)
        if self._subblock_frame is not None:
            # Rank by the first effective tick. The selected input alone is
            # checked for the longer lease at the decision boundary.
            sprint = (not braking and self.mode_profile is not None
                      and self.mode_profile.mode is MovementMode.SPRINT)
            command = movement_for_ground_mode(self.mode_profile, movement) if sprint else movement
            result = self._authorize_subblock_walk(command, 1)
            score, gain = rollout.base_score, rollout.progress_gain
            if result.tracking_end is not None and result.status is QueryStatus.FEASIBLE:
                x, _, z = result.tracking_end.position
                geometry = self._handoff_scoring_geometry if sprint else None
                actual = (geometry or self._geometry).project(
                    x, z, self._progress, self._segment_index, self.config.maximum_cross_track_blocks)
                gain = actual.progress - self._progress
                if not braking and self._goal_motion_reference_progress is None:
                    score = max(score, self._tracking_base_score(movement,
                        math.hypot(x - target[0], z - target[1]), actual.distance, gain))
            return _Candidate(movement, score, result.missing_cells,
                              result.status is QueryStatus.BLOCKED,
                              result.status is QueryStatus.UNSUPPORTED, gain)
        if (self._goal_motion_reference_progress is not None
                and any(self._beyond_goal(state.x, state.z) for state in rollout.states[1:])):
            return _Candidate(movement, math.inf, (), True, False, rollout.progress_gain)
        states = rollout.states
        geometry_world, geometry_cache = frame.world, query_cache
        if self._level_snow_frame is not None:
            y = frame.body.position[1]
            geometry_world, geometry_cache = self._level_ground_geometry(
                frame, (min(s.x for s in states), y, min(s.z for s in states)),
                (max(s.x for s in states), y, max(s.z for s in states)), query_cache)
        missing: set[BlockPos] = set()
        support_penalty = 0.0
        wall_penalty = 0.0
        margin = self.config.motion_prediction_margin_blocks
        support_box = frame.body.body_box
        previous_state = body
        blocked = False
        unsupported = False
        full_replay_eligible = False
        experiment = self._route.risk_tiered_tracking
        relaxed_reason = "disabled"
        if experiment.enabled:
            relaxed_reason = ("traversal_plan" if self._traversal_plan is not None
                else "inherited_sprint_deceleration" if self._needs_walking_deceleration(frame)
                else self._full_cube_support_reason(support_box, query_cache) or "eligible")
        for state in states[1:]:
            delta = (state.x - previous_state.x, 0.0, state.z - previous_state.z)
            collision_box = _directional_prediction_box(
                support_box, delta, margin,
            )
            collision = sweep(
                collision_box, delta, geometry_world,
                query_cache=geometry_cache,
            )
            if (self.profile.motion_catalog is not None
                    and not self.profile.allows_occupancy_cells(
                        geometry_world, occupied_cells_for_sweep(collision_box, delta), geometry_cache)):
                unsupported = True
                break
            if collision.status is QueryStatus.UNSUPPORTED:
                unsupported = True
                break
            if collision.status is QueryStatus.BLOCKED:
                blocked = True
                full_replay_eligible = not collision.missing_cells
                break
            if collision.status is QueryStatus.NEEDS_INFORMATION:
                missing.update(collision.missing_cells)
            next_collision_box = collision_box.moved(*delta)
            next_support_box = support_box.moved(*delta)
            support = query_support(
                next_support_box, geometry_world,
                query_cache=geometry_cache,
            )
            support_evidence = [support]
            actual_span = (
                math.floor(next_support_box.min_x + _EPSILON),
                math.floor(next_support_box.max_x - _EPSILON),
                math.floor(next_support_box.min_z + _EPSILON),
                math.floor(next_support_box.max_z - _EPSILON),
            )
            uncertainty_span = (
                math.floor(next_collision_box.min_x + _EPSILON),
                math.floor(next_collision_box.max_x - _EPSILON),
                math.floor(next_collision_box.min_z + _EPSILON),
                math.floor(next_collision_box.max_z - _EPSILON),
            )
            if uncertainty_span != actual_span:
                # The expanded box is only an evidence envelope here. Its area
                # is never counted as real foot contact; it merely discovers a
                # material or unknown cell that position error could enter.
                support_evidence.append(query_support(
                    next_collision_box, geometry_world,
                    query_cache=geometry_cache,
                ))
            if relaxed_reason == "eligible":
                # Cover the whole step, including the observed starting box and
                # prediction envelope, rather than only a small contact fraction.
                foot_sweep = Aabb(min(support_box.min_x, next_collision_box.min_x),
                    support_box.min_y, min(support_box.min_z, next_collision_box.min_z),
                    max(support_box.max_x, next_collision_box.max_x), support_box.max_y,
                    max(support_box.max_z, next_collision_box.max_z))
                relaxed_reason = self._full_cube_support_reason(foot_sweep, query_cache) or "eligible"
            for evidence in support_evidence:
                if evidence.missing_cells and relaxed_reason == "eligible":
                    relaxed_reason = "unknown_cells"
                if evidence.status is QueryStatus.UNSUPPORTED:
                    unsupported = True
                    break
                if evidence.status is QueryStatus.BLOCKED:
                    blocked = True
                    full_replay_eligible = not evidence.missing_cells
                    break
                if evidence.status is QueryStatus.NEEDS_INFORMATION:
                    missing.update(evidence.missing_cells)
                if (evidence.status is QueryStatus.FEASIBLE
                        and (not self.profile.support_materials
                             or not self.profile.allows_support_materials(evidence.support_materials))):
                    unsupported = True
                    break
            if blocked or unsupported:
                break
            worst_support = _worst_support_fraction(
                next_support_box, support.support_fraction, margin,
            )
            if worst_support < self.config.minimum_support_fraction:
                blocked = True
                full_replay_eligible = not missing
                break
            shortfall = max(0.0, self.config.preferred_support_fraction - worst_support)
            support_penalty += shortfall * shortfall
            wall_penalty += _horizontal_wall_penalty(
                next_collision_box, frame.world,
                self.config.wall_soft_margin_blocks, query_cache,
            )
            support_box = next_support_box
            previous_state = state
        if blocked or unsupported:
            return _Candidate(
                movement, math.inf, tuple(sorted(missing)), blocked, unsupported, -math.inf,
                full_replay_eligible, False,
                "collision_or_unsupported" if experiment.enabled else "disabled",
            )
        if missing and experiment.enabled:
            relaxed_reason = "unknown_cells"
        strict_entry_distance = self._route.strict_entry_distance_blocks
        if strict_entry_distance is None and self._sync_takeoff_target is not None:
            # Arming may happen at the beginning of a long final Walk leg.
            # Its original endpoint is the strict entry, even after approach
            # geometry appends a takeoff-direction guide beyond that endpoint.
            strict_entry_distance = _RouteGeometry(self._route).total_length
        if relaxed_reason == "eligible" and strict_entry_distance is not None:
            projection = self._geometry.project_forward(body.x, body.z, self._progress)
            release_distance = sum(math.hypot(b.x-a.x, b.z-a.z)
                                   for a, b in zip(states, states[1:]))
            if strict_entry_within_release(strict_entry_distance, projection.progress,
                    projection.distance, release_distance, self.config.endpoint_tolerance_blocks):
                relaxed_reason = "strict_entry_within_release_distance"
        relaxed = relaxed_reason == "eligible"
        # The full release tail above answers whether the selected input remains
        # safe if the stream disappears.  It must not also define which movement
        # best follows the route: that would rank every action by its eventual
        # stopped position and can prefer neutral input at a corner.  Tracking
        # utility uses the end of the input lease; braking still uses the stopped
        # state because settling is its purpose.
        if rollout.cross_track_blocked and not (relaxed and experiment.deviation_scoring):
            return _Candidate(
                movement, math.inf, tuple(sorted(missing)), True, False,
                rollout.raw_progress_gain, False, relaxed, relaxed_reason,
            )
        base_score, progress_gain = rollout.base_score, rollout.progress_gain
        if relaxed and experiment.lookahead and not braking:
            base_score, progress_gain = self._lookahead_tracking_score(body, rollout)
        if braking:
            # Braking must settle inside the requested region. Weighting only speed
            # creates a limit cycle where release stops just outside the tolerance.
            score = base_score + support_penalty * 8.0 + wall_penalty * 2.0
        else:
            score = (
                base_score
                + support_penalty * 10.0
                + wall_penalty * 2.0
            )
        return _Candidate(
            movement, score, tuple(sorted(missing)), False, False,
            progress_gain, False, relaxed, relaxed_reason, wall_penalty * 2.0,
        )
