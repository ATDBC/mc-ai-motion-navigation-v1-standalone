"""Physics-backed proof for ordinary walking over known small height changes."""
from __future__ import annotations

from dataclasses import dataclass
from enum import StrEnum
from collections import OrderedDict
import math

from mc2p.contracts.action_v1 import MovementV1
from mc2p.contracts.common import ContractViolation
from mc2p.motion_nav.fixed_route import (
    FixedRoute, FixedRouteConfig, RoutePoint, _RouteGeometry,
    inside_ground_traversal_corridor, inside_ground_traversal_envelope,
)
from mc2p.motion_nav.geometry import QueryStatus, query_support
from mc2p.motion_nav.ground_motion import GroundMotionProfile
from mc2p.motion_nav.motion_risk import landing_damage_points
from mc2p.motion_nav.movement_transition import MovementMode
from mc2p.motion_nav.online_motion import ProjectionStatus, project_movement_command
from mc2p.motion_nav.physics_1_21 import step
from mc2p.motion_nav.physics_adapter import PhysicsWorldView
from mc2p.motion_nav.physics_types import (
    CalculationStatus, JAVA_1_21_RULESET, PhysicsState, TickInput,
)
from mc2p.motion_nav.safety import nominal_ground_material_step
from mc2p.motion_nav.segment_entry import MotionContinuationRequirement, SegmentEntryWindow
from mc2p.motion_nav.support_surfaces import HorizontalRegion, SurfaceNodeId
from mc2p.motion_nav.thin_snow import (
    ThinSnowFoundation, matches_nominal_snow_floor, thin_snow_foundations_along, thin_snow_ground_view,
)
from mc2p.motion_nav.world_model import Aabb, BlockGeometry, BlockPos, CellKnowledge, WorldView


MAXIMUM_CONTINUOUS_DROP_BLOCKS = 3.0


def ground_traversal_entry_route(
    state: PhysicsState,
    points: tuple[RoutePoint, ...],
    node_path: tuple[SurfaceNodeId, ...],
    route_id: str,
) -> tuple[FixedRoute, tuple[SurfaceNodeId, ...]]:
    """Start a proof on the current body's projection onto its first lane.

    A body may still be supported by the first surface while its center
    overhangs that surface's cell.  Starting the proof at the cell center then
    puts the real entry outside the proof corridor.  Preserve the route's
    cardinal lane and bind the projected point to the same support node.
    """
    if len(points) < 2:
        return FixedRoute(route_id, points), node_path
    first, second = points[:2]
    dx, dz = second.x - first.x, second.z - first.z
    if abs(dx) > 1.0e-9 and abs(dz) > 1.0e-9:
        return FixedRoute(route_id, points), node_path
    if abs(dx) > 1.0e-9:
        projected = RoutePoint(state.position[0], first.y, first.z)
        progress = (projected.x - first.x) * math.copysign(1.0, dx)
    else:
        projected = RoutePoint(first.x, first.y, state.position[2])
        progress = (projected.z - first.z) * math.copysign(1.0, dz)
    if math.hypot(projected.x - first.x, projected.z - first.z) <= 1.0e-9:
        return FixedRoute(route_id, points), node_path
    if progress > 0.0:
        return FixedRoute(route_id, (projected, *points[1:])), node_path
    return (
        FixedRoute(route_id, (projected, *points)),
        (node_path[0], *node_path),
    )


class GroundTraversalStatus(StrEnum):
    VERIFIED = "verified"
    NEEDS_WORLD = "needs_world"
    UNSUPPORTED = "unsupported"
    BLOCKED = "blocked"
    BUDGET_EXHAUSTED = "budget_exhausted"


@dataclass(frozen=True, slots=True)
class GroundTraversalPlan:
    route: FixedRoute
    entry_window: SegmentEntryWindow
    exit_window: SegmentEntryWindow
    trajectory: tuple[PhysicsState, ...]
    inputs: tuple[TickInput, ...]
    events_by_tick: tuple[tuple[str, ...], ...]
    corridor: tuple[Aabb, ...]
    dependencies: tuple[BlockPos, ...]
    estimated_ticks: int
    ruleset_id: str
    input_projection_version: str
    profile_id: str
    maximum_cross_track_blocks: float
    surface_node_path: tuple[SurfaceNodeId, ...] = ()
    continuation: MotionContinuationRequirement | None = None
    neutral_stop_trajectory: tuple[PhysicsState, ...] = ()
    drop_landing: tuple[tuple[int, HorizontalRegion], ...] = ()
    thin_snow_foundations: tuple[ThinSnowFoundation, ...] = ()

    def __post_init__(self) -> None:
        if (type(self.route) is not FixedRoute
                or type(self.entry_window) is not SegmentEntryWindow
                or type(self.exit_window) is not SegmentEntryWindow):
            raise ContractViolation("ground traversal plan requires typed route windows")
        if (type(self.trajectory) is not tuple or len(self.trajectory) < 2
                or type(self.inputs) is not tuple
                or len(self.inputs) + 1 != len(self.trajectory)
                or len(self.events_by_tick) != len(self.inputs)):
            raise ContractViolation("ground traversal trajectory is incomplete")
        if (type(self.corridor) is not tuple or not self.corridor
                or any(type(box) is not Aabb for box in self.corridor)):
            raise ContractViolation("ground traversal corridor must be explicit")
        if type(self.dependencies) is not tuple:
            raise ContractViolation("ground traversal dependencies must be immutable")
        if (type(self.thin_snow_foundations) is not tuple
                or any(type(source) is not ThinSnowFoundation for source in self.thin_snow_foundations)
                or self.thin_snow_foundations and (
                    self.continuation is not None or self.drop_landing
                    or not all(cell in self.dependencies for source in self.thin_snow_foundations
                               for cell in source.dependencies))):
            raise ContractViolation("ordinary traversal snow foundations need their original dependencies")
        if type(self.estimated_ticks) is not int or self.estimated_ticks != len(self.inputs):
            raise ContractViolation("ground traversal tick estimate must match its proof")
        if (type(self.surface_node_path) is not tuple
                or any(type(node) is not SurfaceNodeId
                       for node in self.surface_node_path)
                or (self.surface_node_path
                    and len(self.surface_node_path) != len(self.route.points))):
            raise ContractViolation(
                "ground traversal surface path must match its canonical route"
            )
        if self.continuation is not None:
            if (type(self.continuation) is not MotionContinuationRequirement
                    or not self.continuation.accepts(self.trajectory[-1])
                    or self.exit_window != self.continuation.entry_window
                    or type(self.neutral_stop_trajectory) is not tuple
                    or not 1 <= len(self.neutral_stop_trajectory) <= FixedRouteConfig().maximum_recovery_ticks + 1
                    or any(type(state) is not PhysicsState for state in self.neutral_stop_trajectory)
                    or self.neutral_stop_trajectory[0] != self.trajectory[-1]
                    or not self.neutral_stop_trajectory[-1].on_ground
                    or math.hypot(*self.neutral_stop_trajectory[-1].velocity_blocks_per_tick[::2]) > 1.0e-9):
                raise ContractViolation("ground continuation must retain its proved exit and complete stop tail")
        elif self.neutral_stop_trajectory:
            raise ContractViolation("ground stop tail must belong to a continuation proof")

    def preserves_snow_foundation(self, world: WorldView, position: BlockPos) -> bool:
        """Retain this nominal geometry only for an equivalent observed foundation."""
        if world.session != self.trajectory[0].session:
            return False
        source = next((source for source in self.thin_snow_foundations
                       if source.floor_cell == position), None)
        if source is None:
            return False
        if not matches_nominal_snow_floor(world.cell(position)):
            return False
        cover = world.cell(source.snow_cell)
        expected = (BlockGeometry.empty("minecraft:snow") if source.layers == 1 else
                    BlockGeometry("minecraft:snow", "boxes",
                                  (Aabb(0, 0, 0, 1, (source.layers - 1) / 8, 1),)))
        return cover.knowledge is CellKnowledge.BLOCK and cover.block == expected

    def matches_drop_landing(self, state: PhysicsState, route_index: int) -> bool:
        return _matches_drop_landing(state, self.route.points[route_index], self.corridor)

    def preserves_drop_landing(self, before: PhysicsState, after: PhysicsState) -> bool:
        if not self.drop_landing or before.on_ground or not after.on_ground:
            return True
        departure_y = before.position[1] + before.fall_distance_blocks
        matching_departure = False
        for index, _ in self.drop_landing:
            if abs(departure_y - self.route.points[index - 1].y) <= .10:
                matching_departure = True
                if self.matches_drop_landing(after, index):
                    return True
        return not matching_departure


@dataclass(frozen=True, slots=True)
class GroundTraversalResult:
    status: GroundTraversalStatus
    plan: GroundTraversalPlan | None = None
    dependencies: tuple[BlockPos, ...] = ()
    missing_cells: tuple[BlockPos, ...] = ()
    reasons: tuple[str, ...] = ()

    def __post_init__(self) -> None:
        if type(self.status) is not GroundTraversalStatus:
            raise ContractViolation("invalid ground traversal status")
        if (self.status is GroundTraversalStatus.VERIFIED) != (
                type(self.plan) is GroundTraversalPlan):
            raise ContractViolation("only verified traversal can carry a plan")


class GroundTraversalProofCache:
    """Small worker-side LRU for proofs tied to exact world dependencies."""

    def __init__(self, maximum_entries: int = 128) -> None:
        if type(maximum_entries) is not int or maximum_entries < 1:
            raise ContractViolation("ground traversal cache bound must be positive")
        self.maximum_entries = maximum_entries
        self._entries: OrderedDict[tuple, GroundTraversalResult] = OrderedDict()

    def get(self, key: tuple) -> GroundTraversalResult | None:
        if type(key) is not tuple:
            raise ContractViolation("ground traversal cache key must be immutable")
        value = self._entries.get(key)
        if value is not None:
            self._entries.move_to_end(key)
        return value

    def put(self, key: tuple, value: GroundTraversalResult) -> None:
        if type(key) is not tuple or type(value) is not GroundTraversalResult:
            raise ContractViolation("ground traversal cache requires typed immutable data")
        self._entries[key] = value
        self._entries.move_to_end(key)
        while len(self._entries) > self.maximum_entries:
            self._entries.popitem(last=False)

    def __len__(self) -> int:
        return len(self._entries)


def _direction(first, second) -> tuple[float, float] | None:
    dx, dz = second.x - first.x, second.z - first.z
    length = math.hypot(dx, dz)
    if length <= 1.0e-9:
        return None
    return dx / length, dz / length


def _entry_window(
    route: FixedRoute,
    profile: GroundMotionProfile,
    state: PhysicsState,
    *,
    exit: bool,
):
    first, second = (
        (route.points[-2], route.points[-1])
        if exit else (route.points[0], route.points[1])
    )
    direction = _direction(first, second)
    assert direction is not None
    reference = state.position
    speed = math.hypot(
        state.velocity_blocks_per_tick[0] * 20.0,
        state.velocity_blocks_per_tick[2] * 20.0,
    )
    return SegmentEntryWindow(
        reference_point=reference,
        horizontal_approach_direction=direction,
        minimum_longitudinal_offset_blocks=-0.05,
        maximum_longitudinal_offset_blocks=0.05,
        maximum_lateral_offset_blocks=0.05,
        minimum_feet_y=reference[1] - 0.05,
        maximum_feet_y=reference[1] + 0.05,
        minimum_speed_blocks_per_second=max(0.0, speed - 0.10),
        maximum_speed_blocks_per_second=min(
            profile.maximum_speed_blocks_per_second + 0.10,
            speed + 0.10,
        ),
        maximum_velocity_direction_error_radians=math.radians(35.0),
        allowed_poses=frozenset({"standing"}),
        allowed_modes=frozenset({MovementMode.WALK}),
        required_yaw_radians=None,
        maximum_yaw_error_radians=None,
        profile_id=profile.profile_id,
    )


def _corridor(route: FixedRoute, radius: float) -> tuple[Aabb, ...]:
    boxes = []
    for first, second in zip(route.points, route.points[1:]):
        boxes.append(Aabb(
            min(first.x, second.x) - radius,
            min(first.y, second.y) - 0.65,
            min(first.z, second.z) - radius,
            max(first.x, second.x) + radius,
            max(first.y, second.y) + 2.4,
            max(first.z, second.z) + radius,
        ))
    return tuple(boxes)


def _matches_drop_landing(
    state: PhysicsState, target: RoutePoint, corridor: tuple[Aabb, ...],
) -> bool:
    return (abs(state.position[1] - target.y) <= .10
            and inside_ground_traversal_corridor(state, corridor))


def _continuation_corridor(requirement: MotionContinuationRequirement, radius: float) -> Aabb:
    window = requirement.entry_window
    x, _, z = window.reference_point
    dx, dz = window.horizontal_approach_direction
    lateral = window.maximum_lateral_offset_blocks + radius
    points = tuple((x + dx * longitudinal - dz * offset,
                    z + dz * longitudinal + dx * offset)
                   for longitudinal in (window.minimum_longitudinal_offset_blocks - radius,
                                        window.maximum_longitudinal_offset_blocks + radius)
                   for offset in (-lateral, lateral))
    return Aabb(min(point[0] for point in points), window.minimum_feet_y - .65,
                min(point[1] for point in points), max(point[0] for point in points),
                window.maximum_feet_y + 2.4, max(point[1] for point in points))


def verify_ground_continuation_stop_tail(
    state: PhysicsState, world: PhysicsWorldView, corridor: tuple[Aabb, ...],
    requirement: MotionContinuationRequirement,
) -> tuple[GroundTraversalStatus, tuple[PhysicsState, ...], tuple[BlockPos, ...], tuple[BlockPos, ...]]:
    """Return status, actual stop states, dependencies and any missing cells."""
    trajectory = [state]
    dependencies = set()
    config = FixedRouteConfig()
    for _ in range(config.maximum_recovery_ticks + 1):
        support = query_support(state.body_box, world._world)
        dependencies.update(support.dependencies)
        if support.status is QueryStatus.NEEDS_INFORMATION:
            return GroundTraversalStatus.NEEDS_WORLD, (), tuple(sorted(dependencies)), support.missing_cells
        if support.status is QueryStatus.UNSUPPORTED:
            return GroundTraversalStatus.UNSUPPORTED, (), tuple(sorted(dependencies)), ()
        if (support.status is not QueryStatus.FEASIBLE
                or support.support_fraction < config.minimum_support_fraction
                or not state.on_ground or not inside_ground_traversal_corridor(state, corridor)
                or not requirement.entry_window.minimum_feet_y <= state.position[1]
                           <= requirement.entry_window.maximum_feet_y):
            return GroundTraversalStatus.BLOCKED, (), tuple(sorted(dependencies)), ()
        if math.hypot(*state.velocity_blocks_per_tick[::2]) <= 1.0e-9:
            return GroundTraversalStatus.VERIFIED, tuple(trajectory), tuple(sorted(dependencies)), ()
        if len(trajectory) > config.maximum_recovery_ticks:
            break
        projected = project_movement_command(state, MovementV1())
        if projected.status is not ProjectionStatus.READY:
            return GroundTraversalStatus.UNSUPPORTED, (), tuple(sorted(dependencies)), ()
        calculated = step(state, projected.tick_input, world, JAVA_1_21_RULESET)
        dependencies.update(calculated.dependencies)
        if calculated.status is CalculationStatus.NEEDS_WORLD:
            return GroundTraversalStatus.NEEDS_WORLD, (), tuple(sorted(dependencies)), calculated.missing_cells
        if calculated.status is not CalculationStatus.OK:
            status = (GroundTraversalStatus.UNSUPPORTED if calculated.status is CalculationStatus.UNSUPPORTED
                      else GroundTraversalStatus.BLOCKED)
            return status, (), tuple(sorted(dependencies)), ()
        state = calculated.next_state
        assert state is not None
        trajectory.append(state)
    return GroundTraversalStatus.BUDGET_EXHAUSTED, (), tuple(sorted(dependencies)), ()


def verify_ground_traversal(
    entry_state: PhysicsState,
    route: FixedRoute,
    world: PhysicsWorldView,
    profile: GroundMotionProfile,
    *,
    maximum_ticks: int,
    surface_node_path: tuple[SurfaceNodeId, ...] = (),
    continuation: MotionContinuationRequirement | None = None,
    drop_landing: tuple[tuple[int, HorizontalRegion], ...] = (),
) -> GroundTraversalResult:
    if (type(entry_state) is not PhysicsState or type(route) is not FixedRoute
            or type(world) is not PhysicsWorldView
            or type(profile) is not GroundMotionProfile
            or type(maximum_ticks) is not int or maximum_ticks < 1):
        raise ContractViolation("ground traversal verification requires typed bounded inputs")
    if (type(surface_node_path) is not tuple
            or any(type(node) is not SurfaceNodeId for node in surface_node_path)
            or (surface_node_path and len(surface_node_path) != len(route.points))):
        raise ContractViolation("ground traversal surface path is invalid")
    if entry_state.session != world.session:
        raise ContractViolation("ground traversal world belongs to another session")
    if continuation is not None and type(continuation) is not MotionContinuationRequirement:
        raise ContractViolation("ground continuation requirement must be typed")
    if type(drop_landing) is not tuple:
        raise ContractViolation("ground traversal drop landings must be immutable")
    last_landing_index = 0
    for landing in drop_landing:
        if (type(landing) is not tuple or len(landing) != 2
                or type(landing[0]) is not int
                or not last_landing_index < landing[0] < len(route.points)
                or type(landing[1]) is not HorizontalRegion):
            raise ContractViolation("ground traversal drop landings must name ordered route waypoints and regions")
        last_landing_index = landing[0]
    landing_indices = {index for index, _ in drop_landing}
    if (entry_state.ruleset_id != JAVA_1_21_RULESET.ruleset_id
            or entry_state.pose != "standing" or entry_state.sprinting
            or entry_state.sneaking):
        return GroundTraversalResult(
            GroundTraversalStatus.UNSUPPORTED,
            reasons=("ordinary_walk_entry_required",),
        )
    entry_speed = math.hypot(
        entry_state.velocity_blocks_per_tick[0] * 20.0,
        entry_state.velocity_blocks_per_tick[2] * 20.0,
    )
    if entry_speed > profile.maximum_speed_blocks_per_second + 0.10:
        return GroundTraversalResult(
            GroundTraversalStatus.UNSUPPORTED,
            reasons=("ordinary_walk_entry_speed_outside_profile",),
        )
    if len(route.points) < 2:
        return GroundTraversalResult(
            GroundTraversalStatus.UNSUPPORTED,
            reasons=("ground_traversal_requires_motion",),
        )
    directions = tuple(
        _direction(first, second)
        for first, second in zip(route.points, route.points[1:])
    )
    if any(direction is None or (not drop_landing and
            min(abs(direction[0]), abs(direction[1])) > 1.0e-6) for direction in directions):
        return GroundTraversalResult(
            GroundTraversalStatus.UNSUPPORTED,
            reasons=("ground_traversal_requires_cardinal_segments",),
        )
    sampled_cover = not drop_landing and any(
        math.floor(point.y - .500001) < math.floor(point.y - 1.e-9)
        for point in route.points)
    height_changes = (
        second.y - first.y
        for first, second in zip(route.points, route.points[1:])
    )
    if any(
        delta_y > entry_state.step_height_blocks + 1.0e-9
        or delta_y < -(MAXIMUM_CONTINUOUS_DROP_BLOCKS if index in landing_indices else 1.0) - 1.0e-9
        for index, delta_y in enumerate(height_changes, 1)
    ):
        return GroundTraversalResult(
            GroundTraversalStatus.UNSUPPORTED,
            reasons=("support_height_change_exceeds_step_rule",),
        )

    from mc2p.motion_nav.actions.registry import ACTION_REGISTRY
    from mc2p.motion_nav.action_route import WalkSegment
    if continuation is not None and (
            not ACTION_REGISTRY.for_type(WalkSegment).accepts_ground_continuation(continuation)
            or "standing" not in continuation.entry_window.allowed_poses
            or abs(continuation.entry_window.reference_point[1] - route.points[-1].y) > .10):
        return GroundTraversalResult(GroundTraversalStatus.UNSUPPORTED,
            reasons=("ordinary_same_height_ground_continuation_required",))

    config = FixedRouteConfig()
    radius = config.maximum_cross_track_blocks
    corridor = _corridor(route, radius)
    if continuation is not None:
        corridor += (_continuation_corridor(continuation, radius),)
    foundations = {}
    nominal_world = world
    if not drop_landing and continuation is None and profile.motion_catalog is not None:
        for before, after in zip(route.points, route.points[1:]):
            for source in thin_snow_foundations_along(
                    world._world, (before.x, before.y, before.z), (after.x, after.y, after.z),
                    half_width=radius + entry_state.body_width / 2.):
                foundations[source.floor_cell] = source
        if foundations:
            # This route estimate is checked again against real observations
            # when each walk input and its stop tail are authorized.
            projected = thin_snow_ground_view(world._world, tuple(foundations.values()))
            nominal_world = PhysicsWorldView(projected, world.ruleset)
    geometry = _RouteGeometry(route)
    x, _, z = entry_state.position
    projection = geometry.project(x, z, 0.0, 0, radius)
    projection = geometry.continuation_projection(
        projection, x, z, continuation, 0.0, 0, config.endpoint_tolerance_blocks,
    )
    if not inside_ground_traversal_envelope(entry_state, corridor, projection, radius):
        return GroundTraversalResult(
            GroundTraversalStatus.BLOCKED,
            reasons=("ground_traversal_entry_outside_envelope",),
        )
    trajectory = [entry_state]
    inputs = []
    events = []
    dependencies: set[BlockPos] = set()
    target_index = 1
    state = entry_state
    braking = False
    reached_landing_index = 0
    for _ in range(maximum_ticks):
        target = route.points[target_index]
        dx = target.x - state.position[0]
        dz = target.z - state.position[2]
        distance = math.hypot(dx, dz)
        reached_waypoint = (target_index <= reached_landing_index if target_index in landing_indices else
                            distance <= 0.40 and abs(state.position[1] - target.y) <= 0.15)
        if reached_waypoint and target_index < len(route.points) - 1:
            target_index += 1
            target = route.points[target_index]
            dx = target.x - state.position[0]
            dz = target.z - state.position[2]
            distance = math.hypot(dx, dz)
        if target_index == len(route.points) - 1 and continuation is not None:
            window = continuation.entry_window
            direction_x, direction_z = window.horizontal_approach_direction
            target = RoutePoint(
                window.reference_point[0] + direction_x * window.maximum_longitudinal_offset_blocks,
                window.reference_point[1],
                window.reference_point[2] + direction_z * window.maximum_longitudinal_offset_blocks,
            )
            dx, dz = target.x - state.position[0], target.z - state.position[2]
            distance = math.hypot(dx, dz)
            if continuation.accepts(state) and reached_landing_index == last_landing_index:
                status, stop_tail, stop_dependencies, missing = verify_ground_continuation_stop_tail(
                    state, world, corridor, continuation,
                )
                dependencies.update(stop_dependencies)
                if status is not GroundTraversalStatus.VERIFIED:
                    return GroundTraversalResult(status, dependencies=tuple(sorted(dependencies)),
                        missing_cells=missing, reasons=("ground_continuation_stop_tail_unproven",))
                plan = GroundTraversalPlan(
                    route, _entry_window(route, profile, trajectory[0], exit=False),
                    continuation.entry_window, tuple(trajectory), tuple(inputs), tuple(events), corridor,
                    tuple(sorted(dependencies)), len(inputs), JAVA_1_21_RULESET.ruleset_id,
                    "mc2p.input-projection.v1", profile.profile_id, radius, surface_node_path,
                    continuation, stop_tail, drop_landing,
                )
                return GroundTraversalResult(GroundTraversalStatus.VERIFIED, plan,
                                              dependencies=plan.dependencies)
        reached_terminal = (
            target_index == len(route.points) - 1
                and distance <= 0.35
                and abs(state.position[1] - target.y) <= 0.10
                and state.on_ground
        )
        # A shallow downward edge can keep the feet on the higher shape until
        # the body centre has nearly crossed the terminal point.  Waiting for
        # the lower feet height before releasing forward input then spends the
        # entire verified endpoint margin on momentum.  Begin braking once the
        # terminal is horizontally reached and no upward step is still needed;
        # the calculator still has to prove the landing and complete stop.
        approaching_terminal_descent = (
            target_index == len(route.points) - 1
            and distance <= 0.35
            and target.y <= state.position[1] + 0.15
        )
        horizontal_speed = math.hypot(
            state.velocity_blocks_per_tick[0],
            state.velocity_blocks_per_tick[2],
        ) * 20.0
        if continuation is None and (reached_terminal or approaching_terminal_descent):
            braking = True
        if braking and horizontal_speed <= 0.10 and (not drop_landing or state.on_ground):
            if drop_landing and not (reached_terminal and reached_landing_index == last_landing_index):
                return GroundTraversalResult(GroundTraversalStatus.BLOCKED,
                    dependencies=tuple(sorted(dependencies)), reasons=("ground_traversal_stopped_short",))
            plan = GroundTraversalPlan(
                route, _entry_window(route, profile, trajectory[0], exit=False),
                _entry_window(route, profile, trajectory[-1], exit=True),
                tuple(trajectory),
                tuple(inputs), tuple(events), corridor,
                tuple(sorted(dependencies)), len(inputs),
                JAVA_1_21_RULESET.ruleset_id,
                "mc2p.input-projection.v1", profile.profile_id, radius,
                surface_node_path, drop_landing=drop_landing,
                thin_snow_foundations=tuple(
                    foundations[position] for position in sorted(dependencies) if position in foundations),
            )
            return GroundTraversalResult(
                GroundTraversalStatus.VERIFIED, plan,
                dependencies=plan.dependencies,
            )
        if distance <= 1.0e-9 and not braking:
            return GroundTraversalResult(
                GroundTraversalStatus.BLOCKED,
                dependencies=tuple(sorted(dependencies)),
                reasons=("ground_traversal_did_not_reach_expected_height",),
            )
        movement_yaw = (
            state.yaw_radians if braking else math.atan2(-dx, dz)
        )
        projected = project_movement_command(
            state, MovementV1() if braking else MovementV1(forward=1),
            movement_yaw_radians=movement_yaw,
        )
        if projected.status is not ProjectionStatus.READY:
            return GroundTraversalResult(
                GroundTraversalStatus.UNSUPPORTED,
                dependencies=tuple(sorted(dependencies)),
                reasons=projected.reasons,
            )
        tick_input = projected.tick_input
        assert tick_input is not None
        calculated = (nominal_ground_material_step(state, tick_input, nominal_world) if sampled_cover
                      else step(state, tick_input, nominal_world, JAVA_1_21_RULESET))
        dependencies.update(calculated.dependencies)
        dependencies.update(foundations[p].snow_cell for p in calculated.dependencies if p in foundations)
        if calculated.status is CalculationStatus.NEEDS_WORLD:
            return GroundTraversalResult(
                GroundTraversalStatus.NEEDS_WORLD,
                dependencies=tuple(sorted(dependencies)),
                missing_cells=calculated.missing_cells,
                reasons=("ground_traversal_world_incomplete",),
            )
        if calculated.status is CalculationStatus.UNSUPPORTED:
            return GroundTraversalResult(
                GroundTraversalStatus.UNSUPPORTED,
                dependencies=tuple(sorted(dependencies)),
                reasons=calculated.unsupported_reasons,
            )
        if calculated.status is not CalculationStatus.OK:
            return GroundTraversalResult(
                GroundTraversalStatus.BLOCKED,
                dependencies=tuple(sorted(dependencies)),
                reasons=calculated.invalid_reasons or ("physics_step_failed",),
            )
        assert calculated.next_state is not None
        if drop_landing and landing_damage_points(state, calculated.next_state) > 0.:
            return GroundTraversalResult(GroundTraversalStatus.BLOCKED,
                dependencies=tuple(sorted(dependencies)), reasons=("ground_traversal_landing_damage",))
        on_ground = state.on_ground
        state = calculated.next_state
        if not inside_ground_traversal_corridor(state, corridor):
            return GroundTraversalResult(
                GroundTraversalStatus.BLOCKED,
                dependencies=tuple(sorted(dependencies)),
                reasons=("ground_traversal_left_corridor",),
            )
        if (target_index in landing_indices and reached_landing_index < target_index
                and not on_ground and state.on_ground):
            if not _matches_drop_landing(state, target, corridor):
                return GroundTraversalResult(GroundTraversalStatus.BLOCKED,
                    dependencies=tuple(sorted(dependencies)), reasons=("ground_traversal_missed_landing",))
            support = query_support(state.body_box, world._world)
            dependencies.update(support.dependencies)
            if support.missing_cells:
                return GroundTraversalResult(GroundTraversalStatus.NEEDS_WORLD,
                    dependencies=tuple(sorted(dependencies)), missing_cells=support.missing_cells)
            if (support.status is not QueryStatus.FEASIBLE
                    or support.support_fraction < FixedRouteConfig().minimum_support_fraction):
                return GroundTraversalResult(GroundTraversalStatus.BLOCKED,
                    dependencies=tuple(sorted(dependencies)), reasons=("ground_traversal_landing_unsupported",))
            reached_landing_index = target_index
        inputs.append(tick_input)
        events.append(calculated.events)
        trajectory.append(state)
    return GroundTraversalResult(
        GroundTraversalStatus.BUDGET_EXHAUSTED,
        dependencies=tuple(sorted(dependencies)),
        reasons=("ground_traversal_tick_budget_exhausted",),
    )
