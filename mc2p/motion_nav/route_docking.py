"""Stateless rules for docking the body onto a route and near strict entries."""
from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
import math
from typing import TYPE_CHECKING, Callable, Iterable, Iterator, Protocol, Sequence, TypeVar

from mc2p.contracts.action_v1 import MovementV1
from mc2p.motion_nav.geometry import QueryStatus, query_support, sweep
from mc2p.motion_nav.ground_modes import GroundModeProfile, observed_ground_mode
from mc2p.motion_nav.ground_motion import GroundMotionProfile
from mc2p.motion_nav.movement_transition import MovementMode, MovementTransition
from mc2p.motion_nav.runtime_adapter import NavigationFrame
from mc2p.motion_nav.support_surfaces import _region_overlap, query_standable_connection
from mc2p.motion_nav.world_model import Aabb, BlockPos, WorldView

if TYPE_CHECKING:
    from mc2p.motion_nav.known_map_planner import SurfaceEdge, SurfaceNode, SurfaceRouteCandidate


CONNECTION_FALLBACK_MAX_BLOCKS = 8.0


def first_support_connection(candidate: SurfaceRouteCandidate, frame: NavigationFrame
                             ) -> tuple[bool, float, tuple[BlockPos, ...]]:
    """The body must overlap the first support, with a feasible sweep and support to the first node."""
    first = candidate.path[0].position
    body = frame.body.body_box
    if abs(first[1] - frame.body.position[1]) > .10:
        return False, 0.0, ()
    # Reuse the selected surface's footprint and the shared support query.
    # A nearby surface must not justify connecting to an unrelated start.
    overlap = _region_overlap(candidate.path[0].surface, Aabb(
        body.min_x, body.min_y - .10, body.min_z,
        body.max_x, body.min_y + .10, body.max_z,
    ))
    if overlap is None:
        return False, 0.0, ()
    low_x, high_x, low_z, high_z = overlap
    if high_x - low_x <= 1.0e-9 or high_z - low_z <= 1.0e-9:
        return False, 0.0, ()
    dx, dz = first[0] - frame.body.position[0], first[2] - frame.body.position[2]
    if (frame.body.pose == "standing"
            and abs(body.max_y - body.min_y - 1.8) <= 1.e-9
            and abs(body.max_x - body.min_x - .6) <= 1.e-9
            and abs(body.max_z - body.min_z - .6) <= 1.e-9):
        dependencies = frame.world.standing_query().prove(
            frame.body.position, first, .3, 0., getattr(candidate, "ground_profile", None),
            endpoints=candidate.path[0].surface.dependencies,
        )
        if dependencies is not None:
            return True, math.hypot(dx, dz), dependencies
    selected_support = query_support(Aabb(
        low_x, body.min_y, low_z, high_x, body.max_y, high_z,
    ), frame.world, vertical_tolerance=.10)
    dependencies = set(selected_support.dependencies)
    if selected_support.status is not QueryStatus.FEASIBLE:
        return False, 0.0, tuple(sorted(dependencies))
    movement = sweep(body, (dx, 0.0, dz), frame.world)
    dependencies.update(movement.dependencies)
    if movement.status is not QueryStatus.FEASIBLE:
        return False,0.0,tuple(sorted(dependencies))
    for fraction in (.5,1.0):
        support=query_support(frame.body.body_box.moved(dx*fraction,0.0,dz*fraction),frame.world)
        dependencies.update(support.dependencies)
        if support.status is not QueryStatus.FEASIBLE:
            return False,0.0,tuple(sorted(dependencies))
    return True,math.hypot(dx,dz),tuple(sorted(dependencies))


@dataclass(frozen=True, slots=True)
class ForwardEntrySelection:
    path_index: int
    following: SurfaceNode
    length_blocks: float
    direct_dependencies: tuple[BlockPos, ...]
    connection_transition: MovementTransition | None


def _forward_ground_prefix(candidate: SurfaceRouteCandidate
                           ) -> Iterator[tuple[int, SurfaceEdge, SurfaceNode, SurfaceNode]]:
    """Yield level ordinary-ground edges until the first strict or traversal edge."""
    from mc2p.motion_nav.actions.registry import ACTION_REGISTRY
    from mc2p.motion_nav.action_route import canonical_surface_node_path

    traversal_pairs = {
        (first, following)
        for plan in candidate.ground_traversal_plans
        for first, following in zip(
            canonical_surface_node_path(plan.surface_node_path),
            canonical_surface_node_path(plan.surface_node_path)[1:])
    }
    for index, (edge, first, following) in enumerate(zip(
            candidate.segments, candidate.path, candidate.path[1:])):
        if (not ACTION_REGISTRY.for_edge(type(edge)).allows_forward_route_entry(edge)
                or abs(first.position[1] - following.position[1]) > 1.0e-9
                or (first.node_id, following.node_id) in traversal_pairs):
            break
        yield index, edge, first, following


def _attach_walk_entry(edges, projected, frame, ground_profile, on_failure):
    from mc2p.motion_nav.route_straightening import attach_walk_prefix

    nodes = {}
    for index, edge, _, following in edges:
        if edge.transition.mode is not MovementMode.WALK:
            break
        nodes[following.position] = index, edge, following

    failure = None

    def prove_walk(points):
        nonlocal failure
        proved = []
        for start, end in zip(points, points[1:]):
            index, edge, node = nodes[end]
            direct = query_standable_connection(
                frame.world, node.surface, end, start, ground_profile=ground_profile,
            )
            if direct.status is not QueryStatus.FEASIBLE:
                failure = direct.status
                break
            proved.append((index, edge, node, direct.dependencies))
        return tuple(proved)

    points = (frame.body.position, *nodes)
    _, attached = attach_walk_prefix(points, projected, prove_walk)
    if not attached:
        attached = prove_walk(points[:2])
        if not attached and failure is not None and on_failure is not None:
            on_failure(failure)
    return attached[0] if attached else None


def select_forward_ground_entry(candidate: SurfaceRouteCandidate, frame: NavigationFrame, *,
                                preserve_first_support: bool = False,
                                on_failure: Callable[[QueryStatus], None] | None = None,
                                ) -> ForwardEntrySelection | None:
    """Dock along the level ground prefix, using the farthest proved entry for Walk."""
    if len(candidate.path) < 2 or not candidate.segments:
        return None
    if not frame.body.is_on_ground:
        return None
    selected = None
    prefix = tuple(_forward_ground_prefix(candidate))
    for index, edge, first, following in prefix:
        if preserve_first_support and index > 0:
            break
        dx = following.position[0] - first.position[0]
        dz = following.position[2] - first.position[2]
        edge_length = math.hypot(dx, dz)
        if edge_length <= 1.0e-9:
            break
        along = (
            (frame.body.position[0] - first.position[0]) * dx
            + (frame.body.position[2] - first.position[2]) * dz
        ) / edge_length
        # Internal nodes belong to their outgoing edge. The original
        # first-support path keeps its open-first-edge behaviour.
        if preserve_first_support:
            inside = 1.0e-9 < along < edge_length - 1.0e-9
        else:
            inside = (0.0 <= along <= edge_length
                      and (index > 0 or along > 1.0e-9))
        if not inside:
            continue
        projected = (first.position[0] + dx * along / edge_length,
                     first.position[2] + dz * along / edge_length)
        distance = math.hypot(frame.body.position[0] - projected[0],
                              frame.body.position[2] - projected[1])
        if selected is None or distance <= selected[0]:
            selected = distance, index, edge, following, projected
    if selected is None:
        return None
    _, index, edge, following, projected = selected
    if observed_ground_mode(frame.body) is not edge.transition.mode:
        return None
    if edge.transition.mode is MovementMode.WALK:
        attached = _attach_walk_entry(
            prefix[index:], (projected[0], following.position[1], projected[1]),
            frame, candidate.ground_profile, on_failure,
        )
        if attached is None:
            return None
        index, edge, following, dependencies = attached
    else:
        direct = query_standable_connection(
            frame.world, following.surface, following.position,
            frame.body.position, ground_profile=candidate.ground_profile,
        )
        if direct.status is not QueryStatus.FEASIBLE:
            if on_failure is not None:
                on_failure(direct.status)
            return None
        dependencies = direct.dependencies
    return ForwardEntrySelection(
        index + 1, following, math.dist(frame.body.position, following.position),
        dependencies,
        (edge.transition if not preserve_first_support
         or index + 1 == len(candidate.segments) else None),
    )


def select_connection_fallback_entry(candidate: SurfaceRouteCandidate,
                                     frame: NavigationFrame) -> ForwardEntrySelection | None:
    """Select the shortest connector-plus-suffix entry and prove only that connection."""
    prefix = list(_forward_ground_prefix(candidate))
    if not prefix:
        return None
    remaining = [0.0] * len(candidate.path)
    for index in reversed(range(len(candidate.path) - 1)):
        remaining[index] = remaining[index + 1] + math.dist(
            candidate.path[index].position, candidate.path[index + 1].position)
    mode = observed_ground_mode(frame.body)
    nodes = [(0, prefix[0][1], prefix[0][2])]
    nodes.extend((index + 1, edge, following) for index, edge, _, following in prefix)
    eligible = []
    for index, edge, node in nodes:
        connection = math.hypot(node.position[0] - frame.body.position[0],
                                node.position[2] - frame.body.position[2])
        if (connection <= CONNECTION_FALLBACK_MAX_BLOCKS
                and (mode is edge.transition.mode
                     or (mode is MovementMode.SPRINT and edge.transition.mode is MovementMode.WALK))):
            eligible.append((connection + remaining[index], connection, index, edge, node))
    if not eligible:
        return None
    _, connection, index, edge, node = min(eligible, key=lambda item: (item[0], item[1]))
    direct = query_standable_connection(
        frame.world, node.surface, node.position, frame.body.position,
        ground_profile=candidate.ground_profile)
    if direct.status is not QueryStatus.FEASIBLE:
        return None
    return ForwardEntrySelection(index, node, connection,
        direct.dependencies, edge.transition)


def straight_ground_path_status(world: WorldView, body_box: Aabb,
                                dx: float, dz: float, *, ground_profile=None) -> QueryStatus:
    """Check straight clearance and positive support without sampling the start."""
    if (abs(body_box.max_y - body_box.min_y - 1.8) <= 1.e-9
            and abs(body_box.max_x - body_box.min_x - .6) <= 1.e-9
            and abs(body_box.max_z - body_box.min_z - .6) <= 1.e-9):
        x = (body_box.min_x + body_box.max_x) * .5
        y = body_box.min_y
        z = (body_box.min_z + body_box.max_z) * .5
        if world.standing_query().prove(
                (x, y, z), (x + dx, y, z + dz), .3, 0., ground_profile) is not None:
            return QueryStatus.FEASIBLE
    clearance = sweep(body_box, (dx, 0., dz), world)
    if clearance.status is not QueryStatus.FEASIBLE:
        return clearance.status
    count = math.ceil(math.hypot(dx, dz) / .10)
    for index in range(1, count + 1):
        support = query_support(
            body_box.moved(dx * index / count, 0., dz * index / count),
            world, vertical_tolerance=.10)
        if support.status is not QueryStatus.FEASIBLE:
            return support.status
    return QueryStatus.FEASIBLE


def ground_prefix_nearest_point(candidate: SurfaceRouteCandidate,
                                frame: NavigationFrame) -> tuple[float, float]:
    """Return the nearest horizontal point on the level ordinary-ground prefix."""
    x, _, z = frame.body.position
    nearest = candidate.path[0].position[0], candidate.path[0].position[2]
    nearest_distance = math.inf
    for _, _, first, following in _forward_ground_prefix(candidate):
        dx = following.position[0] - first.position[0]
        dz = following.position[2] - first.position[2]
        length_squared = dx * dx + dz * dz
        fraction = (0. if length_squared <= 1.0e-18 else max(0., min(1., (
            (x - first.position[0]) * dx + (z - first.position[2]) * dz
        ) / length_squared)))
        point = first.position[0] + fraction * dx, first.position[2] + fraction * dz
        distance = math.hypot(x - point[0], z - point[1])
        if distance < nearest_distance:
            nearest, nearest_distance = point, distance
    return nearest


class RouteEntryKind(Enum):
    FORWARD = "forward"
    CONNECTED = "connected"
    RELAXED_PENDING = "relaxed_pending"
    REJECTED = "rejected"


@dataclass(frozen=True, slots=True)
class RouteEntryDecision:
    kind: RouteEntryKind
    connection_length: float
    connection_dependencies: tuple[BlockPos, ...]
    entry_index: int
    forward: ForwardEntrySelection | None
    connection_fallback_used: bool = False
    connection_status: QueryStatus | None = None


def dock_route_entry(candidate: SurfaceRouteCandidate, frame: NavigationFrame, *,
                     starts_at_first_action: bool,
                     relaxed_admission: bool,
                     connection_fallback_allowed: bool = False) -> RouteEntryDecision:
    """First-support connection, then prefix entry; otherwise provisional relaxed admission when enabled, else rejection."""
    if starts_at_first_action:
        connected, connection_length, connection_dependencies = True, 0.0, ()
    else:
        connected, connection_length, connection_dependencies = first_support_connection(
            candidate, frame,
        )
    failures: list[QueryStatus] = []
    forward = select_forward_ground_entry(
        candidate, frame, preserve_first_support=connected, on_failure=failures.append)
    if forward is not None:
        direct_dependencies = forward.direct_dependencies
        connection_dependencies = (tuple(sorted(
            set(connection_dependencies) | set(direct_dependencies)
        )) if connected else direct_dependencies)
        return RouteEntryDecision(RouteEntryKind.FORWARD, forward.length_blocks,
            connection_dependencies, forward.path_index, forward)
    if connected:
        return RouteEntryDecision(RouteEntryKind.CONNECTED, connection_length,
            connection_dependencies, 0, None)
    if relaxed_admission:
        px, pz = ground_prefix_nearest_point(candidate, frame)
        x, _, z = frame.body.position
        if straight_ground_path_status(
                frame.world, frame.body.body_box, px - x, pz - z,
                ground_profile=candidate.ground_profile) is QueryStatus.FEASIBLE:
            return RouteEntryDecision(RouteEntryKind.RELAXED_PENDING, 0.0, (), 0, None)
    if connection_fallback_allowed and frame.body.is_on_ground:
        fallback = select_connection_fallback_entry(candidate, frame)
        if fallback is not None:
            if fallback.path_index == 0:
                return RouteEntryDecision(RouteEntryKind.CONNECTED, fallback.length_blocks,
                    fallback.direct_dependencies, 0, None, connection_fallback_used=True)
            return RouteEntryDecision(RouteEntryKind.FORWARD, fallback.length_blocks,
                fallback.direct_dependencies, fallback.path_index, fallback, connection_fallback_used=True)
    return RouteEntryDecision(RouteEntryKind.REJECTED, 0.0, (), 0, None,
                              connection_status=failures[0] if failures else None)


def relaxed_entry_profiles(action, candidate: SurfaceRouteCandidate, frame: NavigationFrame
                           ) -> tuple[GroundMotionProfile, GroundModeProfile | None] | None:
    """Relaxed admission applies only to grounded, mode-matching, in-model ordinary Walk or Sprint segments."""
    from mc2p.motion_nav.actions.registry import action_spec

    if (not action_spec(action).owns_segmented_validation_plan
            or action.traversal_plan is not None or not frame.body.is_on_ground):
        return None
    mode = action.transition.mode if action.transition is not None else MovementMode.WALK
    selected = next((p for p in candidate.ground_mode_profiles if p.mode is mode), None)
    profile = selected.motion if selected is not None else candidate.ground_profile
    if (profile is None or mode not in {MovementMode.WALK, MovementMode.SPRINT}
            or observed_ground_mode(frame.body) is not mode):
        return None
    vx, _, vz = frame.body.velocity_blocks_per_second
    if math.hypot(vx, vz) > profile.maximum_speed_blocks_per_second + .10:
        return None
    return profile, selected


@dataclass(frozen=True, slots=True)
class RelaxedEntryProbe:
    movement: MovementV1
    relaxed_eligible: bool
    blocked: bool
    unsupported: bool
    missing: bool
    progress_gain: float
    approach_gain: float
    touched_cells: tuple[BlockPos, ...]


def accept_relaxed_entry(probes: Iterable[RelaxedEntryProbe]) -> tuple[BlockPos, ...] | None:
    """Return the dependencies of the first safe relaxed input that progresses or approaches the target by more than .005."""
    for probe in probes:
        if (probe.relaxed_eligible and not probe.blocked and not probe.unsupported
                and not probe.missing and (probe.progress_gain > .005 or probe.approach_gain > .005)):
            return probe.touched_cells
    return None


def ordinary_ground_strict_entry_distances(actions) -> dict[int, float | None]:
    """Distance from each ordinary ground segment start to the next strict entry, or None when none follows."""
    from mc2p.motion_nav.actions.contracts import DependencyValidation
    from mc2p.motion_nav.actions.registry import action_spec

    distance = None
    distances = {}
    for index in reversed(range(len(actions))):
        action = actions[index]
        if (action_spec(action).dependency_validation is DependencyValidation.STRICT_ACTION
                or getattr(action, "traversal_plan", None) is not None
                or not action_spec(action).owns_segmented_validation_plan
                or (action.transition is not None
                    and action.transition.mode not in {MovementMode.WALK, MovementMode.SPRINT})):
            distance = 0.0
            continue
        points = action.fixed_route.points
        if distance is not None:
            distance += sum(math.dist((a.x, a.y, a.z), (b.x, b.y, b.z))
                            for a, b in zip(points, points[1:]))
        distances[index] = distance
    return distances


def strict_entry_within_release(strict_entry_distance: float, projected_progress: float,
                                cross_track: float, release_distance: float,
                                tolerance: float) -> bool:
    """Relaxed control ends once the lease, release tail and endpoint tolerance reach the next strict entry."""
    return strict_entry_distance - projected_progress + cross_track <= release_distance + tolerance


class _CornerBrakeConfig(Protocol):
    enabled: bool
    lookahead: bool


class _CornerBrakeCandidate(Protocol):
    relaxed_eligible: bool
    movement: MovementV1


C = TypeVar("C", bound=_CornerBrakeCandidate)


def corner_brake_replaceable(config: _CornerBrakeConfig) -> bool:
    """A corner brake may be replaced only when tracking and lookahead are both enabled."""
    return config.enabled and config.lookahead


def corner_brake_replacements(feasible: Sequence[C]) -> list[C]:
    """Only relaxed-eligible non-neutral inputs may replace a corner brake; order is preserved."""
    return [candidate for candidate in feasible
            if candidate.relaxed_eligible and candidate.movement != MovementV1()]
