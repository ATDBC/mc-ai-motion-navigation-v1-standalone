"""Local ground route work and observed progress owned by NavigationSession."""
from __future__ import annotations

from dataclasses import dataclass, replace
import math
from typing import TYPE_CHECKING

from mc2p.motion_nav.exploration_route import RouteProjection
from mc2p.motion_nav.geometry import QueryStatus
from mc2p.motion_nav.movement_transition import MovementMode
from mc2p.motion_nav.runtime_adapter import BodyState
from mc2p.motion_nav.support_surfaces import (
    query_standable_connection, query_support_surfaces, query_surface_by_id, surface_for_body,
)
from mc2p.motion_nav.world_model import Aabb, CellKnowledge, WorldQueryCache, WorldView

if TYPE_CHECKING:
    from mc2p.motion_nav.exploration_route import StrictAdviceLeg
    from mc2p.motion_nav.ground_motion import GroundMotionProfile
    from mc2p.motion_nav.ground_traversal import GroundTraversalPlan
    from mc2p.motion_nav.known_map_planner import SurfaceEdge, SurfaceNode
    from mc2p.motion_nav.world_model import BlockPos


_GOAL_DIRECTION_RADIUS_COLUMNS = 256
_ADVICE_PROOF_DISTANCE = 8.0
_ADVICE_PROOF_LEGS = 8
_ADVICE_CUTOFF_CHECKS = 3
_SYNCHRONOUS_PROOF_SECONDS = .005
_BACKGROUND_AND_TRANSFER_SECONDS = .095


@dataclass(frozen=True, slots=True)
class WalkReachGoal:
    position: tuple[float, float, float]
    region: Aabb


def goal_direction_step(world: WorldView, body: BodyState, goal: WalkReachGoal,
                        *, ground_profile=None):
    """Offer one confirmed short segment; known distant blockers retain detours."""
    x, y, z = body.position
    gx, gy, gz = goal.position
    dx, dz = gx - x, gz - z
    distance = math.hypot(dx, dz)
    if (not body.is_on_ground or body.pose != "standing"
            or abs(gy - y) > 1.e-7 or distance <= 1.):
        return None, None, ()
    if known_ground_goal_blocker(world, body.position, goal.position):
        return None, None, ()
    step = min(6., distance)
    point = goal.position if step == distance else (x + dx / distance * step, y, z + dz / distance * step)
    cache = WorldQueryCache(world)
    supports = query_support_surfaces(world, math.floor(point[0]), math.floor(point[2]),
                                      y - 1.e-7, y + 1.e-7, query_cache=cache,
                                      allow_thin_snow=True)
    if supports.status is not QueryStatus.FEASIBLE:
        return None, None, supports.missing_cells
    surface = next((surface for surface in supports.surfaces
                    if abs(surface.position[1] - y) <= 1.e-7), None)
    if surface is None:
        return None, None, ()
    connection = query_standable_connection(world, surface, point, body.position,
                                             query_cache=cache, ground_profile=ground_profile,
                                             allow_thin_snow=True)
    if connection.status is not QueryStatus.FEASIBLE:
        return None, None, connection.missing_cells
    return surface, point, ()


def known_ground_goal_blocker(world: WorldView, start, goal) -> bool:
    """Apply the direct ground route's known obstruction veto."""
    x, y, z = start
    gx, _, gz = goal
    dx, dz = gx - x, gz - z
    distance = math.hypot(dx, dz)
    length = min(distance, _GOAL_DIRECTION_RADIUS_COLUMNS)
    count = math.ceil(length * 2.)
    seen = set()
    for index in range(1, count + 1):
        along = length * index / count
        column = math.floor(x + dx / distance * along), math.floor(z + dz / distance * along)
        if column in seen:
            continue
        seen.add(column)
        for cy in range(math.floor(y), math.ceil(y + 1.8)):
            fact = world.cell((column[0], cy, column[1]))
            if (fact.knowledge is CellKnowledge.BLOCK and fact.block is not None
                    and fact.block.collision_kind != 'empty'):
                return True
        if world.cell((column[0], math.floor(y) - 1, column[1])).knowledge is CellKnowledge.AIR:
            return True
    return False


def merge_collinear_ground_runs(points, *, position=lambda point: point):
    """Drop interior samples on a forward, level line without changing its endpoints."""
    if len(points) < 3:
        return points
    kept = [points[0]]
    a = position(points[0])
    for middle, end in zip(points[1:-1], points[2:]):
        b, c = position(middle), position(end)
        if a[1] == b[1] == c[1]:
            dx, dz = b[0] - a[0], b[2] - a[2]
            ex, ez = c[0] - b[0], c[2] - b[2]
            if (dx * ex + dz * ez > 0.
                    and abs(dx * ez - dz * ex) <= 1.e-8 * math.hypot(dx, dz) * math.hypot(ex, ez)):
                continue
        kept.append(middle)
        a = b
    return (*kept, points[-1])


def observed_subblock_start_support(body: BodyState, end: tuple[float, float, float]) -> float | None:
    if body.is_on_ground and body.pose == "standing" and 1.e-9 < abs(end[1] - body.position[1]) <= .6 + 1.e-9:
        from mc2p.motion_nav.fixed_route import FixedRouteConfig

        return FixedRouteConfig().minimum_support_fraction
    return None


def prove_ground_polyline(world, points, *, standing_query=None, ground_profile=None,
                          ordinary_only=False, query_cache=None, observed_start_minimum_support=None):
    """Prove the supplied legs in order and report the first blocked connection."""
    legs = []
    missing = ()
    status = QueryStatus.FEASIBLE
    cache = WorldQueryCache(world) if query_cache is None else query_cache
    for start, point in zip(points, points[1:]):
        surface, found = _advice_surface(world, point, cache)
        if surface is None:
            status, missing = found.status, found.missing_cells
            break
        connection = query_standable_connection(world, surface, point, start,
            query_cache=cache, standing_query=standing_query, ground_profile=ground_profile,
            ordinary_only=ordinary_only, allow_thin_snow=True,
            observed_start_minimum_support=observed_start_minimum_support if not legs else None)
        if connection.status is not QueryStatus.FEASIBLE:
            status, missing = connection.status, connection.missing_cells
            break
        legs.append((surface, point, connection.dependencies))
    return tuple(legs), status, missing


def _advice_surface(world, point, cache):
    x, y, z = point
    found = query_support_surfaces(world, math.floor(x), math.floor(z), y, y,
                                  query_cache=cache, allow_thin_snow=True)
    surface = next((s for s in found.surfaces
                    if abs(s.position[1] - y) <= 1.e-7
                    and s.region.min_x - 1.e-8 <= x <= s.region.max_x + 1.e-8
                    and s.region.min_z - 1.e-8 <= z <= s.region.max_z + 1.e-8), None)
    return surface, found


@dataclass(frozen=True, slots=True)
class GroundRouteAdvice:
    version: int
    points: tuple[tuple[float, float, float], ...]
    reaches_destination: bool
    scope_columns: tuple[int, int, int, int] | None = None
    strict_legs: tuple[StrictAdviceLeg, ...] = ()
    traversal_groups: tuple[tuple[int, int], ...] = ()
    endpoint_half_width: float | None = None


@dataclass(frozen=True, slots=True)
class MixedAdviceProof:
    """One observation's positive route prefix and first unprovable leg."""

    world: WorldView
    ground_profile: GroundMotionProfile
    status: QueryStatus
    missing_cells: tuple[BlockPos, ...] = ()
    failed_leg: StrictAdviceLeg | None = None
    path: tuple[SurfaceNode, ...] = ()
    segments: tuple[SurfaceEdge, ...] = ()
    strict_legs: tuple[StrictAdviceLeg, ...] = ()
    traversal_plans: tuple[GroundTraversalPlan, ...] = ()

    @property
    def ground_legs(self):
        return tuple((node.surface, node.position, edge.dependencies)
                     for node, edge in zip(self.path[1:], self.segments))

    def action_legs(self, action_route):
        from mc2p.motion_nav.actions.registry import action_spec

        strict = iter(self.strict_legs)
        return tuple(None if action_spec(action).merges_consecutive_edges else next(strict)
                     for action in action_route.actions)


def _strict_advice_groups(advice, specs, profiles):
    """Keep the strict entry and landing windows in one admission slice."""
    from mc2p.motion_nav.flat_sprint import sprint_braking_distance
    from mc2p.motion_nav.segment_entry import (
        STEP_ENTRY_BACKWARD_OFFSET_BLOCKS, ground_approach_distance,
        ground_approach_start, ground_landing_prefix_end,
    )

    points = advice.points
    strict_indices = {leg.leg_index for leg in advice.strict_legs}
    traversal_indices = {index for first, end in advice.traversal_groups
                         for index in range(first, end)}
    hard_edges = strict_indices | traversal_indices
    intervals = list(advice.traversal_groups)
    for leg in advice.strict_legs:
        index = leg.leg_index
        origin, landing = points[index:index + 2]
        dx, dz = landing[0] - origin[0], landing[2] - origin[2]
        length = math.hypot(dx, dz)
        air = specs[leg.kind].requires_verified_motion
        direction = (dx / length, dz / length) if air and length > 0. else None
        profile = profiles.action_profiles.profile_by_id(leg.profile_id)
        first = index
        if (profile is not None and first > 0 and first - 1 not in hard_edges
                and points[first - 1][1] == origin[1]):
            start = first - 1
            while (start > 0 and start - 1 not in hard_edges
                   and points[start - 1][1] == origin[1]):
                start -= 1
            backwards = (min(profile.entry_center_tolerance_blocks,
                             profile.maximum_backward_offset_blocks)
                         if air else STEP_ENTRY_BACKWARD_OFFSET_BLOCKS)
            distance = ground_approach_distance(points[first - 1], origin, profiles.ground,
                backward_offset=backwards, maximum_entry_speed=profile.maximum_entry_speed_blocks_per_second,
                required_yaw=math.atan2(-dx, dz) if air else None,
                maximum_yaw_error=math.radians(profile.maximum_yaw_error_degrees) if air else 0.)
            if profiles.ground_modes is not None:
                # Admission can select Sprint upstream; take its Walk
                # deceleration into the same delivered slice.
                distance += sprint_braking_distance()
            first = min(index - 1, start + ground_approach_start(points[start:index + 1], distance))
        end = index + 1
        if end < len(points) - 1 and end not in hard_edges:
            stop = end + 1
            while stop < len(points) - 1 and stop not in hard_edges:
                stop += 1
            end += ground_landing_prefix_end(points[end:stop + 1], direction)
        intervals.append((first, end))
    groups = []
    for first, end in sorted(intervals):
        if groups and first <= groups[-1][1]:
            groups[-1] = groups[-1][0], max(end, groups[-1][1])
        else:
            groups.append((first, end))
    return tuple(groups)


def _prove_advice_traversal(frame, profile, state_anchor, points, cache):
    from mc2p.motion_nav.fixed_route import FixedRoute, RoutePoint
    from mc2p.motion_nav.ground_traversal import verify_ground_traversal
    from mc2p.motion_nav.known_map_planner import SurfaceNode
    from mc2p.motion_nav.physics_adapter import PhysicsWorldView
    from mc2p.motion_nav.physics_types import JAVA_1_21_RULESET

    nodes = []
    for point in points:
        surface, found = _advice_surface(frame.world, point, cache)
        if surface is None:
            return (), None, found.missing_cells
        nodes.append(SurfaceNode(replace(surface, position=point)))
    route = FixedRoute('advice-ground-traversal', tuple(RoutePoint(*point) for point in points))
    result = verify_ground_traversal(state_anchor.physics_state, route,
        PhysicsWorldView(frame.world, JAVA_1_21_RULESET), profile, maximum_ticks=200,
        surface_node_path=tuple(node.node_id for node in nodes))
    return tuple(nodes), result.plan, result.missing_cells


def ground_proof_window(frame, ground_profile, ground_modes):
    """Start a successor while the admitted route still holds a stopping tail."""
    from mc2p.motion_nav.fixed_route import FixedRouteConfig, ground_release_distance
    from mc2p.motion_nav.flat_sprint import SPRINT_CALIBRATED_INERTIAL_SPEED, sprint_braking_distance
    from mc2p.motion_nav.ground_motion import PlanarBodyState

    body = frame.body
    x, _, z = body.position
    vx, _, vz = body.velocity_blocks_per_second
    current = PlanarBodyState(x, z, vx, vz, body.yaw_radians)
    config = FixedRouteConfig()
    stop_speed = config.stopped_speed_blocks_per_second
    speed_bound = ground_profile.maximum_speed_blocks_per_second
    retention = ground_profile.velocity_retention_per_tick
    walk_inertia = speed_bound * retention
    speed = math.hypot(vx, vz)
    braking = ground_release_distance(current, stop_speed, ground_profile,
                                      config.maximum_recovery_ticks)
    if ground_modes is not None:
        sprint = ground_modes.require(MovementMode.SPRINT).motion
        if body.is_sprinting or speed > walk_inertia * 1.01:
            calibrated_tail = sprint_braking_distance() * max(1.0, speed / SPRINT_CALIBRATED_INERTIAL_SPEED)
            walk = PlanarBodyState(0., 0., walk_inertia, 0., body.yaw_radians)
            braking = calibrated_tail + ground_release_distance(
                walk, stop_speed, ground_profile, config.maximum_recovery_ticks)
        speed_bound = max(speed_bound, sprint.maximum_speed_blocks_per_second)
    if retention > 0.:
        speed_bound = max(speed_bound, speed / retention)
    seconds = _SYNCHRONOUS_PROOF_SECONDS + _BACKGROUND_AND_TRANSFER_SECONDS
    tick_seconds = ground_profile.tick_seconds
    return braking + math.ceil(seconds / tick_seconds - 1.e-9) * tick_seconds * speed_bound


@dataclass(frozen=True, slots=True)
class GroundRouteProgress:
    accepted_prefix_id: str | None = None
    accepted_position: tuple[float, float, float] | None = None
    accepted_tick: int | None = None
    goal_revision: int | None = None
    boundary_position: tuple[float, float, float] | None = None
    advance_tick: int | None = None
    advanced_position: tuple[float, float, float] | None = None
    advance_count: int = 0
    local_missing: tuple = ()


class GroundNavigation:
    def __init__(self):
        self.progress = GroundRouteProgress()
        self.query_tick = None
        self.attempt_tick = -5
        self.revision = 0
        self.candidate = None
        self.accepted_completion_region = None
        self.advice = None
        self.advice_proof_limited = False
        self._advice_projection = RouteProjection()

    def set_route_advice(self, advice: GroundRouteAdvice | None) -> None:
        points = () if advice is None else advice.points
        distinct = tuple(point for index, point in enumerate(points)
                         if index == 0 or point != points[index - 1])
        self.advice = advice
        self.advice_proof_limited = False
        if advice is None:
            self.progress = replace(self.progress, local_missing=())
        if advice is not None and (advice.strict_legs or advice.traversal_groups):
            self._advice_projection.set_points(distinct)
        else:
            self._advice_projection.set_points(merge_collinear_ground_runs(distinct))

    def advice_length_to_endpoint(self, body, endpoint) -> float:
        """Estimate a forward attachment without spending a world proof."""
        advice = self.advice
        projection = RouteProjection(self._advice_projection.points)
        if len(projection.points) < 2:
            return math.inf
        distance, first, position, along = projection.project(body)
        gap, last, _, finish = projection.project(endpoint)
        if gap >= .25 or finish < along:
            return math.inf
        length = distance + finish - along + gap
        if body[1] != position[1]:
            return length
        protected = min(
            (start for start, end in advice.traversal_groups if end > first),
            default=last + 1,
        )
        protected = min(protected, min(
            (leg.leg_index for leg in advice.strict_legs if leg.leg_index >= first),
            default=last + 1,
        ))
        stop = min(last + 1, protected, first + _ADVICE_PROOF_LEGS)
        attachment_limit = min(finish, along + _ADVICE_PROOF_DISTANCE - distance)
        for index in range(first + 1, stop + 1):
            vertex = projection.points[index]
            if vertex[1] != body[1] or projection.distances[index] > attachment_limit:
                break
            length = min(length, math.dist(body, vertex) + finish - projection.distances[index] + gap)
        return length

    def _route_advice_window(self, body):
        points = self._advice_projection.points
        if len(points) < 2:
            return (body,), body
        distance, index, projected, _ = self._advice_projection.project(body)
        # Try attaching within the forward arc budget, retaining the corner
        # behind the projection in case none of those chords is feasible.
        window = [body, points[index]]
        self._limit_advice_legs(
            window, projected, points[index + 1:index + _ADVICE_PROOF_LEGS + 1],
            _ADVICE_PROOF_DISTANCE - distance,
        )
        return tuple(window), projected

    def _limit_advice_legs(self, window, start, endpoints, remaining):
        for end in endpoints:
            # Ordinary inputs consume the same horizontal proof budget on
            # treads as on level ground. Keep the full vertex at a step.
            length = (math.hypot(end[0] - start[0], end[2] - start[2])
                      if abs(end[1] - start[1]) <= .6 + 1.e-9 else math.dist(start, end))
            if remaining < length:
                self.advice_proof_limited = True
                if remaining > 1.e-8 and abs(start[1] - end[1]) <= 1.e-9:
                    window.append(tuple(a + (b-a)*remaining/length for a, b in zip(start, end)))
                break
            remaining -= length
            if math.dist(window[-1], end) > 1.e-8:
                window.append(end)
            start = end
        self.advice_proof_limited |= bool(endpoints) and start != self._advice_projection.points[-1]

    def prove_route_advice(self, frame, *, ground_profile=None):
        from mc2p.motion_nav.route_straightening import (
            DEFAULT_ROUTE_STRAIGHTENING, _shortcut_dependencies, attach_walk_prefix,
        )

        self.advice_proof_limited = False
        points, projected = self._route_advice_window(frame.body.position)
        cache = WorldQueryCache(frame.world)

        def prove(points, *, ordinary_only=False):
            minimum_start_support = None
            if not ordinary_only and len(points) > 1 and points[0] == frame.body.position:
                minimum_start_support = observed_subblock_start_support(frame.body, points[1])
            return prove_ground_polyline(frame.world, points, ground_profile=ground_profile,
                                         ordinary_only=ordinary_only, query_cache=cache,
                                         observed_start_minimum_support=minimum_start_support)

        def prove_walk(run):
            proved = prove(run, ordinary_only=True)[0]
            if proved or ground_profile is None:
                return proved
            standing_query = cache.standing_query()
            margin = DEFAULT_ROUTE_STRAIGHTENING.margin_blocks
            level = [run[0]]
            for point in run[1:]:
                if abs(point[1] - level[-1][1]) > 1.e-9:
                    break
                if _shortcut_dependencies(
                        standing_query, level[-1], point, frame.world,
                        ground_profile, 1.8, margin) is None:
                    break
                level.append(point)
            if len(level) < 2:
                return ()
            return prove(tuple(level))[0]

        end, attached = attach_walk_prefix(points, projected, prove_walk, first_forward_point=2)
        suffix = points[end:] if attached else (points[0], *points[2:])
        legs, status, missing = prove(suffix)
        if not attached and not legs and status is QueryStatus.BLOCKED:
            # Only a blocked entry chord needs the retained corner.
            bounded = [points[0]]
            self._limit_advice_legs(bounded, points[0], points[1:_ADVICE_PROOF_LEGS + 1],
                                    _ADVICE_PROOF_DISTANCE)
            suffix = tuple(bounded)
            legs, status, missing = prove(suffix)
        if len(legs) < len(suffix) - 1:
            if status is QueryStatus.FEASIBLE:
                status = QueryStatus.BLOCKED
            start, failed = suffix[len(legs):len(legs) + 2]
            if abs(start[1] - failed[1]) <= 1.e-9 and math.dist(start, failed) >= 1.:
                # Find a usable part of a compressed leg without guessing its
                # standing region or dropping evidence of the failed proof.
                best, lower, upper = (), 0., 1.
                for _ in range(_ADVICE_CUTOFF_CHECKS):
                    middle = (lower + upper) / 2.
                    cut = tuple(a + (b-a)*middle for a, b in zip(start, failed))
                    partial, _, _ = prove((start, cut))
                    if partial:
                        best, lower = partial, middle
                    else:
                        upper = middle
                legs += best
        self.progress = replace(self.progress, local_missing=missing)
        return attached + legs, status, missing

    def prove_mixed_route_advice(self, frame, *, profiles, damage_budget, state_anchor,
                                 completed_legs=()):
        """Prove a bounded prefix and keep each selected strict group whole."""
        from mc2p.motion_nav.actions.registry import ACTION_REGISTRY
        from mc2p.motion_nav.fixed_route import FixedRouteConfig
        from mc2p.motion_nav.known_map_planner import (
            KnownMapBounds, SurfaceNode, SurfaceWalkEdge, _SurfaceExpander, _walk_transition,
        )
        from mc2p.motion_nav.route_straightening import attach_walk_prefix

        advice = self.advice
        world = frame.world
        profile = profiles.ground
        self.advice_proof_limited = False
        strict_by_index = {leg.leg_index: leg for leg in advice.strict_legs}
        strict_kinds = {leg.kind for leg in advice.strict_legs}
        specs = {spec.kind_name: spec for spec in ACTION_REGISTRY.edge_generation_specs
                 if spec.kind_name in strict_kinds}
        completed = max((leg.leg_index + 1 for leg in advice.strict_legs
                         if leg.identity in completed_legs), default=0)
        first_strict = min((i for i in strict_by_index if i >= completed),
                           default=len(advice.points) - 1)
        body = frame.body.position
        points = advice.points
        cache = WorldQueryCache(world)
        projection = RouteProjection(points[completed:first_strict + 1]).project(body)
        index = completed if projection is None else completed + projection[1]
        intervals = _strict_advice_groups(advice, specs, profiles)
        traversal_by_start = dict(advice.traversal_groups)
        for first, end in advice.traversal_groups:
            if first < index < end:
                index = first
                break
        visited = (body, *points[index:])
        min_x, min_y, min_z = map(math.floor, map(min, zip(*visited)))
        max_x, max_y, max_z = map(math.floor, map(max, zip(*visited)))
        walk_mode = (None if profiles.ground_modes is None
                     else profiles.ground_modes.require(MovementMode.WALK))
        expander = _SurfaceExpander(world,
            KnownMapBounds(min_x-1, max_x+1, min_y, max_y, min_z-1, max_z+1, False, 4),
            profile, profiles.action_profiles, damage_budget=damage_budget,
            ground_mode_profile=walk_mode, allow_partial_surfaces=True,
            enabled_action_specs=tuple(specs.values()))

        path, segments, strict_legs, traversals = [], [], [], []
        status, missing, failed_leg = QueryStatus.FEASIBLE, (), None
        checkpoint = None
        distance = 0.
        position = body
        ordinary = {}
        body_origin = None
        body_column = math.floor(body[0]), math.floor(body[2])

        def body_start():
            nonlocal body_origin
            if body_origin is None:
                node_id, missing = surface_for_body(world, frame.body, allow_thin_snow=True)
                surface, entry = None, None
                if node_id is not None:
                    surface, found = query_surface_by_id(world, node_id, query_cache=cache,
                                                        allow_thin_snow=True)
                    if surface is None:
                        missing = tuple(sorted(set(missing) | set(found.missing_cells)))
                    elif (abs(surface.position[1] - body[1]) > 1.e-7
                          and not any(source.minimum_feet_y - 1.e-7 <= body[1]
                                      <= source.nominal_feet_y + 1.e-7
                                      for source in surface.thin_snow_foundations)):
                        surface = None
                    if (node_id.column_x, node_id.column_z) != body_column:
                        if surface is not None and frame.body.is_on_ground:
                            entry = query_standable_connection(world, surface, surface.position, body,
                                query_cache=cache, ground_profile=profile, allow_thin_snow=True,
                                observed_start_minimum_support=FixedRouteConfig().minimum_support_fraction)
                        if entry is None or entry.status is not QueryStatus.FEASIBLE:
                            surface, found = _advice_surface(world, body, cache)
                            missing, entry = found.missing_cells, None
                body_origin = surface, missing, entry
            return body_origin

        def prove_leg(start, end):
            key = start, end
            if key not in ordinary:
                entry = body_start()[2] if start == body and frame.body.is_on_ground else None
                observed = None if entry is None else FixedRouteConfig().minimum_support_fraction
                legs, status, missing = prove_ground_polyline(world, key, ground_profile=profile,
                    query_cache=cache, observed_start_minimum_support=observed)
                if legs and entry is not None:
                    surface, point, deps = legs[0]
                    legs = ((surface, point, tuple(sorted(set(deps) | set(entry.dependencies)))),)
                ordinary[key] = legs, status, missing
            return ordinary[key]

        def prove_walk(run):
            proved = []
            for start, end in zip(run, run[1:]):
                if abs(start[1] - end[1]) > 1.e-9:
                    break
                legs, _, _ = prove_leg(start, end)
                if not legs:
                    break
                proved.extend(legs)
            return tuple(proved)

        def append_walk(surface, point, dependencies, *, height_proof=False):
            node = SurfaceNode(replace(surface, position=point))
            length = math.dist(path[-1].position, point)
            cost = length / profile.maximum_speed_blocks_per_second
            segments.append(SurfaceWalkEdge(path[-1].node_id, node.node_id, cost, dependencies,
                _walk_transition(profile, cost, dependencies, mode_profile=walk_mode),
                requires_ground_traversal_proof=height_proof))
            path.append(node)

        if projection is not None and body != points[index]:
            protected = next((max(index, start) for start, end in intervals if end > index),
                             len(points) - 1)
            candidates, projected = [body, points[index]], projection[2]
            available = _ADVICE_PROOF_DISTANCE - projection[0]
            previous = projected
            for point in points[index + 1:min(protected, index + _ADVICE_PROOF_LEGS) + 1]:
                available -= math.dist(previous, point)
                if available < 0.:
                    break
                candidates.append(point)
                previous = point
            end, attached = attach_walk_prefix(candidates, projected, prove_walk, first_forward_point=2)
            if attached:
                source, _, _ = body_start()
                if source is not None:
                    path.append(SurfaceNode(replace(source, position=body)))
                    for surface, point, deps in attached:
                        distance += math.dist(position, point)
                        append_walk(surface, point, deps)
                        position = point
                    index += end - 1

        while index < len(points) - 1:
            if checkpoint is not None and index == checkpoint[0]:
                checkpoint = None
            if checkpoint is None:
                if distance >= _ADVICE_PROOF_DISTANCE or len(segments) >= _ADVICE_PROOF_LEGS:
                    break
                for first, end in intervals:
                    if first <= index < end:
                        checkpoint = end, len(path), len(segments), len(strict_legs), len(traversals)
                        break
            leg = strict_by_index.get(index)
            point = points[index + 1]
            traversal_end = traversal_by_start.get(index)
            if traversal_end is not None:
                if state_anchor is None:
                    self.advice_proof_limited = True
                    break
                traversal_nodes, plan, missing = _prove_advice_traversal(
                    frame, profile, state_anchor, points[index:traversal_end + 1], cache)
                if plan is None:
                    status = QueryStatus.NEEDS_INFORMATION if missing else QueryStatus.BLOCKED
                    break
                if not path:
                    path.append(traversal_nodes[0])
                dependencies = plan.dependencies
                distances = zip(traversal_nodes, traversal_nodes[1:])
                for start, end in distances:
                    distance += math.dist(start.position, end.position)
                    append_walk(end.surface, end.position, dependencies, height_proof=True)
                traversals.append(plan)
                index, position = traversal_end, traversal_nodes[-1].position
                continue
            if leg is not None:
                rebuilt = expander.rebuild_advice_edge(leg, points[index], point)
                start, end, edge, missing = rebuilt
                if edge is None:
                    failed_leg = leg
                    status = QueryStatus.NEEDS_INFORMATION if missing else QueryStatus.BLOCKED
                    break
                if not path:
                    path.append(start)
                elif (path[-1].node_id != start.node_id
                      or math.dist(path[-1].position, start.position) > 1.e-7):
                    status = QueryStatus.BLOCKED
                    break
                else:
                    path[-1] = start
                path.append(end)
                segments.append(edge)
                strict_legs.append(leg)
            elif position != point:
                length = math.dist(position, point)
                remaining = _ADVICE_PROOF_DISTANCE - distance
                limited = checkpoint is None and length > remaining
                if limited and abs(point[1] - position[1]) <= 1.e-9:
                    if remaining <= 1.e-8:
                        break
                    point = tuple(a + (b-a)*remaining/length for a, b in zip(position, point))
                if abs(position[1] - point[1]) > .6 + 1.e-9:
                    status = QueryStatus.BLOCKED
                    break
                proved, status, missing = prove_leg(position, point)
                if not proved and not path and status is QueryStatus.BLOCKED:
                    corner = points[index]
                    if abs(position[1] - corner[1]) <= .6 + 1.e-9 and corner != position:
                        attached, _, _ = prove_leg(position, corner)
                        if attached:
                            source, _, _ = body_start()
                            if source is not None:
                                path.append(SurfaceNode(replace(source, position=position)))
                                append_walk(*attached[0])
                                distance += math.dist(position, corner)
                                position = corner
                                continue
                if not proved:
                    if status is QueryStatus.FEASIBLE:
                        status = QueryStatus.BLOCKED
                    break
                if not path:
                    source, missing, _ = body_start()
                    if source is None:
                        status = QueryStatus.NEEDS_INFORMATION if missing else QueryStatus.BLOCKED
                        break
                    path.append(SurfaceNode(replace(source, position=position)))
                append_walk(*proved[0])
                if limited:
                    self.advice_proof_limited = True
                    break
            distance += math.dist(position, point)
            position = point
            index += 1

        if checkpoint is not None and index < checkpoint[0]:
            end, keep_path, keep_segments, keep_strict, keep_traversals = checkpoint
            if (status is not QueryStatus.FEASIBLE and failed_leg is None
                    and leg is None and len(strict_legs) > keep_strict):
                failed_leg = strict_legs[-1]
            del path[keep_path:]
            del segments[keep_segments:]
            del strict_legs[keep_strict:]
            del traversals[keep_traversals:]
        self.advice_proof_limited |= (index < len(points) - 1 and status is QueryStatus.FEASIBLE
                                      and checkpoint is None)
        if segments and state_anchor is not None:
            from mc2p.motion_nav.actions.controlled_drop import prove_low_descent
            from mc2p.motion_nav.route_joint_proof import prove_selected_turns

            if strict_legs and not traversals:
                descent = prove_low_descent(expander.edge_context, tuple(path), segments,
                                            state_anchor.physics_state)
                if descent is not None:
                    promoted, plan = descent
                    for index, walk in promoted:
                        segments[index] = walk
                    traversals.append(plan)
                    del strict_legs[:len(promoted)]
            joint = prove_selected_turns(world, tuple(path), tuple(segments),
                                         state_anchor.physics_state, profile)
            if joint.failed_index is not None:
                from mc2p.motion_nav.actions.long_jump import SurfaceLongJumpEdge

                failed_edge = segments[joint.failed_index]
                assert type(failed_edge) is SurfaceLongJumpEdge
                failed_leg = next(leg for leg in strict_legs if leg.kind == "long_jump"
                    and leg.start_node_id == failed_edge.start
                    and leg.end_node_id == failed_edge.end)
                missing = joint.missing_cells
                status = QueryStatus.NEEDS_INFORMATION if missing else QueryStatus.BLOCKED
                path, segments, strict_legs, traversals = [], [], [], []
            else:
                segments = joint.segments
        self.progress = replace(self.progress, local_missing=missing)
        return MixedAdviceProof(world, profile, status, missing, failed_leg,
            tuple(path) if segments else (), tuple(segments), tuple(strict_legs), tuple(traversals))

    @staticmethod
    def tick(frame):
        return frame.body.movement_tick_id if frame.body.movement_tick_id is not None else frame.body.sequence_id

    def query(self, frame, goal, *, ground_profile=None):
        tick = self.tick(frame)
        if tick == self.query_tick:
            return None, None, ()
        self.query_tick = tick
        region = goal.region.as_tuple()
        point = tuple((a+b)/2 for a,b in zip(region[:3],region[3:]))
        result = goal_direction_step(frame.world, frame.body, WalkReachGoal(point,goal.region),
                                     ground_profile=ground_profile)
        self.candidate = frame.body,frame.world.geometry_revision,result
        self.progress = replace(self.progress, local_missing=result[2])
        return result

    def candidate_for(self, frame, goal):
        if self.candidate is None or self.query_tick != self.tick(frame):
            return None
        body,revision,result = self.candidate
        if body != frame.body or revision != frame.world.geometry_revision or result[0] is None:
            return None
        region = goal.region.as_tuple()
        destination = tuple((a+b)/2 for a,b in zip(region[:3],region[3:]))
        return result if math.dist(result[1],destination)<=1.e-7 else None

    @staticmethod
    def inside(position, point):
        return (abs(position[0]-point[0]) <= .5 and abs(position[1]-point[1]) <= .08
                and abs(position[2]-point[2]) <= .5)

    def revise(self, revision):
        if self.progress.goal_revision != revision:
            self.progress = replace(self.progress,boundary_position=None,local_missing=())

    def observe(self, frame):
        p = self.progress
        if p.boundary_position is not None and self.inside(frame.body.position,p.boundary_position):
            self.progress = replace(p, advance_tick=self.tick(frame),
                advanced_position=p.boundary_position, advance_count=p.advance_count+1,
                boundary_position=(p.accepted_position if p.accepted_position != p.boundary_position else None))

    def accepted(self, route, point, frame, *, completion_region=None):
        self.accepted_completion_region = completion_region
        p = self.progress
        boundary = p.boundary_position if p.goal_revision == route.goal_revision else None
        if boundary is not None:
            a = frame.body.position
            direction = tuple(b-v for v,b in zip(a,point))
            length2 = sum(v*v for v in direction)
            along = 0. if not length2 else sum((b-v)*d for b,v,d in zip(boundary,a,direction))/length2
            projected = tuple(v+along*d for v,d in zip(a,direction))
            if not (0. < along < 1. and self.inside(projected,boundary)):
                boundary = None
        self.progress = replace(p, accepted_prefix_id=route.route_id, accepted_position=point,
            accepted_tick=self.tick(frame), goal_revision=route.goal_revision,
            boundary_position=point if boundary is None else boundary, local_missing=())
