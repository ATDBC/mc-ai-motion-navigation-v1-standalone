"""T196: prove shortcuts before sprint annotation, retaining short Walk edges."""
from __future__ import annotations

from bisect import bisect_right
from dataclasses import dataclass, replace
import math

from mc2p.motion_nav.actions.contracts import BodyCommitment
from mc2p.motion_nav.actions.registry import ACTION_REGISTRY
from mc2p.motion_nav.geometry import QueryStatus, occupied_cells_for_sweep, query_support, sweep
from mc2p.motion_nav.known_map_planner import (
    SurfaceNode, SurfacePlanningStatus, SurfaceWalkEdge, _walk_transition,
    rescore_surface_candidate, seconds_to_planning_ticks,
)
from mc2p.motion_nav.movement_transition import MovementMode
from mc2p.motion_nav.standing_regions import LineDecision, StandingRegions
from mc2p.motion_nav.segment_entry import (
    STEP_ENTRY_BACKWARD_OFFSET_BLOCKS, ground_approach_distance,
    ground_approach_start, ground_landing_prefix_end,
)
from mc2p.motion_nav.support_surfaces import query_support_surfaces
from mc2p.motion_nav.thin_snow import thin_snow_foundations_along, thin_snow_ground_view
from mc2p.motion_nav.world_model import Aabb


@dataclass(frozen=True, slots=True)
class RouteStraighteningConfig:
    margin_blocks: float = .2
    maximum_line_checks: int = 64


DEFAULT_ROUTE_STRAIGHTENING = RouteStraighteningConfig()


def attach_walk_prefix(points, projected_start, prove_walk, *, first_forward_point=1):
    """Join the farthest reachable vertex of the ordinary prefix beyond the projection."""
    if len(points) < 3 or projected_start[1] != points[0][1]:
        return 0, ()
    # Only prove the forward prefix from its projection. A retained vertex
    # behind the projection is available if none of the new chords works.
    prefix = prove_walk((projected_start, *points[first_forward_point:]))
    end = first_forward_point + len(prefix) - 1
    for index in range(end, 1, -1):
        chord = prove_walk((points[0], points[index]))
        if chord:
            return end, chord + prefix[index - first_forward_point + 1:]
    return 0, ()


def _precise_shortcut_dependencies(a, b, world, profile, height, margin):
    """Prove a shortcut through terrain outside the ordinary bitmap case."""
    if abs(a[1] - b[1]) > 1.e-9:
        return None
    half = .3 + margin
    box = Aabb(a[0]-half, a[1], a[2]-half,
               a[0]+half, a[1]+height, a[2]+half)
    dx, dz = b[0]-a[0], b[2]-a[2]
    clearance = sweep(box, (dx, 0., dz), world)
    if clearance.status is not QueryStatus.FEASIBLE:
        return None
    dependencies = set(clearance.dependencies)
    count = max(1, math.ceil(math.hypot(dx, dz)/.25))
    for k in range(count+1):
        support = query_support(box.moved(dx*k/count, 0., dz*k/count), world)
        if (support.status is not QueryStatus.FEASIBLE or support.support_fraction < .999
                or not profile.allows_support_materials(support.support_materials)):
            return None
        dependencies.update(support.dependencies)
    dependencies = tuple(sorted(dependencies))
    if not profile.allows_occupancy_cells(world, occupied_cells_for_sweep(box, (dx, 0., dz))):
        return None
    return dependencies


def _shortcut_dependencies(query, a, b, world, profile, height, margin, *,
                           endpoints=(), real_only=False, decision=None):
    if decision is None:
        dependencies = query.prove(a, b, .3, margin, profile, height=height,
                                   endpoints=endpoints, real_only=real_only)
        if dependencies is not None:
            return dependencies
    view = query.regions.world if real_only else world
    precise = _precise_shortcut_dependencies(a, b, view, profile, height, margin)
    if precise is None and height == 1.8 and abs(a[1] - b[1]) <= 1.e-9:
        foundations = thin_snow_foundations_along(view, a, b, half_width=.3 + margin)
        if foundations:
            projected = thin_snow_ground_view(view, foundations)
            precise = _precise_shortcut_dependencies(a, b, projected, profile, height, margin)
            if precise is not None:
                positions = set(precise)
                positions.update(source.snow_cell for source in foundations
                                 if source.floor_cell in positions)
                precise = tuple(positions)
    return None if precise is None else tuple(sorted(set(endpoints) | set(precise)))


def _resample(first, last, world, profile, mode_profile, height, margin, *,
              standing_query, real_only=False):
    a, b = first.position, last.position
    dx, dz = b[0]-a[0], b[2]-a[2]
    count = int(round(max(abs(dx), abs(dz))))
    if count < 1:
        return None
    nodes = [first]
    for k in range(1, count):
        position = (a[0]+k*dx/count, a[1], a[2]+k*dz/count)
        surfaces = query_support_surfaces(world, math.floor(position[0]),
            math.floor(position[2]), a[1], a[1], body_height=height, allow_thin_snow=height == 1.8)
        surface = next((s for s in surfaces.surfaces
                        if abs(s.position[1]-a[1]) <= 1.e-9
                        and s.region.min_x <= position[0] <= s.region.max_x
                        and s.region.min_z <= position[2] <= s.region.max_z), None)
        if surface is None:
            return None
        nodes.append(SurfaceNode(replace(surface, position=position)))
    nodes.append(last)
    edges = []
    for first, last in zip(nodes, nodes[1:]):
        dependencies = _shortcut_dependencies(
            standing_query, first.position, last.position, world, profile, height, margin,
            endpoints=(*first.dependencies, *last.dependencies), real_only=real_only)
        if dependencies is None:
            return None
        cost = math.dist(first.position, last.position)/profile.maximum_speed_blocks_per_second
        edges.append(SurfaceWalkEdge(first.node_id, last.node_id, cost, dependencies,
            _walk_transition(profile, cost, dependencies, mode_profile=mode_profile),
            body_height_blocks=height))
    return nodes, edges


def ordinary_walk(edge, a, b):
    spec = ACTION_REGISTRY.for_edge(type(edge))
    return (spec.merges_consecutive_edges and spec.forms_ground_traversal_run
            and spec.allows_forward_route_entry(edge)
            and edge.transition.mode is MovementMode.WALK
            and edge.body_height_blocks == 1.8
            and abs(a.position[1]-b.position[1]) <= 1.e-9
            and all(abs(v-math.floor(v)-.5) <= 1.e-9
                    for node in (a,b) for v in (node.position[0],node.position[2])))

def strict_approach_distance(previous, target, edge, profile):
    window = getattr(edge, "entry_window", None)
    return ground_approach_distance(previous, target, profile,
        backward_offset=(STEP_ENTRY_BACKWARD_OFFSET_BLOCKS if window is None
                         else max(0., -window.minimum_longitudinal_offset_blocks)),
        maximum_entry_speed=(edge.transition.entry.maximum_speed_blocks_per_second
                             if window is None else window.maximum_speed_blocks_per_second),
        required_yaw=None if window is None else window.required_yaw_radians,
        maximum_yaw_error=0. if window is None else (window.maximum_yaw_error_radians or 0.))


def strict_landing_prefix_end(source, walk_points, edge):
    spec = ACTION_REGISTRY.for_edge(type(edge))
    if spec.body_commitment is not BodyCommitment.TRANSITION:
        return 0
    dx = walk_points[0][0] - source[0]
    dz = walk_points[0][2] - source[2]
    length = math.hypot(dx, dz)
    direction = ((dx / length, dz / length)
                 if spec.requires_verified_motion and length > 0. else None)
    return ground_landing_prefix_end(walk_points, direction)


def _walk_chords(points, probe, budget):
    end = len(points) - 1
    original_length = 0.
    corners = []
    direction = None
    for index, (a, b) in enumerate(zip(points, points[1:])):
        original_length += math.dist(a, b)
        dx, dz = round(b[0] - a[0]), round(b[2] - a[2])
        if dx == dz == 0:
            continue
        if direction is not None:
            px, pz = direction
            if px * dz != pz * dx or px * dx + pz * dz < 0:
                corners.append(index)
        direction = dx, dz
    if not corners or original_length <= math.dist(points[0], points[end]) + 1.e-9:
        return ()

    def check(start, target):
        nonlocal budget
        budget -= 1
        return probe(start, target)

    if check(0, end):
        return ((0, end),)

    def farthest(start, first):
        best = first
        failed = end if start == 0 else end + 1
        step = 1
        while budget and best + 1 < failed and best < end:
            target = min(first + step, failed - 1)
            if not check(start, target):
                failed = target
                break
            best = target
            step *= 2
        while budget and best + 1 < failed and best < end:
            target = (best + failed) // 2
            if check(start, target):
                best = target
            else:
                failed = target
        return best

    chords = []
    current = 0
    while budget:
        next_corner = bisect_right(corners, current)
        if next_corner == len(corners):
            break
        corner = corners[next_corner]
        first = corner + 1
        start = current
        if (start == 0 and first == end) or not check(start, first):
            current = corner
            if not budget or corner - start < 2 or not check(corner - 1, first):
                continue
            # The next corner is reachable from the straight arm. Find the
            # earliest start that cuts it before extending the proved chord.
            blocked, visible = start, corner - 1
            while budget and visible - blocked > 1:
                middle = (blocked + visible) // 2
                if check(middle, first):
                    visible = middle
                else:
                    blocked = middle
            start = visible
        current = farthest(start, first)
        chords.append((start, current))
    return tuple(chords)


def straighten_candidate(candidate, request, world, config=DEFAULT_ROUTE_STRAIGHTENING, *,
                         standing_query=None, line_query=None, resample=None, anchor=None):
    """Shorten proved level runs; unavailable shortcut facts never block a route.

    The check budget bounds shortcut search probes. Rebuilding an accepted line
    also proves each short edge separately for downstream validation ownership.
    """
    if (candidate.status is not SurfacePlanningStatus.COMPLETE
            or request.cost_recipe is not None or request.route_costs is not None
            or candidate.route_costs is not None or not candidate.segments):
        return candidate
    mode_profile = next((p for p in candidate.ground_mode_profiles
                         if p.mode is MovementMode.WALK), None)
    profile = candidate.ground_profile if mode_profile is None else mode_profile.motion
    if profile is None:
        return candidate
    if standing_query is None:
        standing_query = StandingRegions().bind_real(world)
    pairs = {(a,b) for plan in candidate.ground_traversal_plans
             for a,b in zip(plan.surface_node_path, plan.surface_node_path[1:])}

    def ordinary(i):
        edge = candidate.segments[i]
        return ((edge.start,edge.end) not in pairs
                and ordinary_walk(edge, *candidate.path[i:i+2]))

    def probe(first, last, real_only):
        nonlocal checks
        checks += 1
        a, b = candidate.path[first].position, candidate.path[last].position
        if line_query is None:
            decision = standing_query.line(a, b, .3, config.margin_blocks, profile,
                                           real_only=real_only)
            return (decision is LineDecision.ACCEPT
                    or decision is LineDecision.FALLBACK and _shortcut_dependencies(
                        standing_query, a, b, world, profile, 1.8, config.margin_blocks,
                        real_only=real_only, decision=decision) is not None)
        return line_query(a,b,world,profile,1.8,config.margin_blocks,real_only=real_only)

    path, edges = [candidate.path[0]], []
    checks = 0
    changed = False
    total = len(candidate.segments)


    def keep(start, end):
        edges.extend(candidate.segments[start:end])
        path.extend(candidate.path[start+1:end+1])

    i = 0
    while i < total:
        if not ordinary(i):
            keep(i, i+1)
            i += 1
            continue
        end = i+1
        while end < total and ordinary(end):
            end += 1
        start, limit = i, end
        if i > 0 or end < total:
            walk_points = tuple(node.position for node in candidate.path[i:end + 1])
            if i > 0:
                start += strict_landing_prefix_end(
                    candidate.path[i - 1].position, walk_points, candidate.segments[i - 1])
            if (end < total and ACTION_REGISTRY.for_edge(type(candidate.segments[end]))
                    .body_commitment is BodyCommitment.TRANSITION):
                distance = strict_approach_distance(
                    *walk_points[-2:], candidate.segments[end], profile)
                limit = i + min(end - i - 1, ground_approach_start(walk_points, distance))
        if end == total:
            limit = end - 1
        limit = max(start, limit)
        keep(i, start)
        split = min(limit,max(start,anchor)) if anchor is not None else start
        for left, right in ((start, split), (split, limit)):
            budget = config.maximum_line_checks - checks
            if right - left < 2 or budget <= 0:
                keep(left, right)
                continue
            real_only = anchor is not None and right <= anchor
            points = tuple(node.position for node in candidate.path[left:right + 1])
            chords = _walk_chords(points, lambda u, v: probe(left + u, left + v, real_only), budget)
            retained = left
            for u, v in chords:
                keep(retained, left + u)
                args = (candidate.path[left + u], candidate.path[left + v], world,
                        profile, mode_profile, 1.8, config.margin_blocks)
                rebuilt = (_resample(*args, standing_query=standing_query, real_only=real_only)
                           if resample is None else resample(*args, real_only=real_only))
                if rebuilt is None:
                    keep(left + u, left + v)
                else:
                    nodes, new_edges = rebuilt
                    path.extend(nodes[1:])
                    edges.extend(new_edges)
                    changed = True
                retained = left + v
            keep(retained, right)
        keep(limit, end)
        i = end
    if not changed:
        return candidate
    dependencies = {p for leg in (*edges, *candidate.ground_traversal_plans)
                    for p in leg.dependencies}
    seconds_saved = (sum(e.cost_seconds for e in candidate.segments)
                     - sum(e.cost_seconds for e in edges))
    ticks_saved = (sum(seconds_to_planning_ticks(e.cost_seconds) for e in candidate.segments)
                   - sum(seconds_to_planning_ticks(e.cost_seconds) for e in edges))
    return rescore_surface_candidate(replace(candidate, path=tuple(path), segments=tuple(edges),
        dependencies=tuple(sorted(dependencies)),
        total_cost_seconds=candidate.total_cost_seconds-seconds_saved,
        total_cost_ticks=candidate.total_cost_ticks-ticks_saved), None)
