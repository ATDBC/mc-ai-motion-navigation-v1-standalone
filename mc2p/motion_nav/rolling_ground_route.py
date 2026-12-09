"""Optional, bounded ordinary-ground geometry refinement owned by a route."""
from __future__ import annotations

from dataclasses import replace
import math

from mc2p.motion_nav.geometry import QueryStatus, occupied_cells_for_sweep, query_support, sweep
from mc2p.motion_nav.known_map_planner import SurfaceNode, SurfaceWalkEdge, _walk_transition, seconds_to_planning_ticks
from mc2p.motion_nav.movement_transition import MovementMode
from mc2p.motion_nav.route_validation import query_surface_walk_edge
from mc2p.motion_nav.support_surfaces import query_support_surfaces
from mc2p.motion_nav.world_model import Aabb


WINDOW_EDGES = 24
MAXIMUM_PRIMITIVE_BLOCKS = 2.0


def prove_ground_shortcut(world, first, position, motion, mode, *, dependencies=None):
    """Prove one short edge with full support under a one-block-wide sweep."""
    length = math.dist(first.position, position)
    if length > MAXIMUM_PRIMITIVE_BLOCKS + 1e-9:
        return None
    found = query_support_surfaces(world, math.floor(position[0]), math.floor(position[2]),
                                   position[1], position[1])
    surface = next((s for s in found.surfaces
                    if s.region.min_x <= position[0] <= s.region.max_x
                    and s.region.min_z <= position[2] <= s.region.max_z), None)
    if surface is None:
        return None
    last = SurfaceNode(replace(surface, position=position))
    ordinary = world.standing_query().prove(
        first.position, position, .3, .2, motion,
        endpoints=(*first.dependencies, *last.dependencies))
    if ordinary is not None:
        if dependencies is not None:
            dependencies.update(ordinary)
        duration = length / motion.maximum_speed_blocks_per_second
        return last, SurfaceWalkEdge(first.node_id, last.node_id, duration, ordinary,
            _walk_transition(motion, duration, ordinary, mode_profile=mode))
    a = first.position
    dx,dz = position[0]-a[0],position[2]-a[2]
    box = Aabb(a[0]-.5,a[1],a[2]-.5,a[0]+.5,a[1]+1.8,a[2]+.5)
    clearance = sweep(box,(dx,0.,dz),world)
    deps = set(clearance.dependencies) | set(surface.dependencies)
    if dependencies is not None:
        dependencies.update(deps)
    if clearance.status is not QueryStatus.FEASIBLE:
        return None
    samples = max(1,math.ceil(math.hypot(dx,dz)/.25))
    for k in range(samples+1):
        support = query_support(box.moved(dx*k/samples,0.,dz*k/samples),world)
        deps.update(support.dependencies)
        if dependencies is not None:
            dependencies.update(support.dependencies)
        if (support.status is not QueryStatus.FEASIBLE or support.support_fraction < .999
                or not motion.allows_support_materials(support.support_materials)):
            return None
    status, edge_deps = query_surface_walk_edge(world,first.surface,last.surface,
                                               ground_profile=motion)
    deps.update(edge_deps)
    if dependencies is not None:
        dependencies.update(edge_deps)
    deps = tuple(sorted(deps))
    if (status is not QueryStatus.FEASIBLE
            or not motion.allows_occupancy_cells(world, occupied_cells_for_sweep(box, (dx, 0., dz)))):
        return None
    duration = length/motion.maximum_speed_blocks_per_second
    return last, SurfaceWalkEdge(first.node_id,last.node_id,duration,deps,
        _walk_transition(motion,duration,deps,mode_profile=mode))


def supports_rolling_refinement(candidate):
    from mc2p.motion_nav.actions.registry import ACTION_REGISTRY
    if (candidate is None or len(candidate.path) < 3 or candidate.route_costs is not None
            or candidate.cost_recipe_identity is not None or candidate.ground_traversal_plans):
        return False
    height = candidate.path[0].position[1]
    if (any(e.transition is not None and e.transition.mode is MovementMode.SPRINT
            for e in candidate.segments)
            and not {MovementMode.WALK, MovementMode.SPRINT}.issubset(
                {p.mode for p in candidate.ground_mode_profiles})):
        return False
    return all(edge.transition is not None
        and edge.transition.mode in (MovementMode.WALK, MovementMode.SPRINT)
        and ACTION_REGISTRY.for_edge(type(edge)).merges_consecutive_edges
        and not ACTION_REGISTRY.for_edge(type(edge)).edge_requires_ground_traversal_proof(edge)
        and abs(node.position[1]-height)<1e-9
        for node,edge in zip(candidate.path,candidate.segments))


class RollingGroundRefinement:
    """A single owner keeps its optional work until transfer or retirement.

    Each advance performs one short-edge proof, four braking samples, or bounded
    mode metadata work. A completed window is offered on a later movement tick;
    the successor continues at the next window.
    """
    def __init__(self, route):
        self.route = route
        self.source = route.refinement_source
        self.cursor = route.refinement_cursor
        self.next_cursor = self.cursor
        self.last_tick = None
        self.ready_tick = None
        self.ready = None
        self.retired = False
        self.reason = 'pending'
        self.units = 0
        self.world = None
        self.version = None
        self.scope = None if route.work_identity is None else route.work_identity.scope
        self.dependencies = set(self.source.dependencies)
        self._steps = None

    def retire(self, reason):
        if self.retired:
            return
        self.retired = True
        self.reason = reason
        self.ready = None
        self._steps = None
        self.world = None

    def current(self, frame, current_scope):
        if self.retired:
            return False
        if self.scope is not None and current_scope != self.scope:
            self.retire('computation_replaced')
            return False
        if self.world is not None and frame.world.geometry_revision != self.version:
            changed = frame.world.changes_since(self.version)
            if changed is None or self.dependencies.intersection(changed):
                self.retire('dependencies_changed')
                return False
        return True

    def advance(self, frame, decision, current_scope, *, physics_state=None):
        tick = frame.body.movement_tick_id
        if tick is None:
            tick = frame.body.sequence_id
        if self.last_tick == tick or not self.current(frame, current_scope):
            return 0
        self.last_tick = tick
        if self.ready is not None or decision.state.value != 'running':
            return 0
        if not frame.body.is_on_ground:
            return 0
        if self._steps is None:
            self.world = frame.world
            self.version = frame.world.geometry_revision
            self._steps = self._build(frame, physics_state)
        self.world = frame.world
        self.units += 1
        try:
            next(self._steps)
        except StopIteration:
            if self.ready is not None:
                self.ready_tick = tick
            else:
                self.retire(self.reason)
        return 1

    def can_offer(self, frame, current_scope):
        tick = frame.body.movement_tick_id
        if tick is None:
            tick = frame.body.sequence_id
        return (self.current(frame, current_scope) and self.ready is not None
                and self.ready_tick is not None and tick > self.ready_tick)

    def _points(self, a, b):
        count = max(1, math.ceil(math.dist(a, b) / .9))
        points = [a]
        for k in range(1, count + 1):
            point = tuple(x + (y-x)*k/count for x,y in zip(a,b))
            cell = math.floor(point[0]), math.floor(point[2])
            old = math.floor(points[-1][0]), math.floor(points[-1][2])
            if cell != old:
                points.append(point)
            elif k == count and len(points) > 1:
                points[-1] = point
        return points

    def _edge(self, first, position, motion, mode):
        return prove_ground_shortcut(self.world, first, position, motion, mode,
                                     dependencies=self.dependencies)

    def _build(self, basis_frame, physics_state):
        c = self.source
        mode = next((p for p in c.ground_mode_profiles if p.mode is MovementMode.WALK),None)
        motion = c.ground_profile if mode is None else mode.motion
        # Start optional work near the current body; retain the admitted suffix.
        nearest = min(range(len(c.path)),
                      key=lambda i: math.dist(c.path[i].position,basis_frame.body.position))
        self.cursor = max(self.cursor,nearest)
        while self.cursor < len(c.segments)-1:
            start = self.cursor
            end = min(len(c.segments),start+WINDOW_EDGES)
            self.cursor = end
            a = c.path[start].position
            local_end = next((i for i in range(start+2,end+1)
                              if math.dist(c.path[start].position,c.path[i].position)>6.),end+1)-1
            targets = tuple(range(local_end,start+1,-1)) + tuple(range(end,local_end,-4))
            for target in targets:
                b = c.path[target].position
                old = sum(math.dist(x.position,y.position)
                          for x,y in zip(c.path[start:target],c.path[start+1:target+1]))
                if old <= math.dist(a,b)+.05:
                    yield
                    continue
                points = self._points(a,b)
                nodes, edges = [c.path[start]], []
                valid = True
                for position in points[1:]:
                    proved = self._edge(nodes[-1],position,motion,mode)
                    if proved is None:
                        valid = False
                        yield
                        break
                    node,edge = proved
                    nodes.append(node)
                    edges.append(edge)
                    yield
                if not valid:
                    continue
                path = c.path[:start] + tuple(nodes) + c.path[target+1:]
                if len({n.node_id for n in path}) != len(path):
                    yield
                    continue
                segments = c.segments[:start] + tuple(edges) + c.segments[target:]
                candidate = replace(c,path=path,segments=segments,
                    dependencies=tuple(sorted(set(c.dependencies) | {p for e in edges for p in e.dependencies})),
                    total_cost_seconds=sum(e.cost_seconds for e in segments),
                    total_cost_ticks=sum(seconds_to_planning_ticks(e.cost_seconds) for e in segments))
                sprint = next((p for p in c.ground_mode_profiles
                               if p.mode is MovementMode.SPRINT), None)
                if sprint is not None and any(
                        e.transition.mode is MovementMode.SPRINT for e in c.segments):
                    from mc2p.motion_nav.flat_sprint import _annotate_sprint_steps, _sprint_geometry_key
                    # Geometry changes invalidate the old straight-run mode bounds.
                    # Rebuild from Walk using this calculation's fixed body basis.
                    ordinary = []
                    checked_geometry = {}
                    for index, edge in enumerate(candidate.segments):
                        # Preserved edges retain admitted geometry; new short
                        # edges passed the same query plus the wider sweep above.
                        # The work's dependency guard covers both sets of facts.
                        checked_geometry[_sprint_geometry_key(path[index], path[index+1], edge)] = edge.dependencies
                        duration = math.dist(path[index].position, path[index+1].position) / motion.maximum_speed_blocks_per_second
                        ordinary.append(replace(edge, cost_seconds=duration,
                            transition=_walk_transition(motion, duration, edge.dependencies, mode_profile=mode)))
                        if (index+1) % WINDOW_EDGES == 0:
                            yield
                    candidate = replace(candidate, segments=tuple(ordinary),
                        total_cost_seconds=sum(e.cost_seconds for e in ordinary),
                        total_cost_ticks=sum(seconds_to_planning_ticks(e.cost_seconds) for e in ordinary))
                    candidate = yield from _annotate_sprint_steps(
                        candidate, basis_frame, mode, sprint, physics_state=physics_state,
                        current_world=lambda: self.world, dependencies=self.dependencies,
                        checked_geometry=checked_geometry)
                    candidate = replace(candidate, dependencies=tuple(sorted(self.dependencies)))
                self.ready = candidate
                self.next_cursor = start+len(edges)
                self.reason = 'ready'
                return
        self.reason = 'no_further_window'
