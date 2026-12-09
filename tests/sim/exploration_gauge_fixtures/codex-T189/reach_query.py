"""T187c passage-first walking reach query on strictly observed world facts."""
from collections import Counter, deque
import math
import time

from mc2p.motion_nav.air_motion import AirMotionProfile
from mc2p.motion_nav.actions.walk import WALK_SPEC
from mc2p.motion_nav.known_map_planner import (
    KnownMapBounds, PlanningBlocker, PlanningBlockerKind, PlanningFrontierKind,
    _DIRECTIONS, _SurfaceExpander,
)
from mc2p.motion_nav.movement_transition import MovementMode
from mc2p.motion_nav.geometry import QueryStatus, sweep
from mc2p.motion_nav.world_model import Aabb, CellKnowledge
from mc2p.motion_nav.support_surfaces import surface_for_body


class _RecordingSurfaceExpander(_SurfaceExpander):
    """Keep the walking boundary complete; production planner remains untouched."""
    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        # This fixture covers flat walking only. No jumping/drop search columns.
        self.offsets = ((0, 0),) + _DIRECTIONS
        self.edge_generation_specs = (WALK_SPEC,)
        self.passage_counts = Counter()
        self.passage_samples = []
        self._column_missing_records = {}

    def outgoing(self, node_id):
        """Ask about a continuous connection before discovering its end column."""
        if node_id in self.outgoing_cache:
            return self.outgoing_cache[node_id]
        start = self.nodes.get(node_id)
        if start is None:
            self.outgoing_cache[node_id] = ()
            return ()
        x, y, z = start.position
        box = Aabb(x - .3, y, z - .3, x + .3, y + self.body_height, z + .3)
        found = []
        for dx, dz in _DIRECTIONS:
            cx, cz = node_id.column_x + dx, node_id.column_z + dz
            if not self._inside_column(cx, cz):
                continue
            result = sweep(box, (cx + .5 - x, 0., cz + .5 - z), self.world)
            self.passage_counts['sweep_' + result.status.value] += 1
            frontier_key = f'expand:{node_id!r}->{cx},{cz}'
            if len(self.passage_samples) < 24:
                self.passage_samples.append(dict(
                    start=repr(node_id), column=(cx, cz),
                    status=result.status.value, missing=result.missing_cells,
                    column_queried=result.status is QueryStatus.FEASIBLE))
            if result.status is QueryStatus.BLOCKED:
                # A known collision answers this connection even if other
                # cells in the sweep are unknown. Never query that column.
                continue
            if result.status is QueryStatus.NEEDS_INFORMATION:
                self._record_blockers(
                    result.status, result.missing_cells,
                    kind=PlanningBlockerKind.SWEEP,
                    requirement_key=f'passage-sweep:{self.body_height:.6f}',
                    frontier_kind=PlanningFrontierKind.SEARCH_EDGE,
                    frontier_key=frontier_key)
                continue
            if result.status is not QueryStatus.FEASIBLE:
                self._remember_status(result.status)
                continue
            key = (cx, cz)
            was_cached = key in self.columns
            before = len(self._planning_blockers)
            ends = self.column(cx, cz,
                frontier_kind=PlanningFrontierKind.SEARCH_EDGE,
                frontier_key=frontier_key)
            self.passage_counts['column_queries'] += 1
            if not was_cached:
                self._column_missing_records[key] = tuple(
                    self._planning_blockers[before:])
            elif self.column_status.get(key) is QueryStatus.NEEDS_INFORMATION:
                # column() caches facts; attach the same existing-rule missing
                # cells to every reached origin that can use this connection.
                for blocker in self._column_missing_records.get(key, ()):
                    self._record_blockers(QueryStatus.NEEDS_INFORMATION,
                        (blocker.position,), kind=blocker.kind,
                        requirement_key=blocker.requirement_key,
                        frontier_kind=PlanningFrontierKind.SEARCH_EDGE,
                        frontier_key=frontier_key)
            if self.column_status.get(key) is QueryStatus.NEEDS_INFORMATION:
                self.passage_counts['column_needs_information'] += 1
            if not ends:
                self.passage_counts['column_without_node'] += 1
            for end in ends:
                if end.node_id == node_id:
                    continue
                before_edge = len(self._planning_blockers)
                edges = self._build_edges(start, end)
                self.passage_counts['feasible_edges'] += len(edges)
                if len(self._planning_blockers) > before_edge:
                    self.passage_counts['edge_needs_information'] += 1
                found.extend(edges)
        value = tuple(sorted(found, key=lambda edge: edge.end))
        self.outgoing_cache[node_id] = value
        return value

    def _record_blockers(self, status, dependencies, **kwargs):
        # Same unknown/volume filtering and blocker identity as the production
        # method, with no 128-record limit for this experimental reach query.
        if status is not QueryStatus.NEEDS_INFORMATION:
            return
        for position in dependencies:
            if not self._inside_snapshot_volume(position):
                continue
            if self.world.cell(position).knowledge is not CellKnowledge.UNKNOWN:
                continue
            blocker = PlanningBlocker(
                position, kwargs['kind'], kwargs['requirement_key'],
                kwargs['frontier_kind'], kwargs['frontier_key'],
            )
            if blocker.blocker_key in self._planning_blocker_keys:
                continue
            self._planning_blocker_keys.add(blocker.blocker_key)
            self._planning_blockers.append(blocker)


def _frontier_owners(node_ids):
    # Column discovery writes expand:<start>->x,z (known_map_planner.py:1538).
    # Walking sweep writes edge:<start>-><end> (actions/walk.py:569,591).
    # start:/goal:/column:/bare node keys are intentionally not walking edges.
    return {f'{prefix}:{node_id!r}': node_id
            for node_id in node_ids for prefix in ('expand', 'edge')}


def _group_frontier(blockers, node_ids):
    owners = _frontier_owners(node_ids)
    frontier = {}
    assigned = Counter()
    unassigned = []
    for blocker in blockers:
        head = blocker.frontier_key.split('->', 1)[0]
        owner = owners.get(head)
        if owner is not None:
            frontier.setdefault(owner, set()).add(blocker.position)
            assigned[head.split(':', 1)[0]] += 1
        else:
            unassigned.append(blocker)
    return ({node: tuple(sorted(cells)) for node, cells in frontier.items()},
            dict(assigned), tuple(unassigned))


def _blocker_row(blocker):
    return dict(position=blocker.position, kind=blocker.kind.value,
                requirement_key=blocker.requirement_key,
                frontier_key=blocker.frontier_key)


def query(ctx):
    """Run inline BFS; caller retains world-version caching and delivery delay."""
    started = time.perf_counter()
    session = ctx.session
    frame = session._frame
    if frame is None:
        raise RuntimeError('T187 reach query requires an observed session frame')
    world, body = frame.world, frame.body
    start, start_missing = surface_for_body(world, body)
    version = world.geometry_revision
    if start is None:
        return dict(nodes={}, distances={}, frontier={}, version=version,
                    milliseconds=(time.perf_counter() - started) * 1000,
                    blocker_count=0, truncated=False, blockers=(), dropped_count=0,
                    dropped_attempts=0, dropped_blockers=(),
                    assigned_blocker_counts={}, unassigned_count=0,
                    unassigned_blockers=(), walk_only=True,
                    offsets=((0, 0),) + _DIRECTIONS,
                    start=None, start_missing=start_missing)
    profiles = session.profiles
    extra_top = max((
        math.ceil(max((point[1] for point in profile.reference_positions),
                      default=0.0))
        for profile in profiles.action_profiles.all_profiles()
        if type(profile) is AirMotionProfile
    ), default=0)
    bounds = KnownMapBounds(start.column_x - 32, start.column_x + 32,
                            start.vertical_band, start.vertical_band,
                            start.column_z - 32, start.column_z + 32,
                            True, max(0, extra_top))
    mode = (None if profiles.ground_modes is None
            else profiles.ground_modes.require(MovementMode.WALK))
    expander = _RecordingSurfaceExpander(
        world, bounds, profiles.ground, profiles.action_profiles,
        ground_mode_profile=mode, damage_budget=session._task_damage_budget)
    first = expander.node(start)
    nodes = {} if first is None else {start: first}
    distances = {} if first is None else {start: 0.0}
    queue = deque(nodes)
    while queue:
        current = queue.popleft()
        for edge in expander.outgoing(current):
            successor = edge.end
            if successor in nodes:
                continue
            node = expander.nodes[successor]
            nodes[successor] = node
            a, b = nodes[current].position, node.position
            distances[successor] = distances[current] + math.hypot(
                b[0] - a[0], b[2] - a[2])
            queue.append(successor)
    frontier, assigned, unassigned = _group_frontier(
        expander._planning_blockers, nodes)
    return dict(
        nodes=nodes, distances=distances, frontier=frontier,
        version=version,
        milliseconds=(time.perf_counter() - started) * 1000,
        blocker_count=len(expander._planning_blockers),
        truncated=expander._planning_blockers_truncated,
        dropped_count=0, dropped_attempts=0, dropped_blockers=(),
        blockers=tuple(_blocker_row(b) for b in expander._planning_blockers),
        assigned_blocker_counts=assigned, unassigned_count=len(unassigned),
        unassigned_blockers=tuple(_blocker_row(b) for b in unassigned),
        walk_only=expander.edge_generation_specs == (WALK_SPEC,),
        passage_first=True, passage_counts=dict(expander.passage_counts),
        passage_samples=expander.passage_samples,
        offsets=expander.offsets,
        start=start, start_missing=start_missing)
