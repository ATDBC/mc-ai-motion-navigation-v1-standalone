"""Worker route certificates and client transport for D161 exploration search."""
from __future__ import annotations

from dataclasses import dataclass, replace
from collections import Counter, deque as _deque
from collections.abc import Mapping
from functools import partial
import heapq
import math
import multiprocessing as _mp
import pickle as _pickle
import time
import traceback as _traceback
from types import MappingProxyType

from mc2p.contracts.common import ContractViolation
from mc2p.motion_nav import known_map_planner as planner
from mc2p.motion_nav.actions.registry import ACTION_REGISTRY
from mc2p.motion_nav.air_motion import AirMotionProfile
from mc2p.motion_nav.block_motion_traits import (
    ORDINARY_GROUND_MODEL_ID, default_block_motion_catalog,
)
from mc2p.motion_nav.connection_cache import PlannerConnectionCache
from mc2p.motion_nav.exploration_route import RouteProjection, StrictAdviceLeg
from mc2p.motion_nav.fixed_route import FixedRouteConfig
from mc2p.motion_nav.geometry import QueryStatus, query_support
from mc2p.motion_nav.ground_navigation import merge_collinear_ground_runs, prove_ground_polyline
from mc2p.motion_nav.movement_transition import GoalState, GoalSupport, MovementMode, ResourceState
from mc2p.motion_nav.motion_risk import (
    MOVEMENT_DAMAGE_BUDGET_RESOURCE, conservative_plain_fall_damage_points,
)
from mc2p.motion_nav.physics_adapter import PhysicsWorldView, build_physics_state
from mc2p.motion_nav.physics_types import JAVA_1_21_RULESET
from mc2p.motion_nav.route_straightening import (
    _resample, _shortcut_dependencies, straighten_candidate,
)
from mc2p.motion_nav.runtime_adapter import NavigationFrame
from mc2p.motion_nav.standing_regions import LineDecision, StandingRegions
from mc2p.motion_nav.support_surfaces import (
    SurfaceNodeId, query_support_surfaces,
    surface_for_body, query_standable_connection, query_surface_by_id, surface_overlaps_region,
)
from mc2p.motion_nav.terrain_change_planner import (
    MiningMacroEdge, PlacementMacroEdge, TerrainChangePolicy,
    generate_mining_transitions, generate_speculative_mining_neighbors,
    generate_placement_transitions, generate_speculative_placement_neighbors,
    mining_overhead_ticks, normalize_terrain_change_policy, placement_overhead_ticks,
)
from mc2p.motion_nav.thin_snow import matches_nominal_snow_floor, thin_snow_foundation
from mc2p.motion_nav.world_model import (
    Aabb, BlockGeometry, CellFact, CellKnowledge, UNKNOWN_CELL, WorldView,
    COLLISION_OWNER_BELOW_REACH_CELLS, WorldSessionId,
)


FaceId = tuple[int, int, int, int]
Position = tuple[float, float, float]
BlockPosition = tuple[int, int, int]
StrictLegKey = tuple[str, str, FaceId, FaceId]
ExclusionKey = (
    FaceId
    | tuple[StrictLegKey, tuple[BlockPosition, ...]]
    | tuple[str, str, BlockPosition]
    | tuple[str, FaceId, BlockPosition, str]
)


def fact_value(fact):
    """Knowledge and exact geometry; observation freshness is not geometry."""
    block = fact.block
    geometry = None if block is None else (
        block.material_key, block.collision_kind,
        tuple(box.as_tuple() for box in block.boxes), block.fluid,
    )
    return fact.knowledge.value, geometry


def decode_fact(value, stamp):
    knowledge, geometry = value
    if knowledge == CellKnowledge.UNKNOWN.value:
        return UNKNOWN_CELL
    block = None if geometry is None else BlockGeometry(
        geometry[0], geometry[1], tuple(Aabb(*box) for box in geometry[2]), geometry[3],
    )
    return CellFact(CellKnowledge(knowledge), stamp, block)


def face_id(value):
    return value.column_x, value.column_z, value.vertical_band, value.surface_index


@dataclass(frozen=True, slots=True)
class SearchIdentity:
    world_session: str
    goal: tuple
    intent: tuple = ()
    excluded: tuple[ExclusionKey, ...] = ()
    enabled_actions: tuple[str, ...] = ("walk",)

    def __post_init__(self):
        if (type(self.world_session) is not str or not self.world_session
                or type(self.goal) is not tuple or type(self.intent) is not tuple):
            raise ContractViolation("exploration identity requires a session and primitive goal/intent tuples")
        ordered = sorted(set(self.excluded), key=lambda key: (len(key), isinstance(key[0], str), key))
        object.__setattr__(self, "excluded", tuple(ordered))
        object.__setattr__(self, "enabled_actions", tuple(sorted(set(self.enabled_actions))))


@dataclass(frozen=True, slots=True)
class SearchPoint:
    position: Position
    surface_id: FaceId

    def __post_init__(self):
        if (type(self.position) is not tuple or len(self.position) != 3
                or any(not isinstance(v, (int, float)) or not math.isfinite(v) for v in self.position)
                or type(self.surface_id) is not tuple or len(self.surface_id) != 4
                or any(type(v) is not int for v in self.surface_id)):
            raise ContractViolation("exploration points require finite positions and surface identities")


@dataclass(frozen=True, slots=True)
class SearchDependency:
    position: BlockPosition
    value: tuple


@dataclass(frozen=True, slots=True)
class SearchFace:
    point: SearchPoint
    dependencies: tuple[SearchDependency, ...]
    synthetic_positions: tuple[BlockPosition, ...] = ()

    @property
    def position(self):
        return self.point.position

    @property
    def surface_id(self):
        return self.point.surface_id


@dataclass(frozen=True, slots=True)
class SearchLeg:
    start: SearchPoint
    end: SearchPoint
    geometry: tuple[SearchPoint, ...]
    real_dependencies: tuple[SearchDependency, ...] = ()
    synthetic_dependencies: tuple[SearchDependency, ...] = ()
    faces: tuple[SearchFace, ...] = ()
    action: tuple[str, str] | None = None

    def __post_init__(self):
        if not self.geometry or self.geometry[0] != self.start or self.geometry[-1] != self.end:
            raise ContractViolation("exploration leg geometry must retain both surface endpoints")

    @property
    def action_identity(self) -> StrictLegKey | None:
        return (None if self.action is None else
                (*self.action, self.start.surface_id, self.end.surface_id))


@dataclass(frozen=True, slots=True)
class ProofGroup:
    first_leg: int
    end_leg: int

    def __post_init__(self):
        if not 0 <= self.first_leg < self.end_leg:
            raise ContractViolation("exploration proof group must cover a nonempty leg interval")


@dataclass(frozen=True, slots=True)
class ExplorationSearchTask:
    identity: SearchIdentity
    sequence: int
    version: int
    body: object
    goal_position: Position
    request_template: object
    ground_profile: object
    action_profiles: object
    ground_mode_profile: object = None
    goal_state: object = None
    submitted_ns: int = 0
    vertical_margin: int = 4
    scope_bounds: planner.KnownMapBounds | None = None
    scope_expansions: int = 0
    spent_expansions: int = 0
    terrain_change_policy: TerrainChangePolicy | None = None
    remaining_placement_budget: int = 0
    remaining_mining_budget: int = 0
    hotbar_mining_tools: tuple[str, ...] = ()
    recently_placed: tuple[BlockPosition, ...] = ()


@dataclass(frozen=True, slots=True)
class _SearchResult(planner._SearchResult):
    planned_mining: tuple | None = None


@dataclass(frozen=True, slots=True)
class SearchResult:
    identity: SearchIdentity
    sequence: int
    version: int
    status: str
    reasons: tuple[str, ...] = ()
    route: tuple[SearchPoint, ...] = ()
    legs: tuple[SearchLeg, ...] = ()
    groups: tuple[ProofGroup, ...] = ()
    origin_real_dependencies: tuple[SearchDependency, ...] = ()
    origin_synthetic_dependencies: tuple[SearchDependency, ...] = ()
    prefix_boundary: int = 0
    prefix_points: tuple[SearchPoint, ...] = ()
    start_missing: tuple[BlockPosition, ...] = ()
    missing: tuple[BlockPosition, ...] = ()
    questions: tuple[tuple[BlockPosition, FaceId], ...] = ()
    all_known: bool = False
    bounds: tuple = ()
    request_id: str = ""
    submitted_ns: int = 0
    worker_started_ns: int = 0
    worker_finished_ns: int = 0
    received_ns: int = 0
    metrics: tuple = ()
    prefix_faces: tuple[SearchFace, ...] = ()
    question_action: StrictLegKey | None = None
    planned_placement: tuple | None = None
    planned_mining: tuple | None = None

    def to_wire(self):
        return encode_search_result(self)

    @classmethod
    def from_wire(cls, value):
        return decode_search_result(value)


def encode_search_result(result):
    """Return only primitive values, sharing repeated facts and geometries."""
    geometries, geometry_ids, values, value_ids = [], {}, [], {}
    def intern(value):
        knowledge, geometry = value
        gid = -1
        if geometry is not None:
            gid = geometry_ids.get(geometry)
            if gid is None:
                gid = len(geometries)
                geometry_ids[geometry] = gid
                geometries.append(geometry)
        key = knowledge, gid
        index = value_ids.get(key)
        if index is None:
            index = len(values)
            value_ids[key] = index
            values.append(key)
        return index
    def deps(dependencies):
        return tuple((d.position, intern(d.value)) for d in dependencies)
    def point(p):
        return p.position, p.surface_id
    def face(item):
        synthetic = set(item.synthetic_positions)
        return point(item.point), tuple((d.position, intern(d.value), d.position in synthetic)
                                       for d in item.dependencies)
    identity = result.identity
    value = dict(identity=(identity.world_session, identity.goal, identity.intent,
                            identity.excluded, identity.enabled_actions),
        sequence=result.sequence, version=result.version, status=result.status,
        reasons=result.reasons, route=tuple(point(p) for p in result.route),
        legs=tuple((point(l.start), point(l.end), tuple(point(p) for p in l.geometry),
                    deps(l.real_dependencies), deps(l.synthetic_dependencies),
                    tuple(face(f) for f in l.faces), l.action) for l in result.legs),
        groups=tuple((g.first_leg, g.end_leg) for g in result.groups),
        origin_real_dependencies=deps(result.origin_real_dependencies),
        origin_synthetic_dependencies=deps(result.origin_synthetic_dependencies),
        prefix_boundary=result.prefix_boundary,
        prefix_points=tuple(point(p) for p in result.prefix_points),
        prefix_faces=tuple(face(f) for f in result.prefix_faces),
        start_missing=result.start_missing, missing=result.missing,
        questions=result.questions, all_known=result.all_known, bounds=result.bounds,
        request_id=result.request_id, submitted_ns=result.submitted_ns,
        worker_started_ns=result.worker_started_ns, worker_finished_ns=result.worker_finished_ns,
        received_ns=result.received_ns, metrics=result.metrics, question_action=result.question_action,
        planned_placement=result.planned_placement, planned_mining=result.planned_mining)
    value.update(fact_values=tuple(values), geometries=tuple(geometries))
    return value


def decode_search_result(value):
    geometries = value["geometries"]
    facts = tuple((knowledge, None if index < 0 else geometries[index])
                  for knowledge, index in value["fact_values"])
    def deps(rows):
        return tuple(SearchDependency(p, facts[index]) for p, index in rows)
    def point(row):
        return SearchPoint(*row)
    def face(row):
        point_value, records = row
        return SearchFace(point(point_value),
            tuple(SearchDependency(p, facts[index]) for p, index, _ in records),
            tuple(p for p, _, synthetic in records if synthetic))
    fields = {key: value[key] for key in (
        "sequence", "version", "status", "reasons", "prefix_boundary", "start_missing",
        "missing", "questions", "all_known", "bounds", "request_id", "submitted_ns",
        "worker_started_ns", "worker_finished_ns", "received_ns", "metrics", "question_action")}
    fields["planned_placement"] = value.get("planned_placement")
    fields["planned_mining"] = value.get("planned_mining")
    return SearchResult(SearchIdentity(*value["identity"]), **fields,
        route=tuple(point(p) for p in value["route"]),
        legs=tuple(SearchLeg(point(a), point(b), tuple(point(p) for p in geometry),
                             deps(real), deps(synthetic), tuple(face(f) for f in faces), action)
                   for a, b, geometry, real, synthetic, faces, action in value["legs"]),
        groups=tuple(ProofGroup(*group) for group in value["groups"]),
        origin_real_dependencies=deps(value["origin_real_dependencies"]),
        origin_synthetic_dependencies=deps(value["origin_synthetic_dependencies"]),
        prefix_points=tuple(point(p) for p in value["prefix_points"]),
        prefix_faces=tuple(face(f) for f in value["prefix_faces"]))


_SCOPE_MARGIN = 16
_HYPOTHETICAL_SUPPORT = BlockGeometry.full_cube('minecraft:stone')
_HYPOTHETICAL_SUPPORT_VALUE = ('block', (_HYPOTHETICAL_SUPPORT.material_key, 'full_cube', (), False))
_THIN_SNOW_FLOOR_VALUE = ('thin_snow_foundation', None)
_SURFACE_OPTIONS = planner.SurfacePlannerOptions(tight_lower_bound=True, first_layer_pricing=True)
_VERTICAL_SCOPE_STEP = 4


def planning_bounds(task):
    """The submitted scope or the initial body-to-destination box."""
    if task.scope_bounds is not None:
        return task.scope_bounds
    body, goal = task.body.position, task.goal_position
    points = (body, goal)
    xs, _, zs = zip(*(tuple(map(math.floor, point)) for point in points))
    vertical_margin = max(0, task.vertical_margin)
    top = max((math.ceil(max(0., *(p[1] for p in profile.reference_positions)))
               for profile in task.action_profiles.all_profiles()
               if type(profile) is AirMotionProfile), default=0)
    return planner.KnownMapBounds(
        min(xs) - _SCOPE_MARGIN, max(xs) + _SCOPE_MARGIN,
        min(320, max(-64, math.floor(min(body[1], goal[1])) - vertical_margin)),
        max(-64, min(320, math.ceil(max(body[1], goal[1])) + vertical_margin)),
        min(zs) - _SCOPE_MARGIN, max(zs) + _SCOPE_MARGIN, True, top,
    )


def _scope_key(task):
    return task.identity.world_session, task.identity.goal, task.goal_position


def _scope_for_task(task, previous):
    base = planning_bounds(task)
    if previous is None or _scope_key(task) != _scope_key(previous):
        return replace(task, scope_bounds=base)
    old = planning_bounds(previous)
    points = (task.body.position, task.goal_position)
    if any(not (old.min_x <= math.floor(p[0]) <= old.max_x
                and old.min_z <= math.floor(p[2]) <= old.max_z) for p in points):
        base = replace(base, min_x=min(base.min_x, old.min_x), max_x=max(base.max_x, old.max_x),
                       min_z=min(base.min_z, old.min_z), max_z=max(base.max_z, old.max_z))
    else:
        base = replace(base, min_x=old.min_x, max_x=old.max_x, min_z=old.min_z, max_z=old.max_z)
    margin = min(2, max(1, task.vertical_margin // 2)) if task.vertical_margin > 0 else 0
    low, high = min(p[1] for p in points), max(p[1] for p in points)
    min_feet_y, max_feet_y = old.min_feet_y, old.max_feet_y
    if low < min_feet_y + margin:
        min_feet_y = max(-64, min(base.min_feet_y, min_feet_y))
    if high > max_feet_y - margin:
        max_feet_y = min(320, max(base.max_feet_y, max_feet_y))
    base = replace(base, min_feet_y=min_feet_y, max_feet_y=max_feet_y,
                   extra_top_clearance_cells=max(base.extra_top_clearance_cells,
                                                 old.extra_top_clearance_cells))
    return replace(task, scope_bounds=base, scope_expansions=previous.scope_expansions,
                   spent_expansions=previous.spent_expansions)


def _grow_scope(bounds, axes=('xz',)):
    horizontal = _SCOPE_MARGIN if 'xz' in axes else 0
    return replace(bounds, min_x=bounds.min_x - horizontal, max_x=bounds.max_x + horizontal,
                   min_z=bounds.min_z - horizontal, max_z=bounds.max_z + horizontal,
                   min_feet_y=max(-64, bounds.min_feet_y - _VERTICAL_SCOPE_STEP) if 'down' in axes else bounds.min_feet_y,
                   max_feet_y=min(320, bounds.max_feet_y + _VERTICAL_SCOPE_STEP) if 'up' in axes else bounds.max_feet_y)


def _fact_scope(bounds):
    return (bounds.min_x, bounds.max_x,
            bounds.min_feet_y - 1 - COLLISION_OWNER_BELOW_REACH_CELLS,
            bounds.max_feet_y + 1 + bounds.extra_top_clearance_cells,
            bounds.min_z, bounds.max_z)


def _scope_difference(new, previous):
    """Disjoint inclusive prisms covering new minus previous, at most six."""
    if previous is None:
        return (new,)
    intersection = tuple(value for axis in (0, 2, 4)
                         for value in (max(new[axis], previous[axis]),
                                       min(new[axis + 1], previous[axis + 1])))
    if any(intersection[axis] > intersection[axis + 1] for axis in (0, 2, 4)):
        return (new,)
    remaining = list(new)
    parts = []
    for axis in (0, 2, 4):
        if remaining[axis] < intersection[axis]:
            part = list(remaining)
            part[axis + 1] = intersection[axis] - 1
            parts.append(tuple(part))
            remaining[axis] = intersection[axis]
        if remaining[axis + 1] > intersection[axis + 1]:
            part = list(remaining)
            part[axis] = intersection[axis + 1] + 1
            parts.append(tuple(part))
            remaining[axis + 1] = intersection[axis + 1]
    return tuple(parts)


def _bounds_value(bounds):
    return tuple(getattr(bounds, name) for name in bounds.__dataclass_fields__)


def _prove_polyline(world, body, points, *, standing_query=None):
    # The worker's ray samples delimit the proved prefix and its speculative tail.
    # Start the first leg at the observed body, just as with a submitted segment.
    anchored = (body.position, *(p for p in points[1:] if math.dist(body.position, p) > 1.e-8))
    return prove_ground_polyline(world, anchored, standing_query=standing_query)


def _surface_at(world, position):
    # Surface indices are assigned within an integer height band. Query the
    # whole band so an exact-height lookup cannot renumber another surface.
    band = math.floor(position[1] + 1.e-8)
    found = query_support_surfaces(world, math.floor(position[0]), math.floor(position[2]),
        float(band), band + 1. - 1.e-7, allow_partial_surfaces=True, allow_thin_snow=True)
    candidates = tuple(s for s in found.surfaces
        if abs(s.position[1] - position[1]) <= 1.e-7
        and s.region.min_x - 1.e-8 <= position[0] <= s.region.max_x + 1.e-8
        and s.region.min_z - 1.e-8 <= position[2] <= s.region.max_z + 1.e-8)
    return min(candidates, key=lambda s: (math.dist(s.position, position), s.node_id), default=None), found


def _straight_corridor(world, start, goal):
    """Check the full observed strip before attempting a direct prefix."""
    dx, dz = goal[0] - start[0], goal[2] - start[2]
    y = start[1]
    crossings = {0., 1.}
    for origin, delta in ((start[0], dx), (start[2], dz)):
        if not delta:
            continue
        for offset in (-.3, 0., .3):
            first = origin + offset
            lo, hi = sorted((first, first + delta))
            for boundary in range(math.floor(lo) + 1, math.ceil(hi)):
                crossings.add((boundary - first) / delta)
    ordered = sorted(crossings)
    clearance = set()
    support = set()
    samples = (0., *((a + b) / 2 for a, b in zip(ordered, ordered[1:])), 1.)
    for t in samples:
        x, z = start[0] + dx*t, start[2] + dz*t
        support.add((math.floor(x), math.ceil(y - 1.e-8) - 1, math.floor(z)))
        for cx in range(math.floor(x-.3+1.e-9),math.floor(x+.3-1.e-9)+1):
            for cz in range(math.floor(z-.3+1.e-9),math.floor(z+.3-1.e-9)+1):
                clearance.add((cx,cz))
    for p in support:
        if world.cell(p).knowledge is CellKnowledge.AIR:
            return None
    for x,z in clearance:
        for level in range(math.floor(y),math.ceil(y+1.8-1.e-9)):
            block=world.cell((x,level,z)).block
            if block is not None and (block.fluid or block.collision_kind in ('full_cube','unsupported')
                    or any(level+b.max_y>y+1.e-8 and level+b.min_y<y+1.8-1.e-8 for b in block.boxes)):
                return None
    return support,clearance


class _ActionFacts(Mapping):
    """One completion of the facts read by a single registered action."""

    def __init__(self, real, stamp, supports):
        self.real = real
        self.air = CellFact(CellKnowledge.AIR, stamp)
        self.supports = supports
        self.read = {}

    def get(self, position, default=None):
        if position not in self.read:
            fact = self.real.cell(position)
            if fact.knowledge is CellKnowledge.UNKNOWN and thin_snow_foundation(self.real, position) is None:
                block = self.supports.get(position)
                fact = self.air if block is None else CellFact(CellKnowledge.BLOCK, self.air.stamp, block)
            self.read[position] = fact
        fact = self.read[position]
        return default if fact.knowledge is CellKnowledge.UNKNOWN else fact

    def __getitem__(self, position):
        fact = self.get(position)
        if fact is None:
            raise KeyError(position)
        return fact

    def __iter__(self):
        return iter(self.read)

    def __len__(self):
        return len(self.read)


def _prove_boundary(expander, state, resources, walk_ticks, *, destination, kind,
                    excluded, stamp, minimum, capacity):
    start = expander.nodes[state.node_id]
    sx, sz = start.node_id.column_x, start.node_id.column_z
    y = start.position[1]
    if face_id(start.node_id) in excluded:
        return None
    real = expander.world
    context = expander.edge_context
    spec = next(spec for spec in expander.edge_generation_specs if spec.kind_name == kind)
    x, height, z = destination
    owner = (x, math.ceil(height - 1.e-8) - 1, z)
    best = None
    fraction = height - owner[1]
    geometry = (_HYPOTHETICAL_SUPPORT if abs(fraction - 1.) < 1.e-8 else
                BlockGeometry('minecraft:smooth_stone_slab', 'boxes', (Aabb(0., 0., 0., 1., .5, 1.),))
                if abs(fraction - .5) < 1.e-8 else None)
    supports = {} if geometry is None else {owner: geometry}
    dx, dz = x - sx, z - sz
    distance = abs(dx) + abs(dz)
    if kind == 'long_jump':
        tail = (x + dx // distance, z + dz // distance)
        if not expander._inside_column(*tail):
            expander.clipped_axes.add('xz')
            return None
        if geometry is not None:
            supports[(tail[0], owner[1], tail[1])] = geometry
    facts = _ActionFacts(real, stamp, supports)
    overlay = WorldView(real.session, real.geometry_revision, real.evidence_revision, None, facts)
    def column(cx, cz):
        if (cx, cz) == (sx, sz) and (cx, cz) != (x, z):
            return (start,)
        low = height if (cx, cz) == (x, z) else y - .6
        high = max(height, y) if kind == 'controlled_drop' else (height if (cx, cz) == (x, z) else y + .6)
        result = query_support_surfaces(overlay, cx, cz, low, high,
            body_height=expander.body_height, allow_partial_surfaces=True, allow_thin_snow=True)
        return tuple(planner.SurfaceNode(surface) for surface in result.surfaces)
    ends = column(x, z)
    for end in ends:
        if abs(end.position[1] - height) > 1.e-7:
            continue
        if not expander.ground_profile.allows_support_materials(end.surface.materials):
            continue
        if kind not in ('walk', 'step') and (start.surface.thin_snow_foundations or end.surface.thin_snow_foundations):
            continue
        local = replace(context, world=overlay, column=column, column_status={},
            surface_walk_query=planner._surface_walk_query,
            remember_status=lambda status: None, record_blockers=lambda *args, **kwargs: None)
        for edge in spec.build_edges(local, start, end):
            transition = edge.transition
            if (transition is not None and not resources.at_least(transition.minimum_entry_resources)
                    or resources.apply(edge.resource_change, minimum, capacity) is None):
                continue
            cells = set(edge.dependencies) | set(end.dependencies)
            questions = tuple(sorted(p for p in cells if real.cell(p).knowledge is CellKnowledge.UNKNOWN
                and thin_snow_foundation(real, p) is None))
            key = (kind, spec.edge_identity_profile_id(edge), face_id(start.node_id), face_id(end.node_id))
            if not questions or (key, questions) in excluded or (key, ()) in excluded:
                continue
            ticks = planner._surface_edge_planning_ticks(edge, walk_ticks)
            value = planner._ExplorationBoundary(key, end.position, questions, ticks,
                tuple((p, fact_value(overlay.cell(p))) for p in questions))
            if best is None or value.step_ticks < best.step_ticks - 1.e-9:
                best = value
    return best


_OFF_GOAL_EXPLORATION_COST = 2.0


class _OptimisticTerrain:
    """Column geometry used for directional search after a real route ends."""

    def __init__(self, expander, goal_y, walking, has_entry, target_xz=None, unknown_detour_factor=1.0):
        self.expander = expander
        self.world = expander.world
        self.goal_y = goal_y
        self.walking = walking
        self.height = expander.body_height
        self.has_entry = has_entry
        self._target_xz = target_xz
        self._unknown_detour_factor = unknown_detour_factor
        self.blockers = {}
        self.cells = {}
        self.sites = {}
        self.known_sites = {}
        self.tops = {}
        self.moves = []
        for offset, specs in expander._action_specs_by_offset.items():
            dx, dz = offset
            length = abs(dx) + abs(dz)
            for spec in specs:
                kind = spec.kind_name
                if not length or kind not in ('walk','step','jump_up','controlled_drop','jump_gap','long_jump'):
                    continue
                profiles = spec.edge_profile(expander.edge_context)
                matching = [p for p in profiles if kind not in ('jump_gap','long_jump')
                            or p.horizontal_cells == length]
                if matching:
                    price = walking if kind == 'walk' else max(walking * length, min(
                        planner.seconds_to_planning_ticks(p.cost_seconds) for p in matching))
                    self.moves.append((spec.edge_generation_order, dx, dz, kind, price))
        self.moves.sort()
        move_kinds = {move[3] for move in self.moves}
        self.has_jump_up = 'jump_up' in move_kinds
        self.has_drop = 'controlled_drop' in move_kinds

    def cell(self, p):
        fact = self.cells.get(p)
        if fact is None:
            self.cells[p] = fact = self.world.cell(p)
        return fact

    def known_tops(self, x, z, y):
        key = x, z, math.floor(y)
        result = self.tops.get(key)
        if result is None:
            result = set()
            for level in range(key[2]-2, key[2]+2):
                block = self.cell((x,level,z)).block
                if block is not None:
                    if block.collision_kind == 'full_cube':
                        result.add(float(level+1))
                    elif block.collision_kind == 'boxes':
                        result.update(level+b.max_y for b in block.boxes)
            self.tops[key] = result
        return result

    def clear(self, x, z, lo, hi, assumptions=None):
        for level in range(math.floor(lo), math.ceil(hi-1.e-9)):
            p = x,level,z
            fact = self.cell(p)
            block = fact.block
            if block is not None and (block.fluid or block.collision_kind in ('full_cube','unsupported')
                    or any(level+b.max_y > lo+1.e-8 and level+b.min_y < hi-1.e-8
                           for b in block.boxes)):
                self.blockers[p] = fact
                return False
            if assumptions is not None and fact.knowledge is CellKnowledge.UNKNOWN:
                assumptions.setdefault(p, ('air', None))
        return True

    def site(self, target, assumptions=None):
        if assumptions is None and target in self.sites:
            return self.sites[target]
        x,y,z = target
        p = x,math.ceil(y-1.e-8)-1,z
        fact = self.cell(p)
        if fact.knowledge is CellKnowledge.AIR:
            self.blockers[p] = fact
            result = False
        else:
            block = fact.block
            result = (block is None or (not block.fluid and
                (block.collision_kind == 'full_cube' and abs(y-p[1]-1.) < 1.e-7
                 or block.collision_kind == 'boxes' and any(
                    abs(p[1]+b.max_y-y) < 1.e-7 for b in block.boxes))))
            if not result:
                self.blockers[p] = fact
            if result:
                result = self.clear(x,z,y,y+self.height,assumptions)
                if assumptions is not None and fact.knowledge is CellKnowledge.UNKNOWN:
                    assumptions[p] = _HYPOTHETICAL_SUPPORT_VALUE
        if assumptions is None:
            self.sites[target] = result
        return result

    def known_site(self, target):
        result = self.known_sites.get(target)
        if result is None:
            x, y, z = target
            result = (self.cell((x, math.ceil(y - 1.e-8) - 1, z)).knowledge is CellKnowledge.BLOCK
                      and all(self.cell((x, level, z)).knowledge is not CellKnowledge.UNKNOWN
                              for level in range(math.floor(y), math.ceil(y + self.height - 1.e-9))))
            self.known_sites[target] = result
        return result

    def compatible(self, source, end, kind, assumptions=None):
        x,y,z = source
        nx,ny,nz = end
        if not self.site(end, assumptions):
            return False
        if ny > y and not self.clear(x,z,y+self.height,ny+self.height,assumptions):
            return False
        if kind == 'controlled_drop' and not self.clear(nx,nz,ny,y+self.height,assumptions):
            return False
        if kind in ('jump_gap','long_jump'):
            dx,dz = nx-x,nz-z
            distance=abs(dx)+abs(dz)
            sx,sz=dx//distance,dz//distance
            # Walk has the same directional lower bound on a normal floor.
            # Explore longer actions only across a visible discontinuity.
            middle=x+sx,y,z+sz
            if self.site(middle):
                return False
            for i in range(1,distance):
                if not self.clear(x+i*sx,z+i*sz,y,y+self.height+1.,assumptions):
                    return False
            if kind=='long_jump' and not self.site((nx+sx,ny,nz+sz),assumptions):
                return False
        return True

    def exploration_surcharge(self, source, end, kind):
        x, y, z = source
        nx, ny, nz = end
        remaining = abs(ny - self.goal_y)
        if (kind == 'controlled_drop' or remaining <= 1.e-7
                or remaining < abs(y - self.goal_y) - 1.e-7):
            return 0.
        if ny > self.goal_y:
            owner = (nx, math.ceil(ny - 1.e-8) - 1, nz)
            uncertain = self.cell(owner).knowledge is CellKnowledge.UNKNOWN
        else:
            uncertain = any(self.cell((nx, level, nz)).knowledge is CellKnowledge.UNKNOWN
                            for level in range(math.floor(ny), math.ceil(ny + self.height - 1.e-9)))
        return (_OFF_GOAL_EXPLORATION_COST * self.walking * (abs(nx - x) + abs(nz - z))
                if uncertain else 0.)

    def unknown_detour_surcharge(self, source, end, kind) -> float:
        if self._unknown_detour_factor <= 1.0 or self._target_xz is None:
            return 0.0
        nx, ny, nz = end
        support = (nx, math.ceil(ny - 1.e-8) - 1, nz)
        if (self.cell(support).knowledge is not CellKnowledge.UNKNOWN
                and all(self.cell((nx, level, nz)).knowledge is not CellKnowledge.UNKNOWN
                        for level in range(math.floor(ny), math.ceil(ny + self.height - 1.e-9)))):
            return 0.0
        x, _, z = source
        tx, tz = self._target_xz
        if abs(nx - tx) + abs(nz - tz) < abs(x - tx) + abs(z - tz):
            return 0.0
        return (self._unknown_detour_factor - 1.0) * self.walking * (abs(nx - x) + abs(nz - z))

    def optimistic_surcharge(self, source, end, kind) -> float:
        surcharge = self.exploration_surcharge(source, end, kind)
        if self._unknown_detour_factor > 1.0:
            surcharge += self.unknown_detour_surcharge(source, end, kind)
        return surcharge

    def _speculative_substep(self, y, finish, reverse):
        diff = finish - y
        if abs(diff) <= 1.e-7:
            return None
        can_integer = (
            (self.has_drop if reverse else self.has_jump_up)
            if diff > 0.
            else (self.has_jump_up if reverse else self.has_drop)
        )
        if not can_integer or abs(diff) <= .5 + 1.e-7:
            return y + math.copysign(min(.5, abs(diff)), diff)
        frac = diff - math.floor(diff) if diff > 0. else diff - math.ceil(diff)
        if abs(frac) > 1.e-7:
            return y + math.copysign(min(.5, abs(frac)), diff)
        return None

    def neighbors(self, source, damage_budget, *, real_entry=False, reverse=False, real_targets=None):
        x, y, z = source
        finish = self.goal_y
        b = self.expander.bounds
        at_goal_height = abs(y - finish) <= 1.e-7
        substep = self._speculative_substep(y, finish, reverse)
        for _, dx, dz, kind, price in self.moves:
            if at_goal_height and not real_entry and kind in ('step', 'jump_up', 'controlled_drop'):
                continue
            if reverse:
                dx, dz = -dx, -dz
            nx, nz = x + dx, z + dz
            tops = (self.known_tops(nx, nz, y)
                    if kind in ('walk', 'step', 'jump_up') and (real_entry or not at_goal_height)
                    else ())
            if kind == 'walk':
                heights = {y}
                if self.has_entry:
                    heights.update(h for h in tops if abs(h-y)<=.6+1.e-9)
                    if substep is not None:
                        heights.add(substep)
                    if real_entry and 1.e-7 < y - math.floor(y) <= .6:
                        heights.add(float(math.floor(y)))
            elif kind == 'step':
                heights = {h for h in tops if 1.e-7<abs(h-y)<=.5+1.e-9}
                if substep is not None:
                    heights.add(substep)
            elif kind == 'jump_up':
                heights = {y-1. if reverse else y+1.}
            elif kind == 'controlled_drop':
                sign = 1 if reverse else -1
                heights = {y+sign*i for i in range(1,min(16,math.floor(damage_budget+3+1.e-9))+1)}
            else:
                heights = {y}
            for ny in sorted(heights, key=lambda h: (abs(h-finish), h)):
                if not min(y, finish) - 1.e-7 <= ny <= max(y, finish) + 1.e-7:
                    if not real_entry:
                        continue
                    observed = ny in tops or self.known_site((nx, ny, nz))
                    leave_partial_tread = (not reverse and kind == 'walk'
                                           and ny == math.floor(y) and 0. < y - ny <= .6)
                    known_drop_lip = (not reverse and y >= finish
                                      and kind == 'controlled_drop'
                                      and 0. < y - ny <= 1.
                                      and self.cell((nx, math.ceil(y - 1.e-8) - 1, nz)).knowledge
                                      is CellKnowledge.AIR)
                    # At an observed lip the first action can lead downward.
                    # The new entry height then governs the whole unknown run.
                    if not (observed or leave_partial_tread or known_drop_lip):
                        continue
                end = nx, ny, nz
                ticks = max(price, 5+math.ceil(math.sqrt(abs(ny-y)/.04))) if kind=='controlled_drop' else price
                if real_targets is not None and real_targets.get(end, math.inf) <= ticks + 1.e-9:
                    continue
                first, last = (end, source) if reverse else (source, end)
                if not self.compatible(first,last,kind) or reverse and not self.site(first):
                    continue
                axis = ('xz' if not (b.min_x<=nx<=b.max_x and b.min_z<=nz<=b.max_z) else
                        'down' if ny<b.min_feet_y-.6 else 'up' if ny>=b.max_feet_y+1 else None)
                if axis is not None:
                    self.expander.clipped_axes.add(axis)
                    continue
                damage = conservative_plain_fall_damage_points(abs(ny-y)) if kind=='controlled_drop' else 0.
                if not reverse:
                    ticks += self.optimistic_surcharge(source, end, kind)
                yield end,kind,ticks,damage

    def reverse_touches_scope(self, goal, start, budget, deadline):
        old_axes = self.expander.clipped_axes.copy()
        self.expander.clipped_axes.clear()
        original_goal=self.goal_y
        self.goal_y=start[1]
        seen={goal}
        pending=_deque((goal,))
        count=0
        try:
            while pending and not self.expander.clipped_axes:
                if time.perf_counter_ns() >= deadline:
                    return True,count
                source=pending.popleft()
                count+=1
                for end,_,_,_ in self.neighbors(source,budget,real_entry=self.known_site(source),reverse=True):
                    if end not in seen:
                        seen.add(end)
                        pending.append(end)
            return bool(self.expander.clipped_axes),count
        finally:
            self.goal_y=original_goal
            self.expander.clipped_axes.update(old_axes)


def _column_point(value):
    x,y,z = value
    return x+.5,y,z+.5


def _deep_drop_boundary(expander, outgoing, drop, landing, resources, goal_y, proof, minimum, capacity):
    if not isinstance(drop, planner.SurfaceControlledDropEdge):
        return None
    rim_pos = expander.nodes[drop.start].position
    landing_pos = expander.nodes[drop.end].position
    if rim_pos[1] - landing_pos[1] < 2. - 1.e-7 or landing_pos[1] >= goal_y - 1.e-7:
        return None
    for edge in outgoing(landing):
        transition = edge.transition
        if (expander.nodes[edge.end].position[1] >= rim_pos[1] - 1.e-7
                and (transition is None or resources.at_least(transition.minimum_entry_resources))
                and resources.apply(edge.resource_change, minimum, capacity) is not None):
            return None
    spec = ACTION_REGISTRY.for_edge(type(drop))
    action = (spec.kind_name, spec.edge_identity_profile_id(drop), face_id(drop.start), face_id(drop.end))
    return planner._ExplorationBoundary(action, landing_pos, proof.questions,
        planner._surface_edge_cost_ticks(drop), proof.assumptions)


def _encode_placement_step(macro: PlacementMacroEdge, *, chain_count: int | None = None) -> tuple:
    step = macro.first_step
    resolved_chain = macro.placed_blocks if chain_count is None else max(1, int(chain_count))
    return (
        step.kind,
        face_id(step.work_node),
        step.support,
        step.face,
        step.destination,
        step.work_position,
        step.posture.value,
        step.work_position_tolerance,
        step.dependencies,
        macro.placed_blocks,
        resolved_chain,
    )


def _encode_mining_step(macro: MiningMacroEdge) -> tuple:
    step = macro.first_step
    return (
        face_id(step.work_node), step.target, step.face, step.expected_block_id,
        step.work_position, step.work_position_tolerance, step.dependencies,
        step.expected_break_ticks, macro.mined_blocks,
    )


def _count_atomic_placement_chain(macro: PlacementMacroEdge, states, edges, first: int, point) -> int:
    """Count consecutive same-posture atomic bridge or pillar placements in the planned tail."""
    kind = macro.first_step.kind
    if macro.placed_blocks != 1 or kind not in ('jump_pillar', 'sneak_bridge'):
        return macro.placed_blocks
    start_coords = point(states[first][0])
    cur_coords = point(states[first + 1][0])
    if kind == 'jump_pillar':
        step_vec = (0, 1.0, 0)
    else:
        step_vec = (cur_coords[0] - start_coords[0], 0.0, cur_coords[2] - start_coords[2])
        if abs(step_vec[0]) + abs(step_vec[2]) != 1:
            return 1
    count = 1
    for i in range(first + 1, len(edges)):
        edge = edges[i]
        if type(edge) is not tuple or edge[0] != 'speculative_placement':
            break
        nxt = point(states[i + 1][0])
        if (nxt[0] == cur_coords[0] + step_vec[0]
                and abs(nxt[1] - (cur_coords[1] + step_vec[1])) < 1.e-7
                and nxt[2] == cur_coords[2] + step_vec[2]):
            count += 1
            cur_coords = nxt
        else:
            break
    return count


def _dominates(labels, cost, spent_place, spent_dig, *, strict=False):
    return any(
        ec <= cost + 1.e-9 and ep <= spent_place and ed <= spent_dig
        and (not strict or ec < cost - 1.e-9 or ep < spent_place or ed < spent_dig)
        for ec, ep, ed in labels
    )


def _real_label_dominates(frontier, node, resources, cost, spent_place, spent_dig, used_mod):
    return (
        _dominates(frontier.get((node, False, resources, False), ()), cost, spent_place, spent_dig)
        or used_mod and _dominates(frontier.get((node, False, resources, True), ()), cost, spent_place, spent_dig)
    )


def _search_continuation(task, expander, request, start, goal, estimate,
                         outgoing, successors, price, walking, has_entry):
    target=(math.floor(task.goal_position[0]),task.goal_position[1],math.floor(task.goal_position[2]))
    policy = normalize_terrain_change_policy(task.terrain_change_policy)
    placement_budget = policy.effective_placement_budget(task.remaining_placement_budget) if policy is not None else 0
    mining_budget = policy.effective_mining_budget(task.remaining_mining_budget) if policy is not None else 0
    has_terrain_change = policy is not None and (placement_budget > 0 or mining_budget > 0)
    factor = policy.unknown_detour_factor if has_terrain_change else 1.0
    terrain = _OptimisticTerrain(expander, target[1], walking, has_entry,
                                 target_xz=target[::2] if factor > 1.0 else None,
                                 unknown_detour_factor=factor)
    initial=request.initial_resources
    minimum=request.minimum_resources
    max_damage=initial.as_dict().get(MOVEMENT_DAMAGE_BUDGET_RESOURCE,0.)
    deadline=time.perf_counter_ns()+int(request.maximum_planning_seconds*1.e9)
    excluded=frozenset(task.identity.excluded)
    jump_ticks = max(walking, 12.0)
    if has_terrain_change:
        jump_ticks = min((m[4] for m in terrain.moves if m[3] == 'jump_up'), default=jump_ticks)
    if mining_budget > 0:
        mining_options = dict(hotbar_tools=task.hotbar_mining_tools,
                              recently_placed=frozenset(task.recently_placed),
                              goal_position=task.goal_position, jump_up_ticks=jump_ticks)
        # One stone block with an iron pickaxe, plus the uncertain depth of the cut.
        unknown_cut_ticks = (mining_overhead_ticks((8,), walking, policy)
                             + policy.mining.unknown_thickness_equiv_blocks * walking)
    blocked_edges={}
    counts=Counter(real_expanded=0,optimistic_expanded=0,boundary_validations=0,target_boundary_expanded=0)
    neutral=expander.resource_neutral(request)

    def point(node):
        if isinstance(node,planner.PlannerStateKey):
            x,y,z=expander.nodes[node.node_id].position
            return math.floor(x),y,math.floor(z)
        return node

    def result(path=(), edges=(), resources=None, *, timed_out=False, score=None,
               boundary=None, tail=(), facts=(), planned_placement=None, planned_mining=None):
        stats=tuple(counts.items())
        if planned_mining is not None:
            # The shared surface planner forwards exploration evidence through this field.
            stats += (('planned_mining', planned_mining),)
        blocked=tuple((p,fact_value(f)) for p,f in terrain.blockers.items()) if not path else ()
        return _SearchResult(path,edges,None if not path else sum(map(planner._surface_edge_cost_ticks,edges)),
            resources,counts['real_expanded']+counts['optimistic_expanded'],timed_out,score,boundary,
            tail,facts,blocked,stats,planned_placement=planned_placement, planned_mining=planned_mining)

    while True:
        root = (start, False, initial, 0, 0) if has_terrain_change else (start, False, initial)
        best={root:0.}
        frontier = {(start, False, initial, False): [(0., 0, 0)]} if has_terrain_change else None
        previous={}
        heap=[]
        serial=0
        def push(node, speculative, resources, cost, edge=None, parent=None, spent_place=0, spent_dig=0):
            nonlocal serial
            if frontier is None:
                label = node, speculative, resources
                if parent is not None and (
                        cost >= best.get(label, math.inf) - 1.e-9
                        or speculative and isinstance(node, planner.PlannerStateKey)
                        and cost >= best.get((node, False, resources), math.inf) - 1.e-9):
                    return
            else:
                label = node, speculative, resources, spent_place, spent_dig
                if parent is not None:
                    # After a modification, the optimistic vertical edges are priced differently.
                    used_mod = spent_place > 0 or spent_dig > 0
                    base = node, speculative, resources, used_mod
                    labels = frontier.get(base, ())
                    if (_dominates(labels, cost, spent_place, spent_dig)
                            or speculative and isinstance(node, planner.PlannerStateKey)
                            and _real_label_dominates(frontier, node, resources, cost,
                                                      spent_place, spent_dig, used_mod)):
                        return
                    frontier[base] = [
                        (ec, ep, ed) for ec, ep, ed in labels
                        if not (cost <= ec + 1.e-9 and spent_place <= ep and spent_dig <= ed)
                    ]
                    frontier[base].append((cost, spent_place, spent_dig))
            if parent is not None:
                previous[label]=parent,edge
                best[label]=cost
            serial+=1
            coords=point(node)
            rank=cost+estimate(_column_point(coords))
            heapq.heappush(heap,(round(rank,8),speculative,-cost,abs(coords[1]-target[1]),serial,label))

        push(start,False,initial,0.)
        terminal=None
        while heap:
            if (time.perf_counter_ns() >= deadline or counts['real_expanded'] + counts['optimistic_expanded']
                    >= request.maximum_expansions):
                return result(timed_out=True)
            _,speculative,negative,_,_,label=heapq.heappop(heap)
            node, resources = label[0], label[2]
            cost=-negative
            is_real=isinstance(node,planner.PlannerStateKey)
            if cost > best[label] + 1.e-9:
                continue
            if frontier is None:
                spent_place = spent_dig = 0
                if speculative and is_real and cost >= best.get((node, False, resources), math.inf) - 1.e-9:
                    continue
            else:
                spent_place, spent_dig = label[3], label[4]
                used_mod = spent_place > 0 or spent_dig > 0
                base = node, speculative, resources, used_mod
                if (_dominates(frontier[base], cost, spent_place, spent_dig, strict=True)
                        or speculative and is_real
                        and _real_label_dominates(frontier, node, resources, cost,
                                                  spent_place, spent_dig, used_mod)):
                    continue
            coords=point(node)
            if (is_real and goal is not None and node.node_id==goal.node_id
                or speculative and abs(coords[1]-target[1])<1.e-7 and coords[::2]==target[::2]):
                terminal=label
                break
            counts['real_expanded' if is_real else 'optimistic_expanded']+=1
            damage_budget=resources.as_dict().get(MOVEMENT_DAMAGE_BUDGET_RESOURCE,0.) if max_damage else 0.
            real_targets={}
            remaining_placements = placement_budget - spent_place
            remaining_mining = mining_budget - spent_dig
            if is_real:
                for edge in outgoing(node):
                    transition=edge.transition
                    if not neutral and transition is not None and not resources.at_least(transition.minimum_entry_resources):
                        continue
                    updated=resources if neutral else resources.apply(edge.resource_change,minimum,initial)
                    if updated is None:
                        continue
                    ticks=price(edge)
                    for state in successors(node,edge):
                        end=point(state)
                        real_targets[end]=min(real_targets.get(end,math.inf),ticks)
                        push(state,speculative,updated,cost+ticks,edge,label,spent_place,spent_dig)
                if face_id(node.node_id) in excluded:
                    continue
                if remaining_placements > 0:
                    for macro in generate_placement_transitions(
                        expander.world, node.node_id, coords[1], expander.bounds,
                        walking, policy, remaining_placements,
                        real_targets=real_targets,
                        allow_speculative_landing=True,
                        jump_up_ticks=jump_ticks,
                    ):
                        if ('placement', macro.first_step.kind, macro.first_step.destination) in excluded:
                            continue
                        push(
                            macro.end_coords, True, resources,
                            cost + macro.cost_ticks, macro, label,
                            spent_place + macro.placed_blocks, spent_dig,
                        )
                if remaining_mining > 0:
                    for macro in generate_mining_transitions(
                        expander.world, node.node_id, coords[1], expander.bounds,
                        walking, policy, remaining_mining, real_targets=real_targets,
                        allow_speculative_landing=True, remaining_placement_budget=remaining_placements,
                        **mining_options,
                    ):
                        step = macro.first_step
                        if ('mine', face_id(step.work_node), step.target, step.face) in excluded:
                            continue
                        push(
                            macro.end_coords, True, resources, cost + macro.cost_ticks, macro, label,
                            spent_place + macro.required_placements, spent_dig + macro.mined_blocks,
                        )
            else:
                if terrain.known_site(coords):
                    reentered = False
                    for surface in expander.column(coords[0],coords[2]):
                        if abs(surface.position[1]-coords[1])<1.e-7:
                            state=planner.PlannerStateKey(surface.node_id,None,None)
                            push(state,True,resources,cost,None,label,spent_place,spent_dig)
                            reentered = True
                    if frontier is not None and reentered:
                        continue
                if remaining_placements > 0:
                    for end_coords, used_k, edge_cost in generate_speculative_placement_neighbors(
                        expander.world, coords, expander.bounds,
                        walking, policy, remaining_placements,
                        jump_up_ticks=jump_ticks,
                    ):
                        push(
                            end_coords, True, resources,
                            cost + edge_cost, ('speculative_placement', end_coords),
                            label, spent_place + used_k, spent_dig,
                        )
                if remaining_mining > 0:
                    for macro in generate_speculative_mining_neighbors(
                        expander.world, coords, expander.bounds, walking, policy, remaining_mining,
                        remaining_placement_budget=remaining_placements, **mining_options,
                    ):
                        push(
                            macro.end_coords, True, resources, cost + macro.cost_ticks,
                            ('speculative_mining', macro.end_coords), label,
                            spent_place + macro.required_placements, spent_dig + macro.mined_blocks,
                        )
            thin_snow_start = bool(expander.nodes[node.node_id].surface.thin_snow_foundations) if is_real else False
            for end,kind,ticks,damage in terrain.neighbors(
                    coords,damage_budget,real_entry=is_real,real_targets=real_targets if is_real else None):
                if thin_snow_start and kind not in ('walk', 'step'):
                    continue
                key = (node.node_id, kind, end, resources) if is_real else None
                if key is not None:
                    proof=blocked_edges.get(key,True)
                    if frontier is not None and proof is True and speculative and terrain.known_site(end):
                        counts['boundary_validations']+=1
                        proof = _prove_boundary(expander, node, resources, walking, destination=end,
                            kind=kind, excluded=excluded, stamp=task.body.stamp, minimum=minimum, capacity=initial)
                        blocked_edges[key]=proof
                    if proof is None:
                        continue
                    if proof is not True:
                        # Boundary proof replaces the physical estimate. Keep the selection penalty.
                        ticks=proof.step_ticks + terrain.optimistic_surcharge(coords, end, kind)
                updated=resources
                if damage:
                    available=resources.as_dict()
                    available[MOVEMENT_DAMAGE_BUDGET_RESOURCE]-=damage
                    updated=ResourceState(tuple(sorted(available.items())))
                extra_ticks = 0.0
                if spent_place > 0 or spent_dig > 0:
                    height_change = end[1] - coords[1]
                    if abs(height_change) > 1.e-7:
                        needs_allowance = not terrain.known_site(end)
                    else:
                        support_y = math.ceil(end[1] - 1.e-8) - 1
                        needs_allowance = (end[1] < target[1] - 1.e-7 and terrain.cell(
                            (end[0], support_y, end[2])).knowledge is CellKnowledge.UNKNOWN)
                    if needs_allowance:
                        if policy.placement is not None:
                            extra_ticks = placement_overhead_ticks(1, walking, policy)
                        if spent_dig > 0 and (height_change > 1.e-7 or policy.placement is None):
                            extra_ticks += unknown_cut_ticks
                push(end,True,updated,cost+ticks+extra_ticks,(kind,end),label,spent_place,spent_dig)
        if terminal is None:
            if not expander.clipped_axes:
                counts['closed_component']=True
            elif goal is not None:
                touches,count=terrain.reverse_touches_scope(target,point(start),max_damage,deadline)
                counts['target_boundary_expanded']=count
                if not touches:
                    expander.clipped_axes.clear()
                    expander.scope_truncated=False
                    counts['closed_component']=True
            return result()

        states=[terminal]
        edges=[]
        while states[-1]!=root:
            parent,edge=previous[states[-1]]
            states.append(parent)
            edges.append(edge)
        states.reverse()
        edges.reverse()
        first=next((i for i,edge in enumerate(edges)
                    if type(edge) is tuple or isinstance(edge, (PlacementMacroEdge, MiningMacroEdge))),None)
        if first is None:
            return result(tuple(s[0] for s in states),tuple(edges),terminal[2],score=best[terminal])
        macro = edges[first]
        if isinstance(macro, (PlacementMacroEdge, MiningMacroEdge)):
            planned_placement = planned_mining = None
            if isinstance(macro, PlacementMacroEdge):
                chain_count = _count_atomic_placement_chain(macro, states, edges, first, point)
                planned_placement = _encode_placement_step(macro, chain_count=chain_count)
            else:
                planned_mining = _encode_mining_step(macro)
            # Re-entering the real graph changes the node without moving.
            tail = tuple(point(state[0]) for state, edge in zip(states[first+1:], edges[first:])
                         if edge is not None)
            assumptions = {}
            for i in range(first+1, len(edges)):
                if type(edges[i]) is tuple and edges[i][0] not in ('speculative_placement', 'speculative_mining'):
                    terrain.compatible(point(states[i][0]), point(states[i+1][0]), edges[i][0], assumptions)
            return result(
                tuple(s[0] for s in states[:first+1]),
                tuple(edges[:first]),
                states[first][2],
                score=best[terminal],
                tail=tail,
                facts=tuple(assumptions.items()),
                planned_placement=planned_placement,
                planned_mining=planned_mining,
            )
        source, resources = states[first][0], states[first][2]
        kind,destination=edges[first]
        key = source.node_id, kind, destination, resources
        proof=blocked_edges.get(key)
        if proof is None:
            counts['boundary_validations']+=1
            proof = _prove_boundary(expander, source, resources, walking, destination=destination,
                kind=kind, excluded=excluded, stamp=task.body.stamp, minimum=minimum, capacity=initial)
            blocked_edges[key]=proof
            if proof is None:
                continue
            surcharge = terrain.optimistic_surcharge(point(source), destination, kind)
            if abs(proof.step_ticks + surcharge - (best[states[first+1]] - best[states[first]])) > 1.e-7:
                continue
        prefix_end = first
        # A proved leg after the drop already establishes an exit from its landing.
        if first:
            probe = _deep_drop_boundary(expander, outgoing, edges[first - 1], source, resources,
                target[1], proof, minimum, initial)
            if probe is not None:
                proof = probe
                prefix_end -= 1
                resources = states[prefix_end][2]
        tail=tuple(point(state[0]) for state in states[first+1:])
        assumptions={}
        for i in range(first+1,len(edges)):
            if type(edges[i]) is tuple and edges[i][0] not in ('speculative_placement', 'speculative_mining'):
                terrain.compatible(point(states[i][0]),point(states[i+1][0]),edges[i][0],assumptions)
        return result(tuple(s[0] for s in states[:prefix_end+1]),tuple(edges[:prefix_end]),resources,
                      score=best[terminal],boundary=proof,tail=tail,facts=tuple(assumptions.items()))




class _StandingSearch:
    def __init__(self, query):
        self.query = query
        self.allowed = None
        self.stats = Counter()

    def plan(self, snapshot, ground, actions, request, **kwargs):
        self.allowed = kwargs.get('outgoing_filter')
        return planner.plan_known_surface_snapshot(snapshot, ground, actions, request,
                                                   standing_query=self.query, **kwargs)

    def probe(self,a,b,world,profile,height,margin,*,real_only=False):
        began = time.perf_counter_ns()
        self.stats['standing_probes'] += 1
        try:
            decision = self.query.line(a,b,.3,margin,profile,real_only=real_only)
            if decision is LineDecision.FALLBACK:
                self.stats['standing_fallback_probes'] += 1
                return _shortcut_dependencies(self.query, a, b, world, profile, height, margin,
                                              real_only=real_only, decision=decision) is not None
            return decision is LineDecision.ACCEPT
        finally:
            self.stats['standing_probe_ns'] += time.perf_counter_ns()-began

    def rebuild(self,first,last,world,profile,mode,height,margin,*,real_only=False):
        began = time.perf_counter_ns()
        try:
            result = _resample(first, last, world, profile, mode, height, margin,
                               standing_query=self.query, real_only=real_only)
            if result is None:
                self.stats['standing_unconfirmed'] += 1
                return None
            nodes,edges = result
            if self.allowed is not None and any(not self.allowed(edge) for edge in edges):
                self.stats['standing_excluded'] += 1
                return None
            return result
        finally:
            self.stats['standing_rebuild_ns'] += time.perf_counter_ns()-began

class ExplorationSearchEngine:
    """Synchronous worker-owned search; snapshots never mutate real knowledge."""
    def __init__(self):
        self.regions = StandingRegions()
        self.standing_search = None
        self._standing_session = None
        self.connection_cache = PlannerConnectionCache()
        self._delta_request = None

    def advance_facts(self, task, updates, forgotten=()):
        if task.identity.world_session != self._standing_session:
            self.connection_cache.clear()
            self._standing_session = task.identity.world_session
            self.regions = StandingRegions()
        self.regions.advance(updates, forgotten)
        if self.connection_cache.columns or self.connection_cache.connections:
            self.connection_cache.invalidate_facts({
                **updates, **dict.fromkeys(forgotten, UNKNOWN_CELL),
            })
        self._delta_request = task.identity, task.sequence, task.version

    @staticmethod
    def _dependencies(world, positions, *, allow_thin_snow=False):
        positions = set(positions)
        real = []
        for position in sorted(positions):
            fact = world.cell(position)
            value = fact_value(fact)
            if allow_thin_snow and fact.knowledge is CellKnowledge.UNKNOWN:
                source = thin_snow_foundation(world, position)
                if source is not None and source.snow_cell in positions:
                    value = _THIN_SNOW_FLOOR_VALUE
            real.append(SearchDependency(position, value))
        return tuple(real)

    def _request(self, task, world, start, goal):
        old = task.request_template
        state = task.goal_state
        if state is None:
            x, y, z = task.goal_position
            region = Aabb(x - .3, y - .08, z - .3, x + .3, y + .08, z + .3)
            state = (replace(old.goal_state, region=region) if old.goal_state is not None
                else GoalState(region, GoalSupport.SOLID,
                    frozenset({MovementMode.WALK}), frozenset({task.body.pose}),
                    100., ResourceState(), risk_policy_id=old.damage_budget.risk_policy_id))
        resources = dict(old.minimum_resources.values)
        for name, value in state.minimum_resources.values:
            resources[name] = max(value, resources.get(name, 0.))
        physics = old.entry_physics_state
        if physics is not None:
            assumptions = {name: getattr(physics, name) for name in (
                "jumping_cooldown_ticks", "movement_speed_attribute", "step_height_blocks",
                "gravity_attribute", "jump_strength_attribute")}
            physics = build_physics_state(NavigationFrame(task.body.session, task.body,
                world, "exploration-search"), JAVA_1_21_RULESET, assumptions).require_state()
            physics = replace(physics, movement_tick_id=task.body.movement_tick_id
                              if task.body.movement_tick_id is not None else old.entry_physics_state.movement_tick_id)
        return replace(old, sequence=task.sequence, request_id=f"exploration-{task.sequence}",
            world_session=world.session.value, start=start.node_id,
            goal=SurfaceNodeId(math.floor(task.goal_position[0]), math.floor(task.goal_position[2]),
                               math.floor(task.goal_position[1]), 0) if goal is None else goal.node_id,
            goal_state=state, minimum_resources=ResourceState(tuple(sorted(resources.items()))),
            entry_physics_state=physics, work_identity=None, scope_columns=None,
            route_costs=None, cost_recipe=None, costs_enabled=False, build_costs_only=False)

    def _route_faces(self, world, points, column_cache):
        """Return ordered support representatives along this exact polyline."""
        samples = []
        for a, b in zip(points, points[1:]):
            cuts = {0., 1.}
            for axis in (0, 2):
                first, last = a.position[axis], b.position[axis]
                if abs(last - first) <= 1.e-12:
                    continue
                for boundary in range(math.floor(min(first, last)) + 1,
                                      math.floor(max(first, last)) + 1):
                    fraction = (boundary - first) / (last - first)
                    if 0. < fraction < 1.:
                        cuts.add(fraction)
            ordered = sorted(cuts)
            for fraction in (0., *((lo + hi) / 2 for lo, hi in zip(ordered, ordered[1:])), 1.):
                samples.append(tuple(x + (y - x) * fraction for x, y in zip(a.position, b.position)))
        if len(points) == 1:
            samples.append(points[0].position)
        result = []
        for x, y, z in samples:
            column = math.floor(x), math.floor(z)
            low, high = math.floor(y - .6), math.floor(y + .6) + 1 - 1.e-7
            key = (*column, low, high)
            if key not in column_cache:
                column_cache[key] = query_support_surfaces(world, *column, low, high,
                    allow_partial_surfaces=True, allow_thin_snow=True)
            found = column_cache[key]
            candidates = tuple(surface for surface in found.surfaces
                if abs(surface.position[1] - y) <= .6 + 1.e-8
                and surface.region.min_x - 1.e-8 <= x <= surface.region.max_x + 1.e-8
                and surface.region.min_z - 1.e-8 <= z <= surface.region.max_z + 1.e-8)
            surface = min(candidates, key=lambda value: (abs(value.position[1] - y), value.node_id), default=None)
            if surface is None:
                continue
            point = SearchPoint(surface.position, face_id(surface.node_id))
            if result and result[-1].point == point:
                continue
            dependencies = self._dependencies(world, surface.dependencies, allow_thin_snow=True)
            result.append(SearchFace(point, dependencies, ()))
        return tuple(result)

    def _result(self, task, world, bounds, status, reasons=(), route=(),
                dependencies=(), groups=(), origin=(), start_missing=(), missing=(),
                metrics=(), started=0, prefix_proof_status="feasible", prefix_proof_missing=(),
                terminal=None, planned_placement=None, planned_mining=None):
        postprocess_started = time.perf_counter_ns()
        # Every leg retains its two node dependencies; proof-group dependencies
        # have already been unioned into each member, preserving atomicity.
        face_columns = {}
        legs = tuple(SearchLeg(a, b, (a, b), self._dependencies(
                                  world, deps,
                                  allow_thin_snow=action is None or action[0] == "step",
                              ), (),
                              (self._route_faces(world, (a, b), face_columns)
                               if action is None else
                               (*self._route_faces(world, (a,), face_columns),
                                *self._route_faces(world, (b,), face_columns))),
                              action)
                     for a, b, deps, action in dependencies)
        origin_real = self._dependencies(world, origin, allow_thin_snow=True)
        boundary = len(legs)
        questions = () if terminal is None else tuple((cell, terminal.action[2])
                                                       for cell in terminal.questions)
        prefix = tuple(route)
        # Preserve the actual proved legs when compressing collinear samples.
        if groups or any(leg.action is not None for leg in legs):
            prefix_faces = tuple(face for leg in legs[:boundary] for face in leg.faces)
            if len(prefix) == 1:
                prefix_faces = self._route_faces(world, prefix, face_columns)
        else:
            straight = (len(prefix) > 2 and abs(sum(math.dist(a.position, b.position)
                for a, b in zip(prefix, prefix[1:]))
                - math.dist(prefix[0].position, prefix[-1].position)) <= 1.e-8)
            face_prefix = (prefix[0], prefix[-1]) if straight else prefix
            prefix_faces = self._route_faces(world, face_prefix, face_columns)
            prefix = merge_collinear_ground_runs(prefix, position=lambda point: point.position)
        prefix_ok = prefix_proof_status == QueryStatus.FEASIBLE.value
        all_known = (bool(route) and terminal is None and planned_placement is None
                     and planned_mining is None and prefix_ok)
        diagnostics = dict(metrics)
        diagnostics.setdefault("normal_path", "direct" if diagnostics.get("astar_calls") == 0 else "astar")
        diagnostics.setdefault("route_cost_ticks", None)
        diagnostics.update(route_length=sum(math.dist(a.position, b.position) for a, b in zip(route, route[1:])),
            prefix_length=sum(math.dist(a.position, b.position) for a, b in zip(prefix, prefix[1:])),
            prefix_proof_ok=prefix_ok, prefix_proof_status=prefix_proof_status,
            prefix_proof_missing=tuple(prefix_proof_missing),
            cut_kind="boundary" if terminal is not None else "all_known" if all_known else "none",
            boundary_target=None if terminal is None else terminal.target,
            boundary_step_ticks=None if terminal is None else terminal.step_ticks,
            boundary_assumptions=() if terminal is None else terminal.assumptions,
            coarse_traversals=tuple((g.first_leg, g.end_leg) for g in groups),
            postprocess_ns=time.perf_counter_ns() - postprocess_started)
        return SearchResult(task.identity, task.sequence, task.version, status, tuple(reasons),
            tuple(route), legs, tuple(groups), origin_real, (), boundary,
            prefix, tuple(start_missing), tuple(sorted(set(missing))), questions,
            all_known, _bounds_value(bounds), f"exploration-{task.sequence}", task.submitted_ns,
            started, time.perf_counter_ns(), 0, tuple(diagnostics.items()),
            prefix_faces, None if terminal is None else terminal.action,
            planned_placement=planned_placement, planned_mining=planned_mining)

    def _observed_tread_connection(self, world, task, surface, destination, minimum_support):
        body = task.body
        if abs(body.position[1] - destination[1]) > 1.e-9:
            return None
        real = world
        allows_support = task.ground_profile.allows_support
        contact = query_support(body.body_box, real, allows_support=allows_support)
        if (contact.status is not QueryStatus.FEASIBLE
                or not 0. < contact.support_fraction < minimum_support):
            return None
        feet_y = body.position[1]
        band = query_support(body.body_box, real, allows_support=allows_support,
                             support_height_range=(feet_y - .6, feet_y + .05))
        if (band.status is not QueryStatus.FEASIBLE
                or band.support_fraction + 1.e-9 < minimum_support):
            return None
        # The observed foothold spans two treads. Require the upper-tread
        # contact to improve until the normal standable margin is reached.
        connection = query_standable_connection(
            world, surface, destination, body.position, standing_query=self.standing_search.query,
            allow_thin_snow=True, ground_profile=task.ground_profile,
            observed_start_minimum_support=contact.support_fraction,
        )
        if connection.status is QueryStatus.FEASIBLE:
            return replace(connection, dependencies=tuple(sorted(
                set(connection.dependencies) | set(contact.dependencies) | set(band.dependencies))))
        return None

    def _candidate_geometry(self, world, task, candidate, start, *, body_entry=None,
                            planned_mining=None):
        """Retain the actual proved entry route, including repeated support IDs."""
        nodes = candidate.path
        if not nodes:
            return (), (), ()
        if not candidate.segments:
            origin = SearchPoint(task.body.position, face_id(start.node_id))
            if candidate.boundary is None and planned_mining is None:
                return (origin, SearchPoint(task.goal_position, face_id(nodes[-1].node_id))), (), ()
            center = SearchPoint(nodes[0].position, origin.surface_id)
            if center != origin:
                connection = query_standable_connection(world, start, center.position, origin.position,
                    standing_query=self.standing_search.query, allow_thin_snow=True)
                if connection.status is QueryStatus.FEASIBLE:
                    return (origin, center), ((origin, center, connection.dependencies, None),), ()
            return (origin,), (), ()
        ids = tuple(node.node_id for node in nodes)
        plans = {}
        for plan in candidate.ground_traversal_plans:
            canonical = tuple(n for i, n in enumerate(plan.surface_node_path)
                              if i == 0 or n != plan.surface_node_path[i - 1])
            first = next((i for i in range(len(ids) - len(canonical) + 1)
                          if ids[i:i + len(canonical)] == canonical), None)
            if first is None:
                raise ContractViolation("ground proof has no exploration route interval")
            plans[first] = first + len(canonical) - 1, plan
        route, legs, groups = [], [], []
        def connect(point, deps, action=None):
            if route and route[-1] != point:
                legs.append((route[-1], point, set(deps), action))
            if not route or route[-1] != point:
                route.append(point)
        index = 0
        while index < len(candidate.segments):
            if index in plans:
                end, plan = plans[index]
                actual = tuple(SearchPoint((p.x, p.y, p.z), face_id(n))
                    for p, n in zip(plan.route.points, plan.surface_node_path))
                if len(actual) != len(plan.route.points):
                    raise ContractViolation("ground proof geometry lost a support identity")
                deps = set(plan.dependencies)
                for i in range(index, end):
                    deps.update(candidate.segments[i].dependencies)
                    deps.update(nodes[i].dependencies)
                    deps.update(nodes[i + 1].dependencies)
                first_leg = len(legs)
                for point in actual:
                    connect(point, deps)
                if len(legs) > first_leg:
                    groups.append(ProofGroup(first_leg, len(legs)))
                index = end
                continue
            source = SearchPoint(nodes[index].position, face_id(nodes[index].node_id))
            if not route:
                connect(SearchPoint(task.body.position, face_id(start.node_id)), start.dependencies)
                if source != route[-1]:
                    connection = body_entry
                    if connection is None or connection.position != source.position:
                        minimum_support = FixedRouteConfig().minimum_support_fraction
                        connection = query_standable_connection(world, start, source.position,
                            task.body.position, standing_query=self.standing_search.query,
                            allow_thin_snow=True,
                            observed_start_minimum_support=minimum_support if task.body.is_on_ground else None)
                        if connection.status is QueryStatus.BLOCKED and task.body.is_on_ground:
                            observed_entry = self._observed_tread_connection(
                                world, task, start, source.position, minimum_support)
                            if observed_entry is not None:
                                connection = observed_entry
                    if connection.status is not QueryStatus.FEASIBLE:
                        raise ContractViolation("body entry lacks a standable connection")
                    connect(source, set(start.dependencies) | set(connection.dependencies))
            edge = candidate.segments[index]
            target = SearchPoint(nodes[index + 1].position, face_id(nodes[index + 1].node_id))
            deps = set(edge.dependencies) | set(nodes[index].dependencies) | set(nodes[index + 1].dependencies)
            spec = ACTION_REGISTRY.for_edge(type(edge))
            action = (None if spec.kind_name == 'walk' else
                      (spec.kind_name, spec.edge_identity_profile_id(edge)))
            connect(target, deps, action)
            index += 1
        return tuple(route), tuple(legs), tuple(groups)

    def search(self, real, task):
        started = time.perf_counter_ns()
        owned_delta = self._delta_request == (task.identity, task.sequence, task.version)
        self._delta_request = None
        self.standing_search = None
        if not owned_delta:
            self.regions = StandingRegions()
            if self._standing_session is not None:
                self.connection_cache.clear()
                self._standing_session = None
        if task.identity.world_session != real.session.value:
            return SearchResult(task.identity, task.sequence, task.version, "unsupported",
                reasons=("world_session_mismatch",), submitted_ns=task.submitted_ns,
                worker_started_ns=started, worker_finished_ns=time.perf_counter_ns())
        specs = tuple(spec for name in task.identity.enabled_actions
                      for spec in ACTION_REGISTRY.specs if spec.kind_name == name)
        if len(specs) != len(task.identity.enabled_actions):
            return SearchResult(task.identity, task.sequence, task.version, "unsupported",
                reasons=("unknown_action",), submitted_ns=task.submitted_ns,
                worker_started_ns=started, worker_finished_ns=time.perf_counter_ns())
        search_ns = direct_ns = expanded = 0
        cache_before = dict(self.connection_cache.stats)
        attempts = []
        bounds = planning_bounds(task)
        began = time.perf_counter_ns()
        body_surface, start_missing = surface_for_body(real, task.body, allow_thin_snow=True)
        synthesis_ns = time.perf_counter_ns() - began
        query = self.regions.bind_real(real, bounds)
        self.standing_search = _StandingSearch(query)
        start, body_entry = None, None
        x, y, z = task.body.position
        body_column = math.floor(x), math.floor(z)
        if body_surface is not None and task.body.is_on_ground:
            start, start_query = query_surface_by_id(
                real, body_surface, allow_partial_surfaces=True, allow_thin_snow=True)
            if (start is not None and abs(start.position[1] - y) > 1.e-7
                    and not any(source.minimum_feet_y - 1.e-7 <= y
                                <= source.nominal_feet_y + 1.e-7
                                for source in start.thin_snow_foundations)):
                start = None
            if start is not None and (body_surface.column_x, body_surface.column_z) != body_column:
                entry = query_standable_connection(real, start, start.position,
                    task.body.position, standing_query=query, allow_thin_snow=True,
                    observed_start_minimum_support=FixedRouteConfig().minimum_support_fraction)
                if entry.status is QueryStatus.FEASIBLE:
                    body_entry = entry
                else:
                    start = None
        if start is None:
            start, start_query = _surface_at(real, task.body.position)
        goal, goal_query = _surface_at(real, task.goal_position)
        metrics = lambda: tuple(dict(search_ns=search_ns, synthesis_ns=synthesis_ns,
            direct_ns=direct_ns, expanded_nodes=expanded, scope_expansions=task.scope_expansions,
            scope_attempts=tuple(attempts),
            cache_hits=sum(self.connection_cache.stats[k] - cache_before.get(k, 0)
                           for k in ("column_hits", "connection_hits")),
            connection_queries=self.connection_cache.stats["connection_queries"] - cache_before.get("connection_queries", 0),
            connection_interface_calls=self.connection_cache.stats["connection_interface_calls"] - cache_before.get("connection_interface_calls", 0),
            cache_validation_ns=self.connection_cache.stats["validation_ns"] - cache_before.get("validation_ns", 0)).items())
        straight = (task.body.is_on_ground and task.body.pose=="standing"
                    and abs(task.body.position[1]-task.goal_position[1])<=1.e-7
                    and any(spec.kind_name=="walk" for spec in specs)
                    and (task.ground_mode_profile is None or task.ground_mode_profile.mode is MovementMode.WALK))
        corridor = _straight_corridor(real, task.body.position, task.goal_position) if straight else None
        if start is None:
            absent = set(start_query.missing_cells)
            absent.update(start_missing)
            status = 'no_known_route' if absent else 'no_route_within_complete_scope'
            if corridor is not None and absent:
                point=SearchPoint(task.body.position,(body_column[0],body_column[1],math.floor(y),0))
                return replace(self._result(task, real, bounds, status,
                    reasons=('start_surface_missing',),route=(point,),start_missing=absent,missing=absent,
                    metrics=(*metrics(),('astar_calls',0)),started=started),
                    prefix_points=(),prefix_faces=(),all_known=False)
            return self._result(task, real, bounds, status,
                reasons=("start_surface_missing",),
                start_missing=start_missing, missing=absent, metrics=metrics(), started=started)
        mining = None if task.terrain_change_policy is None else task.terrain_change_policy.mining
        can_clear_goal = (mining is not None and mining.allow_horizontal_clear
                          and task.remaining_mining_budget > 0 and bool(task.hotbar_mining_tools))
        if (goal is None and goal_query.status is QueryStatus.BLOCKED and not goal_query.missing_cells
                and not can_clear_goal):
            return self._result(task, real, bounds, 'no_route_within_complete_scope',
                reasons=('goal_surface_blocked',), start_missing=start_missing, metrics=metrics(), started=started)
        request = self._request(task, real, start, goal)
        remaining = request.maximum_expansions - task.spent_expansions
        if remaining <= 0:
            return self._result(task, real, bounds, 'search_budget_exhausted',
                reasons=('expansion_budget',), start_missing=start_missing, metrics=metrics(), started=started)
        request = replace(request, maximum_expansions=remaining)
        if (request.goal_state.support not in (GoalSupport.SOLID, GoalSupport.ANY)
                or goal is not None and not surface_overlaps_region(goal, request.goal_state.region)):
            return self._result(task, real, bounds, "unsupported",
                reasons=("goal_surface_contract",), start_missing=start_missing,
                metrics=metrics(), started=started)
        origin_deps = set(start.dependencies)
        origin_point = SearchPoint(task.body.position, face_id(start.node_id))
        excluded_actions = {identity for identity, cells in
                            (key for key in task.identity.excluded if len(key) == 2)
                            if all(real.cell(cell).knowledge is CellKnowledge.UNKNOWN for cell in cells)}

        def allowed(edge):
            if not excluded_actions:
                return True
            spec = ACTION_REGISTRY.for_edge(type(edge))
            if spec.kind_name != 'walk':
                key = (spec.kind_name, spec.edge_identity_profile_id(edge),
                       face_id(edge.start), face_id(edge.end))
                return key not in excluded_actions
            return True
        if (corridor is not None and (goal is None or start.node_id != goal.node_id)
                and MovementMode.WALK in request.goal_state.allowed_modes
                and task.body.pose in request.goal_state.allowed_poses
                and request.initial_resources.at_least(request.minimum_resources)):
            count = max(1, math.ceil(math.dist(task.body.position, task.goal_position)))
            points = (task.body.position, *(tuple(a + (b - a) * i / count
                for a, b in zip(task.body.position, task.goal_position)) for i in range(1, count + 1)))
            began = time.perf_counter_ns()
            proof, direct_status, direct_missing = _prove_polyline(real, task.body, points, standing_query=query)
            direct_ns += time.perf_counter_ns() - began
            if (direct_status is QueryStatus.FEASIBLE and len(proof) == count
                    or direct_status is QueryStatus.NEEDS_INFORMATION and direct_missing):
                route_surfaces = []
                for surface, point, _ in proof:
                    owner = real.cell((math.floor(point[0]), math.floor(point[1]) - 1, math.floor(point[2])))
                    if (owner.block is None or owner.block.collision_kind != "full_cube"
                            or abs(point[1] - round(point[1])) > 1.e-7):
                        canonical, _ = _surface_at(real, point)
                        if canonical is None:
                            raise ContractViolation("proved direct point lost its support identity")
                        surface = canonical
                    route_surfaces.append(surface)
                route = (origin_point, *(SearchPoint(point, face_id(surface.node_id))
                    for surface, (_, point, _) in zip(route_surfaces, proof)))
                dependencies = []
                previous_deps = origin_deps
                for index, (surface, (_, _, connection)) in enumerate(zip(route_surfaces, proof)):
                    deps = previous_deps | set(connection) | set(surface.dependencies)
                    dependencies.append((route[index], route[index + 1], deps, None))
                    previous_deps = set(surface.dependencies)
                terminal=None
                extra=()
                if direct_status is QueryStatus.NEEDS_INFORMATION:
                    source=route[-1].surface_id
                    target=points[len(proof)+1]
                    target_id=(math.floor(target[0]),math.floor(target[2]),math.floor(target[1]),0)
                    action=('walk',task.ground_profile.profile_id,source,target_id)
                    questions=tuple(sorted(p for p in direct_missing
                                           if real.cell(p).knowledge is CellKnowledge.UNKNOWN))
                    if not questions or source in task.identity.excluded or (action,questions) in task.identity.excluded:
                        source=None
                    if source is not None:
                        support, clearance=corridor
                        assumptions={p:_HYPOTHETICAL_SUPPORT_VALUE for p in support
                                     if real.cell(p).knowledge is CellKnowledge.UNKNOWN}
                        for cx,cz in clearance:
                            for level in range(math.floor(y),math.ceil(y+1.8-1.e-9)):
                                p=cx,level,cz
                                if real.cell(p).knowledge is CellKnowledge.UNKNOWN:
                                    assumptions.setdefault(p,('air',None))
                        terminal=planner._ExplorationBoundary(action,target,questions,
                            planner.seconds_to_planning_ticks(1/task.ground_profile.maximum_speed_blocks_per_second),
                            tuple((p, assumptions.get(p, _HYPOTHETICAL_SUPPORT_VALUE
                                if p[1] <= math.ceil(y - 1.e-8) - 1 else ('air', None)))
                                  for p in questions))
                        extra=(('continuation_facts',tuple(assumptions.items())),
                               ('continuation',tuple((math.floor(x),h,math.floor(z))
                                                     for x,h,z in points[len(proof)+1:])))
                if direct_status is QueryStatus.FEASIBLE or terminal is not None:
                    return self._result(task, real, bounds, "complete",
                    route=route, dependencies=dependencies, origin=origin_deps,
                        start_missing=start_missing, metrics=(*metrics(), ("astar_calls", 0), *extra),
                        started=started, terminal=terminal)
        began = time.perf_counter_ns()
        if owned_delta:
            self.connection_cache.prepare_world(real)
        candidate = self.standing_search.plan(
            planner.KnownMapSnapshot(real, bounds), task.ground_profile,
            task.action_profiles, request, ground_mode_profile=task.ground_mode_profile,
            options=_SURFACE_OPTIONS,
            enabled_action_specs=specs, connection_cache=self.connection_cache,
            hypothetical_strategy_id='exploration-real',
            exploration_goal=task.goal_position, exploration_goal_known=goal is not None,
            continuation_search=partial(_search_continuation, task),
            outgoing_filter=allowed if excluded_actions else None,
            shape_candidate=partial(self._standing_candidate, real, request))
        search_ns = time.perf_counter_ns() - began
        expanded = candidate.expanded_nodes
        status, reasons = candidate.status.value, candidate.reasons
        planned_mining = None
        exploration_stats = candidate.exploration_stats
        if exploration_stats and exploration_stats[-1][0] == 'planned_mining':
            if status == 'complete':
                planned_mining = exploration_stats[-1][1]
            exploration_stats = exploration_stats[:-1]
        attempts.append((task.scope_expansions, status, search_ns, expanded))
        if expanded >= remaining and status == 'timeout':
            status, reasons = 'search_budget_exhausted', ('expansion_budget',)
        axes = candidate.clipped_axes if not candidate.path else ()
        if (status in ('complete', 'scope_too_small', 'no_known_route', 'no_route_within_complete_scope')
                and (candidate.boundary is not None or not candidate.path)
                and axes and _grow_scope(bounds, axes) != bounds):
            status, reasons = 'scope_expand', ('reached_scope_boundary',)
        route, dependencies, groups = self._candidate_geometry(
            real, task, candidate, start, body_entry=body_entry, planned_mining=planned_mining)
        prefix_status, prefix_missing = QueryStatus.FEASIBLE.value, ()
        if route:
            origin_deps.update(candidate.path[0].dependencies)
            if (not dependencies and candidate.boundary is None
                    and candidate.planned_placement is None and planned_mining is None):
                origin_deps.update(goal.dependencies)
                route = (origin_point, SearchPoint(task.goal_position, face_id(goal.node_id)))
                connection = query_standable_connection(real, goal,
                    task.goal_position, task.body.position, standing_query=query)
                origin_deps.update(connection.dependencies)
                prefix_status, prefix_missing = connection.status.value, connection.missing_cells
        missing = set(start_missing)
        if not route and goal is None:
            missing.update(goal_query.missing_cells)
        if candidate.information_need is not None:
            missing.update(blocker.position for blocker in candidate.information_need.blockers)
        return self._result(task, real, bounds, status,
            reasons=reasons, route=route, dependencies=dependencies, groups=groups,
            origin=origin_deps if route else (), start_missing=start_missing, missing=missing,
            metrics=(*metrics(), *self.standing_search.stats.items(), ("clipped_axes", axes),
                ("astar_calls", 1 + candidate.joint_rejections), *exploration_stats,
                ("continuation", candidate.continuation),
                ("continuation_facts", candidate.continuation_facts),
                ("blocked_facts", candidate.blocked_facts),
                ("joint_validation_ns", candidate.joint_validation_ns),
                ("joint_research_ns", candidate.joint_research_ns),
                ("route_cost_ticks", candidate.total_cost_ticks),
                ("planning_cost_ticks", candidate.selection_score)), started=started,
            prefix_proof_status=prefix_status, prefix_proof_missing=prefix_missing,
            terminal=candidate.boundary, planned_placement=candidate.planned_placement,
            planned_mining=planned_mining)


    def _standing_candidate(self, world, request, candidate):
        search = self.standing_search
        if not candidate.segments:
            return candidate
        return straighten_candidate(candidate, request, world, standing_query=search.query,
            line_query=search.probe, resample=search.rebuild, anchor=len(candidate.path) - 1)



# Spawn transport. The client owns request/coalescing state; this class owns IPC.


def _pack_fact_delta(values):
    geometries = []
    geometry_ids = {}
    facts = []
    fact_ids = {}
    rows = []
    for position, value in values.items():
        knowledge, geometry = value
        index = -1
        if geometry is not None:
            index = geometry_ids.get(geometry)
            if index is None:
                index = len(geometries)
                geometry_ids[geometry] = index
                geometries.append(geometry)
        encoded = (knowledge, index)
        fact_index = fact_ids.get(encoded)
        if fact_index is None:
            fact_index = len(facts)
            fact_ids[encoded] = fact_index
            facts.append(encoded)
        rows.append((position, fact_index))
    return tuple(geometries), tuple(facts), tuple(rows)


def _unpack_fact_delta(value, stamp):
    geometries, values, rows = value
    decoded = tuple(decode_fact((knowledge, None if index < 0 else geometries[index]), stamp)
                    for knowledge, index in values)
    return {position: decoded[index] for position, index in rows}


def _exploration_search_process(pipe):
    facts = {}
    engine = ExplorationSearchEngine()
    try:
        pipe.send_bytes(_pickle.dumps(('ready', time.perf_counter_ns()), protocol=5))
        while True:
            raw = pipe.recv_bytes()
            received_ns = time.perf_counter_ns()
            message = _pickle.loads(raw)
            kind = message['kind']
            if kind == 'close':
                return
            if kind == 'release' or message.get('reset'):
                facts.clear()
                engine = ExplorationSearchEngine()
            if kind == 'release':
                continue
            updates = _unpack_fact_delta(message['facts'], message['stamp'])
            facts.update(updates)
            for position in message['forgotten']:
                facts.pop(position, None)
            if kind == 'initial':
                continue
            task = message['task']
            engine.advance_facts(task, updates, message['forgotten'])
            started_ns = time.perf_counter_ns()
            world = WorldView.detached(
                WorldSessionId(task.identity.world_session), task.version, task.version, facts)
            result = engine.search(world, task)
            finished_ns = time.perf_counter_ns()
            result = replace(result, worker_started_ns=started_ns,
                             worker_finished_ns=finished_ns)
            response = {'kind': 'result', 'result': result.to_wire(),
                        'worker_received_ns': received_ns}
            pipe.send_bytes(_pickle.dumps(response, protocol=5))
    except EOFError:
        return
    except BaseException:
        try:
            pipe.send_bytes(_pickle.dumps({'kind': 'error', 'error': _traceback.format_exc()},
                                         protocol=5))
        except (EOFError, OSError):
            pass
    finally:
        pipe.close()


class ExplorationSearchWorker:
    """One host-owned spawn process, with a fresh snapshot for each binding.

    Snapshot extraction and wire encoding belong to the caller's thread. Results
    decode to geometry/fact values, without constructing world or proof objects.
    """

    def __init__(self):
        self._process = None
        self._pipe = None
        self._ready = False
        self._closed = False
        self._busy = False
        self._expected_result = None
        self._initial = None
        self._results = _deque()
        self._facts = {}
        self._changed = {}
        self._forgotten = set()
        self._scope = None
        self._session = None
        self._revision = None
        self._task = None
        self._reset = False
        self._parts = {}
        self.wire_events = []
        self.launch_ns = 0
        self.ready_ns = 0

    def _add_time(self, name, started):
        self._parts[name] = self._parts.get(name, 0) + time.perf_counter_ns() - started

    def take_timings(self):
        values, self._parts = self._parts, {}
        return values

    def start(self):
        """Launch the process independently of any search task."""
        if self._closed:
            raise ContractViolation('exploration worker is closed')
        if self._process is not None:
            return
        context = _mp.get_context('spawn')
        parent, child = context.Pipe(duplex=True)
        process = context.Process(target=_exploration_search_process, args=(child,), daemon=True)
        self.launch_ns = time.perf_counter_ns()
        try:
            process.start()
        except BaseException:
            parent.close()
            raise
        finally:
            child.close()
        self._pipe = parent
        self._process = process

    def bind(self, world, task):
        if self._task is not None:
            raise ContractViolation('exploration worker is already bound')
        self.start()
        self.wire_events.clear()
        self._task = task
        self.observe_world(world)
        started = time.perf_counter_ns()
        self._initial = _pickle.dumps({
            'kind': 'initial', 'reset': True, 'stamp': task.body.stamp,
            'facts': _pack_fact_delta(self._facts), 'forgotten': (),
        }, protocol=5)
        self._add_time('initial_encode_ns', started)
        self._changed.clear()
        self._forgotten.clear()
        self._reset = False

    @staticmethod
    def _inside(position, bounds):
        x, y, z = position
        return (bounds.min_x <= x <= bounds.max_x
                and bounds.min_z <= z <= bounds.max_z
                and bounds.min_feet_y - 1 - COLLISION_OWNER_BELOW_REACH_CELLS <= y
                <= bounds.max_feet_y + 1 + bounds.extra_top_clearance_cells)

    def _expand_scope(self, task):
        previous = self._scope
        self._scope = planning_bounds(task)
        return self._scope != previous

    @property
    def observed_facts(self):
        """Last observed encoded values, before applying the next view delta."""
        return MappingProxyType(self._facts)

    def observe_world(self, world, changed_cells=None):
        if self._task is None:
            raise ContractViolation('bind exploration worker before observing facts')
        started = time.perf_counter_ns()
        session = world.session.value
        reset = self._session != session
        if reset:
            self._session = session
            self._facts.clear()
            self._changed.clear()
            self._forgotten.clear()
            self._scope = None
            self._revision = None
            self._reset = True
        previous = self._scope
        scope_changed = self._expand_scope(self._task)
        if (scope_changed and previous is not None
                and _scope_difference(_fact_scope(previous), _fact_scope(self._scope))):
            # Scope eviction only changes the worker snapshot, not world truth.
            removed = tuple(p for p in self._facts if not self._inside(p, self._scope))
            for position in removed:
                del self._facts[position]
                self._changed.pop(position, None)
                self._forgotten.add(position)
        positions = changed_cells
        if positions is None and self._revision is not None:
            positions = world.changes_since(self._revision)
        if reset or positions is None:
            current = {p: fact_value(f) for p, f in world.known_cells(_fact_scope(self._scope))}
            positions = set(current) | set(self._facts)
        else:
            positions = {p for p in positions if self._inside(p, self._scope)}
            current = {p: fact_value(world.cell(p)) for p in positions}
            for part in _scope_difference(_fact_scope(self._scope),
                                          None if previous is None else _fact_scope(previous)):
                for position, fact in world.known_cells(part):
                    positions.add(position)
                    current[position] = fact_value(fact)
        changed = []
        unknown = ('unknown', None)
        for position in positions:
            value = current.get(position, unknown)
            before = self._facts.get(position, unknown)
            if value == before:
                continue
            changed.append(position)
            if value[0] == CellKnowledge.UNKNOWN.value:
                self._facts.pop(position, None)
                self._changed.pop(position, None)
                self._forgotten.add(position)
            else:
                self._facts[position] = value
                self._changed[position] = value
                self._forgotten.discard(position)
        self._revision = world.geometry_revision
        self._add_time('delta_extract_ns', started)
        return tuple(changed)

    def _receive(self):
        if self._pipe is None or self._closed:
            return
        while self._pipe.poll():
            started = time.perf_counter_ns()
            raw = self._pipe.recv_bytes()
            received_ns = time.perf_counter_ns()
            message = _pickle.loads(raw)
            if type(message) is tuple and message[0] == 'ready':
                self._ready = True
                self.ready_ns = received_ns
            elif message['kind'] == 'result':
                self._busy = False
                if self._expected_result is not None:
                    result = SearchResult.from_wire(message['result'])
                    if (result.identity, result.sequence) == self._expected_result:
                        self._expected_result = None
                        self._results.append(replace(result, received_ns=received_ns))
                        self.wire_events.append({'kind': 'result', 'sequence': result.sequence,
                                                 'bytes': len(raw), 'received_ns': received_ns,
                                                 'worker_received_ns': message['worker_received_ns']})
            else:
                raise RuntimeError(message.get('error', 'exploration worker protocol error'))
            self._add_time('result_decode_ns', started)
        if not self._process.is_alive() and not self._closed:
            raise RuntimeError('exploration search worker exited')
        # A released task may still be writing a result. Drain it before
        # sending the next snapshot over the same pipe.
        if self._ready and not self._busy and self._initial is not None:
            sending = time.perf_counter_ns()
            self._pipe.send_bytes(self._initial)
            self.wire_events.append({'kind': 'initial', 'bytes': len(self._initial),
                                     'sent_ns': sending})
            self._initial = None
            self._add_time('initial_send_ns', sending)

    @property
    def ready(self):
        self._receive()
        return self._ready

    def submit(self, task, world, changed_cells=None):
        if self._closed:
            raise ContractViolation('exploration worker is closed')
        if self._task is None or not self.ready or self._busy:
            return False
        self._task = task
        self.observe_world(world, changed_cells)
        started = time.perf_counter_ns()
        changes = _pack_fact_delta(self._changed)
        forgotten = tuple(self._forgotten)
        raw = _pickle.dumps({'kind': 'search', 'reset': self._reset, 'task': task,
                             'stamp': task.body.stamp, 'facts': changes,
                             'forgotten': forgotten}, protocol=5)
        self._add_time('request_encode_ns', started)
        started = time.perf_counter_ns()
        self._pipe.send_bytes(raw)
        self._add_time('request_send_ns', started)
        self.wire_events.append({'kind': 'search', 'sequence': task.sequence,
                                 'bytes': len(raw), 'changed': len(self._changed),
                                 'forgotten': len(forgotten), 'submitted_ns': task.submitted_ns})
        self._changed.clear()
        self._forgotten.clear()
        self._reset = False
        self._busy = True
        self._expected_result = (task.identity, task.sequence)
        return True

    def poll(self):
        self._receive()
        return self._results.popleft() if self._results else None

    def _clear_task(self):
        self._expected_result = None
        self._initial = None
        self._results.clear()
        self._facts.clear()
        self._changed.clear()
        self._forgotten.clear()
        self._scope = None
        self._session = None
        self._revision = None
        self._task = None
        self._reset = False
        self._parts.clear()

    def release(self):
        """Discard one binding while retaining the process for the next task."""
        if self._task is None:
            return
        self._clear_task()
        try:
            self._pipe.send_bytes(_pickle.dumps({'kind': 'release'}, protocol=5))
        except (EOFError, OSError):
            pass

    def close(self):
        if self._closed:
            return
        self._closed = True
        if self._process is not None:
            if self._process.is_alive() and self._pipe is not None:
                try:
                    self._pipe.send_bytes(_pickle.dumps({'kind': 'close'}, protocol=5))
                except (BrokenPipeError, EOFError, OSError):
                    pass
                self._process.join(.2)
            if self._process.is_alive():
                self._process.terminate()
                self._process.join(2)
            self._pipe.close()
        self._clear_task()

# Main-thread state belongs to this client; physics and search stay in the worker.


@dataclass(frozen=True, slots=True)
class ExplorationSearchView:
    status: str = 'idle'
    reasons: tuple = ()
    prefix_points: tuple = ()
    route: tuple = ()
    questions: tuple = ()
    all_known: bool = False
    route_bounds: tuple = ()
    start_missing: tuple = ()
    missing: tuple = ()
    prefix_boundary: int = 0
    valid_boundary: int = 0
    suffix_valid: bool = True
    sequence: int = 0
    pending: bool = False
    direct: bool = False
    prefix_faces: tuple[SearchFace, ...] = ()
    remaining_prefix_blocks: float = 0.0
    strict_legs: tuple[StrictAdviceLeg, ...] = ()
    traversal_groups: tuple[tuple[int, int], ...] = ()
    question_action: StrictLegKey | None = None
    planned_placement: tuple | None = None
    planned_mining: tuple | None = None


def _search_client_unknown(value):
    return value[0] == 'unknown'


def _fulfils_hypothesis(expected, fact, value, ground_profile, action_materials=()):
    """Check an observed fact against an unresolved search assumption."""
    if expected != _HYPOTHETICAL_SUPPORT_VALUE or ground_profile is None:
        return value == expected
    if (fact.knowledge is not CellKnowledge.BLOCK
            or value[1][1:] != expected[1][1:]
            or not ground_profile.allows_support(fact.block)):
        return False
    if (ground_profile.motion_catalog is None
            and not default_block_motion_catalog().allows_support(fact.block, ORDINARY_GROUND_MODEL_ID)):
        return False
    return all(fact.block.material_key in allowed for allowed in action_materials)


def _matches_real_dependency(expected, fact, value):
    if expected == _THIN_SNOW_FLOOR_VALUE:
        return fact.knowledge is CellKnowledge.UNKNOWN or matches_nominal_snow_floor(fact)
    return value == expected


def _action_support_requirements(legs, profiles):
    if not any(leg.action is not None for leg in legs):
        return {}
    materials_by_profile = {profile.profile_id: profile.support_materials
                            for profile in profiles.all_profiles()
                            if hasattr(profile, 'support_materials')}
    requirements = {}
    for leg in legs:
        allowed = None if leg.action is None else materials_by_profile.get(leg.action[1])
        if allowed:
            for dependency in leg.synthetic_dependencies:
                requirements.setdefault(dependency.position, set()).add(allowed)
    return requirements


def _search_client_inside(position, bounds):
    if not bounds:
        return True
    x, y, z = position
    # Wire bounds follow KnownMapBounds field order, including optional metadata.
    return (bounds[0] <= x <= bounds[1]
            and bounds[2] - 1 - COLLISION_OWNER_BELOW_REACH_CELLS <= y
            <= bounds[3] + 1 + (bounds[7] if len(bounds) > 7 else 0)
            and bounds[4] <= z <= bounds[5])


class ExplorationSearchClient:
    """Coalesce one search, validate facts, and advance an advisory known prefix.

    bind attaches to a search worker. observe supplies the newest body and world;
    Body displacement and navigation rejections are explicit caller events.
    No checkpoint queue or physical admission decision is kept here.
    """

    _complete = frozenset(('complete', 'no_graph_search_needed'))
    _wait = frozenset(('no_route_within_complete_scope', 'scope_too_small',
                       'unsupported', 'no_known_route', 'timeout_exhausted'))

    def __init__(self, worker=None, *, clock_ns=None):
        self.worker = worker
        self._owns_worker = worker is None
        self._clock = clock_ns or time.perf_counter_ns
        self._closed = False
        self._bound = False
        self._identity = None
        self._world = None
        self._latest = None
        self._sequence = 0
        self._version = 0
        self._inflight = None
        self._inflight_changes = set()
        self._pending_task = None
        self._pending_reasons = []
        self._awaiting_grounded_start = False
        self._external = {}
        self._basis_epoch = 0
        self._submitted_epoch = 0
        self._hypothetical_version = 0
        self._submitted_hypothetical_version = 0
        self._waiting_hypothetical_version = 0
        self._planning_facts = {}
        self._scope_task = None
        self._observed_revision = None
        self._search_bounds = ()
        self._search_session = None
        self._route_content = None
        self._route_content_id = 0
        self._prefix_projection = RouteProjection()
        self._dependency_revision = 0
        self._information_revision = 0
        self._dependency_values = {}
        self._external_revision = 0
        self._external_stamps = {}
        self._timeouts = 0
        self._waiting = None
        self._waiting_start_position = None
        self._route = None
        self._route_ground_profile = None
        self._route_action_support = {}
        self._dependencies = {}
        self._cell_groups = {}
        self._synthetic_groups = {}
        self._first_leg = {}
        self._leg_groups = ()
        self._group_indices = {}
        self._group_remaining = []
        self._origin_cells = set()
        self._origin_unconfirmed = set()
        self._origin_mismatched = set()
        self._confirmed = set()
        self._mismatched = set()
        self._groups = ()
        self._invalid_from = None
        self._suffix_valid = True
        self._prefix_boundary = 0
        self._valid_boundary = 0
        self._short_stamp = None
        self._status = 'idle'
        self._reasons = ()
        self._view = ExplorationSearchView()
        self._reset_faces()
        self.last_parts_ns = {}
        self.diagnostics = dict(submitted=0, completed=0, adopted=0, rejected=0,
                                coalesced=0, requests=[], rejections=[], advances=[],
                                hypothetical_fallbacks=0, hypothetical_fallback_ns=0)

    @property
    def view(self):
        return self._view

    @property
    def inflight(self):
        return self._inflight

    @property
    def pending(self):
        return self._inflight is not None or self._pending_task is not None

    @property
    def ready(self):
        return self._bound and not self._closed and bool(self.worker.ready)

    def bind(self, world, task):
        if self._closed:
            raise RuntimeError('exploration search client is closed')
        if self._bound:
            raise RuntimeError('exploration search client is already bound')
        if task.identity.world_session != world.session.value:
            raise ValueError('exploration task belongs to another world session')
        if self.worker is None:
            self.worker = ExplorationSearchWorker()
        before_bind = self._clock()
        self.worker.bind(world, task)
        self.last_parts_ns = dict(bind_ns=self._clock() - before_bind)
        self._bound = True
        self._identity = task.identity
        self._world = world
        self._observed_revision = world.geometry_revision
        self._latest = task
        self._queue(('no_route',))
        self._flush()
        self._collect_transport_timings()
        self._publish()
        return self._view

    def body_displaced(self):
        self._mark_external('body_displaced')

    def route_rejected(self, reason):
        self._mark_external(reason)

    def needs_route_extension(self):
        if not self.pending:
            self._mark_external('no_route')

    def _mark_external(self, reason):
        if self._closed:
            raise RuntimeError('exploration search client is closed')
        self._external[reason] = None

    def close(self):
        if self._closed:
            return
        self._closed = True
        self._pending_task = None
        self._pending_reasons.clear()
        self._inflight = None
        if self.worker is not None and self._owns_worker:
            self.worker.close()
        elif self._bound:
            self.worker.release()
        self._status = 'closed'
        self._view = ExplorationSearchView(status=self._status)

    def observe(self, world, task, changed_cells=None):
        if self._closed:
            raise RuntimeError('exploration search client is closed')
        if not self._bound:
            return self.bind(world, task)
        if task.identity.world_session != world.session.value:
            raise ValueError('exploration task belongs to another world session')
        self.last_parts_ns = dict(world_observation_ns=0, hypothetical_validation_ns=0, dependency_validation_ns=0, prefix_advance_ns=0, admission_ns=0, transport_submit_ns=0, poll_ns=0, view_ns=0)
        old_identity = self._identity
        previous_scope_key = _scope_key(self._latest)
        scope_key = _scope_key(task)
        if scope_key != previous_scope_key:
            self._scope_task = None
        self._latest = task
        before_world = self._clock()
        previous_revision = self._observed_revision
        changes = self.worker.observe_world(world, changed_cells)
        self._world = world
        self.last_parts_ns['world_observation_ns'] = self._clock() - before_world
        if changes is None:
            changes = changed_cells
        if changes is None:
            changes = tuple(self._dependencies)
        changes = set(changes)
        before_hypothetical = self._clock()
        planning_changed = self._advance_scope_facts(world, changes)
        self.last_parts_ns['hypothetical_validation_ns'] = self._clock() - before_hypothetical
        self._observed_revision = world.geometry_revision
        if changes or old_identity.world_session != task.identity.world_session:
            self._version += 1
        if self._inflight is not None:
            self._inflight_changes.update(changes)
        reasons = []
        if scope_key[2] != previous_scope_key[2] and task.identity.goal == old_identity.goal:
            self._retire_route()
            self._waiting = None
            self._waiting_start_position = None
            self._timeouts = 0
            self._status, self._reasons = 'idle', ()
            reasons.append('goal_changed')
        if task.identity != old_identity:
            for name, reason in (('goal', 'goal_changed'), ('intent', 'intent_changed'),
                                 ('excluded', 'excluded_changed'),
                                 ('world_session', 'world_session_changed'),
                                 ('enabled_actions', 'enabled_actions_changed')):
                if getattr(old_identity, name) != getattr(task.identity, name):
                    reasons.append(reason)
            self._identity = task.identity
            self._retire_route()
            self._status, self._reasons = 'idle', ()
            self._waiting = None
            self._waiting_start_position = None
            self._timeouts = 0
        if self._route is not None:
            route_changes = changes
            if self._route.bounds and self._route.bounds != self._search_bounds:
                # The incumbent can extend beyond a reset transport scope.
                positions = changed_cells if changed_cells is not None else world.changes_since(previous_revision)
                if positions is None:
                    positions = self._dependencies.keys() | self._face_dependencies.keys()
                route_changes = changes | {p for p in positions
                    if p in self._dependencies or p in self._face_dependencies}
            reasons.extend(self._refresh(route_changes))
            if self._boundary_changed(self._route, changes):
                self._information_revision += 1
                reasons.append('missing_information_known')
            elif planning_changed:
                reasons.append('scope_facts_changed')
        if self._waiting is not None:
            scope_change = self._hypothetical_version != self._waiting_hypothetical_version
            missing_known = (self._waiting.status == 'no_known_route'
                             and any(p in changes and not _search_client_unknown(fact_value(world.cell(p)))
                                     for p in (*self._waiting.missing, *self._waiting.start_missing)))
            start_moved = self._waiting_start_moved(task.body)
            if missing_known or scope_change or start_moved:
                if missing_known:
                    self._information_revision += 1
                reasons.append('missing_information_known' if missing_known
                               else 'start_surface_moved' if start_moved else 'scope_facts_changed')
                self._waiting = None
                self._waiting_start_position = None
                self._timeouts = 0
                self._status, self._reasons = ((self._route.status, self._route.reasons)
                    if self._route is not None else ('idle', ()))
        for reason in self._external:
            stamp = (self._identity, self._event_body_basis(task.body), self._route_content_id,
                     self._prefix_boundary, self._dependency_revision)
            if self._external_stamps.get(reason) != stamp:
                self._external_stamps[reason] = stamp
                self._external_revision += 1
                reasons.append(reason)
        self._external.clear()
        if reasons:
            self._queue(reasons)
        if self._pending_task is not None:
            self._pending_task = task
        before_receive = self._clock()
        self._receive()
        self.last_parts_ns['admission_ns'] += self._clock() - before_receive - self.last_parts_ns['poll_ns']
        if self._route is None and self._waiting is None and self._inflight is None and self._pending_task is None:
            self._queue(('no_route',))
        before_projection = self._clock()
        prefix = self._prefix_points()
        remaining = self._remaining_prefix(prefix, task.body.position)
        self.last_parts_ns['prefix_projection_ns'] = self._clock() - before_projection
        self._short_prefix(remaining)
        self._cancel_obsolete_short(remaining)
        self._flush()
        self._collect_transport_timings()
        self._publish(prefix, remaining)
        return self._view

    def _waiting_start_moved(self, body) -> bool:
        return (self._waiting is not None
                and 'start_surface_missing' in self._waiting.reasons
                and self._waiting_start_position is not None
                and math.dist(body.position, self._waiting_start_position) >= .25)

    @staticmethod
    def _event_body_basis(body):
        # BodyState's physical/resource fields are evidence; observation and
        # movement counters alone do not change an explicit event's basis.
        names = getattr(type(body), '__dataclass_fields__', None)
        if names is None:
            names = vars(body)
        bookkeeping = {'session', 'sequence_id', 'stamp', 'movement_tick_id'}
        return tuple((name, getattr(body, name)) for name in names if name not in bookkeeping)

    def _set_planning_facts(self, result):
        metrics = dict(result.metrics)
        self._planning_facts = {p:(value,False) for p,value in metrics.get('continuation_facts',())}
        for p,value in metrics.get('blocked_facts',()):
            self._planning_facts[p] = (value,True)
        if result.planned_placement is not None and self._world is not None:
            for p in result.planned_placement[8]:
                self._planning_facts[p] = (fact_value(self._world.cell(p)), True)
        if result.planned_mining is not None and self._world is not None:
            for p in result.planned_mining[6]:
                self._planning_facts[p] = (fact_value(self._world.cell(p)), True)
        for p,_ in result.questions:
            self._planning_facts.pop(p,None)

    def _advance_scope_facts(self, world, changes):
        if self._search_session != world.session.value or not self._planning_facts:
            return False
        changed = False
        for position in changes & self._planning_facts.keys():
            expected, blocked = self._planning_facts[position]
            fact = world.cell(position)
            actual = fact_value(fact)
            if blocked:
                mismatch = actual != expected
            else:
                mismatch = (fact.knowledge is not CellKnowledge.UNKNOWN
                    and not _fulfils_hypothesis(expected,fact,actual,self._latest.ground_profile))
            if mismatch:
                if (self._route is not None and self._route.planned_mining is not None
                        and position in self._route.planned_mining[6]):
                    self._suffix_valid = False
                del self._planning_facts[position]
                changed = True
        if changed:
            self._hypothetical_version += 1
        return changed

    def _collect_transport_timings(self):
        if hasattr(self.worker, 'take_timings'):
            for name, elapsed in self.worker.take_timings().items():
                self.last_parts_ns[name] = self.last_parts_ns.get(name, 0) + elapsed

    def _cancel_obsolete_short(self, remaining):
        if self._pending_reasons != ['short_prefix']:
            return
        needed = (self._route is not None and self._waiting is None and not self._all_known()
                  and remaining < 12.0)
        if not needed:
            self._pending_task = None
            self._pending_reasons.clear()

    def _retire_route(self):
        self._prefix_projection.set_points(())
        self._route = None
        self._route_ground_profile = None
        self._route_action_support.clear()
        self._route_content = None
        self._dependency_values.clear()
        self._dependencies.clear()
        self._cell_groups.clear()
        self._synthetic_groups.clear()
        self._first_leg.clear()
        self._leg_groups = ()
        self._group_indices.clear()
        self._group_remaining.clear()
        self._origin_cells.clear()
        self._origin_unconfirmed.clear()
        self._origin_mismatched.clear()
        self._confirmed.clear()
        self._mismatched.clear()
        self._groups = ()
        self._prefix_boundary = self._valid_boundary = 0
        self._invalid_from = None
        self._suffix_valid = True
        self._short_stamp = None
        self._reset_faces()

    def _queue(self, reasons):
        if self._pending_task is not None and any(reason not in self._pending_reasons for reason in reasons):
            self.diagnostics['coalesced'] += 1
        self._pending_task = self._latest
        for reason in reasons:
            if reason not in self._pending_reasons:
                self._pending_reasons.append(reason)
        if any(reason not in ('no_route', 'short_prefix', 'timeout_retry') for reason in reasons):
            self._basis_epoch += 1

    def _flush(self):
        if self._closed or self._inflight is not None or self._pending_task is None or not self.ready:
            return
        if self._awaiting_grounded_start and not self._pending_task.body.is_on_ground:
            return
        sequence = self._sequence + 1
        scoped = _scope_for_task(self._pending_task, self._scope_task)
        task = replace(scoped, sequence=sequence, version=self._version,
                               submitted_ns=self._clock())
        before_submit = self._clock()
        accepted = self.worker.submit(task, self._world)
        self.last_parts_ns['transport_submit_ns'] = self.last_parts_ns.get('transport_submit_ns', 0) + self._clock() - before_submit
        if not accepted:
            return
        self._awaiting_grounded_start = False
        self._sequence = sequence
        self._inflight = task
        self._scope_task = task
        self._submitted_epoch = self._basis_epoch
        self._submitted_hypothetical_version = self._hypothetical_version
        self._search_bounds = _bounds_value(planning_bounds(task))
        self._search_session = task.identity.world_session
        self._inflight_changes.clear()
        self.diagnostics['submitted'] += 1
        self.diagnostics['requests'].append(dict(sequence=sequence, version=self._version,
            identity=task.identity, triggers=tuple(self._pending_reasons),
            basis=dict(hypothetical_version=self._hypothetical_version,
                       route_content_id=self._route_content_id, prefix_boundary=self._prefix_boundary,
                       dependency_revision=self._dependency_revision, information_revision=self._information_revision,
                       external_revision=self._external_revision, timeout_attempt=self._timeouts,
                       feet_layer=math.floor(task.body.position[1]),
                       bounds=self._search_bounds),
            submitted_ns=task.submitted_ns, worker_started_ns=None,
            worker_finished_ns=None, received_ns=None, adopted_ns=None,
            rejected=None))
        self._pending_task = None
        self._pending_reasons.clear()

    def _record(self, result, received, *, rejection=None, adopted=None):
        record = next((r for r in reversed(self.diagnostics['requests']) if r['sequence'] == result.sequence), None)
        if record is not None:
            record.update(worker_started_ns=result.worker_started_ns,
                          worker_finished_ns=result.worker_finished_ns,
                          received_ns=received, adopted_ns=adopted,
                          rejected=rejection)
        if rejection is not None:
            self.diagnostics['rejected'] += 1
            self.diagnostics['rejections'].append(dict(sequence=result.sequence,
                reason=rejection, received_ns=received))

    def _receive(self):
        before_poll = self._clock()
        result = self.worker.poll()
        self.last_parts_ns['poll_ns'] = self.last_parts_ns.get('poll_ns', 0) + self._clock() - before_poll
        if result is None:
            return
        received = result.received_ns or self._clock()
        self.diagnostics['completed'] += 1
        if self._inflight is None or result.sequence != self._inflight.sequence:
            self._record(result, received, rejection='request_sequence_changed')
            return
        flight = self._inflight
        flight_changes = set(self._inflight_changes)
        self._inflight = None
        self._inflight_changes.clear()
        if result.identity != self._identity:
            self._record(result, received, rejection='request_identity_changed')
            return
        if (result.version == flight.version and result.reasons == ('start_surface_missing',)
                and not flight.body.is_on_ground):
            # This reply describes the submitted pose, even if the latest body
            # has already landed.
            self._awaiting_grounded_start = True
            self._timeouts = 0
            self._queue(('grounded_start_required',))
            self._record(result, received, rejection='airborne_start_missing')
            return
        if self._scope_task is not flight:
            self._record(result, received, rejection='request_scope_context_changed')
            return
        if result.version != flight.version:
            self._record(result, received, rejection='request_version_changed')
            self._queue(('request_version_changed',))
            return
        if result.status == 'scope_expand':
            metrics = dict(result.metrics)
            spent = metrics['expanded_nodes'] + metrics.get('target_boundary_expanded', 0)
            self._scope_task = replace(flight, scope_bounds=_grow_scope(planning_bounds(flight), metrics.get("clipped_axes", ("xz",))),
                scope_expansions=flight.scope_expansions + 1,
                spent_expansions=flight.spent_expansions + spent)
            self._record(result, received)
            self._queue(('scope_expanded',))
            return
        self._scope_task = replace(flight, scope_expansions=0, spent_expansions=0)
        self._set_planning_facts(result)
        result_basis_changed = self._advance_scope_facts(self._world, flight_changes)
        if result.status in ('timeout', 'search_budget_exhausted'):
            self._record(result, received)
            if (self._basis_epoch != self._submitted_epoch
                    or self._hypothetical_version != self._submitted_hypothetical_version):
                self._timeouts = 0
                self._queue(('timeout_retry',))
                return
            self._timeouts += 1
            if self._timeouts <= 2:
                self._status = result.status
                self._reasons = result.reasons
                self._queue(('timeout_retry',))
            else:
                self._status = 'timeout_exhausted'
                self._reasons = result.reasons
                self._waiting = replace(result, status='timeout_exhausted')
                self._waiting_hypothetical_version = self._hypothetical_version
                self._waiting_start_position = None
            return
        self._timeouts = 0
        if result.status not in self._complete:
            self._retire_route()
            self._waiting = result
            self._waiting_hypothetical_version = self._submitted_hypothetical_version
            self._waiting_start_position = (
                flight.body.position if 'start_surface_missing' in result.reasons else None
            )
            self._status, self._reasons = result.status, result.reasons
            self._record(result, received, adopted=self._clock())
            missing_known = (result.status == 'no_known_route' and any(p in flight_changes
                and not _search_client_unknown(fact_value(self._world.cell(p)))
                for p in (*result.missing, *result.start_missing)))
            start_moved = self._latest is not None and self._waiting_start_moved(self._latest.body)
            if (self._hypothetical_version != self._submitted_hypothetical_version
                    or missing_known or start_moved):
                if missing_known:
                    self._information_revision += 1
                self._waiting = None
                self._waiting_start_position = None
                self._status, self._reasons = 'idle', ()
                self._queue(('missing_information_known' if missing_known
                             else 'start_surface_moved' if start_moved else 'scope_facts_changed',))
            return
        action_support = _action_support_requirements(result.legs, flight.action_profiles)
        prefix_real = {dep.position: dep.value for dep in result.origin_real_dependencies}
        prefix_synthetic = {}
        for leg in result.legs[:result.prefix_boundary]:
            prefix_real.update((dep.position, dep.value) for dep in leg.real_dependencies)
            prefix_synthetic.update((dep.position, dep.value) for dep in leg.synthetic_dependencies)
        changed_prefix = False
        for position in flight_changes:
            if position in prefix_real:
                fact = self._world.cell(position)
                changed_prefix |= not _matches_real_dependency(prefix_real[position], fact, fact_value(fact))
            elif position in prefix_synthetic:
                fact = self._world.cell(position)
                changed_prefix |= not _fulfils_hypothesis(
                    prefix_synthetic[position], fact, fact_value(fact), flight.ground_profile,
                    action_support.get(position, ()))
        if changed_prefix:
            self._dependency_revision += 1
            self._record(result, received, rejection='known_prefix_changed')
            self._queue(('prefix_changed_inflight',))
            return
        if result.planned_mining is not None and flight_changes.intersection(result.planned_mining[6]):
            self._record(result, received, rejection='mining_dependencies_changed')
            self._queue(('mining_dependencies_changed',))
            return
        self._waiting = None
        self._waiting_start_position = None
        content = (result.route, tuple((leg.start, leg.end, leg.geometry, leg.action)
                                     for leg in result.legs), result.groups, result.questions,
                   result.planned_mining)
        if content != self._route_content:
            self._route_content = content
            self._route_content_id += 1
        self._route = result
        self._route_ground_profile = flight.ground_profile
        self._route_action_support = action_support
        self._status, self._reasons = result.status, result.reasons
        self._index_dependencies(result)
        self._confirmed = set()
        self._mismatched = set()
        self._prefix_boundary = result.prefix_boundary
        self._valid_boundary = len(result.legs)
        self._invalid_from = None
        self._suffix_valid = True
        changed = self._refresh(flight_changes, adopting=True)
        self.diagnostics['adopted'] += 1
        self._record(result, received, adopted=self._clock())
        boundary_changed = self._boundary_changed(result, flight_changes)
        if boundary_changed:
            self._information_revision += 1
        if changed or boundary_changed or result_basis_changed:
            self._queue(('missing_information_known' if boundary_changed else
                         'scope_facts_changed' if result_basis_changed else 'suffix_changed_inflight',))

    @staticmethod
    def _partition(result):
        owners = {group.first_leg: group.end_leg for group in result.groups}
        groups = []
        index = 0
        while index < len(result.legs):
            end = owners.get(index, index + 1)
            if not index < end <= len(result.legs):
                raise ValueError('ground proof group is outside its route')
            if any(index < first < end for first in owners):
                raise ValueError('ground proof groups overlap')
            groups.append((index, end))
            index = end
        return tuple(groups)

    def _group_start(self, index):
        return self._groups[self._leg_groups[index]][0] if 0 <= index < len(self._leg_groups) else index

    def _index_dependencies(self, result):
        """Build the route's reverse fact index once, at result adoption."""
        self._dependencies = {}
        self._dependency_values = {}
        self._cell_groups = {}
        self._synthetic_groups = {}
        self._first_leg = {}
        self._groups = self._partition(result)
        self._group_indices = {first: index for index, (first, _) in enumerate(self._groups)}
        self._leg_groups = tuple(index for index, (first, end) in enumerate(self._groups)
                                 for _ in range(first, end))
        self._origin_cells = {dep.position for dep in (*result.origin_real_dependencies,
                                                       *result.origin_synthetic_dependencies)}
        self._origin_unconfirmed = {dep.position for dep in result.origin_synthetic_dependencies}
        self._origin_mismatched = set()
        for dependency in result.origin_real_dependencies:
            self._dependencies[dependency.position] = (dependency.value, False)
        for dependency in result.origin_synthetic_dependencies:
            self._dependencies.setdefault(dependency.position, (dependency.value, True))
        remaining = [set() for _ in self._groups]
        for index, leg in enumerate(result.legs):
            group = self._leg_groups[index]
            for dependency in (*leg.real_dependencies, *leg.synthetic_dependencies):
                position = dependency.position
                self._first_leg.setdefault(position, index)
                self._cell_groups.setdefault(position, set()).add(group)
            for dependency in leg.real_dependencies:
                self._dependencies[dependency.position] = (dependency.value, False)
            for dependency in leg.synthetic_dependencies:
                self._dependencies.setdefault(dependency.position, (dependency.value, True))
                remaining[group].add(dependency.position)
                self._synthetic_groups.setdefault(dependency.position, set()).add(group)
        self._group_remaining = [len(positions) for positions in remaining]
        self._index_faces(result)

    def _reset_faces(self):
        self._faces = ()
        self._face_indices = {}
        self._face_dependencies = {}
        self._face_confirmed = {}
        self._face_remaining = []
        self._face_bad = []
        self._face_dirty = True
        self._face_prefix_stamp = None
        self._face_prefix = ()

    def _index_faces(self, result):
        self._reset_faces()
        self._faces = tuple(dict.fromkeys((*result.prefix_faces,
            *(face for leg in result.legs for face in leg.faces))))
        self._face_indices = {face: index for index, face in enumerate(self._faces)}
        for index, face in enumerate(self._faces):
            synthetic = set(face.synthetic_positions)
            self._face_remaining.append(len(synthetic))
            self._face_bad.append(set())
            for dep in face.dependencies:
                uses = self._face_dependencies.setdefault(dep.position, {})
                uses.setdefault((dep.value, dep.position in synthetic), set()).add(index)

    def _refresh_faces(self, changes):
        for position in changes:
            uses = self._face_dependencies.get(position)
            if uses is None:
                continue
            fact = self._world.cell(position)
            value = fact_value(fact)
            for (expected, synthetic), indices in uses.items():
                key = position, expected
                confirmed = self._face_confirmed.get(key) if synthetic else None
                imagined = synthetic and confirmed is None
                if imagined:
                    same = _fulfils_hypothesis(expected, fact, value, self._route_ground_profile,
                                               self._route_action_support.get(position, ()))
                    if same:
                        self._face_confirmed[key] = value
                        for index in indices:
                            self._face_remaining[index] -= 1
                        self._face_dirty = True
                else:
                    same = _matches_real_dependency(confirmed if synthetic else expected, fact, value)
                invalid = not same and (not imagined or not _search_client_unknown(value))
                for index in indices:
                    bad = self._face_bad[index]
                    before = bool(bad)
                    if invalid:
                        bad.add(position)
                    else:
                        bad.discard(position)
                    self._face_dirty |= before != bool(bad)

    def _prefix_faces(self):
        if self._route is None or not self._origin_known():
            return ()
        stamp = self._prefix_boundary
        if stamp == self._face_prefix_stamp and not self._face_dirty:
            return self._face_prefix
        original = self._route.prefix_boundary
        if stamp < original:
            faces = tuple(face for leg in self._route.legs[:stamp] for face in leg.faces)
        else:
            faces = (*self._route.prefix_faces,
                     *(face for leg in self._route.legs[original:stamp] for face in leg.faces))
        result = []
        for face in faces:
            index = self._face_indices[face]
            if self._face_remaining[index] or self._face_bad[index]:
                continue
            if face.synthetic_positions:
                dependencies = tuple(
                    replace(dep, value=observed)
                    if dep.position in face.synthetic_positions
                    and (observed := self._face_confirmed[(dep.position, dep.value)]) != dep.value
                    else dep for dep in face.dependencies
                )
                if dependencies != face.dependencies:
                    face = replace(face, dependencies=dependencies)
            if not result or result[-1] != face:
                result.append(face)
        self._face_prefix = tuple(result)
        self._face_prefix_stamp = stamp
        self._face_dirty = False
        return self._face_prefix

    def _origin_known(self):
        return self._route is not None and not self._origin_unconfirmed and not self._origin_mismatched

    def _refresh(self, changes, adopting=False):
        before_refresh = self._clock()
        self._refresh_faces(changes)
        before = self._prefix_boundary
        changed_dependencies = []
        dependency_changed = False
        cut = self._invalid_from
        for position in changes:
            if position not in self._dependencies:
                continue
            expected, synthetic = self._dependencies[position]
            fact = self._world.cell(position)
            value = fact_value(fact)
            previous = self._dependency_values.get(position,
                ('unknown', None) if synthetic else expected)
            new_value = value != previous
            dependency_changed |= new_value
            self._dependency_values[position] = value
            was_mismatched = position in self._mismatched
            same = (_fulfils_hypothesis(expected, fact, value, self._route_ground_profile,
                                        self._route_action_support.get(position, ()))
                    if synthetic else _matches_real_dependency(expected, fact, value))
            if synthetic and same:
                self._dependencies[position] = value, False
                self._confirmed.add(position)
                self._origin_unconfirmed.discard(position)
                for group in self._synthetic_groups.get(position, ()):
                    self._group_remaining[group] -= 1
            mismatch = not same and (not synthetic or not _search_client_unknown(value))
            if mismatch:
                self._mismatched.add(position)
                if new_value:
                    changed_dependencies.append(position)
                if position in self._origin_cells:
                    self._origin_mismatched.add(position)
                    cut = 0
                for group in self._cell_groups.get(position, ()):
                    first = self._groups[group][0]
                    cut = first if cut is None else min(cut, first)
            else:
                if was_mismatched and new_value:
                    changed_dependencies.append(position)
                self._mismatched.discard(position)
                self._origin_mismatched.discard(position)
        if dependency_changed:
            self._dependency_revision += 1
        if cut is not None:
            self._invalid_from = cut
            self._suffix_valid = False
        self._valid_boundary = len(self._route.legs) if self._invalid_from is None else self._invalid_from
        after_dependencies = self._clock()
        self.last_parts_ns['dependency_validation_ns'] = self.last_parts_ns.get('dependency_validation_ns', 0) + after_dependencies - before_refresh
        boundary = 0 if adopting else min(before, self._valid_boundary)
        if self._origin_known():
            while boundary < self._valid_boundary:
                group = self._group_indices[boundary]
                end = self._groups[group][1]
                if end > self._valid_boundary or self._group_remaining[group]:
                    break
                boundary = end
        else:
            boundary = 0
        self._prefix_boundary = boundary
        if boundary != before:
            self.diagnostics['advances'].append(dict(sequence=self._route.sequence,
                before=before, after=boundary, version=self._version,
                at_ns=self._clock()))
        self.last_parts_ns['prefix_advance_ns'] = self.last_parts_ns.get('prefix_advance_ns', 0) + self._clock() - after_dependencies
        if not changed_dependencies:
            return ()
        if adopting:
            return ('suffix_changed_inflight',)
        if any(p in self._origin_cells or self._first_leg.get(p, before) < before
               for p in changed_dependencies):
            return ('known_prefix_changed',)
        if any(self._dependencies[p][1] for p in changed_dependencies):
            return ('synthetic_dependency_changed',)
        return ('known_suffix_changed',)

    def _raw_points(self, end):
        result = []
        for leg in self._route.legs[:end]:
            for point in leg.geometry:
                if not result or result[-1] != point:
                    result.append(point)
        return tuple(result)

    def _prefix_points(self):
        if self._route is None or not self._origin_known():
            return ()
        if not self._route.legs:
            return self._route.prefix_points or self._route.route
        boundary = self._prefix_boundary
        original = self._route.prefix_boundary
        if boundary < original:
            if boundary == 0:
                return self._route.route[:1]
            return self._raw_points(boundary)
        result = list(self._route.prefix_points)
        if not result and self._route.route:
            result.append(self._route.route[0])
        for leg in self._route.legs[original:boundary]:
            for point in leg.geometry:
                if not result or result[-1] != point:
                    result.append(point)
        return tuple(result)

    def _boundary_changed(self, result, changes):
        return result.question_action is not None and any(
            position in changes and self._world.cell(position).knowledge is not CellKnowledge.UNKNOWN
            for position, _ in result.questions)

    def _questions(self, *, with_action=False):
        questions, action = (), None
        if self._route is not None and self._route.question_action is not None:
            if self._suffix_valid:
                questions = tuple((cell, source) for cell, source in self._route.questions
                                  if self._world.cell(cell).knowledge is CellKnowledge.UNKNOWN)
                action = self._route.question_action if questions else None
        elif self._route is not None:
            unresolved = tuple(dep.position for dep in self._route.origin_synthetic_dependencies
                               if dep.position not in self._confirmed and dep.position not in self._mismatched)
            if unresolved and self._route.route and self._invalid_from is None:
                source = self._route.route[0].surface_id
                questions = tuple((position, source) for position in sorted(set(unresolved)))
            else:
                for leg in self._route.legs[self._prefix_boundary:self._valid_boundary]:
                    unresolved = tuple(dep.position for dep in leg.synthetic_dependencies
                                       if dep.position not in self._confirmed
                                       and dep.position not in self._mismatched)
                    if unresolved:
                        questions = tuple((position, leg.start.surface_id)
                                          for position in sorted(set(unresolved)))
                        action = leg.action_identity
                        break
        return (questions, action) if with_action else questions

    def _all_known(self):
        return (self._route is not None and self._suffix_valid and self._origin_known()
                and self._route.question_action is None
                and self._route.planned_placement is None
                and self._route.planned_mining is None
                and self._prefix_boundary == len(self._route.legs)
                and dict(self._route.metrics).get('prefix_proof_ok', True))

    def _short_prefix(self, remaining):
        if (self._route is None or self._all_known() or self._waiting is not None
                or self._route.planned_placement is not None or self._route.planned_mining is not None):
            return
        stamp = ((self._route_content_id, self._prefix_boundary, self._hypothetical_version)
                 if self._route.question_action is None else
                 (self._route.question_action, self._route.questions))
        if stamp == self._short_stamp:
            return
        if remaining < 12.0:
            self._short_stamp = stamp
            self._queue(('short_prefix',))

    def _remaining_prefix(self, prefix, position):
        points = tuple(point.position for point in prefix)
        if self._route is None or not (self._route.groups or
                any(leg.action is not None for leg in self._route.legs[:self._prefix_boundary])):
            points = merge_collinear_ground_runs(points)
        self._prefix_projection.set_points(points)
        projected = self._prefix_projection.project(position)
        if projected is None:
            return 0.
        return max(0., self._prefix_projection.distances[-1] - projected[-1])

    def _publish(self, prefix=None, remaining=0.0):
        before_view = self._clock()
        if prefix is None:
            prefix = self._prefix_points()
            if prefix:
                remaining = self._remaining_prefix(prefix, self._latest.body.position)
        route = ()
        if self._route is not None:
            route = self._route.route if self._suffix_valid else prefix
        bounds = ()
        if route:
            bounds = (min(p.position[0] for p in route), max(p.position[0] for p in route),
                      min(p.position[2] for p in route), max(p.position[2] for p in route))
        source = self._route if self._route is not None else self._waiting
        missing = () if source is None else tuple(
            p for p in source.start_missing if _search_client_unknown(fact_value(self._world.cell(p))))
        strict_legs, traversal_groups = (), ()
        if self._route is not None:
            if (self._view.sequence == self._route.sequence
                    and self._view.prefix_boundary == self._prefix_boundary):
                strict_legs, traversal_groups = self._view.strict_legs, self._view.traversal_groups
            else:
                strict_legs = tuple(StrictAdviceLeg(index, *leg.action,
                    SurfaceNodeId(*leg.start.surface_id), SurfaceNodeId(*leg.end.surface_id),
                    tuple(sorted({dep.position for dep in
                                  (*leg.real_dependencies, *leg.synthetic_dependencies)})))
                    for index, leg in enumerate(self._route.legs[:self._prefix_boundary])
                    if leg.action is not None)
                traversal_groups = tuple((group.first_leg, group.end_leg) for group in self._route.groups
                                         if group.end_leg <= self._prefix_boundary)
        questions, question_action = self._questions(with_action=True)
        self._view = ExplorationSearchView(status=self._status, reasons=self._reasons,
            prefix_points=prefix, route=route, questions=questions,
            all_known=self._all_known(), route_bounds=bounds, start_missing=missing,
            missing=() if source is None else tuple(p for p in source.missing
                if _search_client_unknown(fact_value(self._world.cell(p)))),
            prefix_boundary=self._prefix_boundary, valid_boundary=self._valid_boundary,
            suffix_valid=self._suffix_valid, sequence=0 if self._route is None else self._route.sequence,
            pending=self.pending,
            direct=self._route is not None and dict(self._route.metrics).get('normal_path') == 'direct',
            prefix_faces=self._prefix_faces(), remaining_prefix_blocks=remaining,
            strict_legs=strict_legs, traversal_groups=traversal_groups, question_action=question_action,
            planned_placement=(None if self._route is None or not self._suffix_valid
                               else self._route.planned_placement),
            planned_mining=(None if self._route is None or not self._suffix_valid
                            else self._route.planned_mining))
        self.last_parts_ns['view_ns'] = self.last_parts_ns.get('view_ns', 0) + self._clock() - before_view
