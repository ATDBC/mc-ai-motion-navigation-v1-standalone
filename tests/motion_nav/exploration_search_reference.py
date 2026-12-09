"""Frozen T272a full-scan reference for equivalence and paired timings."""
from __future__ import annotations

from dataclasses import dataclass, replace
from collections import deque as _deque
import math
import multiprocessing as _mp
import pickle as _pickle
import time
import traceback as _traceback

from mc2p.contracts.common import ContractViolation
from mc2p.motion_nav import known_map_planner as planner
from mc2p.motion_nav.actions.registry import ACTION_REGISTRY
from mc2p.motion_nav.air_motion import AirMotionProfile
from mc2p.motion_nav.connection_cache import PlannerConnectionCache
from mc2p.motion_nav.geometry import QueryStatus
from mc2p.motion_nav.ground_navigation import prove_ground_polyline
from mc2p.motion_nav.movement_transition import GoalState, GoalSupport, MovementMode, ResourceState
from mc2p.motion_nav.physics_adapter import build_physics_state
from mc2p.motion_nav.physics_types import JAVA_1_21_RULESET
from mc2p.motion_nav.runtime_adapter import NavigationFrame
from mc2p.motion_nav.support_surfaces import query_support_surfaces, surface_for_body, query_standable_connection, surface_overlaps_region
from mc2p.motion_nav.world_model import (
    Aabb, BlockGeometry, CellFact, CellKnowledge, UNKNOWN_CELL, WorldView,
    COLLISION_OWNER_BELOW_REACH_CELLS, WorldSessionId,
)


FaceId = tuple[int, int, int, int]
Position = tuple[float, float, float]
BlockPosition = tuple[int, int, int]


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
    excluded: tuple[FaceId, ...] = ()
    enabled_actions: tuple[str, ...] = ("walk",)

    def __post_init__(self):
        if (type(self.world_session) is not str or not self.world_session
                or type(self.goal) is not tuple or type(self.intent) is not tuple):
            raise ContractViolation("exploration identity requires a session and primitive goal/intent tuples")
        object.__setattr__(self, "excluded", tuple(sorted(set(self.excluded))))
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
class SearchLeg:
    start: SearchPoint
    end: SearchPoint
    geometry: tuple[SearchPoint, ...]
    real_dependencies: tuple[SearchDependency, ...] = ()
    synthetic_dependencies: tuple[SearchDependency, ...] = ()

    def __post_init__(self):
        if not self.geometry or self.geometry[0] != self.start or self.geometry[-1] != self.end:
            raise ContractViolation("exploration leg geometry must retain both surface endpoints")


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
    identity = result.identity
    value = dict(identity=(identity.world_session, identity.goal, identity.intent,
                            identity.excluded, identity.enabled_actions),
        sequence=result.sequence, version=result.version, status=result.status,
        reasons=result.reasons, route=tuple(point(p) for p in result.route),
        legs=tuple((point(l.start), point(l.end), tuple(point(p) for p in l.geometry),
                    deps(l.real_dependencies), deps(l.synthetic_dependencies)) for l in result.legs),
        groups=tuple((g.first_leg, g.end_leg) for g in result.groups),
        origin_real_dependencies=deps(result.origin_real_dependencies),
        origin_synthetic_dependencies=deps(result.origin_synthetic_dependencies),
        prefix_boundary=result.prefix_boundary,
        prefix_points=tuple(point(p) for p in result.prefix_points),
        start_missing=result.start_missing, missing=result.missing,
        questions=result.questions, all_known=result.all_known, bounds=result.bounds,
        request_id=result.request_id, submitted_ns=result.submitted_ns,
        worker_started_ns=result.worker_started_ns, worker_finished_ns=result.worker_finished_ns,
        received_ns=result.received_ns, metrics=result.metrics)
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
    fields = {key: value[key] for key in (
        "sequence", "version", "status", "reasons", "prefix_boundary", "start_missing",
        "missing", "questions", "all_known", "bounds", "request_id", "submitted_ns",
        "worker_started_ns", "worker_finished_ns", "received_ns", "metrics")}
    return SearchResult(SearchIdentity(*value["identity"]), **fields,
        route=tuple(point(p) for p in value["route"]),
        legs=tuple(SearchLeg(point(a), point(b), tuple(point(p) for p in geometry),
                             deps(real), deps(synthetic))
                   for a, b, geometry, real, synthetic in value["legs"]),
        groups=tuple(ProofGroup(*group) for group in value["groups"]),
        origin_real_dependencies=deps(value["origin_real_dependencies"]),
        origin_synthetic_dependencies=deps(value["origin_synthetic_dependencies"]),
        prefix_points=tuple(point(p) for p in value["prefix_points"]))


def planning_bounds(task, margin=32):
    """Metadata-only maximum fact scope, including every configured air profile."""
    body, goal = task.body.position, task.goal_position
    top = max((math.ceil(max(0., *(p[1] for p in profile.reference_positions)))
               for profile in task.action_profiles.all_profiles()
               if type(profile) is AirMotionProfile), default=0)
    return planner.KnownMapBounds(
        min(math.floor(body[0]), math.floor(goal[0])) - margin,
        max(math.floor(body[0]), math.floor(goal[0])) + margin,
        math.floor(min(body[1], goal[1])) - task.vertical_margin,
        math.ceil(max(body[1], goal[1])) + task.vertical_margin,
        min(math.floor(body[2]), math.floor(goal[2])) - margin,
        max(math.floor(body[2]), math.floor(goal[2])) + margin, True, top,
    )


def _inside_search_bounds(position, bounds):
    return (bounds.min_x <= position[0] <= bounds.max_x
            and bounds.min_z <= position[2] <= bounds.max_z
            and bounds.min_feet_y - 1 - COLLISION_OWNER_BELOW_REACH_CELLS <= position[1]
            <= bounds.max_feet_y + 1 + bounds.extra_top_clearance_cells)


def _bounds_value(bounds):
    return tuple(getattr(bounds, name) for name in bounds.__dataclass_fields__)


def _prove_polyline(world, body, points):
    anchored = (body.position, *(p for p in points[1:] if math.dist(body.position, p) > 1.e-8))
    return prove_ground_polyline(world, anchored)


def _surface_at(world, position):
    # Surface indices are assigned within an integer height band. Query the
    # whole band so an exact-height lookup cannot renumber another surface.
    band = math.floor(position[1] + 1.e-8)
    found = query_support_surfaces(world, math.floor(position[0]), math.floor(position[2]),
        float(band), band + 1. - 1.e-7, allow_partial_surfaces=True)
    candidates = tuple(s for s in found.surfaces
        if abs(s.position[1] - position[1]) <= 1.e-7
        and s.region.min_x - 1.e-8 <= position[0] <= s.region.max_x + 1.e-8
        and s.region.min_z - 1.e-8 <= position[2] <= s.region.max_z + 1.e-8)
    return min(candidates, key=lambda s: (math.dist(s.position, position), s.node_id), default=None), found


class ExplorationSearchEngine:
    """Synchronous worker-owned search; snapshots never mutate real knowledge."""
    def __init__(self):
        self.connection_cache = PlannerConnectionCache()

    def hypothetical_world(self, real, task, bounds):
        if type(real) is not WorldView or real._owner is not None:
            raise ContractViolation("exploration search needs a detached fixed world version")
        # Capture missing start facts before installing any hypothetical support.
        _, start_missing = surface_for_body(real, task.body)
        facts = {p: f for p, f in real._snapshot_facts.items()
                 if _inside_search_bounds(p, bounds)}
        synthetic = set()
        layer = math.floor(task.body.position[1])
        air = CellFact(CellKnowledge.AIR, task.body.stamp)
        support = CellFact(CellKnowledge.BLOCK, task.body.stamp,
                           BlockGeometry.full_cube("minecraft:stone"))
        for x in range(bounds.min_x, bounds.max_x + 1):
            for z in range(bounds.min_z, bounds.max_z + 1):
                for y, value in ((layer - 1, support), (layer, air), (layer + 1, air)):
                    position = x, y, z
                    old = facts.get(position)
                    if old is None or old.knowledge is CellKnowledge.UNKNOWN:
                        facts[position] = value
                        synthetic.add(position)
        return WorldView.detached(real.session, real.geometry_revision,
            real.evidence_revision, facts), frozenset(synthetic), start_missing

    @staticmethod
    def _dependencies(world, positions, synthetic):
        real, imagined = [], []
        for position in sorted(set(positions)):
            entry = SearchDependency(position, fact_value(world.cell(position)))
            (imagined if position in synthetic else real).append(entry)
        return tuple(real), tuple(imagined)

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
            world_session=world.session.value, start=start.node_id, goal=goal.node_id,
            goal_state=state, minimum_resources=ResourceState(tuple(sorted(resources.items()))),
            entry_physics_state=physics, work_identity=None, scope_columns=None,
            route_costs=None, cost_recipe=None, costs_enabled=False, build_costs_only=False)

    def _result(self, task, world, synthetic, bounds, status, reasons=(), route=(),
                dependencies=(), groups=(), origin=(), start_missing=(), missing=(),
                metrics=(), started=0, prefix_proof_status="feasible", prefix_proof_missing=()):
        postprocess_started = time.perf_counter_ns()
        # Every leg retains its two node dependencies; proof-group dependencies
        # have already been unioned into each member, preserving atomicity.
        legs = tuple(SearchLeg(a, b, (a, b), *self._dependencies(world, deps, synthetic))
                     for a, b, deps in dependencies)
        origin_real, origin_synthetic = self._dependencies(world, origin, synthetic)
        boundary = 0
        questions = ()
        if origin_synthetic:
            questions = tuple((d.position, route[0].surface_id) for d in origin_synthetic)
        else:
            while boundary < len(legs):
                group = next((g for g in groups if g.first_leg <= boundary < g.end_leg),
                             ProofGroup(boundary, boundary + 1))
                imagined = {d.position for leg in legs[group.first_leg:group.end_leg]
                            for d in leg.synthetic_dependencies}
                if imagined:
                    questions = tuple((p, legs[boundary].start.surface_id) for p in sorted(imagined))
                    break
                boundary = group.end_leg
        prefix = (() if origin_synthetic else
                  tuple(route[:boundary + 1]) if legs else tuple(route))
        # Pull the known prefix in the worker. If a chord is unproved, preserve
        # the original planner geometry and its existing movement proof.
        straight = (len(prefix) > 2 and abs(sum(math.dist(a.position, b.position)
            for a, b in zip(prefix, prefix[1:]))
            - math.dist(prefix[0].position, prefix[-1].position)) <= 1.e-8)
        if straight:
            # This is the same already-proved line, with redundant samples
            # removed. Reuse its individual proofs and dependencies.
            prefix = prefix[0], prefix[-1]
        elif len(prefix) > 2 and all(abs(p.position[1] - prefix[0].position[1]) < 1.e-8 for p in prefix):
            proof, proof_status, _ = _prove_polyline(world, task.body,
                (prefix[0].position, prefix[-1].position))
            if proof_status is QueryStatus.FEASIBLE and proof:
                extra = set(proof[0][2]) | set(proof[0][0].dependencies)
                if not extra.intersection(synthetic):
                    extra_real, _ = self._dependencies(world, extra, synthetic)
                    if boundary:
                        additions = {d.position: d for d in extra_real}
                        updated = []
                        for index, leg in enumerate(legs):
                            if index < boundary:
                                merged = {d.position: d for d in leg.real_dependencies}
                                merged.update(additions)
                                leg = replace(leg, real_dependencies=tuple(merged[p] for p in sorted(merged)))
                            updated.append(leg)
                        legs = tuple(updated)
                        groups = (ProofGroup(0, boundary), *(g for g in groups if g.first_leg >= boundary))
                    prefix = prefix[0], prefix[-1]
        prefix_ok = prefix_proof_status == QueryStatus.FEASIBLE.value
        all_known = bool(route) and not origin_synthetic and boundary == len(legs)
        diagnostics = dict(metrics)
        diagnostics.setdefault("normal_path", "direct" if diagnostics.get("astar_calls") == 0 else "astar")
        diagnostics.setdefault("route_cost_ticks", None)
        diagnostics.update(route_length=sum(math.dist(a.position, b.position) for a, b in zip(route, route[1:])),
            prefix_length=sum(math.dist(a.position, b.position) for a, b in zip(prefix, prefix[1:])),
            prefix_proof_ok=prefix_ok, prefix_proof_status=prefix_proof_status,
            prefix_proof_missing=tuple(prefix_proof_missing),
            cut_kind="start_node" if origin_synthetic else "all_known" if all_known else
                "ground_traversal_boundary" if any(g.first_leg == boundary for g in groups) else "edge",
            first_synthetic_edge=None if all_known else boundary,
            coarse_traversals=tuple((g.first_leg, g.end_leg) for g in groups),
            postprocess_ns=time.perf_counter_ns() - postprocess_started)
        return SearchResult(task.identity, task.sequence, task.version, status, tuple(reasons),
            tuple(route), legs, tuple(groups), origin_real, origin_synthetic, boundary,
            prefix, tuple(start_missing), tuple(sorted(set(missing))), questions,
            all_known, _bounds_value(bounds), f"exploration-{task.sequence}", task.submitted_ns,
            started, time.perf_counter_ns(), 0, tuple(diagnostics.items()))

    def _candidate_geometry(self, world, task, candidate, start):
        """Retain the actual proved entry route, including repeated support IDs."""
        nodes = candidate.path
        if not nodes:
            return (), (), ()
        if not candidate.segments:
            return (SearchPoint(task.body.position, face_id(start.node_id)),
                    SearchPoint(task.goal_position, face_id(nodes[-1].node_id))), (), ()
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
        def connect(point, deps):
            if route and route[-1] != point:
                legs.append((route[-1], point, set(deps)))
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
                    connection = query_standable_connection(world, start, source.position, task.body.position)
                    if connection.status is not QueryStatus.FEASIBLE:
                        raise ContractViolation("body entry lacks a standable connection")
                    connect(source, set(start.dependencies) | set(connection.dependencies))
            edge = candidate.segments[index]
            target = SearchPoint(nodes[index + 1].position, face_id(nodes[index + 1].node_id))
            deps = set(edge.dependencies) | set(nodes[index].dependencies) | set(nodes[index + 1].dependencies)
            connect(target, deps)
            index += 1
        return tuple(route), tuple(legs), tuple(groups)

    def search(self, real, task):
        started = time.perf_counter_ns()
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
        total_search_ns = total_synthesis_ns = direct_ns = 0
        cumulative_expanded = 0
        cache_before = dict(self.connection_cache.stats)
        attempts = []
        for expansion, margin in enumerate((8, 16, 32)):
            bounds = planning_bounds(task, margin)
            began = time.perf_counter_ns()
            hypothetical, synthetic, start_missing = self.hypothetical_world(real, task, bounds)
            total_synthesis_ns += time.perf_counter_ns() - began
            start, start_query = _surface_at(hypothetical, task.body.position)
            goal, goal_query = _surface_at(hypothetical, task.goal_position)
            metrics = lambda: tuple(dict(search_ns=total_search_ns, synthesis_ns=total_synthesis_ns,
                direct_ns=direct_ns, expanded_nodes=cumulative_expanded, scope_expansions=expansion,
                synthetic_cells=len(synthetic), scope_attempts=tuple(attempts),
                cache_hits=sum(self.connection_cache.stats[k] - cache_before.get(k, 0)
                               for k in ("column_hits", "connection_hits")),
                connection_queries=self.connection_cache.stats["connection_queries"] - cache_before.get("connection_queries", 0),
                connection_interface_calls=self.connection_cache.stats["connection_interface_calls"] - cache_before.get("connection_interface_calls", 0),
                cache_validation_ns=self.connection_cache.stats["validation_ns"] - cache_before.get("validation_ns", 0)).items())
            if start is None or goal is None:
                absent = set(start_query.missing_cells if start is None else ())
                absent.update(goal_query.missing_cells if goal is None else ())
                absent.update(start_missing)
                return self._result(task, hypothetical, synthetic, bounds, "no_known_route",
                    reasons=("start_surface_missing" if start is None else "goal_surface_missing",),
                    start_missing=start_missing, missing=absent, metrics=metrics(), started=started)
            request = self._request(task, hypothetical, start, goal)
            if (request.goal_state.support not in (GoalSupport.SOLID, GoalSupport.ANY)
                    or not surface_overlaps_region(goal, request.goal_state.region)):
                return self._result(task, hypothetical, synthetic, bounds, "unsupported",
                    reasons=("goal_surface_contract",), start_missing=start_missing,
                    metrics=metrics(), started=started)
            origin_deps = set(start.dependencies)
            origin_point = SearchPoint(task.body.position, face_id(start.node_id))
            if any(spec.kind_name == "walk" for spec in specs) and task.body.pose == "standing" and start.node_id != goal.node_id and MovementMode.WALK in request.goal_state.allowed_modes and task.body.pose in request.goal_state.allowed_poses and task.body.is_on_ground and request.initial_resources.at_least(request.minimum_resources) and (task.ground_mode_profile is None or task.ground_mode_profile.mode is MovementMode.WALK):
                count = max(1, math.ceil(math.dist(task.body.position, task.goal_position)))
                points = (task.body.position, *(tuple(a + (b - a) * i / count
                    for a, b in zip(task.body.position, task.goal_position)) for i in range(1, count + 1)))
                began = time.perf_counter_ns()
                proof, direct_status, _ = _prove_polyline(hypothetical, task.body, points)
                direct_ns += time.perf_counter_ns() - began
                if direct_status is QueryStatus.FEASIBLE and len(proof) == count:
                    route_surfaces = []
                    for surface, point, _ in proof:
                        owner = hypothetical.cell((math.floor(point[0]), math.floor(point[1]) - 1, math.floor(point[2])))
                        if (owner.block is None or owner.block.collision_kind != "full_cube"
                                or abs(point[1] - round(point[1])) > 1.e-7):
                            canonical, _ = _surface_at(hypothetical, point)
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
                        dependencies.append((route[index], route[index + 1], deps))
                        previous_deps = set(surface.dependencies)
                    return self._result(task, hypothetical, synthetic, bounds, "complete",
                        route=route, dependencies=dependencies, origin=origin_deps,
                        start_missing=start_missing, metrics=(*metrics(), ("astar_calls", 0)), started=started)
            began = time.perf_counter_ns()
            candidate = planner.plan_known_surface_snapshot(
                planner.KnownMapSnapshot(hypothetical, bounds), task.ground_profile,
                task.action_profiles, request, ground_mode_profile=task.ground_mode_profile,
                options=planner.SurfacePlannerOptions(tight_lower_bound=True, first_layer_pricing=True),
                enabled_action_specs=specs, connection_cache=self.connection_cache,
                hypothetical_strategy_id="d161-same-layer-v1")
            elapsed = time.perf_counter_ns() - began
            total_search_ns += elapsed
            attempts.append((margin, candidate.status.value, elapsed, candidate.expanded_nodes))
            cumulative_expanded += candidate.expanded_nodes
            if candidate.status is planner.SurfacePlanningStatus.SCOPE_TOO_SMALL and expansion < 2:
                continue
            route, dependencies, groups = self._candidate_geometry(hypothetical, task, candidate, start)
            prefix_status, prefix_missing = QueryStatus.FEASIBLE.value, ()
            if route:
                origin_deps.update(candidate.path[0].dependencies)
                if not dependencies:
                    origin_deps.update(goal.dependencies)
                    route = (origin_point, SearchPoint(task.goal_position, face_id(goal.node_id)))
                    connection = query_standable_connection(hypothetical, goal,
                        task.goal_position, task.body.position)
                    origin_deps.update(connection.dependencies)
                    prefix_status, prefix_missing = connection.status.value, connection.missing_cells
            missing = set(start_missing)
            if candidate.information_need is not None:
                missing.update(blocker.position for blocker in candidate.information_need.blockers)
            return self._result(task, hypothetical, synthetic, bounds, candidate.status.value,
                reasons=candidate.reasons, route=route, dependencies=dependencies, groups=groups,
                origin=origin_deps if route else (), start_missing=start_missing, missing=missing,
                metrics=(*metrics(), ("astar_calls", expansion + 1), ("route_cost_ticks", getattr(candidate,"total_cost_ticks",None)), ("planning_cost_ticks", getattr(candidate,"selection_score",None))), started=started,
                prefix_proof_status=prefix_status, prefix_proof_missing=prefix_missing)
        raise AssertionError("bounded scope loop must return")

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
            if message.get('reset'):
                facts.clear()
                engine = ExplorationSearchEngine()
            facts.update(_unpack_fact_delta(message['facts'], message['stamp']))
            for position in message['forgotten']:
                facts.pop(position, None)
            if kind == 'initial':
                continue
            task = message['task']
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
    """One persistent spawn process with an initial snapshot and fact deltas.

    Snapshot extraction and wire encoding belong to the caller's thread. Results
    decode to geometry/fact values, without constructing world or proof objects.
    """

    def __init__(self):
        self._process = None
        self._pipe = None
        self._ready = False
        self._closed = False
        self._busy = False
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

    def bind(self, world, task):
        if self._closed:
            raise ContractViolation('exploration worker is closed')
        if self._process is not None:
            raise ContractViolation('exploration worker is already bound')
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
        context = _mp.get_context('spawn')
        parent, child = context.Pipe(duplex=True)
        self._pipe = parent
        self._process = context.Process(target=_exploration_search_process,
                                        args=(child,), daemon=True)
        self.launch_ns = time.perf_counter_ns()
        self._process.start()
        child.close()

    @staticmethod
    def _inside(position, bounds):
        x, y, z = position
        return (bounds.min_x <= x <= bounds.max_x
                and bounds.min_z <= z <= bounds.max_z
                and bounds.min_feet_y - 1 - COLLISION_OWNER_BELOW_REACH_CELLS <= y
                <= bounds.max_feet_y + 1 + bounds.extra_top_clearance_cells)

    def _expand_scope(self, task):
        requested = planning_bounds(task, 32)
        previous = self._scope
        if previous is None:
            self._scope = requested
        else:
            self._scope = planner.KnownMapBounds(
                min(previous.min_x, requested.min_x), max(previous.max_x, requested.max_x),
                min(previous.min_feet_y, requested.min_feet_y),
                max(previous.max_feet_y, requested.max_feet_y),
                min(previous.min_z, requested.min_z), max(previous.max_z, requested.max_z),
                previous.complete_scope and requested.complete_scope,
                max(previous.extra_top_clearance_cells, requested.extra_top_clearance_cells))
        return self._scope != previous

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
        expanded = self._expand_scope(self._task)
        positions = changed_cells
        if positions is None and self._revision is not None and not expanded:
            positions = world.changes_since(self._revision)
        if reset or expanded or positions is None:
            if world._snapshot_facts is not None:
                source = world._snapshot_facts
                current = {p: fact_value(f) for p, f in source.items()
                           if self._inside(p, self._scope)
                           and f.knowledge is not CellKnowledge.UNKNOWN}
            else:
                current = {}
                for section in world._owner._sections.values():
                    for position in section:
                        if self._inside(position, self._scope):
                            fact = world.cell(position)
                            if fact.knowledge is not CellKnowledge.UNKNOWN:
                                current[position] = fact_value(fact)
            positions = set(current) | set(self._facts)
        else:
            positions = tuple(p for p in positions if self._inside(p, self._scope))
            current = {p: fact_value(world.cell(p)) for p in positions}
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
                if self._initial is not None:
                    sending = time.perf_counter_ns()
                    self._pipe.send_bytes(self._initial)
                    self.wire_events.append({'kind': 'initial', 'bytes': len(self._initial),
                                             'sent_ns': sending})
                    self._initial = None
                    self._add_time('initial_send_ns', sending)
            elif message['kind'] == 'result':
                result = SearchResult.from_wire(message['result'])
                self._results.append(replace(result, received_ns=received_ns))
                self._busy = False
                self.wire_events.append({'kind': 'result', 'sequence': result.sequence,
                                         'bytes': len(raw), 'received_ns': received_ns,
                                         'worker_received_ns': message['worker_received_ns']})
            else:
                raise RuntimeError(message.get('error', 'exploration worker protocol error'))
            self._add_time('result_decode_ns', started)
        if not self._process.is_alive() and not self._closed:
            raise RuntimeError('exploration search worker exited')

    @property
    def ready(self):
        self._receive()
        return self._ready

    def submit(self, task, world, changed_cells=None):
        if self._closed:
            raise ContractViolation('exploration worker is closed')
        if not self.ready or self._busy:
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
        return True

    def poll(self):
        self._receive()
        return self._results.popleft() if self._results else None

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
        self._results.clear()
        self._facts.clear()
        self._changed.clear()
        self._forgotten.clear()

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
    prefix_faces: tuple = ()


def _search_client_unknown(value):
    return value[0] == 'unknown'


def _search_client_inside(position, bounds):
    if not bounds:
        return True
    x, y, z = position
    # Wire bounds follow KnownMapBounds field order, including optional metadata.
    return (bounds[0] <= x <= bounds[1]
            and bounds[2] - 1 - COLLISION_OWNER_BELOW_REACH_CELLS <= y
            <= bounds[3] + 1 + (bounds[7] if len(bounds) > 7 else 0)
            and bounds[4] <= z <= bounds[5])


def _search_client_length(points):
    return sum(math.hypot(b.position[0] - a.position[0],
                                  b.position[2] - a.position[2])
               for a, b in zip(points, points[1:]))


def _search_client_remaining(points, position):
    """Project geometric progress only; the caller owns physical attach checks."""
    if len(points) < 2:
        return 0.0
    used = 0.0
    total = _search_client_length(points)
    closest = None
    progress = 0.0
    for first, second in zip(points, points[1:]):
        ax, _, az = first.position
        bx, _, bz = second.position
        dx, dz = bx - ax, bz - az
        squared = dx * dx + dz * dz
        length = math.sqrt(squared)
        fraction = 0.0 if squared == 0 else max(0.0, min(1.0,
            ((position[0] - ax) * dx + (position[2] - az) * dz) / squared))
        distance = (position[0] - ax - fraction * dx) ** 2 + (position[2] - az - fraction * dz) ** 2
        candidate = used + fraction * length
        if closest is None or distance < closest - 1.e-12 or (abs(distance - closest) <= 1.e-12 and candidate > progress):
            closest, progress = distance, candidate
        used += length
    return max(0.0, total - progress)


class ExplorationSearchClient:
    """Coalesce one search, validate facts, and advance an advisory known prefix.

    bind starts the dedicated worker. observe supplies the newest body and world;
    body_displaced and attach_failed are explicit events owned by the caller.
    No checkpoint queue or physical admission decision is kept here.
    """

    _complete = frozenset(('complete', 'no_graph_search_needed'))
    _wait = frozenset(('no_route_within_complete_scope', 'scope_too_small',
                       'unsupported', 'no_known_route', 'timeout_exhausted'))

    def __init__(self, worker=None, *, clock_ns=None):
        self.worker = worker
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
        self._external = []
        self._basis_epoch = 0
        self._submitted_epoch = 0
        self._timeouts = 0
        self._waiting = None
        self._route = None
        self._dependencies = {}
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
        self.last_parts_ns = {}
        self.diagnostics = dict(submitted=0, completed=0, adopted=0, rejected=0,
                                coalesced=0, requests=[], rejections=[], advances=[])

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
        self._latest = task
        self._queue(('no_route',))
        self._flush()
        self._collect_transport_timings()
        self._publish()
        return self._view

    def body_displaced(self):
        self._mark_external('body_displaced')

    def attach_failed(self):
        self._mark_external('attach_failed')

    def _mark_external(self, reason):
        if self._closed:
            raise RuntimeError('exploration search client is closed')
        if reason not in self._external:
            self._external.append(reason)

    def close(self):
        if self._closed:
            return
        self._closed = True
        self._pending_task = None
        self._pending_reasons.clear()
        self._inflight = None
        if self.worker is not None:
            self.worker.close()
        self._status = 'closed'
        self._publish()

    def observe(self, world, task, changed_cells=None):
        if self._closed:
            raise RuntimeError('exploration search client is closed')
        if not self._bound:
            return self.bind(world, task)
        if task.identity.world_session != world.session.value:
            raise ValueError('exploration task belongs to another world session')
        self.last_parts_ns = dict(world_observation_ns=0, dependency_validation_ns=0, prefix_advance_ns=0, admission_ns=0, transport_submit_ns=0, poll_ns=0, view_ns=0)
        old_identity = self._identity
        self._latest = task
        self._world = world
        before_world = self._clock()
        changes = self.worker.observe_world(world, changed_cells)
        self.last_parts_ns['world_observation_ns'] = self._clock() - before_world
        if changes is None:
            changes = changed_cells
        if changes is None:
            changes = tuple(self._dependencies)
        changes = set(changes)
        if changes or old_identity.world_session != task.identity.world_session:
            self._version += 1
        if self._inflight is not None:
            self._inflight_changes.update(changes)
        reasons = []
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
            self._timeouts = 0
        if self._route is not None:
            reasons.extend(self._refresh(changes))
        if self._waiting is not None:
            scope_change = any(_search_client_inside(p, self._waiting.bounds) for p in changes)
            missing_known = (self._waiting.status == 'no_known_route'
                             and any(p in changes and not _search_client_unknown(fact_value(world.cell(p)))
                                     for p in self._waiting.missing))
            if missing_known or scope_change:
                reasons.append('missing_information_known' if missing_known else 'scope_facts_changed')
                self._waiting = None
                self._timeouts = 0
                self._status, self._reasons = ((self._route.status, self._route.reasons)
                    if self._route is not None else ('idle', ()))
        reasons.extend(self._external)
        self._external.clear()
        if reasons:
            self._short_stamp = None
            self._queue(reasons)
        if self._pending_task is not None:
            self._pending_task = task
        before_receive = self._clock()
        self._receive()
        self.last_parts_ns['admission_ns'] += self._clock() - before_receive - self.last_parts_ns['poll_ns']
        if self._route is None and self._waiting is None and self._inflight is None and self._pending_task is None:
            self._queue(('no_route',))
        self._short_prefix()
        self._cancel_obsolete_short()
        self._flush()
        self._collect_transport_timings()
        self._publish()
        return self._view

    def _collect_transport_timings(self):
        if hasattr(self.worker, 'take_timings'):
            for name, elapsed in self.worker.take_timings().items():
                self.last_parts_ns[name] = self.last_parts_ns.get(name, 0) + elapsed

    def _cancel_obsolete_short(self):
        if self._pending_reasons != ['short_prefix']:
            return
        needed = (self._route is not None and self._waiting is None and not self._all_known()
                  and _search_client_remaining(self._prefix_points(), self._latest.body.position) < 12.0)
        if not needed:
            self._pending_task = None
            self._pending_reasons.clear()

    def _retire_route(self):
        self._route = None
        self._dependencies.clear()
        self._confirmed.clear()
        self._mismatched.clear()
        self._groups = ()
        self._prefix_boundary = self._valid_boundary = 0
        self._invalid_from = None
        self._suffix_valid = True
        self._short_stamp = None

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
        sequence = self._sequence + 1
        task = replace(self._pending_task, sequence=sequence, version=self._version,
                               submitted_ns=self._clock())
        before_submit = self._clock()
        accepted = self.worker.submit(task, self._world)
        self.last_parts_ns['transport_submit_ns'] = self.last_parts_ns.get('transport_submit_ns', 0) + self._clock() - before_submit
        if not accepted:
            return
        self._sequence = sequence
        self._inflight = task
        self._submitted_epoch = self._basis_epoch
        self._inflight_changes.clear()
        self.diagnostics['submitted'] += 1
        self.diagnostics['requests'].append(dict(sequence=sequence, version=self._version,
            identity=task.identity, triggers=tuple(self._pending_reasons),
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
        if result.version != flight.version:
            self._record(result, received, rejection='request_version_changed')
            self._queue(('request_version_changed',))
            return
        if result.status == 'timeout':
            self._record(result, received)
            if (self._basis_epoch != self._submitted_epoch
                    or any(_search_client_inside(p, result.bounds) for p in flight_changes)):
                self._timeouts = 0
                self._queue(('timeout_retry',))
                return
            self._timeouts += 1
            if self._timeouts <= 2:
                self._status = 'timeout'
                self._reasons = result.reasons
                self._queue(('timeout_retry',))
            else:
                self._status = 'timeout_exhausted'
                self._reasons = result.reasons
                self._waiting = replace(result, status='timeout_exhausted')
            return
        self._timeouts = 0
        if result.status not in self._complete:
            self._retire_route()
            self._waiting = result
            self._status, self._reasons = result.status, result.reasons
            self._record(result, received, adopted=self._clock())
            if any(_search_client_inside(p, result.bounds) for p in flight_changes):
                self._waiting = None
                self._status, self._reasons = 'idle', ()
                self._queue(('scope_facts_changed',))
            return
        prefix_dependencies = list(result.origin_real_dependencies)
        for leg in result.legs[:result.prefix_boundary]:
            prefix_dependencies.extend(leg.real_dependencies)
            prefix_dependencies.extend(leg.synthetic_dependencies)
        changed_prefix = tuple(dep.position for dep in prefix_dependencies
                               if fact_value(self._world.cell(dep.position)) != dep.value)
        if changed_prefix:
            self._record(result, received, rejection='known_prefix_changed')
            self._queue(('prefix_changed_inflight',))
            return
        self._waiting = None
        self._route = result
        self._status, self._reasons = result.status, result.reasons
        self._dependencies = {}
        for dependency in result.origin_real_dependencies:
            self._dependencies[dependency.position] = (dependency.value, False)
        for dependency in result.origin_synthetic_dependencies:
            self._dependencies[dependency.position] = (dependency.value, True)
        for leg in result.legs:
            for dependency in leg.real_dependencies:
                self._dependencies[dependency.position] = (dependency.value, False)
            for dependency in leg.synthetic_dependencies:
                self._dependencies[dependency.position] = (dependency.value, True)
        self._confirmed = set()
        self._mismatched = set()
        self._groups = self._partition(result)
        self._prefix_boundary = result.prefix_boundary
        self._valid_boundary = len(result.legs)
        self._invalid_from = None
        self._suffix_valid = True
        self._short_stamp = None
        changed = self._refresh(set(self._dependencies), adopting=True)
        self.diagnostics['adopted'] += 1
        self._record(result, received, adopted=self._clock())
        if changed:
            self._queue(('suffix_changed_inflight',))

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
        return next((first for first, end in self._groups if first <= index < end), index)

    def _origin_known(self):
        if self._route is None:
            return False
        return (all(dep.position not in self._mismatched for dep in self._route.origin_real_dependencies)
                and all(dep.position in self._confirmed and dep.position not in self._mismatched
                        for dep in self._route.origin_synthetic_dependencies))

    def _refresh(self, changes, adopting=False):
        before_refresh = self._clock()
        before = self._prefix_boundary
        changed_dependencies = []
        for position in changes.intersection(self._dependencies):
            expected, synthetic = self._dependencies[position]
            value = fact_value(self._world.cell(position))
            if synthetic and value == expected:
                self._confirmed.add(position)
            mismatch = (value != expected and
                        (not synthetic or not _search_client_unknown(value) or position in self._confirmed))
            if mismatch:
                self._mismatched.add(position)
                changed_dependencies.append(position)
            else:
                self._mismatched.discard(position)
        invalid = []
        if any(dep.position in self._mismatched for dep in (*self._route.origin_real_dependencies,
                                                          *self._route.origin_synthetic_dependencies)):
            invalid.append(0)
        for index, leg in enumerate(self._route.legs):
            if any(dep.position in self._mismatched
                   for dep in (*leg.real_dependencies, *leg.synthetic_dependencies)):
                invalid.append(self._group_start(index))
        if invalid:
            cut = min(invalid)
            self._invalid_from = cut if self._invalid_from is None else min(self._invalid_from, cut)
            self._suffix_valid = False
        self._valid_boundary = len(self._route.legs) if self._invalid_from is None else self._invalid_from
        after_dependencies = self._clock()
        self.last_parts_ns['dependency_validation_ns'] = self.last_parts_ns.get('dependency_validation_ns', 0) + after_dependencies - before_refresh
        boundary = 0
        if self._origin_known():
            for first, end in self._groups:
                if end > self._valid_boundary:
                    break
                dependencies = (dep for leg in self._route.legs[first:end]
                                for dep in leg.synthetic_dependencies)
                if any(dep.position not in self._confirmed for dep in dependencies):
                    break
                boundary = end
        self._prefix_boundary = boundary
        if boundary != before:
            self._short_stamp = None
            self.diagnostics['advances'].append(dict(sequence=self._route.sequence,
                before=before, after=boundary, version=self._version,
                at_ns=self._clock()))
        self.last_parts_ns['prefix_advance_ns'] = self.last_parts_ns.get('prefix_advance_ns', 0) + self._clock() - after_dependencies
        if not changed_dependencies:
            return ()
        if adopting:
            return ('suffix_changed_inflight',)
        prefix_cells = {dep.position for leg in self._route.legs[:before]
                        for dep in (*leg.real_dependencies, *leg.synthetic_dependencies)}
        prefix_cells.update(dep.position for dep in (*self._route.origin_real_dependencies,
                                                    *self._route.origin_synthetic_dependencies))
        if any(p in prefix_cells for p in changed_dependencies):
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

    def _prefix_faces(self):
        """Independent full fact scan for the along-route public certificate."""
        if self._route is None or not self._origin_known():
            return ()
        boundary, original = self._prefix_boundary, self._route.prefix_boundary
        faces = (tuple(face for leg in self._route.legs[:boundary] for face in leg.faces)
                 if boundary < original else (*self._route.prefix_faces,
                    *(face for leg in self._route.legs[original:boundary] for face in leg.faces)))
        result = []
        for face in faces:
            if all(fact_value(self._world.cell(dep.position)) == dep.value for dep in face.dependencies):
                if not result or result[-1] != face:
                    result.append(face)
        return tuple(result)

    def _questions(self):
        if self._route is None:
            return ()
        unresolved = tuple(dep.position for dep in self._route.origin_synthetic_dependencies
                           if dep.position not in self._confirmed and dep.position not in self._mismatched)
        if unresolved and self._route.route and self._invalid_from is None:
            source = self._route.route[0].surface_id
            return tuple((position, source) for position in sorted(set(unresolved)))
        for leg in self._route.legs[self._prefix_boundary:self._valid_boundary]:
            unresolved = tuple(dep.position for dep in leg.synthetic_dependencies
                               if dep.position not in self._confirmed and dep.position not in self._mismatched)
            if unresolved:
                return tuple((position, leg.start.surface_id) for position in sorted(set(unresolved)))
        return ()

    def _all_known(self):
        return (self._route is not None and self._suffix_valid and self._origin_known()
                and self._prefix_boundary == len(self._route.legs))

    def _short_prefix(self):
        if self._route is None or self._all_known() or self._waiting is not None:
            return
        stamp = (self._route.sequence, self._prefix_boundary)
        if stamp == self._short_stamp:
            return
        if _search_client_remaining(self._prefix_points(), self._latest.body.position) < 12.0:
            self._short_stamp = stamp
            self._queue(('short_prefix',))

    def _publish(self):
        before_view = self._clock()
        prefix = self._prefix_points()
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
        self._view = ExplorationSearchView(status=self._status, reasons=self._reasons,
            prefix_points=prefix, route=route, questions=self._questions(),
            all_known=self._all_known(), route_bounds=bounds, start_missing=missing,
            missing=() if source is None else tuple(p for p in source.missing
                if _search_client_unknown(fact_value(self._world.cell(p)))),
            prefix_boundary=self._prefix_boundary, valid_boundary=self._valid_boundary,
            suffix_valid=self._suffix_valid, sequence=0 if self._route is None else self._route.sequence,
            pending=self.pending,
            direct=self._route is not None and dict(self._route.metrics).get('normal_path') == 'direct',
            prefix_faces=self._prefix_faces())
        self.last_parts_ns['view_ns'] = self.last_parts_ns.get('view_ns', 0) + self._clock() - before_view
