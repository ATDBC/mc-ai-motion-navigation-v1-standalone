"""Known ordinary-ground graph construction and deterministic B04 planning."""
from __future__ import annotations

from mc2p.motion_nav.body_state import PLANNING_POSES, POSE_HEIGHTS
from mc2p.motion_nav.actions.profiles import ActionProfiles

from dataclasses import dataclass, replace
from enum import StrEnum
from functools import partial
import heapq
import math
import time

from mc2p.contracts.common import ContractViolation, require_identifier, require_nonnegative_int
from mc2p.motion_nav.async_work import AsyncWorkIdentity
from mc2p.motion_nav.route_costs import RouteCostSnapshot, RouteCostRecipe, RouteCostTimings
from mc2p.motion_nav.goal_reach_policy import GoalReachPolicy
from mc2p.motion_nav.air_motion import AirMotionProfile, register_air_motion_templates
from mc2p.motion_nav.controlled_drop import ControlledDropEdge, query_controlled_drop
from mc2p.motion_nav.geometry import QueryStatus, query_support, shape_owner_is_fully_covered
from mc2p.motion_nav.ground_motion import GroundMotionProfile
from mc2p.motion_nav.route_validation import (
    ground_profile_allows_walk_clearance, query_surface_walk_edge,
)
from mc2p.motion_nav.ground_modes import GroundModeProfile, NavigationUrgency
from mc2p.motion_nav.ground_traversal import (
    GroundTraversalPlan, GroundTraversalProofCache, GroundTraversalStatus,
    ground_traversal_entry_route,
    verify_ground_traversal,
)
from mc2p.motion_nav.fixed_route import FixedRoute, RoutePoint
from mc2p.motion_nav.physics_adapter import PhysicsWorldView
from mc2p.motion_nav.physics_types import JAVA_1_21_RULESET, PhysicsState
from mc2p.motion_nav.jump_gap import JumpGapEdge, query_jump_gap
from mc2p.motion_nav.jump_up import JumpUpEdge, JumpUpProfile, query_jump_up
from mc2p.motion_nav.movement_transition import (
    CancellationMode, GoalState, GoalSupport, MovementMode, MovementStateClass,
    MovementTransition, ResourceChange, ResourceState,
)
from mc2p.motion_nav.world_model import (
    Aabb, BlockPos, COLLISION_OWNER_BELOW_REACH_CELLS, CellFact, CellKnowledge,
    WORLD_SECTION_SIZE, WorldView, WorldQueryCache,
)
from mc2p.motion_nav.motion_risk import (
    MOVEMENT_DAMAGE_BUDGET_RESOURCE, TaskDamageBudget,
    conservative_plain_fall_damage_points,
)
from mc2p.motion_nav.step_transition import StepEdge, StepProfile, query_step
from mc2p.motion_nav.segment_entry import SegmentEntryWindow, MotionContinuationRequirement
from mc2p.motion_nav.support_surfaces import (
    SupportSurface, SurfaceNodeId, query_support_surfaces, surface_overlaps_region,
    standable_point_in_region,
)
from mc2p.motion_nav.thin_snow import thin_snow_ground_view


WalkNodeId = tuple[int, int, int]
_DIRECTIONS = ((-1, 0), (0, -1), (0, 1), (1, 0))
_PLANNING_TICK_SECONDS = 0.05


@dataclass(frozen=True, slots=True)
class SurfacePlannerOptions:
    first_layer_pricing: bool = True
    enabled_action_resources: bool = True
    ordinary_fast_path: bool = True
    demand_actions: bool = True
    tight_lower_bound: bool = False

    def __post_init__(self) -> None:
        if any(type(getattr(self, name)) is not bool
               for name in self.__dataclass_fields__):
            raise ContractViolation("surface planner options must be boolean")


def seconds_to_planning_ticks(seconds: float) -> int:
    """Convert a positive duration to the 20 Hz integer planning lattice."""
    if (type(seconds) not in (int, float)
            or not math.isfinite(float(seconds)) or seconds <= 0):
        raise ContractViolation("planning duration must be positive and finite")
    return max(1, math.ceil(float(seconds) / _PLANNING_TICK_SECONDS - 1.0e-12))


@dataclass(frozen=True, slots=True)
class KnownMapBounds:
    min_x: int
    max_x: int
    min_feet_y: int
    max_feet_y: int
    min_z: int
    max_z: int
    complete_scope: bool
    extra_top_clearance_cells: int = 0

    def __post_init__(self) -> None:
        if any(type(value) is not int for value in (
                self.min_x, self.max_x, self.min_feet_y, self.max_feet_y,
                self.min_z, self.max_z)):
            raise ContractViolation("known map bounds must use integer cells")
        if (self.min_x > self.max_x or self.min_feet_y > self.max_feet_y
                or self.min_z > self.max_z):
            raise ContractViolation("known map bounds are inverted")
        if type(self.complete_scope) is not bool:
            raise ContractViolation("known map completeness must be explicit")
        if (type(self.extra_top_clearance_cells) is not int
                or not 0 <= self.extra_top_clearance_cells <= 8):
            raise ContractViolation("known map extra top clearance must be within 0..8 cells")


@dataclass(frozen=True, slots=True)
class KnownMapSnapshot:
    world: WorldView
    bounds: KnownMapBounds

    def __post_init__(self) -> None:
        if type(self.world) is not WorldView or type(self.bounds) is not KnownMapBounds:
            raise ContractViolation("known map snapshot requires a detached view and bounds")
        if self.world._owner is not None:
            raise ContractViolation("known map snapshot cannot retain the live world owner")

    @property
    def snapshot_id(self) -> str:
        bounds = self.bounds
        return "/".join((
            self.world.session.value,
            str(self.world.geometry_revision),
            str(self.world.evidence_revision),
            f"{bounds.min_x},{bounds.max_x}",
            f"{bounds.min_feet_y},{bounds.max_feet_y}",
            f"{bounds.min_z},{bounds.max_z}",
            str(bounds.extra_top_clearance_cells),
        ))


class SnapshotBuildStatus(StrEnum):
    BUILDING = "building"
    COMPLETE = "complete"
    STALE = "stale"


@dataclass(frozen=True, slots=True)
class SnapshotBuildProgress:
    status: SnapshotBuildStatus
    scanned_cells: int
    total_cells: int
    snapshot: KnownMapSnapshot | None = None
    missing_cells: tuple[BlockPos, ...] = ()


class KnownMapSnapshotBuilder:
    """Copy one planning prism in caller-chosen bounded slices."""

    def __init__(self, source: WorldView, bounds: KnownMapBounds) -> None:
        if type(source) is not WorldView or type(bounds) is not KnownMapBounds:
            raise ContractViolation("snapshot builder requires a world view and bounds")
        self._session = source.session
        self._geometry_revision = source.geometry_revision
        self._evidence_revision = source.evidence_revision
        self._bounds = bounds
        self._owner_reach = COLLISION_OWNER_BELOW_REACH_CELLS
        self._width = bounds.max_x - bounds.min_x + 1
        # Every snapshot includes support below the lowest feet level and the
        # two body cells at the highest feet level.  Abilities that rise above
        # that volume must request their own additional top clearance.
        self._height = (bounds.max_feet_y - bounds.min_feet_y + 3
                        + bounds.extra_top_clearance_cells
                        + self._owner_reach)
        self._depth = bounds.max_z - bounds.min_z + 1
        self._total = self._width * self._depth * self._height
        minimum_y = bounds.min_feet_y - 1 - self._owner_reach
        maximum_y = minimum_y + self._height - 1
        sections = tuple(
            (section_x, section_y, section_z)
            for section_x in range(
                bounds.min_x // WORLD_SECTION_SIZE,
                bounds.max_x // WORLD_SECTION_SIZE + 1,
            )
            for section_y in range(
                minimum_y // WORLD_SECTION_SIZE,
                maximum_y // WORLD_SECTION_SIZE + 1,
            )
            for section_z in range(
                bounds.min_z // WORLD_SECTION_SIZE,
                bounds.max_z // WORLD_SECTION_SIZE + 1,
            )
        )
        self._section_geometry_revisions = source.geometry_revisions(sections)
        self._index = 0
        self._facts: dict[BlockPos, CellFact] = {}
        # `_position` visits cells in BlockPos tuple order. Keeping unknown
        # cells in that order avoids one unbounded sort on the completion tick.
        self._unknown_positions: list[BlockPos] = []
        self._unknown_finalize_index = 0
        self._first_relevant_unknown: BlockPos | None = None
        self._complete: KnownMapSnapshot | None = None
        self._stale = False

    def _position(self, index: int) -> BlockPos:
        x_offset, remainder = divmod(index, self._height * self._depth)
        layer, z_offset = divmod(remainder, self._depth)
        return (self._bounds.min_x + x_offset,
                self._bounds.min_feet_y - 1 - self._owner_reach + layer,
                self._bounds.min_z + z_offset)

    def contains_position(self, position: BlockPos) -> bool:
        """Return whether a cell belongs to the declared snapshot prism."""
        x, y, z = position
        minimum_y = (
            self._bounds.min_feet_y - 1 - self._owner_reach
        )
        maximum_y = minimum_y + self._height - 1
        return (
            self._bounds.min_x <= x <= self._bounds.max_x
            and minimum_y <= y <= maximum_y
            and self._bounds.min_z <= z <= self._bounds.max_z
        )

    def was_scanned(self, position: BlockPos) -> bool:
        """Return whether the current partial copy already read this cell."""
        if not self.contains_position(position):
            return False
        x, y, z = position
        minimum_y = self._bounds.min_feet_y - 1 - self._owner_reach
        index = (
            (x - self._bounds.min_x) * self._height * self._depth
            + (y - minimum_y) * self._depth
            + (z - self._bounds.min_z)
        )
        return index < self._index

    def copied_fact(self, position: BlockPos) -> CellFact | None:
        """Return a copied known fact; scanned unknown cells return ``None``."""
        if not self.was_scanned(position):
            return None
        return self._facts.get(position)

    def accept_changes_outside_bounds(
        self,
        source: WorldView,
        changed_cells: tuple[BlockPos, ...],
    ) -> bool:
        """Refresh section versions when every reported change is irrelevant.

        Section revisions are deliberately coarse.  A change in the same
        section must not restart a bounded copy when the caller can prove all
        changed cells lie outside this builder's prism.
        """
        if type(source) is not WorldView or type(changed_cells) is not tuple or source.session != self._session:
            return False
        complete_changes = source.changes_since(self._geometry_revision)
        if (complete_changes is None
                or any(self.contains_position(position) for position in complete_changes)):
            return False
        self._section_geometry_revisions = source.geometry_revisions(
            section for section, _ in self._section_geometry_revisions
        )
        self._geometry_revision = source.geometry_revision
        self._evidence_revision = source.evidence_revision
        self._stale = False
        return True

    def _unknown_affects_scope(self, position: BlockPos) -> bool:
        x, y, z = position
        # A known solid full cube directly above hides every collision owner
        # below it from the player's body and support queries.
        for cover_y in range(y + 1, self._bounds.min_feet_y):
            cover = self._facts.get((x, cover_y, z))
            if (cover is not None and cover.knowledge is CellKnowledge.BLOCK
                    and cover.block is not None
                    and cover.block.collision_kind == "full_cube"
                    and not cover.block.fluid):
                return False
        return True

    def advance(self, source: WorldView, maximum_cells: int) -> SnapshotBuildProgress:
        if type(source) is not WorldView:
            raise ContractViolation("snapshot advance requires a world view")
        if type(maximum_cells) is not int or maximum_cells < 1:
            raise ContractViolation("snapshot cell budget must be positive")
        if self._complete is not None:
            return SnapshotBuildProgress(
                SnapshotBuildStatus.COMPLETE, self._total, self._total, self._complete,
            )
        if (self._stale or source.session != self._session
                or source.geometry_revisions(
                    section for section, _ in self._section_geometry_revisions
                ) != self._section_geometry_revisions):
            self._stale = True
            return SnapshotBuildProgress(
                SnapshotBuildStatus.STALE, self._index, self._total,
            )
        start = self._index
        stop = min(self._total, self._index + maximum_cells)
        try:
            while self._index < stop:
                position = self._position(self._index)
                fact = source.cell(position)
                if fact.knowledge is CellKnowledge.UNKNOWN:
                    self._unknown_positions.append(position)
                else:
                    self._facts[position] = fact
                self._index += 1
        except ContractViolation:
            self._stale = True
            return SnapshotBuildProgress(
                SnapshotBuildStatus.STALE, self._index, self._total,
            )
        consumed = self._index - start
        if self._index < self._total:
            return SnapshotBuildProgress(
                SnapshotBuildStatus.BUILDING, self._index, self._total,
            )
        finalize_stop = min(
            len(self._unknown_positions),
            self._unknown_finalize_index + maximum_cells - consumed,
        )
        while self._unknown_finalize_index < finalize_stop:
            position = self._unknown_positions[self._unknown_finalize_index]
            self._unknown_finalize_index += 1
            if self._unknown_affects_scope(position):
                self._first_relevant_unknown = position
                # One relevant unknown is enough to prove that the scope is
                # incomplete.  Returning that stable representative lets the
                # information loop acquire facts incrementally and avoids an
                # O(all unknown cells) completion spike.
                self._unknown_finalize_index = len(self._unknown_positions)
                break
        if self._unknown_finalize_index < len(self._unknown_positions):
            return SnapshotBuildProgress(
                SnapshotBuildStatus.BUILDING, self._index, self._total,
            )
        actual_bounds = KnownMapBounds(
            self._bounds.min_x, self._bounds.max_x,
            self._bounds.min_feet_y, self._bounds.max_feet_y,
            self._bounds.min_z, self._bounds.max_z,
            self._bounds.complete_scope
                and self._first_relevant_unknown is None,
            self._bounds.extra_top_clearance_cells,
        )
        # Every fact was already validated while it was copied under the
        # caller's per-step budget. Transfer the owned dictionary in O(1)
        # instead of validating and copying the whole prism on the last step.
        facts = self._facts
        self._facts = {}
        detached = WorldView(
            self._session, self._geometry_revision, self._evidence_revision,
            None, facts,
        )
        self._complete = KnownMapSnapshot(detached, actual_bounds)
        return SnapshotBuildProgress(
            SnapshotBuildStatus.COMPLETE, self._total, self._total,
            self._complete,
            (() if self._first_relevant_unknown is None else
             (self._first_relevant_unknown,)),
        )


@dataclass(frozen=True, slots=True)
class _SearchResult:
    # Physical edge sum (seconds for legacy graphs, ticks for surface graphs).
    # Selection score alone determines queue order and label dominance.
    path: tuple[WalkNodeId, ...]
    segments: tuple
    cost_seconds: float | None
    final_resources: ResourceState | None
    expanded: int
    timed_out: bool = False
    selection_score: float | None = None
    boundary: _ExplorationBoundary | None = None
    continuation: tuple = ()
    continuation_facts: tuple = ()
    blocked_facts: tuple = ()
    exploration_stats: tuple = ()
    planned_placement: tuple | None = None


@dataclass(frozen=True, slots=True)
class _ExplorationBoundary:
    action: tuple
    target: tuple[float, float, float]
    questions: tuple[BlockPos, ...]
    step_ticks: int
    assumptions: tuple


_PLANNING_PRIORITY_UNITS_PER_SECOND = 1_000_000


def _planning_priority_units(seconds: float) -> int:
    """Use one deterministic microsecond lattice for A* queue ordering."""
    return int(round(seconds * _PLANNING_PRIORITY_UNITS_PER_SECOND))


def _planning_queue_key(start: PlannerStateKey, goal: SurfaceNodeId):
    start_x, start_z = start.node_id.column_x, start.node_id.column_z
    dx, dz = goal.column_x - start_x, goal.column_z - start_z
    span = dx * dx + dz * dz

    def priority(state: PlannerStateKey, cost: float, estimate: float,
                 serial: int) -> tuple[int, float, float, int]:
        x = state.node_id.column_x - start_x
        z = state.node_id.column_z - start_z
        t = min(1., max(0., (x * dx + z * dz) / span)) if span else 0.
        distance = math.hypot(x - t * dx, z - t * dz)
        return _planning_priority_units(cost + estimate), -cost, distance, serial

    return priority


def _resource_aware_search(
    start: PlannerStateKey,
    goal: SurfaceNodeId,
    initial_resources: ResourceState,
    minimum_resources: ResourceState,
    maximum_expansions: int,
    heuristic,
    outgoing,
    maximum_planning_seconds: float = 1.0,
    *,
    goal_test=None,
    next_states=None,
    edge_cost=None,
    physical_edge_cost=None,
) -> _SearchResult:
    """A* over nondominated (node, remaining-resources) labels."""
    deadline_ns = time.perf_counter_ns() + int(maximum_planning_seconds * 1e9)
    serial = 0
    priority = _planning_queue_key(start, goal)
    frontier = [(*priority(start, 0.0, heuristic(start), serial), 0.0,
                 start, initial_resources)]
    labels: dict[PlannerStateKey, list[tuple[float, ResourceState]]] = {
        start: [(0.0, initial_resources)],
    }
    previous = {}
    expanded = 0
    while frontier:
        if time.perf_counter_ns() >= deadline_ns:
            return _SearchResult((), (), None, None, expanded, True)
        _, _, _, _, cost, current, resources = heapq.heappop(frontier)
        if not any(abs(cost - known_cost) <= 1.0e-12 and resources == known_resources
                   for known_cost, known_resources in labels.get(current, ())):
            continue
        if (goal_test(current) if goal_test is not None else current == goal):
            key = (current, resources)
            path = [current]
            segments = []
            while path[-1] != start:
                prior, segment = previous[key]
                segments.append(segment)
                path.append(prior[0])
                key = prior
            path.reverse()
            segments.reverse()
            return _SearchResult(
                tuple(path), tuple(segments),
                sum(segment.cost_seconds if physical_edge_cost is None
                    else physical_edge_cost(segment) for segment in segments),
                resources, expanded, selection_score=cost,
            )
        expanded += 1
        if expanded > maximum_expansions:
            return _SearchResult((), (), None, None, expanded, True)
        for segment in outgoing(current):
            transition = getattr(segment, "transition", None)
            if (transition is not None
                    and not resources.at_least(transition.minimum_entry_resources)):
                continue
            updated = resources.apply(
                segment.resource_change, minimum_resources, initial_resources,
            )
            if updated is None:
                continue
            candidate = cost + (
                segment.cost_seconds if edge_cost is None else edge_cost(segment)
            )
            successors = (
                next_states(current, segment) if next_states is not None
                else (segment.end,)
            )
            for successor in successors:
                existing = labels.setdefault(successor, [])
                if any(
                    known_cost <= candidate + 1.0e-12
                    and known_resources.dominates(updated)
                    for known_cost, known_resources in existing
                ):
                    continue
                existing[:] = [
                    (known_cost, known_resources)
                    for known_cost, known_resources in existing
                    if not (candidate <= known_cost + 1.0e-12
                            and updated.dominates(known_resources))
                ]
                existing.append((candidate, updated))
                previous[(successor, updated)] = ((current, resources), segment)
                serial += 1
                heapq.heappush(
                    frontier,
                    (*priority(successor, candidate, heuristic(successor), serial),
                     candidate, successor, updated),
                )
    return _SearchResult((), (), None, None, expanded)


def _plain_search(
    start,
    goal,
    initial_resources: ResourceState,
    maximum_expansions: int,
    heuristic,
    outgoing,
    maximum_planning_seconds: float = 1.0,
    *,
    goal_test=None,
    next_states=None,
    edge_cost=None,
    physical_edge_cost=None,
) -> _SearchResult:
    """A* for paths whose transitions neither require nor change resources."""
    deadline_ns = time.perf_counter_ns() + int(maximum_planning_seconds * 1e9)
    serial = 0
    priority = _planning_queue_key(start, goal)
    frontier = [(*priority(start, 0.0, heuristic(start), serial), 0.0, start)]
    costs = {start: 0.0}
    previous = {}
    expanded = 0
    while frontier:
        if time.perf_counter_ns() >= deadline_ns:
            return _SearchResult((), (), None, None, expanded, True)
        _, _, _, _, cost, current = heapq.heappop(frontier)
        if cost > costs.get(current, math.inf) + 1.0e-12:
            continue
        if (goal_test(current) if goal_test is not None else current == goal):
            path = [current]
            segments = []
            while path[-1] != start:
                prior, segment = previous[path[-1]]
                segments.append(segment)
                path.append(prior)
            path.reverse()
            segments.reverse()
            return _SearchResult(
                tuple(path), tuple(segments),
                sum(segment.cost_seconds if physical_edge_cost is None
                    else physical_edge_cost(segment) for segment in segments),
                initial_resources, expanded, selection_score=cost,
            )
        expanded += 1
        if expanded > maximum_expansions:
            return _SearchResult((), (), None, None, expanded, True)
        for segment in outgoing(current):
            candidate = cost + (
                segment.cost_seconds if edge_cost is None else edge_cost(segment)
            )
            successors = (
                next_states(current, segment) if next_states is not None
                else (segment.end,)
            )
            for successor in successors:
                if candidate + 1.0e-12 >= costs.get(successor, math.inf):
                    continue
                costs[successor] = candidate
                previous[successor] = current, segment
                serial += 1
                heapq.heappush(
                    frontier,
                    (*priority(successor, candidate, heuristic(successor), serial),
                     candidate, successor),
                )
    return _SearchResult((), (), None, None, expanded)


def _walk_transition(
    profile: GroundMotionProfile,
    cost_seconds: float,
    dependencies: tuple[BlockPos, ...],
    *,
    mode_profile: GroundModeProfile | None = None,
) -> MovementTransition:
    mode = mode_profile.mode if mode_profile is not None else MovementMode.WALK
    pose = (sorted(mode_profile.poses)[0]
            if mode_profile is not None else "standing")
    state = MovementStateClass(
        mode, pose, 0.0,
        profile.maximum_speed_blocks_per_second,
    )
    return MovementTransition(
        f"{profile.profile_id}/{mode.value}", profile.environment_id,
        mode, state, (state,), cost_seconds, dependencies,
        ResourceChange(), CancellationMode.GROUND_STOP,
        CancellationMode.GROUND_STOP,
        trajectory_profile_id=profile.profile_id,
        risk_tags=frozenset(),
        minimum_entry_resources=(
            ResourceState((("food_points", float(mode_profile.minimum_food_points)),))
            if mode_profile is not None and mode_profile.minimum_food_points > 0
            else ResourceState()
        ),
    )


def _jump_transition(
    profile: JumpUpProfile,
    dependencies: tuple[BlockPos, ...],
) -> MovementTransition:
    entry = MovementStateClass(
        MovementMode.JUMP_UP, "standing", 0.0,
        profile.maximum_entry_speed_blocks_per_second,
    )
    exit_state = MovementStateClass(
        MovementMode.WALK, "standing", 0.0,
        profile.maximum_exit_speed_blocks_per_second,
    )
    return MovementTransition(
        f"{profile.profile_id}/jump-up", profile.environment_id,
        MovementMode.JUMP_UP, entry, (exit_state,), profile.cost_seconds,
        dependencies, ResourceChange(), CancellationMode.SAFE_LANDING,
        CancellationMode.SAFE_LANDING,
        trajectory_profile_id=profile.profile_id,
        risk_tags=frozenset(),
    )


@dataclass(frozen=True, slots=True)
class SurfaceNode:
    surface: SupportSurface

    @property
    def node_id(self) -> SurfaceNodeId:
        return self.surface.node_id

    @property
    def position(self) -> tuple[float, float, float]:
        return self.surface.position

    @property
    def dependencies(self) -> tuple[BlockPos, ...]:
        return self.surface.dependencies


@dataclass(frozen=True, slots=True)
class SurfaceWalkEdge:
    start: SurfaceNodeId
    end: SurfaceNodeId
    cost_seconds: float
    dependencies: tuple[BlockPos, ...]
    transition: MovementTransition
    requires_ground_traversal_proof: bool = False
    body_height_blocks: float = 1.8

    def __post_init__(self) -> None:
        if type(self.start) is not SurfaceNodeId or type(self.end) is not SurfaceNodeId:
            raise ContractViolation("surface walk edge requires surface node ids")
        if (type(self.cost_seconds) not in (int, float)
                or not math.isfinite(float(self.cost_seconds))
                or self.cost_seconds <= 0):
            raise ContractViolation("surface walk edge cost must be positive")
        if type(self.dependencies) is not tuple or type(self.transition) is not MovementTransition:
            raise ContractViolation("surface walk edge requires immutable typed facts")
        if type(self.requires_ground_traversal_proof) is not bool:
            raise ContractViolation("surface walk proof requirement must be explicit")
        if (type(self.body_height_blocks) not in (int, float)
                or not math.isfinite(float(self.body_height_blocks))
                or self.body_height_blocks <= 0):
            raise ContractViolation("surface walk body height must be positive")

    @property
    def resource_change(self) -> ResourceChange:
        return self.transition.resource_change


@dataclass(frozen=True, slots=True)
class SurfaceJumpUpEdge:
    start: SurfaceNodeId
    end: SurfaceNodeId
    jump_edge: JumpUpEdge
    entry_window: SegmentEntryWindow

    def __post_init__(self) -> None:
        if type(self.start) is not SurfaceNodeId or type(self.end) is not SurfaceNodeId:
            raise ContractViolation("surface JumpUp edge requires surface node ids")
        if type(self.jump_edge) is not JumpUpEdge:
            raise ContractViolation("surface JumpUp edge requires a calibrated JumpUp edge")
        if type(self.entry_window) is not SegmentEntryWindow:
            raise ContractViolation("surface JumpUp edge requires its calibrated entry")

    @property
    def cost_seconds(self) -> float:
        return self.jump_edge.cost_seconds

    @property
    def dependencies(self) -> tuple[BlockPos, ...]:
        return self.jump_edge.dependencies

    @property
    def transition(self) -> MovementTransition | None:
        return self.jump_edge.transition

    @property
    def resource_change(self) -> ResourceChange:
        return self.jump_edge.resource_change


@dataclass(frozen=True, slots=True)
class SurfaceJumpGapEdge:
    start: SurfaceNodeId
    end: SurfaceNodeId
    air_edge: JumpGapEdge
    entry_window: SegmentEntryWindow

    def __post_init__(self) -> None:
        if type(self.start) is not SurfaceNodeId or type(self.end) is not SurfaceNodeId:
            raise ContractViolation("surface gap jump edge requires surface node ids")
        if type(self.air_edge) is not JumpGapEdge:
            raise ContractViolation("surface gap jump requires a calibrated edge")
        if type(self.entry_window) is not SegmentEntryWindow:
            raise ContractViolation("surface gap jump requires its calibrated entry")

    @property
    def cost_seconds(self) -> float:
        return self.air_edge.cost_seconds

    @property
    def dependencies(self) -> tuple[BlockPos, ...]:
        return self.air_edge.dependencies

    @property
    def transition(self) -> MovementTransition | None:
        return self.air_edge.transition

    @property
    def resource_change(self) -> ResourceChange:
        return self.air_edge.resource_change


@dataclass(frozen=True, slots=True)
class SurfaceControlledDropEdge:
    start: SurfaceNodeId
    end: SurfaceNodeId
    air_edge: ControlledDropEdge
    entry_window: SegmentEntryWindow
    predicted_damage_points: float = 0.0

    def __post_init__(self) -> None:
        if type(self.start) is not SurfaceNodeId or type(self.end) is not SurfaceNodeId:
            raise ContractViolation("surface controlled drop edge requires surface node ids")
        if type(self.air_edge) is not ControlledDropEdge:
            raise ContractViolation("surface controlled drop requires a calibrated edge")
        if type(self.entry_window) is not SegmentEntryWindow:
            raise ContractViolation("surface controlled drop requires its calibrated entry")
        if (type(self.predicted_damage_points) not in (int, float)
                or not math.isfinite(float(self.predicted_damage_points))
                or self.predicted_damage_points < 0):
            raise ContractViolation(
                "surface controlled drop damage must be finite and nonnegative"
            )

    @property
    def cost_seconds(self) -> float:
        return self.air_edge.cost_seconds

    @property
    def dependencies(self) -> tuple[BlockPos, ...]:
        return self.air_edge.dependencies

    @property
    def transition(self) -> MovementTransition | None:
        return self.air_edge.transition

    @property
    def resource_change(self) -> ResourceChange:
        values = dict(self.air_edge.resource_change.deltas)
        if self.predicted_damage_points > 0:
            values[MOVEMENT_DAMAGE_BUDGET_RESOURCE] = (
                values.get(MOVEMENT_DAMAGE_BUDGET_RESOURCE, 0.0)
                - float(self.predicted_damage_points)
            )
        return ResourceChange(tuple(sorted(values.items())))


SurfaceEdge = (
    SurfaceWalkEdge | StepEdge | SurfaceJumpUpEdge
    | SurfaceJumpGapEdge | SurfaceControlledDropEdge
)


@dataclass(frozen=True, slots=True)
class PlannerStateKey:
    """Finite search distinctions that must survive at one surface node."""

    node_id: SurfaceNodeId
    movement_mode: MovementMode | None
    pose: str | None
    heading: tuple[int, int] | None = None
    speed_interval: tuple[float, float] | None = None
    first_ground_run: bool = True
    joint_arrival: tuple[tuple[int, int], ...] = ()

    def __post_init__(self) -> None:
        if type(self.node_id) is not SurfaceNodeId:
            raise ContractViolation("planner state requires a surface node")
        if self.movement_mode is not None and type(self.movement_mode) is not MovementMode:
            raise ContractViolation("planner state movement mode must be typed")
        if self.pose is not None:
            require_identifier(self.pose, "planner state pose")
        if (self.heading is not None
                and (type(self.heading) is not tuple or len(self.heading) != 2
                     or any(value not in (-1, 0, 1) for value in self.heading)
                     or sum(abs(value) for value in self.heading) != 1)):
            raise ContractViolation("planner state heading must be cardinal")
        if (self.speed_interval is not None
                and (type(self.speed_interval) is not tuple
                     or len(self.speed_interval) != 2
                     or any(type(value) not in (int, float)
                            or not math.isfinite(float(value))
                            for value in self.speed_interval)
                     or not 0 <= self.speed_interval[0] <= self.speed_interval[1])):
            raise ContractViolation("planner state speed interval is invalid")
        if type(self.first_ground_run) is not bool:
            raise ContractViolation("planner ground-run state must be bool")


def _edge_requires_ground_traversal_proof(edge: SurfaceEdge) -> bool:
    from mc2p.motion_nav.actions.registry import ACTION_REGISTRY
    return ACTION_REGISTRY.for_edge(type(edge)).edge_requires_ground_traversal_proof(edge)


def _edge_is_varying_height_walk(
    edge: SurfaceEdge, nodes: dict[SurfaceNodeId, SurfaceNode],
) -> bool:
    return (type(edge) is SurfaceWalkEdge
            and abs(nodes[edge.start].position[1] - nodes[edge.end].position[1]) > 1e-6)


def _edge_forms_ground_traversal_run(edge: SurfaceEdge) -> bool:
    from mc2p.motion_nav.actions.registry import ACTION_REGISTRY
    return ACTION_REGISTRY.for_edge(type(edge)).forms_ground_traversal_run


def _surface_edge_identity(edge: SurfaceEdge) -> tuple:
    transition = edge.transition
    transition_id = transition.transition_id if transition is not None else ""
    from mc2p.motion_nav.actions.registry import ACTION_REGISTRY
    profile_id = ACTION_REGISTRY.for_edge(type(edge)).edge_identity_profile_id(edge)
    return (
        edge.start, edge.end, type(edge).__name__,
        profile_id or "", transition_id,
    )


@dataclass(frozen=True, slots=True)
class SurfaceGraph:
    world_session: str
    geometry_revision: int
    bounds: KnownMapBounds
    nodes: tuple[SurfaceNode, ...]
    edges: tuple[SurfaceEdge, ...]
    has_unsupported: bool
    ground_profile: GroundMotionProfile | None = None

    def __post_init__(self) -> None:
        require_identifier(self.world_session, "surface graph world session")
        require_nonnegative_int(self.geometry_revision, "surface graph geometry revision")
        if type(self.bounds) is not KnownMapBounds:
            raise ContractViolation("surface graph requires known bounds")
        if type(self.nodes) is not tuple or any(type(node) is not SurfaceNode for node in self.nodes):
            raise ContractViolation("surface graph nodes must be immutable")
        from mc2p.motion_nav.actions.registry import ACTION_REGISTRY
        if type(self.edges) is not tuple or any(
                type(edge) not in ACTION_REGISTRY.registered_edge_types for edge in self.edges):
            raise ContractViolation("surface graph edges must be immutable")
        ids = tuple(node.node_id for node in self.nodes)
        if ids != tuple(sorted(set(ids))):
            raise ContractViolation("surface graph nodes must be sorted and unique")
        known = set(ids)
        if any(edge.start not in known or edge.end not in known for edge in self.edges):
            raise ContractViolation("surface edge references a missing node")
        edge_keys = tuple(_surface_edge_identity(edge) for edge in self.edges)
        if edge_keys != tuple(sorted(set(edge_keys))):
            raise ContractViolation("surface graph edges must be sorted and unique")
        if type(self.has_unsupported) is not bool:
            raise ContractViolation("surface graph unsupported flag must be explicit")
        if (self.ground_profile is not None
                and type(self.ground_profile) is not GroundMotionProfile):
            raise ContractViolation("surface graph ground profile must be typed")

    @property
    def complete_scope(self) -> bool:
        return self.bounds.complete_scope


class SurfacePlanningStatus(StrEnum):
    COMPLETE = "complete"
    COSTS_READY = "costs_ready"
    NO_GRAPH_SEARCH_NEEDED = "no_graph_search_needed"
    NO_KNOWN_ROUTE = "no_known_route"
    NO_ROUTE_WITHIN_COMPLETE_SCOPE = "no_route_within_complete_scope"
    SCOPE_TOO_SMALL = "scope_too_small"
    TIMEOUT = "timeout"
    UNSUPPORTED = "unsupported"
    INTERNAL_ERROR = "internal_error"


class PlanningBlockerKind(StrEnum):
    SUPPORT = "support"
    CLEARANCE = "clearance"
    SWEEP = "sweep"
    ACTION_PRECONDITION = "action_precondition"


class PlanningFactRequirementKind(StrEnum):
    """Finite fact queries used by the current information workflow."""

    CELL_KNOWLEDGE = "cell_knowledge"
    LANDING_VISUAL_EVIDENCE = "landing_visual_evidence"


@dataclass(frozen=True, slots=True)
class PlanningFactRequirement:
    kind: PlanningFactRequirementKind
    position: BlockPos

    def __post_init__(self) -> None:
        if type(self.kind) is not PlanningFactRequirementKind:
            raise ContractViolation("planning fact requirement kind must be typed")
        if (type(self.position) is not tuple or len(self.position) != 3
                or any(type(value) is not int for value in self.position)):
            raise ContractViolation(
                "planning fact requirement position must be an integer triple"
            )


class PlanningFrontierKind(StrEnum):
    START = "start"
    GOAL = "goal"
    SEARCH_EDGE = "search_edge"
    ACTION = "action"


@dataclass(frozen=True, slots=True)
class PlanningBlocker:
    position: BlockPos
    kind: PlanningBlockerKind
    requirement_key: str
    frontier_kind: PlanningFrontierKind
    frontier_key: str
    requirement: PlanningFactRequirement | None = None

    def __post_init__(self) -> None:
        if (type(self.position) is not tuple or len(self.position) != 3
                or any(type(value) is not int for value in self.position)):
            raise ContractViolation("planning blocker position must be an integer triple")
        if type(self.kind) is not PlanningBlockerKind:
            raise ContractViolation("planning blocker kind must be typed")
        if type(self.frontier_kind) is not PlanningFrontierKind:
            raise ContractViolation("planning blocker frontier kind must be typed")
        if not self.requirement_key or not self.frontier_key:
            raise ContractViolation("planning blocker keys must be non-empty")
        if (self.requirement is not None
                and type(self.requirement) is not PlanningFactRequirement):
            raise ContractViolation("planning blocker requirement must be typed")
        if (self.requirement is not None
                and self.requirement.position != self.position):
            raise ContractViolation(
                "planning blocker requirement must address the blocker position"
            )

    @property
    def fact_requirement(self) -> PlanningFactRequirement:
        return self.requirement or PlanningFactRequirement(
            PlanningFactRequirementKind.CELL_KNOWLEDGE,
            self.position,
        )

    @property
    def blocker_key(self) -> tuple[BlockPos, str, str]:
        return self.position, self.requirement_key, self.frontier_key


@dataclass(frozen=True, slots=True)
class PlanningInformationNeed:
    world_session_id: str
    snapshot_id: str
    request_id: str
    goal_id: str
    goal_revision: int
    selection_revision: int
    blockers: tuple[PlanningBlocker, ...]
    truncated: bool

    def __post_init__(self) -> None:
        require_identifier(self.world_session_id, "planning information world session")
        if not self.snapshot_id:
            raise ContractViolation("planning information snapshot id must be non-empty")
        require_identifier(self.request_id, "planning information request id")
        require_identifier(self.goal_id, "planning information goal id")
        require_nonnegative_int(self.goal_revision, "planning information goal revision")
        require_nonnegative_int(
            self.selection_revision, "planning information selection revision",
        )
        if (type(self.blockers) is not tuple or not self.blockers
                or len(self.blockers) > 128
                or any(type(blocker) is not PlanningBlocker for blocker in self.blockers)):
            raise ContractViolation(
                "planning information blockers must contain 1..128 typed facts"
            )
        keys = tuple(blocker.blocker_key for blocker in self.blockers)
        if len(set(keys)) != len(keys):
            raise ContractViolation("planning information blockers must be unique")
        if type(self.truncated) is not bool:
            raise ContractViolation("planning information truncation must be explicit")


@dataclass(frozen=True, slots=True)
class SurfacePlanningRequest:
    sequence: int
    request_id: str
    goal_id: str
    goal_revision: int
    world_session: str
    start: SurfaceNodeId
    goal: SurfaceNodeId
    maximum_expansions: int = 100_000
    initial_resources: ResourceState = ResourceState()
    minimum_resources: ResourceState = ResourceState()
    goal_state: GoalState | None = None
    maximum_planning_seconds: float = 1.0
    damage_budget: TaskDamageBudget = TaskDamageBudget()
    entry_physics_state: PhysicsState | None = None
    work_identity: AsyncWorkIdentity | None = None
    urgency: NavigationUrgency = NavigationUrgency.DEFAULT
    reach_policy: GoalReachPolicy = GoalReachPolicy.COMPLETE_ON_REACH
    route_costs: RouteCostSnapshot | None = None
    cost_recipe: RouteCostRecipe | None = None
    costs_enabled: bool = False
    build_costs_only: bool = False
    preparation_started_ns: int = 0
    scope_columns: tuple[int, int, int, int] | None = None

    def __post_init__(self) -> None:
        if self.cost_recipe is not None:
            if self.route_costs is not None or not isinstance(self.cost_recipe, RouteCostRecipe):
                raise ContractViolation("use either a cost snapshot or a recipe")
        if self.route_costs is not None or self.cost_recipe is not None:
            object.__setattr__(self, "costs_enabled", True)
        if self.build_costs_only and self.cost_recipe is None:
            raise ContractViolation("cost-only requests require a recipe")
        require_nonnegative_int(self.preparation_started_ns, "planning preparation time")
        if self.route_costs is not None and type(self.route_costs) is not RouteCostSnapshot:
            raise ContractViolation("surface planning route costs must be a frozen snapshot")
        if type(self.urgency) is not NavigationUrgency:
            raise ContractViolation("surface planning urgency must be typed")
        if type(self.reach_policy) is not GoalReachPolicy:
            raise ContractViolation("surface planning goal reach policy must be typed")
        require_nonnegative_int(self.sequence, "surface planning request sequence")
        require_identifier(self.request_id, "surface planning request id")
        require_identifier(self.goal_id, "surface planning goal id")
        require_nonnegative_int(self.goal_revision, "surface planning goal revision")
        require_identifier(self.world_session, "surface planning world session")
        if type(self.start) is not SurfaceNodeId or type(self.goal) is not SurfaceNodeId:
            raise ContractViolation("surface planning requires surface node ids")
        if type(self.maximum_expansions) is not int or not 1 <= self.maximum_expansions <= 1_000_000:
            raise ContractViolation("surface planning expansion budget is invalid")
        if (type(self.maximum_planning_seconds) not in (int, float)
                or not math.isfinite(float(self.maximum_planning_seconds))
                or not 0 < self.maximum_planning_seconds <= 60):
            raise ContractViolation(
                "surface planning wall-clock budget must be within (0, 60] seconds"
            )
        if (type(self.initial_resources) is not ResourceState
                or type(self.minimum_resources) is not ResourceState):
            raise ContractViolation("surface planning resources must use resource states")
        if not self.initial_resources.at_least(self.minimum_resources):
            raise ContractViolation("surface planning initial resources are below the minimum")
        if type(self.damage_budget) is not TaskDamageBudget:
            raise ContractViolation("surface planning damage budget must be typed")
        reserved = MOVEMENT_DAMAGE_BUDGET_RESOURCE
        initial_values = tuple(
            item for item in self.initial_resources.values if item[0] != reserved
        )
        minimum_values = tuple(
            item for item in self.minimum_resources.values if item[0] != reserved
        )
        if self.damage_budget.maximum_expected_damage_points > 0:
            object.__setattr__(self, "initial_resources", ResourceState(tuple(sorted((
                *initial_values,
                (reserved, self.damage_budget.maximum_expected_damage_points),
            )))))
            object.__setattr__(self, "minimum_resources", ResourceState(tuple(sorted((
                *minimum_values,
                (reserved, 0.0),
            )))))
        else:
            object.__setattr__(self, "initial_resources", ResourceState(initial_values))
            object.__setattr__(self, "minimum_resources", ResourceState(minimum_values))
        if (self.entry_physics_state is not None
                and type(self.entry_physics_state) is not PhysicsState):
            raise ContractViolation("surface planning entry state must be typed")
        if (self.work_identity is not None
                and type(self.work_identity) is not AsyncWorkIdentity):
            raise ContractViolation("surface planning work identity must be typed")
        if self.goal_state is not None:
            if type(self.goal_state) is not GoalState:
                raise ContractViolation("surface planning goal state must be typed")
            if not self.minimum_resources.at_least(self.goal_state.minimum_resources):
                raise ContractViolation("surface planning minimum omits the goal requirement")
            if self.goal_state.risk_policy_id != self.damage_budget.risk_policy_id:
                raise ContractViolation(
                    "surface planning goal and damage budget use different policies"
                )


class SurfaceSearchNeed(StrEnum):
    GRAPH_SEARCH = "graph_search"
    SAME_SUPPORT_LOCAL_GOAL = "same_support_local_goal"


def surface_search_need(request: SurfacePlanningRequest) -> SurfaceSearchNeed:
    """A matching support node needs a local goal check, not an empty graph route."""
    if type(request) is not SurfacePlanningRequest:
        raise ContractViolation("surface search need requires a typed request")
    return (SurfaceSearchNeed.SAME_SUPPORT_LOCAL_GOAL
            if request.start == request.goal else SurfaceSearchNeed.GRAPH_SEARCH)


@dataclass(frozen=True, slots=True)
class SurfaceRouteCandidate:
    request_sequence: int
    request_id: str
    goal_id: str
    goal_revision: int
    world_session: str
    geometry_revision: int
    planning_start: SurfaceNodeId
    planning_goal: SurfaceNodeId
    status: SurfacePlanningStatus
    path: tuple[SurfaceNode, ...]
    segments: tuple[SurfaceEdge, ...]
    total_cost_seconds: float | None
    dependencies: tuple[BlockPos, ...]
    expanded_nodes: int
    final_resources: ResourceState | None = None
    goal_state: GoalState | None = None
    initial_resources: ResourceState = ResourceState()
    minimum_resources: ResourceState = ResourceState()
    planner_states: tuple[PlannerStateKey, ...] = ()
    reasons: tuple[str, ...] = ()
    total_cost_ticks: int | None = None
    ground_traversal_plans: tuple[GroundTraversalPlan, ...] = ()
    information_need: PlanningInformationNeed | None = None
    work_identity: AsyncWorkIdentity | None = None
    ground_profile: GroundMotionProfile | None = None
    ground_mode_profiles: tuple[GroundModeProfile, ...] = ()
    cost_snapshot_id: str | None = None
    cost_snapshot_version: int | None = None
    selection_score: float | None = None
    route_costs: RouteCostSnapshot | None = None
    cost_recipe_identity: tuple[str, int] | None = None
    cost_build_status: str = "not_requested"
    cost_timings: RouteCostTimings | None = None
    planning_walk_ticks: int | None = None
    joint_validation_ns: int = 0
    joint_research_ns: int = 0
    joint_rejections: int = 0
    boundary: _ExplorationBoundary | None = None
    continuation: tuple = ()
    continuation_facts: tuple = ()
    blocked_facts: tuple = ()
    exploration_stats: tuple = ()
    planned_placement: tuple | None = None
    clipped_axes: tuple[str, ...] = ()
    direct_approach: tuple[int, float] | None = None
    exposed_approach: tuple[int, float] | None = None

    def __post_init__(self) -> None:
        if (self.planning_walk_ticks is not None
                and (type(self.planning_walk_ticks) is not int
                     or self.planning_walk_ticks < 1)):
            raise ContractViolation("surface planning walk price must be positive ticks")
        if (self.cost_snapshot_id is None) != (self.cost_snapshot_version is None):
            raise ContractViolation("surface candidate cost identity must be present together")
        if self.cost_snapshot_id is not None:
            require_identifier(self.cost_snapshot_id, "surface candidate cost snapshot id")
            require_nonnegative_int(self.cost_snapshot_version, "surface candidate cost version")
        if (self.selection_score is not None
                and (type(self.selection_score) not in (int, float)
                     or not math.isfinite(self.selection_score) or self.selection_score < 0)):
            raise ContractViolation("surface candidate selection score must be finite and nonnegative")
        if (type(self.ground_mode_profiles) is not tuple
                or any(type(profile) is not GroundModeProfile for profile in self.ground_mode_profiles)
                or len({profile.mode for profile in self.ground_mode_profiles}) != len(self.ground_mode_profiles)):
            raise ContractViolation("surface candidate ground modes must be unique typed profiles")
        if (self.total_cost_ticks is not None
                and (type(self.total_cost_ticks) is not int
                     or self.total_cost_ticks < 1)):
            raise ContractViolation("surface route tick cost must be positive")
        if ((self.total_cost_seconds is None)
                != (self.total_cost_ticks is None)):
            raise ContractViolation("surface route cost units must be present together")
        if (type(self.ground_traversal_plans) is not tuple
                or any(type(plan) is not GroundTraversalPlan
                       for plan in self.ground_traversal_plans)):
            raise ContractViolation("surface route traversal proofs must be immutable")
        if (self.information_need is not None
                and type(self.information_need) is not PlanningInformationNeed):
            raise ContractViolation("surface route information need must be typed")
        if (self.information_need is not None
                and self.status not in {SurfacePlanningStatus.NO_KNOWN_ROUTE,
                                        SurfacePlanningStatus.SCOPE_TOO_SMALL}):
            raise ContractViolation(
                "only a no-known-route or scope-too-small result may carry planning information"
            )
        if (self.ground_profile is not None
                and type(self.ground_profile) is not GroundMotionProfile):
            raise ContractViolation("surface route ground profile must be typed")


def _surface_edge_cost_ticks(edge: SurfaceEdge) -> int:
    return seconds_to_planning_ticks(edge.cost_seconds)


def _surface_edge_planning_ticks(edge, walking_ticks: int | None) -> int:
    ticks = _surface_edge_cost_ticks(edge)
    if walking_ticks is None or type(edge) is SurfaceWalkEdge:
        return ticks
    distance = (abs(edge.start.column_x - edge.end.column_x)
                + abs(edge.start.column_z - edge.end.column_z))
    return max(ticks, walking_ticks * distance)


def _surface_edge_selection_cost(edge, start, end, costs,
                                 walking_ticks: int | None = None) -> float:
    ticks = _surface_edge_planning_ticks(edge, walking_ticks)
    return ticks if costs is None else ticks + costs.planning_cost(start, end, ticks)


def rescore_surface_candidate(candidate: SurfaceRouteCandidate,
                              costs: RouteCostSnapshot | None) -> SurfaceRouteCandidate:
    """Score the final geometry and physical duration after route transforms.

    Graph edges use their endpoint line. A proved ground run uses its actual
    physics trajectory. This is a static preference, not an execution permit.
    """
    spatial = 0.0
    if costs is not None:
        covered_edges = 0
        for plan in candidate.ground_traversal_plans:
            points = tuple(state.position for state in plan.trajectory)
            if costs.exposure_rate:
                spatial += sum(costs.planning_cost(a, b) for a, b in zip(points, points[1:]))
            else:
                spatial += costs.polyline_cost(points)
            # Entry projection may prepend a duplicate start support. Count
            # graph transitions, not the proof's possibly longer point list.
            covered_edges += sum(a != b for a, b in zip(
                plan.surface_node_path, plan.surface_node_path[1:]))
        for index, edge in enumerate(candidate.segments):
            if index >= covered_edges:
                spatial += costs.planning_cost(
                    candidate.path[index].position, candidate.path[index + 1].position,
                    _surface_edge_planning_ticks(edge, candidate.planning_walk_ticks),
                )
    premium = sum(
        _surface_edge_planning_ticks(edge, candidate.planning_walk_ticks)
        - _surface_edge_cost_ticks(edge) for edge in candidate.segments
    )
    return replace(candidate,
        cost_snapshot_id=None if costs is None else costs.snapshot_id,
        cost_snapshot_version=None if costs is None else costs.version,
        selection_score=(None if candidate.total_cost_ticks is None else
                         candidate.total_cost_ticks + premium + spatial))


_surface_walk_query = query_surface_walk_edge


def _provisional_direct_drop_query(
        world: WorldView, start: SupportSurface, end: SupportSurface, *,
        body_height_blocks: float,
) -> tuple[QueryStatus, tuple[BlockPos, ...]]:
    """Check only facts needed before the physics solver proves a direct fall."""
    min_x = math.floor(min(start.position[0], end.position[0]) - .3)
    max_x = math.floor(max(start.position[0], end.position[0]) + .3)
    min_z = math.floor(min(start.position[2], end.position[2]) - .3)
    max_z = math.floor(max(start.position[2], end.position[2]) + .3)
    min_y = math.floor(end.position[1])
    max_y = math.ceil(start.position[1] + body_height_blocks) - 1
    dependencies = set(start.dependencies) | set(end.dependencies)
    source_owner = (
        math.floor(start.position[0]), math.ceil(start.position[1]) - 1,
        math.floor(start.position[2]),
    )
    covered_source_owner = (source_owner[0], source_owner[1] - 1, source_owner[2])
    if (source_owner not in start.dependencies
            or not shape_owner_is_fully_covered(world, covered_source_owner)):
        covered_source_owner = None
    end_x, end_z = math.floor(end.position[0]), math.floor(end.position[2])
    blocked = False
    for x in range(min_x, max_x + 1):
        for y in range(min_y, max_y + 1):
            for z in range(min_z, max_z + 1):
                position = (x, y, z)
                if position == covered_source_owner:
                    continue
                if (x == source_owner[0] and z == source_owner[2]
                        and y < start.position[1]):
                    continue
                if x == end_x and z == end_z and y < end.position[1]:
                    continue
                fact = world.cell(position)
                dependencies.add(position)
                if fact.knowledge is CellKnowledge.UNKNOWN:
                    return QueryStatus.NEEDS_INFORMATION, tuple(sorted(dependencies))
                if fact.knowledge is CellKnowledge.BLOCK:
                    blocked = True
    return (
        QueryStatus.BLOCKED if blocked else QueryStatus.FEASIBLE,
        tuple(sorted(dependencies)),
    )


def _step_transition(profile: StepProfile,
                     dependencies: tuple[BlockPos, ...]) -> MovementTransition:
    entry = MovementStateClass(
        MovementMode.WALK, "standing", 0.0,
        profile.maximum_entry_speed_blocks_per_second,
    )
    exit_state = MovementStateClass(
        MovementMode.WALK, "standing", 0.0,
        profile.maximum_exit_speed_blocks_per_second,
    )
    return MovementTransition(
        f"{profile.profile_id}/step", profile.environment_id, MovementMode.WALK,
        entry, (exit_state,), profile.cost_seconds, dependencies,
        ResourceChange(), CancellationMode.GROUND_STOP,
        CancellationMode.GROUND_STOP,
        trajectory_profile_id=profile.profile_id,
    )


def _air_transition(profile: AirMotionProfile,
                    dependencies: tuple[BlockPos, ...]) -> MovementTransition:
    entry = MovementStateClass(
        profile.mode, "standing",
        profile.minimum_entry_speed_blocks_per_second,
        profile.maximum_entry_speed_blocks_per_second,
    )
    exit_state = MovementStateClass(
        MovementMode.WALK, "standing", 0.0,
        profile.maximum_exit_speed_blocks_per_second,
    )
    return MovementTransition(
        f"{profile.profile_id}/{profile.mode.value}", profile.environment_id,
        profile.mode, entry, (exit_state,), profile.cost_seconds, dependencies,
        ResourceChange(), CancellationMode.SAFE_LANDING,
        CancellationMode.SAFE_LANDING,
        trajectory_profile_id=profile.profile_id,
        risk_tags=frozenset(),
        minimum_entry_resources=(
            ResourceState((("food_points", float(profile.minimum_food_points)),))
            if profile.sprint_input else ResourceState()
        ),
    )


class _SurfaceExpander:
    """Query surface columns and outgoing edges only when search reaches them."""

    def __init__(
        self,
        world: WorldView,
        bounds: KnownMapBounds,
        ground_profile: GroundMotionProfile,
        action_profiles: ActionProfiles,
        *,
        ground_mode_profile: GroundModeProfile | None = None,
        damage_budget: TaskDamageBudget = TaskDamageBudget(),
        allow_partial_surfaces: bool = False,
        options: SurfacePlannerOptions = SurfacePlannerOptions(),
        enabled_action_specs: tuple | None = None,
        connection_cache=None,
        hypothetical_strategy_id: str = "known",
        standing_query=None,
    ) -> None:
        if (type(world) is not WorldView or type(bounds) is not KnownMapBounds
                or type(ground_profile) is not GroundMotionProfile
                or type(action_profiles) is not ActionProfiles):
            raise ContractViolation("surface expansion requires typed inputs")
        if type(damage_budget) is not TaskDamageBudget:
            raise ContractViolation("surface expansion damage budget must be typed")
        if type(options) is not SurfacePlannerOptions:
            raise ContractViolation("surface expansion options must be typed")
        if ground_mode_profile is not None:
            if type(ground_mode_profile) is not GroundModeProfile:
                raise ContractViolation("surface expansion ground mode profile must be typed")
            if (ground_mode_profile.motion.profile_id != ground_profile.profile_id
                    or ground_mode_profile.motion.environment_id
                    != ground_profile.environment_id):
                raise ContractViolation("surface expansion ground mode and motion profile differ")
        self.world = world
        # A detached planning snapshot is immutable for this expander's lifetime.
        # Live reference views retain their existing uncached validation path.
        self._query_cache = WorldQueryCache(world) if world._owner is None else None
        if standing_query is None and world._owner is None:
            from mc2p.motion_nav.standing_regions import StandingRegions
            standing_query = StandingRegions().bind_real(world, bounds)
        self._standing_query = standing_query
        self.bounds = bounds
        self.ground_profile = ground_profile
        self.action_profiles = action_profiles
        self.ground_mode_profile = ground_mode_profile
        self.damage_budget = damage_budget
        self.allow_partial_surfaces = allow_partial_surfaces
        self.options = options
        self.scope_truncated = False
        self.clipped_axes = set()
        self.movement_mode = (
            ground_mode_profile.mode
            if ground_mode_profile is not None else MovementMode.WALK
        )
        pose = (sorted(ground_mode_profile.poses)[0]
                if ground_mode_profile is not None else "standing")
        self.body_height = POSE_HEIGHTS.get(pose) if pose in PLANNING_POSES else None
        if self.body_height is None:
            raise ContractViolation("surface expansion ground pose has no body height")
        from mc2p.motion_nav.actions.registry import ACTION_REGISTRY
        from mc2p.motion_nav.actions.contracts import ActionSpec, EdgeExpansionContext
        if enabled_action_specs is None:
            self.edge_generation_specs = ACTION_REGISTRY.edge_generation_specs
        else:
            if (type(enabled_action_specs) is not tuple
                    or any(type(spec) is not ActionSpec for spec in enabled_action_specs)
                    or len({spec.kind_name for spec in enabled_action_specs})
                       != len(enabled_action_specs)):
                raise ContractViolation("enabled actions must be unique registered declarations")
            try:
                for spec in enabled_action_specs:
                    ACTION_REGISTRY.edge_generation_specs.index(spec)
            except ValueError:
                raise ContractViolation("enabled actions must be unique registered declarations") from None
            self.edge_generation_specs = tuple(sorted(
                enabled_action_specs, key=lambda spec: spec.edge_generation_order,
            ))
        self._binding = None
        if connection_cache is not None:
            from mc2p.motion_nav.connection_cache import PlannerConnectionCache
            if type(connection_cache) is not PlannerConnectionCache:
                raise ContractViolation("surface connection cache must be typed")
            self._binding = connection_cache.bind(
                world, bounds=bounds, ground_profile=ground_profile,
                action_profiles=action_profiles, ground_mode_profile=ground_mode_profile,
                damage_budget=damage_budget, allow_partial_surfaces=allow_partial_surfaces,
                enabled_action_specs=self.edge_generation_specs, options=options,
                hypothetical_strategy_id=hypothetical_strategy_id,
            )
            self.world = self._binding.world
            self._query_cache = (WorldQueryCache(self.world)
                                 if world._owner is None else None)
            self._binding.track_query_cache(self._query_cache)
        near_offsets = ((0, 0),) + _DIRECTIONS
        offsets = set(near_offsets)
        self.columns: dict[tuple[int, int], tuple[SurfaceNode, ...]] = {}
        self.column_status: dict[tuple[int, int], QueryStatus] = {}
        self.column_dependencies: dict[tuple[int, int], tuple[BlockPos, ...]] = {}
        self.nodes: dict[SurfaceNodeId, SurfaceNode] = {}
        self.edge_cache: dict[
            tuple[SurfaceNodeId, SurfaceNodeId], tuple[SurfaceEdge, ...]
        ] = {}
        self.outgoing_cache: dict[SurfaceNodeId, tuple[SurfaceEdge, ...]] = {}
        self.disabled_ground_walk_edges: set[
            tuple[SurfaceNodeId, SurfaceNodeId]
        ] = set()
        self.complete = bounds.complete_scope
        self.has_unsupported = False
        self._planning_blockers: list[PlanningBlocker] = []
        self._planning_blocker_keys: set[tuple[BlockPos, str, str]] = set()
        self._planning_blockers_truncated = False
        self.edge_context = EdgeExpansionContext(
            self.world, self.ground_profile, self.action_profiles, self.ground_mode_profile, self.damage_budget,
            self.body_height, self.column, self.column_status, self.nodes,
            self._remember_status, self._record_blockers,
            surface_walk_query=partial(
                _surface_walk_query, query_cache=self._query_cache,
                standing_query=standing_query, track_bitmap_reads=self._binding is not None,
            ),
            walk_transition=_walk_transition,
            step_transition=_step_transition,
            jump_transition=_jump_transition,
            air_transition=_air_transition,
            action_entry_window=_action_entry_window,
            controlled_drop_entry_window=_controlled_drop_entry_window,
            provisional_direct_drop_query=_provisional_direct_drop_query,
            surface_edge_cost_ticks=_surface_edge_cost_ticks,
            planning_tick_seconds=_PLANNING_TICK_SECONDS,
        )
        air_profiles = []
        action_specs = {}
        self._jump_offsets = {}
        self._step_height_range = (0.0, 0.0)
        for spec in self.edge_generation_specs:
            profiles = tuple(spec.edge_profile(self.edge_context))
            action_offsets = spec.search_offsets(profiles)
            offsets.update(action_offsets)
            if self.movement_mode not in spec.edge_source_modes:
                continue
            air_profiles.extend(profile for profile in profiles if type(profile) is AirMotionProfile)
            if not options.demand_actions or not profiles:
                continue
            kind = spec.kind_name
            if kind == "step":
                self._step_height_range = (
                    -max(profile.maximum_down_height_blocks for profile in profiles) - 1.0e-9,
                    max(profile.maximum_up_height_blocks for profile in profiles) + 1.0e-9,
                )
            if kind in ("walk", "jump_up"):
                action_offsets = _DIRECTIONS
            elif kind in ("step", "controlled_drop"):
                action_offsets = near_offsets
            elif kind == "long_jump":
                action_offsets = tuple(offset for offset in action_offsets
                                       if abs(offset[0]) + abs(offset[1]) in (3, 4))
            for offset in set(action_offsets):
                action_specs.setdefault(offset, []).append(spec)
                if kind in ("jump_gap", "long_jump") and offset not in near_offsets:
                    delta = 1.0e-6 if kind == "jump_gap" else 1.0e-7
                    self._jump_offsets[offset] = max(delta, self._jump_offsets.get(offset, 0.0))
        register_air_motion_templates(air_profiles)
        self.offsets = tuple(sorted(offsets))
        self._action_specs_by_offset = {offset: tuple(action_specs.get(offset, ())) for offset in self.offsets}
        self._level_specs_by_offset = {
            offset: tuple(spec for spec in specs if spec.kind_name not in ("step", "jump_up", "controlled_drop"))
            for offset, specs in self._action_specs_by_offset.items()
            if offset in near_offsets
        }

    def _inside_column(self, x: int, z: int) -> bool:
        inside = (self.bounds.min_x <= x <= self.bounds.max_x
                  and self.bounds.min_z <= z <= self.bounds.max_z)
        if self._binding is not None:
            self._binding.note_column_probe(x, z, inside)
        return inside

    def _inside_snapshot_volume(self, position: BlockPos) -> bool:
        x, y, z = position
        return (
            self.bounds.min_x <= x <= self.bounds.max_x
            and self.bounds.min_z <= z <= self.bounds.max_z
            and (self.bounds.min_feet_y - 1
                 - COLLISION_OWNER_BELOW_REACH_CELLS) <= y
            <= (self.bounds.max_feet_y + 1
                + self.bounds.extra_top_clearance_cells)
        )

    def _record_blockers(
        self,
        status: QueryStatus,
        dependencies: tuple[BlockPos, ...],
        *,
        kind: PlanningBlockerKind,
        requirement_key: str,
        frontier_kind: PlanningFrontierKind,
        frontier_key: str,
    ) -> None:
        if self._binding is not None:
            self._binding.note_blockers(
                status, dependencies, kind=kind, requirement_key=requirement_key,
                frontier_kind=frontier_kind, frontier_key=frontier_key,
            )
        if status is not QueryStatus.NEEDS_INFORMATION:
            return
        for position in dependencies:
            if not self._inside_snapshot_volume(position):
                continue
            if self.world.cell(position).knowledge is not CellKnowledge.UNKNOWN:
                continue
            blocker = PlanningBlocker(
                position, kind, requirement_key, frontier_kind, frontier_key,
            )
            key = blocker.blocker_key
            if key in self._planning_blocker_keys:
                continue
            if len(self._planning_blockers) >= 128:
                self._planning_blockers_truncated = True
                continue
            self._planning_blocker_keys.add(key)
            self._planning_blockers.append(blocker)

    def information_need(
        self,
        request: SurfacePlanningRequest,
        snapshot: KnownMapSnapshot,
    ) -> PlanningInformationNeed | None:
        if not self._planning_blockers:
            return None
        return PlanningInformationNeed(
            request.world_session,
            snapshot.snapshot_id,
            request.request_id,
            request.goal_id,
            request.goal_revision,
            request.sequence,
            tuple(self._planning_blockers),
            self._planning_blockers_truncated,
        )

    def column(
        self,
        x: int,
        z: int,
        *,
        frontier_kind: PlanningFrontierKind = PlanningFrontierKind.SEARCH_EDGE,
        frontier_key: str | None = None,
    ) -> tuple[SurfaceNode, ...]:
        if self._binding is None:
            return self._column_uncached(x, z, frontier_kind=frontier_kind,
                                         frontier_key=frontier_key)
        return self._binding.column(
            self, x, z,
            lambda: self._column_uncached(x, z, frontier_kind=frontier_kind,
                                          frontier_key=frontier_key),
            frontier_kind=frontier_kind, frontier_key=frontier_key,
        )

    def _column_uncached(
        self,
        x: int,
        z: int,
        *,
        frontier_kind: PlanningFrontierKind = PlanningFrontierKind.SEARCH_EDGE,
        frontier_key: str | None = None,
    ) -> tuple[SurfaceNode, ...]:
        key = x, z
        if not self._inside_column(x, z):
            return ()
        if key in self.columns:
            return self.columns[key]
        allow_thin_snow = (self.body_height == 1.8
                           and self.movement_mode in {MovementMode.WALK, MovementMode.SPRINT})
        result = query_support_surfaces(
            self.world, x, z, float(self.bounds.min_feet_y),
            float(self.bounds.max_feet_y + 1), body_height=self.body_height,
            allow_partial_surfaces=self.allow_partial_surfaces,
            query_cache=self._query_cache,
            fast_path=self.options.ordinary_fast_path,
            allow_thin_snow=allow_thin_snow,
        )
        self.column_dependencies[key] = result.dependencies
        self._record_blockers(
            result.status,
            result.dependencies,
            kind=PlanningBlockerKind.SUPPORT,
            requirement_key=(
                f"support-surfaces:{self.bounds.min_feet_y}:"
                f"{self.bounds.max_feet_y + 1}:{self.body_height:.6f}"
            ),
            frontier_kind=frontier_kind,
            frontier_key=frontier_key or f"column:{x},{z}",
        )
        if (result.status in {QueryStatus.FEASIBLE, QueryStatus.BLOCKED}
                or self.allow_partial_surfaces and result.surfaces):
            get_cell = self.world.cell if self._query_cache is None else self._query_cache.cell
            floor = get_cell((x, self.bounds.min_feet_y - 1, z))
            lower_position = (x, self.bounds.min_feet_y - 1 - COLLISION_OWNER_BELOW_REACH_CELLS, z)
            lower = get_cell(lower_position)
            if (floor.knowledge is CellKnowledge.BLOCK and floor.block is not None
                    and not floor.block.fluid and floor.block.collision_kind == "full_cube"
                    and (lower.knowledge in {CellKnowledge.UNKNOWN, CellKnowledge.AIR}
                         or (lower.block is not None and not lower.block.fluid
                             and lower.block.collision_kind == "full_cube"))):
                # A complete floor hides lower tops. Keep the widened query's
                # owner provenance, without repeating its surface geometry.
                self.column_dependencies[key] = tuple(sorted(
                    set(self.column_dependencies[key]) | {lower_position}
                ))
            else:
                # A dirt path, carpet, snow layer or bottom slab may sit slightly
                # below the integer feet band.  Prefer the widened result when its
                # extra collision-owner cells are known.  Otherwise retain the
                # normal result: an unrelated deeper unknown cell on a mixed
                # height route must not hide a perfectly known full block.
                widened = query_support_surfaces(
                    self.world, x, z, float(self.bounds.min_feet_y) - .6,
                    float(self.bounds.max_feet_y + 1),
                    body_height=self.body_height,
                    allow_partial_surfaces=self.allow_partial_surfaces,
                    query_cache=self._query_cache,
                    fast_path=self.options.ordinary_fast_path,
                    allow_thin_snow=allow_thin_snow,
                )
                self.column_dependencies[key] = tuple(sorted(
                    set(self.column_dependencies[key]) | set(widened.dependencies)
                ))
                if (widened.status is QueryStatus.FEASIBLE
                        or self.allow_partial_surfaces and widened.surfaces):
                    result = widened
        if self.allow_partial_surfaces and result.status is QueryStatus.NEEDS_INFORMATION:
            # A broad scan can include a hidden owner below a visible partial
            # block. Requery its own band so the native collision query can
            # discard owners that cannot affect that standing surface.
            surfaces = {surface.node_id: surface for surface in result.surfaces}
            represented = {math.floor(surface.position[1]) for surface in surfaces.values()}
            bands = set()
            for position in result.dependencies:
                fact = self.world.cell(position) if self._query_cache is None else self._query_cache.cell(position)
                if fact.block is not None and fact.block.collision_kind == 'boxes':
                    bands.update(math.floor(position[1] + box.max_y) for box in fact.block.boxes)
            for band in sorted(bands - represented):
                if not self.bounds.min_feet_y - 1 <= band <= self.bounds.max_feet_y:
                    continue
                local = query_support_surfaces(self.world, x, z,
                    max(band, self.bounds.min_feet_y - .6), band + 1 - 1.e-7,
                    body_height=self.body_height, allow_partial_surfaces=True,
                    query_cache=self._query_cache, allow_thin_snow=allow_thin_snow)
                self.column_dependencies[key] = tuple(sorted(
                    set(self.column_dependencies[key]) | set(local.dependencies)))
                surfaces.update((surface.node_id, surface) for surface in local.surfaces)
            result = replace(result, surfaces=tuple(surfaces.values()))
        self.complete = self.complete and result.status is not QueryStatus.NEEDS_INFORMATION
        self.column_status[key] = result.status
        self.has_unsupported = (
            self.has_unsupported or result.status is QueryStatus.UNSUPPORTED
        )
        found: list[SurfaceNode] = []
        if result.status is QueryStatus.FEASIBLE or self.allow_partial_surfaces:
            for surface in result.surfaces:
                material_supported = self.ground_profile.allows_support_materials(surface.materials)
                if material_supported and self.ground_profile.motion_catalog is not None:
                    x, y, z = surface.position
                    body = Aabb(x - .3, y, z - .3, x + .3, y + self.body_height, z + .3)
                    support_world = self.world
                    support_cache = self._query_cache
                    if surface.thin_snow_foundations:
                        support_world = thin_snow_ground_view(self.world, surface.thin_snow_foundations)
                        support_cache = None
                    support = query_support(body, support_world, query_cache=support_cache,
                                            allows_support=self.ground_profile.allows_support)
                    material_supported = support.status is QueryStatus.FEASIBLE and ground_profile_allows_walk_clearance(
                        self.ground_profile, support_world, surface.position, surface.position,
                        body_height_blocks=self.body_height, query_cache=support_cache)
                if material_supported:
                    node = SurfaceNode(surface)
                    found.append(node)
                    self.nodes[node.node_id] = node
                else:
                    self.has_unsupported = True
        value = tuple(sorted(found, key=lambda item: item.node_id))
        self.columns[key] = value
        return value

    def node(
        self,
        node_id: SurfaceNodeId,
        *,
        frontier_kind: PlanningFrontierKind = PlanningFrontierKind.SEARCH_EDGE,
        frontier_key: str | None = None,
    ) -> SurfaceNode | None:
        if node_id not in self.nodes:
            self.column(
                node_id.column_x,
                node_id.column_z,
                frontier_kind=frontier_kind,
                frontier_key=frontier_key or repr(node_id),
            )
        return self.nodes.get(node_id)

    def rebuild_advice_edge(self, leg, start_point, end_point):
        """Resolve one named action on the current real map using its registered builder."""
        spec = next((item for item in self.edge_generation_specs
                     if item.kind_name == leg.kind and not item.merges_consecutive_edges), None)
        if spec is None or self.movement_mode not in spec.edge_source_modes:
            return None, None, None, ()
        start, end = self.node(leg.start_node_id), self.node(leg.end_node_id)
        missing = set()
        for node, node_id, point in ((start, leg.start_node_id, start_point),
                                     (end, leg.end_node_id, end_point)):
            if node is not None and math.dist(node.position, point) <= 1.e-7:
                continue
            y = point[1]
            probe = query_support_surfaces(self.world, node_id.column_x, node_id.column_z,
                y, y, body_height=self.body_height, query_cache=self._query_cache)
            missing.update(probe.missing_cells)
        if (start is None or end is None or math.dist(start.position, start_point) > 1.e-7
                or math.dist(end.position, end_point) > 1.e-7):
            return start, end, None, tuple(sorted(missing))
        if (spec.kind_name not in {"walk", "step"}
                and (start.surface.thin_snow_foundations or end.surface.thin_snow_foundations)):
            return start, end, None, ()
        blockers = len(self._planning_blockers)
        edges = spec.build_edges(self.edge_context, start, end)
        edge = next((edge for edge in edges if edge.start == start.node_id
                     and edge.end == end.node_id
                     and spec.edge_identity_profile_id(edge) == leg.profile_id), None)
        if edge is not None:
            return start, end, edge, ()
        missing.update(blocker.position for blocker in self._planning_blockers[blockers:]
                       if blocker.frontier_kind is PlanningFrontierKind.ACTION)
        return start, end, None, tuple(sorted(missing))

    def _remember_status(self, status: QueryStatus) -> None:
        self.complete = self.complete and status is not QueryStatus.NEEDS_INFORMATION
        self.has_unsupported = self.has_unsupported or status is QueryStatus.UNSUPPORTED

    def _build_edges(self, start: SurfaceNode,
                     end: SurfaceNode) -> tuple[SurfaceEdge, ...]:
        if self._binding is not None:
            return self._binding.edges(
                self, start, end, lambda: self._build_edges_uncached(start, end))
        return self._build_edges_uncached(start, end)

    def _build_edges_uncached(self, start: SurfaceNode,
                              end: SurfaceNode) -> tuple[SurfaceEdge, ...]:
        key = start.node_id, end.node_id
        if key in self.edge_cache:
            return self.edge_cache[key]
        specs = self.edge_generation_specs
        if self.options.demand_actions:
            offset = (end.node_id.column_x - start.node_id.column_x,
                      end.node_id.column_z - start.node_id.column_z)
            specs = self._action_specs_by_offset.get(offset, specs)
            if (offset in self._level_specs_by_offset
                    and abs(end.position[1] - start.position[1]) <= 1.0e-6
                    and self.column_status.get((end.node_id.column_x, end.node_id.column_z))
                    is QueryStatus.FEASIBLE):
                specs = self._level_specs_by_offset[offset]
        found: list[SurfaceEdge] = []
        for spec in specs:
            if self.movement_mode in spec.edge_source_modes:
                if (spec.kind_name not in {"walk", "step"}
                        and (start.surface.thin_snow_foundations or end.surface.thin_snow_foundations)):
                    continue
                if (self.options.demand_actions
                        and self._skip_impossible_action(spec, start, end, found)):
                    continue
                found.extend(spec.build_edges(self.edge_context, start, end))
        value = tuple(sorted(found, key=_surface_edge_identity))
        self.edge_cache[key] = value
        return value

    def _skip_impossible_action(self, spec, start, end, found) -> bool:
        """Reuse only Walks reached in native order; never discover a column early."""
        delta_y = end.position[1] - start.position[1]
        level_walk = (abs(delta_y) <= 1.e-6
                      and any(type(edge) is SurfaceWalkEdge for edge in found))
        if spec.kind_name == "step":
            # actions/step.py:build_edges requires a nonzero height difference.
            # A level Walk to this exact face excludes that condition.
            minimum, maximum = self._step_height_range
            return level_walk or not minimum <= delta_y <= maximum
        if spec.kind_name == "jump_up":
            # actions/jump_up.py:build_edges requires exactly +1 block, so
            # the same target face's level Walk excludes JumpUp.
            return level_walk or abs(delta_y - 1.0) > 1.0e-6
        if spec.kind_name == "controlled_drop":
            # actions/controlled_drop.py:build_edges requires negative height;
            # another lower face in the same column remains eligible.
            return level_walk or delta_y >= -1.0e-6
        if spec.kind_name not in {"jump_gap", "long_jump"}:
            return False
        dx = end.node_id.column_x - start.node_id.column_x
        dz = end.node_id.column_z - start.node_id.column_z
        distance = abs(dx) + abs(dz)
        if not distance or dx and dz or abs(delta_y) > 1.e-7:
            return False
        if (spec.kind_name == "long_jump" and distance not in (3, 4)
                or not any(profile.horizontal_cells == distance
                           for profile in spec.edge_profile(self.edge_context))):
            return False
        middle_key = (start.node_id.column_x + dx // distance,
                      start.node_id.column_z + dz // distance)
        if middle_key not in self.columns:
            return False
        # Gap/Long build_edges rejects a first middle face within .6 of both
        # ends. Only already generated Walks from this exact start establish it.
        if not any(
                abs(node.position[1] - start.position[1]) <= .6 + 1.e-9
                and abs(end.position[1] - node.position[1]) <= .6 + 1.e-9
                and any(type(edge) is SurfaceWalkEdge for edge in self.edge_cache.get(
                    (start.node_id, node.node_id), ()))
                for node in self.columns[middle_key]):
            return False
        # This is the native action's first column call at its original point
        # in descriptor order. It is a local hit, retaining cache dependencies
        # without generating a new frontier or changing the blocker cap order.
        self.column(*middle_key)
        return True

    def _jump_middle_height(self, start, middle_key):
        status = self.column_status.get(middle_key)
        if status not in (QueryStatus.FEASIBLE, QueryStatus.NEEDS_INFORMATION):
            return None
        # Both jump generators reject on a suitable proved middle face, even
        # when other cells in that column are unknown.
        return min((abs(node.position[1] - start.position[1])
                    for node in self.columns[middle_key]), default=None)

    def _build_edge(self, start: SurfaceNode,
                    end: SurfaceNode) -> SurfaceEdge | None:
        """Return the first edge for old diagnostics; planning uses all edges."""
        edges = self._build_edges(start, end)
        return edges[0] if edges else None

    def outgoing(self, node_id: SurfaceNodeId) -> tuple[SurfaceEdge, ...]:
        if node_id in self.outgoing_cache:
            return tuple(
                edge for edge in self.outgoing_cache[node_id]
                if not (
                    _edge_requires_ground_traversal_proof(edge)
                    and (edge.start, edge.end) in self.disabled_ground_walk_edges
                )
            )
        start = self.node(node_id)
        if start is None:
            self.outgoing_cache[node_id] = ()
            return ()
        found: list[SurfaceEdge] = []
        middle_heights = {}
        for dx, dz in self.offsets:
            x, z = node_id.column_x + dx, node_id.column_z + dz
            if not self._inside_column(x, z):
                self.scope_truncated = True
                self.clipped_axes.add('xz')
                continue
            jump_tolerance = self._jump_offsets.get((dx, dz))
            skip_jumps = False
            if jump_tolerance is not None:
                distance = abs(dx) + abs(dz)
                middle = node_id.column_x + dx // distance, node_id.column_z + dz // distance
                if middle not in middle_heights:
                    height = self._jump_middle_height(start, middle)
                    if height is not None:
                        middle_heights[middle] = height
                height = middle_heights.get(middle)
                # The native jump generators reject a middle face within .6 of
                # both ends. Leave room for every accepted landing height.
                skip_jumps = height is not None and height < .6 + 1.0e-9 - jump_tolerance
            # Read the landing column only if the jump can still be generated.
            if skip_jumps:
                continue
            ends = self.column(
                x, z,
                frontier_kind=PlanningFrontierKind.SEARCH_EDGE,
                frontier_key=f"expand:{node_id!r}->{x},{z}",
            )
            for end in ends:
                if end.node_id == node_id:
                    continue
                if jump_tolerance is not None and abs(end.position[1] - start.position[1]) > jump_tolerance:
                    continue
                found.extend(self._build_edges(start, end))
        value = tuple(sorted(found, key=_surface_edge_identity))
        self.outgoing_cache[node_id] = value
        return tuple(
            edge for edge in value
            if not (
                _edge_requires_ground_traversal_proof(edge)
                and (edge.start, edge.end) in self.disabled_ground_walk_edges
            )
        )

    def actual_bounds(self) -> KnownMapBounds:
        return KnownMapBounds(
            self.bounds.min_x, self.bounds.max_x,
            self.bounds.min_feet_y, self.bounds.max_feet_y,
            self.bounds.min_z, self.bounds.max_z, self.complete,
            self.bounds.extra_top_clearance_cells,
        )

    def horizontal_cost_lower_bound(self) -> float:
        if self.options.tight_lower_bound:
            return self.horizontal_cost_lower_bound_ticks() * _PLANNING_TICK_SECONDS
        candidates = [1.0 / self.ground_profile.maximum_speed_blocks_per_second]
        for profile in self.action_profiles.all_profiles():
            if profile is not None:
                horizontal = max(1, profile.horizontal_cells) if type(profile) is AirMotionProfile else 1
                candidates.append(profile.cost_seconds / horizontal)
        return min(candidates)

    def horizontal_cost_lower_bound_ticks(self) -> float:
        if self.options.tight_lower_bound:
            walking = seconds_to_planning_ticks(
                1.0 / self.ground_profile.maximum_speed_blocks_per_second
            )
            candidates = []
            for spec in self.edge_generation_specs:
                if self.movement_mode not in spec.edge_source_modes:
                    continue
                for profile in spec.edge_profile(self.edge_context):
                    if spec.kind_name == "walk":
                        ticks, horizontal = walking, 1
                    else:
                        ticks = seconds_to_planning_ticks(profile.cost_seconds)
                        horizontal = (max(1, profile.horizontal_cells)
                                      if type(profile) is AirMotionProfile else 1)
                        if self.options.first_layer_pricing:
                            ticks = max(ticks, walking * horizontal)
                    candidates.append(ticks / horizontal)
            return min(candidates, default=0.0)
        candidates = [seconds_to_planning_ticks(
            1.0 / self.ground_profile.maximum_speed_blocks_per_second
        )]
        for profile in self.action_profiles.all_profiles():
            if profile is not None:
                horizontal = max(1, profile.horizontal_cells) if type(profile) is AirMotionProfile else 1
                candidates.append(max(1, seconds_to_planning_ticks(profile.cost_seconds) // horizontal))
        return min(candidates)

    def _known_noninteger_bands(self, max_band: int) -> tuple[int, ...]:
        """Integer vertical bands [k, k+1) containing a known non-integer surface top."""
        b = self.bounds
        min_level = b.min_feet_y - 2
        max_level = min(max_band, b.max_feet_y + 1)
        if min_level > max_level:
            return ()
        levels: set[int] = set()
        query = self._standing_query
        if query is not None:
            from mc2p.motion_nav.standing_regions import CellKind, TILE_SIZE
            partial_index = CellKind.PARTIAL - 1
            for tx in range(b.min_x // TILE_SIZE, b.max_x // TILE_SIZE + 1):
                origin_x = tx * TILE_SIZE
                for tz in range(b.min_z // TILE_SIZE, b.max_z // TILE_SIZE + 1):
                    origin_z = tz * TILE_SIZE
                    tile = query._tile((tx, tz))
                    for level, masks in tile.layers.items():
                        if not min_level <= level <= max_level:
                            continue
                        rows = masks[partial_index]
                        if not any(rows):
                            continue
                        for row_index, bits in enumerate(rows):
                            if not bits:
                                continue
                            z = origin_z + row_index
                            while bits:
                                low_bit = bits & -bits
                                x = origin_x + low_bit.bit_length() - 1
                                block = tile.blocks.get((x, level, z))
                                if block is not None and block.collision_kind == 'boxes':
                                    for box in block.boxes:
                                        top = level + box.max_y
                                        if abs(top - round(top)) > 1.e-7:
                                            levels.add(math.floor(top))
                                bits ^= low_bit
        else:
            box = (b.min_x, b.max_x, min_level, max_level, b.min_z, b.max_z)
            for (_, level, _), fact in self.world.known_cells(box):
                block = fact.block
                if block is not None and block.collision_kind == 'boxes':
                    for geom in block.boxes:
                        top = level + geom.max_y
                        if abs(top - round(top)) > 1.e-7:
                            levels.add(math.floor(top))
        return tuple(sorted(levels))

    def exploration_heuristic(self, goal, has_entry_physics):
        """Lower bounds in the same ticks used to rank surface edges."""
        from bisect import bisect_left

        walking = seconds_to_planning_ticks(1. / self.ground_profile.maximum_speed_blocks_per_second)
        up, down, jump_prices = [], [], []
        step_can_full = False
        for spec in self.edge_generation_specs:
            if self.movement_mode not in spec.edge_source_modes:
                continue
            for profile in spec.edge_profile(self.edge_context):
                kind = spec.kind_name
                if kind == 'walk' and has_entry_physics and self.movement_mode in (MovementMode.WALK, MovementMode.SPRINT):
                    up.append(walking / .6)
                    down.append(walking / .6)
                elif kind == 'step':
                    ticks = seconds_to_planning_ticks(profile.cost_seconds)
                    if profile.maximum_up_height_blocks:
                        up.append(ticks / profile.maximum_up_height_blocks)
                        if profile.maximum_up_height_blocks >= 1. - 1.e-7:
                            step_can_full = True
                    if profile.maximum_down_height_blocks:
                        down.append(ticks / profile.maximum_down_height_blocks)
                elif kind == 'jump_up':
                    # The registered builder accepts exactly one block.
                    price = max(walking, seconds_to_planning_ticks(profile.cost_seconds))
                    up.append(price)
                    jump_prices.append(price)
                elif kind == 'controlled_drop':
                    for height in range(1, 17):
                        if conservative_plain_fall_damage_points(height) > self.damage_budget.maximum_expected_damage_points + 1.e-9:
                            break
                        ticks = max(walking, seconds_to_planning_ticks(profile.cost_seconds),
                                    5 + math.ceil(math.sqrt(height / .04)))
                        down.append(ticks / height)
                    if has_entry_physics:
                        # A selected continuous 1-block descent may use Walk pricing.
                        down.append(walking)
        up_rate, down_rate = min(up, default=0.), min(down, default=0.)
        horizontal = self.horizontal_cost_lower_bound_ticks()
        gx, gy, gz = goal
        gx_col, gz_col = math.floor(gx), math.floor(gz)
        jump_cost = min(jump_prices, default=0.)
        # Every integer band below an integer goal that has no observed partial
        # block cannot be crossed by <=0.6 subblock walks/steps, so it requires
        # at least one jump_up (which also advances at most 1 block horizontally).
        use_empty_bands = (
            bool(jump_prices) and not step_can_full
            and jump_cost > horizontal + 1.e-9
            and abs(gy - round(gy)) <= 1.e-7
        )
        if not use_empty_bands:
            def estimate(position):
                x, y, z = position
                dxz = abs(math.floor(x) - gx_col) + abs(math.floor(z) - gz_col)
                dy = gy - y
                return max(dxz * horizontal, dy * up_rate, -dy * down_rate)
            return estimate

        goal_floor = round(gy)
        nonint_levels = self._known_noninteger_bands(goal_floor)
        extra = jump_cost - horizontal
        if not nonint_levels:
            def estimate(position):
                x, y, z = position
                dxz = abs(math.floor(x) - gx_col) + abs(math.floor(z) - gz_col)
                dy = gy - y
                dy_int = max(0, goal_floor - math.ceil(y - 1.e-7))
                return max(
                    dxz * horizontal + dy_int * extra,
                    dy_int * jump_cost,
                    dy * up_rate,
                    -dy * down_rate,
                )
            return estimate

        def estimate(position):
            x, y, z = position
            dxz = abs(math.floor(x) - gx_col) + abs(math.floor(z) - gz_col)
            dy = gy - y
            lo = math.ceil(y - 1.e-7)
            if lo < goal_floor:
                skipped = bisect_left(nonint_levels, goal_floor) - bisect_left(nonint_levels, lo)
                dy_int = (goal_floor - lo) - skipped
            else:
                dy_int = 0
            return max(
                dxz * horizontal + dy_int * extra,
                dy_int * jump_cost,
                dy * up_rate,
                -dy * down_rate,
            )

        return estimate

    def resource_neutral(self, request: SurfacePlanningRequest) -> bool:
        if self.options.enabled_action_resources:
            if (any(value > 0 for _, value in request.minimum_resources.values)
                    or request.goal_state is not None and any(
                        value > 0 for _, value in request.goal_state.minimum_resources.values)
                    or self.ground_mode_profile is not None
                    and self.ground_mode_profile.minimum_food_points > 0):
                return False
            for spec in self.edge_generation_specs:
                if self.movement_mode not in spec.edge_source_modes:
                    continue
                profiles = spec.edge_profile(self.edge_context)
                if not profiles:
                    continue
                if spec.kind_name not in {"walk", "step", "jump_up", "jump_gap", "long_jump", "controlled_drop"}:
                    return False
                if any(type(profile) is AirMotionProfile and profile.sprint_input
                       for profile in profiles):
                    return False
                # Only damage-bearing drops change the planner's resource
                # label; zero-budget legal drops have zero predicted damage.
                if (spec.kind_name == "controlled_drop"
                        and self.damage_budget.maximum_expected_damage_points > 0):
                    return False
            return True
        return (
            not request.initial_resources.values
            and not request.minimum_resources.values
            and (self.ground_mode_profile is None
                 or self.ground_mode_profile.minimum_food_points <= 0)
            and all(not profile.sprint_input for profile in self.action_profiles.all_profiles() if type(profile) is AirMotionProfile)
        )


def build_surface_graph(world: WorldView, bounds: KnownMapBounds,
                        ground_profile: GroundMotionProfile,
                        action_profiles: ActionProfiles,
                        *,
                        ground_mode_profile: GroundModeProfile | None = None,
                        options: SurfacePlannerOptions = SurfacePlannerOptions(),
                        enabled_action_specs: tuple | None = None,
                        ) -> SurfaceGraph:
    """Materialize known surfaces for reference and diagnostics only.

    Live planning uses :func:`plan_known_surface_snapshot`. New reference
    callers should import this function through
    :mod:`mc2p.motion_nav.planning_reference`.
    """
    expander = _SurfaceExpander(world, bounds, ground_profile, action_profiles,
        ground_mode_profile=ground_mode_profile, allow_partial_surfaces=True,
        options=options, enabled_action_specs=enabled_action_specs)
    for x in range(bounds.min_x, bounds.max_x + 1):
        for z in range(bounds.min_z, bounds.max_z + 1):
            expander.column(x, z)
    for node_id in tuple(sorted(expander.nodes)):
        expander.outgoing(node_id)
    edges = tuple(sorted(
        (edge for edges in expander.edge_cache.values() for edge in edges),
        key=_surface_edge_identity,
    ))
    return SurfaceGraph(
        world.session.value, world.geometry_revision, expander.actual_bounds(),
        tuple(expander.nodes[node_id] for node_id in sorted(expander.nodes)),
        edges, expander.has_unsupported,
        expander.ground_profile,
    )

def _surface_candidate(request: SurfacePlanningRequest, graph: SurfaceGraph,
                       status: SurfacePlanningStatus,
                       path_ids: tuple[SurfaceNodeId, ...] = (),
                       segments: tuple[SurfaceEdge, ...] = (),
                       cost: float | None = None,
                       cost_ticks: int | None = None,
                       expanded: int = 0,
                       final_resources: ResourceState | None = None,
                       planner_states: tuple[PlannerStateKey, ...] = (),
                       reasons: tuple[str, ...] = (),
                       ground_traversal_plans: tuple[GroundTraversalPlan, ...] = (),
                       information_need: PlanningInformationNeed | None = None,
                       ) -> SurfaceRouteCandidate:
    by_id = {node.node_id: node for node in graph.nodes}
    path = tuple(by_id[node_id] for node_id in path_ids)
    dependencies = tuple(sorted(
        {cell for node in path for cell in node.dependencies}
        | {cell for edge in segments for cell in edge.dependencies}
        | {cell for plan in ground_traversal_plans
           for cell in plan.dependencies}
    ))
    return rescore_surface_candidate(SurfaceRouteCandidate(
        request.sequence, request.request_id, request.goal_id,
        request.goal_revision, request.world_session, graph.geometry_revision,
        request.start, request.goal, status, path, segments, cost,
        dependencies, expanded, final_resources, request.goal_state,
        request.initial_resources, request.minimum_resources,
        planner_states, reasons, cost_ticks, ground_traversal_plans,
        information_need, request.work_identity, graph.ground_profile,
    ), request.route_costs)


def _action_entry_window(
        start: SurfaceNode, end: SurfaceNode, *, profile_id: str,
        minimum_speed: float, maximum_speed: float,
        center_tolerance: float, maximum_forward_offset: float,
        maximum_backward_offset: float, maximum_lateral_offset: float,
        maximum_yaw_error_degrees: float,
) -> SegmentEntryWindow:
    """Freeze the calibrated ground state from which one action may start."""
    dx = end.position[0] - start.position[0]
    dz = end.position[2] - start.position[2]
    length = math.hypot(dx, dz)
    if length <= 1.0e-9:
        raise ContractViolation("action entry requires a horizontal direction")
    direction = (dx / length, dz / length)
    return SegmentEntryWindow(
        reference_point=start.position,
        horizontal_approach_direction=direction,
        minimum_longitudinal_offset_blocks=-min(
            center_tolerance, maximum_backward_offset,
        ),
        maximum_longitudinal_offset_blocks=min(
            center_tolerance, maximum_forward_offset,
        ),
        maximum_lateral_offset_blocks=min(
            center_tolerance, maximum_lateral_offset,
        ),
        minimum_feet_y=start.position[1] - .10,
        maximum_feet_y=start.position[1] + .10,
        minimum_speed_blocks_per_second=minimum_speed,
        maximum_speed_blocks_per_second=maximum_speed,
        maximum_velocity_direction_error_radians=math.radians(
            maximum_yaw_error_degrees,
        ),
        allowed_poses=frozenset({"standing"}),
        allowed_modes=frozenset({MovementMode.WALK}),
        required_yaw_radians=math.atan2(-direction[0], direction[1]),
        maximum_yaw_error_radians=math.radians(maximum_yaw_error_degrees),
        profile_id=profile_id,
    )


def _controlled_drop_entry_window(
        start: SurfaceNode, end: SurfaceNode, *, profile: AirMotionProfile,
) -> SegmentEntryWindow:
    """Allow both the normal centre entry and a verified sneak-edge entry.

    A lower landing may only become visually confirmable after the player has
    sneaked to the supporting block's edge.  The actual stance is still sent
    through the motion solver, so this extra entry does not authorize an
    unverified fall.
    """
    normal = _action_entry_window(
        start, end, profile_id=profile.profile_id,
        minimum_speed=profile.minimum_entry_speed_blocks_per_second,
        maximum_speed=profile.maximum_entry_speed_blocks_per_second,
        center_tolerance=profile.entry_center_tolerance_blocks,
        maximum_forward_offset=profile.maximum_forward_offset_blocks,
        maximum_backward_offset=profile.maximum_backward_offset_blocks,
        maximum_lateral_offset=profile.maximum_lateral_offset_blocks,
        maximum_yaw_error_degrees=profile.maximum_yaw_error_degrees,
    )
    return replace(
        normal,
        maximum_longitudinal_offset_blocks=max(
            normal.maximum_longitudinal_offset_blocks, .80,
        ),
        allowed_poses=frozenset({"standing", "crouching"}),
        allowed_modes=frozenset({MovementMode.WALK, MovementMode.CROUCH}),
    )


def _surface_successor_states(
        current: PlannerStateKey, edge: SurfaceEdge,
) -> tuple[PlannerStateKey, ...]:
    heading = None
    first_ground_run = (
        current.first_ground_run and _edge_forms_ground_traversal_run(edge)
    )
    transition = edge.transition
    if transition is None:
        return (PlannerStateKey(
            edge.end, current.movement_mode, current.pose, heading,
            current.speed_interval, first_ground_run,
        ),)
    return tuple(
        PlannerStateKey(
            edge.end, state.mode, state.pose, heading,
            (state.minimum_speed_blocks_per_second,
             state.maximum_speed_blocks_per_second), first_ground_run,
        )
        for state in transition.exits
    )


class _JointRouteRefinement:
    """Retain only the provenance needed to reject a proved incompatible chain."""

    def __init__(self):
        self._rejected: list[tuple[tuple, ...]] = []
        self._starts: dict[tuple, list[tuple[int, int]]] = {}

    def reject(self, edges):
        chain = tuple(map(_surface_edge_identity, edges))
        if chain in self._rejected:
            return False
        index = len(self._rejected)
        self._rejected.append(chain)
        self._starts.setdefault(chain[0], []).append((index, 1))
        return True

    def next_states(self, current, edge):
        identity = _surface_edge_identity(edge)
        pending = list(self._starts.get(identity, ()))
        for index, length in current.joint_arrival:
            if self._rejected[index][length] == identity:
                pending.append((index, length + 1))
        if any(length == len(self._rejected[index]) for index, length in pending):
            return ()
        states = _surface_successor_states(current, edge)
        if not pending:
            return states
        arrival = tuple(sorted(set(pending)))
        return tuple(replace(state, joint_arrival=arrival) for state in states)


def astar_surface_plan(graph: SurfaceGraph,
                       request: SurfacePlanningRequest) -> SurfaceRouteCandidate:
    """Search a materialized surface graph; retained as a reference path."""
    if type(graph) is not SurfaceGraph or type(request) is not SurfacePlanningRequest:
        raise ContractViolation("surface A* requires a surface graph and request")
    if request.cost_recipe is not None or (request.costs_enabled and request.route_costs is None):
        raise ContractViolation("enabled costs require worker preparation before search")
    if graph.world_session != request.world_session:
        return _surface_candidate(request, graph, SurfacePlanningStatus.UNSUPPORTED)
    nodes_by_id = {node.node_id: node for node in graph.nodes}
    positions = {key: node.position for key, node in nodes_by_id.items()}
    if request.start not in positions or request.goal not in positions:
        status = (SurfacePlanningStatus.UNSUPPORTED if graph.has_unsupported else
                  SurfacePlanningStatus.NO_ROUTE_WITHIN_COMPLETE_SCOPE
                  if graph.complete_scope else SurfacePlanningStatus.NO_KNOWN_ROUTE)
        return _surface_candidate(request, graph, status)
    if request.goal_state is not None:
        if not (
            surface_overlaps_region(nodes_by_id[request.goal].surface, request.goal_state.region)
            and request.goal_state.support in {GoalSupport.SOLID, GoalSupport.ANY}
        ):
            return _surface_candidate(
                request, graph, SurfacePlanningStatus.UNSUPPORTED,
            )
    if surface_search_need(request) is SurfaceSearchNeed.SAME_SUPPORT_LOCAL_GOAL:
        return _surface_candidate(
            request, graph, SurfacePlanningStatus.NO_GRAPH_SEARCH_NEEDED,
            path_ids=(request.start,), final_resources=request.initial_resources,
        )
    adjacency: dict[SurfaceNodeId, list[SurfaceEdge]] = {
        node_id: [] for node_id in positions
    }
    for edge in graph.edges:
        # Reference search has no calculator anchor for height-changing walks.
        if (not _edge_requires_ground_traversal_proof(edge)
                and not _edge_is_varying_height_walk(edge, nodes_by_id)):
            adjacency[edge.start].append(edge)
    horizontal_tick_lower_bound = min((
        _surface_edge_cost_ticks(edge) / max(
            1,
            abs(edge.start.column_x - edge.end.column_x)
            + abs(edge.start.column_z - edge.end.column_z),
        )
        for edge in graph.edges
        if (edge.start.column_x != edge.end.column_x
            or edge.start.column_z != edge.end.column_z)
    ), default=1.0)
    start_state = PlannerStateKey(request.start, None, None)

    def heuristic(state: PlannerStateKey) -> float:
        horizontal = (
            abs(state.node_id.column_x - request.goal.column_x)
            + abs(state.node_id.column_z - request.goal.column_z)
        )
        return math.floor(horizontal * horizontal_tick_lower_bound)

    def goal_test(state: PlannerStateKey) -> bool:
        return state.node_id == request.goal

    def outgoing(state: PlannerStateKey) -> tuple[SurfaceEdge, ...]:
        return tuple(adjacency[state.node_id])

    def selection_cost(edge):
        return _surface_edge_selection_cost(
            edge, positions[edge.start], positions[edge.end], request.route_costs)

    resource_neutral = (
        not request.initial_resources.values
        and not request.minimum_resources.values
        and all(
            not edge.resource_change.deltas
            and (edge.transition is None
                 or not edge.transition.minimum_entry_resources.values)
            for edge in graph.edges
        )
    )
    if resource_neutral:
        search = _plain_search(
            start_state, request.goal, request.initial_resources,
            request.maximum_expansions, heuristic,
            outgoing,
            request.maximum_planning_seconds,
            goal_test=goal_test, next_states=_surface_successor_states,
            edge_cost=selection_cost, physical_edge_cost=_surface_edge_cost_ticks,
        )
    else:
        search = _resource_aware_search(
            start_state, request.goal,
            request.initial_resources, request.minimum_resources,
            request.maximum_expansions, heuristic,
            outgoing,
            request.maximum_planning_seconds,
            goal_test=goal_test, next_states=_surface_successor_states,
            edge_cost=selection_cost, physical_edge_cost=_surface_edge_cost_ticks,
        )
    if search.timed_out:
        return _with_exploration_evidence(_surface_candidate(
            request, graph, SurfacePlanningStatus.TIMEOUT,
            expanded=search.expanded,
        ), search)
    if search.path:
        if request.goal_state is not None and search.segments:
            terminal = search.segments[-1].transition
            if (terminal is None or not any(
                    state.mode in request.goal_state.allowed_modes
                    and state.pose in request.goal_state.allowed_poses
                    for state in terminal.exits)):
                return _surface_candidate(
                    request, graph, SurfacePlanningStatus.UNSUPPORTED,
                    expanded=search.expanded,
                )
        return _surface_candidate(
            request, graph, SurfacePlanningStatus.COMPLETE,
            tuple(state.node_id for state in search.path),
            search.segments,
            int(search.cost_seconds) * _PLANNING_TICK_SECONDS,
            int(search.cost_seconds),
            search.expanded, search.final_resources,
            tuple(search.path),
        )
    status = (SurfacePlanningStatus.UNSUPPORTED if graph.has_unsupported else
              SurfacePlanningStatus.NO_ROUTE_WITHIN_COMPLETE_SCOPE
              if graph.complete_scope else SurfacePlanningStatus.NO_KNOWN_ROUTE)
    return _surface_candidate(request, graph, status, expanded=search.expanded)


_GROUND_TRAVERSAL_PROOF_CACHE = GroundTraversalProofCache(128)


def _ground_traversal_cache_key(
    snapshot: KnownMapSnapshot,
    profile: GroundMotionProfile,
    state: PhysicsState,
    route: FixedRoute,
    dependencies: tuple[BlockPos, ...],
) -> tuple:
    speed = math.hypot(
        state.velocity_blocks_per_tick[0], state.velocity_blocks_per_tick[2]
    ) * 20.0
    direction = (
        round(route.points[1].x - route.points[0].x, 6),
        round(route.points[1].z - route.points[0].z, 6),
    )
    origin = route.points[0]
    base_x, base_y, base_z = (
        math.floor(origin.x), math.floor(origin.y), math.floor(origin.z)
    )
    return (
        JAVA_1_21_RULESET.ruleset_id,
        profile.profile_id,
        math.floor(speed * 10.0),
        direction,
        tuple((round(point.x - origin.x, 6),
               round(point.y - origin.y, 6),
               round(point.z - origin.z, 6))
              for point in route.points),
        (round(origin.x, 6), round(origin.y, 6), round(origin.z, 6)),
        snapshot.world.session.value,
        snapshot.world.geometry_revision,
        tuple((x - base_x, y - base_y, z - base_z)
              for x, y, z in dependencies),
    )


def plan_known_surface_snapshot(snapshot, ground_profile, action_profiles, request, *,
                                shape_candidate=None, **options):
    """Search, shape and prove selected boundaries before releasing a candidate."""
    from mc2p.motion_nav.route_joint_proof import prove_selected_turns
    from time import monotonic_ns

    refinement = _JointRouteRefinement()
    deadline = time.perf_counter_ns() + int(request.maximum_planning_seconds * 1e9)
    expansions = validation_ns = research_ns = rejections = 0
    missing = set()
    while True:
        started = monotonic_ns()
        candidate = _search_known_surface_snapshot(snapshot, ground_profile, action_profiles,
            request, refinement=refinement if rejections else None, **options)
        if rejections:
            research_ns += monotonic_ns() - started
        expansions += candidate.expanded_nodes
        if candidate.status is not SurfacePlanningStatus.COMPLETE:
            if missing and candidate.status is not SurfacePlanningStatus.TIMEOUT:
                old = candidate.information_need
                blockers = () if old is None else old.blockers
                additions = tuple(PlanningBlocker(cell, PlanningBlockerKind.ACTION_PRECONDITION,
                    "long-jump:turn", PlanningFrontierKind.ACTION, "selected-turn")
                    for cell in sorted(missing))
                need = PlanningInformationNeed(candidate.world_session, snapshot.snapshot_id,
                    candidate.request_id, candidate.goal_id, candidate.goal_revision,
                    candidate.request_sequence, (blockers + additions)[:128],
                    len(blockers) + len(additions) > 128 or (old is not None and old.truncated))
                candidate = replace(candidate, status=SurfacePlanningStatus.NO_KNOWN_ROUTE,
                                    information_need=need)
            break
        raw = candidate
        if shape_candidate is not None:
            candidate = shape_candidate(candidate)
        started = monotonic_ns()
        proof = prove_selected_turns(snapshot.world, candidate.path, candidate.segments,
                                     request.entry_physics_state, ground_profile)
        if proof.failed_index is not None and candidate is not raw:
            candidate = raw
            proof = prove_selected_turns(snapshot.world, raw.path, raw.segments,
                                         request.entry_physics_state, ground_profile)
        validation_ns += monotonic_ns() - started
        if proof.failed_index is None:
            if proof.segments is not candidate.segments:
                dependencies = set(candidate.dependencies)
                for edge in proof.segments:
                    dependencies.update(edge.dependencies)
                candidate = replace(candidate, segments=proof.segments,
                                    dependencies=tuple(sorted(dependencies)))
            break
        missing.update(proof.missing_cells)
        index = proof.failed_index
        # Keep the last approach edge distinguished too: a shared jump
        # may be reached with a different admissible takeoff.
        chain = raw.segments[max(0, index - 1):index + 2]
        rejections += 1
        time_left = (deadline - time.perf_counter_ns()) / 1e9
        expansions_left = request.maximum_expansions - candidate.expanded_nodes
        if time_left <= 0 or expansions_left <= 0 or not refinement.reject(chain):
            candidate = replace(raw, status=SurfacePlanningStatus.TIMEOUT,
                path=(), segments=(), dependencies=(), planner_states=(),
                total_cost_seconds=None, total_cost_ticks=None, selection_score=None,
                ground_traversal_plans=(),
                reasons=("expansion_budget",) if expansions_left <= 0 else ("joint_turn_budget",))
            break
        request = replace(request, maximum_expansions=expansions_left,
                          maximum_planning_seconds=time_left)
    return replace(candidate, expanded_nodes=expansions, joint_validation_ns=validation_ns,
                   joint_research_ns=research_ns, joint_rejections=rejections)


def _with_exploration_evidence(candidate, search):
    return replace(candidate, boundary=search.boundary, continuation=search.continuation,
                   continuation_facts=search.continuation_facts, blocked_facts=search.blocked_facts,
                   exploration_stats=search.exploration_stats,
                   planned_placement=search.planned_placement)


def _search_known_surface_snapshot(
    snapshot: KnownMapSnapshot,
    ground_profile: GroundMotionProfile,
    action_profiles: ActionProfiles,
    request: SurfacePlanningRequest,
    *,
    ground_mode_profile: GroundModeProfile | None = None,
    options: SurfacePlannerOptions = SurfacePlannerOptions(),
    enabled_action_specs: tuple | None = None,
    connection_cache=None,
    hypothetical_strategy_id: str = "known",
    outgoing_filter=None,
    standing_query=None,
    refinement=None,
    exploration_goal=None,
    exploration_goal_known=True,
    continuation_search=None,
) -> SurfaceRouteCandidate:
    """Search a detached snapshot while expanding only reached surface columns."""
    if request.cost_recipe is not None or (request.costs_enabled and request.route_costs is None):
        raise ContractViolation("enabled costs require worker preparation before search")
    from mc2p.motion_nav.actions.registry import ACTION_REGISTRY
    started_ns = time.perf_counter_ns()
    if (type(snapshot) is not KnownMapSnapshot
            or type(ground_profile) is not GroundMotionProfile
            or type(action_profiles) is not ActionProfiles
            or type(request) is not SurfacePlanningRequest):
        raise ContractViolation(
            "surface snapshot planning requires snapshot, profiles and request"
        )
    expander = _SurfaceExpander(snapshot.world, snapshot.bounds, ground_profile,
        action_profiles, ground_mode_profile=ground_mode_profile,
        damage_budget=request.damage_budget, allow_partial_surfaces=True,
        options=options, enabled_action_specs=enabled_action_specs,
        connection_cache=connection_cache,
        hypothetical_strategy_id=hypothetical_strategy_id, standing_query=standing_query)

    def discovered_graph() -> SurfaceGraph:
        edges = tuple(sorted(
            (edge for edges in expander.edge_cache.values() for edge in edges),
            key=_surface_edge_identity,
        ))
        return SurfaceGraph(
            snapshot.world.session.value, snapshot.world.geometry_revision,
            expander.actual_bounds(),
            tuple(expander.nodes[node_id] for node_id in sorted(expander.nodes)),
            edges, expander.has_unsupported,
            expander.ground_profile,
        )

    required_top_clearance = max((
        math.ceil(max(0.0, *(point[1] for point in profile.reference_positions)))
        for profile in action_profiles.all_profiles() if type(profile) is AirMotionProfile
    ), default=0)
    if snapshot.bounds.extra_top_clearance_cells < required_top_clearance:
        return _surface_candidate(
            request, discovered_graph(), SurfacePlanningStatus.UNSUPPORTED,
            reasons=("insufficient_top_clearance",),
        )

    if snapshot.world.session.value != request.world_session:
        return _surface_candidate(
            request, discovered_graph(), SurfacePlanningStatus.UNSUPPORTED,
        )
    start = expander.node(
        request.start,
        frontier_kind=PlanningFrontierKind.START,
        frontier_key=f"start:{request.start!r}",
    )
    goal = None if not exploration_goal_known else expander.node(
        request.goal,
        frontier_kind=PlanningFrontierKind.GOAL,
        frontier_key=f"goal:{request.goal!r}",
    )
    if start is None or goal is None and exploration_goal is None:
        graph = discovered_graph()
        information_need = expander.information_need(request, snapshot)
        status = (
            SurfacePlanningStatus.NO_KNOWN_ROUTE if information_need is not None else
            SurfacePlanningStatus.UNSUPPORTED if graph.has_unsupported else
            SurfacePlanningStatus.NO_ROUTE_WITHIN_COMPLETE_SCOPE
            if graph.complete_scope else SurfacePlanningStatus.NO_KNOWN_ROUTE
        )
        return _surface_candidate(
            request, graph, status, information_need=information_need,
        )
    if goal is not None and request.goal_state is not None:
        if not (
            surface_overlaps_region(goal.surface, request.goal_state.region)
            and request.goal_state.support in {GoalSupport.SOLID, GoalSupport.ANY}
        ):
            return _surface_candidate(
                request, discovered_graph(), SurfacePlanningStatus.UNSUPPORTED,
            )
    if goal is not None and surface_search_need(request) is SurfaceSearchNeed.SAME_SUPPORT_LOCAL_GOAL:
        return _surface_candidate(
            request, discovered_graph(),
            SurfacePlanningStatus.NO_GRAPH_SEARCH_NEEDED,
            path_ids=(request.start,), final_resources=request.initial_resources,
        )

    unit_cost_ticks = expander.horizontal_cost_lower_bound_ticks()
    planning_walk_ticks = (seconds_to_planning_ticks(
        1.0 / ground_profile.maximum_speed_blocks_per_second)
        if options.first_layer_pricing else None)

    start_state = PlannerStateKey(request.start, None, None)
    has_entry_physics = (request.entry_physics_state is not None
                         and request.entry_physics_state.session == snapshot.world.session)
    target_position = goal.position if goal is not None else exploration_goal
    estimate = (None if exploration_goal is None else
                expander.exploration_heuristic(target_position, has_entry_physics))

    def heuristic(state: PlannerStateKey) -> float:
        if estimate is not None:
            return estimate(expander.nodes[state.node_id].position)
        return (
            abs(state.node_id.column_x - request.goal.column_x)
            + abs(state.node_id.column_z - request.goal.column_z)
        ) * unit_cost_ticks

    def goal_test(state: PlannerStateKey) -> bool:
        return goal is not None and state.node_id == request.goal

    def outgoing(state: PlannerStateKey) -> tuple[SurfaceEdge, ...]:
        return tuple(
            edge for edge in expander.outgoing(state.node_id)
            if (outgoing_filter is None or outgoing_filter(edge))
            and (has_entry_physics or not _edge_is_varying_height_walk(edge, expander.nodes))
            and (
                state.first_ground_run
                or not _edge_requires_ground_traversal_proof(edge)
            )
        )

    def selection_cost(edge):
        return _surface_edge_selection_cost(
            edge, expander.nodes[edge.start].position,
            expander.nodes[edge.end].position, request.route_costs,
            planning_walk_ticks)

    def run_search() -> _SearchResult:
        next_states = (_surface_successor_states if refinement is None
                       else refinement.next_states)
        if continuation_search is not None:
            return continuation_search(expander, request, start_state, goal, estimate,
                outgoing, next_states, selection_cost, planning_walk_ticks, has_entry_physics)
        if expander.resource_neutral(request):
            return _plain_search(
                start_state, request.goal, request.initial_resources,
                request.maximum_expansions, heuristic, outgoing,
                request.maximum_planning_seconds,
                goal_test=goal_test, next_states=next_states,
                edge_cost=selection_cost, physical_edge_cost=_surface_edge_cost_ticks,
            )
        return _resource_aware_search(
            start_state, request.goal,
            request.initial_resources, request.minimum_resources,
            request.maximum_expansions, heuristic, outgoing,
            request.maximum_planning_seconds,
            goal_test=goal_test, next_states=next_states,
            edge_cost=selection_cost, physical_edge_cost=_surface_edge_cost_ticks,
        )

    disabled_continuous_descent_walk_edges: set[
        tuple[SurfaceNodeId, SurfaceNodeId]
    ] = set()

    def continuous_descent_walk(value: _SearchResult) -> _SearchResult:
        for spec in expander.edge_generation_specs:
            value = spec.promote_consecutive_edges(
                expander.edge_context, value, disabled_continuous_descent_walk_edges,
            )
        return value

    search = continuous_descent_walk(run_search())
    traversal_plans: tuple[GroundTraversalPlan, ...] = ()

    def proof_runs(value: _SearchResult) -> tuple[tuple[int, int], ...]:
        """Return maximal Walk runs that contain at least one proof edge."""
        runs = []
        start_index = 0
        while start_index < len(value.segments):
            if not _edge_forms_ground_traversal_run(value.segments[start_index]):
                start_index += 1
                continue
            end_index = start_index
            while (end_index + 1 < len(value.segments)
                   and _edge_forms_ground_traversal_run(value.segments[end_index + 1])
                   and type(value.segments[end_index + 1]) is type(value.segments[start_index])):
                end_index += 1
            if any(
                _edge_requires_ground_traversal_proof(value.segments[index])
                for index in range(start_index, end_index + 1)
            ):
                runs.append((start_index, end_index))
            start_index = end_index + 1
        return tuple(runs)

    # Only the first continuous ground run has the request's concrete entry
    # state.  Later runs need an exit state from the preceding action; until
    # that proof chain exists, remove their proof-only edges and search again.
    # Recheck every replacement route instead of assuming one fallback is safe.
    for _ in range(16):
        runs = proof_runs(search)
        if not runs or not search.path:
            break
        later = tuple(run for run in runs if run[0] != 0)
        if later:
            for first, last in later:
                expander.disabled_ground_walk_edges.update(
                    (search.segments[index].start, search.segments[index].end)
                    for index in range(first, last + 1)
                    if _edge_requires_ground_traversal_proof(search.segments[index])
                )
            search = continuous_descent_walk(run_search())
            continue
        if not has_entry_physics:
            first, last = runs[0]
            disabled_continuous_descent_walk_edges.update(
                (edge.start, edge.end)
                for edge in search.segments[first:last + 1]
                if (
                    _edge_forms_ground_traversal_run(edge)
                    and abs(
                        expander.nodes[edge.start].position[1]
                        - expander.nodes[edge.end].position[1]
                    ) > .6 + 1.0e-9
                )
            )
            expander.disabled_ground_walk_edges.update(
                (search.segments[index].start, search.segments[index].end)
                for index in range(first, last + 1)
                if _edge_requires_ground_traversal_proof(search.segments[index])
            )
            search = continuous_descent_walk(run_search())
            continue

        first, last = runs[0]
        states = search.path[first:last + 2]
        node_path = tuple(state.node_id for state in states)
        route, proof_node_path = ground_traversal_entry_route(
            request.entry_physics_state,
            tuple(RoutePoint(*expander.nodes[node].position) for node in node_path),
            node_path,
            f"{request.request_id}-ground-traversal-{first}",
        )
        run_edges = search.segments[first:last + 1]
        dependencies = tuple(sorted({
            cell for edge in run_edges for cell in edge.dependencies
        }))
        key = _ground_traversal_cache_key(
            snapshot, ground_profile, request.entry_physics_state,
            route, dependencies,
        )
        continuation = None
        if (search.boundary is None and request.goal_state is not None and last == len(search.segments) - 1
                and ACTION_REGISTRY.for_edge(type(run_edges[-1])).allows_goal_tail_continuation(
                    expander.movement_mode)):
            goal_surface = expander.nodes[search.path[-1].node_id].surface
            terminal = standable_point_in_region(snapshot.world, goal_surface,
                request.goal_state.region, connection_from=goal_surface.position,
                ground_profile=ground_profile)
            final = route.points[-1]
            if (terminal.status is QueryStatus.FEASIBLE
                    and math.dist(terminal.position, (final.x, final.y, final.z)) > 1.0e-6):
                before = route.points[-2]
                dx, dz = final.x - before.x, final.z - before.z
                length = math.hypot(dx, dz)
                if length > 1.0e-7:
                    continuation = MotionContinuationRequirement(SegmentEntryWindow(
                        (final.x, final.y, final.z), (dx / length, dz / length),
                        -.25, .10, .25, final.y - .10, final.y + .10,
                        .1, ground_profile.maximum_speed_blocks_per_second + .10,
                        math.pi, frozenset({"standing"}), frozenset({MovementMode.WALK}),
                        None, None, "d053-ground-goal-tail-entry-v1",
                    ), MovementMode.WALK, f"{request.request_id}-ground-goal-tail")
        key += (continuation,)
        verified = _GROUND_TRAVERSAL_PROOF_CACHE.get(key)
        if verified is None:
            verified = verify_ground_traversal(
                request.entry_physics_state, route,
                PhysicsWorldView(snapshot.world, JAVA_1_21_RULESET),
                ground_profile, maximum_ticks=200,
                surface_node_path=proof_node_path,
                continuation=continuation,
            )
            _GROUND_TRAVERSAL_PROOF_CACHE.put(key, verified)
        disabled = {
            (edge.start, edge.end) for edge in run_edges
            if _edge_requires_ground_traversal_proof(edge)
        }
        if verified.status is not GroundTraversalStatus.VERIFIED:
            disabled_continuous_descent_walk_edges.update(
                (edge.start, edge.end)
                for edge in run_edges
                if (
                    _edge_forms_ground_traversal_run(edge)
                    and abs(
                        expander.nodes[edge.start].position[1]
                        - expander.nodes[edge.end].position[1]
                    ) > .6 + 1.0e-9
                )
            )
            expander.disabled_ground_walk_edges.update(disabled)
            search = continuous_descent_walk(run_search())
            continue

        assert verified.plan is not None
        estimated_run_ticks = sum(
            _surface_edge_cost_ticks(edge) for edge in run_edges
        )
        formal_total = (
            int(search.cost_seconds)
            - estimated_run_ticks
            + verified.plan.estimated_ticks
        )
        # A verified continuous-ground run already has calculator-derived
        # cost and executable commands.  Do not disable it merely to compare
        # the fixed-cost Step fallback: that recreates the same geometric
        # route with stop-and-go actions and can even lose the next stair's
        # entry surface.  Step remains available when verification fails.
        search = replace(search, cost_seconds=float(formal_total))
        traversal_plans = (verified.plan,)
        break
    else:
        search = replace(search, path=(), segments=(), cost_seconds=None)
    graph = discovered_graph()
    if search.timed_out:
        return _surface_candidate(
            request, graph, SurfacePlanningStatus.TIMEOUT,
            expanded=search.expanded,
        )
    if search.path:
        # Exploration keeps the original strict leg for real-map admission, where
        # it can still use the strict edge if the live traversal proof fails.
        if not traversal_plans and hypothetical_strategy_id == "known":
            from mc2p.motion_nav.actions.controlled_drop import prove_low_descent

            descent = prove_low_descent(expander.edge_context,
                tuple(expander.nodes[state.node_id] for state in search.path),
                search.segments, request.entry_physics_state)
            if descent is not None:
                promoted, plan = descent
                segments = list(search.segments)
                for index, walk in promoted:
                    segments[index] = walk
                search = replace(search, segments=tuple(segments))
                traversal_plans = (plan,)
        if search.boundary is None and request.goal_state is not None and search.segments:
            terminal = search.segments[-1].transition
            if (terminal is None or not any(
                    state.mode in request.goal_state.allowed_modes
                    and state.pose in request.goal_state.allowed_poses
                    for state in terminal.exits)):
                return _surface_candidate(
                    request, graph, SurfacePlanningStatus.UNSUPPORTED,
                    expanded=search.expanded,
                )
        candidate = _surface_candidate(
            request, graph, SurfacePlanningStatus.COMPLETE,
            tuple(state.node_id for state in search.path),
            search.segments,
            int(search.cost_seconds) * _PLANNING_TICK_SECONDS if search.segments else None,
            int(search.cost_seconds) if search.segments else None,
            search.expanded, search.final_resources,
            tuple(search.path),
            ground_traversal_plans=traversal_plans,
        )
        return rescore_surface_candidate(
            _with_exploration_evidence(replace(candidate, planning_walk_ticks=planning_walk_ticks,
                    clipped_axes=tuple(sorted(expander.clipped_axes))), search),
            request.route_costs,
        )
    information_need = expander.information_need(request, snapshot)
    status = (
        SurfacePlanningStatus.SCOPE_TOO_SMALL if expander.scope_truncated else
        SurfacePlanningStatus.NO_KNOWN_ROUTE if information_need is not None else
        SurfacePlanningStatus.UNSUPPORTED if graph.has_unsupported else
        SurfacePlanningStatus.NO_ROUTE_WITHIN_COMPLETE_SCOPE
        if graph.complete_scope else SurfacePlanningStatus.NO_KNOWN_ROUTE
    )
    if continuation_search is not None and not expander.clipped_axes and not search.blocked_facts:
        status = SurfacePlanningStatus.NO_KNOWN_ROUTE if information_need is not None else status
    if dict(search.exploration_stats).get('closed_component'):
        status, information_need = SurfacePlanningStatus.NO_ROUTE_WITHIN_COMPLETE_SCOPE, None
    candidate = _surface_candidate(request, graph, status, expanded=search.expanded,
                                   information_need=information_need)
    return _with_exploration_evidence(replace(candidate,
        clipped_axes=tuple(sorted(expander.clipped_axes))), search)


def dijkstra_surface_reference(graph: SurfaceGraph, start: SurfaceNodeId,
                               goal: SurfaceNodeId) -> float | None:
    """Independent small-graph reference; never a live planning hot path."""
    if type(graph) is not SurfaceGraph:
        raise ContractViolation("surface reference requires a surface graph")
    nodes = {node.node_id: node for node in graph.nodes}
    if start not in nodes or goal not in nodes:
        return None
    adjacency: dict[SurfaceNodeId, list[SurfaceEdge]] = {node: [] for node in nodes}
    for edge in graph.edges:
        if (not _edge_requires_ground_traversal_proof(edge)
                and not _edge_is_varying_height_walk(edge, nodes)):
            adjacency[edge.start].append(edge)
    queue = [(0, start)]
    costs = {start: 0}
    while queue:
        cost, current = heapq.heappop(queue)
        if cost != costs.get(current):
            continue
        if current == goal:
            return cost * _PLANNING_TICK_SECONDS
        for edge in adjacency[current]:
            candidate = cost + _surface_edge_cost_ticks(edge)
            if candidate < costs.get(edge.end, math.inf):
                costs[edge.end] = candidate
                heapq.heappush(queue, (candidate, edge.end))
    return None
