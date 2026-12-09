"""Control-thread admission boundary for B04 background route candidates."""
from __future__ import annotations

from mc2p.motion_nav.actions.registry import ACTION_REGISTRY, action_spec
from mc2p.motion_nav.actions.contracts import DependencyValidation, EdgeToSegmentContext
from mc2p.motion_nav.landing_evidence import direct_drop_visual_evidence_sufficient

from dataclasses import dataclass, replace
from enum import StrEnum
import hashlib
import json
import math

from mc2p.contracts.common import ContractViolation
from mc2p.motion_nav.action_route import (
    ActionRoute, WalkSegment, canonical_surface_node_path,
)
from mc2p.motion_nav.async_work import AsyncWorkIdentity
from mc2p.motion_nav.route_docking import (
    ForwardEntrySelection, RouteEntryDecision, RouteEntryKind, accept_relaxed_entry, dock_route_entry,
    ordinary_ground_strict_entry_distances, relaxed_entry_profiles, select_forward_ground_entry,
)
from mc2p.motion_nav.body_state import BODY_STATE_DECLARATIONS, classify_body_state
from mc2p.motion_nav.fixed_route import (
    FixedRoute, FixedRouteConfig, FixedRouteController, RiskTieredTrackingConfig, RoutePoint,
    DEFAULT_RISK_TIERED_TRACKING,
)
from mc2p.motion_nav.geometry import QueryStatus, query_support, sweep
from mc2p.motion_nav.ground_modes import (
    GroundModeProfiles, item_use_allows_sprint, observed_ground_mode,
)
from mc2p.motion_nav.ground_motion import GroundMotionProfile
from mc2p.motion_nav.ground_navigation import observed_subblock_start_support
from mc2p.motion_nav.ground_route_execution import GroundCompletionRegion, GroundRouteExecutionContract
from mc2p.motion_nav.landing_edge_probe import (
    LandingEdgeProbe,
)
from mc2p.motion_nav.movement_transition import compose_movement_transitions
from mc2p.motion_nav.movement_transition import (
    GoalState, GoalSupport, MovementMode, ResourceState,
)
from mc2p.motion_nav.movement_transition import MovementTransition
from mc2p.motion_nav.motion_candidate import MotionCandidateAdmission, MotionCandidateAdmitter, MotionCandidateContext, MotionCandidateStatus, VerifiedMotionCandidate
from mc2p.motion_nav.motion_solver import VerifiedMotionResult
from mc2p.motion_nav.motion_risk import TaskDamageBudget
from mc2p.motion_nav.motion_risk import MOVEMENT_DAMAGE_BUDGET_RESOURCE
from mc2p.motion_nav.online_motion import InputApplicationLedger, StateAnchor
from mc2p.motion_nav.physics_adapter import PhysicsWorldView
from mc2p.motion_nav.route_validation import (
    ActiveRouteValidation,
    ActiveRouteValidationDisposition,
    ActiveRouteValidationIdentity,
    ActiveRouteValidationPlan,
    ActiveRouteValidationReason,
    DependencyOwner,
    DependencyOwnerKind,
    DependencyProvenance,
    GroundCapabilityIdentity,
    InitialConnectionValidation,
    StandableConnectionQueryArgs,
    StandableRegionQueryArgs,
    SurfaceEdgeQueryArgs,
    WalkActionValidationPlan,
    WalkLegValidationBinding,
    WalkValidationQueryKind,
    WalkValidationRecipe,
    RouteProgressEvidence,
    RouteValidationBudget,
    ground_profile_allows_walk_clearance,
    replay_walk_validation_recipe, query_surface_walk_edge,
)
from mc2p.motion_nav.known_map_planner import (
    SurfacePlanningRequest,
    WalkNodeId,
    SurfacePlanningStatus, SurfaceRouteCandidate, SurfaceWalkEdge,
    SurfaceControlledDropEdge, SurfaceJumpGapEdge, SurfaceJumpUpEdge,
    seconds_to_planning_ticks,
)
from mc2p.motion_nav.step_transition import StepEdge
from mc2p.motion_nav.support_surfaces import StandablePointResult, SupportSurface, SurfaceNodeId, query_standable_connection, query_support_surfaces, standable_point_in_region, standable_region_in_goal
from mc2p.motion_nav.thin_snow import thin_snow_foundations_along, thin_snow_ground_view
from mc2p.motion_nav.runtime_adapter import NavigationFrame
from mc2p.motion_nav.segment_entry import (
    STEP_ENTRY_BACKWARD_OFFSET_BLOCKS, SegmentEntryWindow, body_fits_segment_entry,
)
from mc2p.motion_nav.world_model import Aabb, BlockPos, CellKnowledge, WorldQueryCache, WorldView
from mc2p.motion_nav.world_snapshot import DependencyStatus


def _admission_proof_owner_id(route_id: str) -> str:
    return f"{route_id}/validation/admission-proof"


class _GoalRegionQueries:
    """Facts and exact terminal connections owned by one admission only."""

    def __init__(self, world: WorldView, profile: GroundMotionProfile | None = None,
                 *, ground_connections=None, query_cache: WorldQueryCache | None = None) -> None:
        self.cache = WorldQueryCache(world) if query_cache is None else query_cache
        self.profile = profile
        self._connections = {
            (end, end.position, start.position): StandablePointResult(
                QueryStatus.FEASIBLE, end.position, deps)
            for (start, end, _), deps in (ground_connections or {}).items()
        }

    def connection(self, surface: SupportSurface, position, incoming):
        # The world is fixed by this object; dimensions remain the connection
        # query defaults (.6, 1.8), with no observed-start support override.
        # Keep the complete surface, including its dependency ordering.
        self.cache.validate_for(self.cache.world)
        key = (surface, position, incoming)
        result = self._connections.get(key)
        if result is None:
            result = query_standable_connection(
                self.cache.world, surface, position, incoming,
                query_cache=self.cache, ground_profile=self.profile, allow_thin_snow=True,
            )
            self._connections[key] = result
        return result


def _body_meets_action_entry(route: ActiveRoute, frame: NavigationFrame) -> bool:
    mode = observed_ground_mode(frame.body)
    if mode is None:
        return False
    first = route.action_route.actions[0]
    window, entry = action_spec(first).route_entry_window(first)
    if window is not None:
        return body_fits_segment_entry(window, frame.body, mode)
    if entry is None:
        return False
    speed = math.hypot(frame.body.velocity_blocks_per_second[0],
                       frame.body.velocity_blocks_per_second[2])
    return (mode is entry.mode and frame.body.pose == entry.pose
        and entry.minimum_speed_blocks_per_second <= speed + 1.e-12
        and speed <= entry.maximum_speed_blocks_per_second + 1.e-12)


class AdmissionStatus(StrEnum):
    ACCEPTED = "accepted"
    NEEDS_INFORMATION = "needs_information"
    NOT_APPLICABLE = "not_applicable"
    REJECTED = "rejected"


def _action_route_length(route: ActionRoute) -> float:
    total = 0.
    for action in route.actions:
        total += ACTION_REGISTRY.for_type(type(action)).segment_path_length(action)
    return total


class AdmissionReason(StrEnum):
    GOAL_STANDING_POINT_UNAVAILABLE = "goal_standing_point_unavailable"
    GOAL_STANDING_POINT_NEEDS_INFORMATION = "goal_standing_point_needs_information"
    CANDIDATE_NOT_COMPLETE = "candidate_not_complete"
    PLANNING_REQUEST_REPLACED = "planning_request_replaced"
    WORLD_SESSION_CHANGED = "world_session_changed"
    GOAL_REVISION_CHANGED = "goal_revision_changed"
    CANDIDATE_BASIS_MISMATCH = "candidate_basis_mismatch"
    CURRENT_GOAL_NOT_SATISFIED = "current_goal_not_satisfied"
    ROUTE_RISK_POLICY_CHANGED = "route_risk_policy_changed"
    ROUTE_CAPABILITIES_CHANGED = "route_capabilities_changed"
    WORLD_DELTA_MISSING = "world_delta_missing"
    ROUTE_DEPENDENCIES_CHANGED = "route_dependencies_changed"
    CURRENT_BODY_CANNOT_CONNECT = "current_body_cannot_connect"
    CANDIDATE_HAS_NO_ACTIONS = "candidate_has_no_actions"
    ROUTE_RESOURCE_UNOBSERVABLE = "route_resource_unobservable"
    ROUTE_RESOURCES_BELOW_MINIMUM = "route_resources_below_minimum"
    ROUTE_ENTRY_RESOURCES_UNAVAILABLE = "route_entry_resources_unavailable"
    ROUTE_RESOURCES_UNAVAILABLE = "route_resources_unavailable"
    GROUND_TRAVERSAL_PROOF_MISSING = "ground_traversal_proof_missing"
    LANDING_VISUAL_EVIDENCE_MISSING = "landing_visual_evidence_missing"
    CANDIDATE_ADMITTED = "candidate_admitted"


@dataclass(frozen=True, slots=True)
class ExecutableCorridor:
    node_ids: tuple[WalkNodeId | SurfaceNodeId, ...]
    dependencies: tuple[BlockPos, ...]
    length_blocks: float
    stop_node: WalkNodeId | SurfaceNodeId

    def affected_by(self, changed_cells: tuple[BlockPos, ...]) -> bool:
        return bool(set(self.dependencies).intersection(changed_cells))


def _surface_identity(surface: SupportSurface) -> tuple[int, int, int, int]:
    node = surface.node_id
    return (
        node.column_x,
        node.column_z,
        node.vertical_band,
        node.surface_index,
    )


def _uses_strict_action_dependencies(action: object) -> bool:
    return (action_spec(action).dependency_validation is DependencyValidation.STRICT_ACTION
            or getattr(action, "traversal_plan", None) is not None)


def _validate_completion_surface(
    action: object,
    args: StandableRegionQueryArgs,
) -> None:
    """Bind a completion proof to the declared endpoint of one action."""
    surface = args.surface
    expected = args.expected_region
    if (expected.surface_identity != _surface_identity(surface)
            or abs(expected.support_height - surface.position[1]) > 1.0e-9):
        raise ContractViolation(
            "completion region differs from its recipe surface"
        )
    traversal_plan = getattr(action, "traversal_plan", None)
    if traversal_plan is not None:
        surface_path = traversal_plan.surface_node_path
        terminal = traversal_plan.route.points[-1]
        if (not surface_path or surface_path[-1] != surface.node_id
                or (terminal.x, terminal.y, terminal.z)
                    != expected.reference_point):
            raise ContractViolation(
                "completion recipe differs from strict traversal endpoint"
            )
        return
    end_surface = getattr(action, "end_surface", None)
    if end_surface is not None:
        if type(end_surface) is not SupportSurface or surface != end_surface:
            raise ContractViolation(
                "completion recipe differs from strict action endpoint"
            )
        return
    edge = getattr(action, "edge", None)
    endpoint = getattr(edge, "end", None)
    if (type(endpoint) is not tuple or len(endpoint) != 3
            or any(type(value) is not int for value in endpoint)):
        raise ContractViolation(
            "strict action does not declare a completion endpoint"
        )
    node = surface.node_id
    if ((node.column_x, node.vertical_band, node.column_z) != endpoint
            or abs(surface.position[1] - float(endpoint[1])) > 1.0e-9):
        raise ContractViolation(
            "completion recipe differs from strict action endpoint"
        )


@dataclass(frozen=True, slots=True)
class ActiveRoute:
    route_id: str
    route_revision: int
    source_request_id: str
    goal_id: str
    goal_revision: int
    world_session: str
    fixed_route: FixedRoute | None
    fixed_route_length_blocks: float
    connection_length_blocks: float
    connection_dependencies: tuple[BlockPos, ...]
    corridor: ExecutableCorridor
    action_route: ActionRoute
    goal_state: GoalState | None = None
    planning_generation: int = 0
    work_identity: AsyncWorkIdentity | None = None
    validation_plan: ActiveRouteValidationPlan | None = None
    refinement_source: SurfaceRouteCandidate | None = None
    refinement_cursor: int = 0
    refinement_parent_id: str | None = None
    admission_observation_sequence_id: int | None = None

    def __post_init__(self) -> None:
        if (self.validation_plan is not None
                and type(self.validation_plan) is not ActiveRouteValidationPlan):
            raise ContractViolation("active route validation plan must be typed")
        if self.validation_plan is None:
            return
        action_count = len(self.action_route.actions)
        if any(not 0 <= owner.action_index < action_count
               for owner in self.validation_plan.owners):
            raise ContractViolation("validation owner action is outside active route")
        for action_index, action in enumerate(self.action_route.actions):
            action_owners = tuple(
                owner for owner in self.validation_plan.owners
                if owner.action_index == action_index
            )
            covered = {
                position
                for owner in action_owners
                for position in self.validation_plan.dependencies_for_owner(
                    owner.owner_id
                )
            }
            expected = set(action.dependencies)
            for owner in action_owners:
                if owner.kind is DependencyOwnerKind.COMPLETION_REGION:
                    region = self.validation_plan.recipe(owner.recipe_ref).standable_region
                    assert region is not None
                    expected.update(region.expected_region.dependencies)
            if covered != expected:
                raise ContractViolation(
                    "validation owners do not exactly cover action dependencies"
                )
        has_initial_connection = self.connection_length_blocks > 1.0e-9
        if has_initial_connection != (
                self.validation_plan.initial_connection is not None):
            raise ContractViolation(
                "validation initial connection metadata differs from active route"
            )
        if self.validation_plan.initial_connection is not None:
            initial_owner_ref = (
                self.validation_plan.initial_connection.owner_ref
            )
            if set(self.validation_plan.dependencies_for_owner(
                    initial_owner_ref)) != set(self.connection_dependencies):
                raise ContractViolation(
                    "validation initial owner differs from connection dependencies"
                )
        for action_plan in self.validation_plan.action_plans:
            if not 0 <= action_plan.action_index < action_count:
                raise ContractViolation("validation action plan is outside active route")
            action = self.action_route.actions[action_plan.action_index]
            if (not action_spec(action).owns_segmented_validation_plan
                    or action.fixed_route.route_id != action_plan.fixed_route_id):
                raise ContractViolation("validation action plan differs from active route")
            points = action.fixed_route.points
            progress = [0.0]
            for first, second in zip(points, points[1:]):
                progress.append(progress[-1] + math.dist(
                    (first.x, first.y, first.z),
                    (second.x, second.y, second.z),
                ))
            for leg in action_plan.legs:
                if leg.end_point_index >= len(points):
                    raise ContractViolation("validation leg is outside its fixed route")
                if (abs(progress[leg.start_point_index]
                        - leg.start_progress_blocks) > 1.0e-9
                        or abs(progress[leg.end_point_index]
                               - leg.end_progress_blocks) > 1.0e-9):
                    raise ContractViolation("validation leg progress differs from fixed route")
                recipe = self.validation_plan.recipe(leg.recipe_ref)
                start = points[leg.start_point_index]
                end = points[leg.end_point_index]
                start_position = start.x, start.y, start.z
                end_position = end.x, end.y, end.z
                if recipe.query_kind is WalkValidationQueryKind.SURFACE_EDGE:
                    assert recipe.surface_edge is not None
                    if (recipe.surface_edge.start_surface.position != start_position
                            or recipe.surface_edge.end_surface.position != end_position):
                        raise ContractViolation(
                            "surface validation recipe differs from fixed route"
                        )
                else:
                    assert recipe.standable_connection is not None
                    if (recipe.standable_connection.connection_from != start_position
                            or recipe.standable_connection.position != end_position):
                        raise ContractViolation(
                            "standable validation recipe differs from fixed route"
                        )
        for owner in self.validation_plan.owners:
            action = self.action_route.actions[owner.action_index]
            if owner.kind is DependencyOwnerKind.COMPLETION_REGION:
                recipe = self.validation_plan.recipe(owner.recipe_ref)
                args = recipe.standable_region
                if (args is None or self.goal_state is None
                        or args.goal_region != self.goal_state.region):
                    raise ContractViolation(
                        "completion recipe differs from active goal"
                    )
                if owner.action_index != action_count - 1:
                    raise ContractViolation(
                        "completion owner must bind the final action"
                    )
                if owner.fixed_route_id is None:
                    _validate_completion_surface(action, args)
                    continue
                if (args.expected_region.surface_identity
                        != _surface_identity(args.surface)
                        or abs(args.expected_region.support_height
                               - args.surface.position[1]) > 1.0e-9):
                    raise ContractViolation(
                        "completion region differs from its recipe surface"
                    )
                fixed_route = getattr(action, "fixed_route", None)
                if (type(fixed_route) is not FixedRoute
                        or fixed_route.execution_contract is None
                        or args.expected_region != fixed_route
                            .execution_contract.completion_region):
                    raise ContractViolation(
                        "completion recipe differs from final route contract"
                    )
            if owner.fixed_route_id is None:
                continue
            if (not action_spec(action).owns_segmented_validation_plan
                    or action.fixed_route.route_id != owner.fixed_route_id):
                raise ContractViolation("validation owner fixed route differs")
        if (self.validation_plan.initial_connection is not None
                and abs(
                    self.validation_plan.initial_connection
                    .retire_after_progress_blocks
                    - self.connection_length_blocks
                ) > 1.0e-9):
            raise ContractViolation("validation initial connection length differs")
        if self.validation_plan.initial_connection is not None:
            owner = self.validation_plan.owner(
                self.validation_plan.initial_connection.owner_ref
            )
            if owner.recipe_ref is not None:
                recipe = self.validation_plan.recipe(owner.recipe_ref)
                if (recipe.query_kind
                        is not WalkValidationQueryKind.STANDABLE_CONNECTION):
                    raise ContractViolation(
                        "initial connection requires a standable recipe"
                    )
                action = self.action_route.actions[owner.action_index]
                if not action_spec(action).owns_segmented_validation_plan or len(
                        action.fixed_route.points) < 2:
                    raise ContractViolation(
                        "initial connection lacks fixed route points"
                    )
                first, second = action.fixed_route.points[:2]
                assert recipe.standable_connection is not None
                if (recipe.standable_connection.connection_from
                        != (first.x, first.y, first.z)
                        or recipe.standable_connection.position
                        != (second.x, second.y, second.z)):
                    raise ContractViolation(
                        "initial connection recipe differs from fixed route"
                    )

    @property
    def dependencies(self) -> tuple[BlockPos, ...]:
        """All admitted dependencies, including the terminal completion proof."""
        if self.validation_plan is not None:
            return tuple(item.position for item in self.validation_plan.dependency_provenance)
        return tuple(sorted(set(self.connection_dependencies) | set(self.action_route.dependencies)))


@dataclass(frozen=True, slots=True)
class _StandableQueryProof:
    args: StandableConnectionQueryArgs
    dependencies: tuple[BlockPos, ...]


@dataclass(frozen=True, slots=True)
class _ExactTerminalExecutionDependencies:
    """Keep terminal proof sources separate from the preceding route."""

    action_index: int
    preterminal_dependencies: tuple[BlockPos, ...]
    exact_dependencies: tuple[BlockPos, ...]
    uses_initial_connection: bool = False
    completion_dependencies: tuple[BlockPos, ...] = ()

    def __post_init__(self) -> None:
        if type(self.action_index) is not int or self.action_index < 0:
            raise ContractViolation("exact terminal action index is invalid")
        if type(self.uses_initial_connection) is not bool:
            raise ContractViolation("exact terminal proof source must be typed")
        for values, name in (
            (self.preterminal_dependencies, "preterminal dependencies"),
            (self.exact_dependencies, "exact terminal dependencies"),
            (self.completion_dependencies, "completion dependencies"),
        ):
            if (type(values) is not tuple
                    or values != tuple(sorted(set(values)))):
                raise ContractViolation(f"{name} must be sorted and unique")

    @property
    def execution_dependencies(self) -> tuple[BlockPos, ...]:
        return tuple(sorted(
            set(self.preterminal_dependencies) | set(self.exact_dependencies)
            | set(self.completion_dependencies)
        ))


@dataclass(frozen=True, slots=True)
class _ForwardGroundEntry:
    length_blocks: float
    proof: _StandableQueryProof
    path_index: int = 1
    connection_transition: MovementTransition | None = None


@dataclass(frozen=True, slots=True)
class _DirectWalkProofContext:
    """One admission-stack binding for a proved ordinary Walk leg."""

    world_session: str
    route_id: str
    action_index: int
    fixed_route_id: str
    connection_from: tuple[float, float, float]
    position: tuple[float, float, float]
    ground_profile: GroundMotionProfile
    capability_identity: GroundCapabilityIdentity
    proof: _StandableQueryProof

    def __post_init__(self) -> None:
        if (type(self.world_session) is not str or not self.world_session
                or type(self.route_id) is not str or not self.route_id
                or type(self.fixed_route_id) is not str
                or not self.fixed_route_id
                or type(self.action_index) is not int
                or self.action_index < 0):
            raise ContractViolation("direct Walk proof identity is invalid")
        if (type(self.ground_profile) is not GroundMotionProfile
                or type(self.capability_identity)
                    is not GroundCapabilityIdentity
                or self.capability_identity
                    != GroundCapabilityIdentity.from_profile(
                        self.ground_profile
                    )):
            raise ContractViolation("direct Walk proof capability is invalid")
        if (self.proof.args.connection_from != self.connection_from
                or self.proof.args.position != self.position):
            raise ContractViolation("direct Walk proof differs from its fixed leg")


@dataclass(frozen=True, slots=True)
class AdmissionResult:
    status: AdmissionStatus
    reason: AdmissionReason
    route: ActiveRoute | None = None
    missing_cells: tuple[BlockPos, ...] = ()

    def __post_init__(self) -> None:
        if type(self.status) is not AdmissionStatus \
                or type(self.reason) is not AdmissionReason:
            raise ContractViolation("route admission result must be typed")
        if (type(self.missing_cells) is not tuple
                or self.missing_cells != tuple(sorted(set(self.missing_cells)))):
            raise ContractViolation("route admission missing cells must be sorted and unique")



class CorridorStatus(StrEnum):
    READY = "ready"
    BLOCKED_BY_CHANGE = "blocked_by_change"


@dataclass(frozen=True, slots=True)
class CorridorUpdate:
    status: CorridorStatus
    route: ActiveRoute
    reason: str


class RouteAdmitter:
    """Validate a bounded prefix before a background candidate becomes active."""

    def __init__(self, *, maximum_corridor_blocks: float = 8.0,
                 risk_tiered_tracking: RiskTieredTrackingConfig = DEFAULT_RISK_TIERED_TRACKING,
                 rolling_ground: bool = False) -> None:
        if (type(maximum_corridor_blocks) not in (int,float)
                or not math.isfinite(float(maximum_corridor_blocks))
                or maximum_corridor_blocks<=0):
            raise ContractViolation("corridor length must be positive and finite")
        self.maximum_corridor_blocks=float(maximum_corridor_blocks)
        if type(risk_tiered_tracking) is not RiskTieredTrackingConfig:
            raise ContractViolation("risk-tiered tracking configuration must be typed")
        self.risk_tiered_tracking = risk_tiered_tracking
        if type(rolling_ground) is not bool:
            raise ContractViolation("rolling ground configuration must be bool")
        self.rolling_ground = rolling_ground
        self._motion_admitter = MotionCandidateAdmitter()

    @staticmethod
    def _direct_walk_recipe(
        context: _DirectWalkProofContext,
        recipe_id: str,
    ) -> WalkValidationRecipe:
        if type(context) is not _DirectWalkProofContext:
            raise ContractViolation("direct Walk recipe requires typed context")
        return WalkValidationRecipe(
            recipe_id,
            WalkValidationQueryKind.STANDABLE_CONNECTION,
            None,
            context.proof.args,
            context.ground_profile,
            context.capability_identity,
            context.proof.dependencies,
        )

    @staticmethod
    def _surface_for_local_body(
        request: SurfacePlanningRequest,
        frame: NavigationFrame, *, query_cache: WorldQueryCache | None = None,
    ) -> tuple[
        QueryStatus,
        SupportSurface | None,
        tuple[BlockPos, ...],
        tuple[BlockPos, ...],
    ]:
        start = request.start
        y = frame.body.position[1]
        result = query_support_surfaces(
            frame.world,
            start.column_x,
            start.column_z,
            y - 1.0,
            y + 1.0,
            allow_thin_snow=True, query_cache=query_cache,
        )
        if result.status is not QueryStatus.FEASIBLE:
            return (
                result.status,
                None,
                result.dependencies,
                result.missing_cells,
            )
        body = frame.body.body_box
        surface = next((
            item for item in result.surfaces
            if item.node_id == start
            and (abs(item.position[1] - body.min_y) <= .1 + 1.0e-9
                 or any(source.minimum_feet_y - 1.e-9 <= body.min_y
                        <= source.nominal_feet_y + 1.e-9
                        for source in item.thin_snow_foundations))
            and min(body.max_x, item.region.max_x)
                > max(body.min_x, item.region.min_x) + 1.0e-9
            and min(body.max_z, item.region.max_z)
                > max(body.min_z, item.region.min_z) + 1.0e-9
        ), None)
        return (
            QueryStatus.FEASIBLE if surface is not None
            else QueryStatus.BLOCKED,
            surface,
            result.dependencies,
            (),
        )

    @staticmethod
    def _goal_completion(world: WorldView, surface: SupportSurface, goal: GoalState,
                         profile: GroundMotionProfile | None, incoming,
                         queries: _GoalRegionQueries | None = None, *, required_point=None):
        if queries is None:
            queries = _GoalRegionQueries(world, profile)
        selected = standable_region_in_goal(
            world, surface, goal.region, connection_from=incoming,
            query_cache=queries.cache,
            ground_profile=profile,
        )
        if (selected.status is QueryStatus.NEEDS_INFORMATION
                or (required_point is not None and selected.completion_region is not None
                    and not selected.completion_region.contains(required_point))):
            region, face = goal.region, surface.region
            y = surface.position[1]
            foundations = thin_snow_foundations_along(
                world, (max(region.min_x, face.min_x), y, max(region.min_z, face.min_z)),
                (min(region.max_x, face.max_x), y, min(region.max_z, face.max_z)),
            )
            if foundations:
                projected = thin_snow_ground_view(world, foundations)
                selected = standable_region_in_goal(
                    projected, surface, goal.region, connection_from=incoming,
                    ground_profile=profile,
                )
                dependencies = set(selected.dependencies)
                dependencies.update(source.snow_cell for source in foundations
                                    if source.floor_cell in dependencies)
                completion = selected.completion_region
                if completion is not None:
                    exact = set(completion.dependencies)
                    exact.update(source.snow_cell for source in foundations
                                 if source.floor_cell in exact)
                    completion = replace(completion, dependencies=tuple(sorted(exact)))
                selected = replace(selected, completion_region=completion,
                                   dependencies=tuple(sorted(dependencies)))
        completion = selected.completion_region
        if (selected.status is QueryStatus.FEASIBLE
                and completion is not None
                and completion.contains(surface.position)
                and queries.connection(
                    surface, completion.reference_point, incoming,
                ).status is not QueryStatus.FEASIBLE):
            # Keep the already-proved surface endpoint only when the newly
            # selected terminal would require an unsafe diagonal tail.
            selected = replace(
                selected,
                completion_region=replace(
                    completion,
                    reference_point=surface.position,
                ),
            )
        return selected

    def _direct_walk_result(
        self,
        request: SurfacePlanningRequest,
        frame: NavigationFrame,
        *,
        endpoint_surface: SupportSurface,
        endpoint: tuple[float, float, float],
        dependencies: tuple[BlockPos, ...],
        ground_profile: GroundMotionProfile,
        capability_identity: GroundCapabilityIdentity,
        route_suffix: str,
        node_ids: tuple[SurfaceNodeId, ...],
        completion_region: GroundCompletionRegion,
        observed_start_minimum_support: float | None = None,
        walk_profile=None,
        sprint_profile=None,
        sprint_endpoint: SupportSurface | None = None,
        sprint_position: tuple[float, float, float] | None = None,
        sprint_dependencies: tuple[BlockPos, ...] = (),
    ) -> AdmissionResult:
        route_id = f"{request.request_id}-{route_suffix}"
        length = math.dist(frame.body.position, endpoint)
        if length <= 1.0e-9:
            return AdmissionResult(AdmissionStatus.REJECTED,
                                   AdmissionReason.CANDIDATE_HAS_NO_ACTIONS)
        # Each leg keeps the same replayable connection query and material
        # capability as its actual mode. The terminal region belongs to Walk.
        legs = [(endpoint_surface, endpoint, ground_profile, walk_profile, dependencies)]
        if sprint_profile is not None:
            assert sprint_endpoint is not None and sprint_position is not None
            legs.insert(0, (sprint_endpoint, sprint_position,
                            sprint_profile.motion, sprint_profile, sprint_dependencies))
        actions, recipes, owners, action_plans = [], [], [], []
        start = frame.body.position
        start_node = node_ids[0]
        for index, (surface, position, profile, mode_profile, leg_dependencies) in enumerate(legs):
            terminal = index == len(legs)-1
            fixed_id = route_id if len(legs) == 1 else f'{route_id}/ground/{index}'
            contract = (GroundRouteExecutionContract.for_completion(
                completion_region, leg_dependencies, profile.profile_id) if terminal
                else GroundRouteExecutionContract(leg_dependencies, profile.profile_id))
            fixed = FixedRoute(fixed_id, (RoutePoint(*start), RoutePoint(*position)),
                contract if terminal else None,
                sprint_entry_inertia=(index == 0
                    and (mode_profile is None or mode_profile.mode is MovementMode.WALK)
                    and observed_ground_mode(frame.body) is MovementMode.SPRINT))
            leg_length = math.dist(start, position)
            proof = _StandableQueryProof(StandableConnectionQueryArgs(
                surface, position, start, .6, 1.8,
                observed_start_minimum_support if index == 0 else None), leg_dependencies)
            context = _DirectWalkProofContext(request.world_session, route_id, index,
                fixed_id, start, position, profile,
                GroundCapabilityIdentity.from_profile(profile), proof)
            recipe = self._direct_walk_recipe(context,
                f'{route_id}/validation/recipe/{index+1:03}')
            owner = DependencyOwner(f'{route_id}/validation/owner/{index+1:03}',
                DependencyOwnerKind.WALK_LEG, index, fixed_id, recipe.recipe_id)
            recipes.append(recipe)
            owners.append(owner)
            action_plans.append(WalkActionValidationPlan(index, fixed_id,
                (WalkLegValidationBinding(owner.owner_id, recipe.recipe_id,
                    0, 1, 0., leg_length),)))
            transition = None
            if mode_profile is not None:
                from mc2p.motion_nav.known_map_planner import _walk_transition
                transition = _walk_transition(profile,
                    leg_length/profile.maximum_speed_blocks_per_second,
                    contract.dependencies, mode_profile=mode_profile)
            actions.append(WalkSegment(fixed,
                canonical_surface_node_path((start_node, surface.node_id)),
                contract.dependencies, transition))
            start, start_node = position, surface.node_id
        if completion_region.dependencies:
            region_recipe = WalkValidationRecipe(
                f'{route_id}/validation/recipe/{len(legs)+1:03}',
                WalkValidationQueryKind.STANDABLE_REGION, None, None, ground_profile,
                capability_identity, completion_region.dependencies,
                StandableRegionQueryArgs(endpoint_surface, request.goal_state.region,
                    frame.body.position, completion_region))
            recipes.append(region_recipe)
            owners.append(DependencyOwner(f'{route_id}/validation/owner/{len(legs)+1:03}',
                DependencyOwnerKind.COMPLETION_REGION, len(legs)-1,
                actions[-1].fixed_route.route_id, region_recipe.recipe_id))
        all_dependencies = tuple(sorted({position for recipe in recipes for position in recipe.dependencies}))
        plan = ActiveRouteValidationPlan(tuple(action_plans), tuple(recipes), tuple(owners),
            None, tuple(DependencyProvenance(position, tuple(sorted(
                owner.owner_id for owner, recipe in zip(owners, recipes)
                if position in recipe.dependencies))) for position in all_dependencies))
        action_route = self._risk_tiered_action_routes(ActionRoute(
            route_id, tuple(actions), request.goal_state, request.initial_resources))
        route = ActiveRoute(route_id, 1, request.request_id, request.goal_id,
            request.goal_revision, request.world_session,
            action_route.actions[0].fixed_route if len(actions) == 1 else None,
            length, 0., (), ExecutableCorridor(node_ids, all_dependencies, length, request.goal),
            action_route, request.goal_state, request.sequence, request.work_identity, plan,
            admission_observation_sequence_id=frame.body.sequence_id)
        return AdmissionResult(
            AdmissionStatus.ACCEPTED,
            AdmissionReason.CANDIDATE_ADMITTED,
            route,
        )

    def admit_ground_direct(
        self,
        request: SurfacePlanningRequest,
        frame: NavigationFrame,
        *,
        ground_profile: GroundMotionProfile,
        capability_identity: GroundCapabilityIdentity,
        ground_modes: GroundModeProfiles | None = None,
        maximum_corridor_blocks: float | None = None,
        observed_start_minimum_support: float | None = None,
        allow_sprint: bool = True,
        query_cache: WorldQueryCache | None = None,
    ) -> AdmissionResult:
        """Try one bounded same-height route, with a calibrated Walk brake tail."""
        maximum = self.maximum_corridor_blocks
        if maximum_corridor_blocks is not None:
            if (type(maximum_corridor_blocks) not in (int, float)
                    or not math.isfinite(maximum_corridor_blocks)
                    or maximum_corridor_blocks <= 0):
                raise ContractViolation("ground direct corridor maximum must be positive and finite")
            maximum = float(maximum_corridor_blocks)
        if (type(request) is not SurfacePlanningRequest
                or type(frame) is not NavigationFrame
                or type(ground_profile) is not GroundMotionProfile
                or type(capability_identity)
                    is not GroundCapabilityIdentity):
            raise ContractViolation(
                "ground direct admission requires typed request, frame, and profile"
            )
        if query_cache is not None:
            if type(query_cache) is not WorldQueryCache:
                raise ContractViolation("ground direct query cache must be typed")
            query_cache.validate_for(frame.world)
        if capability_identity != GroundCapabilityIdentity.from_profile(
                ground_profile):
            return AdmissionResult(
                AdmissionStatus.REJECTED,
                AdmissionReason.ROUTE_CAPABILITIES_CHANGED,
            )
        if request.world_session != frame.session.value:
            return AdmissionResult(
                AdmissionStatus.REJECTED,
                AdmissionReason.WORLD_SESSION_CHANGED,
            )
        goal = request.goal_state
        same_support = request.start == request.goal
        if (goal is None
                or (not same_support and (
                    not frame.body.is_on_ground
                    or frame.body.pose != "standing"
                    or observed_ground_mode(frame.body) not in (
                        (MovementMode.WALK, MovementMode.SPRINT) if ground_modes is not None
                        else (MovementMode.WALK,))))
                or MovementMode.WALK not in goal.allowed_modes
                or "standing" not in goal.allowed_poses):
            return AdmissionResult(
                AdmissionStatus.NOT_APPLICABLE,
                AdmissionReason.CANDIDATE_BASIS_MISMATCH,
            )
        start_status, start_surface, _, start_missing = (
            self._surface_for_local_body(request, frame, query_cache=query_cache)
        )
        if start_status is QueryStatus.NEEDS_INFORMATION:
            return AdmissionResult(
                AdmissionStatus.NEEDS_INFORMATION,
                AdmissionReason.GOAL_STANDING_POINT_NEEDS_INFORMATION,
                missing_cells=start_missing,
            )
        if start_status is not QueryStatus.FEASIBLE:
            return AdmissionResult(
                AdmissionStatus.NOT_APPLICABLE,
                AdmissionReason.CURRENT_BODY_CANNOT_CONNECT,
            )
        assert start_surface is not None
        target_surfaces = query_support_surfaces(
            frame.world,
            request.goal.column_x,
            request.goal.column_z,
            goal.region.min_y,
            goal.region.max_y,
            allow_thin_snow=True, query_cache=query_cache,
        )
        if target_surfaces.status is QueryStatus.NEEDS_INFORMATION:
            return AdmissionResult(
                AdmissionStatus.NEEDS_INFORMATION,
                AdmissionReason.GOAL_STANDING_POINT_NEEDS_INFORMATION,
                missing_cells=target_surfaces.missing_cells,
            )
        if target_surfaces.status is not QueryStatus.FEASIBLE:
            return AdmissionResult(
                AdmissionStatus.NOT_APPLICABLE,
                AdmissionReason.GOAL_STANDING_POINT_UNAVAILABLE,
            )
        target_surface = next((
            surface for surface in target_surfaces.surfaces
            if surface.node_id == request.goal
        ), None)
        if (target_surface is None
                or abs(target_surface.position[1]
                       - start_surface.position[1]) > 1.0e-9):
            return AdmissionResult(
                AdmissionStatus.NOT_APPLICABLE,
                AdmissionReason.CANDIDATE_BASIS_MISMATCH,
            )
        selected = self._goal_completion(frame.world, target_surface, goal, ground_profile,
                                         frame.body.position,
                                         _GoalRegionQueries(frame.world, ground_profile, query_cache=query_cache))
        if selected.status is QueryStatus.NEEDS_INFORMATION:
            return AdmissionResult(
                AdmissionStatus.NEEDS_INFORMATION,
                AdmissionReason.GOAL_STANDING_POINT_NEEDS_INFORMATION,
                missing_cells=selected.missing_cells,
            )
        if selected.status is not QueryStatus.FEASIBLE:
            reason = AdmissionReason.GOAL_STANDING_POINT_UNAVAILABLE
            if same_support:
                reason = (AdmissionReason.ROUTE_CAPABILITIES_CHANGED
                          if selected.status is QueryStatus.UNSUPPORTED
                          else AdmissionReason.CURRENT_BODY_CANNOT_CONNECT)
            return AdmissionResult(AdmissionStatus.NOT_APPLICABLE, reason)
        assert selected.position is not None
        if math.dist(frame.body.position, selected.position) \
                > maximum + 1.0e-9:
            return AdmissionResult(
                AdmissionStatus.NOT_APPLICABLE,
                AdmissionReason.CANDIDATE_BASIS_MISMATCH,
            )
        direct = query_standable_connection(
            frame.world,
            target_surface,
            selected.position,
            frame.body.position,
            observed_start_minimum_support=observed_start_minimum_support,
            ground_profile=ground_profile,
            allow_thin_snow=True, query_cache=query_cache,
        )
        if direct.status is QueryStatus.NEEDS_INFORMATION:
            return AdmissionResult(
                AdmissionStatus.NEEDS_INFORMATION,
                AdmissionReason.GOAL_STANDING_POINT_NEEDS_INFORMATION,
                missing_cells=direct.missing_cells,
            )
        if direct.status is not QueryStatus.FEASIBLE:
            return AdmissionResult(
                AdmissionStatus.NOT_APPLICABLE,
                (AdmissionReason.ROUTE_CAPABILITIES_CHANGED
                 if direct.status is QueryStatus.UNSUPPORTED
                 else AdmissionReason.CURRENT_BODY_CANNOT_CONNECT),
            )
        sprint_profile = sprint_endpoint = sprint_position = None
        sprint_dependencies = ()
        if ground_modes is not None and allow_sprint and item_use_allows_sprint(frame.body):
            from mc2p.motion_nav.flat_sprint import (
                SPRINT_CALIBRATED_INERTIAL_SPEED, SPRINT_ENTRY_SPEED_TOLERANCE,
                SPRINT_SUBBLOCK_DESCENT_INERTIAL_SPEED,
                sprint_braking_distance, sprint_is_profitable)
            from mc2p.motion_nav.ground_modes import NavigationUrgency
            from mc2p.motion_nav.physics_types import food_allows_sprint
            body = frame.body
            length = math.dist(body.position, selected.position)
            speed = math.hypot(body.velocity_blocks_per_second[0], body.velocity_blocks_per_second[2])
            sprint = replace(ground_modes.require(MovementMode.SPRINT),
                             minimum_food_points=request.urgency.minimum_food_points)
            braking_distance = sprint_braking_distance() * max(
                1., speed / SPRINT_CALIBRATED_INERTIAL_SPEED)
            if (request.urgency is not NavigationUrgency.UNHURRIED
                    and food_allows_sprint(body.food_points)
                    and body.food_points >= sprint.minimum_food_points
                    and speed <= SPRINT_SUBBLOCK_DESCENT_INERTIAL_SPEED + SPRINT_ENTRY_SPEED_TOLERANCE
                    and sprint_is_profitable(length, speed, walk_tail_blocks=braking_distance)
                    and length > braking_distance
                    and ground_profile_allows_walk_clearance(
                        sprint.motion, frame.world, body.position, selected.position)):
                fraction = (length-braking_distance)/length
                position = tuple(a+(b-a)*fraction for a,b in zip(body.position,selected.position))
                supports = query_support_surfaces(frame.world, math.floor(position[0]),
                    math.floor(position[2]), position[1], position[1],
                    allow_thin_snow=True, query_cache=query_cache)
                surface = next((s for s in supports.surfaces
                                if abs(s.position[1]-position[1]) <= 1.e-9), None)
                if supports.status is QueryStatus.FEASIBLE and surface is not None:
                    cache = WorldQueryCache(frame.world) if query_cache is None else query_cache
                    head = query_standable_connection(frame.world, surface, position, body.position,
                        observed_start_minimum_support=observed_start_minimum_support,
                        query_cache=cache, ground_profile=sprint.motion, allow_thin_snow=True)
                    tail = query_standable_connection(frame.world, target_surface, selected.position,
                        position, query_cache=cache, ground_profile=ground_profile, allow_thin_snow=True)
                    if head.status is QueryStatus.FEASIBLE and tail.status is QueryStatus.FEASIBLE:
                        sprint_profile, sprint_endpoint, sprint_position = sprint, surface, position
                        sprint_dependencies, direct = head.dependencies, tail
        return self._direct_walk_result(
            request,
            frame,
            endpoint_surface=target_surface,
            endpoint=selected.position,
            dependencies=direct.dependencies,
            ground_profile=ground_profile,
            capability_identity=capability_identity,
            route_suffix="direct",
            node_ids=canonical_surface_node_path((request.start, request.goal)),
            completion_region=selected.completion_region,
            observed_start_minimum_support=observed_start_minimum_support,
            walk_profile=(ground_modes.require(MovementMode.WALK) if ground_modes else None),
            sprint_profile=sprint_profile, sprint_endpoint=sprint_endpoint,
            sprint_position=sprint_position,
            sprint_dependencies=sprint_dependencies,
        )

    def admit_ground_polyline(
        self, request, frame, proved_legs, *, ground_profile,
        capability_identity, ground_modes=None, allow_sprint=True,
    ):
        """Admit consecutive exact connection proofs without graph docking."""
        if not proved_legs:
            return AdmissionResult(AdmissionStatus.NOT_APPLICABLE,
                                   AdmissionReason.CANDIDATE_HAS_NO_ACTIONS)
        if capability_identity != GroundCapabilityIdentity.from_profile(ground_profile):
            return AdmissionResult(AdmissionStatus.REJECTED,
                                   AdmissionReason.ROUTE_CAPABILITIES_CHANGED)
        starts = (frame.body.position, *(point for _, point, _ in proved_legs[:-1]))
        lengths = tuple(math.hypot(point[0] - start[0], point[2] - start[2])
                        for start, (_, point, _) in zip(starts, proved_legs))
        runs = []
        straight_tolerance_blocks = .05
        for index, (start, (_, point, _), length) in enumerate(zip(starts, proved_legs, lengths)):
            sprint_leg = length > 1.e-9 and abs(point[1] - start[1]) <= .6 + 1.e-9
            if sprint_leg and runs and runs[-1][1]:
                first = runs[-1][0]
                origin = starts[first]
                previous = starts[index - 1]
                forward = ((start[0] - previous[0]) * (point[0] - start[0])
                           + (start[2] - previous[2]) * (point[2] - start[2]))
                dx, dz = point[0] - origin[0], point[2] - origin[2]
                chord = math.hypot(dx, dz)
                # Check the whole candidate run so small bends cannot accumulate.
                if (forward > 0 and chord > 1.e-9
                        and all(abs((x - origin[0]) * dz - (z - origin[2]) * dx)
                                <= straight_tolerance_blocks * chord
                                for x, _, z in starts[first + 1:index + 1])):
                    continue
            runs.append((index, sprint_leg))
        surface, endpoint, _ = proved_legs[-1]
        incoming = starts[runs[-1][0]]
        selected = self._goal_completion(frame.world, surface, request.goal_state,
                                         ground_profile, incoming, required_point=endpoint)
        if selected.status is not QueryStatus.FEASIBLE:
            return AdmissionResult(
                AdmissionStatus.NEEDS_INFORMATION if selected.missing_cells
                else AdmissionStatus.NOT_APPLICABLE,
                AdmissionReason.GOAL_STANDING_POINT_NEEDS_INFORMATION if selected.missing_cells
                else AdmissionReason.GOAL_STANDING_POINT_UNAVAILABLE,
                missing_cells=selected.missing_cells)
        completion = selected.completion_region
        if completion is None or not completion.contains(endpoint):
            return AdmissionResult(AdmissionStatus.NOT_APPLICABLE,
                                   AdmissionReason.GOAL_STANDING_POINT_UNAVAILABLE)
        completion = replace(completion, reference_point=endpoint)
        walk = None if ground_modes is None else ground_modes.require(MovementMode.WALK)
        if any(not ground_profile_allows_walk_clearance(ground_profile, frame.world, start, point)
               for start, (_, point, _) in zip(starts, proved_legs)):
            return AdmissionResult(AdmissionStatus.REJECTED,
                                   AdmissionReason.ROUTE_CAPABILITIES_CHANGED)
        sprint = None
        if ground_modes is not None and allow_sprint and item_use_allows_sprint(frame.body):
            from mc2p.motion_nav.flat_sprint import (
                SPRINT_CALIBRATED_INERTIAL_SPEED, SPRINT_ENTRY_SPEED_TOLERANCE,
                SPRINT_SUBBLOCK_DESCENT_INERTIAL_SPEED,
                sprint_braking_distance, sprint_is_profitable)
            from mc2p.motion_nav.ground_modes import NavigationUrgency
            from mc2p.motion_nav.physics_types import food_allows_sprint
            food = frame.body.food_points
            minimum_food = request.urgency.minimum_food_points
            if (request.urgency is not NavigationUrgency.UNHURRIED
                    and food_allows_sprint(food) and food >= minimum_food):
                sprint = replace(ground_modes.require(MovementMode.SPRINT),
                                 minimum_food_points=minimum_food)
                base_tail = sprint_braking_distance()

        pieces = []
        run_ends = [first for first, _ in runs[1:]] + [len(proved_legs)]
        for (first, sprint_run), end in zip(runs, run_ends):
            walk_pieces = [(target, point, ground_profile, walk, deps)
                           for target, point, deps in proved_legs[first:end]]
            length = math.fsum(lengths[first:end])
            speed = (math.hypot(frame.body.velocity_blocks_per_second[0],
                               frame.body.velocity_blocks_per_second[2]) if first == 0 else 0.)
            tail = (0. if sprint is None else
                    base_tail * max(1., speed / SPRINT_CALIBRATED_INERTIAL_SPEED))
            if (sprint is None or not sprint_run
                    or speed > SPRINT_SUBBLOCK_DESCENT_INERTIAL_SPEED + SPRINT_ENTRY_SPEED_TOLERANCE
                    or length <= tail or not sprint_is_profitable(length, speed, walk_tail_blocks=tail)
                    or not all(ground_profile_allows_walk_clearance(sprint.motion, frame.world, start, point)
                               for start, (_, point, _) in zip(starts[first:end], proved_legs[first:end]))):
                pieces.extend(walk_pieces)
                continue

            # Place the mode boundary on the original proof geometry.
            distance = length - tail
            split_index = first
            while distance > lengths[split_index] + 1.e-9:
                distance -= lengths[split_index]
                split_index += 1
            target, point, _ = proved_legs[split_index]
            start = starts[split_index]
            split_pieces = ()
            walk_start = split_index + 1
            if abs(distance - lengths[split_index]) <= 1.e-9:
                sprint_end = split_index + 1
            elif abs(point[1] - start[1]) > 1.e-9:
                # A height-changing leg proves its endpoints. Reserve that
                # entire leg for Walk so the mode boundary stays on a tread.
                sprint_end = walk_start = split_index
                actual_tail = math.fsum(lengths[walk_start:end])
                if sprint_end <= first or not sprint_is_profitable(
                        length, speed, walk_tail_blocks=actual_tail):
                    pieces.extend(walk_pieces)
                    continue
            else:
                fraction = distance / lengths[split_index]
                split = tuple(a + (b - a) * fraction for a, b in zip(start, point))
                queries = WorldQueryCache(frame.world)
                found = query_support_surfaces(frame.world, math.floor(split[0]),
                    math.floor(split[2]), split[1], split[1], query_cache=queries,
                    allow_thin_snow=True)
                split_surface = next((surface for surface in found.surfaces
                    if abs(surface.position[1] - split[1]) <= 1.e-9), None)
                if found.status is not QueryStatus.FEASIBLE or split_surface is None:
                    pieces.extend(walk_pieces)
                    continue
                head = query_standable_connection(frame.world, split_surface, split, start,
                    query_cache=queries, ground_profile=sprint.motion, allow_thin_snow=True)
                rest = query_standable_connection(frame.world, target, point, split,
                    query_cache=queries, ground_profile=ground_profile, allow_thin_snow=True)
                if head.status is not QueryStatus.FEASIBLE or rest.status is not QueryStatus.FEASIBLE:
                    pieces.extend(walk_pieces)
                    continue
                sprint_end = split_index
                split_pieces = (
                    (split_surface, split, sprint.motion, sprint, head.dependencies),
                    (target, point, ground_profile, walk, rest.dependencies),
                )
            pieces.extend((target, point, sprint.motion, sprint, deps)
                          for target, point, deps in proved_legs[first:sprint_end])
            pieces.extend(split_pieces)
            pieces.extend(walk_pieces[walk_start - first:])
        groups = []
        for piece in pieces:
            mode = None if piece[3] is None else piece[3].mode
            if groups and (None if groups[-1][-1][3] is None else groups[-1][-1][3].mode) == mode:
                groups[-1].append(piece)
            else:
                groups.append([piece])
        route_id = f'{request.request_id}-polyline'
        actions, plans, recipes, owners = [], [], [], []
        start = frame.body.position
        start_node = request.start
        node_ids = [start_node]
        total_length = 0.
        from mc2p.motion_nav.known_map_planner import _walk_transition
        for action_index, group in enumerate(groups):
            fixed_id = f'{route_id}/ground/{action_index}'
            points, nodes, bindings, transitions = [RoutePoint(*start)], [start_node], [], []
            dependencies = tuple(sorted({p for piece in group for p in piece[4]}))
            terminal = action_index == len(groups)-1
            profile = group[0][2]
            contract = (GroundRouteExecutionContract.for_completion(completion, dependencies, profile.profile_id)
                if terminal else GroundRouteExecutionContract(dependencies, profile.profile_id))
            progress = 0.
            for leg_index, (target, point, motion, mode, deps) in enumerate(group):
                length = math.dist(start, point)
                minimum_start_support = (observed_subblock_start_support(frame.body, point)
                                         if action_index == leg_index == 0 else None)
                proof = _StandableQueryProof(StandableConnectionQueryArgs(
                    target, point, start, .6, 1.8, minimum_start_support), deps)
                context = _DirectWalkProofContext(request.world_session, route_id, action_index,
                    fixed_id, start, point, motion, GroundCapabilityIdentity.from_profile(motion), proof)
                recipe = self._direct_walk_recipe(context, f'{route_id}/validation/recipe/{len(recipes)+1:03}')
                owner = DependencyOwner(f'{route_id}/validation/owner/{len(owners)+1:03}',
                    DependencyOwnerKind.WALK_LEG, action_index, fixed_id, recipe.recipe_id)
                recipes.append(recipe)
                owners.append(owner)
                bindings.append(WalkLegValidationBinding(owner.owner_id, recipe.recipe_id,
                    leg_index, leg_index+1, progress, progress+length))
                if mode is not None:
                    transitions.append(_walk_transition(motion, length/motion.maximum_speed_blocks_per_second,
                                                        deps, mode_profile=mode))
                points.append(RoutePoint(*point))
                nodes.append(target.node_id)
                node_ids.append(target.node_id)
                progress += length
                start, start_node = point, target.node_id
            fixed = FixedRoute(fixed_id, tuple(points), contract if terminal else None,
                sprint_entry_inertia=(action_index == 0
                    and (group[0][3] is None or group[0][3].mode is MovementMode.WALK)
                    and observed_ground_mode(frame.body) is MovementMode.SPRINT))
            transition = (None if not transitions else transitions[0] if len(transitions) == 1
                else compose_movement_transitions(f'{fixed_id}/transition', tuple(transitions)))
            actions.append(WalkSegment(fixed, canonical_surface_node_path(tuple(nodes)),
                                       contract.dependencies, transition))
            plans.append(WalkActionValidationPlan(action_index, fixed_id, tuple(bindings)))
            total_length += progress
        if completion.dependencies:
            recipe = WalkValidationRecipe(f'{route_id}/validation/recipe/{len(recipes)+1:03}',
                WalkValidationQueryKind.STANDABLE_REGION, None, None, ground_profile,
                capability_identity, completion.dependencies,
                StandableRegionQueryArgs(surface, request.goal_state.region, incoming, completion))
            recipes.append(recipe)
            owners.append(DependencyOwner(f'{route_id}/validation/owner/{len(owners)+1:03}',
                DependencyOwnerKind.COMPLETION_REGION, len(actions)-1,
                actions[-1].fixed_route.route_id, recipe.recipe_id))
        dependencies = tuple(sorted({p for recipe in recipes for p in recipe.dependencies}))
        plan = ActiveRouteValidationPlan(tuple(plans), tuple(recipes), tuple(owners), None,
            tuple(DependencyProvenance(p, tuple(sorted(owner.owner_id
                for owner, recipe in zip(owners, recipes) if p in recipe.dependencies))) for p in dependencies))
        action_route = self._risk_tiered_action_routes(ActionRoute(route_id, tuple(actions),
            request.goal_state, request.initial_resources))
        route = ActiveRoute(route_id, 1, request.request_id, request.goal_id,
            request.goal_revision, request.world_session,
            action_route.actions[0].fixed_route if len(actions) == 1 else None,
            total_length, 0., (), ExecutableCorridor(canonical_surface_node_path(tuple(node_ids)),
                dependencies, total_length, request.goal), action_route, request.goal_state,
            request.sequence, request.work_identity, plan,
            admission_observation_sequence_id=frame.body.sequence_id)
        return AdmissionResult(AdmissionStatus.ACCEPTED, AdmissionReason.CANDIDATE_ADMITTED, route)

    @staticmethod
    def bind_verified_motion(
            route: ActiveRoute, proof: VerifiedMotionResult, *,
            action_index: int, candidate_revision: int,
            damage_budget: TaskDamageBudget = TaskDamageBudget(),
            accepted_resource_incomplete_reasons: tuple[str, ...] = (),
    ) -> VerifiedMotionCandidate:
        if type(route) is not ActiveRoute or type(proof) is not VerifiedMotionResult:
            raise ContractViolation("verified motion binding requires route and proof")
        if type(action_index) is not int or not 0 <= action_index < len(
                route.action_route.actions):
            raise ContractViolation("verified motion action index is outside the route")
        action = route.action_route.actions[action_index]
        expected_kind = action_spec(action).solve_kind
        if expected_kind is None or proof.kind != expected_kind:
            raise ContractViolation(
                "verified motion kind does not match its route action"
            )
        return VerifiedMotionCandidate(
            proof,
            MotionCandidateContext(
                route.source_request_id, route.planning_generation,
                route.goal_id, route.goal_revision,
                route.route_id, route.route_revision, action_index,
                candidate_revision, damage_budget,
                accepted_resource_incomplete_reasons,
            ),
        )

    def admit_verified_motion(
            self, candidate: VerifiedMotionCandidate, route: ActiveRoute,
            anchor: StateAnchor, *, candidate_revision: int,
            intended_start_tick: int,
            changed_cells: tuple[BlockPos, ...],
            damage_budget: TaskDamageBudget = TaskDamageBudget(),
            world: PhysicsWorldView | None = None,
            input_ledger: InputApplicationLedger | None = None,
    ) -> MotionCandidateAdmission:
        return self._admit_verified_motion(
            candidate, route, anchor,
            candidate_revision=candidate_revision,
            intended_start_tick=intended_start_tick,
            changed_cells=changed_cells,
            damage_budget=damage_budget,
            world=world,
            input_ledger=input_ledger,
        )


    def _admit_verified_motion(
            self, candidate: VerifiedMotionCandidate, route: ActiveRoute,
            anchor: StateAnchor, *,
            candidate_revision: int,
            intended_start_tick: int,
            changed_cells: tuple[BlockPos, ...],
            damage_budget: TaskDamageBudget,
            world: PhysicsWorldView | None,
            input_ledger: InputApplicationLedger | None,
    ) -> MotionCandidateAdmission:
        if type(route) is not ActiveRoute:
            raise ContractViolation("verified motion admission requires an active route")
        versions = (
            candidate.proof.world_dependency_versions
            if type(candidate) is VerifiedMotionCandidate else ()
        )
        if versions:
            owner = (
                None if type(world) is not PhysicsWorldView
                or world.session != anchor.session
                else world._world._owner
            )
            if owner is None:
                return MotionCandidateAdmission(
                    MotionCandidateStatus.REJECTED,
                    "world_dependency_history_unavailable",
                    can_recompute=True,
                )
            dependency_check = owner.dependency_changes(versions)
            if dependency_check.status is not DependencyStatus.UNCHANGED:
                return MotionCandidateAdmission(
                    MotionCandidateStatus.REJECTED,
                    ("world_dependency_changed"
                     if dependency_check.status is DependencyStatus.CHANGED
                     else "world_dependency_history_incomplete"),
                    can_recompute=True,
                )
        values = dict(
            planning_request_id=route.source_request_id,
            planning_generation=route.planning_generation,
            goal_id=route.goal_id, goal_revision=route.goal_revision,
            route_id=route.route_id, route_revision=route.route_revision,
            action_index=candidate.context.action_index,
            candidate_revision=candidate_revision,
            damage_budget=damage_budget,
            intended_start_tick=intended_start_tick,
            changed_cells=changed_cells,
            input_ledger=input_ledger,
        )
        admission = self._motion_admitter.admit(candidate, anchor, **values)
        # A changed anchor is a domain result. The coordinator may submit a
        # bounded worker revalidation; admission never rolls out physics here.
        return admission


    @staticmethod
    def _replay_resources(candidate, initial: ResourceState, minimum: ResourceState,
                          frame: NavigationFrame) -> ResourceState | AdmissionReason:
        names = set(initial.as_dict()) | set(minimum.as_dict())
        for edge in candidate.segments:
            names.update(name for name, _ in edge.resource_change.deltas)
            if edge.transition is not None:
                names.update(name for name, _ in edge.transition.minimum_entry_resources.values)
        observed = []
        for name in sorted(names):
            if name == MOVEMENT_DAMAGE_BUDGET_RESOURCE:
                if name not in initial.as_dict():
                    return AdmissionReason.ROUTE_RESOURCES_UNAVAILABLE
                value = initial.as_dict()[name]
            elif name == "food_points":
                value = float(frame.body.food_points)
            else:
                return AdmissionReason.ROUTE_RESOURCE_UNOBSERVABLE
            observed.append((name, value))
        resources = capacity = ResourceState(tuple(observed))
        if not resources.at_least(minimum):
            return AdmissionReason.ROUTE_RESOURCES_BELOW_MINIMUM
        for edge in candidate.segments:
            if edge.transition is not None and not resources.at_least(edge.transition.minimum_entry_resources):
                return AdmissionReason.ROUTE_ENTRY_RESOURCES_UNAVAILABLE
            updated = resources.apply(edge.resource_change, minimum, capacity)
            if updated is None:
                return AdmissionReason.ROUTE_RESOURCES_UNAVAILABLE
            resources = updated
        return resources

    def admit_mixed_route_advice(self, proof, request, frame, *, ground_modes,
                                 remaining_damage_budget, state_anchor):
        """Bind an ordered, same-frame route proof to the ordinary candidate admission."""
        from mc2p.motion_nav.flat_sprint import annotate_sprint_candidate

        if proof.world is not frame.world:
            return AdmissionResult(AdmissionStatus.REJECTED, AdmissionReason.WORLD_DELTA_MISSING)
        dependencies = {cell for node in proof.path for cell in node.dependencies}
        walk_geometry = {}
        for first, last, edge in zip(proof.path, proof.path[1:], proof.segments):
            dependencies.update(edge.dependencies)
            if type(edge) is SurfaceWalkEdge and not edge.requires_ground_traversal_proof:
                walk_geometry[first.surface, last.surface, edge.body_height_blocks] = edge.dependencies
        if any(not ground_profile_allows_walk_clearance(
                   proof.ground_profile, frame.world, first.position, last.position,
                   body_height_blocks=height)
               for first, last, height in walk_geometry):
            return AdmissionResult(AdmissionStatus.REJECTED, AdmissionReason.ROUTE_CAPABILITIES_CHANGED)
        candidate = SurfaceRouteCandidate(
            request.sequence, request.request_id, request.goal_id, request.goal_revision,
            request.world_session, frame.world.geometry_revision, request.start, request.goal,
            SurfacePlanningStatus.COMPLETE, proof.path, proof.segments,
            sum(edge.cost_seconds for edge in proof.segments), tuple(sorted(dependencies)), 0,
            goal_state=request.goal_state, initial_resources=request.initial_resources,
            minimum_resources=request.minimum_resources,
            total_cost_ticks=sum(seconds_to_planning_ticks(edge.cost_seconds) for edge in proof.segments),
            ground_traversal_plans=proof.traversal_plans, work_identity=request.work_identity,
            ground_profile=proof.ground_profile)
        candidate = annotate_sprint_candidate(candidate, request, frame, ground_modes,
            physics_state=None if state_anchor is None else state_anchor.physics_state,
            checked_geometry=walk_geometry)
        return self.admit_current_request(candidate, request, request, frame,
            remaining_damage_budget=remaining_damage_budget, changed_cells=(),
            ground_connections=walk_geometry)

    def admit_current_request(
        self, candidate: SurfaceRouteCandidate,
        calculation_request: SurfacePlanningRequest,
        current_request: SurfacePlanningRequest,
        frame: NavigationFrame, *, remaining_damage_budget: TaskDamageBudget,
        changed_cells: tuple[BlockPos, ...],
        edge_probe: LandingEdgeProbe | None = None,
        connection_fallback_allowed: bool = False,
        ground_connections=None,
    ) -> AdmissionResult:
        """Recheck the whole original positive route, then bind its proven exit.

        Identity/time eligibility belongs to the caller's AsyncWorkLifecycle.
        This boundary never cuts a path or rebuilds a tail for the new goal.
        """
        request_type = SurfacePlanningRequest
        if (type(candidate) is not SurfaceRouteCandidate
                or type(calculation_request) is not request_type
                or type(current_request) is not request_type
                or type(frame) is not NavigationFrame
                or type(remaining_damage_budget) is not TaskDamageBudget
                or type(changed_cells) is not tuple):
            raise ContractViolation("current route binding requires typed producer and current facts")
        complete = SurfacePlanningStatus.COMPLETE
        if candidate.status is not complete or not candidate.path:
            return AdmissionResult(AdmissionStatus.REJECTED, AdmissionReason.CANDIDATE_NOT_COMPLETE)
        if (candidate.request_id != calculation_request.request_id
                or candidate.request_sequence != calculation_request.sequence
                or candidate.goal_id != calculation_request.goal_id
                or candidate.goal_revision != calculation_request.goal_revision
                or candidate.world_session != calculation_request.world_session
                or candidate.planning_start != calculation_request.start
                or candidate.planning_goal != calculation_request.goal
                or candidate.goal_state != calculation_request.goal_state
                or candidate.work_identity != calculation_request.work_identity
                or candidate.initial_resources != calculation_request.initial_resources
                or candidate.minimum_resources != calculation_request.minimum_resources):
            return AdmissionResult(AdmissionStatus.REJECTED, AdmissionReason.CANDIDATE_BASIS_MISMATCH)
        if current_request.world_session != frame.session.value:
            return AdmissionResult(AdmissionStatus.REJECTED, AdmissionReason.WORLD_SESSION_CHANGED)
        original_policy = calculation_request.damage_budget.risk_policy_id
        if (original_policy != remaining_damage_budget.risk_policy_id
                or (current_request.damage_budget.risk_policy_id != original_policy)):
            return AdmissionResult(AdmissionStatus.REJECTED, AdmissionReason.ROUTE_RISK_POLICY_CHANGED)
        minimum = current_request.minimum_resources
        if current_request.goal_state is not None:
            if current_request.goal_state.risk_policy_id != remaining_damage_budget.risk_policy_id:
                return AdmissionResult(AdmissionStatus.REJECTED, AdmissionReason.ROUTE_RISK_POLICY_CHANGED)
            values = minimum.as_dict()
            for name, value in current_request.goal_state.minimum_resources.values:
                values[name] = max(values.get(name, 0.), value)
            minimum = ResourceState(tuple(sorted(values.items())))
        initial_values = calculation_request.initial_resources.as_dict()
        initial_values.update(current_request.initial_resources.as_dict())
        if (MOVEMENT_DAMAGE_BUDGET_RESOURCE in initial_values
                or remaining_damage_budget.maximum_expected_damage_points > 0):
            initial_values[MOVEMENT_DAMAGE_BUDGET_RESOURCE] = remaining_damage_budget.maximum_expected_damage_points
        initial = ResourceState(tuple(sorted(initial_values.items())))
        predicted_damage = sum(getattr(edge, "predicted_damage_points", 0.) for edge in candidate.segments)
        # Health/absorption evidence remains the motion proof's responsibility;
        # route admission rechecks the task's remaining damage capacity here.
        if predicted_damage > remaining_damage_budget.maximum_expected_damage_points:
            return AdmissionResult(AdmissionStatus.REJECTED, AdmissionReason.ROUTE_RESOURCES_UNAVAILABLE)
        checked = replace(candidate, initial_resources=initial, minimum_resources=minimum)
        if ground_connections is not None:
            extra_admission = {'ground_connections': ground_connections}
        else:
            extra_admission = {}
        admitted = self.admit_surface(checked, frame,
            expected_request_id=calculation_request.request_id,
            goal_id=calculation_request.goal_id, goal_revision=calculation_request.goal_revision,
            changed_cells=changed_cells, edge_probe=edge_probe,
            connection_fallback_allowed=connection_fallback_allowed, **extra_admission)
        if admitted.status is not AdmissionStatus.ACCEPTED:
            return admitted
        route = admitted.route
        assert route is not None
        resources = route.action_route.final_resources
        if current_request.request_id != calculation_request.request_id:
            if not self._body_meets_route_entry(route, frame):
                return AdmissionResult(AdmissionStatus.REJECTED, AdmissionReason.CURRENT_BODY_CANNOT_CONNECT)
            if not self._terminal_meets_current_goal(route, candidate, current_request, resources,
                    remaining_damage_budget):
                return AdmissionResult(AdmissionStatus.REJECTED, AdmissionReason.CURRENT_GOAL_NOT_SATISFIED)
        route = replace(route, source_request_id=current_request.request_id,
            goal_id=current_request.goal_id, goal_revision=current_request.goal_revision,
            planning_generation=current_request.sequence, goal_state=current_request.goal_state,
            action_route=replace(route.action_route, goal_state=current_request.goal_state,
                                 final_resources=resources))
        return AdmissionResult(AdmissionStatus.ACCEPTED, AdmissionReason.CANDIDATE_ADMITTED, route)

    @staticmethod
    def _body_meets_route_entry(route: ActiveRoute, frame: NavigationFrame) -> bool:
        declaration = BODY_STATE_DECLARATIONS[classify_body_state(frame.body)]
        if not declaration.can_start_route(frame.body):
            return False
        return _body_meets_action_entry(route, frame)

    @staticmethod
    def _terminal_meets_current_goal(route, candidate, request, resources, damage_budget) -> bool:
        goal = request.goal_state
        if goal is None:
            return candidate.planning_goal == request.goal
        last = route.action_route.actions[-1]
        position = ACTION_REGISTRY.for_type(type(last)).segment_end_position(last)
        transition = last.transition
        if transition is None or goal.required_yaw_radians is not None:
            # The current route contract has no yaw exit range. A path's
            # direction alone is not evidence of the player's final yaw.
            return False
        return all(goal.accepts(position=position, support=GoalSupport.SOLID,
            mode=exit_state.mode, pose=exit_state.pose,
            speed_blocks_per_second=exit_state.maximum_speed_blocks_per_second,
            resources=resources, applied_risk_policy_id=damage_budget.risk_policy_id)
            for exit_state in transition.exits)

    @staticmethod
    def _surface_route_id(candidate: SurfaceRouteCandidate, refinement_revision: int = 1) -> str:
        def node_value(node_id):
            return [node_id.column_x, node_id.column_z,
                    node_id.vertical_band, node_id.surface_index]
        identity = {
            "world": candidate.world_session,
            "goal": candidate.goal_id,
            "goal_revision": candidate.goal_revision,
            "path": [node_value(node.node_id) for node in candidate.path],
            "actions": [{
                "kind": ACTION_REGISTRY.for_edge(type(edge)).kind_name,
                "start": node_value(edge.start),
                "end": node_value(edge.end),
                "profile": ACTION_REGISTRY.for_edge(type(edge)).edge_route_profile_id(edge),
            } for edge in candidate.segments],
        }
        if refinement_revision > 1:
            identity["refinement_revision"] = refinement_revision
            identity["positions"] = [node.position for node in candidate.path]
        return hashlib.sha256(json.dumps(
            identity, sort_keys=True, separators=(",", ":"),
        ).encode()).hexdigest()[:24]

    def _risk_tiered_action_routes(self, route: ActionRoute) -> ActionRoute:
        """Carry distance through all ordinary ground segments to the next strict entry."""
        if not self.risk_tiered_tracking.enabled:
            return route
        actions = list(route.actions)
        for index, distance in ordinary_ground_strict_entry_distances(actions).items():
            action = actions[index]
            actions[index] = replace(action, fixed_route=replace(action.fixed_route,
                risk_tiered_tracking=self.risk_tiered_tracking,
                strict_entry_distance_blocks=distance))
        return replace(route, actions=tuple(actions))

    def _relaxed_connection_dependencies(self, action_route: ActionRoute,
            candidate: SurfaceRouteCandidate, frame: NavigationFrame) -> tuple[BlockPos, ...] | None:
        """Prove a reference-route input, without inventing a straight connector."""
        action = action_route.actions[0]
        pre = relaxed_entry_profiles(action, candidate, frame)
        if pre is None:
            return None
        controller = FixedRouteController(pre[0], mode_profile=pre[1])
        controller.start(action.fixed_route, frame)
        return accept_relaxed_entry(controller.relaxed_entry_probes(
            frame, project_progress=self.risk_tiered_tracking.lookahead))

    @classmethod
    def _surface_action_route(
        cls,
        candidate: SurfaceRouteCandidate,
        frame: NavigationFrame,
        connection_length: float,
        connection_dependencies: tuple[BlockPos, ...],
        route_id: str,
        terminal_target=None,
        entry_index: int = 0,
        forward_entry: _ForwardGroundEntry | None = None,
        terminal_proofs: list[_StandableQueryProof] | None = None,
        terminal_execution_dependencies: list[
            _ExactTerminalExecutionDependencies
        ] | None = None,
        queries: _GoalRegionQueries | None = None,
    ) -> ActionRoute | None:
        if queries is None:
            queries = _GoalRegionQueries(frame.world, candidate.ground_profile)

        def entry_window(previous, next_node, transition) -> SegmentEntryWindow:
            if type(transition) is not MovementTransition:
                raise ContractViolation(
                    "formal height transition requires an entry transition"
                )
            dx = next_node.position[0] - previous.position[0]
            dz = next_node.position[2] - previous.position[2]
            length = math.hypot(dx, dz)
            if length <= 1.0e-9:
                raise ContractViolation(
                    "height transition entry requires a horizontal direction"
                )
            entry = transition.entry
            return SegmentEntryWindow(
                reference_point=previous.position,
                horizontal_approach_direction=(dx / length, dz / length),
                minimum_longitudinal_offset_blocks=-STEP_ENTRY_BACKWARD_OFFSET_BLOCKS,
                maximum_longitudinal_offset_blocks=0.05,
                maximum_lateral_offset_blocks=0.25,
                minimum_feet_y=previous.position[1] - 0.10,
                maximum_feet_y=previous.position[1] + 0.10,
                minimum_speed_blocks_per_second=(
                    entry.minimum_speed_blocks_per_second
                ),
                maximum_speed_blocks_per_second=(
                    entry.maximum_speed_blocks_per_second
                ),
                maximum_velocity_direction_error_radians=math.radians(30.0),
                allowed_poses=frozenset({entry.pose}),
                allowed_modes=frozenset({entry.mode}),
                required_yaw_radians=None,
                maximum_yaw_error_radians=None,
                profile_id=(
                    transition.trajectory_profile_id
                    or transition.transition_id
                ),
            )

        actions = []
        pending_spec = ACTION_REGISTRY.for_type(WalkSegment)
        pending_nodes = [candidate.path[entry_index]]
        pending_points = []
        pending_dependencies = set(connection_dependencies)
        pending_transitions = []
        connection_transition = (None if forward_entry is None
                                 else forward_entry.connection_transition)
        if connection_transition is not None:
            pending_transitions.append(connection_transition)
        if connection_length > 1.0e-9:
            pending_points.append(RoutePoint(
                frame.body.position[0], candidate.path[entry_index].position[1],
                frame.body.position[2],
            ))
        pending_points.append(RoutePoint(*candidate.path[entry_index].position))

        def pending_traversal():
            node_path = canonical_surface_node_path(tuple(node.node_id for node in pending_nodes))
            return next((plan for plan in candidate.ground_traversal_plans
                         if canonical_surface_node_path(plan.surface_node_path) == node_path), None)

        def flush_walk() -> None:
            nonlocal pending_nodes, pending_points, pending_dependencies, pending_transitions
            if len(pending_points) >= 2:
                fixed_route = FixedRoute(
                    f"{route_id}-walk-{len(actions)}", tuple(pending_points)
                )
                traversal_plan = pending_traversal()
                if traversal_plan is not None:
                    # Execute the concrete entry route that the calculator
                    # proved.  Rebuilding it from graph-node centres would
                    # discard an overhanging or offset current position.
                    fixed_route = traversal_plan.route
                actions.append(pending_spec.edge_to_segment(None, EdgeToSegmentContext(
                    fixed_route=fixed_route,
                    node_ids=(tuple(node.node_id for node in pending_nodes) if traversal_plan is None
                              else canonical_surface_node_path(traversal_plan.surface_node_path)),
                    dependencies=tuple(sorted(pending_dependencies)),
                    transition=((pending_transitions[0] if len(pending_transitions) == 1
                      else compose_movement_transitions(
                          f"{route_id}/walk/{len(actions)}", tuple(pending_transitions),
                      )) if pending_transitions
                     and len(pending_transitions) == (
                         len(pending_nodes) - 1
                         + (1 if connection_transition is not None
                            and not actions else 0))
                     else None),
                    traversal_plan=traversal_plan,
                )))
            pending_nodes = []
            pending_points = []
            pending_dependencies = set()
            pending_transitions = []

        for index, (edge, next_node) in enumerate(zip(
                candidate.segments, candidate.path[1:])):
            if index < entry_index:
                continue
            spec = ACTION_REGISTRY.for_edge(type(edge))
            if spec.merges_consecutive_edges:
                if (pending_transitions
                        and (spec.edge_type is not pending_spec.edge_type
                             or edge.transition.mode is not pending_transitions[-1].mode)):
                    flush_walk()
                if not pending_nodes:
                    previous = candidate.path[index]
                    pending_nodes = [previous]
                    pending_points = [RoutePoint(*previous.position)]
                pending_spec = spec
                pending_nodes.append(next_node)
                pending_points.append(RoutePoint(*next_node.position))
                pending_dependencies.update(edge.dependencies)
                pending_dependencies.update(next_node.dependencies)
                pending_transitions.append(edge.transition)
            else:
                flush_walk()
                previous = candidate.path[index]
                actions.append(spec.edge_to_segment(edge, EdgeToSegmentContext(
                    previous=previous, next_node=next_node, entry_window=entry_window,
                )))
                pending_spec = ACTION_REGISTRY.for_type(WalkSegment)
                pending_nodes = [next_node]
                pending_points = [RoutePoint(*next_node.position)]
                pending_dependencies = set(next_node.dependencies)
        exact_terminal_execution = None
        terminal_matches_last = False
        if terminal_target is not None:
            terminal = RoutePoint(*terminal_target.position)
            tail_proof = pending_traversal()
            last = pending_points[-1] if tail_proof is None else tail_proof.route.points[-1]
            preterminal_dependencies = tuple(sorted(pending_dependencies))
            if last != terminal:
                if tail_proof is not None:
                    # Preserve the proved trajectory; its final same-height
                    # connection is a separate ordinary closed-loop walk.
                    tail_start = last
                    tail_start_position = (
                        tail_start.x, tail_start.y, tail_start.z,
                    )
                    direct = queries.connection(
                        candidate.path[-1].surface,
                        terminal_target.position,
                        tail_start_position,
                    )
                    tail_id = (tail_proof.continuation.following_route_id
                               if tail_proof.continuation is not None else f"{route_id}-goal-tail")
                    flush_walk()
                    if direct.status is QueryStatus.FEASIBLE:
                        tail_action_index = len(actions)
                        actions.append(WalkSegment(
                            FixedRoute(tail_id, (tail_start, terminal)),
                            (candidate.path[-1].node_id,),
                            tuple(sorted(set(direct.dependencies))),
                        ))
                        exact_terminal_execution = (
                            _ExactTerminalExecutionDependencies(
                                tail_action_index,
                                (),
                                tuple(sorted(set(direct.dependencies))),
                            )
                        )
                        if terminal_proofs is not None:
                            terminal_proofs.append(_StandableQueryProof(
                                StandableConnectionQueryArgs(
                                    candidate.path[-1].surface,
                                    terminal_target.position,
                                    tail_start_position,
                                    .6,
                                    1.8,
                                ),
                                direct.dependencies,
                            ))
                    else:
                        pending_dependencies.update(
                            terminal_target.dependencies
                        )
                        actions.append(WalkSegment(
                            FixedRoute(tail_id, (last, terminal)),
                            (candidate.path[-1].node_id,),
                            terminal_target.dependencies,
                        ))
                else:
                    direct = None
                    direct_from = None
                    append_terminal = False
                    if len(pending_points) >= 2:
                        before = pending_points[-2]
                        direct_from = (before.x, before.y, before.z)
                        if before != terminal:
                            direct = queries.connection(
                                candidate.path[-1].surface, terminal_target.position,
                                direct_from)
                        if direct is None or direct.status is not QueryStatus.FEASIBLE:
                            last_point = pending_points[-1]
                            direct_from = (
                                last_point.x, last_point.y, last_point.z,
                            )
                            direct = queries.connection(
                                candidate.path[-1].surface,
                                terminal_target.position,
                                direct_from,
                            )
                            append_terminal = (
                                direct.status is QueryStatus.FEASIBLE
                            )
                    if direct is not None and direct.status is QueryStatus.FEASIBLE:
                        if append_terminal:
                            pending_points.append(terminal)
                        else:
                            pending_points[-1] = terminal
                        pending_dependencies.update(direct.dependencies)
                        exact_terminal_execution = (
                            _ExactTerminalExecutionDependencies(
                                len(actions),
                                preterminal_dependencies,
                                tuple(sorted(set(direct.dependencies))),
                            )
                        )
                        if terminal_proofs is not None:
                            terminal_proofs.append(_StandableQueryProof(
                                StandableConnectionQueryArgs(
                                    candidate.path[-1].surface,
                                    terminal_target.position,
                                    direct_from,
                                    .6,
                                    1.8,
                                ),
                                direct.dependencies,
                            ))
                    else:
                        pending_dependencies.update(
                            terminal_target.dependencies
                        )
                        pending_points.append(terminal)
            else:
                terminal_matches_last = True
        flush_walk()
        if terminal_target is not None and actions:
            final_action = actions[-1]
            if (terminal_matches_last and exact_terminal_execution is None
                    and action_spec(final_action).can_attach_completion_contract(final_action)):
                if (len(final_action.fixed_route.points) == 2
                        and len(final_action.node_ids) == 1
                        and entry_index > 0
                        and forward_entry is not None):
                    first, last = final_action.fixed_route.points
                    args = forward_entry.proof.args
                    initial_leg_maps = (
                        args.connection_from == (first.x, first.y, first.z)
                        and args.position == (last.x, last.y, last.z)
                        and args.position == terminal_target.position
                        and abs(forward_entry.length_blocks
                                - connection_length) <= 1.0e-9
                    )
                    if initial_leg_maps:
                        exact_terminal_execution = (
                            _ExactTerminalExecutionDependencies(
                                len(actions) - 1,
                                (),
                                forward_entry.proof.dependencies,
                                True,
                            )
                        )
                if (exact_terminal_execution is None
                        and len(final_action.fixed_route.points) >= 2
                        and len(final_action.node_ids) >= 2):
                    points = final_action.fixed_route.points
                    start_id, end_id = final_action.node_ids[-2:]
                    nodes = {node.node_id: node for node in candidate.path}
                    final_edge = next((
                        edge for edge in candidate.segments
                        if ACTION_REGISTRY.for_edge(type(edge)).forms_ground_traversal_run
                        and edge.start == start_id
                        and edge.end == end_id
                    ), None)
                    before = points[-2]
                    last = points[-1]
                    final_leg_maps = (
                        final_edge is not None
                        and ACTION_REGISTRY.for_edge(type(final_edge)).allows_forward_route_entry(final_edge)
                        and start_id in nodes
                        and end_id in nodes
                        and (before.x, before.y, before.z)
                            == nodes[start_id].position
                        and (last.x, last.y, last.z)
                            == nodes[end_id].position
                        and (last.x, last.y, last.z)
                            == terminal_target.position
                    )
                    if final_leg_maps:
                        direct = queries.connection(
                            candidate.path[-1].surface,
                            terminal_target.position,
                            (before.x, before.y, before.z),
                        )
                        if direct.status is QueryStatus.FEASIBLE:
                            exact_terminal_execution = (
                                _ExactTerminalExecutionDependencies(
                                    len(actions) - 1,
                                    tuple(sorted(set(final_action.dependencies))),
                                    tuple(sorted(set(direct.dependencies))),
                                )
                            )
                            if terminal_proofs is not None:
                                terminal_proofs.append(_StandableQueryProof(
                                    StandableConnectionQueryArgs(
                                        candidate.path[-1].surface,
                                        terminal_target.position,
                                        (before.x, before.y, before.z),
                                        .6,
                                        1.8,
                                    ),
                                    direct.dependencies,
                                ))
                if (exact_terminal_execution is None
                        and len(final_action.fixed_route.points) >= 2):
                    before = final_action.fixed_route.points[-2]
                    direct_from = (before.x, before.y, before.z)
                    direct = queries.connection(
                        candidate.path[-1].surface,
                        terminal_target.position,
                        direct_from,
                    )
                    if direct.status is QueryStatus.FEASIBLE:
                        exact_terminal_execution = (
                            _ExactTerminalExecutionDependencies(
                                len(actions) - 1,
                                tuple(sorted(set(final_action.dependencies))),
                                tuple(sorted(set(direct.dependencies))),
                            )
                        )
                        if terminal_proofs is not None:
                            terminal_proofs.append(_StandableQueryProof(
                                StandableConnectionQueryArgs(
                                    candidate.path[-1].surface,
                                    terminal_target.position,
                                    direct_from,
                                    .6,
                                    1.8,
                                ),
                                direct.dependencies,
                            ))
            completion = terminal_target.completion_region
            if exact_terminal_execution is not None:
                exact_terminal_execution = replace(exact_terminal_execution,
                    completion_dependencies=completion.dependencies)
                if exact_terminal_execution.action_index != len(actions) - 1:
                    raise ContractViolation(
                        "exact terminal proof does not belong to final action"
                    )
                actions[-1] = replace(
                    actions[-1],
                    dependencies=(
                        exact_terminal_execution.execution_dependencies
                    ),
                )
                if terminal_execution_dependencies is not None:
                    terminal_execution_dependencies.append(
                        exact_terminal_execution
                    )
            elif not (_uses_strict_action_dependencies(final_action) and completion is not None
                      and candidate.ground_profile is not None):
                actions[-1] = replace(actions[-1], dependencies=tuple(sorted(
                    set(actions[-1].dependencies)
                    | set(terminal_target.dependencies)
                    | (set(completion.dependencies) if completion is not None else set()))))
            if (action_spec(actions[-1]).can_attach_completion_contract(actions[-1])
                    and candidate.ground_profile is not None):
                final = actions[-1]
                contract = GroundRouteExecutionContract.for_completion(completion, final.dependencies,
                    candidate.ground_profile.profile_id)
                actions[-1] = replace(final, fixed_route=replace(final.fixed_route,
                    execution_contract=contract))
        return (ActionRoute(
            route_id, tuple(actions), candidate.goal_state,
            candidate.final_resources if candidate.final_resources is not None
            else ResourceState(),
        ) if actions else None)

    @staticmethod
    def _forward_ground_entry(
        candidate: SurfaceRouteCandidate,
        frame: NavigationFrame,
        *,
        preserve_first_support: bool = False,
        selection: ForwardEntrySelection | None = None,
    ) -> _ForwardGroundEntry | None:
        if selection is None:
            selection = select_forward_ground_entry(
                candidate, frame, preserve_first_support=preserve_first_support)
        if selection is None:
            return None
        following = selection.following
        return _ForwardGroundEntry(
            selection.length_blocks,
            _StandableQueryProof(StandableConnectionQueryArgs(
                following.surface, following.position, frame.body.position, .6, 1.8,
            ), selection.direct_dependencies),
            selection.path_index,
            selection.connection_transition,
        )

    @staticmethod
    def _surface_validation_plan(
        candidate: SurfaceRouteCandidate,
        action_route: ActionRoute,
        *,
        connection_length: float,
        connection_dependencies: tuple[BlockPos, ...],
        forward_entry: _ForwardGroundEntry | None,
        terminal_proof: _StandableQueryProof | None,
        terminal_execution: _ExactTerminalExecutionDependencies | None,
        completion_proof: StandableRegionQueryArgs | None = None,
        relaxed_dependencies: tuple[BlockPos, ...] = (),
        relaxed_base_dependencies: tuple[BlockPos, ...] = (),
        ground_connections=None,
    ) -> ActiveRouteValidationPlan:
        """Describe proofs for the final route without authorizing execution."""
        recipes: list[WalkValidationRecipe] = []
        owners: list[DependencyOwner] = []
        action_plans: list[WalkActionValidationPlan] = []
        owner_dependencies: dict[str, set[BlockPos]] = {}
        recipe_sequence = 0
        owner_sequence = 0
        profiles_by_mode = {profile.mode: profile.motion
                            for profile in candidate.ground_mode_profiles}
        profile = (profiles_by_mode.get(action_route.actions[0].transition.mode,
                                       candidate.ground_profile)
                   if action_route.actions[0].transition is not None
                   else candidate.ground_profile)
        capability = (
            None if profile is None
            else GroundCapabilityIdentity.from_profile(profile)
        )

        def next_recipe_id() -> str:
            nonlocal recipe_sequence
            recipe_sequence += 1
            return (
                f"{action_route.route_id}/validation/recipe/"
                f"{recipe_sequence:03d}"
            )

        def next_owner_id() -> str:
            nonlocal owner_sequence
            owner_sequence += 1
            return (
                f"{action_route.route_id}/validation/owner/"
                f"{owner_sequence:03d}"
            )

        def add_recipe(
            *,
            query_kind: WalkValidationQueryKind,
            surface_edge: SurfaceEdgeQueryArgs | None = None,
            standable: StandableConnectionQueryArgs | None = None,
            dependencies: tuple[BlockPos, ...],
            region: StandableRegionQueryArgs | None = None,
        ) -> WalkValidationRecipe:
            assert profile is not None and capability is not None
            recipe = WalkValidationRecipe(
                next_recipe_id(),
                query_kind,
                surface_edge,
                standable,
                profile,
                capability,
                tuple(sorted(set(dependencies))),
                region,
            )
            recipes.append(recipe)
            return recipe

        def add_owner(
            kind: DependencyOwnerKind,
            action_index: int,
            dependencies: tuple[BlockPos, ...] | set[BlockPos],
            *,
            fixed_route_id: str | None = None,
            recipe: WalkValidationRecipe | None = None,
            owner_id: str | None = None,
        ) -> DependencyOwner | None:
            dependency_set = set(dependencies)
            if not dependency_set:
                return None
            owner = DependencyOwner(
                next_owner_id() if owner_id is None else owner_id,
                kind,
                action_index,
                fixed_route_id,
                None if recipe is None else recipe.recipe_id,
            )
            owners.append(owner)
            owner_dependencies[owner.owner_id] = dependency_set
            return owner

        initial_connection = None
        covered_by_action: dict[int, set[BlockPos]] = {
            index: set() for index in range(len(action_route.actions))
        }
        preterminal_covered_by_action: dict[int, set[BlockPos]] = {
            index: set() for index in range(len(action_route.actions))
        }
        if terminal_execution is not None:
            uses_initial = terminal_execution.uses_initial_connection
            if ((terminal_proof is None and not uses_initial)
                    or terminal_execution.action_index
                        >= len(action_route.actions)
                    or set(action_route.actions[
                        terminal_execution.action_index
                    ].dependencies) != set(
                        terminal_execution.execution_dependencies
                    )
                    or (uses_initial and (
                        forward_entry is None
                        or terminal_execution.action_index != 0
                        or set(terminal_execution.exact_dependencies)
                            != set(forward_entry.proof.dependencies)
                    ))):
                raise ContractViolation(
                    "exact terminal dependency sources differ from final route"
                )
        if connection_length > 1.0e-9 and connection_dependencies:
            initial_recipe = None
            initial_dependencies = connection_dependencies
            first_action = action_route.actions[0]
            forward_maps_to_final_route = False
            if (forward_entry is not None
                    and action_spec(first_action).owns_segmented_validation_plan
                    and len(first_action.fixed_route.points) >= 2):
                first, second = first_action.fixed_route.points[:2]
                args = forward_entry.proof.args
                forward_maps_to_final_route = (
                    args.connection_from == (first.x, first.y, first.z)
                    and args.position == (second.x, second.y, second.z)
                )
            if (forward_entry is not None and profile is not None
                    and forward_maps_to_final_route):
                context = _DirectWalkProofContext(
                    candidate.world_session,
                    action_route.route_id,
                    0,
                    first_action.fixed_route.route_id,
                    forward_entry.proof.args.connection_from,
                    forward_entry.proof.args.position,
                    profile,
                    capability,
                    forward_entry.proof,
                )
                initial_recipe = RouteAdmitter._direct_walk_recipe(
                    context, next_recipe_id(),
                )
                recipes.append(initial_recipe)
                initial_dependencies = forward_entry.proof.dependencies
            initial_owner = add_owner(
                DependencyOwnerKind.INITIAL_CONNECTION,
                0,
                initial_dependencies,
                fixed_route_id=ACTION_REGISTRY.for_type(type(first_action)).initial_connection_fixed_route_id(first_action),
                recipe=initial_recipe,
            )
            if initial_owner is not None:
                initial_connection = InitialConnectionValidation(
                    initial_owner.owner_id,
                    connection_length,
                )
                covered_by_action[0].update(initial_dependencies)
                preterminal_covered_by_action[0].update(
                    initial_dependencies
                )

        nodes = {node.node_id: node for node in candidate.path}
        edges = {
            (edge.start, edge.end): edge
            for edge in candidate.segments
            if ACTION_REGISTRY.for_edge(type(edge)).forms_ground_traversal_run
        }
        standable = {(start.position, end.position): (end, height, deps)
                     for (start, end, height), deps in (ground_connections or {}).items()}

        def point_value(point: RoutePoint) -> tuple[float, float, float]:
            return point.x, point.y, point.z

        for action_index, action in enumerate(action_route.actions):
            profile = (profiles_by_mode.get(action.transition.mode, candidate.ground_profile)
                       if action.transition is not None else candidate.ground_profile)
            capability = (None if profile is None
                          else GroundCapabilityIdentity.from_profile(profile))
            completion_dependencies: set[BlockPos] = set()
            if (completion_proof is not None
                    and action_index == len(action_route.actions) - 1
                    and completion_proof.expected_region.dependencies):
                completion_dependencies.update(
                    completion_proof.expected_region.dependencies
                )
                region_recipe = add_recipe(
                    query_kind=WalkValidationQueryKind.STANDABLE_REGION,
                    region=completion_proof,
                    dependencies=tuple(sorted(completion_dependencies)),
                )
                fixed_route = getattr(action, "fixed_route", None)
                completion_fixed_route = (
                    fixed_route.route_id
                    if (type(fixed_route) is FixedRoute
                        and fixed_route.execution_contract is not None)
                    else None
                )
                add_owner(
                    DependencyOwnerKind.COMPLETION_REGION,
                    action_index,
                    completion_dependencies,
                    fixed_route_id=completion_fixed_route,
                    recipe=region_recipe,
                )
                covered_by_action[action_index].update(
                    completion_dependencies
                )
            if action_spec(action).dependency_validation is DependencyValidation.STRICT_ACTION:
                add_owner(
                    DependencyOwnerKind.STRICT_ACTION,
                    action_index,
                    action.dependencies,
                )
                covered_by_action[action_index].update(action.dependencies)
                continue
            if action.traversal_plan is not None:
                add_owner(
                    DependencyOwnerKind.STRICT_ACTION,
                    action_index,
                    action.dependencies,
                    fixed_route_id=action.fixed_route.route_id,
                )
                covered_by_action[action_index].update(action.dependencies)
                continue

            points = action.fixed_route.points
            progress = [0.0]
            for first, second in zip(points, points[1:]):
                progress.append(progress[-1] + math.dist(
                    point_value(first), point_value(second),
                ))
            point_offset = (
                1 if action_index == 0 and connection_length > 1.0e-9
                else 0
            )
            legs: list[WalkLegValidationBinding] = []
            terminal_proof_mapped = False
            for node_index, (start_id, end_id) in enumerate(zip(
                    action.node_ids, action.node_ids[1:])):
                edge = edges.get((start_id, end_id))
                start_point_index = node_index + point_offset
                end_point_index = start_point_index + 1
                if (edge is None or end_point_index >= len(points)
                        or not (ACTION_REGISTRY.for_edge(type(edge)).allows_forward_route_entry(edge)
                                or edge.transition.mode is MovementMode.SPRINT)
                        or profile is None):
                    continue
                start_point = point_value(points[start_point_index])
                end_point = point_value(points[end_point_index])
                proved_connection = standable.get((start_point, end_point))
                recipe = None
                maps_terminal_proof = False
                if (terminal_proof is not None
                        and end_point_index == len(points) - 1
                        and start_point == terminal_proof.args.connection_from
                        and end_point == terminal_proof.args.position):
                    recipe = add_recipe(
                        query_kind=WalkValidationQueryKind.STANDABLE_CONNECTION,
                        standable=terminal_proof.args,
                        dependencies=terminal_proof.dependencies,
                    )
                    maps_terminal_proof = True
                    terminal_proof_mapped = True
                elif proved_connection is not None:
                    surface, height, dependencies = proved_connection
                    recipe = add_recipe(
                        query_kind=WalkValidationQueryKind.STANDABLE_CONNECTION,
                        standable=StandableConnectionQueryArgs(
                            surface, end_point, start_point, .6, height),
                        dependencies=dependencies,
                    )
                elif (start_point == nodes[start_id].position
                        and end_point == nodes[end_id].position
                        and abs(start_point[1] - end_point[1]) <= .6 + 1.0e-9):
                    recipe = add_recipe(
                        query_kind=WalkValidationQueryKind.SURFACE_EDGE,
                        surface_edge=SurfaceEdgeQueryArgs(
                            nodes[start_id].surface,
                            nodes[end_id].surface,
                            edge.body_height_blocks,
                        ),
                        dependencies=edge.dependencies,
                    )
                if recipe is None:
                    continue
                owner = add_owner(
                    DependencyOwnerKind.WALK_LEG,
                    action_index,
                    recipe.dependencies,
                    fixed_route_id=action.fixed_route.route_id,
                    recipe=recipe,
                )
                assert owner is not None
                covered_by_action[action_index].update(recipe.dependencies)
                if not maps_terminal_proof:
                    preterminal_covered_by_action[action_index].update(
                        recipe.dependencies
                    )
                legs.append(WalkLegValidationBinding(
                    owner.owner_id,
                    recipe.recipe_id,
                    start_point_index,
                    end_point_index,
                    progress[start_point_index],
                    progress[end_point_index],
                ))
            if (terminal_execution is not None
                    and terminal_execution.action_index == action_index
                    and not terminal_execution.uses_initial_connection
                    and not terminal_proof_mapped):
                if terminal_proof is None or len(points) < 2 or profile is None:
                    raise ContractViolation(
                        "exact terminal execution lacks a replayable proof"
                    )
                start_point_index = len(points) - 2
                end_point_index = len(points) - 1
                start_point = point_value(points[start_point_index])
                end_point = point_value(points[end_point_index])
                if (start_point != terminal_proof.args.connection_from
                        or end_point != terminal_proof.args.position):
                    raise ContractViolation(
                        "terminal proof differs from the final fixed-route leg"
                    )
                recipe = add_recipe(
                    query_kind=WalkValidationQueryKind.STANDABLE_CONNECTION,
                    standable=terminal_proof.args,
                    dependencies=terminal_proof.dependencies,
                )
                owner = add_owner(
                    DependencyOwnerKind.WALK_LEG,
                    action_index,
                    recipe.dependencies,
                    fixed_route_id=action.fixed_route.route_id,
                    recipe=recipe,
                )
                assert owner is not None
                covered_by_action[action_index].update(recipe.dependencies)
                legs.append(WalkLegValidationBinding(
                    owner.owner_id,
                    recipe.recipe_id,
                    start_point_index,
                    end_point_index,
                    progress[start_point_index],
                    progress[end_point_index],
                ))
                terminal_proof_mapped = True
            if legs:
                action_plans.append(WalkActionValidationPlan(
                    action_index,
                    action.fixed_route.route_id,
                    tuple(legs),
                ))
            if (terminal_execution is not None
                    and terminal_execution.action_index == action_index
                    and (terminal_proof_mapped
                         or terminal_execution.uses_initial_connection)):
                remaining = (
                    set(terminal_execution.preterminal_dependencies)
                    - preterminal_covered_by_action[action_index]
                )
            else:
                remaining = (
                    set(action.dependencies) - covered_by_action[action_index]
                )
            add_owner(
                DependencyOwnerKind.NON_RECIPE,
                action_index,
                ((remaining - set(relaxed_dependencies))
                 | (set(relaxed_base_dependencies) - covered_by_action[action_index])
                 if relaxed_dependencies and action_index == 0 else remaining),
                fixed_route_id=action.fixed_route.route_id,
            )

        if relaxed_dependencies:
            # This proof survives geometric leg progress, then is superseded by
            # a fresh controller proof only after actual body ownership.
            add_owner(DependencyOwnerKind.NON_RECIPE, 0, relaxed_dependencies,
                      fixed_route_id=action_route.actions[0].fixed_route.route_id,
                      owner_id=_admission_proof_owner_id(action_route.route_id))
        provenance: dict[BlockPos, set[str]] = {}
        for owner in owners:
            for position in owner_dependencies[owner.owner_id]:
                provenance.setdefault(position, set()).add(owner.owner_id)
        return ActiveRouteValidationPlan(
            tuple(sorted(action_plans, key=lambda item: item.action_index)),
            tuple(sorted(recipes, key=lambda item: item.recipe_id)),
            tuple(sorted(owners, key=lambda item: item.owner_id)),
            initial_connection,
            tuple(
                DependencyProvenance(position, tuple(sorted(owner_refs)))
                for position, owner_refs in sorted(provenance.items())
            ),
        )

    def admit_surface(
        self,
        candidate: SurfaceRouteCandidate,
        frame: NavigationFrame,
        *,
        expected_request_id: str,
        goal_id: str,
        goal_revision: int,
        changed_cells: tuple[BlockPos, ...],
        edge_probe: LandingEdgeProbe | None = None,
        connection_fallback_allowed: bool = False,
        refinement_revision: int = 1,
        refinement_cursor: int = 0,
        refinement_parent_id: str | None = None,
        ground_connections=None,
    ) -> AdmissionResult:
        """Recheck a B07 surface route before it enters the control thread."""
        if type(candidate) is not SurfaceRouteCandidate or type(frame) is not NavigationFrame:
            raise ContractViolation("surface route admission requires candidate and frame")
        if type(changed_cells) is not tuple:
            raise ContractViolation("route changes must be immutable")
        if candidate.status is not SurfacePlanningStatus.COMPLETE or not candidate.path:
            return AdmissionResult(AdmissionStatus.REJECTED, AdmissionReason.CANDIDATE_NOT_COMPLETE)
        if candidate.request_id != expected_request_id:
            return AdmissionResult(AdmissionStatus.REJECTED, AdmissionReason.PLANNING_REQUEST_REPLACED)
        if candidate.world_session != frame.session.value:
            return AdmissionResult(AdmissionStatus.REJECTED, AdmissionReason.WORLD_SESSION_CHANGED)
        if candidate.goal_id != goal_id or candidate.goal_revision != goal_revision:
            return AdmissionResult(AdmissionStatus.REJECTED, AdmissionReason.GOAL_REVISION_CHANGED)
        if frame.world.geometry_revision != candidate.geometry_revision and not changed_cells:
            return AdmissionResult(AdmissionStatus.REJECTED, AdmissionReason.WORLD_DELTA_MISSING)
        if set(candidate.dependencies).intersection(changed_cells):
            return AdmissionResult(AdmissionStatus.REJECTED, AdmissionReason.ROUTE_DEPENDENCIES_CHANGED)
        if candidate.ground_mode_profiles:
            profiles = {profile.mode: profile for profile in candidate.ground_mode_profiles}
            traversal_pairs = {(start, end) for plan in candidate.ground_traversal_plans
                               for start, end in zip(plan.surface_node_path, plan.surface_node_path[1:])}
            for start, end, edge in zip(candidate.path, candidate.path[1:], candidate.segments):
                mode = edge.transition.mode
                if mode is not MovementMode.SPRINT:
                    continue
                selected = profiles.get(mode)
                if (selected is None
                        or edge.transition.trajectory_profile_id != selected.motion.profile_id
                        or edge.transition.environment_id != selected.motion.environment_id
                        or not edge.transition.minimum_entry_resources.at_least(
                            ResourceState((("food_points", float(selected.minimum_food_points)),))
                            if selected.minimum_food_points else ResourceState())):
                    return AdmissionResult(AdmissionStatus.REJECTED,
                                           AdmissionReason.ROUTE_CAPABILITIES_CHANGED)
                if (type(getattr(edge, "requires_ground_traversal_proof", None)) is not bool
                        or edge.requires_ground_traversal_proof
                        or (edge.start, edge.end) in traversal_pairs
                        or abs(start.position[1] - end.position[1]) > .6 + 1.e-9):
                    return AdmissionResult(AdmissionStatus.REJECTED,
                                           AdmissionReason.GROUND_TRAVERSAL_PROOF_MISSING)
                dependencies = (None if ground_connections is None else
                    ground_connections.get((start.surface, end.surface, edge.body_height_blocks)))
                status = QueryStatus.FEASIBLE
                if dependencies is None:
                    status, dependencies = query_surface_walk_edge(
                         frame.world, start.surface, end.surface,
                         body_height_blocks=edge.body_height_blocks, ground_profile=selected.motion)
                elif not ground_profile_allows_walk_clearance(
                        selected.motion, frame.world, start.position, end.position,
                        body_height_blocks=edge.body_height_blocks):
                    status = QueryStatus.UNSUPPORTED
                if status is not QueryStatus.FEASIBLE:
                    return AdmissionResult(AdmissionStatus.REJECTED,
                                           AdmissionReason.ROUTE_DEPENDENCIES_CHANGED)
        first_edge = candidate.segments[0] if candidate.segments else None
        body_mode = observed_ground_mode(frame.body)
        starts_at_first_action = (
            first_edge is not None
            and ACTION_REGISTRY.for_edge(type(first_edge)).may_start_from_own_entry_window
            and first_edge.entry_window is not None
            and body_mode is not None
            and body_fits_segment_entry(
                first_edge.entry_window, frame.body, body_mode,
            )
        )
        relaxed_connection = False
        relaxed_dependencies: tuple[BlockPos, ...] = ()
        relaxed_base_dependencies: tuple[BlockPos, ...] = ()
        traversal_entry = (ground_connections is not None
            and type(first_edge) is SurfaceWalkEdge and first_edge.requires_ground_traversal_proof
            and any(plan.surface_node_path[:2] == (first_edge.start, first_edge.end)
                    and plan.trajectory[0].session == frame.session
                    and plan.trajectory[0].movement_tick_id == frame.body.movement_tick_id
                    and plan.trajectory[0].position == frame.body.position
                    for plan in candidate.ground_traversal_plans))
        if (ground_connections is not None and frame.body.is_on_ground
                and (frame.body.position == candidate.path[0].position or traversal_entry)):
            entry = RouteEntryDecision(RouteEntryKind.CONNECTED, 0., (), 0, None)
        else:
            entry = dock_route_entry(candidate, frame, starts_at_first_action=starts_at_first_action,
                relaxed_admission=self.risk_tiered_tracking.enabled and self.risk_tiered_tracking.admission,
                connection_fallback_allowed=connection_fallback_allowed)
        if entry.kind is RouteEntryKind.REJECTED:
            return AdmissionResult(AdmissionStatus.REJECTED,
                AdmissionReason.ROUTE_CAPABILITIES_CHANGED
                if entry.connection_status is QueryStatus.UNSUPPORTED
                else AdmissionReason.CURRENT_BODY_CANNOT_CONNECT)
        if entry.kind is RouteEntryKind.RELAXED_PENDING:
            relaxed_connection = True
        connection_length, connection_dependencies = entry.connection_length, entry.connection_dependencies
        entry_index = entry.entry_index
        forward_entry = (self._forward_ground_entry(candidate, frame, selection=entry.forward)
                         if entry.kind is RouteEntryKind.FORWARD else None)
        if (forward_entry is not None
                and forward_entry.connection_transition is not None):
            connection_profile = next((
                profile.motion for profile in candidate.ground_mode_profiles
                if profile.mode is forward_entry.connection_transition.mode
            ), candidate.ground_profile)
            if (connection_profile is not None
                    and not ground_profile_allows_walk_clearance(
                        connection_profile, frame.world, frame.body.position,
                        forward_entry.proof.args.position)):
                return AdmissionResult(AdmissionStatus.REJECTED,
                                       AdmissionReason.ROUTE_CAPABILITIES_CHANGED)
        resource_edges = candidate.segments[entry_index:]
        if (forward_entry is not None
                and forward_entry.connection_transition is not None):
            resource_edges = (candidate.segments[entry_index - 1], *resource_edges)
        resources = self._replay_resources(
            replace(candidate, segments=resource_edges), candidate.initial_resources,
            candidate.minimum_resources, frame)
        if type(resources) is AdmissionReason:
            return AdmissionResult(AdmissionStatus.REJECTED, resources)
        candidate = replace(candidate, final_resources=resources)
        if (any(
                ACTION_REGISTRY.for_edge(type(edge)).edge_requires_ground_traversal_proof(edge)
                for edge in candidate.segments)
                and not candidate.ground_traversal_plans):
            return AdmissionResult(
                AdmissionStatus.REJECTED,
                AdmissionReason.GROUND_TRAVERSAL_PROOF_MISSING,
            )
        route_id = self._surface_route_id(candidate, refinement_revision)
        terminal_target = None
        queries = _GoalRegionQueries(frame.world, candidate.ground_profile,
                                    ground_connections=ground_connections)
        if candidate.goal_state is not None:
            incoming = (candidate.path[-2].position if len(candidate.path) >= 2
                        else frame.body.position)
            terminal_target = self._goal_completion(frame.world, candidate.path[-1].surface,
                candidate.goal_state, candidate.ground_profile, incoming, queries)
            if terminal_target.status is not QueryStatus.FEASIBLE:
                return AdmissionResult(AdmissionStatus.REJECTED,
                    AdmissionReason.GOAL_STANDING_POINT_NEEDS_INFORMATION if terminal_target.missing_cells
                    else AdmissionReason.GOAL_STANDING_POINT_UNAVAILABLE,
                    missing_cells=terminal_target.missing_cells)
            completion = terminal_target.completion_region
            endpoint = candidate.path[-1].position
            if completion.reference_point == incoming and completion.contains(endpoint):
                # Keep the proved endpoint when snapping would collapse the final leg.
                terminal_target = replace(terminal_target, completion_region=replace(
                    completion, reference_point=endpoint))
        terminal_proofs: list[_StandableQueryProof] = []
        terminal_execution_dependencies: list[
            _ExactTerminalExecutionDependencies
        ] = []
        action_route = self._surface_action_route(
            candidate, frame, connection_length, connection_dependencies, route_id, terminal_target,
            queries=queries,
            entry_index=entry_index,
            forward_entry=forward_entry,
            terminal_proofs=terminal_proofs,
            terminal_execution_dependencies=terminal_execution_dependencies,
        )
        if action_route is None:
            return AdmissionResult(AdmissionStatus.REJECTED, AdmissionReason.CANDIDATE_HAS_NO_ACTIONS)
        action_route = self._risk_tiered_action_routes(action_route)
        if relaxed_connection:
            evidence = self._relaxed_connection_dependencies(action_route, candidate, frame)
            if evidence is None:
                return AdmissionResult(AdmissionStatus.REJECTED,
                                       AdmissionReason.CURRENT_BODY_CANNOT_CONNECT)
            relaxed_dependencies = evidence
            first = action_route.actions[0]
            relaxed_base_dependencies = first.dependencies
            first = replace(first, dependencies=tuple(sorted(set(first.dependencies) | set(evidence))))
            if terminal_execution_dependencies and terminal_execution_dependencies[0].action_index == 0:
                exact = terminal_execution_dependencies[0]
                exact = replace(exact, preterminal_dependencies=tuple(sorted(
                    set(exact.preterminal_dependencies) | set(evidence))))
                terminal_execution_dependencies[0] = exact
                first = replace(first, fixed_route=replace(first.fixed_route,
                    execution_contract=replace(first.fixed_route.execution_contract,
                        dependencies=exact.execution_dependencies)))
            action_route = replace(action_route, actions=(first, *action_route.actions[1:]))
        if (forward_entry is not None and terminal_execution_dependencies
                and terminal_execution_dependencies[0].action_index == 0
                and len(action_route.actions) == 1
                and len(action_route.actions[0].fixed_route.points) == 2
                and terminal_proofs):
            first, last = action_route.actions[0].fixed_route.points
            proof = terminal_proofs[0]
            if (proof.args.connection_from == (first.x, first.y, first.z)
                    and proof.args.position == (last.x, last.y, last.z)):
                connection_length = math.dist(proof.args.connection_from, proof.args.position)
                forward_entry = replace(forward_entry, length_blocks=connection_length,
                                        proof=proof)
                connection_dependencies = proof.dependencies
                exact = replace(terminal_execution_dependencies[0],
                    preterminal_dependencies=(),
                    uses_initial_connection=True)
                terminal_execution_dependencies[0] = exact
                final = action_route.actions[0]
                contract = replace(final.fixed_route.execution_contract,
                                   dependencies=exact.execution_dependencies)
                final = replace(final, dependencies=exact.execution_dependencies,
                    fixed_route=replace(final.fixed_route, execution_contract=contract))
                action_route = replace(action_route, actions=(final,))
        if any(
            action_spec(action).requires_height_traversal_proof(action)
            for action in action_route.actions
        ):
            return AdmissionResult(
                AdmissionStatus.REJECTED,
                AdmissionReason.GROUND_TRAVERSAL_PROOF_MISSING,
            )

        first = action_route.actions[0]
        if (entry.connection_fallback_used and body_mode is MovementMode.SPRINT
                and getattr(first, "fixed_route", None) is not None
                and (first.transition is None or first.transition.mode is MovementMode.WALK)):
            first = replace(first, fixed_route=replace(first.fixed_route, sprint_entry_inertia=True))
            action_route = replace(action_route, actions=(first, *action_route.actions[1:]))

        corridor_start = entry_index
        length = 0.0
        corridor_nodes = [candidate.path[corridor_start]]
        corridor_segments = []
        for edge, node in zip(
                candidate.segments[corridor_start:],
                candidate.path[corridor_start + 1:]):
            segment_length = math.dist(corridor_nodes[-1].position, node.position)
            if (corridor_segments and connection_length + length + segment_length
                    > self.maximum_corridor_blocks):
                break
            corridor_segments.append(edge)
            corridor_nodes.append(node)
            length += segment_length
        terminal_execution = (
            terminal_execution_dependencies[0]
            if terminal_execution_dependencies else None
        )
        if len(terminal_execution_dependencies) > 1:
            raise ContractViolation(
                "surface route produced multiple exact terminal proofs"
            )
        if (terminal_execution is not None
                and terminal_execution.uses_initial_connection):
            if (forward_entry is None
                    or set(terminal_execution.exact_dependencies)
                        != set(forward_entry.proof.dependencies)):
                raise ContractViolation(
                    "terminal initial proof differs from admitted connection"
                )
            connection_dependencies = (
                terminal_execution.exact_dependencies
            )
        dependencies = tuple(sorted(
            {cell for node in corridor_nodes for cell in node.dependencies}
            | {cell for edge in corridor_segments for cell in edge.dependencies}
            | set(connection_dependencies)
            | set(relaxed_dependencies)
            | ((set(terminal_execution.exact_dependencies)
                | set(terminal_target.completion_region.dependencies)
                if terminal_execution is not None
                else set(terminal_target.completion_region.dependencies))
               if terminal_target is not None
               and corridor_nodes[-1].node_id == candidate.path[-1].node_id
               else set())
        ))
        full_length = connection_length + sum(
            math.dist(first.position, second.position)
            for first, second in zip(
                candidate.path[corridor_start:],
                candidate.path[corridor_start + 1:],
            )
        )
        if terminal_target is not None:
            # Execution length is measured from executable points, rather than
            # adding an obsolete graph-centre detour to the search estimate.
            full_length = _action_route_length(action_route)
        corridor = ExecutableCorridor(
            tuple(node.node_id for node in corridor_nodes), dependencies,
            (full_length if corridor_nodes[-1].node_id == candidate.path[-1].node_id
             else connection_length + length), corridor_nodes[-1].node_id,
        )
        validation_plan = self._surface_validation_plan(
            candidate,
            action_route,
            connection_length=connection_length,
            connection_dependencies=connection_dependencies,
            forward_entry=forward_entry,
            terminal_proof=(terminal_proofs[0] if terminal_proofs else None),
            terminal_execution=terminal_execution,
            completion_proof=(StandableRegionQueryArgs(candidate.path[-1].surface,
                candidate.goal_state.region, incoming, terminal_target.completion_region)
                if (terminal_target is not None and terminal_target.completion_region is not None
                    and candidate.ground_profile is not None
                    and (terminal_execution is not None
                         or _uses_strict_action_dependencies(action_route.actions[-1]))) else None),
            relaxed_dependencies=relaxed_dependencies,
            relaxed_base_dependencies=relaxed_base_dependencies,
            ground_connections=ground_connections,
        )
        from mc2p.motion_nav.rolling_ground_route import supports_rolling_refinement
        refinement_source = candidate if self.rolling_ground and supports_rolling_refinement(candidate) else None
        active = ActiveRoute(
            route_id, refinement_revision, candidate.request_id, candidate.goal_id,
            candidate.goal_revision, candidate.world_session, None,
            full_length, connection_length, connection_dependencies, corridor,
            action_route, candidate.goal_state, candidate.request_sequence,
            candidate.work_identity, validation_plan, refinement_source,
            refinement_cursor, refinement_parent_id,
            admission_observation_sequence_id=frame.body.sequence_id,
        )
        return AdmissionResult(AdmissionStatus.ACCEPTED,
                               AdmissionReason.CANDIDATE_ADMITTED, active)


@dataclass(frozen=True, slots=True)
class ActiveRouteProgressPlan:
    """One local, single-use progress update for an exact tracker state."""

    tracker_token: object
    tracker_epoch: int
    tracker_identity: ActiveRouteValidationIdentity
    action_index: int
    observation_sequence_id: int
    evidence: RouteProgressEvidence | None
    failure_reason: ActiveRouteValidationReason | None
    retired_owner_ids: tuple[str, ...]
    progress_update: tuple[int, float] | None


class ActiveRouteTracker:
    """Own runtime proof progress and legacy corridor facts for one route."""

    def __init__(self, route: ActiveRoute,
                 candidate: SurfaceRouteCandidate | None = None,
                 *, maximum_corridor_blocks: float = 8.0) -> None:
        if (type(route) is not ActiveRoute
                or (candidate is not None and type(candidate) not in (
                    SurfaceRouteCandidate,
                ))):
            raise ContractViolation("route tracker requires an active route")
        if candidate is not None and route.source_request_id!=candidate.request_id:
            raise ContractViolation("active route and candidate identities differ")
        if (type(maximum_corridor_blocks) not in (int,float)
                or not math.isfinite(float(maximum_corridor_blocks))
                or maximum_corridor_blocks<=0):
            raise ContractViolation("corridor length must be positive and finite")
        self.route=route;self.candidate=candidate
        self.maximum_corridor_blocks=float(maximum_corridor_blocks)
        self._route_start_index = None
        if candidate is not None:
            first_corridor_node = route.corridor.node_ids[0]
            self._route_start_index = next(
                index for index, node in enumerate(candidate.path)
                if node.node_id == first_corridor_node
            )
        self._invalidated:set[BlockPos]=set()
        self._plan = route.validation_plan
        self._current_action_index = 0
        self._last_progress: dict[int, float] = {}
        self._progress_failure: ActiveRouteValidationReason | None = None
        self._progress_token = object()
        self._progress_epoch = 0
        if self._plan is None:
            self._active_owner_dependencies: dict[str, set[BlockPos]] = {}
            self._fallback_dependencies = set(route.dependencies)
        else:
            self._active_owner_dependencies = {
                owner.owner_id: set(
                    self._plan.dependencies_for_owner(owner.owner_id)
                )
                for owner in self._plan.owners
            }
            self._fallback_dependencies = set()

    @property
    def identity(self) -> ActiveRouteValidationIdentity:
        return ActiveRouteValidationIdentity(
            self.route.world_session,
            self.route.route_id,
            self.route.route_revision,
            self.route.source_request_id,
            self.route.goal_id,
            self.route.goal_revision,
            self.route.planning_generation,
            self.route.work_identity,
            self._current_action_index,
        )

    @property
    def effective_dependencies(self) -> tuple[BlockPos, ...]:
        if self._plan is None:
            return tuple(sorted(self._fallback_dependencies))
        return tuple(sorted({
            position
            for positions in self._active_owner_dependencies.values()
            for position in positions
        }))

    def unaffected(self) -> ActiveRouteValidation:
        return self._validation(
            ActiveRouteValidationDisposition.UNAFFECTED,
            ActiveRouteValidationReason.NO_INTERSECTION,
        )

    def _validation(
        self,
        disposition: ActiveRouteValidationDisposition,
        reason: ActiveRouteValidationReason,
        *,
        affected: tuple[BlockPos, ...] = (),
        refreshed: tuple[BlockPos, ...] = (),
        missing: tuple[BlockPos, ...] = (),
        queries_used: int = 0,
        current_action_affected: bool = True,
    ) -> ActiveRouteValidation:
        return ActiveRouteValidation(
            disposition, reason, self.identity,
            tuple(sorted(set(affected))),
            tuple(sorted(set(refreshed))),
            tuple(sorted(set(missing))),
            queries_used,
            current_action_affected=current_action_affected,
        )

    def prepare_progress(
        self,
        action_index: int,
        evidence: RouteProgressEvidence | None,
        *,
        observation_sequence_id: int,
    ) -> ActiveRouteProgressPlan:
        """Check one progress update without changing proof ownership."""
        if (type(action_index) is not int or action_index < 0
                or type(observation_sequence_id) is not int
                or observation_sequence_id < 0):
            raise ContractViolation("route progress update requires typed indices")
        failure = self._progress_failure
        if self._progress_failure is not None:
            return ActiveRouteProgressPlan(
                self._progress_token, self._progress_epoch, self.identity,
                action_index, observation_sequence_id, evidence, failure, (), None,
            )
        action_count = len(self.route.action_route.actions)
        if (action_index >= action_count
                or action_index > self._current_action_index + 1):
            failure = ActiveRouteValidationReason.PROGRESS_ACTION_INDEX_INVALID
        elif action_index < self._current_action_index:
            failure = ActiveRouteValidationReason.PROGRESS_REWOUND
        if failure is not None:
            return ActiveRouteProgressPlan(
                self._progress_token, self._progress_epoch, self.identity,
                action_index, observation_sequence_id, evidence, failure, (), None,
            )
        if self._plan is None:
            return ActiveRouteProgressPlan(
                self._progress_token, self._progress_epoch, self.identity,
                action_index, observation_sequence_id, evidence, None, (), None,
            )
        action_plans = {
            plan.action_index: plan for plan in self._plan.action_plans
        }
        fixed_routes_by_action = {
            index: {
                owner.fixed_route_id
                for owner in self._plan.owners
                if owner.action_index == index
                and owner.fixed_route_id is not None
            }
            for index in range(len(self.route.action_route.actions))
        }
        leaving_current_action = action_index > self._current_action_index
        current_fixed_routes = fixed_routes_by_action.get(
            self._current_action_index, set()
        )
        if evidence is None:
            if current_fixed_routes:
                failure = ActiveRouteValidationReason.PROGRESS_EVIDENCE_MISSING
        else:
            if type(evidence) is not RouteProgressEvidence:
                raise ContractViolation("route progress evidence must be typed")
            if evidence.observation_sequence_id != observation_sequence_id:
                failure = ActiveRouteValidationReason.PROGRESS_EVIDENCE_STALE
            expected_routes = fixed_routes_by_action.get(
                evidence.action_index, set()
            )
            if (failure is None
                    and (expected_routes != {evidence.fixed_route_id}
                    or evidence.action_index not in {
                        self._current_action_index, action_index,
                    }
                    or (leaving_current_action and current_fixed_routes
                        and evidence.action_index
                            != self._current_action_index))):
                failure = ActiveRouteValidationReason.PROGRESS_IDENTITY_MISMATCH
            prior = self._last_progress.get(evidence.action_index, 0.0)
            if (failure is None
                    and evidence.progress_blocks + 1.0e-9 < prior):
                failure = ActiveRouteValidationReason.PROGRESS_REWOUND
        if failure is not None:
            return ActiveRouteProgressPlan(
                self._progress_token, self._progress_epoch, self.identity,
                action_index, observation_sequence_id, evidence, failure, (), None,
            )

        retired_owner_ids = {
            owner.owner_id for owner in self._plan.owners
            if owner.action_index < action_index
        }
        progress_update = None
        if evidence is not None:
            progress_update = (
                evidence.action_index, float(evidence.progress_blocks),
            )
            action_plan = action_plans.get(evidence.action_index)
            if action_plan is not None:
                for leg in action_plan.legs:
                    if (evidence.progress_blocks + 1.0e-9
                            >= leg.end_progress_blocks):
                        retired_owner_ids.add(leg.owner_ref)
            initial = self._plan.initial_connection
            if (evidence.action_index == 0 and initial is not None
                    and evidence.progress_blocks + 1.0e-9
                        >= initial.retire_after_progress_blocks):
                retired_owner_ids.add(initial.owner_ref)
        return ActiveRouteProgressPlan(
            self._progress_token, self._progress_epoch, self.identity,
            action_index, observation_sequence_id, evidence, None,
            tuple(sorted(retired_owner_ids)), progress_update,
        )

    def can_commit_progress(self, plan: ActiveRouteProgressPlan) -> bool:
        return (
            type(plan) is ActiveRouteProgressPlan
            and plan.tracker_token is self._progress_token
            and plan.tracker_epoch == self._progress_epoch
            and plan.tracker_identity == self.identity
        )

    def commit_progress(
        self, plan: ActiveRouteProgressPlan,
    ) -> ActiveRouteValidation:
        """Apply an exact prepared update once; stale plans never mutate state."""
        if not self.can_commit_progress(plan):
            return self._validation(
                ActiveRouteValidationDisposition.STOP,
                ActiveRouteValidationReason.ROUTE_IDENTITY_CHANGED,
            )
        return self._commit_progress_prechecked(plan)

    def _commit_progress_prechecked(
            self, plan: ActiveRouteProgressPlan) -> ActiveRouteValidation:
        """Apply a plan after its synchronous owner checked the exact epoch."""
        self._progress_epoch += 1
        if plan.failure_reason is not None:
            self._progress_failure = plan.failure_reason
            return self._validation(
                ActiveRouteValidationDisposition.STOP,
                plan.failure_reason,
            )
        for owner_id in plan.retired_owner_ids:
            self._active_owner_dependencies.pop(owner_id, None)
        if plan.progress_update is not None:
            index, progress = plan.progress_update
            self._last_progress[index] = progress
        self._current_action_index = plan.action_index
        return self._validation(
            ActiveRouteValidationDisposition.CONTINUE,
            ActiveRouteValidationReason.PROGRESS_RECORDED,
        )

    def record_progress(
        self,
        action_index: int,
        evidence: RouteProgressEvidence | None,
        *,
        observation_sequence_id: int,
    ) -> ActiveRouteValidation:
        """Compatibility wrapper for ordinary one-step progress updates."""
        plan = self.prepare_progress(
            action_index,
            evidence,
            observation_sequence_id=observation_sequence_id,
        )
        return self.commit_progress(plan)

    def retire_admission_proof(self, evidence: RouteProgressEvidence) -> None:
        """Replace only the initial candidate proof after owned control revalidation.

        Body ownership and the fresh complete lease/release proof are checked by
        the supervisor and RouteControl. Ordinary progress alone cannot retire it.
        """
        if (type(evidence) is not RouteProgressEvidence
                or self._progress_failure is not None
                or self._plan is None
                or evidence.action_index != self._current_action_index
                or evidence.action_index != 0
                or self._last_progress.get(0) != evidence.progress_blocks
                or self.route.action_route.actions[0].fixed_route.route_id
                    != evidence.fixed_route_id):
            raise ContractViolation("admission proof retirement needs committed current progress")
        owner_id = _admission_proof_owner_id(self.route.route_id)
        if owner_id in self._active_owner_dependencies:
            self._active_owner_dependencies.pop(owner_id)
            self._progress_epoch += 1

    def validate(
        self,
        world: WorldView,
        changed_cells: tuple[BlockPos, ...],
        *,
        ground_profile: GroundMotionProfile | None = None,
        ground_modes: GroundModeProfiles | None = None,
        action_index: int | None = None,
        expected_identity: ActiveRouteValidationIdentity | None = None,
        query_cache: WorldQueryCache | None = None,
        budget: RouteValidationBudget | None = None,
    ) -> ActiveRouteValidation:
        """Replay every proof owner for an affected cell, atomically."""
        if type(world) is not WorldView or type(changed_cells) is not tuple:
            raise ContractViolation("route validation requires world and changes")
        if (action_index is not None
                and (type(action_index) is not int or action_index < 0)):
            raise ContractViolation("route validation action index must be typed")
        if (expected_identity is not None
                and type(expected_identity)
                    is not ActiveRouteValidationIdentity):
            raise ContractViolation(
                "route validation expected identity must be typed"
            )
        if (expected_identity is not None
                and expected_identity != self.identity):
            return self._validation(
                ActiveRouteValidationDisposition.STOP,
                ActiveRouteValidationReason.ROUTE_IDENTITY_CHANGED,
            )
        if world.session.value != self.route.world_session:
            return self._validation(
                ActiveRouteValidationDisposition.STOP,
                ActiveRouteValidationReason.ROUTE_IDENTITY_CHANGED,
            )
        if self._progress_failure is not None:
            return self._validation(
                ActiveRouteValidationDisposition.STOP,
                self._progress_failure,
            )
        if (not 0 <= self._current_action_index
                    < len(self.route.action_route.actions)
                or (action_index is not None
                    and action_index != self._current_action_index)):
            return self._validation(
                ActiveRouteValidationDisposition.STOP,
                ActiveRouteValidationReason.PROGRESS_IDENTITY_MISMATCH,
            )
        if not changed_cells:
            return self._validation(
                ActiveRouteValidationDisposition.UNAFFECTED,
                ActiveRouteValidationReason.NO_INTERSECTION,
            )
        effective_dependencies = self.effective_dependencies
        affected_cells = set(changed_cells).intersection(effective_dependencies)
        if not affected_cells:
            return self._validation(
                ActiveRouteValidationDisposition.UNAFFECTED,
                ActiveRouteValidationReason.NO_INTERSECTION,
            )
        affected = tuple(sorted(affected_cells))
        if self._plan is None:
            return self._validation(
                ActiveRouteValidationDisposition.STOP,
                ActiveRouteValidationReason.PLAN_UNAVAILABLE,
                affected=affected,
            )
        owner_refs = tuple(sorted({
            owner_ref
            for owner_ref, dependencies in self._active_owner_dependencies.items()
            if affected_cells.intersection(dependencies)
        }))
        owners = {owner.owner_id: owner for owner in self._plan.owners}
        if not owner_refs or any(owner_ref not in owners for owner_ref in owner_refs):
            return self._validation(
                ActiveRouteValidationDisposition.STOP,
                ActiveRouteValidationReason.OWNER_REFERENCE_INVALID,
                affected=affected,
            )
        replay_owners: dict[str, list[DependencyOwner]] = {}
        stop_reason = None
        missing_cells: tuple[BlockPos, ...] = ()
        current_action_affected = False

        def record_stop(
            reason: ActiveRouteValidationReason,
            failed_owners: tuple[DependencyOwner, ...] | list[DependencyOwner],
            missing: tuple[BlockPos, ...] = (),
        ) -> None:
            nonlocal stop_reason, missing_cells, current_action_affected
            if stop_reason is None:
                stop_reason = reason
                missing_cells = missing
            current_action_affected |= any(
                owner.action_index is None or owner.action_index <= self._current_action_index
                for owner in failed_owners
            )

        for owner_ref in owner_refs:
            owner = owners[owner_ref]
            if owner.kind is DependencyOwnerKind.STRICT_ACTION:
                action = self.route.action_route.actions[owner.action_index]
                owner_changes = self._active_owner_dependencies[owner_ref].intersection(affected_cells)
                if not action_spec(action).preserves_changed_dependencies(action, world, owner_changes):
                    record_stop(ActiveRouteValidationReason.STRICT_OWNER_CHANGED, (owner,))
            elif owner.kind is DependencyOwnerKind.NON_RECIPE:
                record_stop(ActiveRouteValidationReason.NON_RECIPE_OWNER_CHANGED, (owner,))
            elif owner.recipe_ref is None:
                return self._validation(
                    ActiveRouteValidationDisposition.STOP,
                    ActiveRouteValidationReason.OWNER_REFERENCE_INVALID,
                    affected=affected,
                )
            else:
                replay_owners.setdefault(owner.recipe_ref, []).append(owner)
        if not replay_owners and stop_reason is None:
            return self.unaffected()
        recipe_refs = tuple(sorted(replay_owners))
        region_queries = sum(self._plan.recipe(ref).query_kind is WalkValidationQueryKind.STANDABLE_REGION
                             for ref in recipe_refs)
        if len(recipe_refs) > 2 + min(1, region_queries):
            return self._validation(
                ActiveRouteValidationDisposition.STOP,
                ActiveRouteValidationReason.QUERY_LIMIT_EXCEEDED,
                affected=affected,
            )
        if budget is None:
            budget = RouteValidationBudget()
        if type(budget) is not RouteValidationBudget:
            raise ContractViolation("route validation budget must be typed")
        if query_cache is None:
            query_cache = WorldQueryCache(world)
        if (type(query_cache) is not WorldQueryCache
                or query_cache.world is not world):
            raise ContractViolation("route validation cache belongs to another world")
        if ground_modes is not None and type(ground_modes) is not GroundModeProfiles:
            raise ContractViolation("route validation ground modes must be typed")
        available_profiles = (() if ground_profile is None else (ground_profile,))
        if ground_modes is not None:
            available_profiles += tuple(mode.motion for mode in ground_modes.modes.values())
        updates: dict[str, tuple[BlockPos, ...]] = {}
        before_queries = budget.queries_used
        status_reason = {
            QueryStatus.NEEDS_INFORMATION:
                ActiveRouteValidationReason.NEEDS_INFORMATION,
            QueryStatus.BLOCKED: ActiveRouteValidationReason.BLOCKED,
            QueryStatus.UNSUPPORTED: ActiveRouteValidationReason.UNSUPPORTED,
        }
        for recipe_ref in recipe_refs:
            recipe = self._plan.recipe(recipe_ref)
            selected_profile = next((profile for profile in available_profiles
                                     if profile == recipe.ground_profile), None)
            if (selected_profile is None
                    or GroundCapabilityIdentity.from_profile(selected_profile)
                        != recipe.capability):
                record_stop(
                    ActiveRouteValidationReason.CAPABILITY_IDENTITY_CHANGED,
                    replay_owners[recipe_ref],
                )
                current_action_affected = True
                continue
            if not budget.consume():
                return self._validation(
                    ActiveRouteValidationDisposition.STOP,
                    ActiveRouteValidationReason.QUERY_LIMIT_EXCEEDED,
                    affected=affected,
                    queries_used=budget.queries_used - before_queries,
                )
            status, dependencies = replay_walk_validation_recipe(
                recipe, world, query_cache=query_cache,
            )
            if status is not QueryStatus.FEASIBLE:
                record_stop(
                    status_reason[status], replay_owners[recipe_ref],
                    dependencies if status is QueryStatus.NEEDS_INFORMATION else (),
                )
                continue
            for owner in replay_owners[recipe_ref]:
                updates[owner.owner_id] = dependencies
        if stop_reason is not None:
            return self._validation(
                ActiveRouteValidationDisposition.STOP, stop_reason,
                affected=affected, missing=missing_cells,
                queries_used=budget.queries_used - before_queries,
                current_action_affected=current_action_affected,
            )
        refreshed: set[BlockPos] = set()
        for owner_ref, dependencies in updates.items():
            prior = self._active_owner_dependencies[owner_ref]
            current = set(dependencies)
            refreshed.update(prior.symmetric_difference(current))
            self._active_owner_dependencies[owner_ref] = current
        return self._validation(
            ActiveRouteValidationDisposition.CONTINUE,
            ActiveRouteValidationReason.REVALIDATED,
            affected=affected,
            refreshed=tuple(sorted(refreshed)),
            queries_used=budget.queries_used - before_queries,
        )

    def apply_changes(self, changed_cells: tuple[BlockPos,...]) -> None:
        if type(changed_cells) is not tuple:
            raise ContractViolation("route tracker changes must be immutable")
        if self.candidate is None:
            raise ContractViolation("legacy corridor changes require a source candidate")
        dependencies = set(self.candidate.dependencies) | set(self.route.dependencies)
        self._invalidated.update(cell for cell in changed_cells if cell in dependencies)

    def update(self, progress_blocks: float) -> CorridorUpdate:
        if (type(progress_blocks) not in (int,float)
                or not math.isfinite(float(progress_blocks)) or progress_blocks<0):
            raise ContractViolation("route progress must be finite and nonnegative")
        if self.candidate is None or self._route_start_index is None:
            raise ContractViolation("legacy corridor update requires a source candidate")
        remaining_connection=max(
            0.0,self.route.connection_length_blocks-progress_blocks,
        )
        graph_progress=max(0.0,progress_blocks-self.route.connection_length_blocks)
        path = self.candidate.path[self._route_start_index:]
        segments = self.candidate.segments[self._route_start_index:]
        positions = [node.position for node in path]
        lengths=[0.0]
        for first,second in zip(positions,positions[1:]):
            lengths.append(lengths[-1]+math.dist(first,second))
        final = self.route.action_route.actions[-1] if self.route.action_route is not None else None
        terminal_length = (None if final is None else
            ACTION_REGISTRY.for_type(type(final)).terminal_path_length_override(
                final, self.route.fixed_route_length_blocks, self.route.connection_length_blocks))
        if terminal_length is not None and len(lengths) >= 2:
            # The final graph interval includes the actual terminal tail.
            # A retained centre-then-target connection is longer than a direct
            # chord; substituting only the endpoint loses that distinction.
            lengths[-1] = max(lengths[-2],
                terminal_length)
        start=0
        while start+1<len(lengths) and lengths[start+1]<=graph_progress+1e-9:
            start+=1
        nodes=[path[start]];corridor_segments=[];length=0.0
        for index,(edge,node) in enumerate(zip(segments[start:],path[start+1:]),start):
            segment_length=lengths[index+1]-lengths[index]
            if (corridor_segments and remaining_connection+length+segment_length
                    > self.maximum_corridor_blocks):break
            corridor_segments.append(edge);nodes.append(node);length+=segment_length
        dependencies=tuple(sorted(
            {cell for node in nodes for cell in node.dependencies}
            | {cell for edge in corridor_segments for cell in edge.dependencies}
            | (set(self.route.connection_dependencies)
               if remaining_connection>1e-9 else set())
            | (set(self.route.action_route.actions[-1].dependencies)
               if nodes[-1].node_id == self.candidate.path[-1].node_id else set())
        ))
        corridor=ExecutableCorridor(tuple(node.node_id for node in nodes),dependencies,
                                    remaining_connection+length,nodes[-1].node_id)
        route = replace(self.route, corridor=corridor)
        self.route=route
        if self._invalidated.intersection(dependencies):
            return CorridorUpdate(CorridorStatus.BLOCKED_BY_CHANGE,route,
                                  "active_corridor_dependency_changed")
        return CorridorUpdate(CorridorStatus.READY,route,"active_corridor_ready")
