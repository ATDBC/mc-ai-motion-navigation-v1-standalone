"""Action facts only; no task identities, retries, or body ownership state."""
from __future__ import annotations
from dataclasses import field, dataclass
from enum import StrEnum
from typing import Callable, Protocol, TYPE_CHECKING, runtime_checkable

from mc2p.contracts.action_v1 import LookV1, MovementV1, SafeDefaultV1
from mc2p.contracts.common import ContractViolation
from mc2p.motion_nav.fixed_route import GroundHandoffDisposition, GroundHandoffTarget
from mc2p.motion_nav.motion_solver import AirTransitionCommandTemplate, LandingRegion
from mc2p.motion_nav.actions.profiles import ActionProfiles
if TYPE_CHECKING:
    from mc2p.motion_nav.goal_motion import GoalMotion, GoalMotionSprintState
    from mc2p.motion_nav.action_route import ActionRoute
    from mc2p.motion_nav.body_control import StopCause, BodyControlPhase
    from mc2p.motion_nav.ground_modes import GroundModeProfile, GroundModeProfiles
    from mc2p.motion_nav.ground_motion import GroundMotionProfile
    from mc2p.motion_nav.ground_traversal import GroundTraversalPlan
    from mc2p.motion_nav.fixed_route import FixedRoute
    from mc2p.motion_nav.known_map_planner import SurfaceNode
    from mc2p.motion_nav.motion_risk import TaskDamageBudget
    from mc2p.motion_nav.movement_transition import MovementMode, MovementTransition
    from mc2p.motion_nav.support_surfaces import SurfaceNodeId
    from mc2p.motion_nav.fixed_route import FixedRouteConfig
    from mc2p.motion_nav.motion_candidate import AdmittedMotionCandidate
    from mc2p.motion_nav.motion_solver import AirTransitionSolverPolicy
    from mc2p.motion_nav.online_motion import InputApplicationLedger, StateAnchor
    from mc2p.motion_nav.physics_types import PhysicsState
    from mc2p.motion_nav.route_validation import RouteProgressEvidence
    from mc2p.motion_nav.runtime_adapter import NavigationFrame
    from mc2p.motion_nav.safety import GroundMaterialProof
    from mc2p.motion_nav.action_requirements import ActionPreconditionResult
    from mc2p.motion_nav.segment_entry import SegmentEntryWindow
    from mc2p.motion_nav.movement_transition import MovementStateClass
    from mc2p.motion_nav.world_model import BlockPos, WorldView


class BodyCommitment(StrEnum):
    GROUND = 'ground'
    TRANSITION = 'transition'


class SolveTiming(StrEnum):
    SYNC_TAKEOFF = 'sync_takeoff'
    BACKGROUND = 'background'


class AirTemplateOrder(StrEnum):
    CONFIGURED = 'configured'
    FORWARD_FIRST = 'forward_first'
    WALK_OFF_FIRST = 'walk_off_first'
    CONTINUATION = 'continuation'


class ExecutionMode(StrEnum):
    PYTHON_PER_TICK = 'python_per_tick'


class DependencyValidation(StrEnum):
    CORRIDOR_SEGMENTS = 'corridor_segments'
    STRICT_ACTION = 'strict_action'


class ActionRouteState(StrEnum):
    IDLE = "idle"
    RUNNING = "running"
    CANCELLING = "cancelling"
    COMPLETE = "complete"
    CANCELLED = "cancelled"
    FAILED = "failed"
    BLOCKED = "blocked"
    NEEDS_INFORMATION = "needs_information"
    UNSUPPORTED = "unsupported"
    INPUT_LOST = "input_lost"
    NEEDS_REPLAN = "needs_replan"


@dataclass(frozen=True, slots=True)
class ControllerFactoryContext:
    route: ActionRoute
    action_index: int
    frame: NavigationFrame | None
    ground_profile: GroundMotionProfile
    action_profiles: ActionProfiles
    ground_modes: GroundModeProfiles | None
    verified_motion: dict[int, AdmittedMotionCandidate]
    required_verified_motion: frozenset[int]
    air_transition_policies: dict[str, AirTransitionSolverPolicy]
    goal_motion: GoalMotion | None = None
    goal_motion_sprint_state: GoalMotionSprintState | None = None


@dataclass(frozen=True, slots=True)
class ControllerTickContext:
    action: object
    action_index: int
    frame: NavigationFrame
    input_confirmed: bool
    state_anchor: StateAnchor | None
    input_ledger: InputApplicationLedger | None
    cancel_requested: bool
    stop_cause: StopCause | None
    movement_yaw_radians: float | None
    next_action: object | None
    verified_candidate: AdmittedMotionCandidate | None
    verified_successor: AdmittedMotionCandidate | None
    pending_action_boundary_index: int | None
    ground_profile: GroundMotionProfile
    remaining_damage_points: float = 0.0
    preferred_supports: frozenset[BlockPos] = frozenset()


@dataclass(frozen=True, slots=True)
class ControllerTickResult:
    state: ActionRouteState | None = None
    movement: MovementV1 = MovementV1()
    input_lease_ticks: int = 1
    reason: str = ''
    missing_cells: tuple[BlockPos, ...] = ()
    look: LookV1 | None = None
    submit_input: bool = True
    verified_command_index: int | None = None
    expected_movement_tick: int | None = None
    latest_movement_tick: int | None = None
    safe_default: SafeDefaultV1 | None = field(default=None, kw_only=True)
    preloaded_end_tick: int | None = field(default=None, kw_only=True)
    ground_handoff_disposition: GroundHandoffDisposition = GroundHandoffDisposition.NOT_REQUESTED
    route_progress_evidence: RouteProgressEvidence | None = None
    material_proof: GroundMaterialProof | None = field(default=None, kw_only=True)
    advance: bool = False
    advance_yaw_radians: float | None = None
    completed_after_input_loss: bool = False
    retain_previous: bool = False
    body_phase: BodyControlPhase | None = None
    goal_motion_error_blocks: float | None = None
    goal_motion_neutral: bool = False
    goal_motion_endpoint_wait: bool = False
    goal_motion_endpoint_wait_reason: str | None = None
    goal_motion_candidate_scores: tuple[dict, ...] = ()
    goal_motion_candidates_validated: int = 0
    goal_motion_expired: bool = False
    goal_motion_desired_mode: str = 'walk'
    goal_motion_actual_sprinting: bool = False
    goal_motion_sprint_available: bool = False
    goal_motion_sprint_change_reason: str | None = None
    goal_motion_sprint_changed: bool = False
    goal_motion_sprint_endpoint_veto: bool = False
    goal_motion_formal_rollouts: int = 0
    goal_motion_frame_kind: str = 'ordinary'


@runtime_checkable
class ActionController(Protocol):
    def predicted_exit_state(self) -> PhysicsState | None: ...
    def entry_state(self) -> PhysicsState | None: ...
    def predicted_exit_hold_input(self) -> object | None: ...
    def has_started(self) -> bool: ...
    def can_start_from(self, anchor: StateAnchor) -> bool | None: ...
    def discard_unstarted_proof(self) -> bool: ...
    def can_reprepare_grounded(self, frame: NavigationFrame, required: bool) -> bool: ...
    def retain_landing_after_input_loss(self, anchor: StateAnchor) -> bool: ...
    def requires_safe_handoff(self, transition: bool) -> bool: ...
    def register_submission(self, command_index: int, *, control_sequence: int,
                            requested_movement_tick: int,
                            requested_latest_movement_tick: int | None = None) -> None: ...
    def request_cancel(self) -> None: ...
    def stop_protection(self, frame: NavigationFrame, anchor: StateAnchor | None,
                        cause: StopCause) -> ControllerTickResult: ...
    def set_handoff_target(self, target: GroundHandoffTarget | None) -> None: ...
    def decide_tick(self, context: ControllerTickContext) -> ControllerTickResult: ...




@dataclass(frozen=True, slots=True)
class HandoffEntryLimits:
    endpoint_tolerance_blocks: float | None
    stopped_speed_blocks_per_second: float | None
    moving_speed_blocks_per_second: float | None


@dataclass(frozen=True, slots=True)
class StopHold:
    same_frame_protection: bool
    information_movement: MovementV1 | None
    dependency_movement: MovementV1 | None


@dataclass(frozen=True, slots=True)
class EntryObservationContext:
    frame: NavigationFrame | None
    require_landing_sight: bool = False


@dataclass(frozen=True, slots=True)
class EntryObservation:
    landing_cell: BlockPos
    dependencies: tuple[BlockPos, ...]
    entry_window: SegmentEntryWindow | None
    recheck_started_action: bool
    can_begin_acquisition: bool
    needs_acquisition_before_solve: bool


@dataclass(frozen=True, slots=True)
class SolveGeometry:
    direction: tuple[int, int] | None
    landing: LandingRegion | None
    start: tuple[float, float, float]
    maximum_ticks: int


@dataclass(frozen=True, slots=True)
class EdgeExpansionContext:
    world: WorldView
    ground_profile: GroundMotionProfile
    action_profiles: ActionProfiles
    ground_mode_profile: GroundModeProfile | None
    damage_budget: TaskDamageBudget
    body_height: float
    column: Callable
    column_status: dict[tuple[int, int], object]
    nodes: dict[SurfaceNodeId, SurfaceNode]
    remember_status: Callable
    record_blockers: Callable
    surface_walk_query: Callable
    walk_transition: Callable
    step_transition: Callable
    jump_transition: Callable
    air_transition: Callable
    action_entry_window: Callable
    controlled_drop_entry_window: Callable
    provisional_direct_drop_query: Callable
    surface_edge_cost_ticks: Callable
    planning_tick_seconds: float


@dataclass(frozen=True, slots=True)
class EdgeToSegmentContext:
    previous: SurfaceNode | None = None
    next_node: SurfaceNode | None = None
    entry_window: Callable | None = None
    fixed_route: FixedRoute | None = None
    node_ids: tuple[SurfaceNodeId, ...] = ()
    dependencies: tuple[BlockPos, ...] = ()
    transition: MovementTransition | None = None
    traversal_plan: GroundTraversalPlan | None = None


def _reject_changed_dependencies(action: object, world: WorldView,
                                 positions: set[BlockPos]) -> bool:
    return False


@dataclass(frozen=True, slots=True)
class ActionSpec:
    load_profile: Callable
    dependency_validation: DependencyValidation
    owns_segmented_validation_plan: bool
    can_attach_completion_contract: Callable[[object], bool]
    allows_completion_execution: Callable
    allows_goal_tail_continuation: Callable[[MovementMode], bool]
    previews_successor_landing: bool
    build_edges: Callable
    # Historical singular name; every capability now returns all its variants.
    edge_profile: Callable[[EdgeExpansionContext], tuple[object, ...]]
    edge_generation_order: int
    edge_source_modes: frozenset[MovementMode]
    search_offsets: Callable[[tuple[object, ...]], tuple[tuple[int, int], ...]]
    edge_to_segment: Callable
    merges_consecutive_edges: bool
    forms_ground_traversal_run: bool
    promote_consecutive_edges: Callable
    validate_profile_geometry: Callable
    execution_mode: ExecutionMode
    create_controller: Callable[[ControllerFactoryContext], ActionController | None]
    accepts_route_look_binding: Callable[[object], bool]
    tracking_activity: bool
    kind_name: str
    edge_type: type
    segment_end_position: Callable[[object], tuple[float, float, float]]
    following_motion_base_position: Callable[[object], tuple[float, float, float]]
    segment_path_length: Callable[[object], float]
    edge_route_profile_id: Callable[[object], str | None]
    edge_identity_profile_id: Callable[[object], str | None]
    progress_fingerprint: Callable[[object], str]
    initial_connection_fixed_route_id: Callable[[object], str | None]
    terminal_path_length_override: Callable[[object, float, float], float | None]
    segment_type: type
    body_commitment: BodyCommitment
    requires_verified_motion: bool
    expected_damage_points: Callable[[object], float]
    stop_hold: StopHold
    solve_timing: SolveTiming | None
    sync_takeoff_templates: tuple[AirTransitionCommandTemplate, ...] | None
    solve_kind: str | None
    solve_geometry: Callable | None
    maximum_start_ticks: int
    minimum_prewarm_prefix_ticks: int
    maximum_solve_candidates: int
    requires_observed_takeoff: bool
    allows_horizontal_collision: bool
    allows_successor_prewarm: bool
    checks_precomputed_kind_and_budget: bool
    following_fixed_route: Callable
    solve_damage_budget: Callable
    solve_policy: Callable
    template_order: AirTemplateOrder
    landing_height_matches: Callable[[float], bool]
    unsupported_solve_relation_reason: str
    permits_rejected_candidate_replay: Callable
    entry_limits: Callable[[object, ControllerFactoryContext, FixedRouteConfig,
                            GroundMotionProfile], HandoffEntryLimits | None]
    entry_poses: frozenset[tuple[str, bool | None]]
    requires_sprint_food: bool
    checks_entry_velocity_direction: bool
    allows_wall_contact_while_preparing: bool
    can_settle_on_ground_before_start: bool
    accepts_moving_handoff: Callable[[object], bool]
    route_entry_window: Callable[[object], tuple[SegmentEntryWindow | None,
                                               MovementStateClass | None]]
    may_start_from_own_entry_window: bool
    ground_continuation: Callable
    may_continue_during_direct: Callable[[object, bool], bool]
    allows_forward_route_entry: Callable[[object], bool]
    edge_requires_ground_traversal_proof: Callable[[object], bool]
    requires_height_traversal_proof: Callable[[object], bool]
    accepts_ground_continuation: Callable[[object], bool]
    completed: Callable[[object, NavigationFrame], bool]
    entry_observation: Callable
    precondition: Callable[..., ActionPreconditionResult]
    tracks_damage: bool
    damage_committed: Callable
    preserves_changed_dependencies: Callable[
        [object, WorldView, set[BlockPos]], bool
    ] = _reject_changed_dependencies
    entry_lookahead_blocks: float | None = None
    allows_stable_landing_fallback: bool = False

    def __post_init__(self) -> None:
        if type(self.allows_stable_landing_fallback) is not bool:
            raise ContractViolation("stable landing fallback capability must be boolean")

    @property
    def needs_solving(self) -> bool:
        return self.solve_timing is not None

    @property
    def needs_background_solving(self) -> bool:
        return self.solve_timing is SolveTiming.BACKGROUND
