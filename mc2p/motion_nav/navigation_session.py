"""Online owner for planning, route admission and route execution.

The session never advances a backend. It turns the newest navigation frame
into an ordered control-frame proposal and keeps asynchronous results bound to
the request and goal revision that produced them.
"""
from __future__ import annotations

from mc2p.motion_nav.actions.profiles import ActionProfiles
from mc2p.motion_nav.action_route import WalkSegment

from mc2p.motion_nav.actions.registry import ACTION_REGISTRY, action_spec
from mc2p.motion_nav.actions.walk import extends_ordinary_input_lease, is_ordinary_walk_segment
from mc2p.motion_nav.actions.contracts import BodyCommitment, EntryObservation
from mc2p.motion_nav.actions.contracts import EntryObservationContext
from mc2p.motion_nav.action_preconditions import select_current_boundary, select_upcoming_boundary

from dataclasses import dataclass, replace
from enum import StrEnum
import math
from pathlib import Path
import time
from typing import Callable, Literal, Protocol, runtime_checkable

from mc2p.contracts.action import ActionPriorityV0
from mc2p.contracts.action_v1 import (
    ActionIntentV1, LookV1, MovementV1,
)
from mc2p.contracts.common import ContractViolation, FieldStatusV0, require_identifier
from mc2p.contracts.intent_source import (
    ControlFrameEventV1,
    ControlFrameProposalV1,
    IntentSourceV1,
    OrderedIntentV1,
    ordered_intent_id,
)
from mc2p.contracts.observation_request_v3 import (
    ObservationRequestV3, merge_observation_requests,
)
from mc2p.contracts.observation_v3 import ObservationSnapshotV3
from mc2p.motion_nav.action_route_executor import (
    ActionRouteDecision,
    ActionRouteExecutor,
    ActionRouteState,
    decision_input_window,
)
from mc2p.motion_nav.action_preconditions import (
    AcquisitionGrant,
    ActionPreconditionReason,
    ActionPreconditionResult,
    ActionPreconditionStatus,
    check_action_precondition,
)
from mc2p.motion_nav.block_motion_traits import default_block_motion_catalog
from mc2p.motion_nav.environment_identity import load_frozen_environment
from mc2p.motion_nav.execution_supervisor import (
    BodyFrameAdvance, BodyFrameResult, BodyRouteValidation, BodySelectionKind,
    ExecutionSupervisor, RouteControl,
)
from mc2p.motion_nav.route_validation import (
    ActiveRouteValidationDisposition,
    GroundCapabilityIdentity,
)
from mc2p.motion_nav.body_control import BodyControlActivity
from mc2p.motion_nav.body_state import classify_body_state
from mc2p.motion_nav.body_control import (
    BodyControlProgress, BodyControlPhase, HandoffDisposition, HandoffEvidence, StopCause,
)
from mc2p.motion_nav.goal_observation import (
    ObservedGoal, ObservedGoalStatus, evaluate_observed_goal,
)
from mc2p.motion_nav.goal_reach_policy import GoalReachPolicy
from mc2p.motion_nav.goal_motion import GoalMotion, GoalMotionRefreshStatus
from mc2p.motion_nav.goal_planning_policy import GoalPlanningPolicy
from mc2p.motion_nav.exploration_route import RouteProjection, StrictAdviceLeg
from mc2p.motion_nav.ground_navigation import (
    GroundNavigation, GroundRouteAdvice, GroundRouteProgress, ground_proof_window,
)
from mc2p.motion_nav.geometry import QueryStatus, query_support
from mc2p.motion_nav.ground_modes import GroundModeProfiles, NavigationUrgency, observed_ground_mode
from mc2p.motion_nav.fixed_route import (
    FixedRoute, FixedRouteConfig, FixedRouteController, SyncTakeoffApproachState,
    flat_knockback_landing_cells, observed_knockback_physics_state,
)
from mc2p.motion_nav.ground_modes import load_ground_mode_profiles
from mc2p.motion_nav.ground_motion import GroundMotionProfile
from mc2p.motion_nav.route_risk import (
    RouteRiskDisposition, RouteRiskHook, RouteRiskInput, RouteRiskPolicy,
    RouteRiskSignal, RouteRiskVerdict, RouteRiskUnsupported, admission_preview,
    complete_route_geometry, execution_preview,
)
from mc2p.motion_nav.recovery import recovery_tick_input, recovery_route_supports
from mc2p.motion_nav.landing_edge_probe import (
    DIRECT_DROP_EDGE_PROBE_MAX_FRAMES,
    LandingEdgeProbe,
    LandingEdgeProbeState,
    information_probe_movement,
)
from mc2p.motion_nav.landing_evidence import (
    DIRECT_DROP_EVIDENCE_DISTANCE_BLOCKS,
    direct_drop_visual_evidence_sufficient,
)
from mc2p.motion_nav.known_map_planner import (
    KnownMapBounds, KnownMapSnapshot,
    SurfacePlanningRequest,
    SurfaceSearchNeed, surface_search_need,
)
from mc2p.motion_nav.bridge_planner import (
    BridgeInteractionPlan, BridgePlacementPolicy,
)
from mc2p.motion_nav.terrain_change_planner import (
    TerrainChangePlan, TerrainChangePolicy, TerrainLedger, normalize_terrain_change_policy,
)
from mc2p.motion_nav.motion_coordination import MotionRouteCoordinator, MotionTerminalFailureKind
from mc2p.motion_nav.async_work import AsyncComputationScope, AsyncWorkKind, ComputationInvalidationCause
from mc2p.motion_nav.motion_worker import (
    MotionResultInbox, MotionSolverWorker, MotionWorkerPort,
)
from mc2p.motion_nav.prepared_motion import (
    MotionCloseReport,
)
from mc2p.motion_nav.motion_risk import (
    RiskActionRecord, RiskActionState, RiskCommitEvidence, RiskCommitKind,
    RiskReleaseEvidence, RiskReservationStatus, RiskSubmissionStatus,
    TaskDamageBudget,
    TaskRiskLedger,
)
from mc2p.motion_nav.retry_ledger import (
    REOPENABLE_PERSISTENT_LIMIT_STATUSES,
    ProgressEvidence, ProgressKind, RecoveryBudgetKind,
    RecoveryBudgetPolicy, RecoveryIdentity, RecoveryLimitStatus, RetryCause, RetryLedger,
    RetryLedgerCapacityExceeded, WaitPolicy, WaitVerdict,
    TaskDemandState,
)
from mc2p.motion_nav.movement_transition import (
    GoalState, MovementMode, ResourceState,
)
from mc2p.motion_nav.online_motion import (
    InputApplicationLedger, InputResponsibilityDisposition, StateAnchor,
    assess_input_responsibility,
)
from mc2p.motion_nav.motion_residual import (
    MotionResidualResult, MotionResidualStatus, MotionResidualTracker,
)
from mc2p.motion_nav.navigation_checkpoints import NavigationCheckpoints, NavigationCheckpointSnapshot
from mc2p.motion_nav.navigation_owners import (
    GoalRequestLedger,
    InformationAcquisitionState,
    information_look_for_missing_cells,
    PendingGoalRevision,
    RouteAdviceDestination,
)
from mc2p.motion_nav.navigation_lifecycle import (
    NavigationLifecycle,
    NavigationSessionEvent,
    NavigationSessionState,
    NavigationTransitionAction,
    SessionEventPolicy,
)
from mc2p.motion_nav.route_docking import CONNECTION_FALLBACK_MAX_BLOCKS
from mc2p.motion_nav.navigation_handoff import (
    HandoffDestination, NavigationHandoffCoordinator, RecoveryActivityPermit,
    ProbeHandoffAction, ProbeHandoffResolution,
)
from mc2p.motion_nav.probe_body_controller import ProbeOutcome
from mc2p.motion_nav.planner_worker import PlannerWorker, PlannerWorkerPort
from mc2p.motion_nav.planning_coordinator import (
    InformationOutcome,
    PlanningAttemptPermit,
    PlanningAttemptPermitKind,
    PlanningRetryTrigger,
    PlanningCapabilities,
    PlanningCoordinator,
    PlanningFailure,
    PlanningStartRefusal,
    PlanningUpdate, PlanningUpdateKind,
)
from mc2p.motion_nav.route_admission import (
    ActiveRoute,
    AdmissionReason,
    AdmissionStatus,
    RouteAdmitter,
)
from mc2p.motion_nav.runtime_adapter import (
    NavigationFrame,
    NavigationObservationAdapter,
    world_session_from_observation,
)
from mc2p.motion_nav.safety import (

    released_ground_tail,
)
from mc2p.motion_nav.support_surfaces import (
    SupportSurface, SurfaceNodeId, query_support_surfaces, surface_for_body, standable_point_in_region,
    standable_region_in_goal,
)
from mc2p.motion_nav.thin_snow import thin_snow_ground_view
from mc2p.motion_nav.world_model import Aabb, BlockPos, CellKnowledge, WorldQueryCache, WorldSessionId, WorldView
from mc2p.motion_nav.world_interaction import (
    MiningToolPolicy, RequiredBlockMining, spendable_placement_blocks,
    summarize_hotbar_mining_tools,
)


_INFORMATION_WAIT_LIMIT_FRAMES = 40
_INFORMATION_WAIT_LIMIT_NS = 2_000_000_000


@dataclass(frozen=True, slots=True)
class NavigationResourceCloseReportV1:
    live_workers: int
    live_receivers: int
    live_queue_feeders: int
    open_handles: int
    unexpected_feeder_errors: int
    timed_out: bool

    @property
    def resources_closed(self) -> bool:
        return not any((
            self.live_workers, self.live_receivers,
            self.live_queue_feeders,
            self.open_handles, self.unexpected_feeder_errors,
            self.timed_out,
        ))


class ExternalMotionReentryStatus(StrEnum):
    CONTINUE_NAVIGATION = "continue_navigation"
    REQUIRES_BODY_RECOVERY = "requires_body_recovery"


@dataclass(frozen=True, slots=True)
class ExternalMotionReentryDecision:
    status: ExternalMotionReentryStatus
    reason: str

    def __post_init__(self) -> None:
        if type(self.status) is not ExternalMotionReentryStatus:
            raise ContractViolation("external-motion reentry status must be typed")
        require_identifier(self.reason, "external-motion reentry reason")


@dataclass(frozen=True, slots=True)
class FlatKnockbackOutcome:
    observation_sequence_id: int
    movement_tick_id: int | None
    resume_mode: Literal["same_route", "direct_rejoin", "reanchored_route"] | None
    rejection: str | None = None


@dataclass(frozen=True, slots=True)
class NavigationSessionProfiles:
    ground: GroundMotionProfile
    action_profiles: ActionProfiles
    ground_modes: GroundModeProfiles | None = None

    def __post_init__(self) -> None:
        if type(self.ground) is not GroundMotionProfile or type(self.action_profiles) is not ActionProfiles:
            raise ContractViolation("navigation requires calibrated ground and capability profiles")
        if self.ground_modes is not None and type(self.ground_modes) is not GroundModeProfiles:
            raise ContractViolation("navigation ground modes must be typed")

    @classmethod
    def load(cls, config_root: Path) -> "NavigationSessionProfiles":
        """Load the one frozen Java 1.21 profile set used by formal sessions."""
        if not isinstance(config_root, Path):
            raise ContractViolation("navigation profile root must be a Path")
        environment = load_frozen_environment(config_root / "environment-v1.json")
        catalog = default_block_motion_catalog()
        modes = load_ground_mode_profiles(
            config_root / "ground-modes-b08-v1.json",
            environment=environment,
            catalog=catalog,
        )
        from mc2p.motion_nav.actions.registry import ACTION_REGISTRY
        return cls(
            ground=modes.require(MovementMode.WALK).motion,
            action_profiles=ActionProfiles({spec.kind_name: spec.load_profile(config_root, environment, catalog)
                                            for spec in ACTION_REGISTRY.specs}),
            ground_modes=modes,
        )


@dataclass(frozen=True, slots=True)
class NavigationSessionReport:
    session_id: str
    state: NavigationSessionState
    reason: str
    goal_id: str | None
    goal_revision: int | None
    request_id: str | None
    planning_generation: int
    route_id: str | None
    action_index: int | None
    missing_cells: tuple[BlockPos, ...]
    terminal: bool
    required_interaction_id: str | None = None
    schema_version: str = "mc2p.navigation-session-report.v1"
    planning_deadline_monotonic_ns: int | None = None
    reach_policy: GoalReachPolicy = GoalReachPolicy.COMPLETE_ON_REACH
    observed_goal_status: ObservedGoalStatus | None = None
    planning_policy: GoalPlanningPolicy = GoalPlanningPolicy.BACKGROUND_PLANNER
    failure_cause: StopCause | None = None
    urgency: NavigationUrgency = NavigationUrgency.DEFAULT


@dataclass(frozen=True, slots=True)
class NavigationDiagnostics:
    """Read-only facts for checking the formal navigation path each tick."""

    state: NavigationSessionState
    controller_ids: tuple[str, ...]
    controller_phase: str | None
    action_kind: str | None
    action_index: int | None
    request_generation: int | None
    goal_revision: int | None
    route_id: str | None
    source_bound: bool
    pending_goal_revision: int | None
    last_decision_state: str | None
    handoff_reason: str | None
    damage_limit: float
    damage_spent: float
    replan_attempts: int
    information_wait_frames: int
    reason: str
    handoff: HandoffEvidence | None = None
    incumbent_route_id: str | None = None
    pending_route_id: str | None = None
    retry_round_failures: int = 0
    retry_total_failures: int = 0
    retry_pending_attempt_id: str | None = None
    retry_progress_capacity_exhausted: bool = False
    risk_actions: tuple[RiskActionRecord, ...] = ()
    risk_available_points: float = 0.0
    risk_policy_revision: int = 0
    risk_submission_capacity_exhausted: bool = False
    retry_last_failure_attempt_id: str | None = None
    retry_cause_counts: tuple[tuple[RetryCause, int], ...] = ()
    retry_progress_version: int = 0
    retry_progress_evidence: ProgressEvidence | None = None
    recovery_wait_status: WaitVerdict | None = None
    recovery_wait_capacity_exhausted: bool = False
    retry_approved_round: int = 0
    retry_approved_total: int = 0
    retry_approved_cause_counts: tuple[tuple[RetryCause, int], ...] = ()
    support_fraction: float | None = None
    transition_count: int = 0
    illegal_transition_count: int = 0
    body_control_progress: BodyControlProgress | None = None
    active_waits: tuple[tuple[str, str], ...] = ()
    planning_work_owned: bool = False
    planning_work_identity_valid: bool = True
    planning_permit_identity_valid: bool = True
    planning_information_identity_valid: bool = True
    body_control_activities: tuple[BodyControlActivity, ...] = ()
    recovery_budget_kind: RecoveryBudgetKind | None = None
    recovery_maximum_starts: int = 0
    recovery_window_starts: int = 0
    recovery_total_starts: int = 0
    recovery_limit_status: RecoveryLimitStatus | None = None
    recovery_limit_window_starts: int | None = None
    route_validation: BodyRouteValidation | None = None
    goal_surface_selected: SurfaceNodeId | None = None
    goal_surface_missing_count: int = 0
    goal_surface_selection_tick: int | None = None
    goal_surface_selection_region: Aabb | None = None


@dataclass(frozen=True, slots=True)
class NavigationSessionProposal:
    control_frame: ControlFrameProposalV1 | None
    report: NavigationSessionReport
    route_decision: ActionRouteDecision | None = None
    route_owner_id: str | None = None
    risk_action_id: str | None = None
    body_activity: BodyControlActivity | None = None
    route_risk_signals: tuple[RouteRiskSignal, ...] = ()
    # One frame's concrete command owner; route_id may be reused on replanning.
    route_control: RouteControl | None = None
    caller_look_accepted: bool = True


@dataclass(frozen=True, slots=True)
class SameTaskContinuationEvidence:
    """Released task state that may move to one fresh Session shell."""

    source_session_id: str
    task_id: str
    reach_policy: GoalReachPolicy
    planning_policy: GoalPlanningPolicy
    retry_ledger: RetryLedger
    risk_ledger: TaskRiskLedger
    damage_budget: TaskDamageBudget
    movement_damage_spent_points: float
    bridge_remaining: int
    urgency: NavigationUrgency = NavigationUrgency.DEFAULT
    mining_remaining: int = 0
    recently_placed: frozenset[BlockPos] = frozenset()
    settled_interaction_ids: frozenset[str] = frozenset()

    def __post_init__(self) -> None:
        require_identifier(self.source_session_id, "continuation source session")
        require_identifier(self.task_id, "continuation task")
        if type(self.reach_policy) is not GoalReachPolicy:
            raise ContractViolation("continuation reach policy must be typed")
        if type(self.planning_policy) is not GoalPlanningPolicy:
            raise ContractViolation("continuation planning policy must be typed")
        if type(self.urgency) is not NavigationUrgency:
            raise ContractViolation("continuation urgency must be typed")
        if (type(self.retry_ledger) is not RetryLedger
                or self.retry_ledger.task_id != self.task_id):
            raise ContractViolation("continuation retry ledger belongs to another task")
        if (type(self.risk_ledger) is not TaskRiskLedger
                or self.risk_ledger.task_id != self.task_id):
            raise ContractViolation("continuation risk ledger belongs to another task")
        if type(self.damage_budget) is not TaskDamageBudget:
            raise ContractViolation("continuation damage budget must be typed")
        if (type(self.movement_damage_spent_points) not in (int, float)
                or not math.isfinite(self.movement_damage_spent_points)
                or self.movement_damage_spent_points < 0):
            raise ContractViolation("continuation damage spent must be non-negative")
        if type(self.bridge_remaining) is not int or self.bridge_remaining < 0:
            raise ContractViolation("continuation bridge remainder is invalid")
        if type(self.mining_remaining) is not int or self.mining_remaining < 0:
            raise ContractViolation("continuation mining remainder is invalid")
        if type(self.recently_placed) is not frozenset:
            raise ContractViolation("continuation recently_placed must be frozenset")
        if type(self.settled_interaction_ids) is not frozenset:
            raise ContractViolation("continuation settled_interaction_ids must be frozenset")


@dataclass(frozen=True, slots=True)
class PendingPlanningRecovery:
    reason: str
    cause: RetryCause

    def __post_init__(self) -> None:
        require_identifier(self.reason, "pending planning recovery reason")
        if type(self.cause) is not RetryCause:
            raise ContractViolation("pending planning recovery cause must be typed")


@runtime_checkable
class NavigationSessionPort(Protocol):
    def attach_observation_adapter(
        self, adapter: NavigationObservationAdapter,
    ) -> None: ...

    """Small runtime-facing contract; tests can replace planning, not semantics."""

    @property
    def report(self) -> NavigationSessionReport: ...

    @property
    def planning_in_progress(self) -> bool: ...

    @property
    def goal_stably_satisfied(self) -> bool: ...

    def bind_source(self, source: IntentSourceV1) -> None: ...
    def unbind_source(self, source: IntentSourceV1) -> None: ...
    def ingest(self, snapshot: ObservationSnapshotV3) -> NavigationFrame: ...
    def motion_residual(
        self, snapshot: ObservationSnapshotV3, ledger: InputApplicationLedger,
    ) -> MotionResidualResult | None: ...
    def execution_anchor(
        self, snapshot: ObservationSnapshotV3, ledger: InputApplicationLedger,
    ) -> StateAnchor | None: ...
    def body_handoff(
        self, snapshot: ObservationSnapshotV3, ledger: InputApplicationLedger,
    ) -> HandoffEvidence: ...
    def discard_prepared_proposal(
        self, proposal: NavigationSessionProposal, frame: NavigationFrame,
    ) -> None: ...
    def external_motion_reentry(
        self, snapshot: ObservationSnapshotV3,
    ) -> ExternalMotionReentryDecision: ...
    def observation_request(
        self, *, max_positions: int = 128,
    ) -> ObservationRequestV3: ...
    def current_action_requires_route_look(self) -> bool: ...
    def start_goal(
        self, goal_id: str, goal_revision: int, goal_state: GoalState,
        frame: NavigationFrame, *, maximum_expansions: int = 100_000,
        maximum_planning_seconds: float = 1.0,
        damage_budget: TaskDamageBudget | None = None,
        task_id: str | None = None,
        reach_policy: GoalReachPolicy = GoalReachPolicy.COMPLETE_ON_REACH,
        planning_policy: GoalPlanningPolicy = (
            GoalPlanningPolicy.BACKGROUND_PLANNER
        ),
        urgency: NavigationUrgency | None = None,
        motion: GoalMotion | None = None,
    ) -> None: ...
    def update_goal(
        self, goal_id: str, goal_revision: int, goal_state: GoalState, *,
        damage_budget: TaskDamageBudget | None = None,
        task_id: str | None = None,
        scope_columns: tuple[int, int, int, int] | None = None,
        planning_policy: GoalPlanningPolicy | None = None,
        motion: GoalMotion | None = None,
    ) -> bool: ...

    def propose(
        self, frame: NavigationFrame, state_anchor: StateAnchor | None,
        deadline_ns: int, *, input_ledger: InputApplicationLedger | None = None,
        conditioned_yaw_delta_degrees: float | None = None,
        conditioned_look_intent_id: str | None = None,
        conditioned_look_priority: Literal["required", "preferred"] = "required",
    ) -> NavigationSessionProposal: ...
    def register_verified_submission(
        self, proposal: NavigationSessionProposal, *, control_sequence: int,
        actual_movement: MovementV1 | None = None,
    ) -> None: ...
    def reject_unselected_route_proposal(
        self, proposal: NavigationSessionProposal,
        frame: NavigationFrame,
    ) -> None: ...
    def cancel(self, reason: str) -> None: ...
    def handle_control_unavailable(self) -> None: ...
    def handle_internal_contract_failure(self, reason: str) -> None: ...
    def contract_stop_proposal(self, frame: NavigationFrame, state_anchor: StateAnchor | None,
                              deadline_ns: int, *, input_ledger: InputApplicationLedger) -> NavigationSessionProposal: ...
    def spawn_successor(
        self, session_id: str, *, task_id: str,
    ) -> "NavigationSessionPort": ...
    def same_task_continuation_evidence(
        self,
    ) -> "SameTaskContinuationEvidence | None": ...
    def rebuild_same_task(
        self, session_id: str, evidence: "SameTaskContinuationEvidence",
    ) -> "NavigationSessionPort": ...
    def close(self) -> None: ...


@runtime_checkable
class NavigationSessionTransportOwnerPort(Protocol):
    """Optional transport-loss snapshot surface for the formal navigation owner."""

    @property
    def body_route_snapshot(self) -> object | None: ...


@runtime_checkable
class NavigationSessionResourceClosePort(Protocol):
    """Optional resource-only close surface used after owner snapshot."""

    def close_resources_only(self) -> NavigationResourceCloseReportV1: ...


class NavigationGoalMotionPort(Protocol):
    def update_goal_motion(self, motion: GoalMotion) -> GoalMotionRefreshStatus: ...

    def goal_motion_route_status(self) -> tuple[int | None, FixedRoute | None, bool]: ...


class NavigationRouteAdvicePort(Protocol):
    def update_route_advice(
        self, goal_id: str, goal_revision: int, *, route_version: int,
        points: tuple[tuple[float, float, float], ...], reaches_destination: bool,
        scope_columns: tuple[int, int, int, int] | None = None,
        strict_legs: tuple[StrictAdviceLeg, ...] = (),
        traversal_groups: tuple[tuple[int, int], ...] = (),
        endpoint_half_width: float | None = None,
    ) -> bool: ...


@dataclass(frozen=True, slots=True)
class RouteAdviceNeed:
    need_id: str
    goal_revision: int
    observation_sequence: int
    movement_tick: int
    incumbent_route_id: str | None
    remaining_blocks: float
    window_blocks: float
    reason: str
    started_ns: int
    has_executable_prefix: bool = False


@dataclass(frozen=True, slots=True)
class RouteAdviceTakeover:
    need_id: str
    route_id: str
    version: int | None
    control_sequence: int
    confirmed_ns: int


@dataclass(frozen=True, slots=True)
class _AcceptedRouteAdvice:
    route_id: str
    version: int
    checkpoint_legs: tuple[tuple[SupportSurface, tuple[float, float, float], tuple[BlockPos, ...]], ...] | None
    destination: bool
    known_end: bool
    action_legs: tuple[StrictAdviceLeg | None, ...] = ()


@dataclass(frozen=True, slots=True)
class RouteAdviceProgress:
    goal_id: str
    goal_revision: int
    version: int | None
    accepted: GroundRouteProgress
    accepted_version: int | None
    proved_position: tuple[float, float, float] | None
    missing_cells: tuple[BlockPos, ...]
    reason: str | None
    need: RouteAdviceNeed | None
    need_end_reason: str | None
    taken_route_id: str | None
    taken_version: int | None
    control_sequence: int | None
    deviation_observation_sequence: int | None
    takeover: RouteAdviceTakeover | None
    failed_leg: StrictAdviceLeg | None = None
    failure_version: int | None = None


@dataclass(frozen=True, slots=True)
class NavigationBodyTransfer:
    successor_source_id: str
    reason: str
    input_floor: int
    world_session: WorldSessionId
    owner_id: str


class NavigationSession:
    """Own one goal/request/route lifecycle while reading one world owner."""

    def __init__(
        self,
        session_id: str,
        profiles: NavigationSessionProfiles,
        *,
        planner_worker: PlannerWorkerPort | None = None,
        owns_planner_worker: bool = True,
        motion_worker: MotionWorkerPort | None = None,
        motion_result_inbox: MotionResultInbox | None = None,
        observation_adapter: NavigationObservationAdapter | None = None,
        route_admitter: RouteAdmitter | None = None,
        clock_ns: Callable[[], int] = time.perf_counter_ns,
        snapshot_cells_per_step: int = 4096,
        planning_margin_cells: int = 1,
        bridge_policy: BridgePlacementPolicy | None = None,
        terrain_change_policy: TerrainChangePolicy | None = None,
        retry_ledger: RetryLedger | None = None,
        risk_ledger: TaskRiskLedger | None = None,
        landing_preview: bool = False,
        require_landing_sight: bool = False,
    ) -> None:
        require_identifier(session_id, "navigation session id")
        if type(profiles) is not NavigationSessionProfiles:
            raise ContractViolation("navigation session profiles are invalid")
        if type(owns_planner_worker) is not bool:
            raise ContractViolation("planner worker ownership must be bool")
        if type(require_landing_sight) is not bool:
            raise ContractViolation("require landing sight must be bool")
        if type(landing_preview) is not bool:
            raise ContractViolation("landing preview must be bool")
        if planner_worker is None and not owns_planner_worker:
            raise ContractViolation(
                "a borrowed planner worker must be supplied explicitly"
            )
        if planner_worker is not None and not isinstance(planner_worker, PlannerWorkerPort):
            raise ContractViolation("planner worker does not satisfy its protocol")
        if motion_worker is not None and not isinstance(motion_worker, MotionWorkerPort):
            raise ContractViolation("motion worker does not satisfy its protocol")
        if motion_result_inbox is not None and type(motion_result_inbox) is not MotionResultInbox:
            raise ContractViolation("navigation motion result service must be the existing typed inbox")
        if type(snapshot_cells_per_step) is not int or snapshot_cells_per_step < 1:
            raise ContractViolation("snapshot step budget must be positive")
        if type(planning_margin_cells) is not int or not 0 <= planning_margin_cells <= 16:
            raise ContractViolation("planning margin must be within 0..16 cells")
        if bridge_policy is not None and type(bridge_policy) is not BridgePlacementPolicy:
            raise ContractViolation("navigation bridge policy must be typed")
        terrain_change_policy = normalize_terrain_change_policy(terrain_change_policy)
        if bridge_policy is not None and terrain_change_policy is not None:
            raise ContractViolation("navigation accepts either bridge_policy or terrain_change_policy")
        if retry_ledger is not None and type(retry_ledger) is not RetryLedger:
            raise ContractViolation("navigation retry ledger must be typed")
        if risk_ledger is not None and type(risk_ledger) is not TaskRiskLedger:
            raise ContractViolation("navigation risk ledger must be typed")
        self.session_id = session_id
        self.profiles = profiles
        self._landing_preview = landing_preview
        self._require_landing_sight = require_landing_sight
        self._planner = planner_worker or PlannerWorker()
        self._owns_planner_worker = owns_planner_worker
        self._motion_worker = motion_worker
        self._motion_result_inbox = motion_result_inbox or MotionResultInbox(max_results=64)
        self._owns_motion_result_inbox = True
        self._resources_only_closed = False
        self._motion_close_report = None
        from mc2p.motion_nav.async_work import AsyncOwnerScope
        self._execution_instances = AsyncOwnerScope()
        self._motion_result_poll_sequence = 0
        self._owns_motion_worker = False
        self._adapter = observation_adapter or NavigationObservationAdapter()
        self._admitter = route_admitter or RouteAdmitter()
        self._initial_rolling_ground = self._admitter.rolling_ground
        self._clock = clock_ns
        self._snapshot_cells_per_step = snapshot_cells_per_step
        self._planning_margin = planning_margin_cells
        self._bridge_policy = bridge_policy
        self._terrain_change_policy = terrain_change_policy
        self._available_placement_blocks: int | None = None
        placement_initial = (
            terrain_change_policy.initial_placement_budget()
            if terrain_change_policy is not None
            else (0 if bridge_policy is None else bridge_policy.maximum_blocks)
        )
        mining_initial = (
            0 if terrain_change_policy is None else terrain_change_policy.initial_mining_budget()
        )
        self._terrain_ledger = TerrainLedger(placement_initial, mining_initial)
        mining_policy = None if terrain_change_policy is None else terrain_change_policy.mining
        self._mining_tool_policy = (
            None if mining_policy is None
            else MiningToolPolicy(mining_policy.allowed_tool_kinds,
                                  mining_policy.min_tool_durability_reserve,
                                  mining_policy.max_expected_break_ticks)
        )
        self._hotbar_mining_tools: tuple[str, ...] | None = None
        self._source: IntentSourceV1 | None = None
        self._body_transfer: NavigationBodyTransfer | None = None
        self._body_transfer_reason: str | None = None
        self._intent_sequence = 0
        self._lifecycle = NavigationLifecycle()
        self._reason = "not_started"
        self._goal_requests = GoalRequestLedger()
        self._handoff = NavigationHandoffCoordinator()
        self._planning_coordinator: PlanningCoordinator | None = None
        self._information = InformationAcquisitionState()
        self._frame: NavigationFrame | None = None
        self._frame_query_cache_frame: NavigationFrame | None = None
        self._frame_query_cache: WorldQueryCache | None = None
        self._frame_goal_surfaces: dict[
            tuple[GoalState, bool],
            tuple[SurfaceNodeId | None, tuple[BlockPos, ...], int, tuple[float, float, float] | None],
        ] = {}
        self._observed_goal_cache: tuple[NavigationFrame, GoalState, str, ObservedGoal] | None = None
        self._control_ledger: InputApplicationLedger | None = None
        self._control_anchor: StateAnchor | None = None
        self._supervisor = ExecutionSupervisor(route_admitter=self._admitter,
            rolling_guard=self._rolling_refinement_allowed)
        self._required_interaction: BridgeInteractionPlan | TerrainChangePlan | None = None
        self._interaction_approach_pending = False
        self._direct_goal_request_id: str | None = None
        self._ground_navigation = GroundNavigation()
        self._advice_attempt = None
        self._advice_failure = (None, None)
        self._advice_need: RouteAdviceNeed | None = None
        self._advice_need_end_reason: str | None = None
        self._advice_need_serial = 0
        self._advice_accepted: _AcceptedRouteAdvice | None = None
        self._advice_taken: RouteAdviceTakeover | None = None
        self._advice_proved_position: tuple[float, float, float] | None = None
        self._advice_reason: str | None = None
        self._advice_redirect_route_id: str | None = None
        self._navigation_checkpoints = NavigationCheckpoints()
        self._advice_deviation_sequence: int | None = None
        self._direct_planning_permit: PlanningAttemptPermit | None = None
        self._direct_input_floor: int | None = None
        self._direct_mode_wait_frames = 0
        self._last_decision: ActionRouteDecision | None = None
        self._task_damage_budget = TaskDamageBudget()
        self._movement_damage_spent_points = 0.0
        self._executor_reported_damage_points = 0.0
        self._route_reported_damage_points: dict[int, float] = {}
        self._motion_residual = MotionResidualTracker()
        self._retry_ledger: RetryLedger | None = retry_ledger
        self._risk_ledger: TaskRiskLedger | None = risk_ledger
        # Assigned once when spawning; first start cannot choose another task.
        self._declared_successor_task_id: str | None = None
        self._risk_action_id: str | None = None
        self._risk_action_key: tuple[str, int] | None = None
        self._risk_failure_reason: str | None = None
        self._risk_submission_capacity_exhausted = False
        self._recovery_wait_status: WaitVerdict | None = None
        self._on_stale_background_end: Callable[[bool], bool] | None = None
        self._recovery_wait_capacity_exhausted = False
        self._last_retry_route_id: str | None = None
        self._last_retry_action_index: int | None = None
        # Keep the owning action index so its landing cannot lose the latest goal.
        self._revision_after_landing: int | None = None
        self._last_retry_body_cell: tuple[int, int, int] | None = None
        self._closed = False
        self._close_requested = False
        self._pending_planning_recovery: PendingPlanningRecovery | None = None
        self._flat_knockback_controller: FixedRouteController | None = None
        self.flat_knockback_outcome: FlatKnockbackOutcome | None = None
        # The incumbent's first stop retires its computations once. Its body
        # protection can outlive that retirement until transfer or release.
        self._stopped_incumbent_route_id: str | None = None
        self._route_validation: BodyRouteValidation | None = None
        self._goal_surface_diagnostics: dict = {}
        self._route_risk_policy: RouteRiskPolicy | None = None
        self._route_risk_fact_basis = ""
        self._route_risk_running = False
        self._route_risk_signals: tuple[RouteRiskSignal, ...] = ()
        self._route_risk_blocked_behavior: RouteRiskUnsupported | None = None

    @staticmethod
    def _recovery_budget_policy(
        reach_policy: GoalReachPolicy,
    ) -> RecoveryBudgetPolicy:
        if type(reach_policy) is not GoalReachPolicy:
            raise ContractViolation("navigation recovery reach policy must be typed")
        return (
            RecoveryBudgetPolicy.persistent()
            if reach_policy is GoalReachPolicy.KEEP_ACTIVE_ON_REACH
            else RecoveryBudgetPolicy.finite()
        )

    def _ensure_task_retry_ledger(
        self, task_id: str, *,
        initial_support: tuple[int, int, int] | None = None,
    ) -> RetryLedger:
        expected = self._recovery_budget_policy(
            self._goal_requests.reach_policy,
        )
        ledger = self._retry_ledger
        if ledger is None:
            ledger = RetryLedger(
                task_id,
                initial_support=initial_support,
                policy=expected,
                clock_ns=self._clock,
            )
            self._retry_ledger = ledger
        elif ledger.task_id != task_id:
            raise ContractViolation("navigation request changed task ledger identity")
        elif ledger.policy != expected:
            raise ContractViolation(
                "navigation retry ledger recovery policy does not match task"
            )
        return ledger

    @property
    def required_interaction(self) -> BridgeInteractionPlan | TerrainChangePlan | None:
        return self._required_interaction

    @property
    def async_work_diagnostics(self):
        planning = (() if self._planning_coordinator is None else
                    (self._planning_coordinator.async_diagnostics,))
        return planning + self._supervisor.async_work_diagnostics

    def publish_motion_solve_diagnostic_tick(self, movement_tick: int) -> None:
        """Enable bounded timing evidence and label receiver events, without polling."""
        self._motion_result_inbox.publish_diagnostic_movement_tick(movement_tick)

    def drain_motion_solve_timing(self) -> tuple[dict, ...]:
        """Return each new submit, receiver and coordinator timing event once."""
        return tuple(row for row in self._motion_result_inbox.drain_receiver_diagnostics()
                     if row["event"] in {"worker_submit", "receiver_observed_result",
                                         "coordinator_processed_result", "solve_request_context"})

    @property
    def planning_information_update(self) -> PlanningUpdate | None:
        """Read the immutable current notification without creating work or permits."""
        return (None if self._planning_coordinator is None
                else self._planning_coordinator.current_information_update)

    @property
    def active_motion_mailboxes(self):
        return self._motion_result_inbox.active_identities

    @property
    def body_route_snapshot(self) -> ActiveRoute | None:
        """Read the immutable route currently owned by the body's controller.

        A pending candidate is never returned. Reading does not advance work,
        change a goal, or grant input authority.
        """
        controller = self._supervisor.route
        return None if controller is None else controller.route

    @property
    def _edge_probe(self) -> LandingEdgeProbe | None:
        return self._supervisor.probe

    @_edge_probe.setter
    def _edge_probe(self, value: LandingEdgeProbe | None) -> None:
        self._supervisor.probe = value

    def _information_wait_owner_id(self) -> str:
        return f"navigation-session/{self.session_id}/information"

    def _probe_wait_owner_id(self) -> str:
        probe = self._edge_probe
        return (
            probe.owner_id if probe is not None
            else f"navigation-session/{self.session_id}/recovery"
        )

    def _end_probe_waits(self, probe: LandingEdgeProbe | None) -> None:
        if probe is not None and self._retry_ledger is not None:
            self._retry_ledger.end_owner_waits(probe.owner_id)

    def _end_session_waits(self) -> None:
        """End waits whose session or action owner has left the task."""
        ledger = self._retry_ledger
        if ledger is None:
            return
        owners = {
            self._information_wait_owner_id(),
            f"navigation-session/{self.session_id}/recovery",
        }
        for owner_id in owners:
            ledger.end_owner_waits(owner_id)
        if ledger.active_waits():
            raise ContractViolation(
                "session resources cannot close while an action owner still waits"
            )
        self._recovery_wait_status = None

    def _end_information_wait(self) -> bool:
        if self._retry_ledger is None:
            return False
        return self._information.end_wait(
            self._retry_ledger, self._information_wait_owner_id(),
        )

    def _end_session_recovery_wait(self) -> bool:
        if self._retry_ledger is None:
            return False
        return self._retry_ledger.end_wait_owned(
            "recovery", f"navigation-session/{self.session_id}/recovery",
        )

    @property
    def _state(self) -> NavigationSessionState:
        return self._lifecycle.state

    def _transition(
        self,
        action: NavigationTransitionAction,
        reason: str,
        *,
        handoff: HandoffEvidence | None = None,
    ) -> None:
        if not isinstance(reason, str) or not reason:
            raise ContractViolation("navigation transition reason must be non-empty")
        if action in {
            NavigationTransitionAction.RESUME_EXECUTION_AFTER_HANDOFF,
            NavigationTransitionAction.RESUME_ACTIVE_IDLE_AFTER_HANDOFF,
            NavigationTransitionAction.REPLAN_AFTER_HANDOFF,
        }:
            if (handoff is None
                    or handoff is not self._supervisor.last_handoff
                    or self._frame is None
                    or handoff.world_session != self._frame.session
                    or handoff.observation_sequence_id
                        != self._frame.body.sequence_id):
                raise ContractViolation(
                    "navigation handoff evidence is absent, stale, or foreign"
                )
        transition = self._lifecycle.transition(action, handoff=handoff)
        self._reason = reason
        if (transition.previous is NavigationSessionState.NEEDS_INFORMATION
                and transition.current is not NavigationSessionState.NEEDS_INFORMATION):
            self._end_information_wait()
        if transition.current in {
            NavigationSessionState.COMPLETE,
            NavigationSessionState.CANCELLED,
            NavigationSessionState.FAILED,
            NavigationSessionState.CLOSED,
        }:
            self._cancel_route_advice_need(reason)
            if self._frame is not None:
                self._navigation_checkpoints.clear(self._frame, reason)
            self._stopped_incumbent_route_id = None
            self._route_reported_damage_points.clear()
            if self._handoff.ending:
                self._handoff.finish_ending(
                    budget=self._retry_ledger,
                    handoff=self._supervisor.last_handoff,
                    frame=self._frame,
                )
            self._end_session_waits()
            if self._planning_coordinator is not None:
                self._planning_coordinator.cancel_work(
                    f"session_terminal_{transition.current.value}",
                )

    def _continue_execution(self, reason: str) -> None:
        """Report incumbent progress without bypassing a pending handoff."""
        if self._state is NavigationSessionState.STOPPING:
            self._reason = reason
            return
        self._transition(NavigationTransitionAction.BEGIN_EXECUTION, reason)

    def handle_internal_contract_failure(self, reason: str) -> None:
        """Keep the body owner while a formal driver contains an internal fault."""
        require_identifier(reason, "navigation internal failure reason")
        if self._state in {
            NavigationSessionState.COMPLETE,
            NavigationSessionState.CANCELLED,
            NavigationSessionState.FAILED,
            NavigationSessionState.CLOSED,
        }:
            return
        self._request_ending(HandoffDestination.FAIL, StopCause.CANCELLED, reason)

    def handle_control_unavailable(self) -> None:
        """Control loss is a terminal failure, never evidence of safe landing."""
        self._body_transfer = None
        if self.report.terminal:
            return
        self._handoff.finish_control_unavailable(budget=self._retry_ledger)
        self._supervisor.request_route_stop(StopCause.INPUT_LOST)
        if self._coordinator is not None:
            self._coordinator.cancel_work("control_unavailable")
        self._transition(NavigationTransitionAction.MARK_FAILED, "control_unavailable")

    def contract_stop_proposal(self, frame: NavigationFrame, state_anchor: StateAnchor | None,
                              deadline_ns: int, *, input_ledger: InputApplicationLedger) -> NavigationSessionProposal:
        """Submit one neutral frame without deciding the same controller twice."""
        self.handle_internal_contract_failure("navigation_internal_contract_failure")
        self._control_ledger, self._control_anchor = input_ledger, state_anchor
        self._begin_task_activity(frame, input_ledger, state_anchor)
        return self._proposal(MovementV1(), None, 1, deadline_ns, retain_body_input=True)

    def _admit_command_event(self, event: NavigationSessionEvent) -> None:
        """Reject an invalid synchronous command before it mutates the task."""
        if (self._body_transfer is not None and event in {
                NavigationSessionEvent.START_GOAL, NavigationSessionEvent.REVISE_GOAL}):
            raise ContractViolation("navigation body is transferred to successor")
        policy = self._lifecycle.admit_event(event)
        if policy is not SessionEventPolicy.HANDLE:
            raise ContractViolation(
                "navigation lifecycle event "
                f"{event.value} is {policy.value} in {self._state.value}"
            )

    @property
    def _request(self) -> SurfacePlanningRequest | None:
        return self._goal_requests.request

    @_request.setter
    def _request(self, value: SurfacePlanningRequest | None) -> None:
        if value is not None and self._retry_ledger is not None:
            self._goal_requests.bind_computation_scope(self._retry_ledger.task_id, value.world_session)
        self._goal_requests.accept(value)
        if value is not None:
            self._ground_navigation.revise(value.goal_revision)

    @property
    def current_computation_scope(self) -> AsyncComputationScope:
        return self._goal_requests.current_computation_scope

    @property
    def _pending_goal(self) -> PendingGoalRevision | None:
        return self._handoff.pending_goal

    @property
    def _pending_retry(self):
        request = self._handoff.stop_request
        return request if request is not None and request.retry_cause is not None else None

    @_pending_goal.setter
    def _pending_goal(self, value: PendingGoalRevision | None) -> None:
        if value is None:
            self._handoff.clear_waiting_goal()
        else:
            self._handoff.stage_waiting_goal(value)
            self._ground_navigation.revise(value.goal_revision)

    def _ensure_planning_coordinator(self) -> PlanningCoordinator:
        coordinator = self._planning_coordinator
        if coordinator is not None:
            return coordinator
        if self._retry_ledger is None:
            raise ContractViolation(
                "planning coordinator requires the task retry ledger"
            )
        self._ensure_motion_worker()
        coordinator = PlanningCoordinator(
            self._retry_ledger.task_id,
            PlanningCapabilities(self.profiles.ground, self.profiles.action_profiles, self.profiles.ground_modes),
            planner_worker=self._planner,
            route_admitter=self._admitter,
            retry_ledger=self._retry_ledger,
            clock_ns=self._clock,
            snapshot_cells_per_step=self._snapshot_cells_per_step,
            planning_margin_cells=self._planning_margin,
            bridge_policy=self._bridge_policy,
            terrain_change_policy=self._terrain_change_policy,
            terrain_ledger=self._terrain_ledger,
            request_ledger=self._goal_requests,
            request_id_prefix=self.session_id,
        )
        self._planning_coordinator = coordinator
        if self._available_placement_blocks is not None:
            coordinator.observe_placement_inventory(self._available_placement_blocks)
        if self._hotbar_mining_tools is not None:
            coordinator.observe_mining_tools(self._hotbar_mining_tools)
        return coordinator

    def _ensure_motion_worker(self) -> None:
        if self._motion_worker is None:
            self._motion_worker = MotionSolverWorker(max_pending=4)
            self._owns_motion_worker = True

    @property
    def _snapshot_missing(self) -> tuple[BlockPos, ...]:
        return self._information.missing_cells

    @_snapshot_missing.setter
    def _snapshot_missing(self, value: tuple[BlockPos, ...]) -> None:
        self._information.missing_cells = value

    @property
    def _residual_missing(self) -> tuple[BlockPos, ...]:
        return self._information.residual_missing_cells

    @_residual_missing.setter
    def _residual_missing(self, value: tuple[BlockPos, ...]) -> None:
        self._information.residual_missing_cells = value

    @property
    def _completed_acquisition(self) -> AcquisitionGrant | None:
        return self._information.completed_grant

    @_completed_acquisition.setter
    def _completed_acquisition(self, value: AcquisitionGrant | None) -> None:
        self._information.completed_grant = value

    @property
    def _information_wait_frames(self) -> int:
        return self._information.wait_frames

    @_information_wait_frames.setter
    def _information_wait_frames(self, value: int) -> None:
        self._information.wait_frames = value

    @property
    def _active_route(self) -> ActiveRoute | None:
        control = self._supervisor.route
        return None if control is None else control.route

    @property
    def _executor(self) -> ActionRouteExecutor | None:
        control = self._supervisor.route
        return None if control is None else control.executor

    @property
    def _coordinator(self) -> MotionRouteCoordinator | None:
        control = self._supervisor.route
        return None if control is None else control.coordinator

    @property
    def terrain_ledger(self) -> TerrainLedger:
        return self._terrain_ledger

    def set_terrain_authorization(
        self,
        policy: TerrainChangePolicy | None,
        *,
        known_map_planning: bool,
    ) -> None:
        if type(known_map_planning) is not bool:
            raise ContractViolation("known_map_planning must be bool")
        policy = normalize_terrain_change_policy(policy)
        if (self._closed
                or self._planning_coordinator is not None
                or self._request is not None
                or self._pending_goal is not None
                or self._goal_requests.route_destination is not None
                or self._state is not NavigationSessionState.READY):
            raise ContractViolation(
                "terrain authorization may only be set before goal start"
            )
        if known_map_planning:
            if self._bridge_policy is not None and policy is not None:
                raise ContractViolation(
                    "navigation accepts either bridge_policy or terrain_change_policy"
                )
            self._terrain_change_policy = policy
            mining_policy = None if policy is None else policy.mining
            self._mining_tool_policy = (
                None if mining_policy is None
                else MiningToolPolicy(
                    mining_policy.allowed_tool_kinds,
                    mining_policy.min_tool_durability_reserve,
                    mining_policy.max_expected_break_ticks,
                )
            )
            self._available_placement_blocks = None
            self._hotbar_mining_tools = None
        placement_initial = 0 if policy is None else policy.initial_placement_budget()
        mining_initial = 0 if policy is None else policy.initial_mining_budget()
        self._terrain_ledger = TerrainLedger(placement_initial, mining_initial)

    @property
    def bridge_remaining(self) -> int:
        return self._terrain_ledger.placement_remaining

    @property
    def mining_remaining(self) -> int:
        return self._terrain_ledger.mining_remaining

    def confirm_required_interaction(self, interaction_id: str) -> None:
        """Consume one authorized terrain change after its transaction confirms it."""
        require_identifier(interaction_id, "confirmed interaction id")
        if (self._required_interaction is None
                or self._required_interaction.requirement.interaction_id != interaction_id
                or self._state is not NavigationSessionState.REQUIRES_INTERACTION):
            raise ContractViolation("navigation has no matching required interaction")
        self._admit_command_event(NavigationSessionEvent.INTERACTION_CONFIRMED)
        if self._planning_coordinator is not None:
            self._planning_coordinator.confirm_interaction(interaction_id)
        else:
            requirement = self._required_interaction.requirement
            if isinstance(requirement, RequiredBlockMining):
                self._terrain_ledger.settle(interaction_id, "mining", None)
            else:
                self._terrain_ledger.settle(
                    interaction_id, "placement", requirement.destination,
                )

    def reject_required_mining(
        self,
        observation: ObservationSnapshotV3,
        reason: str,
        *,
        dependency_changed: bool = False,
    ) -> None:
        """Retire a rejected mining edge and replan from the newest observation."""
        interaction = self._required_interaction
        if (not isinstance(interaction, TerrainChangePlan)
                or not isinstance(interaction.requirement, RequiredBlockMining)):
            return
        frame = self.ingest(observation)
        if self._required_interaction is not interaction:
            return
        if not dependency_changed:
            self._ensure_planning_coordinator().reject_mining(interaction, frame, reason)
        self._required_interaction = None
        self._reissue_request_from_current(
            frame,
            reason,
            retry_trigger=PlanningRetryTrigger.LOCAL_RESULT_INVALID,
            retry_cause=RetryCause.DEPENDENCY if dependency_changed else RetryCause.PLANNING,
            computation_invalidation=ComputationInvalidationCause.BASIS_INVALIDATED,
        )

    def reject_required_placement(
        self,
        observation: ObservationSnapshotV3,
        reason: str,
    ) -> None:
        """Retire an unavailable placement requirement and replan with current inventory."""
        interaction = self._required_interaction
        if (not isinstance(interaction, TerrainChangePlan)
                or not isinstance(interaction.requirement, RequiredInteraction)):
            return
        frame = self.ingest(observation)
        if self._required_interaction is not interaction:
            return
        self._sync_terrain_inventory(observation)
        self._required_interaction = None
        self._reissue_request_from_current(
            frame,
            reason,
            retry_trigger=PlanningRetryTrigger.LOCAL_RESULT_INVALID,
            retry_cause=RetryCause.PLANNING,
            computation_invalidation=ComputationInvalidationCause.BASIS_INVALIDATED,
        )

    @property
    def active_route(self) -> ActiveRoute | None:
        return self._active_route

    def current_action_requires_route_look(self) -> bool:
        """Keep combat gaze out of actions whose proof owns body orientation."""
        if self._executor is None:
            return False
        route = getattr(self._executor, "route", None)
        action_index = getattr(self._executor, "action_index", -1)
        if (route is None or not 0 <= action_index < len(route.actions)):
            return False
        action = route.actions[action_index]
        return not action_spec(action).accepts_route_look_binding(action)

    def _preferred_caller_look_requires_route_look(self, frame: NavigationFrame) -> bool:
        if self.current_action_requires_route_look():
            return True
        executor = self._executor
        if executor is None:
            return False
        entry_turn = getattr(executor, "successor_entry_requires_route_look", None)
        return bool(entry_turn is not None and entry_turn(frame))

    @property
    def planning_in_progress(self) -> bool:
        coordinator = self._planning_coordinator
        return (coordinator is not None and coordinator.has_owned_work
                and coordinator.work_identity.work_kind is AsyncWorkKind.PLANNING)

    @property
    def goal_stably_satisfied(self) -> bool:
        return (self._frame is not None and self._task_demand_state(
            self._frame, self._control_ledger, self._control_anchor) is TaskDemandState.STABLE_SATISFIED)

    @property
    def task_demand_state(self) -> TaskDemandState:
        return (TaskDemandState.UNMET if self._retry_ledger is None
                else self._retry_ledger.demand_state)

    def goal_motion_route_status(self) -> tuple[int | None, FixedRoute | None, bool]:
        """Read admitted business-goal coverage and outstanding request work."""
        route = self._active_route
        current = self._request
        matches = (route is not None and current is not None
                   and route.goal_revision == current.goal_revision
                   and route.goal_state == current.goal_state)
        executor = self._executor
        fixed = (executor.goal_motion_fixed_route
                 if executor is not None and (matches or executor.goal_motion is not None)
                 else None)
        direct_pending = self._direct_goal_request_id is not None
        if direct_pending and not self._has_body_owner():
            frame = self._adapter.latest_frame or self._frame
            if frame is not None and current is not None and current.goal_state is not None:
                observed = self._evaluate_observed_goal(frame, current.goal_state)
                if observed.status is ObservedGoalStatus.SATISFIED:
                    direct_pending = False
        pending = (not matches and not self.report.terminal and (
            self.planning_in_progress or self._pending_goal is not None
            or direct_pending
            or self._supervisor.has_pending_route))
        return (None if route is None else route.goal_revision,
                fixed, bool(pending))

    def _goal_motion_is_valid(self, frame: NavigationFrame) -> bool:
        motion = self._goal_requests.goal_motion
        tick = (frame.body.movement_tick_id if frame.body.movement_tick_id is not None
                else frame.body.sequence_id)
        if motion is not None and motion.is_expired(tick):
            self._goal_requests.goal_motion_expired = True
            self._goal_requests.goal_motion_sprint_state.reset('motion_expired')
        return motion is not None and not self._goal_requests.goal_motion_expired

    def _set_goal_motion(self, motion: GoalMotion | None, revision: int) -> None:
        if motion is not None and (type(motion) is not GoalMotion
                                   or motion.goal_revision != revision):
            raise ContractViolation("goal motion must match the goal revision")
        self._goal_requests.goal_motion = motion
        self._goal_requests.goal_motion_expired = False
        if motion is None:
            self._goal_requests.goal_motion_sprint_state.reset('motion_removed')
        incumbent = self._supervisor.incumbent_route
        if incumbent is not None and incumbent.executor.goal_motion is not None:
            incumbent.executor.update_goal_motion(motion)
        self._update_motion_resubmit_pending()

    def _motion_for_route(self, route: ActiveRoute) -> GoalMotion | None:
        current = self._request
        motion = self._goal_requests.goal_motion
        if (current is not None and motion is not None
                and route.goal_id == current.goal_id
                and route.goal_revision == current.goal_revision == motion.goal_revision
                and route.goal_state == current.goal_state):
            return motion
        return None

    def _update_motion_resubmit_pending(self) -> None:
        current = self._request
        pending_revision = (self._pending_goal.goal_revision
                            if self._pending_goal is not None else
                            None if current is None else current.goal_revision)
        for control in (self._supervisor.incumbent_route, self._supervisor.route):
            if control is not None and control.executor.goal_motion is not None:
                control.executor.set_goal_motion_resubmit_pending(
                    pending_revision is not None
                    and pending_revision != control.route.goal_revision)

    def update_goal_motion(self, motion: GoalMotion) -> GoalMotionRefreshStatus:
        if self._body_transfer is not None:
            raise ContractViolation("navigation body is transferred to successor")
        if type(motion) is not GoalMotion:
            raise ContractViolation("goal motion refresh must be typed")
        current = self._request
        revision = (self._pending_goal.goal_revision if current is None
                    and self._pending_goal is not None else
                    None if current is None else current.goal_revision)
        if motion.goal_revision != revision:
            self._goal_requests.goal_motion_ignored_refresh_count += 1
            return GoalMotionRefreshStatus.IGNORED_STALE_REVISION
        frame = self._adapter.latest_frame or self._frame
        if frame is not None:
            self._goal_motion_is_valid(frame)
            tick = (frame.body.movement_tick_id if frame.body.movement_tick_id is not None
                    else frame.body.sequence_id)
            if motion.is_expired(tick):
                self._goal_requests.goal_motion_expired = True
                self._goal_requests.goal_motion_sprint_state.reset('motion_expired')
        if self._goal_requests.goal_motion_expired:
            self._goal_requests.goal_motion_expired_refresh_count += 1
            return GoalMotionRefreshStatus.EXPIRED
        self._goal_requests.goal_motion = motion
        refreshed = set()
        incumbent = self._supervisor.incumbent_route
        for control in (self._supervisor.incumbent_route, self._supervisor.route):
            if (control is None or id(control) in refreshed
                    or (control is not incumbent
                        and control.route.goal_revision != revision)):
                continue
            refreshed.add(id(control))
            if (self._motion_for_route(control.route) is not None
                    or (control is incumbent and control.executor.goal_motion is not None)):
                status = control.executor.update_goal_motion(motion)
                if (status is GoalMotionRefreshStatus.EXPIRED
                        and control.route.goal_revision == revision):
                    self._goal_requests.goal_motion_expired = True
        if self._goal_requests.goal_motion_expired:
            self._goal_requests.goal_motion_expired_refresh_count += 1
            return GoalMotionRefreshStatus.EXPIRED
        self._goal_requests.goal_motion_refresh_count += 1
        self._update_motion_resubmit_pending()
        return GoalMotionRefreshStatus.APPLIED

    @property
    def report(self) -> NavigationSessionReport:
        request = self._request
        route = self._active_route
        destination = self._goal_requests.route_destination
        pending = destination or self._pending_goal
        observed = None
        if self._goal_requests.reach_policy is GoalReachPolicy.KEEP_ACTIVE_ON_REACH:
            current = self._adapter.latest_frame or self._frame
            if current is not None:
                observed = self._observed_goal(current)
        return NavigationSessionReport(
            self.session_id,
            self._state,
            self._reason,
            (pending.goal_id if request is None and pending is not None
             else None if request is None else request.goal_id),
            (pending.goal_revision if request is None and pending is not None
             else None if request is None else request.goal_revision),
            (destination.request_id if destination is not None
             else None if request is None else request.request_id),
            (destination.sequence if destination is not None
             else 0 if request is None else request.sequence),
            None if route is None else route.route_id,
            None if self._last_decision is None else self._last_decision.action_index,
            tuple(sorted(set(self._snapshot_missing) | set(self._residual_missing))),
            self._state in {
                NavigationSessionState.COMPLETE,
                NavigationSessionState.CANCELLED,
                NavigationSessionState.FAILED,
                NavigationSessionState.CLOSED,
            },
            (None if self._required_interaction is None else
             self._required_interaction.requirement.interaction_id),
            planning_deadline_monotonic_ns=(
                self._planning_coordinator.work_window.deadline_monotonic_ns
                if self._planning_coordinator is not None
                and self._planning_coordinator.has_owned_work
                and self._planning_coordinator.work_window is not None else None),
            reach_policy=self._goal_requests.reach_policy,
            observed_goal_status=None if observed is None else observed.status,
            planning_policy=self._goal_requests.planning_policy,
            urgency=self._goal_requests.urgency,
            failure_cause=(
                None if self._state is NavigationSessionState.COMPLETE else
                self._handoff.recovery_cause or
                (None if self._last_decision is None else self._last_decision.failure_cause)
            ),
        )

    def _observed_goal(self, frame: NavigationFrame) -> ObservedGoal | None:
        request = self._goal_requests.route_destination or self._pending_goal or self._request
        goal = None if request is None else request.goal_state
        if goal is None:
            return None
        return self._evaluate_observed_goal(frame, goal)

    def _evaluate_observed_goal(self, frame: NavigationFrame, goal: GoalState) -> ObservedGoal:
        risk = self._task_damage_budget.risk_policy_id
        if not frame.world._is_current():
            return evaluate_observed_goal(frame, goal, risk)
        cached = self._observed_goal_cache
        if cached is not None and frame is cached[0] and goal == cached[1] and risk == cached[2]:
            return cached[3]
        observed = evaluate_observed_goal(frame, goal, risk)
        self._observed_goal_cache = frame, goal, risk, observed
        return observed

    def _task_demand_state(
        self, frame: NavigationFrame,
        input_ledger: InputApplicationLedger | None,
        state_anchor: StateAnchor | None,
        *, decision: ActionRouteDecision | None = None,
        control: RouteControl | None = None,
    ) -> TaskDemandState:
        if self._handoff.accepted_ending or self._state in {
            NavigationSessionState.COMPLETE,
            NavigationSessionState.CANCELLED,
            NavigationSessionState.FAILED,
            NavigationSessionState.CLOSED,
        }:
            return TaskDemandState.TERMINAL_CLEANUP
        if self._goal_motion_is_valid(frame):
            return (TaskDemandState.STABLE_SATISFIED
                    if self._tracking_demand_satisfied(frame, decision=decision, control=control)
                    else TaskDemandState.UNMET)
        if self._goal_requests.reach_policy is not GoalReachPolicy.KEEP_ACTIVE_ON_REACH:
            return TaskDemandState.UNMET
        observed = self._observed_goal(frame)
        if (observed is None
                or observed.status is not ObservedGoalStatus.SATISFIED
                or self._pending_goal is not None
                or self._handoff.stop_request is not None
                or self._has_body_owner()):
            return TaskDemandState.UNMET
        handoff = self._supervisor.evaluate_quiescence(
            frame, input_ledger, state_anchor,
        )
        return (
            TaskDemandState.STABLE_SATISFIED
            if handoff.disposition is HandoffDisposition.QUIESCENT
            else TaskDemandState.UNMET
        )

    def _tracking_demand_satisfied(
        self, frame: NavigationFrame, *, decision: ActionRouteDecision | None = None,
        control: RouteControl | None = None,
    ) -> bool:
        if (not self._goal_motion_is_valid(frame) or self._pending_goal is not None
                or self._handoff.stop_request is not None):
            return False
        incumbent = self._supervisor.incumbent_route
        control = incumbent if control is None else control
        decision = self._last_decision if decision is None else decision
        return (control is not None and control is incumbent and decision is not None
                and control.executor.state is ActionRouteState.RUNNING
                and control.executor.goal_motion is not None
                and decision.goal_motion_neutral
                and decision.movement == MovementV1()
                and decision.goal_motion_error_blocks is not None
                and decision.goal_motion_error_blocks <= .25
                and not decision.goal_motion_endpoint_wait)

    def _begin_task_activity(
        self, frame: NavigationFrame,
        input_ledger: InputApplicationLedger | None,
        state_anchor: StateAnchor | None,
        *, decision: ActionRouteDecision | None = None,
        control: RouteControl | None = None,
    ) -> None:
        ledger = self._retry_ledger
        if ledger is None:
            return
        self._handoff.begin_task_activity(
            budget=ledger,
            observation_sequence=frame.body.sequence_id,
            demand_state=self._task_demand_state(
                frame, input_ledger, state_anchor, decision=decision, control=control,
            ),
        )

    def _record_task_progress(
        self, frame: NavigationFrame,
        input_ledger: InputApplicationLedger | None,
        state_anchor: StateAnchor | None,
        progress: tuple[ProgressEvidence, ...],
        *, decision: ActionRouteDecision | None = None,
        control: RouteControl | None = None,
    ) -> None:
        if not progress or self._retry_ledger is None:
            return
        self._handoff.record_task_progress(
            budget=self._retry_ledger,
            observation_sequence=frame.body.sequence_id,
            demand_state=self._task_demand_state(
                frame, input_ledger, state_anchor, decision=decision, control=control,
            ),
            progress=progress,
        )

    def _finalize_task_activity(
        self, frame: NavigationFrame,
    ) -> tuple[RecoveryActivityPermit | None, bool]:
        ledger = self._retry_ledger
        if ledger is None:
            return None, False
        was_ending = self._handoff.accepted_ending
        was_finalized = self._handoff.activity_finalized
        permit = self._handoff.finalize_task_activity(
            budget=ledger,
            observation_sequence=frame.body.sequence_id,
        )
        newly_exhausted = (
            permit.limit_status is not RecoveryLimitStatus.ALLOWED
            and not was_finalized
            and not was_ending
        )
        if newly_exhausted:
            request = self._handoff.stop_request
            if request is None or request.destination is not HandoffDestination.FAIL:
                raise ContractViolation(
                    "recovery limit did not stage a typed failure"
                )
            self._request_ending(
                HandoffDestination.FAIL, request.cause, request.reason,
                stopping_reason=request.reason,
            )
        pending_recovery = self._pending_planning_recovery
        self._pending_planning_recovery = None
        if pending_recovery is not None and not newly_exhausted:
            staged = self._handoff.request_recovery(
                request_id=(f"{self.session_id}/planning-recovery/"
                            f"{frame.body.sequence_id}"),
                destination=HandoffDestination.REPLAN,
                reason=pending_recovery.reason,
                cause=(StopCause.MOTION_UNSOLVABLE
                       if pending_recovery.cause is RetryCause.PLANNING
                       else StopCause.DEPENDENCY_CHANGED),
                retry_cause=pending_recovery.cause,
                budget=ledger,
                activity_permit=permit,
                recovery_identity=RecoveryIdentity(
                    frame.body.sequence_id, pending_recovery.reason),
            )
            if staged.limit_status not in {None, RecoveryLimitStatus.ALLOWED}:
                request = self._handoff.stop_request
                assert request is not None
                self._request_ending(
                    HandoffDestination.FAIL, request.cause, request.reason,
                    stopping_reason=request.reason,
                )
        return permit, newly_exhausted

    def _retain_satisfied_goal(
        self, frame: NavigationFrame, input_ledger: InputApplicationLedger | None,
        state_anchor: StateAnchor | None,
    ) -> bool:
        """Release an old body owner, while the same task continues to exist."""
        if (self._goal_requests.reach_policy is not GoalReachPolicy.KEEP_ACTIVE_ON_REACH
                or self._task_stop_requested() or self._pending_goal is not None
                or self._goal_motion_is_valid(frame)):
            return False
        observed = self._observed_goal(frame)
        if observed is None or observed.status is not ObservedGoalStatus.SATISFIED:
            return False
        request = self._request
        if (type(request) is SurfacePlanningRequest
                and self._direct_goal_request_id == request.request_id
                and surface_search_need(request)
                    is SurfaceSearchNeed.SAME_SUPPORT_LOCAL_GOAL
                and self._supervisor.incumbent_route is not None):
            self._supervisor.request_route_stop(StopCause.CANCELLED)
        if self._supervisor.route is None:
            handoff = self._supervisor.evaluate_quiescence(frame, input_ledger, state_anchor)
            if handoff.disposition is not HandoffDisposition.QUIESCENT:
                return False
        if not self._clear_active_execution():
            return False
        if self._handoff.stop_request is not None:
            # Reaching the goal retires the route without another terminal
            # executor decision. Finish its recovery with that real release
            # evidence, so the next knockback cannot inherit the old STOP.
            self._handoff.advance(
                frame, handoff=self._supervisor.last_handoff,
                goal_ready=True, start_ready=True, missing_cells=(),
                unavailable_reason="current_surface_unavailable",
                budget=self._retry_ledger,
            )
        if self._planning_coordinator is not None:
            self._planning_coordinator.cancel_work("goal_state_satisfied")
        self._end_session_waits()
        self._cancel_route_advice_need("goal_state_satisfied")
        if self._state is NavigationSessionState.STOPPING:
            self._transition(
                NavigationTransitionAction.RESUME_ACTIVE_IDLE_AFTER_HANDOFF,
                "goal_state_satisfied",
                handoff=self._supervisor.last_handoff,
            )
        else:
            self._continue_execution("goal_state_satisfied")
        self._begin_task_activity(frame, input_ledger, state_anchor)
        return True

    @property
    def has_owned_body_control(self) -> bool:
        return self._supervisor.has_owned_body_control(
            route_source_bound=self._source is not None)

    @property
    def diagnostics(self) -> NavigationDiagnostics:
        holders: list[str] = []
        phase = None
        kind = None
        action_index = None
        if self._edge_probe is not None and self._edge_probe.owned:
            holders.append("landing_edge_probe")
            phase = self._edge_probe.state.value
        activities = (() if self._frame is None else
                      self._supervisor.activities(self._frame, self._last_decision,
                                                  source_bound=self._source is not None))
        retained = self._supervisor.incumbent_route
        if retained is not None and self._source is not None:
            holders.append("route_executor")
            phase = retained.executor.state.value if phase is None else "overlap"
            route = retained.executor.route
            index = retained.executor.action_index
            if route is not None and 0 <= index < len(route.actions):
                kind = type(route.actions[index]).__name__
                action_index = index
        request = self._request
        goal_request = self._goal_requests.route_destination or request
        progress_owner = None
        if self._edge_probe is not None and self._edge_probe.owned:
            progress_owner = (
                f"landing-edge-probe/{self._edge_probe.goal_id}/"
                f"{self._edge_probe.goal_revision}"
            )
        elif self._active_route is not None:
            progress_owner = f"route/{self._active_route.route_id}"
        confirmed_tick = None
        if (self._control_anchor is not None
                and self._control_anchor.confirmed_control_tick_range is not None):
            confirmed_tick = self._control_anchor.confirmed_control_tick_range[1]
        body_progress = None
        if progress_owner is not None:
            progress_phase = (
                self._last_decision.reason_code
                if self._last_decision is not None else
                phase or self._reason
            )
            body_progress = BodyControlProgress(
                progress_owner,
                progress_phase,
                (0 if self._retry_ledger is None else
                 self._retry_ledger.progress_version),
                action_index,
                confirmed_tick,
                (40 if progress_phase in {
                    "recovering_grounded_verified_entry",
                    "settling_grounded_verified_entry",
                    "releasing_grounded_verified_entry",
                    "repreparing_grounded_verified_motion",
                } else None),
            )
        planning_diagnostics = (
            None if self._planning_coordinator is None or self._frame is None
            else self._planning_coordinator.diagnostics(self._frame)
        )
        return NavigationDiagnostics(
            self._state, tuple(holders), phase, kind, action_index,
            None if goal_request is None else goal_request.sequence,
            None if goal_request is None else goal_request.goal_revision,
            None if self._active_route is None else self._active_route.route_id,
            self._source is not None,
            None if self._pending_goal is None else self._pending_goal.goal_revision,
            None if self._last_decision is None else self._last_decision.state.value,
            None if self._edge_probe is None else self._edge_probe.ended_reason,
            self._task_damage_budget.maximum_expected_damage_points,
            self._movement_damage_spent_points,
            (0 if self._retry_ledger is None else
             dict(self._retry_ledger.recovery_cause_counts).get(
                 RetryCause.EXECUTION, 0,
             )),
            self._information_wait_frames, self._reason,
            self._supervisor.last_handoff,
            (None if self._supervisor.incumbent_route is None else
             self._supervisor.incumbent_route.route.route_id),
            (None if not self._supervisor.has_pending_route else
             self._supervisor.route.route.route_id),
            0,
            0,
            (None if self._pending_retry is None else self._pending_retry.request_id),
            (False if self._retry_ledger is None else
             self._retry_ledger.progress_capacity_exhausted),
            (() if self._risk_ledger is None else
             self._risk_ledger.snapshot_actions()),
            (0.0 if self._risk_ledger is None else
             self._risk_ledger.available_points),
            (0 if self._risk_ledger is None else
             self._risk_ledger.policy_revision),
            self._risk_submission_capacity_exhausted,
            None,
            (() if self._retry_ledger is None else
             self._retry_ledger.recovery_cause_counts),
            (0 if self._retry_ledger is None else
             self._retry_ledger.progress_version),
            (None if self._retry_ledger is None else
             self._retry_ledger.last_progress_evidence),
            self._recovery_wait_status,
            self._recovery_wait_capacity_exhausted,
            0,
            0,
            (),
            self._supervisor.support_fraction,
            self._lifecycle.transition_count,
            self._lifecycle.illegal_transition_count,
            body_progress,
            (() if self._retry_ledger is None else tuple(
                (token.wait_id, token.owner_id)
                for token in self._retry_ledger.active_waits()
            )),
            (
                planning_diagnostics is not None
                and planning_diagnostics.has_owned_work
            ),
            (True if planning_diagnostics is None else
             planning_diagnostics.work_identity_valid),
            (True if planning_diagnostics is None else
             planning_diagnostics.permit_identity_valid),
            (True if planning_diagnostics is None else
             planning_diagnostics.information_identity_valid),
            activities,
            (None if self._retry_ledger is None else
             self._retry_ledger.policy.kind),
            (0 if self._retry_ledger is None else
             self._retry_ledger.policy.maximum_recoveries),
            (0 if self._retry_ledger is None else
             self._retry_ledger.recovery_starts_in_window),
            (0 if self._retry_ledger is None else
             self._retry_ledger.total_recovery_starts),
            (None if self._retry_ledger is None else
             self._retry_ledger.recovery_limit_status),
            (None if self._retry_ledger is None else
             self._retry_ledger.recovery_starts_at_limit_decision),
            route_validation=self._route_validation,
            goal_surface_selected=self._goal_surface_diagnostics.get('selected'),
            goal_surface_missing_count=self._goal_surface_diagnostics.get('missing_count', 0),
            goal_surface_selection_tick=self._goal_surface_diagnostics.get('tick'),
            goal_surface_selection_region=self._goal_surface_diagnostics.get('region'),
        )

    def bind_source(self, source: IntentSourceV1) -> None:
        if type(source) is not IntentSourceV1:
            raise ContractViolation("navigation source must be ordered")
        if self._source is not None and self._source != source:
            raise ContractViolation("navigation session already has an input source")
        # Start imports before the first goal needs motion solving. Spawn is
        # asynchronous: the control frame never waits for worker readiness.
        self._ensure_motion_worker()
        self._source = source

    def attach_observation_adapter(
        self, adapter: NavigationObservationAdapter,
    ) -> None:
        """Bind a fresh session to the Runtime-owned world projection."""
        if type(adapter) is not NavigationObservationAdapter:
            raise ContractViolation("navigation world owner is invalid")
        if adapter is self._adapter:
            return
        if (self._frame is not None or self._request is not None
                or self._active_route is not None
                or self._state is not NavigationSessionState.READY):
            raise ContractViolation(
                "navigation world owner cannot change after session start"
            )
        self._adapter = adapter

    def unbind_source(self, source: IntentSourceV1) -> None:
        if type(source) is not IntentSourceV1 or self._source != source:
            raise ContractViolation("navigation source does not own this session")
        self._source = None
        if self._state in {
            NavigationSessionState.COMPLETE, NavigationSessionState.FAILED,
            NavigationSessionState.CANCELLED,
        }:
            # Runtime has released input. Retire the ended route only if
            # the latest body handoff also proves its responsibility is over.
            self._clear_active_execution()

    def _sync_terrain_inventory(self, snapshot: ObservationSnapshotV3) -> None:
        if self._terrain_change_policy is not None and self._terrain_change_policy.placement is not None:
            if (snapshot.inventory.status is FieldStatusV0.VALID
                    and snapshot.inventory.value is not None):
                spendable = spendable_placement_blocks(
                    snapshot.inventory.value,
                    self._terrain_change_policy.placement.material,
                )
                self._available_placement_blocks = spendable
                if self._planning_coordinator is not None:
                    self._planning_coordinator.observe_placement_inventory(spendable)
        if self._mining_tool_policy is not None:
            inventory = snapshot.inventory
            self._hotbar_mining_tools = (
                summarize_hotbar_mining_tools(inventory.value, self._mining_tool_policy)
                if inventory.status is FieldStatusV0.VALID and inventory.value is not None
                else ()
            )
            if self._planning_coordinator is not None:
                self._planning_coordinator.observe_mining_tools(self._hotbar_mining_tools)

    def ingest(self, snapshot: ObservationSnapshotV3) -> NavigationFrame:
        """Project one formal observation through this session's sole adapter."""
        self._reject_route_risk_reentry()
        if type(snapshot) is not ObservationSnapshotV3:
            raise ContractViolation("navigation session requires Observation V3")
        if (self._frame is not None
                and snapshot.sequence_id == self._frame.body.sequence_id
                and world_session_from_observation(snapshot) == self._frame.session):
            if ((self._terrain_change_policy is not None
                    and self._terrain_change_policy.placement is not None
                    and self._available_placement_blocks is None)
                    or (self._mining_tool_policy is not None
                        and self._hotbar_mining_tools is None)):
                self._sync_terrain_inventory(snapshot)
            return self._frame
        frame = self._adapter.ingest(snapshot)
        self._sync_terrain_inventory(snapshot)
        self._route_validation = None
        self._ground_navigation.observe(frame)
        self.observe(frame, frame.changed_cells)
        return frame

    def goal_surface(
        self, goal: GoalState,
    ) -> tuple[float, float, float] | None:
        """Query a standable surface position in the latest ingested frame without changing the goal."""
        if type(goal) is not GoalState:
            raise ContractViolation("goal surface query requires GoalState")
        if self._frame is None:
            return None
        details: dict = {}
        surface, _ = self._cached_surface_for_goal(self._frame, goal, diagnostics=details)
        return None if surface is None else details["surface_position"]

    def goal_surface_status(
        self, goal: GoalState,
    ) -> Literal["available", "needs_information", "unavailable"]:
        """Query support in the latest ingested frame without changing the goal."""
        if type(goal) is not GoalState:
            raise ContractViolation("goal surface query requires GoalState")
        if self._frame is None:
            return "needs_information"
        return self._goal_surface_status(self._frame, goal)

    def _goal_surface_status(
        self, frame: NavigationFrame, goal: GoalState,
    ) -> Literal["available", "needs_information", "unavailable"]:
        lookup = self._cached_surface_for_goal if frame is self._frame else self._surface_for_goal
        surface, missing = lookup(frame, goal)
        if surface is not None:
            return "available"
        return "needs_information" if missing else "unavailable"

    def motion_residual(
        self,
        snapshot: ObservationSnapshotV3,
        ledger: InputApplicationLedger,
    ) -> MotionResidualResult | None:
        """Compare one new body observation with the sole applied-input ledger."""
        if type(ledger) is not InputApplicationLedger:
            raise ContractViolation("navigation residual requires the Runtime input ledger")
        frame = self.ingest(snapshot)
        result = self._motion_residual.observe(snapshot, frame, ledger)
        if result is not None:
            self._residual_missing = (
                result.missing_cells
                if result.status is MotionResidualStatus.NEEDS_WORLD
                else ()
            )
        return result

    def execution_anchor(
        self,
        snapshot: ObservationSnapshotV3,
        ledger: InputApplicationLedger,
    ) -> StateAnchor | None:
        """Return a current, ledger-backed anchor for verified route motion."""
        self.motion_residual(snapshot, ledger)
        anchor = self._motion_residual.anchor
        own = snapshot.self_state.value
        if (anchor is None or own is None or own.movement_tick_id is None
                or anchor.session != world_session_from_observation(snapshot)
                or anchor.observation_sequence_id != snapshot.sequence_id
                or anchor.movement_tick_id != own.movement_tick_id):
            return None
        return anchor

    def body_handoff(
        self,
        snapshot: ObservationSnapshotV3,
        ledger: InputApplicationLedger,
    ) -> HandoffEvidence:
        """Confirm source release, finalizing verified acquisition ownership."""
        if self._closed:
            # Closing workers does not close the Runtime input source. The
            # driver still needs the just-returned body sample to release it.
            frame = self._adapter.ingest(snapshot)
            self._motion_residual.observe(snapshot, frame, ledger)
            anchor = self._motion_residual.anchor
            own = snapshot.self_state.value
            if (anchor is None or own is None or own.movement_tick_id is None
                    or anchor.session != frame.session
                    or anchor.observation_sequence_id != snapshot.sequence_id
                    or anchor.movement_tick_id != own.movement_tick_id):
                anchor = None
        else:
            frame = self.ingest(snapshot)
            anchor = self.execution_anchor(snapshot, ledger)
        self._control_ledger, self._control_anchor = ledger, anchor
        handoff = self._supervisor.evaluate_quiescence(frame, ledger, anchor)
        if (self._edge_probe is not None and self._edge_probe.owned
                and handoff.disposition is HandoffDisposition.QUIESCENT):
            # The driver can query release directly after a client failure,
            # without entering propose() again. Consume the same verified
            # probe exit before allowing its input source to disappear.
            self._finalize_probe_handoff(frame, handoff)
            # A suspended route shares the source but has its own lifecycle.
            # Probe release alone cannot authorize source release.
            handoff = self._supervisor.evaluate_quiescence(frame, ledger, anchor)
            if (handoff.disposition is HandoffDisposition.QUIESCENT
                    and self._supervisor.incumbent_route is not None):
                if not self._clear_active_execution():
                    return replace(handoff, disposition=HandoffDisposition.RETAIN,
                                   reason="route_release_waiting_for_evidence")
                if self._handoff.ending:
                    self._finish_pending_probe_terminal(handoff.reason)
        if (self._state in {
                NavigationSessionState.COMPLETE, NavigationSessionState.FAILED,
                NavigationSessionState.CANCELLED,
            }
                and self._source is None
                and handoff.disposition is HandoffDisposition.QUIESCENT):
            self._clear_active_execution()
        return handoff

    def external_motion_reentry(
        self, snapshot: ObservationSnapshotV3,
    ) -> ExternalMotionReentryDecision:
        """Decide whether the existing navigation owner can absorb a shove."""
        frame = self.ingest(snapshot)
        if not frame.body.is_on_ground:
            rejection = self._arm_flat_knockback(frame)
            return ExternalMotionReentryDecision(
                ExternalMotionReentryStatus.CONTINUE_NAVIGATION if rejection is None
                else ExternalMotionReentryStatus.REQUIRES_BODY_RECOVERY,
                rejection or "flat_ground_airborne_knockback_reentry",
            )
        if self._request is None or self._state in {
            NavigationSessionState.FAILED,
            NavigationSessionState.CANCELLED,
            NavigationSessionState.COMPLETE,
            NavigationSessionState.CLOSED,
        }:
            return ExternalMotionReentryDecision(
                ExternalMotionReentryStatus.REQUIRES_BODY_RECOVERY,
                "navigation_contract_unavailable",
            )
        support, missing = self._surface_for_body(frame)
        if support is None:
            return ExternalMotionReentryDecision(
                ExternalMotionReentryStatus.REQUIRES_BODY_RECOVERY,
                "current_support_unknown" if missing
                else "current_support_unavailable",
            )
        # The route executor already evaluates the observed continuous state on
        # its next decision.  Keeping that owner preserves the existing safety
        # checks and avoids turning every recoverable shove into a stop command.
        return ExternalMotionReentryDecision(
            ExternalMotionReentryStatus.CONTINUE_NAVIGATION,
            "current_support_allows_navigation_reentry",
        )

    @property
    def flat_knockback_active(self) -> bool:
        controller = self._flat_knockback_controller
        return controller is not None and controller.flat_knockback is not None

    def revalidate_flat_knockback(self, snapshot: ObservationSnapshotV3) -> None:
        if not self.flat_knockback_active or snapshot.self_state.value.is_on_ground:
            return
        frame = self.ingest(snapshot)
        rejection = self._flat_knockback_controller.revalidate_flat_knockback(
            frame, query_cache=self._query_cache_for(frame),
        )
        if rejection is not None:
            self._abort_flat_knockback(frame, rejection)

    def _abort_flat_knockback(self, frame: NavigationFrame, rejection: str) -> None:
        self._flat_knockback_controller.abort_flat_knockback(rejection)
        self._flat_knockback_controller = None
        self.flat_knockback_outcome = FlatKnockbackOutcome(
            frame.body.sequence_id, frame.body.movement_tick_id, None, rejection,
        )

    def _arm_flat_knockback(self, frame: NavigationFrame) -> str | None:
        request = self._request or self._goal_requests.route_destination
        incumbent = self._supervisor.incumbent_route
        rejection = "flat_knockback_navigation_unavailable"
        if (request is not None and self._state in {
                NavigationSessionState.EXECUTING, NavigationSessionState.PLANNING}
                and self._body_transfer is None and self._handoff.stop_request is None
                and incumbent is not None):
            executor = incumbent.executor
            controller = executor._controller
            rejection = "flat_knockback_action_not_ordinary_walk"
            if (not executor._actions_finished
                    and is_ordinary_walk_segment(executor.route.actions[executor.action_index])
                    and isinstance(controller, FixedRouteController)):
                goal = request.goal_state
                rejection = controller.verify_flat_knockback(
                    frame, observed_knockback_physics_state(frame),
                    None if goal is None else goal.region,
                    query_cache=self._query_cache_for(frame),
                )
                if rejection is None:
                    self._supervisor.discard_pending_route()
                    self._flat_knockback_controller = controller
                    self.flat_knockback_outcome = None
                    return None
        if self._flat_knockback_controller is not None:
            self._flat_knockback_controller.abort_flat_knockback(rejection)
        self._flat_knockback_controller = None
        return rejection

    def _resume_flat_knockback(self, frame, state_anchor, input_ledger) -> None:
        controller = self._flat_knockback_controller
        recovery = controller.flat_knockback
        controller.flat_knockback = None
        self._flat_knockback_controller = None
        projection, rejection = controller.flat_knockback_landing_projection(
            frame, recovery, self._query_cache_for(frame),
        )
        mode = None
        if projection is not None:
            incumbent = self._supervisor.incumbent_route
            current = self._request or self._goal_requests.route_destination
            same_destination = (
                incumbent is not None and current is not None
                and incumbent.route.source_request_id == current.request_id
            )
            can_resume = controller.can_resume_flat_knockback(frame, projection)
            if same_destination and can_resume and controller.flat_knockback_preserves_progress(projection):
                mode = "same_route"
            elif self._offer_flat_knockback_rejoin(frame, state_anchor, input_ledger):
                mode = "direct_rejoin"
            elif same_destination and can_resume and self._reanchor_flat_knockback(controller, projection, frame):
                mode = "reanchored_route"
            else:
                rejection = "flat_knockback_landing_rejoin_unavailable"
        self.flat_knockback_outcome = FlatKnockbackOutcome(
            frame.body.sequence_id, frame.body.movement_tick_id, mode, rejection,
        )
        if mode is None:
            controller.queue_ground_deviation()

    def _reanchor_flat_knockback(self, controller, projection, frame) -> bool:
        incumbent = self._supervisor.incumbent_route
        tracker, plan = incumbent.tracker, incumbent.route.validation_plan
        index = incumbent.action_index
        if plan is not None:
            # A rewind makes earlier tracking legs live again. Re-prove the
            # retired legs before lowering the tracker's progress floor.
            active = tracker._active_owner_dependencies
            restored = {
                leg.owner_ref: set(plan.dependencies_for_owner(leg.owner_ref))
                for action_plan in plan.action_plans if action_plan.action_index == index
                for leg in action_plan.legs
                if leg.end_progress_blocks > projection.progress and leg.owner_ref not in active
            }
            if restored:
                tracker._active_owner_dependencies = active | restored
                validation = tracker.validate(
                    frame.world, tuple(sorted(set().union(*restored.values()))),
                    action_index=index, ground_profile=self.profiles.ground,
                    ground_modes=self.profiles.ground_modes, query_cache=self._query_cache_for(frame),
                )
                if validation.disposition is ActiveRouteValidationDisposition.STOP:
                    tracker._active_owner_dependencies = active
                    return False
            tracker._last_progress[index] = projection.progress
            tracker._progress_epoch += 1
        controller.reanchor_flat_knockback(projection)
        return True

    def _offer_flat_knockback_rejoin(self, frame, state_anchor, input_ledger) -> bool:
        request = self._request
        destination = self._goal_requests.route_destination
        start, _ = self._surface_for_body(frame)
        if start is None:
            return False
        if request is not None:
            local = replace(request, start=start, work_identity=None)
        elif destination is not None:
            goal, _ = self._cached_surface_for_goal(frame, destination.goal_state)
            if goal is None:
                return False
            local = self._goal_request(
                destination.goal_id, destination.goal_revision, destination.goal_state,
                start, goal, frame,
                sequence=destination.sequence, request_id=destination.request_id,
                damage_budget=self._remaining_damage_budget(),
            )
        else:
            return False
        request_id = local.request_id
        local = replace(local, request_id=f"{request_id}/knockback-{frame.body.sequence_id}")
        admission = self._admitter.admit_ground_direct(
            local, frame, ground_profile=self.profiles.ground,
            ground_modes=self.profiles.ground_modes, query_cache=self._query_cache_for(frame),
            capability_identity=GroundCapabilityIdentity.from_profile(self.profiles.ground),
        )
        if admission.route is None:
            return False
        route = replace(admission.route, source_request_id=request_id)
        if not self._route_risk_admits(route, frame):
            return False
        # Rejoin the active destination from the sampled landing. This is a
        # local connection, so it neither completes nor acknowledges planner work.
        executor = ActionRouteExecutor(
            self.profiles.ground, self.profiles.action_profiles, self.profiles.ground_modes,
        )
        executor.start(route.action_route, frame, damage_budget=self._remaining_damage_budget())
        if not self._supervisor.offer_route(
                RouteControl(route, executor), frame, input_ledger, state_anchor):
            return False
        self._executor_reported_damage_points = 0.
        return True

    def _landing_preview_entry(
        self, frame: NavigationFrame,
    ) -> EntryObservation | None:
        """Select only the immediate landing whose ordinary evidence is missing."""
        executor = self._executor
        if not self._landing_preview or not frame.body.is_on_ground or executor is None:
            return None
        route = getattr(executor, "route", None)
        index = getattr(executor, "action_index", -1)
        if (route is None or not 0 <= index < len(route.actions) - 1
                or not action_spec(route.actions[index]).previews_successor_landing):
            return None
        upcoming = route.actions[index + 1]
        entry = action_spec(upcoming).entry_observation(
            upcoming, EntryObservationContext(frame, self._require_landing_sight))
        if entry is None or not entry.needs_acquisition_before_solve:
            return None
        if direct_drop_visual_evidence_sufficient(frame, entry.landing_cell):
            return None
        probe = self._edge_probe
        if (probe is not None and probe.owned
                and probe.landing_cell == entry.landing_cell):
            return None
        x, _, z = entry.landing_cell
        if math.hypot(
                x + .5 - frame.body.position[0],
                z + .5 - frame.body.position[2],
        ) > DIRECT_DROP_EVIDENCE_DISTANCE_BLOCKS + 1.0:
            return None
        return entry

    def _landing_preview_positions(self) -> tuple[BlockPos, ...]:
        frame = self._frame
        entry = None if frame is None else self._landing_preview_entry(frame)
        if entry is None:
            return ()
        assert self._executor is not None and self._active_route is not None
        # Reuse the probe's dependency calculation without starting acquisition.
        condition = check_action_precondition(
            self._active_route, self._executor.action_index + 1, frame,
            task_id=self._active_route.goal_id, require_landing_sight=self._require_landing_sight,
        )
        dependencies = (
            condition.acquisition.dependencies
            if condition.acquisition is not None else entry.dependencies
        )
        return tuple(dict.fromkeys((
            entry.landing_cell, *condition.missing_cells, *dependencies,
        )))[:8]

    def observation_request(self, *, max_positions: int = 128) -> ObservationRequestV3:
        if self.report.terminal:
            return ObservationRequestV3("navigation_v1")
        residual_missing = tuple(sorted(set(self._residual_missing)))
        planning_missing = tuple(sorted(
            set(self._snapshot_missing) - set(residual_missing)
        ))
        missing = residual_missing + planning_missing
        route_dependencies = self._supervisor.effective_dependencies
        preview_positions = self._landing_preview_positions()
        if self.flat_knockback_active:
            armed = self._flat_knockback_controller.flat_knockback
            preview_positions = tuple(dict.fromkeys((
                *flat_knockback_landing_cells(armed.landing.position, armed.route_level),
                *preview_positions,
            )))
        departure_dependencies: tuple[BlockPos, ...] = ()
        if (self._frame is not None and self._frame.body.is_on_ground
                and self._executor is not None):
            route = getattr(self._executor, "route", None)
            action_index = getattr(self._executor, "action_index", None)
            if (route is not None and type(action_index) is int
                    and 0 <= action_index < len(route.actions)):
                action = route.actions[action_index]
                entry = action_spec(action).entry_observation(action, self._frame)
                if entry is not None:
                    # Until the body really leaves the starting support, a
                    # changed landing support can still be answered by
                    # sneaking or stopping.  Recheck this small dependency set
                    # every frame instead of using the ordinary 20-tick map
                    # refresh interval.
                    current_precondition = self._current_action_precondition(
                        self._frame, through_grounded_departure=True,
                    )
                    departure_dependencies = tuple(dict.fromkeys(
                        (current_precondition.missing_cells
                         if current_precondition is not None
                         and current_precondition.status is
                            ActionPreconditionStatus.NEEDS_INFORMATION
                         else entry.dependencies)
                    ))[:16]
        if (not missing and not route_dependencies and not departure_dependencies
                and not preview_positions):
            return ObservationRequestV3("navigation_v1")
        if not self._adapter.has_frame:
            return ObservationRequestV3(
                "navigation_v1", tuple(dict.fromkeys((
                    *residual_missing, *preview_positions, *planning_missing,
                )))[:max_positions],
            )
        residual_request = ObservationRequestV3("navigation_v1")
        if residual_missing:
            residual_request, _ = self._adapter.air_request(
                residual_missing, max_positions=max_positions,
            )
        remaining = max_positions - len(residual_request.air_positions)
        probe_request = ObservationRequestV3("navigation_v1")
        if (remaining
                and self._edge_probe is not None
                and self._edge_probe.active
                and self._edge_probe.landing_cell in planning_missing):
            # An owned edge probe is already paying the movement cost to make
            # this exact cell visible.  Query it on every new frame instead of
            # waiting for the ordinary known-cell refresh interval.
            probe_positions = tuple(dict.fromkeys((
                self._edge_probe.landing_cell,
                *self._edge_probe.dependencies,
            )))[:remaining]
            probe_request = ObservationRequestV3(
                "navigation_v1", probe_positions,
            )
            planning_missing = tuple(
                position for position in planning_missing
                if position != self._edge_probe.landing_cell
            )
            remaining -= len(probe_positions)
        preview_request = ObservationRequestV3("navigation_v1")
        if preview_positions and remaining:
            # Like a probe, preview asks each frame rather than retrying the
            # adapter's ordinary known/unknown-cell observation schedule.
            preview_request = ObservationRequestV3(
                "navigation_v1", preview_positions[:remaining],
            )
            remaining -= len(preview_request.air_positions)
        departure_request = ObservationRequestV3("navigation_v1")
        if departure_dependencies and remaining:
            departure_request = ObservationRequestV3(
                "navigation_v1", departure_dependencies[:remaining],
            )
            remaining -= len(departure_request.air_positions)
        planning_request = ObservationRequestV3("navigation_v1")
        if planning_missing and remaining:
            unknown = tuple(
                position for position in planning_missing
                if self._frame is None
                or self._frame.world.cell(position).knowledge
                    is CellKnowledge.UNKNOWN
            )
            unknown_set = set(unknown)
            known = tuple(
                position for position in planning_missing
                if position not in unknown_set
            )
            unknown_request, _ = self._adapter.air_request(
                unknown, max_positions=remaining,
            ) if unknown else (ObservationRequestV3("navigation_v1"), ())
            known_capacity = remaining - len(unknown_request.air_positions)
            known_request, _ = self._adapter.air_request(
                known, max_positions=known_capacity, include_known=True,
            ) if known and known_capacity else (ObservationRequestV3("navigation_v1"), ())
            planning_request = merge_observation_requests((
                unknown_request, known_request,
            ))
        remaining -= len(planning_request.air_positions)
        dependency_request = ObservationRequestV3("navigation_v1")
        if route_dependencies and remaining:
            dependency_request, _ = self._adapter.air_request(
                route_dependencies,
                max_positions=min(16, remaining),
                include_known=True,
            )
        return merge_observation_requests((
            residual_request, probe_request, preview_request, departure_request,
            planning_request, dependency_request,
        ))

    def start(
        self,
        request: SurfacePlanningRequest,
        frame: NavigationFrame,
    ) -> None:
        if type(request) is not SurfacePlanningRequest:
            raise ContractViolation("navigation session requires a planning request")
        if type(frame) is not NavigationFrame:
            raise ContractViolation("navigation session requires a navigation frame")
        if self._closed:
            raise ContractViolation("navigation session is closed")
        if request.world_session != frame.session.value:
            raise ContractViolation("navigation request belongs to another world")
        if self._request is not None and request.sequence <= self._request.sequence:
            raise ContractViolation("navigation request generation did not advance")
        self._validate_successor_task_id(request.goal_id)
        self._goal_requests.select_reach_policy(request.reach_policy)
        self._goal_requests.select_urgency(request.urgency)
        new_risk_ledger = self._risk_ledger is None
        self._task_damage_budget = request.damage_budget
        if new_risk_ledger:
            self._movement_damage_spent_points = 0.0
        self._executor_reported_damage_points = 0.0
        self._ensure_task_retry_ledger(request.goal_id)
        if new_risk_ledger:
            budget = request.damage_budget
            self._risk_ledger = TaskRiskLedger(request.goal_id, budget)
        elif self._risk_ledger.task_id != request.goal_id:
            raise ContractViolation("navigation request changed risk task identity")
        self._pending_goal = None
        self._replace_request(request, frame, "request_started")

    def start_goal(
        self,
        goal_id: str,
        goal_revision: int,
        goal_state: GoalState,
        frame: NavigationFrame,
        *,
        maximum_expansions: int = 100_000,
        maximum_planning_seconds: float = 1.0,
        damage_budget: TaskDamageBudget | None = None,
        task_id: str | None = None,
        reach_policy: GoalReachPolicy = GoalReachPolicy.COMPLETE_ON_REACH,
        planning_policy: GoalPlanningPolicy = (
            GoalPlanningPolicy.BACKGROUND_PLANNER
        ),
        urgency: NavigationUrgency | None = None,
        motion: GoalMotion | None = None,
    ) -> None:
        self._validate_successor_task_id(goal_id if task_id is None else task_id)
        self._admit_command_event(NavigationSessionEvent.START_GOAL)
        self._start_goal_after_admission(
            goal_id, goal_revision, goal_state, frame,
            maximum_expansions=maximum_expansions,
            maximum_planning_seconds=maximum_planning_seconds,
            damage_budget=damage_budget,
            task_id=task_id,
            reach_policy=reach_policy,
            planning_policy=planning_policy,
            urgency=urgency,
            motion=motion,
        )

    def _start_goal_after_admission(
        self,
        goal_id: str,
        goal_revision: int,
        goal_state: GoalState,
        frame: NavigationFrame,
        *,
        maximum_expansions: int = 100_000,
        maximum_planning_seconds: float = 1.0,
        damage_budget: TaskDamageBudget | None = None,
        task_id: str | None = None,
        reach_policy: GoalReachPolicy | None = None,
        planning_policy: GoalPlanningPolicy | None = None,
        urgency: NavigationUrgency | None = None,
        motion: GoalMotion | None = None,
        scope_columns: tuple[int, int, int, int] | None = None,
    ) -> None:
        """Resolve current and goal support without creating point-goal state."""
        if self._request is not None:
            raise ContractViolation("navigation session already has a request")
        require_identifier(goal_id, "navigation goal id")
        if type(goal_revision) is not int or goal_revision < 0:
            raise ContractViolation("navigation goal revision is invalid")
        if type(goal_state) is not GoalState or type(frame) is not NavigationFrame:
            raise ContractViolation("navigation goal requires typed state and frame")
        self._set_goal_motion(motion, goal_revision)
        if reach_policy is not None and type(reach_policy) is not GoalReachPolicy:
            raise ContractViolation("navigation goal reach policy must be typed")
        if (planning_policy is not None
                and type(planning_policy) is not GoalPlanningPolicy):
            raise ContractViolation("navigation goal planning policy must be typed")
        if damage_budget is None:
            damage_budget = (TaskDamageBudget() if self._risk_ledger is None
                             else self._risk_ledger.budget)
        if type(damage_budget) is not TaskDamageBudget:
            raise ContractViolation("navigation goal damage budget must be typed")
        identity = goal_id if task_id is None else task_id
        require_identifier(identity, "navigation task id")
        if reach_policy is not None:
            self._goal_requests.select_reach_policy(reach_policy)
        if planning_policy is not None:
            if planning_policy is GoalPlanningPolicy.FOLLOW_ROUTE_ADVICE:
                self._goal_requests.revise_planning_policy(planning_policy)
            else:
                self._goal_requests.select_planning_policy(planning_policy)
        if urgency is not None:
            self._goal_requests.select_urgency(urgency)
        else:
            self._goal_requests.select_urgency(self._goal_requests.urgency)
        self._ensure_task_retry_ledger(identity, initial_support=(
            math.floor(frame.body.position[0]),
            math.floor(frame.body.position[1] + 1.0e-9),
            math.floor(frame.body.position[2]),
        ))
        self._goal_requests.bind_computation_scope(identity, frame.session.value)
        new_risk_ledger = self._risk_ledger is None
        if new_risk_ledger:
            self._risk_ledger = TaskRiskLedger(identity, damage_budget)
        elif self._risk_ledger.task_id != identity:
            raise ContractViolation("navigation goal changed risk task identity")
        elif self._risk_ledger.budget != damage_budget:
            self._risk_ledger.update_policy(
                damage_budget,
                revision=max(goal_revision, self._risk_ledger.policy_revision + 1),
            )
        self._task_damage_budget = damage_budget
        if new_risk_ledger:
            self._movement_damage_spent_points = 0.0
        self._executor_reported_damage_points = 0.0
        if self._goal_requests.planning_policy is GoalPlanningPolicy.FOLLOW_ROUTE_ADVICE:
            sequence = self._goal_requests.next_sequence()
            self._set_route_advice_destination(RouteAdviceDestination(
                goal_id, goal_revision, goal_state, f"{self.session_id}-destination-{sequence}", sequence,
                maximum_expansions, maximum_planning_seconds,
            ), frame)
            return
        goal_node, missing = self._cached_surface_for_goal(
            frame, goal_state, diagnostics=self._goal_surface_diagnostics,
        )
        if goal_node is None:
            self._frame = frame
            self._pending_goal = PendingGoalRevision(
                goal_id, goal_revision, goal_state, damage_budget,
                self._goal_requests.urgency,
            )
            self._snapshot_missing = missing
            self._transition(
                (NavigationTransitionAction.WAIT_FOR_INFORMATION
                 if missing else NavigationTransitionAction.MARK_FAILED),
                ("goal_surface_requires_information"
                 if missing else "goal_surface_unavailable"),
            )
            return
        start_node, start_missing = self._surface_for_body(frame)
        if start_node is None:
            self._frame = frame
            self._pending_goal = PendingGoalRevision(
                goal_id, goal_revision, goal_state, damage_budget,
                self._goal_requests.urgency,
            )
            self._snapshot_missing = start_missing
            self._transition(
                (NavigationTransitionAction.WAIT_FOR_INFORMATION
                 if start_missing else NavigationTransitionAction.MARK_FAILED),
                ("current_surface_requires_information"
                 if start_missing else "current_surface_unavailable"),
            )
            return
        request = self._goal_request(
            goal_id, goal_revision, goal_state, start_node, goal_node, frame,
            sequence=self._goal_requests.next_sequence(),
            scope_columns=scope_columns,
            maximum_expansions=maximum_expansions,
            maximum_planning_seconds=maximum_planning_seconds,
            damage_budget=damage_budget,
        )
        self._accept_goal_request(request, frame, "goal_started")

    def update_goal(
        self,
        goal_id: str,
        goal_revision: int,
        goal_state: GoalState,
        *,
        damage_budget: TaskDamageBudget | None = None,
        task_id: str | None = None,
        scope_columns: tuple[int, int, int, int] | None = None,
        planning_policy: GoalPlanningPolicy | None = None,
        motion: GoalMotion | None = None,
    ) -> bool:
        self._reject_route_risk_reentry()
        # A task whose ending request was already accepted must not revive,
        # but a late update is an expected lifecycle race. Reject it without
        # mutating either side's authoritative goal revision.
        if (self.report.terminal or self._handoff.accepted_ending
                or self._body_transfer is not None):
            return False
        if planning_policy is not None and type(planning_policy) is not GoalPlanningPolicy:
            raise ContractViolation("goal planning policy must be typed")
        if damage_budget is not None and type(damage_budget) is not TaskDamageBudget:
            raise ContractViolation("navigation goal damage budget must be typed")
        self._admit_command_event(NavigationSessionEvent.REVISE_GOAL)
        if self._frame is None:
            raise ContractViolation("surface goal update requires an active request")
        if (task_id is not None and (self._retry_ledger is None
                or self._retry_ledger.task_id != task_id)):
            raise ContractViolation("navigation goal changed task ledger identity")
        if (task_id is not None and (self._risk_ledger is None
                or self._risk_ledger.task_id != task_id)):
            raise ContractViolation("navigation goal changed risk task identity")
        route_destination = self._goal_requests.route_destination
        if (planning_policy is GoalPlanningPolicy.FOLLOW_ROUTE_ADVICE
                or (route_destination is not None and planning_policy is None)):
            return self._revise_route_advice_destination(
                goal_id, goal_revision, goal_state, damage_budget,
            )
        if route_destination is not None:
            if (goal_id != route_destination.goal_id or type(goal_revision) is not int
                    or goal_revision <= route_destination.goal_revision
                    or type(goal_state) is not GoalState):
                raise ContractViolation("navigation goal identity or revision is invalid")
            self._clear_route_advice_destination(self._frame)
        if self._request is None:
            pending = route_destination or self._pending_goal
            if pending is None:
                raise ContractViolation(
                    "surface goal update requires an active request"
                )
            if (goal_id != pending.goal_id or type(goal_revision) is not int
                    or goal_revision <= pending.goal_revision
                    or type(goal_state) is not GoalState):
                raise ContractViolation(
                    "navigation goal identity or revision is invalid"
                )
            if planning_policy is not None:
                self._goal_requests.revise_planning_policy(planning_policy)
            self._request_probe_stop(StopCause.GOAL_REVISED)
            self._end_information_wait()
            self._pending_goal = None
            self._snapshot_missing = ()
            self._start_goal_after_admission(
                goal_id, goal_revision, goal_state, self._frame,
                damage_budget=(damage_budget if damage_budget is not None else
                               (self._task_damage_budget if route_destination is not None
                                else pending.damage_budget)),
                task_id=self._retry_ledger.task_id,
                motion=motion,
                scope_columns=scope_columns,
                maximum_expansions=100_000 if route_destination is None else route_destination.maximum_expansions,
                maximum_planning_seconds=1.0 if route_destination is None else route_destination.maximum_planning_seconds,
            )
            return True
        if type(self._request) is not SurfacePlanningRequest:
            raise ContractViolation("surface goal update requires an active request")
        if (goal_id != self._request.goal_id
                or type(goal_revision) is not int
                or goal_revision <= self._request.goal_revision
                or type(goal_state) is not GoalState):
            raise ContractViolation("navigation goal identity or revision is invalid")
        self._set_goal_motion(motion, goal_revision)
        self._request_probe_stop(StopCause.GOAL_REVISED)
        if damage_budget is not None:
            self._task_damage_budget = damage_budget
            if (self._risk_ledger is not None
                    and self._risk_ledger.budget != damage_budget):
                self._risk_ledger.update_policy(
                    damage_budget,
                    revision=max(goal_revision,
                                 self._risk_ledger.policy_revision + 1),
                )
        if type(self._task_damage_budget) is not TaskDamageBudget:
            raise ContractViolation("navigation goal damage budget must be typed")
        next_budget = self._remaining_damage_budget()
        pending = PendingGoalRevision(
            goal_id, goal_revision, goal_state, next_budget,
            self._goal_requests.urgency,
        )
        next_request = self._goal_requests.advance(
            self.session_id,
            goal_id=goal_id,
            goal_revision=goal_revision,
            goal_state=goal_state,
            damage_budget=next_budget,
            scope_columns=scope_columns,
            planning_policy=planning_policy,
        )
        self._end_information_wait()
        self._update_motion_resubmit_pending()
        goal_node, missing = self._cached_surface_for_goal(
            self._frame, goal_state, diagnostics=self._goal_surface_diagnostics,
        )
        if goal_node is None:
            self._request = next_request
            if (missing
                    and self._goal_requests.planning_policy
                        is GoalPlanningPolicy.PROVED_LOCAL_DIRECT_THEN_BACKGROUND
                    and self._state is not NavigationSessionState.STOPPING
                    and self._supervisor.incumbent_route is not None
                    and self._ordinary_walk_can_continue_during_direct(
                        self._frame
                    )):
                self._pending_goal = pending
                self._snapshot_missing = missing
                self._direct_goal_request_id = None
                self._direct_planning_permit = None
                self._supervisor.discard_pending_route()
                if self._planning_coordinator is not None:
                    self._planning_coordinator.cancel_work(
                        "revised_ground_direct_requires_information",
                    )
                self._continue_execution(
                    "incumbent_continues_during_ground_direct_information",
                )
                return True
            if self._has_body_owner() or self._state is NavigationSessionState.STOPPING:
                self._stage_goal_revision_for_body_release(
                    pending, missing, "goal_revision_waits_for_body_owner",
                )
            else:
                self._pending_goal = pending
                self._snapshot_missing = missing
                self._transition(
                    (NavigationTransitionAction.WAIT_FOR_INFORMATION
                     if missing else NavigationTransitionAction.MARK_FAILED),
                    ("goal_surface_requires_information"
                     if missing else "goal_surface_unavailable"),
                )
            return True
        if self._current_risk_action_has_started():
            # A submitted damaging action already owns the body's immediate
            # future.  Planning from the pre-landing pose would either count
            # that same drop twice or reject the replacement because its
            # allowance is currently held.  Record the new target, ask the
            # incumbent to finish safely, then re-anchor and plan from the
            # observed landing state.
            self._request = replace(
                next_request,
                goal=goal_node,
            )
            if self._planning_coordinator is not None:
                self._planning_coordinator.cancel_work()
            self._stage_goal_revision_for_body_release(
                pending, (),
                "goal_revision_waits_for_risk_action_terminal",
            )
            return True
        if (self._state is not NavigationSessionState.STOPPING
                and self._action_owns_landing(self._frame)):
            # A plan made from a departing ledge or mid-air starts from takeoff
            # support and is refused. Commit the latest target; plan once landed.
            self._request = replace(next_request, goal=goal_node)
            if self._planning_coordinator is not None:
                self._planning_coordinator.cancel_work("goal_revision_waits_for_landing")
            self._pending_goal = pending
            self._snapshot_missing = ()
            self._revision_after_landing = self._executor.action_index
            self._continue_execution("goal_revision_waits_for_landing")
            return True
        start_node, start_missing = self._surface_for_body(self._frame)
        if start_node is None:
            self._request = replace(next_request, goal=goal_node)
            if self._has_body_owner() or self._state is NavigationSessionState.STOPPING:
                self._stage_goal_revision_for_body_release(
                    pending, start_missing, "goal_revision_waits_for_body_owner",
                )
            else:
                self._pending_goal = pending
                self._snapshot_missing = start_missing
                self._transition(
                    (NavigationTransitionAction.WAIT_FOR_INFORMATION
                     if start_missing else NavigationTransitionAction.MARK_FAILED),
                    ("current_surface_requires_information"
                     if start_missing else "current_surface_unavailable"),
                )
            return True
        request = replace(
            next_request,
            start=start_node,
            goal=goal_node,
        )
        if self._state is NavigationSessionState.STOPPING:
            self._request = request
            self._stage_goal_revision_for_body_release(
                pending, (), "goal_revision_waits_for_body_owner",
            )
            return True
        self._pending_goal = None
        self._revision_after_landing = None
        coordinator = self._planning_coordinator
        proved_ground_eligible = (
            surface_search_need(request) is SurfaceSearchNeed.SAME_SUPPORT_LOCAL_GOAL
            or self._can_attempt_ground_direct_request(request, self._frame)
        )
        if (not proved_ground_eligible
                and coordinator is not None and coordinator.has_owned_work
                and coordinator.work_identity.work_kind is AsyncWorkKind.PLANNING):
            self._request = request
            coordinator.revise_request(request)
            self._snapshot_missing = ()
            self._information.select_missing(())
            self._transition(NavigationTransitionAction.BEGIN_PLANNING, "goal_revised")
            return True
        self._accept_goal_request(
            request, self._frame, "goal_revised",
            preserve_active_route=self._executor is not None,
        )
        return True

    def _set_route_advice_destination(
        self, destination: RouteAdviceDestination, frame: NavigationFrame,
    ) -> None:
        self._cancel_route_advice_need("destination_changed")
        self._navigation_checkpoints.clear(frame, reason="destination_changed")
        self._advice_deviation_sequence = None
        self._goal_requests.revise_planning_policy(GoalPlanningPolicy.FOLLOW_ROUTE_ADVICE)
        self._goal_requests.route_destination = destination
        self._frame = frame
        self._pending_goal = None
        self._set_goal_motion(None, destination.goal_revision)
        self._ground_navigation.set_route_advice(None)
        self._ground_navigation.revise(destination.goal_revision)
        self._advice_accepted = self._advice_taken = None
        self._advice_failure = (None, None)
        self._advice_proved_position = None
        self._advice_reason = "route_advice_extension_required"
        self._advice_redirect_route_id = None
        self._reset_route_advice_work("route_advice_destination")

    def _clear_route_advice_destination(self, frame: NavigationFrame) -> None:
        self._cancel_route_advice_need("destination_changed")
        self._navigation_checkpoints.clear(frame, reason="destination_changed")
        self._goal_requests.route_destination = None
        self._ground_navigation.set_route_advice(None)
        self._supervisor.discard_pending_route()

    def _reset_route_advice_work(self, reason: str) -> None:
        if self._planning_coordinator is not None:
            self._planning_coordinator.cancel_work(reason)
        self._supervisor.discard_pending_route()
        self._direct_goal_request_id = None
        self._direct_planning_permit = None
        self._request = None
        self._snapshot_missing = ()
        self._information.select_missing(())
        self._advice_attempt = None
        if self._supervisor.incumbent_route is None:
            self._resume_planning_transition(self._frame, reason)
        else:
            self._continue_execution(reason)

    def _revise_route_advice_destination(
        self, goal_id: str, goal_revision: int, goal_state: GoalState,
        damage_budget: TaskDamageBudget | None,
    ) -> bool:
        previous = self._current_goal_target()
        if (previous is None or goal_id != previous.goal_id
                or type(goal_revision) is not int or goal_revision <= previous.goal_revision
                or type(goal_state) is not GoalState):
            raise ContractViolation("navigation goal identity or revision is invalid")
        if goal_state == previous.goal_state and (
                damage_budget is None or damage_budget == self._task_damage_budget):
            return False
        if damage_budget is not None:
            self._task_damage_budget = damage_budget
            if self._risk_ledger is not None and self._risk_ledger.budget != damage_budget:
                self._risk_ledger.update_policy(
                    damage_budget, revision=max(goal_revision, self._risk_ledger.policy_revision + 1),
                )
        sequence = self._goal_requests.next_sequence()
        self._request_probe_stop(StopCause.GOAL_REVISED)
        self._set_route_advice_destination(RouteAdviceDestination(
            goal_id, goal_revision, goal_state, f"{self.session_id}-destination-{sequence}", sequence,
            getattr(previous, 'maximum_expansions', 100_000),
            getattr(previous, 'maximum_planning_seconds', 1.0),
        ), self._frame)
        return True

    def update_route_advice(
        self, goal_id: str, goal_revision: int, *, route_version: int,
        points: tuple[tuple[float, float, float], ...], reaches_destination: bool,
        scope_columns: tuple[int, int, int, int] | None = None,
        strict_legs: tuple[StrictAdviceLeg, ...] = (),
        traversal_groups: tuple[tuple[int, int], ...] = (),
        endpoint_half_width: float | None = None,
    ) -> bool:
        """Store geometry for the current destination without changing its revision."""
        self._reject_route_risk_reentry()
        if (self.report.terminal or self._handoff.accepted_ending or self._body_transfer is not None):
            return False
        previous = self._current_goal_target()
        if (previous is None or previous.goal_id != goal_id or type(goal_revision) is not int
                or previous.goal_revision != goal_revision):
            return False
        if (type(route_version) is not int or route_version < 1 or type(reaches_destination) is not bool
                or type(points) is not tuple or any(
                    type(point) is not tuple or len(point) != 3
                    or any(type(value) not in (int, float) or not math.isfinite(value) for value in point)
                    for point in points)):
            raise ContractViolation("route advice requires a positive version and finite points")
        if scope_columns is not None and (
                type(scope_columns) is not tuple or len(scope_columns) != 4
                or any(type(value) is not int for value in scope_columns)
                or scope_columns[0] > scope_columns[1] or scope_columns[2] > scope_columns[3]):
            raise ContractViolation("route advice scope must be a column rectangle")
        if (type(strict_legs) is not tuple
                or any(type(leg) is not StrictAdviceLeg or not 0 <= leg.leg_index < len(points) - 1
                       for leg in strict_legs)
                or tuple(leg.leg_index for leg in strict_legs)
                    != tuple(sorted({leg.leg_index for leg in strict_legs}))):
            raise ContractViolation("route advice requires ordered strict legs within its points")
        if (type(traversal_groups) is not tuple or any(
                type(group) is not tuple or len(group) != 2
                or any(type(index) is not int for index in group)
                or not 0 <= group[0] < group[1] < len(points) for group in traversal_groups)):
            raise ContractViolation("route advice ground proof groups must span adjacent points")
        if endpoint_half_width is not None and (
                type(endpoint_half_width) not in (float, int)
                or not 0 < endpoint_half_width <= .5 or reaches_destination or len(points) < 2):
            raise ContractViolation("route advice completion half width requires a checkpoint endpoint")
        ground = self._ground_navigation
        advice = (GroundRouteAdvice(route_version, points, reaches_destination, scope_columns,
                                    strict_legs=strict_legs, traversal_groups=traversal_groups,
                                    endpoint_half_width=endpoint_half_width)
                  if len(points) >= 2 else GroundRouteAdvice(route_version, (), False))
        if ground.advice is not None and route_version <= ground.advice.version:
            if route_version < ground.advice.version:
                return False
            if advice != ground.advice:
                raise ContractViolation("route advice version content changed")
            return True
        if (not advice.points and ground.advice is None
                and (self._goal_requests.route_destination is not None
                     or self._state is not NavigationSessionState.NEEDS_INFORMATION)):
            return True
        self._admit_command_event(NavigationSessionEvent.UPDATE_ROUTE_ADVICE)
        if self._goal_requests.route_destination is None:
            if type(previous) is SurfacePlanningRequest:
                request_id, sequence = previous.request_id, previous.sequence
                self._goal_requests.observe_sequence(sequence)
            else:
                sequence = self._goal_requests.next_sequence()
                request_id = f"{self.session_id}-destination-{sequence}"
            self._set_route_advice_destination(RouteAdviceDestination(
                goal_id, goal_revision, previous.goal_state, request_id, sequence,
                getattr(previous, 'maximum_expansions', 100_000),
                getattr(previous, 'maximum_planning_seconds', 1.0),
            ), self._frame)
        if not advice.points:
            if self._supervisor.has_pending_route:
                pending = self._supervisor.route.route
                if self._advice_accepted is not None and self._advice_accepted.route_id == pending.route_id:
                    self._advice_accepted = None
                self._supervisor.discard_pending_route()
            self._snapshot_missing = ()
        accepted = self._advice_accepted
        self._advice_redirect_route_id = (
            accepted.route_id if accepted is not None
            and not self._advice_still_covers_endpoint(advice, ground.progress.accepted_position)
            else None
        )
        ground.set_route_advice(advice)
        if not advice.points or ground.progress.local_missing:
            ground.progress = replace(ground.progress, local_missing=())
            self._information.select_missing(())
            self._end_information_wait()
        self._advice_attempt = None
        self._advice_reason = None
        self._advice_failure = (None, None)
        self._advice_proved_position = None
        return True

    def _goal_request(
        self,
        goal_id: str,
        goal_revision: int,
        goal_state: GoalState,
        start_node: SurfaceNodeId,
        goal_node: SurfaceNodeId,
        frame: NavigationFrame,
        *,
        sequence: int,
        request_id: str | None = None,
        scope_columns: tuple[int, int, int, int] | None = None,
        maximum_expansions: int = 100_000,
        maximum_planning_seconds: float = 1.0,
        damage_budget: TaskDamageBudget = TaskDamageBudget(),
    ) -> SurfacePlanningRequest:
        return SurfacePlanningRequest(
            sequence, request_id or f"{self.session_id}-request-{sequence}", goal_id, goal_revision,
            frame.session.value, start_node, goal_node,
            maximum_expansions=maximum_expansions,
            initial_resources=ResourceState((
                ("food_points", float(frame.body.food_points)),
            )),
            goal_state=goal_state,
            damage_budget=damage_budget,
            maximum_planning_seconds=maximum_planning_seconds,
            reach_policy=self._goal_requests.reach_policy,
            urgency=self._goal_requests.urgency,
            scope_columns=scope_columns,
        )

    def _remaining_damage_budget(self) -> TaskDamageBudget:
        if self._risk_ledger is not None:
            return TaskDamageBudget(
                self._risk_ledger.budget.risk_policy_id,
                self._risk_ledger.available_points,
            )
        return TaskDamageBudget(
            self._task_damage_budget.risk_policy_id,
            max(
                0.0,
                self._task_damage_budget.maximum_expected_damage_points
                - self._movement_damage_spent_points,
            ),
        )

    @property
    def remaining_damage_budget(self) -> TaskDamageBudget:
        return self._remaining_damage_budget()

    def _record_completed_movement_damage(
        self, reported_points: float | None = None, *,
        control: RouteControl | None = None,
    ) -> None:
        if control is not None:
            # At most incumbent and pending can contribute. Retired controls
            # disappear from this accounting on the next consumed decision.
            owned_ids = {
                id(item.executor) for item in (
                    self._supervisor.incumbent_route, self._supervisor.route,
                ) if item is not None
            }
            self._route_reported_damage_points = {
                key: value for key, value in self._route_reported_damage_points.items()
                if key in owned_ids
            }
            reported = getattr(control.executor, "completed_movement_damage_points", 0.0)
            previous = self._route_reported_damage_points.get(id(control.executor), 0.0)
            if reported + 1.0e-9 < previous:
                raise ContractViolation("movement damage accounting regressed")
            self._movement_damage_spent_points += max(0.0, reported - previous)
            self._route_reported_damage_points[id(control.executor)] = reported
            return
        if reported_points is None:
            if self._executor is None:
                return
            reported = getattr(
                self._executor, "completed_movement_damage_points", 0.0,
            )
        else:
            if (type(reported_points) not in (int, float)
                    or not math.isfinite(reported_points)
                    or reported_points < 0):
                raise ContractViolation("reported movement damage is invalid")
            reported = float(reported_points)
        if reported + 1.0e-9 < self._executor_reported_damage_points:
            raise ContractViolation("movement damage accounting regressed")
        self._movement_damage_spent_points += max(
            0.0, reported - self._executor_reported_damage_points,
        )
        self._executor_reported_damage_points = reported

    @staticmethod
    def _route_expected_damage_points(route: ActiveRoute) -> float:
        return sum(action_spec(action).expected_damage_points(action)
                   for action in route.action_route.actions)

    def _record_retry_route_progress(
        self, frame: NavigationFrame, decision: ActionRouteDecision,
        control: RouteControl,
    ) -> tuple[ProgressEvidence, ...]:
        ledger = self._retry_ledger
        route = control.route
        if ledger is None or route is None:
            return ()
        evidence: list[ProgressEvidence] = []
        previous_index = (
            self._last_retry_action_index
            if self._last_retry_route_id == route.route_id else None
        )
        if previous_index is not None and decision.action_index > previous_index:
            if (self._completed_acquisition is not None
                    and self._completed_acquisition.action_index
                        < decision.action_index):
                self._completed_acquisition = None
            for index in range(previous_index, decision.action_index):
                action = route.action_route.actions[index]
                fingerprint = ACTION_REGISTRY.for_type(type(action)).progress_fingerprint(action)
                action_id = f"{type(action).__name__}/{fingerprint}"
                evidence.append(ProgressEvidence(
                    ProgressKind.ACTION_COMPLETED,
                    frame.body.sequence_id, action_id=action_id,
                ))
        self._last_retry_route_id = route.route_id
        self._last_retry_action_index = decision.action_index
        if not frame.body.is_on_ground:
            return tuple(evidence)
        position = frame.body.position
        cell = (math.floor(position[0]),
                math.floor(position[1] + 1.0e-9),
                math.floor(position[2]))
        if cell == self._last_retry_body_cell:
            return tuple(evidence)
        self._last_retry_body_cell = cell
        node, _ = self._surface_for_body(frame)
        if node is None:
            return tuple(evidence)
        corridor = tuple(
            (item.column_x, item.vertical_band, item.column_z)
            for item in route.corridor.node_ids
            if type(item) is SurfaceNodeId
        )
        support = (node.column_x, node.vertical_band, node.column_z)
        evidence.append(ProgressEvidence(
            ProgressKind.ROUTE_FRONTIER, frame.body.sequence_id,
            support=support, valid_corridor=corridor,
        ))
        return tuple(evidence)

    def _reserve_route_risk(
        self, route_control: RouteControl,
        decision: ActionRouteDecision,
    ) -> tuple[RiskReservationStatus | None, str | None]:
        ledger = self._risk_ledger
        route = route_control.route
        if ledger is None or not decision.submit_input:
            return None, None
        if not 0 <= decision.action_index < len(route.action_route.actions):
            return None, None
        action = route.action_route.actions[decision.action_index]
        spec = action_spec(action)
        if not spec.tracks_damage:
            return None, None
        key = (f"{route.source_request_id}/{route.route_id}",
               decision.action_index)
        record = (None if self._risk_action_id is None else
                  ledger.action(self._risk_action_id))
        if (self._risk_action_key != key or record is None
                or record.state is RiskActionState.RELEASED):
            self._risk_action_key = key
            self._risk_action_id = ledger.next_action_id()
        expected = spec.expected_damage_points(action)
        result = ledger.reserve(
            self._risk_action_id, expected,
            policy_revision=ledger.policy_revision,
        )
        if (result.status in {RiskReservationStatus.RESERVED,
                              RiskReservationStatus.EXISTING}
                and self._frame is not None):
            ledger.observe_health(
                self._risk_action_id,
                observation_sequence=self._frame.body.sequence_id,
                health_points=self._frame.body.health_points,
                on_ground=self._frame.body.is_on_ground,
            )
        return result.status, self._risk_action_id

    @staticmethod
    def _needs_same_frame_stop_protection(
        advance: BodyFrameAdvance,
    ) -> bool:
        """Return whether this owner can depart before the next observation.

        An ordinary ground controller already produced a safe command for the
        current observation.  Its stop request takes effect on the following
        frame.  Verified or legacy air actions can cross an irreversible
        boundary with this frame's command, so they keep the existing
        same-frame protection path.
        """
        control = advance.route_advance.control
        executor = control.executor
        route = executor.route
        index = advance.route_advance.decision.action_index
        if route is None or not 0 <= index < len(route.actions):
            return False
        action = route.actions[index]
        return (
            executor.active_verified_entry_state() is not None
            or action_spec(action).stop_hold.same_frame_protection
        )

    def _plan_revision_after_landing(self, frame: NavigationFrame) -> None:
        """Plan the pending goal from actual support after the airborne action ends."""
        pending = self._pending_goal
        if pending is None or self._handoff.stop_request is not None or self._request is None:
            return
        goal_node, goal_missing = self._cached_surface_for_goal(
            frame, pending.goal_state, diagnostics=self._goal_surface_diagnostics,
        )
        if goal_node is None:
            if self._has_body_owner() or self._state is NavigationSessionState.STOPPING:
                self._stage_goal_revision_for_body_release(
                    pending, goal_missing, "goal_revision_waits_for_body_owner",
                )
            else:
                self._snapshot_missing = goal_missing
                self._transition(
                    (NavigationTransitionAction.WAIT_FOR_INFORMATION
                     if goal_missing else NavigationTransitionAction.MARK_FAILED),
                    ("goal_surface_requires_information"
                     if goal_missing else "goal_surface_unavailable"),
                )
            return
        start_node, _ = self._surface_for_body(frame)
        if start_node is None:
            return
        self._pending_goal = None
        self._accept_goal_request(
            replace(self._request, start=start_node, goal=goal_node), frame, "goal_revised",
            preserve_active_route=self._executor is not None,
        )

    def _strict_action_owns_landing(self) -> bool:
        """Avoid planning from takeoff support while a strict action still owns landing."""
        route = getattr(self._executor, "route", None)
        index = getattr(self._executor, "action_index", -1)
        if (route is None or not 0 <= index < len(route.actions)
                or self._current_risk_action_has_started()
                or self._handoff.stop_request is not None
                or (self._retry_ledger is not None
                    and self._retry_ledger.active_recovery_id is not None)
                or (self._coordinator is not None
                    and self._coordinator.recovering_grounded_entry)):
            return False
        return getattr(route.actions[index], "fixed_route", None) is None

    def _ground_traversal_owns_landing(self, frame: NavigationFrame) -> bool:
        """Avoid replacing a verified drop traversal once departure has begun."""
        if (self._executor is None
                or self._current_risk_action_has_started()
                or self._handoff.stop_request is not None
                or (self._retry_ledger is not None
                    and self._retry_ledger.active_recovery_id is not None)
                or (self._coordinator is not None
                    and self._coordinator.recovering_grounded_entry)):
            return False
        return self._executor.ground_traversal_owns_landing(frame)

    def _action_owns_landing(self, frame: NavigationFrame) -> bool:
        return (
            (not frame.body.is_on_ground and self._strict_action_owns_landing())
            or self._ground_traversal_owns_landing(frame)
        )

    def holds_landing_responsibility(self) -> bool:
        """Return whether the active action owns landing before a new route may replace it."""
        frame = self._adapter.latest_frame or self._frame
        return (
            frame is not None
            and frame.world._is_current()
            and self._state is not NavigationSessionState.STOPPING
            and self._action_owns_landing(frame)
        )

    def current_goal_uses_background_planning(self) -> bool:
        """True when the currently submitted goal relies on background planning (not direct walk)."""
        if self.report.terminal:
            return False
        request = self._request
        if request is None:
            return False
        if self._direct_goal_request_id == request.request_id:
            return False
        if self.planning_in_progress or self._state is NavigationSessionState.PLANNING:
            return True
        route = self._active_route
        if route is not None and route.source_request_id == request.request_id:
            return route.work_identity is not None
        return (
            request.work_identity is not None
            or (route is not None and route.work_identity is not None)
        )

    def current_goal_is_cross_height(self) -> bool:
        """True when the current planning request spans different vertical bands."""
        if self.report.terminal:
            return False
        request = self._request
        return (
            type(request) is SurfacePlanningRequest
            and request.start.vertical_band != request.goal.vertical_band
        )

    def background_replacement_in_flight(self) -> bool:
        """True while the current background-planned goal revision is still planning or awaiting handoff."""
        if self.report.terminal or not self.current_goal_uses_background_planning():
            return False
        if (self.planning_in_progress
                or self._state is NavigationSessionState.PLANNING
                or self._pending_goal is not None
                or self._supervisor.has_pending_route):
            return True
        stop = self._handoff.stop_request
        return stop is not None and stop.destination is HandoffDestination.REPLAN

    def _current_risk_action_has_started(self) -> bool:
        ledger = self._risk_ledger
        if ledger is None or self._risk_action_id is None \
                or self._executor is None:
            return False
        record = ledger.action(self._risk_action_id)
        return record is not None and (
            record.state is RiskActionState.COMMITTED
            or (record.state is RiskActionState.RESERVED
                and bool(record.submitted_sequences))
        )

    def _release_unselected_risk(
        self, proposal: NavigationSessionProposal,
    ) -> None:
        action_id = proposal.risk_action_id
        if action_id is None or self._risk_ledger is None:
            return
        if self._risk_ledger.release_unstarted(
            action_id, RiskReleaseEvidence.ARBITRATION_LOST,
        ) and self._risk_action_id == action_id:
            self._risk_action_id = None
            self._risk_action_key = None

    def _risk_checked_decision(
        self, advance: BodyFrameAdvance,
        frame: NavigationFrame, state_anchor: StateAnchor | None,
        input_ledger: InputApplicationLedger | None,
    ) -> tuple[BodyFrameAdvance, str | None]:
        route_control = advance.route_advance.control
        decision = advance.route_advance.decision
        status, action_id = self._reserve_route_risk(route_control, decision)
        if status in {None, RiskReservationStatus.RESERVED,
                      RiskReservationStatus.EXISTING}:
            return advance, action_id
        self._risk_failure_reason = f"risk_{status.value}"
        self._request_ending(HandoffDestination.FAIL, StopCause.CANCELLED,
                             self._risk_failure_reason)
        # The incumbent still owns the body. Its cancel path must provide the
        # protective input until Runtime verifies that it can be retired.
        return self._supervisor.stop_protection(
            advance, frame, input_ledger, state_anchor,
        current_scope=self.current_computation_scope,
                remaining_damage_points=self._remaining_damage_budget().maximum_expected_damage_points), None

    def _commit_applied_risk(
        self, frame: NavigationFrame,
        input_ledger: InputApplicationLedger | None,
    ) -> None:
        ledger = self._risk_ledger
        if ledger is None:
            return
        if input_ledger is not None:
            for action in ledger.snapshot_actions():
                if action.state is not RiskActionState.RESERVED:
                    continue
                for sequence in action.submitted_sequences:
                    record = input_ledger.record(sequence)
                    if record is not None and record.applied_ticks:
                        ledger.commit(action.action_id, RiskCommitEvidence(
                            RiskCommitKind.APPLIED_COMMAND,
                            control_sequence=sequence,
                            movement_tick_id=record.applied_ticks[0],
                        ))
                        break
        if not frame.body.is_on_ground and self._risk_action_id is not None:
            action = ledger.action(self._risk_action_id)
            if action is not None and action.state is RiskActionState.RESERVED:
                ledger.commit(action.action_id, RiskCommitEvidence(
                    RiskCommitKind.OBSERVED_DEPARTURE,
                    observation_sequence=frame.body.sequence_id,
                ))
        for action in ledger.snapshot_actions():
            if action.state in {RiskActionState.RESERVED,
                                RiskActionState.COMMITTED}:
                ledger.observe_health(
                    action.action_id,
                    observation_sequence=frame.body.sequence_id,
                    health_points=frame.body.health_points,
                    on_ground=frame.body.is_on_ground,
                )

    def _close_finished_risk(
        self, frame: NavigationFrame,
        decision: ActionRouteDecision | None,
    ) -> None:
        ledger = self._risk_ledger
        if ledger is None or not frame.body.is_on_ground:
            return
        terminal = decision is None or decision.state in {
            ActionRouteState.COMPLETE, ActionRouteState.CANCELLED,
            ActionRouteState.FAILED, ActionRouteState.BLOCKED,
            ActionRouteState.UNSUPPORTED, ActionRouteState.INPUT_LOST,
            ActionRouteState.NEEDS_REPLAN,
        }
        for action in ledger.snapshot_actions():
            if action.state is not RiskActionState.COMMITTED:
                continue
            if (action.action_id != self._risk_action_id
                    or terminal
                    or (self._risk_action_key is not None
                        and decision is not None
                        and decision.action_index != self._risk_action_key[1])):
                ledger.close_health_window(
                    action.action_id, on_ground=True,
                )

    def _landing_acquisition_pending(self) -> bool:
        probe = self._edge_probe
        return (
            probe is not None
            and probe.owned
            and probe.landing_cell in self._snapshot_missing
        )

    def _current_action_precondition(
        self, frame: NavigationFrame, *,
        through_grounded_departure: bool = False,
        action_index: int | None = None,
    ) -> ActionPreconditionResult | None:
        route = self._active_route
        executor = self._executor
        if (route is None or executor is None
                or self._state is NavigationSessionState.STOPPING):
            return None
        choice = select_current_boundary(
            route, getattr(executor, "action_index", None), action_index, frame,
            started=(hasattr(executor, "current_verified_action_started")
                     and executor.current_verified_action_started()),
            through_grounded_departure=through_grounded_departure,
        )
        if choice is None:
            return None
        task_id = (
            self._retry_ledger.task_id
            if self._retry_ledger is not None else route.goal_id
        )
        return check_action_precondition(
            route, choice.action_index, frame,
            task_id=task_id, edge_probe=self._edge_probe,
            acquisition_grant=self._completed_acquisition,
            require_landing_sight=self._require_landing_sight,
        )

    def _upcoming_action_precondition_index(
        self, frame: NavigationFrame,
    ) -> int | None:
        """Select the next acquisition without granting strict entry."""
        executor = self._executor
        active_route = self._active_route
        action_route = (
            None if executor is None else getattr(executor, "route", None)
        )
        if (executor is None or active_route is None or action_route is None
                or action_route is not active_route.action_route):
            return None
        probe = self._edge_probe
        binding = (None if probe is None or not probe.owned else
                   (probe.route_id, probe.route_revision, probe.action_index))
        choice = select_upcoming_boundary(
            active_route, executor.action_index, frame,
            probe_binding=binding, grant=self._completed_acquisition,
            require_landing_sight=self._require_landing_sight,
        )
        return None if choice is None else choice.action_index

    def _clear_pending_action_boundary(self) -> None:
        """Revoke staged strict entry when its owning intent is withdrawn."""
        seen: set[int] = set()
        for control in (
            self._supervisor.incumbent_route,
            self._supervisor.route,
        ):
            if control is None or id(control) in seen:
                continue
            seen.add(id(control))
            control.executor.clear_pending_action_boundary()

    def _begin_action_acquisition(
        self, result: ActionPreconditionResult, frame: NavigationFrame,
    ) -> bool:
        spec = result.acquisition
        if (result.status is not ActionPreconditionStatus.NEEDS_ACQUISITION
                or spec is None):
            raise ContractViolation(
                "action acquisition requires a typed acquisition result"
            )
        probe = self._edge_probe
        if probe is not None and probe.belongs_to_action(
                spec.route_id, spec.route_revision, spec.action_index):
            self._snapshot_missing = result.missing_cells
            self._transition(NavigationTransitionAction.WAIT_FOR_INFORMATION, result.reason)
            return True
        if probe is not None and probe.owned:
            self._request_probe_stop(StopCause.ROUTE_REPLACED)
            return False
        route = self._active_route
        if (route is None
                or (route.route_id, route.route_revision)
                    != (spec.route_id, spec.route_revision)
                or not 0 <= spec.action_index < len(route.action_route.actions)):
            raise ContractViolation(
                "action acquisition does not match the active route"
            )
        action = route.action_route.actions[spec.action_index]
        entry = action_spec(action).entry_observation(
            action, EntryObservationContext(frame, self._require_landing_sight))
        if entry is None or entry.entry_window is None:
            raise ContractViolation(
                "action acquisition requires an observation entry window"
            )
        self._edge_probe = LandingEdgeProbe(
            spec.goal_id,
            spec.goal_revision,
            spec.landing_cell,
            frame.body.sequence_id,
            acquisition_id=spec.acquisition_id,
            route_id=spec.route_id,
            route_revision=spec.route_revision,
            action_index=spec.action_index,
            world_session=spec.world_session,
            geometry_revision=spec.geometry_revision,
            dependencies=spec.dependencies,
            entry_window=entry.entry_window,
        )
        self._snapshot_missing = result.missing_cells
        self._transition(NavigationTransitionAction.WAIT_FOR_INFORMATION, result.reason)
        if self._retry_ledger is not None:
            self._end_information_wait()
        return True

    def _resolve_pending_retry(self, frame: NavigationFrame) -> None:
        pending = self._handoff.stop_request
        assert pending is not None
        incumbent = self._supervisor.incumbent_route
        prepared = (
            self._can_prepare_recovery_successor()
            and self._request.request_id != incumbent.route.source_request_id
            and (self._planning_coordinator is None
                 or not self._planning_coordinator.connection_refusal_needs_recovery_reanchor(
                     pending.recovery_identity))
        )
        reanchor_prepared = prepared and self._state is NavigationSessionState.STOPPING
        if not self._clear_active_execution():
            if self._can_prepare_recovery_successor():
                incumbent = self._supervisor.incumbent_route
                assert incumbent is not None and self._request is not None
                if prepared:
                    # Keep checking release on every frame even after a
                    # successor request exists. Preparation never owns body.
                    return
                start, _ = self._surface_for_body(frame)
                if (frame.body.is_on_ground and start is not None
                        and frame.body.velocity_blocks_per_second[1] <= 0.0
                        and start != self._request.goal
                        and not incumbent.requires_safe_handoff(frame)):
                    assert pending.request_id is not None
                    assert pending.recovery_identity is not None
                    self._stopped_incumbent_route_id = incumbent.route.route_id
                    incumbent.request_stop(pending.cause)
                    self._reissue_request_from_current(
                        frame, pending.reason, source_event_id=pending.request_id,
                        retry_trigger=PlanningRetryTrigger.RECOVERY_REANCHOR,
                        retry_cause=pending.retry_cause or RetryCause.PLANNING,
                        planning_permit=PlanningAttemptPermit(
                            f"{pending.request_id}/permit", self._retry_ledger.task_id,
                            self._request.goal_revision, pending.request_id,
                            PlanningAttemptPermitKind.RETRY, pending.recovery_identity,
                        ),
                        computation_invalidation=ComputationInvalidationCause.NEW_STATE_ANCHOR,
                        context_cause=pending.cause,
                    )
                return
            if (self._edge_probe is not None
                    and self._edge_probe.owned
                    and self._request_probe_stop(
                        StopCause.DEPENDENCY_CHANGED,
                    )):
                return
            self._transition(
                NavigationTransitionAction.BEGIN_STOPPING,
                "route_release_waiting_for_evidence",
            )
            return
        if self._pending_goal is not None:
            self._resume_pending_goal(frame)
            return
        start, missing = self._surface_for_body(frame)
        recovery_missing = tuple(cell for cell in pending.missing_cells
                                 if frame.world.cell(cell).knowledge is CellKnowledge.UNKNOWN)
        resolution = self._handoff.advance(
            frame, handoff=self._supervisor.last_handoff,
            goal_ready=True, start_ready=start is not None,
            missing_cells=tuple(sorted(set(missing) | set(recovery_missing))),
            unavailable_reason="current_surface_unavailable",
            budget=self._retry_ledger,
        )
        if resolution is None:
            return
        if resolution.destination is HandoffDestination.REPLAN:
            if self._goal_requests.route_destination is not None and self._request is None:
                self._advice_attempt = None
                self._resume_planning_transition(frame, resolution.reason)
                return
            if prepared:
                if reanchor_prepared:
                    # This successor was discarded before it owned input.
                    # Its retry permit was already spent; release supplies
                    # fresh observed progress for a normal re-anchor.
                    self._reissue_request_from_current(
                        frame, "recovery_body_released_after_successor_refusal",
                        computation_invalidation=ComputationInvalidationCause.NEW_STATE_ANCHOR,
                    )
                    return
                planning = self._planning_coordinator
                work = None if planning is None else planning.diagnostics(frame)
                if (work is None or not work.has_owned_work
                        or not work.work_identity_valid
                        or not work.permit_identity_valid
                        or work.request_id != self._request.request_id
                        or work.goal_revision != self._request.goal_revision):
                    # Information may have completed the prepared work before
                    # this release. Start real work from the released body.
                    self._reissue_request_from_current(
                        frame, "recovery_body_released_after_planning_work_ended",
                        computation_invalidation=ComputationInvalidationCause.NEW_STATE_ANCHOR,
                    )
                    return
                identity = planning.work_identity
                if identity is not None and identity.work_kind is AsyncWorkKind.INFORMATION:
                    # The plan already handed off to information. Keep that
                    # state so the next observed fact can resume real planning.
                    self._transition(
                        NavigationTransitionAction.WAIT_FOR_INFORMATION,
                        "recovery_body_released_during_information",
                    )
                    return
                # The existing request already spent this recovery's permit.
                # Normal release only ends body responsibility; it need not
                # retire independently prepared planning work.
                self._transition(NavigationTransitionAction.BEGIN_PLANNING,
                                 "recovery_body_released_during_planning")
                return
            if (pending.cause is StopCause.GOAL_POSITION_NOT_REACHED
                    and (type(self._request) is not SurfacePlanningRequest
                         or start != self._request.goal)):
                self._transition(
                    NavigationTransitionAction.MARK_FAILED,
                    "normal_landing_goal_continuation_local_path_unavailable",
                )
                return
            planning_permit = None
            if resolution.planning_permit_kind is PlanningAttemptPermitKind.RETRY:
                if (resolution.request_id is None
                        or resolution.recovery_identity is None
                        or resolution.handoff is None
                        or self._request is None):
                    raise ContractViolation(
                        "recovery reanchor is missing F8 handoff evidence"
                    )
                planning_permit = PlanningAttemptPermit(
                    f"{resolution.request_id}/permit",
                    self._retry_ledger.task_id,
                    self._request.goal_revision,
                    resolution.request_id,
                    PlanningAttemptPermitKind.RETRY,
                    resolution.recovery_identity,
                )
            self._reissue_request_from_current(
                frame,
                resolution.reason,
                source_event_id=resolution.request_id,
                retry_trigger=(
                    PlanningRetryTrigger.RECOVERY_REANCHOR
                    if resolution.planning_permit_kind
                        is PlanningAttemptPermitKind.RETRY
                    else None
                ),
                retry_cause=(pending.retry_cause or RetryCause.PLANNING),
                planning_permit=planning_permit,
                computation_invalidation=ComputationInvalidationCause.NEW_STATE_ANCHOR,
                context_cause=pending.cause,
            )
            if recovery_missing:
                self._information.select_missing(tuple(sorted(set(self._snapshot_missing) | set(recovery_missing))))
        elif resolution.destination is HandoffDestination.WAIT_FOR_INFORMATION:
            self._snapshot_missing = resolution.missing_cells
            self._transition(NavigationTransitionAction.WAIT_FOR_INFORMATION, resolution.reason)
        else:
            self._transition(NavigationTransitionAction.MARK_FAILED, resolution.reason)
            self._snapshot_missing = resolution.missing_cells or pending.missing_cells

    def _can_prepare_recovery_successor(self) -> bool:
        pending = self._handoff.stop_request
        return (
            pending is not None
            and pending.destination is HandoffDestination.REPLAN
            and pending.planning_permit_kind is PlanningAttemptPermitKind.RETRY
            and pending.cause in {StopCause.MOTION_UNSOLVABLE, StopCause.DEPENDENCY_CHANGED}
            and self._pending_goal is None
            and self._request is not None
            and self._supervisor.incumbent_route is not None
            and self._edge_probe is None
        )

    def _has_independent_recovery_request(self, incumbent: RouteControl) -> bool:
        """A same-task successor does not inherit the old route's STOP."""
        request = self._request
        return (
            request is not None
            and request.request_id != incumbent.route.source_request_id
            and request.goal_id == incumbent.route.goal_id
            and request.world_session == incumbent.route.world_session
            and self._pending_goal is None
            and self._edge_probe is None
            and self._required_interaction is None
            and not self._interaction_approach_pending
            and (self._handoff.stop_request is None
                 or self._can_prepare_recovery_successor())
        )

    def observe(
        self,
        frame: NavigationFrame,
        changed_cells: tuple[BlockPos, ...],
    ) -> None:
        if type(frame) is not NavigationFrame or type(changed_cells) is not tuple:
            raise ContractViolation("navigation observation requires typed current state")
        if self._closed:
            raise ContractViolation("navigation session is closed")
        support = query_support(frame.body.body_box, frame.world)
        self._supervisor.record_support_fraction(
            support.support_fraction
            if support.status is QueryStatus.FEASIBLE else None
        )
        if self._frame is not None:
            if frame.session != self._frame.session:
                if (self._request is not None or self._pending_goal is not None
                        or self._goal_requests.route_destination is not None):
                    self._goal_requests.invalidate_computation(ComputationInvalidationCause.WORLD_CHANGED,
                        world_session_id=frame.session.value)
                self._navigation_checkpoints.clear(frame, reason="world_session_changed")
                self._transition(NavigationTransitionAction.MARK_FAILED, 'world_session_changed')
                self._retire_route()
                self._frame = frame
                return
            if frame.body.sequence_id < self._frame.body.sequence_id:
                raise ContractViolation("navigation observation sequence regressed")
            if frame.body.sequence_id == self._frame.body.sequence_id:
                # ``ingest`` and ``propose`` can receive the same formal
                # observation in one public control tick.  Its world changes
                # already belong to the snapshot/request created from that
                # frame; replaying them would falsely invalidate the route as
                # though they happened after planning began.
                self._frame = frame
                return
        self._frame = frame
        if self._body_transfer is not None or self._state in {
            NavigationSessionState.CLOSED,
            NavigationSessionState.FAILED,
            NavigationSessionState.COMPLETE,
            NavigationSessionState.CANCELLED,
        }:
            # A fresh observation is still needed to prove body handoff after
            # a terminal decision.  It may update current support evidence,
            # but it cannot restart planning or invalidate the already-final
            # task merely because the same world edit is observed again.
            return
        if ((self._goal_requests.route_destination is not None or self._navigation_checkpoints.has_pending)
                and self._navigation_checkpoints.observe(frame)):
            self._advice_deviation_sequence = frame.body.sequence_id
        frame.world.set_protection(
            frame.body.position,
            self._supervisor.effective_dependencies,
        )
        if self._planning_coordinator is not None:
            self._planning_coordinator.observe_changes(changed_cells)
            expired = self._planning_coordinator.expire_at_observation(
                frame, remaining_damage_budget=self._remaining_damage_budget(),
                table_only=self._background_route_costs(),
            )
            if (expired is not None and not expired.costs_only
                    and expired.kind is PlanningUpdateKind.FAILED):
                self._fail_planning_or_preserve_incumbent(expired.failure)
                return
        interaction_invalid = False
        if self._required_interaction is not None:
            requirement = self._required_interaction.requirement
            dependency_changed = bool(set(changed_cells).intersection(requirement.dependencies))
            if isinstance(requirement, RequiredBlockMining):
                target = frame.world.cell(requirement.target)
                interaction_invalid = (
                    dependency_changed or target.knowledge is not CellKnowledge.BLOCK
                    or (requirement.expected_block_id is not None
                        and target.block.material_key != requirement.expected_block_id)
                )
            else:
                interaction_invalid = (
                    dependency_changed
                    or frame.world.cell(requirement.support).knowledge is not CellKnowledge.BLOCK
                    or frame.world.cell(requirement.destination).knowledge is not CellKnowledge.AIR
                )
        if interaction_invalid:
            interaction_id = self._required_interaction.requirement.interaction_id
            self._required_interaction = None
            planning = self._planning_coordinator
            if (planning is not None
                    and planning.interaction_was_confirmed(interaction_id)):
                update = planning.resume_after_confirmed_interaction(
                    frame,
                    interaction_id,
                    remaining_damage_budget=self._remaining_damage_budget(),
                )
                self._request = update.request
                if update.kind is PlanningUpdateKind.FAILED:
                    assert update.failure is not None
                    self._fail_planning_or_preserve_incumbent(
                        update.failure,
                    )
                else:
                    self._transition(
                        NavigationTransitionAction.BEGIN_PLANNING,
                        update.reason,
                    )
            else:
                self._reissue_request_from_current(
                    frame,
                    "world_interaction_dependency_changed",
                    retry_trigger=PlanningRetryTrigger.LOCAL_RESULT_INVALID,
                    retry_cause=RetryCause.DEPENDENCY,
                    computation_invalidation=ComputationInvalidationCause.BASIS_INVALIDATED,
                )
            return
        selection = self.planning_information_update
        acquired = self._information.observe(
            frame, changed_cells,
            landing_acquisition_pending=self._landing_acquisition_pending(),
            edge_probe=self._edge_probe,
            ledger=self._retry_ledger if selection is None else None,
            wait_owner_id=(self._information_wait_owner_id()
                           if selection is None and self._retry_ledger is not None
                           else None),
        )
        if acquired.align_probe_entry:
            self._edge_probe.begin_entry_alignment(frame)
        planning_need = None if selection is None else selection.information_need
        information_updated = bool(acquired.acquired_cells)
        coordinator_progressed = False
        if planning_need is not None:
            assert self._planning_coordinator is not None
            outcome = self._planning_coordinator.reconcile_information(
                selection, frame,
                edge_probe=self._edge_probe,
                current_scope=self.current_computation_scope,
            )
            coordinator_progressed = outcome.kind is PlanningUpdateKind.INFORMATION_ACQUIRED
            if outcome.kind is PlanningUpdateKind.FAILED:
                self._end_information_wait()
                self._fail_planning_or_preserve_incumbent(outcome.failure)
                return
            # Sensor activity alone is not a planning progress permit.
            information_updated = coordinator_progressed
        pending_body_landed = (
            self._pending_goal is not None
            and self._executor is not None
            and frame.body.is_on_ground
        )
        if ((self._state is NavigationSessionState.NEEDS_INFORMATION
            or self._pending_goal is not None)
                and (information_updated or pending_body_landed)):
            if self._pending_goal is not None:
                pending = self._pending_goal
                if self._has_body_owner():
                    goal_node, goal_missing = self._cached_surface_for_goal(
                        frame, pending.goal_state,
                        diagnostics=self._goal_surface_diagnostics,
                    )
                    start_node, start_missing = self._surface_for_body(frame)
                    missing = tuple(sorted(
                        set(goal_missing) | set(start_missing)
                    ))
                    if (goal_node is not None
                            and start_node is not None
                            and self._goal_requests.planning_policy
                                is GoalPlanningPolicy.PROVED_LOCAL_DIRECT_THEN_BACKGROUND
                            and self._ordinary_walk_can_continue_during_direct(
                                frame
                            )):
                        request = self._request
                        if request is None:
                            # Advice can own an executing prefix without a surface request.
                            route_destination = self._goal_requests.route_destination
                            maximum_expansions = (
                                100_000 if route_destination is None
                                else route_destination.maximum_expansions
                            )
                            maximum_planning_seconds = (
                                1.0 if route_destination is None
                                else route_destination.maximum_planning_seconds
                            )
                            request = self._goal_request(
                                pending.goal_id, pending.goal_revision, pending.goal_state,
                                start_node, goal_node, frame,
                                sequence=self._goal_requests.next_sequence(),
                                maximum_expansions=maximum_expansions,
                                maximum_planning_seconds=maximum_planning_seconds,
                                damage_budget=pending.damage_budget,
                            )
                            if route_destination is not None:
                                self._clear_route_advice_destination(frame)
                        elif type(request) is not SurfacePlanningRequest:
                            raise ContractViolation(
                                "pending ground direct requires a surface request"
                            )
                        else:
                            request = replace(
                                request,
                                start=start_node,
                                goal=goal_node,
                                goal_state=pending.goal_state,
                                damage_budget=pending.damage_budget,
                            )
                        self._pending_goal = None
                        self._accept_goal_request(
                            request,
                            frame,
                            "revised_ground_direct_ready",
                            preserve_active_route=True,
                        )
                    else:
                        self._snapshot_missing = missing
                else:
                    self._resume_pending_goal(frame)
            elif self._request is not None:
                if coordinator_progressed:
                    update = self._planning_coordinator.resume_after_information(
                        frame,
                        remaining_damage_budget=self._remaining_damage_budget(),
                    )
                    self._request = update.request
                    self._snapshot_missing = ()
                    if self._retry_ledger is not None:
                        self._end_information_wait()
                    self._transition(
                        NavigationTransitionAction.BEGIN_PLANNING,
                        update.reason,
                    )
                else:
                    self._reissue_request_from_current(
                        frame, "planning_information_updated",
                        computation_invalidation=None,
                    )
    def select_route_risk(
        self, callback: RouteRiskPolicy | None, *, fact_basis: str = "",
    ) -> None:
        """Select the optional read-only policy and this frame's opaque facts."""
        if callback is not None and not callable(callback):
            raise ContractViolation("route risk policy must be callable")
        if type(fact_basis) is not str:
            raise ContractViolation("route risk fact basis must be an opaque string")
        self._route_risk_policy = callback
        self._route_risk_fact_basis = fact_basis

    @property
    def latest_route_costs(self):
        """The last verified table keeps its own basis and may already be old."""
        planning = self._planning_coordinator
        return None if planning is None else planning.latest_route_costs

    def _reject_route_risk_reentry(self) -> None:
        if self._route_risk_running:
            raise ContractViolation("route risk callbacks cannot reenter navigation")

    def _route_risk_input(self, frame, hook, route, action_index, preview,
                          quality, unknown_after_tick, movement=None):
        kinds, geometry = (((), ()) if route is None else
                           complete_route_geometry(route, frame.body.position))
        body = frame.body
        ground_mode = observed_ground_mode(body)
        return RouteRiskInput(
            frame.session.value, body.sequence_id, body.movement_tick_id, self._clock(),
            body.position, tuple(value / 20. for value in body.velocity_blocks_per_second),
            body.body_box.as_tuple(), body.is_on_ground,
            ground_mode.value if ground_mode is not None else classify_body_state(body).value,
            self._route_risk_fact_basis, hook,
            None if route is None else route.route_id,
            None if route is None else route.route_revision,
            action_index, kinds, geometry, preview, quality, unknown_after_tick,
            None if movement is None else (movement.forward, movement.strafe,
                movement.jump, movement.sneak, movement.sprint),
        )

    def _evaluate_route_risk(self, request, *, unsupported=None):
        callback = self._route_risk_policy
        assert callback is not None
        self._route_risk_running = True
        try:
            verdict = callback(request)
        finally:
            self._route_risk_running = False
        if type(verdict) is not RouteRiskVerdict:
            raise ContractViolation("route risk callback returned an untyped verdict")
        if unsupported is not None:
            verdict = RouteRiskVerdict(RouteRiskDisposition.UNSUPPORTED, unsupported.value)
        signal = RouteRiskSignal(request.hook, verdict.disposition, verdict.reason,
            request.fact_basis, request.world_session, request.observation_sequence,
            request.movement_tick, request.route_id, request.route_revision,
            request.action_index, (f"session/{self.session_id}" if self._source is None
                else self._source.source_id))
        self._route_risk_signals += (signal,)
        return verdict

    def enable_ground_route_optimization(self):
        self._admitter.rolling_ground = True

    def restore_ground_route_optimization(self):
        self._admitter.rolling_ground = self._initial_rolling_ground

    @property
    def ground_progress(self):
        return self._ground_navigation.progress

    def ground_direction_candidate(self, frame, goal):
        return self._ground_navigation.query(frame, goal, ground_profile=self.profiles.ground)

    @property
    def checkpoint_snapshot(self) -> NavigationCheckpointSnapshot:
        return self._navigation_checkpoints.snapshot

    @property
    def route_advice_progress(self) -> RouteAdviceProgress | None:
        destination = self._goal_requests.route_destination
        if destination is None:
            return None
        ground = self._ground_navigation
        accepted = self._advice_accepted
        taken = self._advice_taken
        return RouteAdviceProgress(
            destination.goal_id, destination.goal_revision,
            None if ground.advice is None else ground.advice.version,
            ground.progress, None if accepted is None else accepted.version,
            self._advice_proved_position, ground.progress.local_missing,
            self._advice_reason, self._advice_need, self._advice_need_end_reason,
            None if taken is None else taken.route_id, None if taken is None else taken.version,
            None if taken is None else taken.control_sequence,
            self._advice_deviation_sequence, taken,
            *self._advice_failure,
        )

    def _begin_route_advice_need(
        self, frame: NavigationFrame, remaining_blocks: float, window_blocks: float,
        incumbent_route_id: str | None,
    ) -> RouteAdviceNeed:
        need = self._advice_need
        if need is None:
            destination = self._goal_requests.route_destination
            assert destination is not None
            incumbent = self._supervisor.incumbent_route
            has_prefix = (remaining_blocks > 1.e-8 and incumbent is not None
                          and incumbent.executor.state is ActionRouteState.RUNNING
                          and not set(frame.changed_cells).intersection(incumbent.effective_dependencies))
            self._advice_need_serial += 1
            need = RouteAdviceNeed(
                f"{self.session_id}/successor-{self._advice_need_serial}",
                destination.goal_revision, frame.body.sequence_id,
                self._ground_navigation.tick(frame), incumbent_route_id,
                remaining_blocks, window_blocks,
                "successor_needed" if has_prefix else "no_executable_prefix",
                time.perf_counter_ns(),
                has_prefix,
            )
            self._advice_need = need
            self._advice_need_end_reason = None
        return need

    def _cancel_route_advice_need(self, reason: str) -> None:
        if self._advice_need is not None:
            self._advice_need = None
            self._advice_need_end_reason = reason

    @staticmethod
    def _advice_still_covers_endpoint(advice: GroundRouteAdvice, point) -> bool:
        if point is None or len(advice.points) < 2:
            return True
        strict_indices = {leg.leg_index for leg in advice.strict_legs}
        for index, (start, end) in enumerate(zip(advice.points, advice.points[1:])):
            if index in strict_indices:
                if point == start or point == end:
                    return True
                continue
            delta = tuple(b-a for a, b in zip(start, end))
            length_sq = sum(value * value for value in delta)
            if not length_sq:
                continue
            fraction = min(1., max(0., sum((p-a)*d for p, a, d in zip(point, start, delta))
                                     / length_sq))
            nearest = tuple(a + fraction*d for a, d in zip(start, delta))
            if math.dist(point, nearest) < .25:
                return True
        return False

    @staticmethod
    def _proved_advice_length(points, endpoint) -> float:
        projection = RouteProjection(points)
        if len(projection.points) < 2:
            return math.inf
        gap, _, _, length = projection.project(endpoint)
        return length + gap if gap < .25 else math.inf

    def _report_route_advice_wait(self, reason: str, missing: tuple[BlockPos, ...], *,
                                  failed_leg: StrictAdviceLeg | None = None,
                                  failure_version: int | None = None) -> None:
        self._advice_reason = reason
        self._advice_failure = (failed_leg, failure_version)
        ground = self._ground_navigation
        ground.progress = replace(ground.progress, local_missing=missing)
        self._snapshot_missing = missing
        self._information.select_missing(missing)
        if self._supervisor.incumbent_route is None:
            if missing and self._state is not NavigationSessionState.STOPPING:
                self._transition(NavigationTransitionAction.WAIT_FOR_INFORMATION,
                                 "ground_segment_requires_information")
            else:
                self._resume_planning_transition(self._frame, reason)
        elif reason == "route_advice_extension_required":
            self._continue_execution("route_advice_boundary_ahead")

    def _advance_route_advice(self, frame, state_anchor, input_ledger) -> None:
        destination = self._goal_requests.route_destination
        assert destination is not None
        if self._task_stop_requested() or self._handoff.stop_request is not None:
            return
        ground = self._ground_navigation
        advice = ground.advice
        incumbent = self._supervisor.incumbent_route
        same_goal = incumbent is not None and incumbent.route.goal_revision == destination.goal_revision
        if same_goal and incumbent.route.goal_state == destination.goal_state:
            return
        remaining = (incumbent.executor.remaining_ground_length(frame, include_cross_track=False)
                     if same_goal else None)
        if remaining is None:
            remaining = 0.
        window = ground_proof_window(frame, self.profiles.ground, self.profiles.ground_modes)
        route_id = None if incumbent is None else incumbent.route.route_id
        redirected = route_id is not None and route_id == self._advice_redirect_route_id
        shorter_prefix = remaining > window and not redirected
        if not shorter_prefix:
            self._begin_route_advice_need(frame, remaining, window, route_id)
        if (self._supervisor.has_pending_route
                or (incumbent is not None and incumbent.executor.sync_takeoff_approach_state()
                    in (SyncTakeoffApproachState.APPROACHING, SyncTakeoffApproachState.STOPPED))
                or not self._ordinary_walk_can_continue_during_direct(frame)):
            return
        if advice is None or len(advice.points) < 2:
            if not shorter_prefix:
                self._report_route_advice_wait("route_advice_extension_required", ())
            return
        attempt = (frame.body.position, advice.version, frame.world.geometry_revision, route_id)
        if attempt == self._advice_attempt:
            return
        accepted = self._advice_accepted
        past = ground.progress
        if shorter_prefix:
            attempt += (True,)
            if (attempt == self._advice_attempt or not same_goal
                    or incumbent.route.goal_id != destination.goal_id
                    or accepted is None or accepted.route_id != route_id
                    or advice.version <= accepted.version or past.accepted_position is None
                    or past.accepted_prefix_id != route_id):
                return
            current_length = incumbent.executor.remaining_ground_length(frame)
            candidate_length = ground.advice_length_to_endpoint(
                frame.body.position, past.accepted_position)
            if current_length - candidate_length < .3:
                return
        was_limited = ground.advice_proof_limited
        failed_leg = None
        proof, legs, budget = None, (), None
        if advice.strict_legs or advice.traversal_groups:
            completed = (tuple(leg.identity for leg in accepted.action_legs[:incumbent.action_index]
                               if leg is not None)
                         if same_goal and accepted is not None and accepted.route_id == route_id else ())
            budget = self._remaining_damage_budget()
            proof = ground.prove_mixed_route_advice(frame, profiles=self.profiles,
                damage_budget=budget, state_anchor=state_anchor, completed_legs=completed)
            has_legs = bool(proof.path)
            status, missing, failed_leg = proof.status, proof.missing_cells, proof.failed_leg
        else:
            legs, status, missing = ground.prove_route_advice(frame, ground_profile=self.profiles.ground)
            has_legs = bool(legs)
        if shorter_prefix:
            points = ((frame.body.position, *(node.position for node in proof.path)) if proof is not None else
                      (frame.body.position, *(point for _, point, _ in legs)))
            if (not has_legs or status is not QueryStatus.FEASIBLE or missing
                    or current_length - self._proved_advice_length(points, past.accepted_position) < .3):
                ground.progress = past
                ground.advice_proof_limited = was_limited
                self._advice_attempt = attempt
                return
        admission = (self._admit_route_advice(destination, frame, state_anchor, input_ledger,
                     legs, advice, mixed_proof=proof, budget=budget, shorter_prefix=shorter_prefix)
                     if has_legs else None)
        if shorter_prefix:
            if admission is QueryStatus.FEASIBLE:
                self._begin_route_advice_need(frame, remaining, window, route_id)
            else:
                ground.progress = past
                ground.advice_proof_limited = was_limited
                self._advice_proved_position = None
                self._advice_attempt = attempt
                return
        if admission is QueryStatus.FEASIBLE or (not has_legs and status is not QueryStatus.FEASIBLE):
            self._advice_attempt = attempt
        if status is QueryStatus.FEASIBLE and admission in (QueryStatus.BLOCKED, QueryStatus.NEEDS_INFORMATION):
            status = admission
        wait = None
        if status is QueryStatus.NEEDS_INFORMATION:
            wait = "ground_segment_requires_information"
        elif status in (QueryStatus.BLOCKED, QueryStatus.UNSUPPORTED):
            wait = "route_advice_blocked" if has_legs else "route_advice_not_attachable"
        elif not ground.advice_proof_limited and not advice.reaches_destination:
            wait = "route_advice_extension_required"
        missing = tuple(sorted(set(missing) | set(ground.progress.local_missing)))
        if wait is not None:
            self._report_route_advice_wait(wait, missing, failed_leg=failed_leg,
                                          failure_version=advice.version)
        elif missing:
            self._report_route_advice_wait("ground_segment_requires_information", missing)
        elif not has_legs:
            self._report_route_advice_wait("route_advice_extension_required", ())
        else:
            self._advice_reason = None
            self._advice_failure = (None, None)

    def _admit_route_advice(
        self, destination, frame, state_anchor, input_ledger, legs, advice,
        *, mixed_proof=None, budget=None, shorter_prefix=False,
    ) -> QueryStatus | None:
        ground = self._ground_navigation
        if mixed_proof is None:
            surface, point, _ = legs[-1]
        else:
            surface = mixed_proof.path[-1].surface
            point = mixed_proof.path[-1].position
        surface_candidate = mixed_proof is not None and bool(
            mixed_proof.strict_legs or mixed_proof.traversal_plans)
        if mixed_proof is not None and not surface_candidate:
            legs = mixed_proof.ground_legs
        self._advice_proved_position = point
        region = destination.goal_state.region.as_tuple()
        at_destination = (advice.reaches_destination and not ground.advice_proof_limited
                          and point == advice.points[-1]
                          and all(lo <= value <= hi
                                  for value, lo, hi in zip(point, region[:3], region[3:])))
        previous = self._supervisor.incumbent_route
        past = ground.progress
        x, y, z = point
        half_width = (advice.endpoint_half_width if point == advice.points[-1]
                      and not ground.advice_proof_limited else None)
        width = .5 if half_width is None else half_width
        checkpoint = Aabb(x-width, y-.08, z-width, x+width, y+.08, z+width)
        if (not at_destination and not shorter_prefix and past.goal_revision == destination.goal_revision
                and past.accepted_position is not None and math.dist(point, past.accepted_position) < .25):
            completion = ground.accepted_completion_region
            compatible = half_width is None or (completion is not None and
                completion.bounds.min_x >= checkpoint.min_x and completion.bounds.max_x <= checkpoint.max_x
                and completion.bounds.min_y >= checkpoint.min_y and completion.bounds.max_y <= checkpoint.max_y
                and completion.bounds.min_z >= checkpoint.min_z and completion.bounds.max_z <= checkpoint.max_z)
            if compatible and ((previous is not None and previous.route.route_id == past.accepted_prefix_id)
                               or (previous is None and completion is not None
                                   and completion.contains(frame.body.position))):
                return QueryStatus.FEASIBLE
        start, start_missing = (self._surface_for_body(frame) if mixed_proof is None
                                else (mixed_proof.path[0].node_id, ()))
        if start is None:
            ground.progress = replace(ground.progress, local_missing=start_missing)
            return QueryStatus.NEEDS_INFORMATION if start_missing else QueryStatus.BLOCKED
        goal = destination.goal_state
        if not at_destination:
            goal = replace(goal, region=checkpoint)
        ground.revision += 1
        if budget is None:
            budget = self._remaining_damage_budget()
        local = self._goal_request(
            destination.goal_id, destination.goal_revision, goal, start, surface.node_id, frame,
            sequence=destination.sequence,
            request_id=f"{destination.request_id}/prefix-{ground.revision}",
            damage_budget=budget,
        )
        if not surface_candidate:
            admission = self._admitter.admit_ground_polyline(
                local, frame, legs, ground_profile=self.profiles.ground,
                ground_modes=self.profiles.ground_modes,
                capability_identity=GroundCapabilityIdentity.from_profile(self.profiles.ground),
            )
        else:
            admission = self._admitter.admit_mixed_route_advice(
                mixed_proof, local, frame, ground_modes=self.profiles.ground_modes,
                remaining_damage_budget=budget, state_anchor=state_anchor)
        if admission.route is None:
            ground.progress = replace(ground.progress, local_missing=admission.missing_cells)
            return QueryStatus.NEEDS_INFORMATION if admission.missing_cells else QueryStatus.BLOCKED
        route = replace(admission.route, source_request_id=destination.request_id)
        offered = self._activate_planning_route(route, frame, state_anchor, input_ledger,
                                           planning_result=False, preserve_incumbent_on_offer_failure=True)
        control = self._supervisor.route
        if control is not None and control.route is route:
            fixed = getattr(route.action_route.actions[-1], 'fixed_route', None)
            contract = None if fixed is None else fixed.execution_contract
            completion = (next((recipe.standable_region.expected_region
                               for recipe in route.validation_plan.recipes
                               if recipe.standable_region is not None), None)
                          if contract is None else contract.completion_region)
            ground.accepted(route, point, frame, completion_region=completion)
            self._advice_accepted = _AcceptedRouteAdvice(
                route.route_id, advice.version, None if surface_candidate else legs, at_destination,
                not advice.reaches_destination and not ground.advice_proof_limited
                and point == advice.points[-1],
                mixed_proof.action_legs(route.action_route) if surface_candidate else (),
            )
            self._advice_redirect_route_id = None
            return QueryStatus.FEASIBLE
        return offered

    def _fallback_ground_prefix(self, frame):
        start, missing = self._surface_for_body(frame)
        if start is None:
            self._snapshot_missing = missing
            return
        request = self._goal_requests.advance(self.session_id,start=start,work_identity=None)
        self._replace_request(request,frame,'ground_prefix_uses_background',
            preserve_active_route=self._active_route is not None,
            planning_permit=self._direct_planning_permit)

    def _advance_ground_prefix(self, frame, state_anchor, input_ledger, *, required=False):
        request = self._request
        ground = self._ground_navigation
        tick = ground.tick(frame)
        if (request is None or request.goal_state is None or self._pending_goal is not None
                or self._task_stop_requested() or not self._ordinary_walk_can_continue_during_direct(frame)):
            return
        active = self._active_route
        same_parent = (active is not None and active.route_id == ground.progress.accepted_prefix_id
                       and active.source_request_id == request.request_id
                       and active.goal_revision == request.goal_revision)
        prefix = same_parent and active.goal_state != request.goal_state
        if prefix and math.dist(frame.body.position,ground.progress.accepted_position)>2.:
            return
        if not required and tick-ground.attempt_tick<5:
            return
        candidate = ground.candidate_for(frame,request.goal_state)
        if ground.query_tick == tick and candidate is None:
            return
        # Every query consumes the same bounded slot as exploratory direction probes.
        ground.attempt_tick = tick
        surface,point,_ = (candidate if candidate is not None else
                          self.ground_direction_candidate(frame,request.goal_state))
        if surface is None:
            if required:
                self._fallback_ground_prefix(frame)
            return
        region = request.goal_state.region.as_tuple()
        destination = tuple((a+b)/2 for a,b in zip(region[:3],region[3:]))
        partial = point != destination
        if same_parent:
            if math.dist(point,ground.progress.accepted_position)<.25:
                return
        if partial:
            x,y,z = point
            goal = replace(request.goal_state,region=Aabb(x-.5,y-.08,z-.5,x+.5,y+.08,z+.5))
        else:
            goal = request.goal_state
        start,_ = self._surface_for_body(frame)
        if start is None:
            return
        ground.revision += 1
        local = replace(request, request_id=f'{request.request_id}/prefix-{ground.revision}',
            start=start, goal=surface.node_id, goal_state=goal, work_identity=None)
        admission = self._admitter.admit_ground_direct(local,frame,
            query_cache=self._query_cache_for(frame),
            ground_profile=self.profiles.ground,ground_modes=self.profiles.ground_modes,
            capability_identity=GroundCapabilityIdentity.from_profile(self.profiles.ground),
            **({"allow_sprint": False} if goal == request.goal_state
               and self._goal_motion_is_valid(frame) else {}))
        if admission.route is None:
            if required:
                self._fallback_ground_prefix(frame)
            return
        route = replace(admission.route,source_request_id=request.request_id)
        self._activate_planning_route(route,frame,state_anchor,input_ledger,
            planning_result=False,preserve_incumbent_on_offer_failure=True,
            retire_planning_on_offer=True)
        control = self._supervisor.route
        if control is not None and control.route is route:
            completion = route.action_route.actions[-1].fixed_route.execution_contract.completion_region
            ground.accepted(route,point,frame,completion_region=completion)
            self._direct_goal_request_id = None
            self._direct_planning_permit = None

    def _rolling_refinement_allowed(self, route, frame, admission=False):
        current = self._request
        if (current is None or self._pending_goal is not None or self._task_stop_requested()
                or self.planning_in_progress or self._state is not NavigationSessionState.EXECUTING
                or current.request_id != route.source_request_id
                or current.goal_id != route.goal_id or current.goal_revision != route.goal_revision):
            return False
        return (not admission or (self._route_risk_admits(route, frame)
                and self._route_expected_damage_points(route)
                    <= self._remaining_damage_budget().maximum_expected_damage_points+1e-9))

    def _route_risk_admits(self, route, frame) -> bool:
        if self._route_risk_policy is None:
            return True
        preview, quality, unknown = admission_preview(
            frame, route, self.profiles.ground, self.profiles.ground_modes)
        request = self._route_risk_input(frame, RouteRiskHook.ADMISSION,
            route, None, preview, quality, unknown)
        unsupported = (RouteRiskUnsupported.ACTIVE_AIR if any(
            kind in {"jump_up", "jump_gap", "controlled_drop", "long_jump"}
            for kind in request.action_kinds) else None)
        verdict = self._evaluate_route_risk(request, unsupported=unsupported)
        return verdict.disposition in {
            RouteRiskDisposition.ALLOW, RouteRiskDisposition.PREFER_REPLAN,
        }

    def _route_risk_execution(self, proposal, frame, state_anchor):
        control = proposal.control_frame
        movement_intent = (None if control is None else next((item.intent
            for item in control.intents if item.intent.movement is not None), None))
        movement = None if movement_intent is None else movement_intent.movement
        look = None if movement_intent is None else movement_intent.look
        preview, quality, unknown = execution_preview(frame, state_anchor, movement, look)
        activity = proposal.body_activity
        owner = proposal.route_control
        if owner is None and activity is not None:
            incumbent = self._supervisor.incumbent_route
            if incumbent is not None and incumbent.route.route_id == activity.route_id:
                owner = incumbent
        decision = proposal.route_decision
        action_index = (decision.action_index if decision is not None else
                        None if activity is None else activity.action_index)
        request = self._route_risk_input(frame, RouteRiskHook.EXECUTION,
            None if owner is None else owner.route, action_index,
            preview, quality, unknown, movement)
        verdict = self._evaluate_route_risk(request,
            unsupported=self._route_risk_blocked_behavior)
        ordinary_continuation = (
            owner is self._supervisor.incumbent_route
            and owner is not None and action_index is not None
            and 0 < action_index < len(owner.route.action_route.actions)
            and self._supervisor.route_has_selected_input(owner, action_index - 1)
            and all(type(action) is WalkSegment
                    and (MovementMode.WALK if action.transition is None
                         else action.transition.mode) in {MovementMode.WALK, MovementMode.SPRINT}
                    for action in owner.route.action_route.actions[action_index - 1:action_index + 1])
        )
        if (verdict.disposition is RouteRiskDisposition.UNSUPPORTED
                and movement_intent is not None
                and movement_intent.priority is not ActionPriorityV0.SAFETY
                and frame.body.is_on_ground
                and self._edge_probe is None
                and self._state is not NavigationSessionState.STOPPING
                and (decision is None or decision.body_phase not in {
                    BodyControlPhase.ENTRY_RECOVERY, BodyControlPhase.STOPPING,
                    BodyControlPhase.STRICT_EXECUTION})
                and owner is not None and not owner.requires_safe_handoff(frame)
                and not self._supervisor.route_has_selected_input(owner, action_index)
                and not ordinary_continuation):
            # A proposal is not an input receipt. Leave incumbent leases and
            # all protection owners intact; this new behavior gets no input.
            intents = tuple(replace(item, intent=replace(item.intent, movement=None,
                movement_tick_window=None, safe_default=None,
                movement_requires_look=False, movement_look_tolerance_degrees=0.0,
                movement_observed_yaw_limit_degrees=None,
                movement_conditioned_look_intent_id=None))
                if item.intent is movement_intent else item for item in control.intents
                if item.intent is not movement_intent or item.intent.look is not None
                or item.intent.operation is not None)
            removed = movement_intent.intent_id
            control = replace(control, intents=intents,
                legacy_navigation_window_intent_ids=tuple(value for value in
                    control.legacy_navigation_window_intent_ids if value != removed),
                preloaded_motion_intent_ids=tuple(value for value in
                    control.preloaded_motion_intent_ids if value != removed))
            incumbent = self._supervisor.incumbent_route
            proposal = replace(proposal, control_frame=control, route_owner_id=None, route_control=None,
                risk_action_id=None, body_activity=(proposal.body_activity
                    if incumbent is None else incumbent.activity(frame)))
        return replace(proposal, route_risk_signals=self._route_risk_signals)

    def propose(
        self, frame: NavigationFrame, state_anchor: StateAnchor | None,
        deadline_ns: int, *, input_ledger: InputApplicationLedger | None = None,
        conditioned_yaw_delta_degrees: float | None = None,
        conditioned_look_intent_id: str | None = None,
        conditioned_look_priority: Literal["required", "preferred"] = "required",
        on_stale_background_end: Callable[[bool], bool] | None = None,
    ) -> NavigationSessionProposal:
        self._reject_route_risk_reentry()
        if self._body_transfer is not None:
            raise ContractViolation("navigation body is transferred to successor")
        self._route_risk_signals = ()
        self._route_risk_blocked_behavior = None
        active_cache = (None if type(frame) is not NavigationFrame or not frame.world._is_current()
                        else (self._query_cache_for(frame), frame.body.sequence_id))
        # The route coordinator dispatches through several action contracts.
        # Share only within this proposal and the exact observation world.
        token = WorldQueryCache._proposal_cache.set(active_cache)
        self._on_stale_background_end = on_stale_background_end
        try:
            proposal = self._propose(frame, state_anchor, deadline_ns,
                input_ledger=input_ledger,
                conditioned_yaw_delta_degrees=conditioned_yaw_delta_degrees,
                conditioned_look_intent_id=conditioned_look_intent_id,
                conditioned_look_priority=conditioned_look_priority)
        finally:
            self._on_stale_background_end = None
            WorldQueryCache._proposal_cache.reset(token)
        if self._route_risk_policy is not None:
            proposal = self._route_risk_execution(proposal, frame, state_anchor)
        outcome = self.flat_knockback_outcome
        if (outcome is not None and outcome.resume_mode is not None
                and outcome.observation_sequence_id == frame.body.sequence_id):
            decision = proposal.route_decision
            if (decision is None or not decision.submit_input
                    or not (decision.movement.forward or decision.movement.strafe)):
                self.flat_knockback_outcome = replace(
                    outcome, resume_mode=None, rejection="flat_knockback_landing_move_unavailable",
                )
        return proposal

    def _propose(
        self,
        frame: NavigationFrame,
        state_anchor: StateAnchor | None,
        deadline_ns: int,
        *,
        input_ledger: InputApplicationLedger | None = None,
        conditioned_yaw_delta_degrees: float | None = None,
        conditioned_look_intent_id: str | None = None,
        conditioned_look_priority: Literal["required", "preferred"] = "required",
    ) -> NavigationSessionProposal:
        if type(frame) is not NavigationFrame:
            raise ContractViolation("navigation proposal requires a frame")
        if type(deadline_ns) is not int or deadline_ns <= self._clock():
            raise ContractViolation("navigation proposal deadline must be in the future")
        if conditioned_look_priority not in {"required", "preferred"}:
            raise ContractViolation("conditioned navigation look priority must be required or preferred")
        if ((conditioned_yaw_delta_degrees is None)
                != (conditioned_look_intent_id is None)):
            raise ContractViolation(
                "conditioned navigation requires both look identity and yaw"
            )
        if conditioned_yaw_delta_degrees is not None:
            if (type(conditioned_yaw_delta_degrees) not in (int, float)
                    or not math.isfinite(conditioned_yaw_delta_degrees)):
                raise ContractViolation("conditioned navigation yaw must be finite")
            require_identifier(
                conditioned_look_intent_id,
                "conditioned navigation look intent id",
            )
        self._route_validation = None
        self.observe(frame, frame.changed_cells)
        if self._goal_requests.goal_motion is not None:
            self._goal_motion_is_valid(frame)
            self._update_motion_resubmit_pending()
        if (self._revision_after_landing is not None and frame.body.is_on_ground
                and (not self._action_owns_landing(frame)
                     or self._executor is None
                     or self._executor.action_index != self._revision_after_landing)):
            self._revision_after_landing = None
            self._plan_revision_after_landing(frame)
        self._motion_result_poll_sequence += 1
        self._control_ledger = input_ledger
        self._control_anchor = state_anchor
        self._commit_applied_risk(frame, input_ledger)
        recovering_flat_knockback = self.flat_knockback_active
        if recovering_flat_knockback and frame.body.is_on_ground:
            self._resume_flat_knockback(frame, state_anchor, input_ledger)
        if self._executor is None:
            self._close_finished_risk(frame, None)
        self._begin_task_activity(frame, input_ledger, state_anchor)
        handoff_proposal = self._advance_existing_handoff(
            frame, state_anchor, input_ledger, deadline_ns,
        )
        if handoff_proposal is not None:
            return handoff_proposal
        if (not recovering_flat_knockback
                and self._retain_satisfied_goal(frame, input_ledger, state_anchor)):
            return self._proposal(MovementV1(), None, 1, deadline_ns, movement_required=False)
        destination = self._goal_requests.route_destination
        if (destination is not None
                and self._goal_requests.reach_policy is GoalReachPolicy.COMPLETE_ON_REACH
                and not self._task_stop_requested() and self._settle_satisfied_goal(frame)):
            return self._proposal(MovementV1(), None, 1, deadline_ns, movement_required=False)
        # Classify existing information before planning. The original wait
        # entry remains where the information or action proposal consumes it;
        # a replacement behind an incumbent must not start an extra wait.
        if (self._state is NavigationSessionState.NEEDS_INFORMATION
                or not self._snapshot_missing):
            self._information.advance(
                frame, landing_acquisition_pending=self._landing_acquisition_pending(),
                edge_probe=self._edge_probe,
            )
        if not recovering_flat_knockback:
            costs_pumped = self._advance_background_route_costs(frame, state_anchor)
            if (self._pending_goal is None
                    and self._direct_goal_request_id is not None
                    and not self._task_stop_requested()):
                self._activate_ground_direct_route(
                    frame, state_anchor, input_ledger,
                )
            if destination is not None:
                self._advance_route_advice(frame, state_anchor, input_ledger)
            elif (self._admitter.rolling_ground and self._pending_goal is None
                    and self._direct_goal_request_id is None
                    and (self._request is None or surface_search_need(self._request)
                         is not SurfaceSearchNeed.SAME_SUPPORT_LOCAL_GOAL)
                    and self._goal_requests.planning_policy
                        is GoalPlanningPolicy.PROVED_LOCAL_DIRECT_THEN_BACKGROUND
                    and not self._task_stop_requested()):
                self._advance_ground_prefix(frame,state_anchor,input_ledger)
            if not self._task_stop_requested() and not costs_pumped:
                had_direct = self._direct_goal_request_id is not None
                self._advance_planning(frame, state_anchor, input_ledger)
                if (not had_direct
                        and self._pending_goal is None
                        and self._direct_goal_request_id is not None
                        and not self._task_stop_requested()):
                    self._activate_ground_direct_route(
                        frame, state_anchor, input_ledger,
                    )
        if self._active_route is None:
            return self._information_proposal(
                frame, deadline_ns, conditioned_look_intent_id)

        caller_look_rejected = (
            conditioned_look_intent_id is not None
            and conditioned_look_priority == "preferred"
            and self._preferred_caller_look_requires_route_look(frame)
        )
        if caller_look_rejected:
            conditioned_yaw_delta_degrees = None
            conditioned_look_intent_id = None
        acquisition_proposal = (None if self.flat_knockback_active
                                else self._prepare_route_action(frame, deadline_ns))
        if acquisition_proposal is not None:
            return replace(acquisition_proposal, caller_look_accepted=(
                acquisition_proposal.caller_look_accepted and not caller_look_rejected))
        advance = self._supervisor.advance_body(
            frame, input_ledger, state_anchor,
            conditioned_yaw_delta_degrees=conditioned_yaw_delta_degrees,
            allow_grounded_reprepare=(
                self._state is not NavigationSessionState.STOPPING
                and not self._task_stop_requested()
                and self._handoff.stop_request is None
                and self._active_route is not None
                and (current := self._request or destination) is not None
                and self._active_route.source_request_id == current.request_id
            ),
            result_poll_sequence=self._motion_result_poll_sequence,
            current_scope=self.current_computation_scope,
            remaining_damage_points=self._remaining_damage_budget().maximum_expected_damage_points,
        )
        flat_controller = self._flat_knockback_controller
        if flat_controller is not None and (
                flat_controller.flat_knockback is None
                or advance.route_advance.control is None
                or advance.route_advance.control.executor._controller is not flat_controller):
            rejection = flat_controller.flat_knockback_rejection or "flat_knockback_route_changed"
            self._abort_flat_knockback(frame, rejection)
        validation = advance.route_validation
        if (validation is not None and validation.incumbent is not None
                and validation.incumbent.disposition
                    is ActiveRouteValidationDisposition.STOP
                and self._supervisor.incumbent_route is not None
                and (not self._can_prepare_recovery_successor()
                     or self._stopped_incumbent_route_id
                         != self._supervisor.incumbent_route.route.route_id)):
            self._stopped_incumbent_route_id = self._supervisor.incumbent_route.route.route_id
            if not self._has_independent_recovery_request(self._supervisor.incumbent_route):
                self._goal_requests.invalidate_computation(
                    ComputationInvalidationCause.BASIS_INVALIDATED,
                )
            self._pending_planning_recovery = PendingPlanningRecovery(
                "active_route_dependency_changed",
                RetryCause.DEPENDENCY,
            )
            if self._edge_probe is not None and self._edge_probe.owned:
                self._request_probe_stop(StopCause.DEPENDENCY_CHANGED)
        if (validation is not None and validation.pending is not None
                and not validation.pending_optional
                and validation.pending.disposition
                    is ActiveRouteValidationDisposition.STOP):
            self._supervisor.discard_pending_route()
            self._reissue_request_from_current(
                frame, "successor_route_dependency_changed",
                computation_invalidation=(
                    ComputationInvalidationCause.BASIS_INVALIDATED
                ),
            )
        if advance.rejected_candidate is not None:
            if advance.rejected_candidate.control.route.refinement_parent_id is None:
                self._reissue_request_from_current(
                    frame, "successor_route_entry_changed",
                    retry_trigger=PlanningRetryTrigger.LOCAL_RESULT_INVALID,
                    retry_cause=RetryCause.EXECUTION,
                    computation_invalidation=ComputationInvalidationCause.NEW_STATE_ANCHOR,
                )
            advance = self._supervisor.continue_rejected_candidate(
                advance, frame, input_ledger, state_anchor,
                conditioned_yaw_delta_degrees=conditioned_yaw_delta_degrees,
                result_poll_sequence=self._motion_result_poll_sequence,
                current_scope=self.current_computation_scope,
                remaining_damage_points=self._remaining_damage_budget().maximum_expected_damage_points,
            )
        progress = self._record_retry_route_progress(
            frame, advance.route_advance.decision, advance.route_advance.control,
        )
        if self._goal_requests.goal_motion is not None:
            self._begin_task_activity(frame, input_ledger, state_anchor,
                decision=advance.route_advance.decision,
                control=advance.route_advance.control)
        self._record_completed_movement_damage(control=advance.route_advance.control)
        self._record_task_progress(
            frame, input_ledger, state_anchor, progress,
            decision=advance.route_advance.decision,
            control=advance.route_advance.control,
        )
        activity_permit, newly_exhausted = self._finalize_task_activity(frame)
        if (newly_exhausted
                and self._needs_same_frame_stop_protection(advance)):
            advance = self._supervisor.stop_protection(
                advance, frame, input_ledger, state_anchor,
                current_scope=self.current_computation_scope,
                remaining_damage_points=self._remaining_damage_budget().maximum_expected_damage_points,
            )
        advance, risk_action_id = self._risk_checked_decision(
            advance,
            frame, state_anchor, input_ledger,
        )
        self._route_validation = advance.route_validation
        route_control = advance.route_advance.control
        decision = advance.route_advance.decision
        if (decision.failure_cause is StopCause.GOAL_POSITION_NOT_REACHED
                and self._goal_requests.reach_policy
                    is GoalReachPolicy.KEEP_ACTIVE_ON_REACH):
            decision = replace(
                decision, state=ActionRouteState.FAILED,
                reason_code="goal_state_not_satisfied", failure_cause=None,
            )
        body = self._supervisor.select_body(
            advance, decision, frame, input_ledger, state_anchor,
        )
        if (conditioned_look_intent_id is not None
                and conditioned_look_priority == "preferred"
                and not body.route_advance.conditioned_ordinary_walk
                and self.current_action_requires_route_look()):
            caller_look_rejected = True
        selected_proposal = self._selected_body_proposal(
            body, frame, deadline_ns, route_control, risk_action_id, conditioned_look_intent_id,
        )
        if selected_proposal is not None:
            return replace(selected_proposal, caller_look_accepted=(
                selected_proposal.caller_look_accepted and not caller_look_rejected))
        routed_proposal = self._consume_route_decision(
            body.decision, frame, deadline_ns, activity_permit,
            control=body.route_advance.control,
        )
        if routed_proposal is not None:
            return replace(routed_proposal, caller_look_accepted=(
                routed_proposal.caller_look_accepted and not caller_look_rejected))
        proposal = self._route_proposal(
            body, frame, state_anchor, deadline_ns, risk_action_id, conditioned_look_intent_id,
        )
        return replace(proposal, caller_look_accepted=(
            proposal.caller_look_accepted and not caller_look_rejected))

    def _advance_existing_handoff(
        self, frame: NavigationFrame, state_anchor: StateAnchor | None,
        input_ledger: InputApplicationLedger | None, deadline_ns: int,
    ) -> NavigationSessionProposal | None:
        """Route already-owned probe release and stopping before new work."""
        if (self._state is NavigationSessionState.STOPPING
                and self._handoff.stop_request is not None
                and self._handoff.stop_request.destination is HandoffDestination.REPLAN
                and not self._has_body_owner()):
            # With no incumbent, retire_route has nothing to evaluate. Supply
            # the same current release evidence used by an owned route.
            self._supervisor.evaluate_quiescence(frame, input_ledger, state_anchor)
            self._resolve_pending_retry(frame)
        if (self._edge_probe is not None
                and self._edge_probe.state is LandingEdgeProbeState.STOPPING):
            decision = self._supervisor.decide_probe(
                frame, input_ledger, state_anchor,
            )
            if decision.handoff.disposition is HandoffDisposition.QUIESCENT:
                self._finalize_probe_handoff(frame, decision.handoff)
            else:
                self._check_recovery_wait(frame)
                stopping_reason = (
                    "recovery_unresolved"
                    if (self._recovery_wait_capacity_exhausted or
                        self._recovery_wait_status in {
                            WaitVerdict.EXHAUSTED_TICKS,
                            WaitVerdict.EXHAUSTED_CLOCK,
                        }) else "edge_probe_stopping"
                )
                self._transition(
                    NavigationTransitionAction.BEGIN_STOPPING,
                    stopping_reason,
                )
            return self._proposal(
                decision.movement, LookV1(0.0, 0.0), 1, deadline_ns,
                safety_guard=True,
            )
        if self._information.awaiting_probe_pose(frame):
            self._reason = (
                "successor_route_waiting_for_motion"
                if self._supervisor.has_pending_route else
                "edge_probe_mode_exit_pending"
            )
            return self._proposal(MovementV1(), None, 1, deadline_ns)
        if (self._state is NavigationSessionState.STOPPING
                and self._pending_goal is not None
                and not self._has_body_owner()):
            handoff = self._supervisor.evaluate_quiescence(
                frame, input_ledger, state_anchor,
            )
            if handoff.disposition is HandoffDisposition.QUIESCENT:
                self._resume_pending_goal(frame)
        if self._state in {
            NavigationSessionState.CLOSED,
            NavigationSessionState.FAILED,
            NavigationSessionState.COMPLETE,
            NavigationSessionState.CANCELLED,
        }:
            if (self._supervisor.incumbent_route is not None
                    and self._supervisor.evaluate_quiescence(
                        frame, input_ledger, state_anchor,
                    ).disposition is not HandoffDisposition.QUIESCENT):
                movement, look = self._recovery_tick(frame, state_anchor)
                return self._proposal(
                    movement, look, 1, deadline_ns,
                    safety_guard=(movement != MovementV1() or look is not None),
                )
            return self._proposal(MovementV1(), None, 1, deadline_ns)
        if (self._edge_probe is not None
                and self._edge_probe.positioning_entry):
            movement = self._probe_movement(frame)
            if not self._edge_probe.owned:
                self._transition(
                    NavigationTransitionAction.MARK_FAILED,
                    (self._edge_probe.ended_reason
                     or "landing_edge_probe_ended"),
                )
                ended_probe = self._edge_probe
                self._edge_probe = None
                self._end_probe_waits(ended_probe)
                return self._proposal(MovementV1(), None, 1, deadline_ns)
            return self._proposal(
                movement, LookV1(0.0, 0.0), 1, deadline_ns,
                safety_guard=True,
            )
        if self._edge_probe is not None and self._edge_probe.releasing:
            # Releasing the acquired view is still part of the bounded
            # acquisition.  Keep checking the same ledger deadline while the
            # camera and sneak state return to the route entry.  Previously
            # this branch bypassed ``_probe_movement`` and could wait forever
            # when a delayed look command never reached the required pose.
            release_movement = self._probe_movement(frame)
            if self._edge_probe.state is LandingEdgeProbeState.STOPPING:
                self._transition(NavigationTransitionAction.BEGIN_STOPPING, 'edge_probe_stopping')
                return self._proposal(
                    release_movement, LookV1(0.0, 0.0), 1, deadline_ns,
                    safety_guard=True,
                )
            outcome = self._supervisor.finish_probe_release(frame)
            if outcome is None:
                return self._proposal(
                    release_movement,
                    self._edge_probe.release_look(frame) or LookV1(0.0, 0.0),
                    1, deadline_ns, safety_guard=True,
                )
            resolution = self._resolve_probe_handoff(frame, outcome, None)
            if resolution is None:
                raise ContractViolation("completed probe has no current destination")
            if resolution.action is ProbeHandoffAction.CONTINUE_ROUTE:
                self._information.complete_probe(outcome)
            self._apply_probe_handoff_resolution(frame, resolution)
        return None

    def _information_proposal(
        self, frame: NavigationFrame, deadline_ns: int,
        conditioned_look_intent_id: str | None,
    ) -> NavigationSessionProposal:
        """Route information look and an already-granted probe's body guard."""
        if (self._state is NavigationSessionState.STOPPING
                and self._task_stop_requested()):
            self._finish_pending_probe_terminal("stopped_without_route")
        information_look = self._information_look(frame)
        information_movement = MovementV1()
        if self._edge_probe is not None:
            information_movement = self._probe_movement(frame)
            if not self._edge_probe.owned:
                failure_reason = (
                    self._edge_probe.ended_reason
                    or "landing_edge_probe_ended"
                )
                ended_probe = self._edge_probe
                self._edge_probe = None
                self._end_probe_waits(ended_probe)
                self._transition(
                    NavigationTransitionAction.MARK_FAILED,
                    failure_reason,
                )
        if self._edge_probe is not None and self._edge_probe.owned:
            # Probe keys use the observed yaw. A SAFETY look keeps combat
            # from rotating those keys. To turn for information, hold
            # sneak for this frame and move again after the new sample.
            if (information_look is not None
                    and self._edge_probe.state is
                        LandingEdgeProbeState.HOLDING_EDGE):
                information_movement = MovementV1(sneak=True)
            else:
                information_look = None
            return self._proposal(
                information_movement,
                information_look or LookV1(0.0, 0.0),
                1, deadline_ns, safety_guard=True,
            )
        if information_movement != MovementV1():
            return self._proposal(
                information_movement,
                information_look or LookV1(0.0, 0.0),
                1, deadline_ns,
            )
        proposal = self._proposal(
            MovementV1(), None, 1, deadline_ns,
            information_look=information_look,
        )
        return replace(proposal, caller_look_accepted=(
            conditioned_look_intent_id is None or information_look is None))


    def _current_goal_target(
        self,
    ) -> RouteAdviceDestination | PendingGoalRevision | SurfacePlanningRequest | None:
        return self._goal_requests.route_destination or self._pending_goal or self._request

    def _route_goal_superseded(self, route: ActiveRoute) -> bool:
        target = self._current_goal_target()
        return target is not None and route.goal_revision != target.goal_revision

    def _prepare_route_action(
        self, frame: NavigationFrame, deadline_ns: int,
    ) -> NavigationSessionProposal | None:
        """Route the executor's action precondition to acquisition or stopping."""
        assert self._executor is not None
        active_route = self._active_route
        route_is_superseded = active_route is not None and self._route_goal_superseded(active_route)
        self._executor.hold_strict_start = route_is_superseded
        if route_is_superseded:
            self._clear_pending_action_boundary()
        else:
            self._executor.clear_pending_action_boundary()
        precondition_action_index = (
            None if route_is_superseded
            else self._upcoming_action_precondition_index(frame)
        )
        executor_route = getattr(self._executor, "route", None)
        selected_action_index = (
            self._executor.action_index
            if precondition_action_index is None
            else precondition_action_index
        )
        current_executor_action = (
            None if executor_route is None
            or not 0 <= selected_action_index < len(executor_route.actions)
            else executor_route.actions[selected_action_index]
        )
        if (self._route_risk_policy is not None and current_executor_action is not None
                and action_spec(current_executor_action).kind_name in {
                    "jump_up", "jump_gap", "controlled_drop", "long_jump"}
                and frame.body.is_on_ground
                and not self._executor.current_verified_action_started()
                and not (self._edge_probe is not None and self._edge_probe.owned)):
            self._route_risk_blocked_behavior = RouteRiskUnsupported.ACTIVE_AIR
            return self._proposal(MovementV1(), None, 1, deadline_ns)
        if (route_is_superseded
                and frame.body.is_on_ground
                and current_executor_action is not None
                and action_spec(current_executor_action).body_commitment is not BodyCommitment.GROUND
                and not self._executor.current_verified_action_started()):
            # A replacement request already defines the next destination.
            # Starting a new acquisition or air action for the superseded
            # route would move the body away from the replacement's anchor
            # and can make both routes invalidate each other indefinitely.
            self._supervisor.request_route_stop(StopCause.CANCELLED)
        precondition = (
            None if route_is_superseded
            else self._current_action_precondition(
                frame, through_grounded_departure=True,
                action_index=precondition_action_index,
            )
        )
        if precondition is not None:
            if (precondition.status is ActionPreconditionStatus.READY
                    and precondition_action_index is not None):
                entered = self._executor.enter_upcoming_action_boundary(
                    precondition_action_index, frame,
                )
                probe = self._edge_probe
                if (not entered and probe is not None and probe.ready
                        # A landed incumbent must reach its normal exit and
                        # input-release checks before the successor can start.
                        and not (frame.body.is_on_ground
                                 and self._executor.requires_safe_handoff(frame))
                        and self._active_route is not None
                        and probe.belongs_to_action(
                            self._active_route.route_id,
                            self._active_route.route_revision,
                            precondition_action_index,
                        )):
                    return self._proposal(
                        self._probe_movement(frame),
                        probe.release_look(frame) or LookV1(0.0, 0.0),
                        1, deadline_ns, safety_guard=True,
                    )
            if precondition.status is ActionPreconditionStatus.NEEDS_ACQUISITION:
                if (self._route_risk_policy is not None
                        and not (self._edge_probe is not None and self._edge_probe.owned)):
                    self._route_risk_blocked_behavior = RouteRiskUnsupported.ACQUISITION
                    return self._proposal(MovementV1(), None, 1, deadline_ns)
                if self._begin_action_acquisition(precondition, frame):
                    movement = self._probe_movement(frame)
                    information_look = self._information_look(frame)
                    if (information_look is not None
                            and self._edge_probe is not None
                            and self._edge_probe.state
                                is LandingEdgeProbeState.HOLDING_EDGE):
                        movement = MovementV1(sneak=True)
                    else:
                        information_look = None
                    return self._proposal(
                        movement,
                        information_look or LookV1(0.0, 0.0),
                        1,
                        deadline_ns,
                        safety_guard=True,
                    )
                return self._proposal(
                    MovementV1(sneak=True), LookV1(0.0, 0.0), 1,
                    deadline_ns, safety_guard=True,
                )
            if precondition.status is ActionPreconditionStatus.NEEDS_INFORMATION:
                hold = (None if current_executor_action is None else
                        action_spec(current_executor_action).stop_hold.information_movement)
                guard = frame.body.is_on_ground and hold is not None
                self._transition(NavigationTransitionAction.WAIT_FOR_INFORMATION, precondition.reason)
                self._snapshot_missing = precondition.missing_cells
                return self._proposal(
                    hold if guard else MovementV1(),
                    None, 1, deadline_ns,
                    information_look=self._information_look(frame),
                    safety_guard=guard,
                )
            if precondition.status is ActionPreconditionStatus.REJECTED:
                if (self._edge_probe is not None
                        and self._edge_probe.owned
                        and self._request_probe_stop(
                            StopCause.DEPENDENCY_CHANGED,
                            terminal=NavigationSessionState.FAILED,
                            terminal_reason=precondition.reason.value,
                        )):
                    return self._proposal(
                        self._probe_movement(frame),
                        LookV1(0.0, 0.0),
                        1,
                        deadline_ns,
                        safety_guard=True,
                    )
                self._risk_failure_reason = precondition.reason.value
                self._request_ending(HandoffDestination.FAIL, StopCause.CANCELLED,
                                     precondition.reason.value)
                return self._proposal(MovementV1(), None, 1, deadline_ns)
        return None

    def _selected_body_proposal(
        self, body: BodyFrameResult, frame: NavigationFrame, deadline_ns: int,
        route_control: RouteControl, risk_action_id: str | None,
        conditioned_look_intent_id: str | None,
    ) -> NavigationSessionProposal | None:
        """Preserve the supervisor's probe, candidate-wait or incumbent selection."""
        conditioned_ordinary_walk = body.route_advance.conditioned_ordinary_walk
        if body.kind is BodySelectionKind.PROBE_STOP:
            successor_decision = (body.decision if body.waiting_candidate is None
                                  else body.waiting_candidate.decision)
            self._last_decision = successor_decision
            self._close_finished_risk(frame, successor_decision)
            if self._edge_probe.state is not LandingEdgeProbeState.STOPPING:
                self._request_probe_stop(StopCause.ROUTE_REPLACED)
            return self._proposal(
                self._probe_movement(frame), LookV1(0.0, 0.0),
                1, deadline_ns, safety_guard=True, retain_body_input=True,
            )
        if body.kind is BodySelectionKind.CANDIDATE_WAIT:
            waiting = body.waiting_candidate
            successor_decision = waiting.decision
            self._last_decision = successor_decision
            self._close_finished_risk(frame, successor_decision)
            if self._can_prepare_recovery_successor():
                # A neutral waiting candidate has never owned input.  Once
                # the predecessor is quiescent it cannot postpone release.
                self._supervisor.discard_pending_route()
                self._transition(NavigationTransitionAction.BEGIN_STOPPING,
                                 "successor_unavailable_at_body_release")
                self._resolve_pending_retry(frame)
            else:
                self._supervisor.discard_pending_route()
                self._transition(
                    NavigationTransitionAction.BEGIN_STOPPING,
                    "successor_route_waiting_for_motion",
                )
                if self._clear_active_execution():
                    self._transition(
                        NavigationTransitionAction.REPLAN_AFTER_HANDOFF,
                        "successor_restarted_from_rest",
                        handoff=self._supervisor.last_handoff,
                    )
                    if self._pending_goal is not None:
                        self._resume_pending_goal(frame)
                    elif not self._settle_satisfied_goal(frame):
                        self._reissue_request_from_current(
                            frame, "successor_restarted_from_rest",
                            computation_invalidation=ComputationInvalidationCause.NEW_STATE_ANCHOR,
                        )
                destination = self._goal_requests.route_destination
                if (destination is not None and waiting.control.route.source_request_id == destination.request_id
                        and successor_decision.state in {ActionRouteState.NEEDS_INFORMATION, ActionRouteState.NEEDS_REPLAN,
                            ActionRouteState.BLOCKED, ActionRouteState.UNSUPPORTED, ActionRouteState.FAILED}):
                    self._return_failed_advice(waiting.control, successor_decision, frame, retire=False)
            return self._proposal(
                MovementV1(), successor_decision.look or LookV1(0.0, 0.0),
                successor_decision.input_lease_ticks, deadline_ns,
                safety_guard=True, retain_body_input=True,
            )
        if body.kind is BodySelectionKind.INCUMBENT_PREFIX:
            self._last_decision = body.decision
            self._close_finished_risk(frame, body.decision)
            if self._risk_failure_reason is None:
                self._continue_execution("executing_safe_prefix_during_handoff")
            return self._proposal(
                body.decision.movement if body.decision.submit_input else MovementV1(),
                body.decision.look, body.decision.input_lease_ticks, deadline_ns,
                route_decision=body.decision, route_control=route_control,
                conditioned_look_intent_id=(conditioned_look_intent_id
                    if conditioned_ordinary_walk else None),
                risk_action_id=risk_action_id,
            )
        return None

    def _consume_route_decision(
        self, decision: ActionRouteDecision, frame: NavigationFrame, deadline_ns: int,
        activity_permit: RecoveryActivityPermit | None,
        *, control: RouteControl,
    ) -> NavigationSessionProposal | None:
        """Route body facts to the existing lifecycle and shared recovery entries."""
        if decision.state is ActionRouteState.COMPLETE:
            self._supervisor.accept_route_completion(control)
        self._last_decision = decision
        self._close_finished_risk(frame, decision)
        active_request_id = control.route.source_request_id
        destination = self._goal_requests.route_destination
        current = self._request or destination
        current_request_id = None if current is None else current.request_id
        route_is_superseded = self._route_goal_superseded(control.route)
        terminal_decisions = {
            ActionRouteState.COMPLETE, ActionRouteState.CANCELLED,
            ActionRouteState.FAILED, ActionRouteState.BLOCKED,
            ActionRouteState.UNSUPPORTED, ActionRouteState.INPUT_LOST,
            ActionRouteState.NEEDS_REPLAN,
        }
        if (decision.state in terminal_decisions and decision.state is not ActionRouteState.COMPLETE
                and control is self._supervisor.incumbent_route):
            self._navigation_checkpoints.clear(frame, decision.reason_code)
        if (self._pending_retry is not None
                and decision.state in terminal_decisions):
            self._resolve_pending_retry(frame)
        elif (self._state is NavigationSessionState.STOPPING
              and self._task_stop_requested()):
            if decision.state in terminal_decisions:
                if self._clear_active_execution():
                    self._finish_pending_probe_terminal(decision.reason_code)
                    self._risk_failure_reason = None
                else:
                    self._reason = "route_release_waiting_for_evidence"
            else:
                self._transition(NavigationTransitionAction.BEGIN_STOPPING, decision.reason_code)
        elif (decision.state is ActionRouteState.INPUT_LOST
              and not route_is_superseded):
            # A route already replaced by a newer goal ends below and plans for
            # that goal; its deviation from an old proof says nothing about the task.
            self._handoff.request_recovery(
                request_id=f"{self.session_id}/end", destination=HandoffDestination.FAIL,
                reason=decision.reason_code, cause=StopCause.INPUT_LOST, budget=self._retry_ledger,
            )
            if self._clear_active_execution():
                self._finish_pending_probe_terminal(decision.reason_code)
                self._snapshot_missing = decision.missing_cells
            else:
                self._transition(
                    NavigationTransitionAction.BEGIN_STOPPING,
                    "route_release_waiting_for_evidence",
                )
        elif (self._edge_probe is not None and self._edge_probe.owned
                and decision.state in {
                    ActionRouteState.FAILED,
                    ActionRouteState.BLOCKED,
                    ActionRouteState.UNSUPPORTED,
                }):
            # An acquisition owner and its suspended route are one body
            # responsibility.  If solving the acquired action fails, stop the
            # probe before any generic route-restart path runs; otherwise the
            # route can disappear while the probe waits forever in READY.
            if not self._request_probe_stop(
                    StopCause.MOTION_UNSOLVABLE,
                    terminal=NavigationSessionState.FAILED,
                    terminal_reason=decision.reason_code):
                self._apply_decision_state(decision)
        elif (self._handoff.stop_request is not None
                and self._handoff.stop_request.destination is HandoffDestination.REPLAN
                and decision.state in terminal_decisions):
            self._resolve_pending_retry(frame)
        elif (destination is not None and active_request_id == destination.request_id
                and not route_is_superseded
                and decision.state is ActionRouteState.COMPLETE
                and control.route.goal_state != destination.goal_state):
            if self._clear_active_execution():
                reason = self._advice_reason or "route_advice_extension_required"
                leg, version = self._advice_failure
                self._report_route_advice_wait(reason, self._ground_navigation.progress.local_missing,
                                              failed_leg=leg, failure_version=version)
            else:
                self._continue_execution("ground_prefix_release_pending")
        elif (destination is not None and active_request_id == destination.request_id
                and not route_is_superseded
                and decision.state in {ActionRouteState.NEEDS_INFORMATION, ActionRouteState.NEEDS_REPLAN,
                                       ActionRouteState.BLOCKED, ActionRouteState.UNSUPPORTED,
                                       ActionRouteState.FAILED}):
            self._return_failed_advice(control, decision, frame)
        elif ((active_request_id != current_request_id
              or route_is_superseded
              or (decision.failure_cause is StopCause.GOAL_POSITION_NOT_REACHED
                  and (self._pending_goal is not None
                       or (self._request is not None
                           and control.route.goal_revision
                               != self._request.goal_revision))))
              and not (
                  decision.state is ActionRouteState.NEEDS_REPLAN
                  and self._has_independent_recovery_request(control)
                  and decision.failure_cause in {
                      None, StopCause.MOTION_UNSOLVABLE, StopCause.DEPENDENCY_CHANGED,
                  }
              )):
            if decision.state in terminal_decisions:
                if self._clear_active_execution():
                    if self._pending_goal is not None:
                        self._resume_pending_goal(frame)
                    else:
                        coordinator = self._planning_coordinator
                        start = (None if coordinator is None or coordinator.request is None
                                 else coordinator.request.start)
                        if (coordinator is not None and coordinator.has_owned_work
                                and coordinator.work_identity.work_kind is AsyncWorkKind.PLANNING
                                and start is not None
                                and math.hypot(start.column_x + .5 - frame.body.position[0],
                                               start.column_z + .5 - frame.body.position[2])
                                    <= CONNECTION_FALLBACK_MAX_BLOCKS):
                            self._resume_planning_transition(
                                frame, "replacement_plan_still_running")
                        else:
                            # The replacement candidate may have been consumed
                            # while the incumbent still owned the body. Re-anchor
                            # from the observed release position.
                            self._reissue_request_from_current(
                                frame, "replacement_route_reanchored",
                                computation_invalidation=(
                                    ComputationInvalidationCause.NEW_STATE_ANCHOR
                                ),
                            )
                else:
                    if (self._edge_probe is not None
                            and self._edge_probe.owned
                            and self._request_probe_stop(
                                StopCause.MOTION_UNSOLVABLE,
                            )):
                        return self._proposal(
                            self._probe_movement(frame),
                            LookV1(0.0, 0.0),
                            1,
                            deadline_ns,
                            safety_guard=True,
                        )
                    self._transition(
                        NavigationTransitionAction.BEGIN_STOPPING,
                        "route_release_waiting_for_evidence",
                    )
            else:
                self._continue_execution(
                    "executing_safe_prefix_during_replan",
                )
                if self._pending_goal is None:
                    self._snapshot_missing = decision.missing_cells
        elif (decision.state is ActionRouteState.COMPLETE
                and self._request is not None
                and control.route.route_id == self._ground_navigation.progress.accepted_prefix_id
                and control.route.goal_state != self._request.goal_state):
            if self._clear_active_execution():
                self._direct_goal_request_id = self._request.request_id
                self._continue_execution('ground_prefix_completed')
            else:
                self._continue_execution('ground_prefix_release_pending')
        elif (self._interaction_approach_pending
                and decision.state is ActionRouteState.COMPLETE):
            if self._clear_active_execution():
                self._interaction_approach_pending = False
                self._transition(
                    NavigationTransitionAction.REQUIRE_INTERACTION,
                    "interaction_work_position_reached",
                )
            else:
                self._transition(
                    NavigationTransitionAction.BEGIN_STOPPING,
                    "route_release_waiting_for_evidence",
                )
        elif decision.state is ActionRouteState.NEEDS_REPLAN:
            assert self._active_route is not None and self._retry_ledger is not None
            self._snapshot_missing = decision.missing_cells
            attempt_id = (
                None if control.coordinator is None else
                control.coordinator.last_failure_attempt_id
            ) or (
                f"{control.route.source_request_id}:"
                f"{control.route.route_id}:"
                f"{decision.action_index}:{decision.reason_code}"
            )
            recovery = self._handoff.request_recovery(
                request_id=attempt_id, destination=HandoffDestination.REPLAN,
                reason=decision.reason_code, budget=self._retry_ledger,
                cause=decision.failure_cause or StopCause.MOTION_UNSOLVABLE,
                missing_cells=decision.missing_cells,
                activity_permit=activity_permit,
                recovery_identity=RecoveryIdentity(
                    frame.body.sequence_id, attempt_id,
                ),
                exhausted_reason_prefix=(
                    "normal_landing_goal_continuation"
                    if decision.failure_cause is StopCause.GOAL_POSITION_NOT_REACHED
                    else None
                ),
            )
            if recovery.limit_status is not None:
                request = self._handoff.stop_request
                assert request is not None
                self._request_ending(
                    HandoffDestination.FAIL, request.cause, request.reason,
                    stopping_reason=request.reason,
                )
                if self._clear_active_execution():
                    self._finish_pending_probe_terminal(request.reason)
            elif self._pending_retry is None:
                self._transition(
                    NavigationTransitionAction.MARK_FAILED,
                    "replan_retry_event_already_consumed",
                )
            else:
                if self._can_prepare_recovery_successor():
                    incumbent = self._supervisor.incumbent_route
                    assert incumbent is not None
                    if self._stopped_incumbent_route_id != incumbent.route.route_id:
                        self._stopped_incumbent_route_id = incumbent.route.route_id
                        if not self._has_independent_recovery_request(incumbent):
                            # A newer task-update request has its own basis;
                            # the old route's first STOP must not retire it.
                            self._goal_requests.invalidate_computation(
                                ComputationInvalidationCause.BASIS_INVALIDATED,
                            )
                    incumbent.request_stop(self._handoff.stop_request.cause)
                self._resolve_pending_retry(frame)
        elif (self._state is NavigationSessionState.STOPPING
              and self._edge_probe is not None
              and self._edge_probe.ready
              and decision.submit_input
              and decision.movement != MovementV1()):
            self._reason = "route_handoff_waiting_for_selected_command"
        else:
            self._apply_decision_state(decision)
        return None

    def _return_failed_advice(self, control, decision, frame, *, retire=True) -> None:
        accepted = self._advice_accepted
        failure = None if control.coordinator is None else control.coordinator.terminal_failure
        index = decision.action_index if failure is None else failure.action_index
        missing = tuple(cell for cell in decision.missing_cells
                        if frame.world.cell(cell).knowledge is CellKnowledge.UNKNOWN)
        static_failure = (failure is not None
                          and failure.kind is MotionTerminalFailureKind.NO_SOLUTION
                          and bool(failure.read_cells))
        version, leg = None, None
        if accepted is not None and accepted.route_id == control.route.route_id:
            version = accepted.version
            if (missing or static_failure) and 0 <= index < len(accepted.action_legs):
                leg = accepted.action_legs[index]
                if leg is not None and not missing:
                    action = control.route.action_route.actions[index]
                    leg = replace(leg, read_cells=tuple(sorted(set(
                        (*leg.read_cells, *action.dependencies, *failure.read_cells)))))
        if (decision.state is not ActionRouteState.NEEDS_INFORMATION
                and (not retire or self._clear_active_execution())):
            advice = self._ground_navigation.advice
            if advice is not None and advice.version == version:
                incumbent = self._supervisor.incumbent_route
                self._advice_attempt = (frame.body.position, advice.version,
                    frame.world.geometry_revision, None if incumbent is None else incumbent.route.route_id)
        if missing:
            reason = "ground_segment_requires_information"
        else:
            reason = "route_advice_blocked" if leg is not None else "route_advice_not_attachable"
        self._report_route_advice_wait(reason, missing, failed_leg=leg, failure_version=version)

    def _landing_preview_decision(
        self, decision: ActionRouteDecision, frame: NavigationFrame,
        conditioned_look_intent_id: str | None,
    ) -> ActionRouteDecision:
        if (conditioned_look_intent_id is not None or not decision.submit_input
                or decision.verified_command_index is not None):
            return decision
        entry = self._landing_preview_entry(frame)
        if entry is None:
            return decision
        executor, coordinator = self._executor, self._coordinator
        assert executor is not None
        if (executor.has_verified_motion(executor.action_index)
                or executor.has_verified_motion(executor.action_index + 1)
                or (coordinator is not None
                    and coordinator.async_diagnostics.resources)):
            return decision
        # Run after body selection: a solve submitted by this frame's Walk
        # already appears in the coordinator's owned resources above. Its
        # required zero-look prefix must remain unchanged.
        look = information_look_for_missing_cells(
            frame, (entry.landing_cell,), {entry.landing_cell: "outside_view"},
            lower_region_positions=frozenset({entry.landing_cell}),
        )
        if look is None or abs(look.pitch_delta_degrees) <= 1.0e-6:
            return decision
        yaw_delta = 0.0 if decision.look is None else decision.look.yaw_delta_degrees
        return replace(decision, look=LookV1(yaw_delta, look.pitch_delta_degrees))

    def _route_proposal(
        self, body: BodyFrameResult, frame: NavigationFrame, state_anchor: StateAnchor | None,
        deadline_ns: int, risk_action_id: str | None, conditioned_look_intent_id: str | None,
    ) -> NavigationSessionProposal:
        """Assemble a body decision with the existing bounded recovery guard."""
        decision = body.decision
        conditioned_ordinary_walk = body.route_advance.conditioned_ordinary_walk
        if (self._state is NavigationSessionState.STOPPING
                and (self._task_stop_requested()
                     or (self._handoff.stop_request is not None
                         and self._handoff.stop_request.planning_permit_kind
                             is not PlanningAttemptPermitKind.RETRY))
                and self._executor is not None
                and self._edge_probe is None):
            self._check_recovery_wait(frame)
            if (self._recovery_wait_capacity_exhausted
                    or self._recovery_wait_status in {
                        WaitVerdict.EXHAUSTED_TICKS,
                        WaitVerdict.EXHAUSTED_CLOCK,
                    }):
                self._reason = "recovery_unresolved"
        if (self._close_requested and self._executor is None
                and self._edge_probe is None):
            self._finalize_close()
        movement = decision.movement if decision.submit_input else MovementV1()
        recovery_override = False
        recovery_look = None
        if (self._state is NavigationSessionState.STOPPING
                and self._executor is not None
                and (self._recovery_wait_capacity_exhausted
                     or self._recovery_wait_status in {
                         WaitVerdict.EXHAUSTED_TICKS,
                         WaitVerdict.EXHAUSTED_CLOCK,
                     })):
            movement, recovery_look = self._recovery_tick(frame, state_anchor)
            recovery_override = True
        if self._edge_probe is not None:
            if (decision.submit_input
                    and decision.verified_command_index is not None):
                # The route proposal has not won Runtime arbitration yet.
                # Keep acquisition ownership until adopt_result registers the
                # selected command and its actual control sequence.
                pass
            elif self._edge_probe.active:
                movement = MovementV1(sneak=True)
        decision = self._landing_preview_decision(
            decision, frame, conditioned_look_intent_id,
        )
        self._last_decision = decision
        information_look = (self._information_look(frame)
            if (conditioned_look_intent_id is not None
                and self._state is NavigationSessionState.NEEDS_INFORMATION)
            else None)
        proposal = self._proposal(
            movement,
            (recovery_look if recovery_override else
             (decision.look or LookV1(0.0, 0.0))
             if self._edge_probe is not None else decision.look),
            1 if recovery_override else decision.input_lease_ticks,
            deadline_ns,
            route_decision=None if recovery_override else decision,
            route_control=body.route_advance.control,
            conditioned_look_intent_id=(
                conditioned_look_intent_id
                if conditioned_ordinary_walk and information_look is None else None
            ),
            information_look=information_look,
            safety_guard=self._edge_probe is not None or recovery_override,
            risk_action_id=risk_action_id,
            retain_body_input=(
                self._state is NavigationSessionState.STOPPING
                and self._executor is not None
            ),
        )
        return replace(proposal, caller_look_accepted=information_look is None)

    def register_verified_submission(
        self,
        proposal: NavigationSessionProposal,
        *,
        control_sequence: int,
        actual_movement: MovementV1 | None = None,
    ) -> None:
        decision = proposal.route_decision
        route_control = (None if proposal.route_owner_id is None else
                         proposal.route_control)
        if (decision is None or route_control is None
                or (route_control is not self._supervisor.incumbent_route
                    and route_control is not self._supervisor.route)):
            return
        if (actual_movement is not None
                and actual_movement != decision.movement):
            raise ContractViolation("selected route movement differs from proposal")
        if decision.material_proof is not None and actual_movement is not None:
            self._motion_residual.register_ground_material_proof(
                control_sequence, decision.material_proof,
            )
        self._supervisor.record_selected_route_input(
            route_control, decision.action_index, control_sequence=control_sequence,
            body_phase=(None if self._frame is None else
                        route_control.activity(self._frame, decision).phase),
        )
        if (decision.verified_command_index is not None
                and decision.expected_movement_tick is not None):
            route_control.executor.register_verified_submission(
                decision.verified_command_index,
                control_sequence=control_sequence,
                requested_movement_tick=decision.expected_movement_tick,
                requested_latest_movement_tick=decision.latest_movement_tick,
            )
        elif (self._frame is not None
                and decision.action_index == route_control.action_index
                and action_spec(route_control.route.action_route.actions[
                    decision.action_index]).tracking_activity):
            # Ordinary input has one current confirmation slot and no verified
            # motion program. Reuse the selected-input delivery to its controller.
            route_control.executor.register_verified_submission(
                0, control_sequence=control_sequence,
                requested_movement_tick=(decision.expected_movement_tick
                    if decision.expected_movement_tick is not None else
                    (self._frame.body.movement_tick_id
                     if self._frame.body.movement_tick_id is not None else
                     self._frame.body.sequence_id) + 1),
                requested_latest_movement_tick=decision.latest_movement_tick,
            )
        if proposal.risk_action_id is not None:
            assert self._risk_ledger is not None
            status = self._risk_ledger.mark_submitted(
                proposal.risk_action_id, control_sequence,
            )
            if status is RiskSubmissionStatus.CAPACITY_EXHAUSTED:
                self._risk_submission_capacity_exhausted = True
                self._risk_failure_reason = "risk_submission_capacity_exhausted"
                self._request_ending(HandoffDestination.FAIL, StopCause.CANCELLED,
                                     self._risk_failure_reason)
        handoff = None
        if (self._supervisor.has_pending_route
                and self._supervisor.route is route_control
                and self._frame is not None
                and decision.submit_input
                and decision.movement != MovementV1()):
            handoff = self._supervisor.adopt_route_selection(
                self._frame, selected=True,
                control_sequence=control_sequence,
                movement=decision.movement,
            )
            if handoff is not None:
                self._stopped_incumbent_route_id = None
                self._route_reported_damage_points = {
                    key: value for key, value in self._route_reported_damage_points.items()
                    if key == id(route_control.executor)
                }
                if self._can_prepare_recovery_successor():
                    self._handoff.finish_replanning_handoff(
                        self._frame, handoff=handoff, budget=self._retry_ledger,
                    )
                    self._end_session_recovery_wait()
            if (handoff is not None
                    and self._state is NavigationSessionState.STOPPING):
                self._transition(
                    NavigationTransitionAction.RESUME_EXECUTION_AFTER_HANDOFF,
                    "selected_successor_route_command_received_handoff",
                    handoff=handoff,
                )
        if (self._supervisor.incumbent_route is route_control and self._frame is not None
                and decision.submit_input and decision.movement != MovementV1()):
            route_id = route_control.route.route_id
            accepted = self._advice_accepted
            if accepted is not None and accepted.route_id == route_id:
                version = accepted.version
                if accepted.checkpoint_legs != ():
                    observed = self._adapter.latest_frame
                    if observed is None or observed.session == self._frame.session:
                        # Runtime can advance the shared world before reporting selection.
                        frame = (self._frame if observed is None else
                                 replace(self._frame, world=observed.world))
                        self._navigation_checkpoints.accepted(
                            route_control.route, frame, accepted.checkpoint_legs,
                            destination=accepted.destination, known_end=accepted.known_end,
                            ground_profile=self.profiles.ground,
                        )
                    self._advice_accepted = replace(accepted, checkpoint_legs=())
            else:
                version = None
                if handoff is not None:
                    self._navigation_checkpoints.clear(self._frame, reason="route_replaced")
            need = self._advice_need
            if (need is not None and route_control.route.goal_revision == need.goal_revision
                    and route_id != need.incumbent_route_id):
                self._advice_taken = RouteAdviceTakeover(
                    need.need_id, route_id, version, control_sequence, time.perf_counter_ns(),
                )
                self._cancel_route_advice_need("takeover")
        if (self._edge_probe is not None and self._edge_probe.ready
                and self._frame is not None
                and proposal.report.route_id == route_control.route.route_id
                and proposal.report.goal_revision
                    == route_control.route.goal_revision
                and decision.submit_input
                and decision.movement != MovementV1()
                and self._edge_probe.belongs_to_action(
                    route_control.route.route_id,
                    route_control.route.route_revision,
                    decision.action_index,
                )):
            transferred_probe = self._edge_probe
            handoff = self._supervisor.transfer_probe_to_route(
                self._frame, route_id=route_control.route.route_id,
                route_revision=route_control.route.route_revision,
                action_index=decision.action_index,
                movement=decision.movement,
                control_sequence=control_sequence,
                movement_tick_id=None,
            )
            self._end_probe_waits(transferred_probe)
            if self._state is NavigationSessionState.STOPPING:
                self._transition(
                    NavigationTransitionAction.RESUME_EXECUTION_AFTER_HANDOFF,
                    "selected_route_command_received_probe_handoff",
                    handoff=handoff,
                )

    def reject_unselected_route_proposal(
        self, proposal: NavigationSessionProposal,
        frame: NavigationFrame,
    ) -> None:
        if type(frame) is not NavigationFrame:
            raise ContractViolation("route arbitration requires a current frame")
        self._release_unselected_risk(proposal)
        pending = self._supervisor.route
        if (not self._supervisor.has_pending_route
                or pending is None or proposal.route_decision is None
                or not proposal.route_decision.submit_input
                or proposal.route_control is not pending):
            return
        optional_refinement = pending.route.refinement_parent_id is not None
        self._supervisor.discard_pending_route()
        if optional_refinement:
            return
        self._reissue_request_from_current(
            frame,
            "route_handoff_not_selected",
            computation_invalidation=ComputationInvalidationCause.NEW_STATE_ANCHOR,
        )

    def discard_prepared_proposal(
        self, proposal: NavigationSessionProposal,
        frame: NavigationFrame,
    ) -> None:
        """A parent discarded this frame before Runtime could arbitrate it."""
        if type(frame) is not NavigationFrame:
            raise ContractViolation("discarded navigation frame is invalid")
        self._release_unselected_risk(proposal)
        pending = self._supervisor.route
        if (self._supervisor.has_pending_route and pending is not None
                and proposal.route_control is pending):
            optional_refinement = pending.route.refinement_parent_id is not None
            self._supervisor.discard_pending_route()
            if optional_refinement:
                return
            self._reissue_request_from_current(
                frame,
                "route_handoff_proposal_discarded",
                computation_invalidation=ComputationInvalidationCause.NEW_STATE_ANCHOR,
            )

    def cancel(self, reason: str) -> None:
        self._reject_route_risk_reentry()
        if type(reason) is not str or not reason.strip():
            raise ContractViolation("navigation cancellation reason is required")
        if self._closed:
            raise ContractViolation("navigation session is closed")
        self._admit_command_event(NavigationSessionEvent.CANCEL)
        if (self._request is not None or self._pending_goal is not None
                or self._goal_requests.route_destination is not None):
            self._goal_requests.invalidate_computation(ComputationInvalidationCause.CANCELLED)
        self._request_ending(HandoffDestination.CANCEL, StopCause.CANCELLED,
                             reason.strip(), stopping_reason="cancellation_requested")

    @property
    def body_transfer_pending(self) -> bool:
        return self._body_transfer is not None

    @property
    def body_transfer_reason(self) -> str | None:
        """Diagnostic for the latest transfer completion refusal."""
        return self._body_transfer_reason

    def begin_body_transfer(
        self, successor_source_id: str, reason: str, *, input_floor: int,
        suspended_for_interaction: bool = False,
    ) -> None:
        """Retire navigation controls while a successor owns physical recovery."""
        require_identifier(successor_source_id, "navigation body successor source")
        require_identifier(reason, "navigation body transfer reason")
        if type(input_floor) is not int or input_floor < 0:
            raise ContractViolation("navigation body input floor must be nonnegative")
        terminal = self.report.terminal
        if (self._closed or self._frame is None
                or (self._source is None and not suspended_for_interaction)
                or self._body_transfer is not None
                or (not terminal and self._handoff.accepted_ending)):
            raise ContractViolation("navigation body transfer requires an active owner")
        if self._source is not None and successor_source_id == self._source.source_id:
            raise ContractViolation("navigation body successor must be another source")
        if not terminal:
            self._handoff.request_recovery(
                request_id=f"{self.session_id}/body-transfer",
                destination=HandoffDestination.CANCEL, reason=reason,
                cause=StopCause.CANCELLED, budget=self._retry_ledger,
            )
        self._body_transfer = NavigationBodyTransfer(
            successor_source_id, reason, input_floor, self._frame.session,
            (self._supervisor.incumbent_route.owner_id
             if self._supervisor.incumbent_route is not None else "navigation-session"),
        )
        self._body_transfer_reason = None
        self._goal_requests.invalidate_computation(ComputationInvalidationCause.CANCELLED)
        if self._planning_coordinator is not None:
            self._planning_coordinator.cancel_work("body_transferred_to_successor")
        self._commit_applied_risk(self._frame, self._control_ledger)
        for control in (self._supervisor.incumbent_route, self._supervisor.route):
            if control is not None:
                self._record_completed_movement_damage(control=control)
        self._end_probe_waits(self._edge_probe)
        self._supervisor.transfer_body_to_successor(reason, input_floor=input_floor)
        self._clear_pending_action_boundary()
        self._required_interaction = None
        self._interaction_approach_pending = False
        if not terminal:
            self._transition(NavigationTransitionAction.BEGIN_STOPPING, reason)

    def complete_body_transfer(
        self, observation: ObservationSnapshotV3, ledger: InputApplicationLedger,
    ) -> bool:
        """Settle original navigation input and risk after successor release."""
        transfer = self._body_transfer
        if transfer is None:
            self._body_transfer_reason = "body_transfer_not_pending"
            return False
        if type(ledger) is not InputApplicationLedger:
            raise ContractViolation("body transfer completion requires the Runtime input ledger")
        if world_session_from_observation(observation) != transfer.world_session:
            self._body_transfer_reason = "world_session_changed"
            self.handle_control_unavailable()
            self.ingest(observation)
            return False
        frame = self.ingest(observation)
        anchor = self.execution_anchor(observation, ledger)
        self._control_ledger, self._control_anchor = ledger, anchor
        responsibility = assess_input_responsibility(
            ledger, anchor, previous_sequence_floor=transfer.input_floor,
        )
        if responsibility.disposition not in {
            InputResponsibilityDisposition.CLEAR,
            InputResponsibilityDisposition.TRANSFERABLE_FROM_CURRENT_ANCHOR,
        }:
            self._body_transfer_reason = "input_" + responsibility.disposition.value
            return False
        self._commit_applied_risk(frame, ledger)
        self._close_finished_risk(frame, None)
        risk = self._risk_ledger
        if risk is not None:
            for action in risk.snapshot_actions():
                if action.state is RiskActionState.RESERVED:
                    risk.release_unstarted(
                        action.action_id, RiskReleaseEvidence.CONFIRMED_NOT_APPLIED,
                        input_ledger=ledger,
                    )
            if (risk.held_points > 1.0e-9 or any(
                    action.state is not RiskActionState.SETTLED
                    for action in risk.snapshot_actions())):
                self._body_transfer_reason = "risk_unsettled"
                return False
        self._supervisor._last_handoff = HandoffEvidence(
            owner_id=transfer.owner_id,
            world_session=frame.session,
            disposition=HandoffDisposition.QUIESCENT,
            observation_sequence_id=frame.body.sequence_id,
            movement_tick_id=frame.body.movement_tick_id,
            movement=MovementV1(),
            reason="successor_released_stable_body",
            successor_id=None,
            control_sequence=transfer.input_floor,
        )
        if not self.report.terminal:
            self._finish_pending_probe_terminal(transfer.reason)
        self._body_transfer = None
        self._body_transfer_reason = None
        return True

    def close(self) -> None:
        if self._resources_only_closed:
            return
        if self._closed:
            return
        if self._body_transfer is not None:
            self.handle_control_unavailable()
        self._admit_command_event(NavigationSessionEvent.CLOSE)
        self._close_requested = True
        if self._state in {
            NavigationSessionState.COMPLETE,
            NavigationSessionState.CANCELLED,
            NavigationSessionState.FAILED,
            NavigationSessionState.CLOSED,
        }:
            # Task outcome and resource lifetime are separate.  Once the
            # task has a terminal outcome, closing workers must not rewrite
            # that outcome or re-enter body-control states.
            self._finalize_close()
            return
        self._request_ending(HandoffDestination.CLOSE, StopCause.CLOSED, "closed",
                             stopping_reason="closing_after_body_control")

    def close_resources_only(self) -> NavigationResourceCloseReportV1:
        """Stop compute resources without ending body/proof ownership."""
        if self._resources_only_closed:
            return self._resource_close_report()
        if self._planning_coordinator is not None:
            self._planning_coordinator.cancel_work("transport_unresolved")
        if self._owns_motion_result_inbox:
            if self._motion_worker is not None and self._owns_motion_worker:
                self._motion_result_inbox.attach_worker(self._motion_worker)
            self._motion_close_report = self._motion_result_inbox.close(
                close_worker=self._owns_motion_worker,
            )
        if self._owns_planner_worker and hasattr(self._planner, "close"):
            self._planner.close()
        report = self._resource_close_report()
        self._resources_only_closed = report.resources_closed
        return report

    def _resource_close_report(self) -> NavigationResourceCloseReportV1:
        motion = self._motion_close_report or MotionCloseReport()
        planner_alive = (
            self._owns_planner_worker
            and callable(getattr(self._planner, "is_alive", None))
            and self._planner.is_alive()
        )
        open_handles = int(bool(planner_alive))
        return NavigationResourceCloseReportV1(
            motion.live_workers,
            motion.live_receivers,
            motion.live_queue_feeders,
            open_handles,
            motion.unexpected_feeder_errors,
            motion.timed_out,
        )

    def _validate_successor_task_id(self, task_id: str) -> None:
        if (self._declared_successor_task_id is not None
                and task_id != self._declared_successor_task_id):
            raise ContractViolation("navigation successor start changed declared task identity")

    def spawn_successor(
        self, session_id: str, *, task_id: str,
    ) -> "NavigationSession":
        """Move reusable workers into a lifecycle declared for a new task."""
        require_identifier(session_id, "successor navigation session id")
        require_identifier(task_id, "successor navigation task id")
        original_task_id = (
            self._retry_ledger.task_id if self._retry_ledger is not None
            else self._risk_ledger.task_id if self._risk_ledger is not None
            else self._declared_successor_task_id
        )
        if task_id == original_task_id:
            raise ContractViolation("navigation successor requires a different task identity")
        if self._closed:
            raise ContractViolation("closed navigation session has no successor")
        if not self.report.terminal or self._source is not None:
            raise ContractViolation(
                "navigation successor requires a released terminal session"
            )
        successor = NavigationSession(
            session_id,
            self.profiles,
            planner_worker=self._planner,
            owns_planner_worker=self._owns_planner_worker,
            motion_worker=self._motion_worker,
            motion_result_inbox=self._motion_result_inbox,
            observation_adapter=self._adapter,
            route_admitter=self._admitter,
            clock_ns=self._clock,
            snapshot_cells_per_step=self._snapshot_cells_per_step,
            planning_margin_cells=self._planning_margin,
            bridge_policy=self._bridge_policy,
            terrain_change_policy=self._terrain_change_policy,
            landing_preview=self._landing_preview,
            require_landing_sight=self._require_landing_sight,
        )
        successor._declared_successor_task_id = task_id
        successor._owns_motion_worker = self._owns_motion_worker
        self._owns_planner_worker = False
        self._owns_motion_worker = False
        self._owns_motion_result_inbox = False
        self._finalize_close()
        return successor

    @property
    def persistent_limit_holding_available(self) -> bool:
        """Report whether a persistent limit has reached a fully released hold."""
        ledger = self._retry_ledger
        risk = self._risk_ledger
        return (
            self.report.terminal and not self._closed and self._source is None
            and ledger is not None and risk is not None
            and ledger.policy.kind is RecoveryBudgetKind.PERSISTENT
            and ledger.recovery_limit_status in REOPENABLE_PERSISTENT_LIMIT_STATUSES
            and ledger.active_recovery_id is None and not ledger.active_waits()
            and risk.held_points <= 1.0e-9
            and all(
                action.state is RiskActionState.SETTLED for action in risk.snapshot_actions()
            )
            and self._supervisor.route is None and self._edge_probe is None
        )

    def reopen_persistent_continuation(
        self, *, demand_changed: bool,
    ) -> SameTaskContinuationEvidence | None:
        if not self.persistent_limit_holding_available:
            return None
        ledger = self._retry_ledger
        assert ledger is not None
        if not ledger.reopen_persistent_after_limit(demand_changed=demand_changed):
            return None
        return self.same_task_continuation_evidence()

    def same_task_continuation_evidence(
        self,
    ) -> SameTaskContinuationEvidence | None:
        """Expose a continuation token only after every task owner released."""
        ledger = self._retry_ledger
        risk = self._risk_ledger
        if (not self.report.terminal or self._closed or self._source is not None
                or self._body_transfer is not None
                or ledger is None or risk is None
                or not ledger.can_resume_same_task_continuation()
                or ledger.active_recovery_id is not None
                or ledger.active_waits()
                or risk.held_points > 1.0e-9
                or any(
                    action.state is not RiskActionState.SETTLED
                    for action in risk.snapshot_actions()
                )
                or self._supervisor.route is not None
                or self._edge_probe is not None):
            return None
        return SameTaskContinuationEvidence(
            self.session_id,
            ledger.task_id,
            self._goal_requests.reach_policy,
            self._goal_requests.planning_policy,
            ledger,
            risk,
            self._task_damage_budget,
            self._movement_damage_spent_points,
            self._terrain_ledger.placement_remaining,
            self._goal_requests.urgency,
            self._terrain_ledger.mining_remaining,
            self._terrain_ledger.recently_placed,
            self._terrain_ledger.settled_interaction_ids,
        )

    def rebuild_same_task(
        self,
        session_id: str,
        evidence: SameTaskContinuationEvidence,
    ) -> "NavigationSession":
        """Move one still-live task into a fresh Session shell."""
        require_identifier(session_id, "same-task navigation session id")
        if type(evidence) is not SameTaskContinuationEvidence:
            raise ContractViolation("same-task rebuild requires typed evidence")
        current = self.same_task_continuation_evidence()
        if current is None or evidence != current:
            raise ContractViolation(
                "same-task rebuild evidence is absent, stale, or foreign"
            )
        if not evidence.retry_ledger.resume_same_task_continuation():
            raise ContractViolation("same-task recovery budget cannot be reopened")
        continuation = NavigationSession(
            session_id,
            self.profiles,
            planner_worker=self._planner,
            owns_planner_worker=self._owns_planner_worker,
            motion_worker=self._motion_worker,
            motion_result_inbox=self._motion_result_inbox,
            observation_adapter=self._adapter,
            route_admitter=self._admitter,
            clock_ns=self._clock,
            snapshot_cells_per_step=self._snapshot_cells_per_step,
            planning_margin_cells=self._planning_margin,
            bridge_policy=self._bridge_policy,
            terrain_change_policy=self._terrain_change_policy,
            retry_ledger=evidence.retry_ledger,
            risk_ledger=evidence.risk_ledger,
            landing_preview=self._landing_preview,
            require_landing_sight=self._require_landing_sight,
        )
        continuation._goal_requests.select_reach_policy(evidence.reach_policy)
        continuation._goal_requests.select_planning_policy(
            evidence.planning_policy,
        )
        continuation._goal_requests.select_urgency(evidence.urgency)
        continuation._task_damage_budget = evidence.damage_budget
        continuation._movement_damage_spent_points = float(
            evidence.movement_damage_spent_points
        )
        continuation._terrain_ledger = TerrainLedger(
            evidence.bridge_remaining,
            evidence.mining_remaining,
            evidence.recently_placed,
            evidence.settled_interaction_ids,
        )
        continuation._owns_motion_worker = self._owns_motion_worker
        self._owns_planner_worker = False
        self._owns_motion_worker = False
        self._owns_motion_result_inbox = False
        self._finalize_close()
        continuation._goal_requests.resume_computation_after_reanchor(self._goal_requests)
        return continuation

    def _finalize_close(self) -> None:
        if self._closed:
            return
        self._body_transfer = None
        self._end_session_waits()
        self._supervisor.request_route_stop(StopCause.CLOSED)
        if self._planning_coordinator is not None:
            self._planning_coordinator.cancel_work("session_closed")
        self._closed = True
        # The successor receives this same service. Only its current shell
        # may close it; retained proof uses stay readable after compute close.
        if self._owns_motion_result_inbox:
            if self._motion_worker is not None and self._owns_motion_worker:
                self._motion_result_inbox.attach_worker(self._motion_worker)
            self._motion_close_report = self._motion_result_inbox.close(close_worker=self._owns_motion_worker)
        if self._owns_planner_worker and hasattr(self._planner, "close"):
            self._planner.close()
        # COMPLETE/CANCELLED/FAILED describe the task result and remain
        # immutable after they are reached.  ``_closed`` separately records
        # that this session shell is closed. The report separately records
        # timed-out computation resources and unresolved body references.
        if self._state not in {
            NavigationSessionState.COMPLETE,
            NavigationSessionState.CANCELLED,
            NavigationSessionState.FAILED,
        }:
            self._transition(NavigationTransitionAction.MARK_CLOSED, 'closed')

    def _replace_request(
        self,
        request: SurfacePlanningRequest,
        frame: NavigationFrame,
        reason: str,
        *,
        preserve_active_route: bool = False,
        planning_permit: PlanningAttemptPermit | None = None,
    ) -> None:
        if (type(request) is SurfacePlanningRequest
                and surface_search_need(request)
                    is SurfaceSearchNeed.SAME_SUPPORT_LOCAL_GOAL):
            self._accept_goal_request(
                request, frame, reason,
                preserve_active_route=preserve_active_route,
                planning_permit=planning_permit,
            )
            return
        coordinator = self._planning_coordinator
        if planning_permit is None and coordinator is not None:
            planning_permit = coordinator.permit_for_task_update(request)
            if planning_permit is None:
                return
        self._direct_goal_request_id = None
        self._direct_planning_permit = None
        self._direct_input_floor = None
        self._direct_mode_wait_frames = 0
        # Replacing a planning request never revokes an active body's owner.
        # The admitted-route handoff below decides when that owner is safe to
        # replace.  Callers may still state the preservation intent explicitly
        # to make the reason visible, but an existing executor is authoritative.
        preserve_active_route = preserve_active_route or self._executor is not None
        if (self._edge_probe is not None
                and not self._edge_probe.belongs_to(
                    request.goal_id, request.goal_revision,
                )):
            self._request_probe_stop(StopCause.ROUTE_REPLACED)
        if not preserve_active_route:
            self._retire_route()
        self._request = request
        self._frame = frame
        self._snapshot_missing = ()
        self._information.select_missing(())
        self._required_interaction = None
        self._interaction_approach_pending = False
        # The new coordinator reads the request's initial cost recipe.
        coordinator = self._ensure_planning_coordinator()
        if planning_permit is None:
            planning_permit = coordinator.permit_for_task_update(request)
            assert planning_permit is not None
        coordinator.begin(
            request,
            frame,
            permit=planning_permit,
            state_anchor=None,
            remaining_damage_budget=self._remaining_damage_budget(),
        )
        if self._state is NavigationSessionState.STOPPING:
            handoff = self._supervisor.last_handoff
            if (handoff is not None
                    and handoff.disposition is HandoffDisposition.QUIESCENT
                    and handoff.world_session == frame.session
                    and handoff.observation_sequence_id
                        == frame.body.sequence_id):
                self._transition(
                    NavigationTransitionAction.REPLAN_AFTER_HANDOFF,
                    reason,
                    handoff=handoff,
                )
            else:
                self._transition(
                    NavigationTransitionAction.BEGIN_STOPPING,
                    "replacement_request_waits_for_handoff_evidence",
                )
        else:
            self._transition(
                NavigationTransitionAction.BEGIN_PLANNING,
                reason,
            )

    def _try_replace_stale_background_request(
        self, *, require_new_goal: bool,
    ) -> bool:
        """Let a pending successor replace an ended stale request before stopping the body."""
        callback = self._on_stale_background_end
        if callback is None or self.report.terminal or self._handoff.accepted_ending:
            return False
        self._on_stale_background_end = None
        return bool(callback(require_new_goal))

    def _fail_planning_or_preserve_incumbent(self, failure: PlanningFailure) -> None:
        """Route the planner's retired work to the sole owner of exit destinations."""
        if (self._request is None or self.report.terminal
                or self._planning_coordinator is None):
            return
        request = self._request
        if (self._on_stale_background_end is not None
                and failure.request_id == request.request_id
                and failure.goal_revision == request.goal_revision
                and failure.world_session_id == request.world_session
                and not self._handoff.accepted_ending
                and self._planning_coordinator.failure_matches_retired_work(failure)
                and self._try_replace_stale_background_request(
                    require_new_goal=(
                        failure.admission_reason
                        is not AdmissionReason.CURRENT_BODY_CANNOT_CONNECT
                    ),
                )):
            return
        incumbent = self._supervisor.incumbent_route
        pending = self._handoff.stop_request
        if (failure.admission_reason is AdmissionReason.CURRENT_BODY_CANNOT_CONNECT
                and failure.request_id == request.request_id
                and failure.goal_revision == request.goal_revision
                and failure.world_session_id == request.world_session
                and self._frame is not None
                and failure.world_session_id == self._frame.session.value
                and self._planning_coordinator.failure_matches_retired_work(failure)
                and (pending is None
                     or pending.destination is HandoffDestination.REPLAN)
                and self._pending_goal is None
                and (incumbent is None
                     or self._has_independent_recovery_request(incumbent))):
            self._supervisor.discard_pending_route()
            self._supervisor.request_route_stop(StopCause.MOTION_UNSOLVABLE)
            if pending is None:
                self._pending_planning_recovery = PendingPlanningRecovery(
                    failure.reason, RetryCause.PLANNING)
            self._transition(NavigationTransitionAction.BEGIN_STOPPING,
                             "connection_refusal_waits_for_body_release")
            return
        if not self._handoff.stage_planning_failure(
                failure, self._request, planning=self._planning_coordinator):
            return
        self._supervisor.discard_pending_route()
        self._supervisor.request_route_stop(StopCause.MOTION_UNSOLVABLE)
        if self._request_probe_stop(StopCause.MOTION_UNSOLVABLE):
            return
        if self._has_body_owner():
            self._transition(NavigationTransitionAction.BEGIN_STOPPING,
                             "replacement_failure_waits_for_body_release")
        else:
            self._finish_pending_probe_terminal(failure.reason)

    def _accept_goal_request(
        self, request: SurfacePlanningRequest, frame: NavigationFrame,
        reason: str, *, preserve_active_route: bool = False,
        planning_permit: PlanningAttemptPermit | None = None,
    ) -> None:
        same_support = (surface_search_need(request)
                        is SurfaceSearchNeed.SAME_SUPPORT_LOCAL_GOAL)
        if not same_support and not self._can_attempt_ground_direct_request(request, frame):
            self._replace_request(
                request, frame, reason,
                preserve_active_route=preserve_active_route,
                planning_permit=planning_permit,
            )
            return
        request = replace(request, work_identity=None)
        self._request = request
        self._frame = frame
        self._pending_goal = None
        self._direct_goal_request_id = request.request_id
        self._direct_planning_permit = planning_permit
        self._direct_input_floor = None
        self._direct_mode_wait_frames = 0
        self._prepare_background_route_costs(
            request, frame, ("same_support_local_goal" if same_support else
                             "ground_direct_precedes_background_planning"),
        )
        self._snapshot_missing = ()
        self._information.select_missing(())
        self._required_interaction = None
        self._interaction_approach_pending = False
        self._continue_execution(
            "same_support_local_goal" if same_support else "ground_direct_pending",
        )

    def _prepare_background_route_costs(self, request, frame, cancellation_reason):
        planning = self._planning_coordinator
        if request.cost_recipe is not None:
            planning = self._ensure_planning_coordinator()
        if planning is None:
            return
        if request.cost_recipe is not None:
            planning.update_cost_recipe(request.cost_recipe)
        if planning.has_cost_work:
            return
        if planning.has_owned_work:
            planning.cancel_work(cancellation_reason)
        if request.cost_recipe is not None:
            planning.begin_costs_only(request, frame, state_anchor=None,
                remaining_damage_budget=self._remaining_damage_budget())
        else:
            planning.cancel_work(cancellation_reason)

    def _background_route_costs(self) -> bool:
        planning, request = self._planning_coordinator, self._request
        if planning is None or request is None or not planning.has_cost_work:
            return False
        return (self._direct_goal_request_id == request.request_id
                or (self._active_route is not None
                    and self._active_route.source_request_id == request.request_id))

    def _advance_background_route_costs(self, frame, state_anchor) -> bool:
        if not self._background_route_costs():
            return False
        self._planning_coordinator.advance_costs_only(frame,
            current_scope=self.current_computation_scope, state_anchor=state_anchor,
            edge_probe=self._edge_probe,
            remaining_damage_budget=self._remaining_damage_budget())
        return True

    def _can_attempt_ground_direct_request(
        self,
        request: SurfacePlanningRequest,
        frame: NavigationFrame,
    ) -> bool:
        goal = request.goal_state
        same_support = (surface_search_need(request)
                        is SurfaceSearchNeed.SAME_SUPPORT_LOCAL_GOAL)
        return (
            (same_support or self._goal_requests.planning_policy
                is GoalPlanningPolicy.PROVED_LOCAL_DIRECT_THEN_BACKGROUND)
            and request.start.vertical_band == request.goal.vertical_band
            and goal is not None
            and MovementMode.WALK in goal.allowed_modes
            and "standing" in goal.allowed_poses
            and self._ordinary_walk_can_continue_during_direct(frame)
        )

    def _ordinary_walk_can_continue_during_direct(
        self, frame: NavigationFrame,
    ) -> bool:
        if (not frame.body.is_on_ground
                or frame.body.pose != "standing"
                or observed_ground_mode(frame.body) not in (MovementMode.WALK, MovementMode.SPRINT)
                or self._current_risk_action_has_started()):
            return False
        incumbent = self._supervisor.incumbent_route
        if incumbent is None:
            return True
        action_index = incumbent.action_index
        actions = incumbent.route.action_route.actions
        if not 0 <= action_index < len(actions):
            return False
        action = actions[action_index]
        return (
            action_spec(action).may_continue_during_direct(
                action, incumbent.executor.ground_traversal_ready_for_direct(frame))
            and not incumbent.requires_safe_handoff(frame)
        )

    def _reanchor_same_support_handoff(self) -> None:
        reason = "same_support_handoff_reanchored"
        self._supervisor.request_route_stop(StopCause.CANCELLED)
        self._stage_reanchor_request(StopCause.CANCELLED, reason)
        self._request_probe_stop(StopCause.CANCELLED)
        self._transition(NavigationTransitionAction.BEGIN_STOPPING, reason)

    def _fail_same_support_goal(self, reason: str) -> None:
        if self._has_body_owner():
            self._reanchor_same_support_handoff()
        else:
            self._transition(NavigationTransitionAction.MARK_FAILED, reason)

    def _settle_satisfied_goal(
        self, frame: NavigationFrame, *, observed: ObservedGoal | None = None,
    ) -> bool:
        if self._goal_motion_is_valid(frame):
            return False
        observed = observed if observed is not None else self._observed_goal(frame)
        if observed is None or observed.status is not ObservedGoalStatus.SATISFIED:
            return False
        request = self._request
        same_support = (type(request) is SurfacePlanningRequest
                        and surface_search_need(request)
                            is SurfaceSearchNeed.SAME_SUPPORT_LOCAL_GOAL)
        if (self._supervisor.incumbent_route is not None
                or (same_support and self._has_body_owner())):
            self._supervisor.request_route_stop(StopCause.CANCELLED)
            if self._goal_requests.reach_policy is GoalReachPolicy.COMPLETE_ON_REACH:
                self._request_ending(
                    HandoffDestination.COMPLETE, StopCause.CANCELLED,
                    "goal_state_satisfied",
                )
                return True
        if self._goal_requests.reach_policy is GoalReachPolicy.KEEP_ACTIVE_ON_REACH:
            self._continue_execution("goal_state_settling")
        else:
            self._transition(NavigationTransitionAction.MARK_COMPLETE, 'goal_state_satisfied')
        return True

    def _activate_ground_direct_route(
        self, frame: NavigationFrame, state_anchor: StateAnchor | None,
        input_ledger: InputApplicationLedger | None,
    ) -> None:
        request = self._request
        if (type(request) is not SurfacePlanningRequest
                or self._direct_goal_request_id != request.request_id):
            return
        same_support = (surface_search_need(request)
                        is SurfaceSearchNeed.SAME_SUPPORT_LOCAL_GOAL)
        if same_support:
            if self._handoff.stop_request is not None:
                return
            goal = request.goal_state
            assert goal is not None
            observed = self._evaluate_observed_goal(frame, goal)
            if observed.status is ObservedGoalStatus.NEEDS_INFORMATION:
                self._snapshot_missing = observed.missing_cells
                if self._supervisor.incumbent_route is None:
                    self._transition(
                        NavigationTransitionAction.WAIT_FOR_INFORMATION,
                        "goal_support_requires_information",
                    )
                else:
                    self._continue_execution(
                        "incumbent_continues_during_ground_direct_information",
                    )
                return
            if observed.status is ObservedGoalStatus.RESOURCE_UNOBSERVABLE:
                self._fail_same_support_goal('goal_resource_unobservable')
                return
            if (self._has_body_owner()
                    and self._settle_satisfied_goal(frame, observed=observed)):
                return
            if (self._has_body_owner()
                    and not self._ordinary_walk_can_continue_during_direct(frame)):
                self._reanchor_same_support_handoff()
                return
            if self._direct_input_floor is None:
                self._direct_input_floor = max(
                    (record.control_sequence for record in input_ledger.snapshot()),
                    default=0,
                ) if input_ledger is not None else 0
            responsibility = assess_input_responsibility(
                input_ledger, state_anchor,
                previous_sequence_floor=self._direct_input_floor,
            ).disposition
            if responsibility is InputResponsibilityDisposition.AMBIGUOUS_WAITING:
                self._fail_same_support_goal('previous_input_application_ambiguous')
                return
            if (not self._has_body_owner()
                    and responsibility is InputResponsibilityDisposition.IN_FLIGHT):
                self._continue_execution('waiting_for_previous_input')
                return
            if (not self._has_body_owner()
                    and self._settle_satisfied_goal(frame, observed=observed)):
                return
            current_surface, _ = self._surface_for_body(frame)
            if current_surface is not None and current_surface != request.goal:
                if self._has_body_owner():
                    self._reanchor_same_support_handoff()
                    return
                self._direct_goal_request_id = None
                self._reissue_request_from_current(
                    frame, "local_goal_body_left_support",
                    computation_invalidation=ComputationInvalidationCause.NEW_STATE_ANCHOR,
                )
                return
            if (MovementMode.WALK not in goal.allowed_modes
                    or "standing" not in goal.allowed_poses):
                self._fail_same_support_goal('same_support_local_mode_unsupported')
                return
            if (frame.body.is_on_ground
                    and (frame.body.is_sneaking or frame.body.pose == "crouching")):
                self._direct_mode_wait_frames += 1
                if self._direct_mode_wait_frames > 8:
                    self._fail_same_support_goal('same_support_mode_exit_timeout')
                else:
                    self._continue_execution("same_support_mode_exit_pending")
                return
            self._direct_mode_wait_frames = 0
        if not same_support and self._admitter.rolling_ground:
            self._advance_ground_prefix(frame,state_anchor,input_ledger,required=True)
            return
        direct_options = {}
        if self._goal_motion_is_valid(frame):
            direct_options['allow_sprint'] = False
        if same_support:
            direct_options['observed_start_minimum_support'] = (
                FixedRouteConfig().minimum_support_fraction
                if frame.body.is_on_ground else None
            )
        admission = self._admitter.admit_ground_direct(
            request,
            frame,
            ground_profile=self.profiles.ground,
            ground_modes=self.profiles.ground_modes,
            query_cache=self._query_cache_for(frame),
            capability_identity=GroundCapabilityIdentity.from_profile(
                self.profiles.ground,
            ),
            **direct_options,
        )
        if same_support:
            if (admission.status is AdmissionStatus.NEEDS_INFORMATION
                    or (admission.status is AdmissionStatus.REJECTED
                        and admission.reason
                            is AdmissionReason.GOAL_STANDING_POINT_NEEDS_INFORMATION)):
                self._snapshot_missing = admission.missing_cells
                if self._supervisor.incumbent_route is None:
                    self._transition(
                        NavigationTransitionAction.WAIT_FOR_INFORMATION,
                        "same_support_local_requires_information",
                    )
                else:
                    self._continue_execution(
                        "incumbent_continues_during_ground_direct_information",
                    )
                return
            if (admission.status is AdmissionStatus.REJECTED
                    and admission.reason is AdmissionReason.CANDIDATE_HAS_NO_ACTIONS):
                if self._has_body_owner():
                    self._reanchor_same_support_handoff()
                else:
                    self._continue_execution("same_support_local_settling")
                self._snapshot_missing = ()
                return
            if admission.status in (AdmissionStatus.NOT_APPLICABLE, AdmissionStatus.REJECTED):
                if not frame.body.is_on_ground:
                    self._continue_execution("same_support_local_airborne")
                    return
                self._fail_same_support_goal(
                    "same_support_local_mode_unsupported"
                    if admission.reason is AdmissionReason.ROUTE_CAPABILITIES_CHANGED
                    else "same_support_local_path_unavailable",
                )
                return
        if admission.status is AdmissionStatus.NEEDS_INFORMATION:
            self._snapshot_missing = admission.missing_cells
            if self._supervisor.incumbent_route is None:
                self._transition(
                    NavigationTransitionAction.WAIT_FOR_INFORMATION,
                    "ground_direct_requires_information",
                )
            else:
                self._continue_execution(
                    "incumbent_continues_during_ground_direct_information",
                )
            return
        if admission.status is AdmissionStatus.NOT_APPLICABLE:
            permit = self._direct_planning_permit
            self._replace_request(
                request,
                frame,
                "ground_direct_not_applicable",
                preserve_active_route=(
                    self._supervisor.incumbent_route is not None
                ),
                planning_permit=permit,
            )
            return
        if admission.status is AdmissionStatus.REJECTED:
            self._direct_goal_request_id = None
            self._direct_planning_permit = None
            self._request_ending(
                HandoffDestination.FAIL,
                StopCause.CANCELLED,
                admission.reason.value,
            )
            return
        assert admission.route is not None
        self._activate_planning_route(
            admission.route,
            frame,
            state_anchor,
            input_ledger,
            planning_result=False,
            preserve_incumbent_on_offer_failure=True,
        )
        control = self._supervisor.route
        if control is not None and control.route is admission.route:
            self._direct_goal_request_id = None
            self._direct_planning_permit = None

    def _clear_active_execution(self) -> bool:
        if self._frame is None and self._supervisor.route is not None:
            return False
        if (self._frame is not None and not self._supervisor.retire_route(
                self._frame, self._control_ledger, self._control_anchor,
        )):
            return False
        self._end_session_recovery_wait()
        if self._state is not NavigationSessionState.FAILED:
            self._last_decision = None
        self._executor_reported_damage_points = 0.0
        self._route_reported_damage_points.clear()
        self._stopped_incumbent_route_id = None
        return True

    def _finalize_probe_handoff(
        self, frame: NavigationFrame, handoff: HandoffEvidence,
    ) -> None:
        outcome = self._supervisor.probe_outcome(frame)
        resolution = self._resolve_probe_handoff(frame, outcome, handoff)
        if resolution is None:
            raise ContractViolation("quiescent probe has no current destination")
        retired_probe = self._edge_probe
        self._supervisor.retire_quiescent_probe(frame)
        self._end_probe_waits(retired_probe)
        self._recovery_wait_status = None
        if resolution.action in {ProbeHandoffAction.WAIT_FOR_ROUTE_INPUT,
                                 ProbeHandoffAction.REPLAN}:
            self._information.complete_probe(outcome)
        self._apply_probe_handoff_resolution(frame, resolution)

    def _resolve_probe_handoff(
        self, frame: NavigationFrame, outcome: ProbeOutcome | None,
        handoff: HandoffEvidence | None,
    ) -> ProbeHandoffResolution | None:
        control = self._supervisor.route
        action_index = None if control is None else control.action_index
        upcoming_index = self._upcoming_action_precondition_index(frame)
        if upcoming_index is not None:
            action_index = upcoming_index
        return self._handoff.resolve_probe(
            frame, outcome=outcome, handoff=handoff,
            route=None if control is None else control.route,
            action_index=action_index,
            current_request_id=None if self._request is None else self._request.request_id,
            pending_route_id=(None if not self._supervisor.has_pending_route
                              else self._supervisor.route.route.route_id),
        )

    def _apply_probe_handoff_resolution(
        self, frame: NavigationFrame, resolution: ProbeHandoffResolution,
    ) -> None:
        """Route one owner's typed decision to the existing lifecycle actions."""
        match resolution.action:
            case ProbeHandoffAction.FINISH_ENDING:
                self._supervisor.discard_pending_route()
                self._finish_pending_probe_terminal(resolution.reason)
            case ProbeHandoffAction.STOP_SUSPENDED_ROUTE:
                self._supervisor.discard_pending_route()
                self._supervisor.incumbent_route.request_stop(resolution.cause)
                self._transition(NavigationTransitionAction.BEGIN_STOPPING, resolution.reason)
            case ProbeHandoffAction.ACQUISITION_FAILED:
                control = self._supervisor.route
                if control is not None:
                    self._request_ending(
                        HandoffDestination.FAIL,
                        StopCause.CANCELLED,
                        resolution.reason,
                        stopping_reason=resolution.reason,
                    )
                else:
                    self._transition(
                        NavigationTransitionAction.MARK_FAILED,
                        resolution.reason,
                    )
            case ProbeHandoffAction.RESOLVE_RECOVERY:
                self._resolve_pending_retry(frame)
            case ProbeHandoffAction.WAIT_FOR_ROUTE_RELEASE | ProbeHandoffAction.WAIT_FOR_ROUTE_INPUT:
                self._reason = resolution.reason
            case ProbeHandoffAction.REPLAN:
                request = self._request
                stop = self._handoff.stop_request
                if (type(request) is SurfacePlanningRequest
                        and surface_search_need(request)
                            is SurfaceSearchNeed.SAME_SUPPORT_LOCAL_GOAL
                        and stop is not None
                        and stop.destination is HandoffDestination.REPLAN):
                    self._resolve_pending_retry(frame)
                else:
                    self._reissue_request_from_current(frame, resolution.reason, computation_invalidation=ComputationInvalidationCause.NEW_STATE_ANCHOR)
            case ProbeHandoffAction.CONTINUE_ROUTE:
                if self._state is NavigationSessionState.STOPPING:
                    self._reason = "action_acquisition_waiting_for_selected_command"
                else:
                    self._transition(NavigationTransitionAction.BEGIN_EXECUTION, resolution.reason)

    def _request_probe_stop(
        self, cause: StopCause, *,
        terminal: NavigationSessionState | None = None,
        terminal_reason: str | None = None,
    ) -> bool:
        if terminal is not None:
            destination = {
                NavigationSessionState.COMPLETE: HandoffDestination.COMPLETE,
                NavigationSessionState.CANCELLED: HandoffDestination.CANCEL,
                NavigationSessionState.FAILED: HandoffDestination.FAIL,
                NavigationSessionState.CLOSED: HandoffDestination.CLOSE,
            }.get(terminal)
            if destination is None:
                raise ContractViolation("probe stop requires a terminal destination")
            self._handoff.request_recovery(
                request_id=f"{self.session_id}/end", destination=destination,
                reason=terminal_reason or cause.value, cause=cause, budget=self._retry_ledger,
            )
        self._clear_pending_action_boundary()
        if not self._supervisor.request_probe_stop(cause):
            return False
        if self._retry_ledger is not None and self._frame is not None:
            frame = self._frame
            movement_tick = (frame.body.movement_tick_id
                             if frame.body.movement_tick_id is not None
                             else frame.body.sequence_id)
            try:
                self._retry_ledger.begin_wait(
                    "recovery", self._probe_wait_owner_id(),
                    WaitPolicy(_INFORMATION_WAIT_LIMIT_FRAMES,
                               _INFORMATION_WAIT_LIMIT_NS),
                    movement_tick, self._clock(),
                )
            except RetryLedgerCapacityExceeded:
                self._recovery_wait_capacity_exhausted = True
        self._transition(NavigationTransitionAction.BEGIN_STOPPING, 'edge_probe_stopping')
        return True

    def _request_ending(
        self, destination: HandoffDestination, cause: StopCause, reason: str,
        *, stopping_reason: str | None = None,
    ) -> None:
        self._handoff.request_recovery(
            request_id=f"{self.session_id}/end", destination=destination,
            reason=reason, cause=cause, budget=self._retry_ledger,
        )
        request = self._handoff.stop_request
        self._supervisor.request_route_stop(request.cause)
        if self._frame is not None:
            self._navigation_checkpoints.clear(self._frame, reason)
        if self._planning_coordinator is not None:
            self._planning_coordinator.cancel_work("navigation_ending")
        if self._request_probe_stop(request.cause):
            return
        if self._executor is not None:
            self._transition(NavigationTransitionAction.BEGIN_STOPPING,
                             stopping_reason or request.reason)
        else:
            self._finish_pending_probe_terminal(request.reason)
            self._required_interaction = None
            self._interaction_approach_pending = False

    def _has_body_owner(self) -> bool:
        return (
            (self._edge_probe is not None and self._edge_probe.owned)
            or self._supervisor.incumbent_route is not None
            or self._supervisor.has_pending_route
        )

    def _task_stop_requested(self) -> bool:
        return self._handoff.ending

    def _finish_pending_probe_terminal(self, fallback_reason: str) -> None:
        """Publish a deferred terminal only after every body owner has left."""
        if self._has_body_owner():
            return
        resolution = self._handoff.finish_ending(
            budget=self._retry_ledger,
            handoff=self._supervisor.last_handoff,
            frame=self._frame,
        )
        terminal_action = {
            HandoffDestination.COMPLETE:
                NavigationTransitionAction.MARK_COMPLETE,
            HandoffDestination.CANCEL:
                NavigationTransitionAction.MARK_CANCELLED,
            HandoffDestination.FAIL:
                NavigationTransitionAction.MARK_FAILED,
            HandoffDestination.CLOSE:
                NavigationTransitionAction.MARK_CLOSED,
        }.get(resolution.destination)
        if terminal_action is None:
            raise ContractViolation("pending probe terminal state must be terminal")
        self._transition(terminal_action, resolution.reason)
        if resolution.destination is HandoffDestination.CLOSE:
            self._finalize_close()

    def _stage_goal_revision_for_body_release(
        self,
        pending: PendingGoalRevision,
        missing: tuple[BlockPos, ...],
        reason: str,
    ) -> None:
        """Commit a validated revision while the incumbent exits safely."""
        self._handoff.stage_goal(pending, StopCause.GOAL_REVISED, reason)
        self._snapshot_missing = missing
        self._supervisor.discard_pending_route()
        route_control = self._supervisor.incumbent_route
        if route_control is not None:
            route_control.request_stop(StopCause.GOAL_REVISED)
        probe_stopping = self._request_probe_stop(StopCause.GOAL_REVISED)
        if not probe_stopping:
            self._transition(NavigationTransitionAction.BEGIN_STOPPING, reason)
        else:
            self._reason = reason

    def _resume_pending_goal(self, frame: NavigationFrame) -> None:
        """Resolve the newest committed revision after body ownership is clear."""
        pending = self._pending_goal
        if pending is None:
            return
        if self._request is None:
            self._handoff.clear_goal()
            self._snapshot_missing = ()
            self._transition(
                NavigationTransitionAction.RESET_READY,
                "pending_goal_restarting",
            )
            self.start_goal(
                pending.goal_id,
                pending.goal_revision,
                pending.goal_state,
                frame,
                damage_budget=pending.damage_budget,
                task_id=self._retry_ledger.task_id,
                reach_policy=self._goal_requests.reach_policy,
                planning_policy=self._goal_requests.planning_policy,
                urgency=pending.urgency,
                motion=self._goal_requests.goal_motion,
            )
            return
        goal_node, goal_missing = self._cached_surface_for_goal(
            frame, pending.goal_state,
            diagnostics=self._goal_surface_diagnostics,
        )
        start_node, start_missing = self._surface_for_body(frame)
        missing = tuple(sorted(set(goal_missing) | set(start_missing)))
        planning_permit: PlanningAttemptPermit | None = None
        if self._handoff.stop_request is not None:
            handoff = self._supervisor.last_handoff
            resolution = self._handoff.resolve_goal(
                frame, handoff,
                goal_ready=goal_node is not None,
                start_ready=start_node is not None,
                missing_cells=missing,
                budget=self._retry_ledger,
                unavailable_reason=(
                    "goal_surface_unavailable" if goal_node is None
                    else "current_surface_unavailable"
                ),
            )
            if resolution is None:
                return
            if self._state is NavigationSessionState.STOPPING:
                self._transition(
                    NavigationTransitionAction.REPLAN_AFTER_HANDOFF,
                    "goal_revision_body_released",
                    handoff=resolution.handoff,
                )
            assert resolution.pending_goal is not None
            pending = resolution.pending_goal
            if resolution.destination is HandoffDestination.WAIT_FOR_INFORMATION:
                self._snapshot_missing = resolution.missing_cells
                self._transition(
                    NavigationTransitionAction.WAIT_FOR_INFORMATION,
                    resolution.reason,
                )
                return
            if resolution.destination is HandoffDestination.FAIL:
                self._snapshot_missing = ()
                self._transition(
                    NavigationTransitionAction.MARK_FAILED,
                    resolution.reason,
                )
                return
            if resolution.destination is not HandoffDestination.REPLAN:
                raise ContractViolation(
                    "goal handoff produced an unsupported destination"
                )
            planning_permit = PlanningAttemptPermit(
                f"{resolution.request_id}/permit",
                self._retry_ledger.task_id,
                pending.goal_revision,
                resolution.request_id,
                resolution.planning_permit_kind,
                resolution.recovery_identity,
            )
            if (self._planning_coordinator is not None
                    and self._planning_coordinator._permit_was_consumed(planning_permit.permit_id)):
                # The STOP kept the paid recovery responsible for the body.
                # Once released, this newer revision authorizes fresh work.
                revision_event = f"{pending.goal_id}/revision-{pending.goal_revision}/body-release"
                planning_permit = PlanningAttemptPermit(
                    f"{revision_event}/permit", self._retry_ledger.task_id,
                    pending.goal_revision, revision_event,
                    PlanningAttemptPermitKind.TASK_UPDATE,
                )
        if goal_node is None or start_node is None:
            self._snapshot_missing = missing
            if missing:
                self._transition(
                    NavigationTransitionAction.WAIT_FOR_INFORMATION,
                    ("goal_surface_requires_information"
                     if goal_node is None else
                     "current_surface_requires_information"),
                )
                return
            self._handoff.clear_goal()
            self._transition(
                NavigationTransitionAction.MARK_FAILED,
                ("goal_surface_unavailable" if goal_node is None else
                 "current_surface_unavailable"),
            )
            return
        self._handoff.clear_goal()
        request = replace(
            self._request,
            start=start_node,
            goal=goal_node,
            goal_id=pending.goal_id,
            goal_revision=pending.goal_revision,
            goal_state=pending.goal_state,
            damage_budget=pending.damage_budget,
        )
        self._snapshot_missing = ()
        self._accept_goal_request(
            request, frame, "pending_goal_committed",
            planning_permit=planning_permit,
        )

    def _check_recovery_wait(self, frame: NavigationFrame) -> None:
        if self._retry_ledger is None or self._recovery_wait_capacity_exhausted:
            return
        movement_tick = (frame.body.movement_tick_id
                         if frame.body.movement_tick_id is not None
                         else frame.body.sequence_id)
        try:
            self._retry_ledger.begin_wait(
                "recovery", self._probe_wait_owner_id(),
                WaitPolicy(_INFORMATION_WAIT_LIMIT_FRAMES,
                           _INFORMATION_WAIT_LIMIT_NS),
                movement_tick, self._clock(),
            )
        except RetryLedgerCapacityExceeded:
            self._recovery_wait_capacity_exhausted = True
            return
        self._recovery_wait_status = self._retry_ledger.check_wait(
            "recovery", movement_tick, self._clock(),
        )

    def _probe_movement(self, frame: NavigationFrame) -> MovementV1:
        probe = self._edge_probe
        assert probe is not None
        ledger = self._retry_ledger
        if ledger is None:
            return probe.movement(frame)
        try:
            expired = self._information.probe_wait_expired(
                probe, frame, ledger,
                WaitPolicy(DIRECT_DROP_EDGE_PROBE_MAX_FRAMES,
                           _INFORMATION_WAIT_LIMIT_NS), self._clock(),
            )
        except RetryLedgerCapacityExceeded:
            expired = True
            self._request_probe_stop(
                StopCause.ACQUISITION_TIMED_OUT,
                terminal=NavigationSessionState.FAILED,
                terminal_reason="acquisition_wait_capacity_exhausted",
            )
        return probe.movement(frame, acquisition_expired=expired)

    def _retire_route(self) -> None:
        if self._executor is not None:
            self._supervisor.request_route_stop(StopCause.CANCELLED)
        self._clear_active_execution()

    def _wait_for_active_terminal(
        self, missing: tuple[BlockPos, ...], reason: str,
    ) -> bool:
        if self._executor is None:
            return False
        self._supervisor.request_route_stop(StopCause.CANCELLED)
        self._stage_reanchor_request(StopCause.CANCELLED, "route_handoff_reanchored")
        self._snapshot_missing = missing
        self._continue_execution(reason)
        return True

    def _stage_reanchor_request(self, cause: StopCause, reason: str) -> None:
        request = self._request
        assert request is not None
        self._handoff.stage_reanchor(
            request_id=f"{request.request_id}/body-release", cause=cause, reason=reason,
        )

    def _reissue_request_from_current(
        self,
        frame: NavigationFrame,
        reason: str,
        *,
        computation_invalidation: ComputationInvalidationCause | None,
        source_event_id: str | None = None,
        retry_trigger: PlanningRetryTrigger | None = None,
        retry_cause: RetryCause = RetryCause.PLANNING,
        planning_permit: PlanningAttemptPermit | None = None,
        context_cause: StopCause | None = None,
    ) -> None:
        request = self._request
        if request is None:
            if self._goal_requests.route_destination is not None:
                self._advice_attempt = None
                self._resume_planning_transition(frame, reason)
            return
        planning = self._ensure_planning_coordinator()
        assert self._retry_ledger is not None
        if ((retry_trigger is PlanningRetryTrigger.RECOVERY_REANCHOR)
                != (planning_permit is not None)):
            raise ContractViolation(
                "recovery planning retry requires its typed handoff permit"
            )
        if computation_invalidation is not None:
            self._goal_requests.invalidate_computation(computation_invalidation)
        source = source_event_id or (
            f"{reason}/{request.request_id}/{frame.body.sequence_id}"
        )
        if retry_trigger is not None:
            update = planning.retry_from_current(
                frame,
                trigger=retry_trigger,
                cause=retry_cause,
                failure_id=source,
                remaining_damage_budget=self._remaining_damage_budget(),
                permit=planning_permit,
            )
        else:
            update = planning.restart_from_current(
                frame,
                permit=PlanningAttemptPermit(
                    f"{source}/permit",
                    self._retry_ledger.task_id,
                    request.goal_revision,
                    source,
                    PlanningAttemptPermitKind.PROGRESS,
                ),
                remaining_damage_budget=self._remaining_damage_budget(),
            )
        self._request = update.request
        if isinstance(update, PlanningStartRefusal):
            refusal_reason = update.reason
            if context_cause is StopCause.GOAL_POSITION_NOT_REACHED:
                refusal_reason = f"normal_landing_goal_continuation_{refusal_reason}"
            elif refusal_reason != "planning_retry_exhausted":
                if self._wait_for_active_terminal(
                    update.missing_cells, "restart_waiting_for_safe_terminal",
                ):
                    return
                if update.missing_cells:
                    self._snapshot_missing = update.missing_cells
                    self._transition(NavigationTransitionAction.WAIT_FOR_INFORMATION, refusal_reason)
                    return
            self._request_ending(HandoffDestination.FAIL, StopCause.MOTION_UNSOLVABLE, refusal_reason)
            return
        request = update.request
        if (context_cause is StopCause.GOAL_POSITION_NOT_REACHED
                and update.kind is PlanningUpdateKind.FAILED):
            assert update.failure is not None
            self._request_ending(
                HandoffDestination.FAIL, StopCause.MOTION_UNSOLVABLE,
                f"normal_landing_goal_continuation_{update.failure.reason}",
            )
            return
        if (type(request) is SurfacePlanningRequest
                and surface_search_need(request)
                    is SurfaceSearchNeed.SAME_SUPPORT_LOCAL_GOAL):
            self._accept_goal_request(
                request,
                frame,
                reason,
                preserve_active_route=self._executor is not None,
            )
            return
        if update.kind is PlanningUpdateKind.FAILED:
            assert update.failure is not None
            if self._wait_for_active_terminal(
                (), "restart_waiting_for_safe_terminal",
            ):
                return
            self._fail_planning_or_preserve_incumbent(update.failure)
        else:
            self._resume_planning_transition(frame, reason)

    def _resume_planning_transition(self, frame: NavigationFrame, reason: str) -> None:
        """Resume planning without bypassing the STOPPING handoff evidence."""
        if self._state is NavigationSessionState.STOPPING:
            handoff = self._supervisor.last_handoff
            if (handoff is not None
                    and handoff.disposition is HandoffDisposition.QUIESCENT
                    and handoff.world_session == frame.session
                    and handoff.observation_sequence_id
                        == frame.body.sequence_id):
                self._transition(
                    NavigationTransitionAction.REPLAN_AFTER_HANDOFF,
                    reason,
                    handoff=handoff,
                )
            else:
                self._transition(
                    NavigationTransitionAction.BEGIN_STOPPING,
                    "planning_restart_waits_for_handoff_evidence",
                )
        else:
            self._transition(
                NavigationTransitionAction.BEGIN_PLANNING,
                reason,
            )

    def _advance_planning(
        self, frame: NavigationFrame, state_anchor: StateAnchor | None,
        input_ledger: InputApplicationLedger | None,
    ) -> PlanningUpdate | None:
        # Body handoff remains the session's responsibility. Planning may run
        # behind an incumbent, but cannot reopen the lifecycle while that owner
        # is proving a safe release.
        if self._state is NavigationSessionState.STOPPING:
            return
        request = self._request
        if request is None or self._state is NavigationSessionState.NEEDS_INFORMATION:
            return
        if self._pending_goal is not None:
            return
        if self._direct_goal_request_id == request.request_id:
            return
        if (self._active_route is not None
                and self._active_route.source_request_id == request.request_id):
            return
        if (self._action_owns_landing(frame)
                and self._handoff.stop_request is None
                and request.goal_state is not None
                and self._executor is not None):
            if self._planning_coordinator is not None:
                self._planning_coordinator.cancel_work("goal_revision_waits_for_landing")
            self._pending_goal = PendingGoalRevision(
                request.goal_id, request.goal_revision, request.goal_state,
                self._remaining_damage_budget(), self._goal_requests.urgency,
            )
            self._snapshot_missing = ()
            self._revision_after_landing = self._executor.action_index
            self._continue_execution("goal_revision_waits_for_landing")
            return
        planning = self._ensure_planning_coordinator()
        if planning.attempt_id is None:
            # A staged reanchor owns the restart once the incumbent releases.
            if self._handoff.stop_request is not None:
                return
            if request.work_identity is not None:
                # A persistent goal can still be displaced after planning retires.
                self._reissue_request_from_current(
                    frame, "inactive_goal_request_reanchored",
                    computation_invalidation=ComputationInvalidationCause.NEW_STATE_ANCHOR,
                )
                return
        update = planning.advance(
            frame,
            current_scope=self.current_computation_scope,
            state_anchor=state_anchor,
            edge_probe=self._edge_probe,
            remaining_damage_budget=self._remaining_damage_budget(),
            connection_fallback_allowed=(self._handoff.stop_request is None
                and (self._retry_ledger is None or self._retry_ledger.active_recovery_id is None)
                and (self._coordinator is None or not self._coordinator.recovering_grounded_entry)),
        )
        if update.costs_only or update.kind is PlanningUpdateKind.COSTS_READY:
            return update
        self._request = update.request
        request = update.request
        if update.kind is PlanningUpdateKind.SAME_SUPPORT_GOAL:
            self._accept_goal_request(
                request, frame, update.reason,
                preserve_active_route=self._executor is not None,
            )
            self._activate_ground_direct_route(frame, state_anchor, input_ledger)
            return update
        if update.kind is PlanningUpdateKind.RUNNING:
            self._transition(
                NavigationTransitionAction.BEGIN_PLANNING,
                update.reason,
            )
            return update
        if update.kind is PlanningUpdateKind.NEEDS_INFORMATION:
            assert update.information_need is not None
            self._snapshot_missing = update.missing_cells
            self._transition(
                NavigationTransitionAction.WAIT_FOR_INFORMATION,
                update.reason,
            )
            if update.landing_probe_cell is not None:
                if (self._route_risk_policy is not None
                        and not (self._edge_probe is not None and self._edge_probe.owned)):
                    self._route_risk_blocked_behavior = RouteRiskUnsupported.PROBE
                    return update
                landing_cell = update.landing_probe_cell
                if (self._edge_probe is None
                        or not self._edge_probe.belongs_to(
                            request.goal_id, request.goal_revision,
                        )
                        or self._edge_probe.landing_cell != landing_cell):
                    if self._request_probe_stop(StopCause.ROUTE_REPLACED):
                        return update
                    self._edge_probe = LandingEdgeProbe(
                        request.goal_id,
                        request.goal_revision,
                        landing_cell,
                        frame.body.sequence_id,
                    )
                    if self._retry_ledger is not None:
                        self._end_information_wait()
            return update
        if update.kind is PlanningUpdateKind.REQUIRES_INTERACTION:
            assert update.interaction is not None
            self._required_interaction = update.interaction
            self._interaction_approach_pending = False
            self._transition(
                NavigationTransitionAction.REQUIRE_INTERACTION,
                update.reason,
            )
            return update
        if update.kind is PlanningUpdateKind.FAILED:
            assert update.failure is not None
            self._fail_planning_or_preserve_incumbent(update.failure)
            return update
        assert update.kind is PlanningUpdateKind.ROUTE_READY
        assert update.route is not None
        self._required_interaction = update.interaction
        self._interaction_approach_pending = update.interaction is not None
        self._activate_planning_route(
            update.route, frame, state_anchor, input_ledger,
        )
        return update

    def _activate_planning_route(
        self,
        route: ActiveRoute,
        frame: NavigationFrame,
        state_anchor: StateAnchor | None,
        input_ledger: InputApplicationLedger | None,
        *,
        planning_result: bool = True,
        preserve_incumbent_on_offer_failure: bool = False,
        retire_planning_on_offer: bool = False,
    ) -> QueryStatus | None:
        current = self._request
        destination = self._goal_requests.route_destination
        if (current is None and (destination is None
                or route.source_request_id != destination.request_id)):
            return
        if (current is not None
                and surface_search_need(current) is SurfaceSearchNeed.SAME_SUPPORT_LOCAL_GOAL
                and self._settle_satisfied_goal(frame)):
            return
        if not self._route_risk_admits(route, frame):
            return QueryStatus.BLOCKED
        current_damage_budget = self._remaining_damage_budget()
        if (self._route_expected_damage_points(route)
                > current_damage_budget.maximum_expected_damage_points
                + 1.0e-9):
            self._reissue_request_from_current(
                frame,
                "damage_budget_changed_before_admission",
                retry_trigger=PlanningRetryTrigger.LOCAL_RESULT_INVALID,
                retry_cause=RetryCause.DEPENDENCY,
                computation_invalidation=ComputationInvalidationCause.BASIS_INVALIDATED,
            )
            return QueryStatus.BLOCKED
        if (self._active_route is not None
                and self._active_route.source_request_id != (current or destination).request_id):
            assert self._executor is not None
            if self._executor.requires_safe_handoff(frame):
                if (planning_result and self._on_stale_background_end is not None
                        and self._try_replace_stale_background_request(require_new_goal=False)):
                    return
                self._supervisor.request_route_stop(StopCause.CANCELLED)
                self._stage_reanchor_request(StopCause.CANCELLED, "route_handoff_reanchored")
                self._continue_execution(
                    "route_handoff_waiting_for_safe_terminal",
                )
                return
        if self._edge_probe is not None and not self._edge_probe.ready:
            self._edge_probe.begin_handoff("route_admitted")
        executor = ActionRouteExecutor(self.profiles.ground, self.profiles.action_profiles,
            self.profiles.ground_modes, goal_motion=self._motion_for_route(route),
            goal_motion_sprint_state=self._goal_requests.goal_motion_sprint_state)
        motion_coordinator = None
        if any(action_spec(action).needs_solving
               for action in route.action_route.actions):
            if (self._motion_worker is None
                    and any(action_spec(action).needs_background_solving
                            for action in route.action_route.actions)):
                self._motion_worker = MotionSolverWorker(max_pending=4)
                self._owns_motion_worker = True
            motion_coordinator = MotionRouteCoordinator(
                route, executor, self._motion_worker,
                route_admitter=self._admitter,
                computation_scope=self.current_computation_scope,
                damage_budget=current_damage_budget,
                retry_ledger=self._retry_ledger,
                result_inbox=self._motion_result_inbox,
                owner_instance_id=self._execution_instances.allocate(),
                clock_ns=self._clock,
                require_landing_sight=self._require_landing_sight,
            )
            motion_coordinator.start(frame)
        else:
            executor.start(
                route.action_route, frame,
                damage_budget=current_damage_budget,
            )
        if not self._supervisor.offer_route(
            RouteControl(route, executor, motion_coordinator), frame,
            input_ledger, state_anchor,
        ):
            if preserve_incumbent_on_offer_failure:
                self._continue_execution(
                    "ground_direct_waits_for_transferable_incumbent",
                )
                return
            if (planning_result and self._on_stale_background_end is not None
                    and self._try_replace_stale_background_request(require_new_goal=False)):
                return
            incumbent = self._supervisor.incumbent_route
            if incumbent is not None:
                incumbent.request_stop(StopCause.ROUTE_REPLACED)
                self._stage_reanchor_request(StopCause.ROUTE_REPLACED, "route_handoff_reanchored")
                self._transition(
                    NavigationTransitionAction.BEGIN_STOPPING,
                    "route_handoff_waiting_for_safe_terminal",
                )
            else:
                self._reissue_request_from_current(
                    frame, "route_handoff_reanchored",
                    computation_invalidation=ComputationInvalidationCause.NEW_STATE_ANCHOR,
                )
            return
        if retire_planning_on_offer:
            self._request = replace(current,work_identity=None)
            self._prepare_background_route_costs(self._request,frame,'local_prefix_admitted')
        if self._planning_coordinator is not None:
            if planning_result:
                self._planning_coordinator.confirm_route_admitted(route)
            elif destination is None or route.source_request_id != destination.request_id:
                self._planning_coordinator.confirm_nonplanner_route_admitted(
                    route,
                    current_scope=self.current_computation_scope,
                )
        self._executor_reported_damage_points = 0.0
        if planning_result and self._planning_coordinator is not None:
            self._planning_coordinator.clear_changes()
        self._snapshot_missing = ()
        if self._handoff.stop_request is None:
            self._handoff.complete_replanning()
        self._continue_execution("route_admitted")
        return QueryStatus.FEASIBLE

    def _apply_decision_state(self, decision: ActionRouteDecision) -> None:
        if (decision.state is ActionRouteState.COMPLETE
                and self._goal_requests.reach_policy is GoalReachPolicy.KEEP_ACTIVE_ON_REACH):
            self._continue_execution(decision.reason_code)
            self._snapshot_missing = decision.missing_cells
            return
        mapping = {
            ActionRouteState.COMPLETE:
                NavigationTransitionAction.MARK_COMPLETE,
            ActionRouteState.CANCELLED:
                NavigationTransitionAction.MARK_CANCELLED,
            ActionRouteState.NEEDS_INFORMATION:
                NavigationTransitionAction.WAIT_FOR_INFORMATION,
            ActionRouteState.FAILED: NavigationTransitionAction.MARK_FAILED,
            ActionRouteState.BLOCKED: NavigationTransitionAction.MARK_FAILED,
            ActionRouteState.UNSUPPORTED: NavigationTransitionAction.MARK_FAILED,
            ActionRouteState.INPUT_LOST: NavigationTransitionAction.MARK_FAILED,
            ActionRouteState.NEEDS_REPLAN:
                NavigationTransitionAction.BEGIN_PLANNING,
        }
        action = mapping.get(decision.state)
        if action is None:
            self._continue_execution(decision.reason_code)
        else:
            self._transition(action, decision.reason_code)
        self._snapshot_missing = (decision.missing_cells or
            (self._ground_navigation.progress.local_missing
             if self._goal_requests.route_destination is not None else ()))

    def _recovery_tick(self, frame, anchor):
        if (anchor is None or anchor.observation_sequence_id != frame.body.sequence_id
                or frame.body.health_points is None):
            return MovementV1(), None
        executor = self._executor
        route = None if executor is None else executor.route
        movement, yaw, _ = recovery_tick_input(
            anchor.physics_state, frame.world,
            remaining_damage_points=self._remaining_damage_budget().maximum_expected_damage_points,
            current_health_points=frame.body.health_points,
            preferred_supports=recovery_route_supports(
                route, 0 if executor is None else executor.action_index, frame.world),
        )
        look = (None if yaw is None else LookV1(math.degrees(math.atan2(
            math.sin(yaw-frame.body.yaw_radians), math.cos(yaw-frame.body.yaw_radians))), 0.))
        return movement, look

    def _ownerless_recovery_input(self):
        frame, anchor = self._frame, self._control_anchor
        if (not self._has_body_owner()
                and frame is not None and anchor is not None
                and anchor.observation_sequence_id == frame.body.sequence_id
                and (not frame.body.is_on_ground
                     or not released_ground_tail(frame, anchor.physics_state,
                            query_cache=WorldQueryCache.for_proposal(frame.world, frame.body.sequence_id)).completed)):
            return self._recovery_tick(frame, anchor)
        return MovementV1(), None

    def _proposal(
        self,
        movement: MovementV1,
        look: LookV1 | None,
        lease_ticks: int,
        deadline_ns: int,
        *,
        route_decision: ActionRouteDecision | None = None,
        conditioned_look_intent_id: str | None = None,
        information_look: LookV1 | None = None,
        safety_guard: bool = False,
        route_control: RouteControl | None = None,
        risk_action_id: str | None = None,
        retain_body_input: bool = False,
        movement_required: bool = True,
    ) -> NavigationSessionProposal:
        if self._frame is not None:
            _, newly_exhausted = self._finalize_task_activity(self._frame)
            if newly_exhausted and not (safety_guard or retain_body_input):
                movement = MovementV1()
                look = None
                information_look = None
                route_decision = None
                movement_required = False
        if movement == MovementV1():
            movement, recovery_look = self._ownerless_recovery_input()
            if movement != MovementV1() or recovery_look is not None:
                look = recovery_look
                lease_ticks = 1
                movement_required = True
                safety_guard = True
                route_decision = None
        control = None
        if self._source is not None:
            if self._frame is None:
                raise ContractViolation("navigation intent has no current frame")
            observation_request = self.observation_request()
            decision_events = (self._session_decision_event(route_decision),)
            if route_decision is not None:
                decision_events += (self._route_decision_event(
                    route_decision, conditioned_look_intent_id,
                ),)
            if (not movement_required or (route_decision is not None and not route_decision.submit_input
                    and not retain_body_input
                    and self._edge_probe is None)):
                return NavigationSessionProposal(
                    ControlFrameProposalV1(
                        observation_request=observation_request,
                        task_events=decision_events,
                    ),
                    self.report,
                    route_decision,
                )
            now = self._clock()
            timing_ledger = self._control_ledger
            expires = min(deadline_ns, now + 250_000_000)
            movement_tick = self._frame.body.movement_tick_id
            response_hold = (0 if movement_tick is None
                or timing_ledger is None else
                timing_ledger.active_default_response_hold_ns(
                    next_tick=movement_tick + 1,
                ))
            preloaded_end = None if route_decision is None else route_decision.preloaded_end_tick
            if preloaded_end is not None:
                remaining = preloaded_end - movement_tick
                expires = now + remaining * 50_000_000 + 2_000_000_000
                look = None if route_decision.safe_default is None else look
                information_look = None
            if response_hold and preloaded_end is None:
                if deadline_ns - now <= response_hold:
                    raise ContractViolation(
                        "navigation owner deadline cannot cover default response hold"
                    )
                expires = deadline_ns
            if expires <= now:
                raise ContractViolation("navigation intent window expired")
            # Keep the established internal execution-window contract for v1
            # ledgers. Runtime removes the optional field only at the v1 wire
            # boundary; dropping it here would also remove proven late-start
            # slack from arbitration and local application accounting.
            input_window = (
                None if route_decision is None
                else decision_input_window(route_decision)
            )
            material_proof = None if route_decision is None else route_decision.material_proof
            if (input_window is not None and self._frame.body.movement_tick_id is not None
                    and input_window.latest_tick <= self._frame.body.movement_tick_id):
                raise ContractViolation("navigation movement window expired")
            self._intent_sequence += 1
            identity = ordered_intent_id(self._source, self._intent_sequence)
            current_action = None
            route_executor = (route_control.executor if route_control is not None
                              else self._executor)
            executor_route = (
                getattr(route_executor, "route", None)
                if route_executor is not None else None
            )
            if (route_decision is not None and executor_route is not None
                    and 0 <= route_decision.action_index
                        < len(executor_route.actions)):
                current_action = executor_route.actions[
                    route_decision.action_index
                ]
            recovering = (route_decision is not None and route_decision.body_phase in {
                BodyControlPhase.ENTRY_RECOVERY, BodyControlPhase.STOPPING,
            })
            ordinary_walk = (
                current_action is not None
                and action_spec(current_action).accepts_route_look_binding(current_action)
                and not recovering
            )
            lease_extendable = (
                extends_ordinary_input_lease(current_action)
                and not recovering
                and not safety_guard
            )
            look_conditioned = (
                movement != MovementV1()
                and ordinary_walk
                and look is None
                and conditioned_look_intent_id is not None
            )
            observed_yaw_bound = (
                movement != MovementV1()
                and ordinary_walk
                and look is None
                and not look_conditioned
            )
            valid_for_ticks = max(1, min(20, lease_ticks))
            if safety_guard or recovering:
                valid_for_ticks = 1
            elif (observed_yaw_bound or look_conditioned
                    or (look is not None and movement != MovementV1())):
                valid_for_ticks = min(2, valid_for_ticks) if lease_extendable else 1
            if material_proof is not None:
                valid_for_ticks = min(valid_for_ticks, material_proof.control_ticks)
            ordinary_yaw_tolerance = 5.0 if material_proof is None else 0.0
            intent = ActionIntentV1(
                identity,
                self._source.source_id,
                self._source.episode_id,
                self._frame.body.sequence_id,
                (ActionPriorityV0.SAFETY if safety_guard
                 else ActionPriorityV0.TASK),
                now,
                expires,
                movement=(None if safety_guard and movement == MovementV1() and look is not None
                          else movement),
                look=look,
                valid_for_ticks=valid_for_ticks,
                movement_requires_look=(look is not None and movement != MovementV1()),
                movement_look_tolerance_degrees=(
                    ordinary_yaw_tolerance
                    if (
                        look is not None
                        and movement != MovementV1()
                        and ordinary_walk
                    )
                    else 0.0
                ),
                movement_observed_yaw_limit_degrees=(
                    0.0 if ((safety_guard or recovering) and look is None and
                            (movement.forward or movement.strafe)) else
                    (ordinary_yaw_tolerance if observed_yaw_bound else None)
                ),
                movement_conditioned_look_intent_id=(
                    conditioned_look_intent_id if look_conditioned else None
                ),
                movement_tick_window=input_window,
                safe_default=(None if route_decision is None else route_decision.safe_default),
            )
            intents = [
                OrderedIntentV1(self._source, self._intent_sequence, intent),
            ]
            if information_look is not None:
                self._intent_sequence += 1
                information_identity = ordered_intent_id(
                    self._source, self._intent_sequence,
                )
                intents.append(OrderedIntentV1(
                    self._source,
                    self._intent_sequence,
                    ActionIntentV1(
                        information_identity,
                        self._source.source_id,
                        self._source.episode_id,
                        self._frame.body.sequence_id,
                        ActionPriorityV0.BEHAVIOR,
                        now,
                        expires,
                        look=information_look,
                        valid_for_ticks=1,
                    ),
                ))
            program_owner = (route_control if route_control is not None
                             else self._supervisor.route)
            preserve_sync_window = (
                route_decision is not None and route_decision.submit_input
                and movement == route_decision.movement
                and program_owner is not None and program_owner.coordinator is not None
                and program_owner.coordinator.preserves_sync_program_window(route_decision)
            )
            control = ControlFrameProposalV1(
                tuple(intents),
                observation_request,
                decision_events,
                legacy_navigation_window_intent_ids=(
                    (identity,) if (preloaded_end is None and not preserve_sync_window
                                    and material_proof is None) else ()
                ),
                preloaded_motion_intent_ids=((identity,) if preloaded_end is not None else ()),
            )
        # A route owner may be attached only when this proposal is the route's
        # actual submitted command.  Probe and recovery guards can reuse the
        # same report decision while replacing its body movement; registering
        # that guard as a route command would corrupt the verified command
        # ledger and can turn a safe goal revision into a contract failure.
        route_command_selected = (
            route_decision is not None
            and route_decision.submit_input
            and movement == route_decision.movement
        )
        route_owner = (
            (route_control if route_control is not None else self._supervisor.route)
            if route_command_selected else None
        )
        return NavigationSessionProposal(
            control_frame=control,
            report=self.report,
            route_decision=route_decision,
            route_owner_id=(
                None if route_owner is None else route_owner.route.route_id
            ),
            risk_action_id=risk_action_id,
            route_control=route_owner,
            body_activity=(
                route_owner.activity(self._frame, route_decision)
                if route_owner is not None else next(iter(
                    self._supervisor.activities(
                        self._frame, route_decision,
                    )), None)
            ),
        )

    def _information_look(self, frame: NavigationFrame) -> LookV1 | None:
        """Route owner facts; neither classify queries nor choose a camera angle."""
        if (self._state is not NavigationSessionState.NEEDS_INFORMATION
                or not self._snapshot_missing):
            return None
        if (self._route_risk_policy is not None
                and not (self._edge_probe is not None and self._edge_probe.owned)):
            self._route_risk_blocked_behavior = RouteRiskUnsupported.PROBE
            return None
        selection = self.planning_information_update
        pending_surface_wait = (
            selection is None and self._pending_goal is not None
        )
        if pending_surface_wait:
            assert self._retry_ledger is not None
            self._retry_ledger.set_blockers(tuple(
                f"cell/{x}/{y}/{z}"
                for x, y, z in self._snapshot_missing[:128]
            ))
        facts = self._information.advance(
            frame, landing_acquisition_pending=self._landing_acquisition_pending(),
            edge_probe=self._edge_probe, ledger=self._retry_ledger,
            wait_owner_id=self._information_wait_owner_id(),
            wait_policy=WaitPolicy(_INFORMATION_WAIT_LIMIT_FRAMES, _INFORMATION_WAIT_LIMIT_NS),
            now_ns=self._clock(),
            planning_wait=selection is not None or pending_surface_wait,
        )
        if facts.wait_verdict is None or facts.wait_verdict is WaitVerdict.WAITING:
            return facts.look
        if selection is not None:
            update = self._planning_coordinator.reconcile_information(
                selection, frame, edge_probe=self._edge_probe,
                outcomes=tuple((blocker.blocker_key, InformationOutcome.TIMED_OUT)
                               for blocker in selection.information_need.blockers),
                current_scope=self.current_computation_scope,
            )
            self._end_information_wait()
            if update.kind is PlanningUpdateKind.NEEDS_INFORMATION:
                self._information.select_missing(update.missing_cells)
                self._reason = update.reason
                return None
            if update.kind is PlanningUpdateKind.FAILED:
                # Planner frontier truncation and sensor classification keep
                # their existing diagnostic precedence; capacity applies only
                # to a wait without a planner-owned selection.
                failure_facts = replace(facts, capacity_exhausted=False)
                self._fail_planning_or_preserve_incumbent(replace(
                    update.failure, reason=failure_facts.timeout_reason(
                        frontier_truncated=selection.information_need.truncated)))
                return None
        failure = facts.timeout_reason()
        if not self._request_probe_stop(
                StopCause.INFORMATION_TIMED_OUT,
                terminal=NavigationSessionState.FAILED, terminal_reason=failure):
            self._transition(NavigationTransitionAction.MARK_FAILED, failure)
        return facts.look

    def _session_decision_event(
        self,
        decision: ActionRouteDecision | None,
    ) -> ControlFrameEventV1:
        if self._frame is None:
            raise ContractViolation("navigation session event has no current frame")
        movement = MovementV1() if decision is None else decision.movement
        return ControlFrameEventV1(
            "navigation_session_decision",
            {
                "schema_version": "mc2p.navigation-session-decision.v1",
                "episode_id": self._source.episode_id,
                "session_id": self.session_id,
                "request_id": self.report.request_id,
                "goal_id": self.report.goal_id,
                "goal_revision": self.report.goal_revision,
                "route_id": self.report.route_id,
                "observation_sequence_id": self._frame.body.sequence_id,
                "state": self.report.state.value,
                "reason_code": self.report.reason,
                "active_route": self._active_route is not None,
                "route_decision_present": decision is not None,
                "submit_input": (
                    decision is not None and decision.submit_input
                ),
                "movement": {
                    "forward": movement.forward,
                    "strafe": movement.strafe,
                    "jump": movement.jump,
                    "sneak": movement.sneak,
                    "sprint": movement.sprint,
                },
            },
        )

    def _route_decision_event(
        self,
        decision: ActionRouteDecision,
        conditioned_look_intent_id: str | None,
    ) -> ControlFrameEventV1:
        if self._frame is None:
            raise ContractViolation("navigation decision event has no current frame")
        movement = decision.movement
        return ControlFrameEventV1(
            "navigation_route_decision",
            {
                "schema_version": "mc2p.navigation-route-decision.v1",
                "episode_id": self._source.episode_id,
                "session_id": self.session_id,
                "request_id": self.report.request_id,
                "goal_id": self.report.goal_id,
                "goal_revision": self.report.goal_revision,
                "route_id": self.report.route_id,
                "observation_sequence_id": self._frame.body.sequence_id,
                "state": decision.state.value,
                "reason_code": decision.reason_code,
                "submit_input": decision.submit_input,
                "action_index": decision.action_index,
                "input_lease_ticks": decision.input_lease_ticks,
                "movement": {
                    "forward": movement.forward,
                    "strafe": movement.strafe,
                    "jump": movement.jump,
                    "sneak": movement.sneak,
                    "sprint": movement.sprint,
                },
                "verified_command_index": decision.verified_command_index,
                "expected_movement_tick": decision.expected_movement_tick,
                "latest_movement_tick": decision.latest_movement_tick,
                "conditioned_look_intent_id": conditioned_look_intent_id,
            },
        )

    @staticmethod
    def _surface_for_body(
        frame: NavigationFrame,
    ) -> tuple[SurfaceNodeId | None, tuple[BlockPos, ...]]:
        return surface_for_body(
            frame.world, frame.body, allow_thin_snow=True,
        )

    def _query_cache_for(self, frame: NavigationFrame) -> WorldQueryCache:
        if not frame.world._is_current():
            return WorldQueryCache(frame.world)
        if frame is not self._frame_query_cache_frame:
            self._frame_query_cache = WorldQueryCache(frame.world)
            self._frame_query_cache_frame = frame
            self._frame_goal_surfaces.clear()
        return self._frame_query_cache

    def _cached_surface_for_goal(
        self, frame: NavigationFrame, goal: GoalState, *, diagnostics: dict | None = None,
    ) -> tuple[SurfaceNodeId | None, tuple[BlockPos, ...]]:
        if not frame.world._is_current():
            return self._surface_for_goal(frame, goal, diagnostics=diagnostics)
        query_cache = self._query_cache_for(frame)
        key = goal, self._goal_allows_thin_snow(goal)
        result = self._frame_goal_surfaces.get(key)
        if result is None:
            details: dict = {}
            node, remaining = self._surface_for_goal(
                frame, goal, diagnostics=details, query_cache=query_cache)
            result = node, remaining, details["missing_count"], details["surface_position"]
            self._frame_goal_surfaces[key] = result
        node, remaining, missing_count, surface_position = result
        if diagnostics is not None:
            diagnostics.update(
                selected=node, missing_count=missing_count,
                tick=frame.body.movement_tick_id, region=goal.region,
                surface_position=surface_position,
            )
        return node, remaining

    @staticmethod
    def _goal_allows_thin_snow(goal: GoalState) -> bool:
        return bool("standing" in goal.allowed_poses
                    and goal.allowed_modes & {MovementMode.WALK, MovementMode.SPRINT})

    @staticmethod
    def _surface_for_goal(
        frame: NavigationFrame,
        goal: GoalState,
        *, diagnostics: dict | None = None, query_cache: WorldQueryCache | None = None,
    ) -> tuple[SurfaceNodeId | None, tuple[BlockPos, ...]]:
        center = (
            (goal.region.min_x + goal.region.max_x) / 2.0,
            (goal.region.min_y + goal.region.max_y) / 2.0,
            (goal.region.min_z + goal.region.max_z) / 2.0,
        )
        cache = query_cache if query_cache is not None else WorldQueryCache(frame.world)
        allow_thin_snow = NavigationSession._goal_allows_thin_snow(goal)
        missing: set[BlockPos] = set()
        max_x = math.floor(math.nextafter(goal.region.max_x, -math.inf))
        max_z = math.floor(math.nextafter(goal.region.max_z, -math.inf))
        columns = []
        for x in range(math.floor(goal.region.min_x), max_x + 1):
            for z in range(math.floor(goal.region.min_z), max_z + 1):
                nearest_x = min(max(center[0], max(goal.region.min_x, x)),
                                min(goal.region.max_x, x + 1))
                nearest_z = min(max(center[2], max(goal.region.min_z, z)),
                                min(goal.region.max_z, z + 1))
                columns.append((math.hypot(nearest_x-center[0], nearest_z-center[2]), x, z))
        columns.sort()
        best = None
        best_position: tuple[float, float, float] | None = None
        best_rank = (math.inf, (math.inf, math.inf, math.inf))
        point_missing: set[BlockPos] = set()
        region_only = []

        def selected_result(node, remaining, position=None):
            if diagnostics is not None:
                diagnostics.update(
                    selected=node, missing_count=len(missing | point_missing),
                    tick=frame.body.movement_tick_id, region=goal.region,
                    surface_position=position,
                )
            return node, remaining

        for column_lower_bound, x, z in columns:
            if column_lower_bound > best_rank[0] + 1.0e-12:
                break
            result = query_support_surfaces(
                frame.world, x, z,
                goal.region.min_y, goal.region.max_y,
                collect_complete_missing=True, query_cache=cache,
                allow_thin_snow=allow_thin_snow,
            )
            missing.update(result.missing_cells)
            for index, surface in enumerate(result.surfaces):
                support_world, support_cache = frame.world, cache
                if surface.thin_snow_foundations:
                    support_world = thin_snow_ground_view(frame.world, surface.thin_snow_foundations)
                    support_cache = WorldQueryCache(support_world)
                # Preserve the F2-R point preference and original scan tie
                # order. Geometric lower bounds skip only farther columns.
                point = standable_point_in_region(
                    support_world, surface, goal.region, query_cache=support_cache,
                )
                point_missing.update(point.missing_cells)
                if point.status is not QueryStatus.FEASIBLE:
                    region_only.append((surface, support_world, support_cache))
                    continue
                rank = (math.dist(point.position, center), (x, z, index))
                if rank >= best_rank:
                    continue
                # The point only ranks a face; the signed region query is
                # the final feasibility authority shared with admission.
                target = standable_region_in_goal(
                    support_world, surface, goal.region, query_cache=support_cache,
                )
                if target.status is QueryStatus.FEASIBLE:
                    best, best_rank, best_position = surface.node_id, rank, target.position
                else:
                    missing.update(target.missing_cells)
        if best is not None:
            return selected_result(best, (), best_position)
        original_missing = tuple(sorted(missing))
        # A positive region may exist even when none of the historical point
        # samples is usable. Such faces cannot displace an old feasible choice.
        for surface, support_world, support_cache in region_only:
            target = standable_region_in_goal(
                support_world, surface, goal.region, query_cache=support_cache,
            )
            if target.status is QueryStatus.FEASIBLE:
                return selected_result(surface.node_id, (), target.position)
            missing.update(target.missing_cells)
        if original_missing:
            return selected_result(None, original_missing)
        return selected_result(None, tuple(sorted(missing | point_missing)))

    def compare_approach_routes(self, observation, goal: GoalState, recipe) -> bool:
        frame = self.ingest(observation)
        start, _ = self._surface_for_body(frame)
        end, _ = self._cached_surface_for_goal(frame, goal)
        if start is None or end is None or start == end:
            return False
        x0, x1, y0, y1, z0, z1 = recipe.coverage
        bounds = KnownMapBounds(x0, x1, y0, y1, z0, z1, False, extra_top_clearance_cells=4)
        copied = frame.world.known_cells((x0, x1, y0 - 4, y1 + 6, z0, z1))
        world = WorldView.detached(frame.session, frame.world.geometry_revision,
                                   frame.world.evidence_revision, dict(copied))
        request = SurfacePlanningRequest(
            frame.body.sequence_id, f"{recipe.snapshot_id}-{recipe.version}", recipe.snapshot_id,
            recipe.version, frame.session.value, start, end, goal_state=goal,
            cost_recipe=recipe, maximum_expansions=600,
        )
        return self._ensure_planning_coordinator().submit_route_comparison(
            KnownMapSnapshot(world, bounds), request)

    def take_approach_comparison(self):
        planning = self._planning_coordinator
        return None if planning is None else planning.take_route_comparison()

    def publish_cost_recipe(self, recipe, *, build_only: bool):
        """Publish threat preparation through the existing planning owner."""
        planning = self._ensure_planning_coordinator()
        changed = planning.update_cost_recipe(recipe)
        if build_only:
            return planning.begin_costs_only(self._request, self._frame,
                state_anchor=self._control_anchor,
                remaining_damage_budget=self._remaining_damage_budget())
        return changed

    def request_cost_replan(self):
        """Request a cost-driven search without revising the business goal."""
        return self._ensure_planning_coordinator().request_cost_replan()
