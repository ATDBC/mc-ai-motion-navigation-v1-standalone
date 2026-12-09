"""B10-C bounded local preparation of a planned JumpGap action."""
from __future__ import annotations

from mc2p.motion_nav.actions.registry import ACTION_REGISTRY, action_spec
from mc2p.motion_nav.actions.contracts import EntryObservationContext, SolveTiming

from collections import deque
from dataclasses import dataclass, replace
from enum import StrEnum
import math
import time

from mc2p.contracts.action_v1 import LookV1, MovementV1
from mc2p.contracts.common import ContractViolation, require_nonnegative_int
from mc2p.motion_nav.async_work import (
    AsyncComputationScope,
    AsyncAdmissionDisposition,
    AsyncAdmissionRecord,
    AsyncWorkIdentity,
    AsyncWorkKind,
    AsyncWorkWindow,
    WorkCheck,
    AsyncOwnerDiagnostics,
)
from mc2p.motion_nav.action_route import (
    JumpGapSegment, JumpUpSegment, WalkSegment,
)
from mc2p.motion_nav.action_route_executor import (
    ActionRouteDecision, ActionRouteExecutor, ActionRouteState,
)
from mc2p.motion_nav.body_control import BodyControlPhase
from mc2p.motion_nav.motion_candidate import AdmittedMotionCandidate, MotionCandidateStatus
from mc2p.motion_nav.motion_solver import (
    _registered_solve_kind,
    DEFAULT_AIR_TRANSITION_POLICIES,
    AirTransitionSolveRequest, AirTransitionSolverPolicy,
    LandingRegion,
    MotionCommandTick, VerifiedMotionResult, SolveResult, SolveStatus, check_motion_entry,
    solve_air_transition,
    entry_state_can_settle, gap_entry_heading_delta_radians, gap_entry_heading_is_aligned,
    maximum_start_ticks, minimum_prewarm_prefix_ticks,
)
from mc2p.motion_nav.motion_risk import TaskDamageBudget
from mc2p.motion_nav.recovery import recovery_route_supports, recovery_tick_input
from mc2p.motion_nav.retry_ledger import (
    LocalAttemptChain, LocalAttemptRegistration, LocalAttemptVerdict,
    RetryLedger, WaitPolicy, WaitVerdict,
)
from mc2p.motion_nav.motion_worker import (
    GapMotionSolveJob, GapMotionSolveResult, MotionResultInbox,
    MotionInboxRegistration, MotionJobOperation, MotionWorkerPort,
)
from mc2p.motion_nav.online_motion import (
    CandidateExecutionWindow, InputApplicationLedger, ProjectionStatus,
    StateAnchor, project_movement_command, input_responsibility_status,
    InputResponsibilityStatus,
)
from mc2p.motion_nav.physics_adapter import PhysicsWorldBounds, PhysicsWorldView
from mc2p.motion_nav.physics_1_21 import step
from mc2p.motion_nav.physics_types import CalculationStatus, JAVA_1_21_RULESET, food_allows_sprint
from mc2p.motion_nav.geometry import QueryStatus, query_support, sweep
from mc2p.motion_nav.route_admission import ActiveRoute, RouteAdmitter
from mc2p.motion_nav.runtime_adapter import NavigationFrame
from mc2p.motion_nav.safety import (
    verified_ground_recovery_movement, ground_entry_rest_tail,
    neutral_ground_next_tick, sneak_ground_settling, prewarm_ground_tick,
    verified_ground_target_movement,
)
from mc2p.motion_nav.world_model import Aabb, BlockPos, WorldView
from mc2p.motion_nav.segment_entry import (
    MotionContinuationRequirement, SegmentEntryWindow, physics_fits_segment_entry,
    MAX_ENTRY_ALIGNMENT_DEGREES_PER_TICK, moving_ground_continuation_progress,
)
from mc2p.motion_nav.ground_modes import observed_ground_mode
from mc2p.motion_nav.movement_transition import MovementMode
from mc2p.motion_nav.fixed_route import GroundHandoffDisposition, SyncTakeoffApproachState


_RESOURCE_ASSUMPTIONS = ("server_hunger_clock_not_in_physics_state",)
_GROUNDED_ENTRY_RECOVERY_POLICY = WaitPolicy(40, 2_000_000_000)
_ENTRY_STATE_WAIT_POLICY = WaitPolicy(20, 1_000_000_000)
_MOTION_SOLVE_LIMIT_NS = 1_000_000_000
_MOTION_SOLVE_LIMIT_TICKS = 20
_MOTION_INBOX_WAIT_POLICY = WaitPolicy(_MOTION_SOLVE_LIMIT_TICKS, _MOTION_SOLVE_LIMIT_NS)
# T112: limit per-tick synchronous checks to the final three-block approach.
_SYNC_TAKEOFF_CHECK_RANGE_BLOCKS = 3.0
SYNC_TAKEOFF_CHECK_HISTORY_CAPACITY = 256


def _gap_physics_bounds(
        world: PhysicsWorldView, anchor: StateAnchor,
        request: AirTransitionSolveRequest) -> PhysicsWorldBounds:
    """Copy only the collision volume one bounded gap solve can reach."""
    if (type(world) is not PhysicsWorldView or type(anchor) is not StateAnchor
            or type(request) is not AirTransitionSolveRequest):
        raise ContractViolation("motion physics snapshot requires typed inputs")
    state = anchor.physics_state
    x, y, z = state.position
    half = state.body_width / 2.0
    horizontal_margin = 2.0
    vertical_margin = 2.0
    min_x, max_x = request.landing.min_x, request.landing.max_x
    min_z, max_z = request.landing.min_z, request.landing.max_z
    if request.continuation is not None:
        window = request.continuation.entry_window
        dx, dz = window.horizontal_approach_direction
        corners = tuple((window.reference_point[0] + dx * along - dz * lateral,
                         window.reference_point[2] + dz * along + dx * lateral)
                        for along in (window.minimum_longitudinal_offset_blocks,
                                      window.maximum_longitudinal_offset_blocks)
                        for lateral in (-window.maximum_lateral_offset_blocks,
                                        window.maximum_lateral_offset_blocks))
        min_x, max_x = min(min_x, *(p[0] for p in corners)), max(max_x, *(p[0] for p in corners))
        min_z, max_z = min(min_z, *(p[1] for p in corners)), max(max_z, *(p[1] for p in corners))
    bounds = PhysicsWorldBounds(
        math.floor(min(x - half, min_x) - horizontal_margin),
        math.ceil(max(x + half, max_x) + horizontal_margin) - 1,
        math.floor(min(y, request.landing.surface_y) - vertical_margin),
        math.ceil(max(
            y + state.body_height,
            request.landing.surface_y + state.body_height,
        ) + vertical_margin) - 1,
        math.floor(min(z - half, min_z) - horizontal_margin),
        math.ceil(max(z + half, max_z) + horizontal_margin) - 1,
    )
    return bounds


def _gap_physics_snapshot(world, anchor, request) -> PhysicsWorldView:
    return world.snapshot(_gap_physics_bounds(world, anchor, request))


class GapPreparationStatus(StrEnum):
    READY = "ready"
    UNSUPPORTED_ROUTE_ACTION = "unsupported_route_action"
    PRECOMPUTED_REQUIRED = "precomputed_required"
    SOLVE_FAILED = "solve_failed"
    ADMISSION_REJECTED = "admission_rejected"
    REVALIDATION_REQUIRED = "revalidation_required"


class MotionTerminalFailureKind(StrEnum):
    NEEDS_WORLD = "needs_world"
    NO_SOLUTION = "no_solution_within_search"
    NEEDS_STATE = "needs_state"
    BASIS_CHANGED = "basis_changed"


@dataclass(frozen=True, slots=True)
class MotionTerminalFailure:
    kind: MotionTerminalFailureKind | None
    action_index: int
    missing_cells: tuple[BlockPos, ...] = ()
    read_cells: tuple[BlockPos, ...] = ()


@dataclass(frozen=True, slots=True)
class GapPreparationResult:
    status: GapPreparationStatus
    candidate: AdmittedMotionCandidate | None = None
    solve_result: SolveResult | None = None
    reason: str = ""
    retryable: bool = False

    def __post_init__(self) -> None:
        if type(self.status) is not GapPreparationStatus:
            raise ContractViolation("invalid gap preparation status")
        if (self.status is GapPreparationStatus.READY) != (
                type(self.candidate) is AdmittedMotionCandidate):
            raise ContractViolation("ready gap preparation requires admitted motion")


@dataclass(frozen=True, slots=True)
class SyncTakeoffCheck:
    action_index: int
    movement_tick: int
    request: AirTransitionSolveRequest | None
    solve_result: SolveResult | None
    preparation: GapPreparationResult


def _air_action_kind(action) -> str | None:
    return action_spec(action).solve_kind


def _air_action_direction(action) -> tuple[int, int] | None:
    geometry = action_spec(action).solve_geometry
    return None if geometry is None else geometry(action, None).direction


def _air_action_landing(action, anchor: StateAnchor) -> LandingRegion | None:
    geometry = action_spec(action).solve_geometry
    return None if geometry is None else geometry(action, anchor).landing


def _same_landing_region(
        first: LandingRegion, second: LandingRegion, *,
        epsilon: float = 1.0e-7) -> bool:
    """Compare one geometric region without treating float roundoff as a new edge."""
    return all(math.isclose(
        left, right, rel_tol=0.0, abs_tol=epsilon,
    ) for left, right in zip(
        (first.min_x, first.max_x, first.min_z, first.max_z, first.surface_y),
        (second.min_x, second.max_x, second.min_z, second.max_z, second.surface_y),
    ))


def _following_motion_direction(
        route: ActiveRoute, action_index: int, action) -> tuple[int, int] | None:
    next_index = action_index + 1
    if next_index >= len(route.action_route.actions):
        return None
    following = route.action_route.actions[next_index]
    following_air_direction = _air_action_direction(following)
    if following_air_direction is not None:
        return following_air_direction
    fixed_route = action_spec(following).following_fixed_route(following)
    if fixed_route is None:
        return None
    start_x, _, start_z = ACTION_REGISTRY.for_type(type(action)).following_motion_base_position(action)
    for point in fixed_route.points:
        dx, dz = point.x - start_x, point.z - start_z
        if math.hypot(dx, dz) <= 1.0e-7:
            continue
        if abs(dx) > 1.0e-7 and abs(dz) > 1.0e-7:
            return None
        return (1 if dx > 0 else -1, 0) if abs(dx) > 1.0e-7 \
            else (0, 1 if dz > 0 else -1)
    return None


def _planned_air_transition_request(
        route: ActiveRoute, action_index: int, anchor: StateAnchor,
        execution_window: CandidateExecutionWindow,
        damage_budget: TaskDamageBudget,
        policies: dict[str, AirTransitionSolverPolicy],
) -> tuple[AirTransitionSolveRequest | None, str]:
    if not 0 <= action_index < len(route.action_route.actions):
        return None, "action_index_outside_route"
    action = route.action_route.actions[action_index]
    kind = _air_action_kind(action)
    if kind is None:
        return None, "route_action_is_not_air_transition"
    spec = action_spec(action)
    direction = _air_action_direction(action)
    if direction is None:
        return None, spec.unsupported_solve_relation_reason
    landing = _air_action_landing(action, anchor)
    if landing is None:
        return None, "landing_region_narrower_than_body"
    policy = policies.get(kind)
    if policy is None:
        return None, "air_transition_policy_missing"
    exit_direction = _following_motion_direction(route, action_index, action)
    continuation = _planned_continuation(route, action_index, anchor)
    actions = route.action_route.actions
    following = actions[action_index + 1] if action_index + 1 < len(actions) else None
    allow_stable_exit_fallback = (
        spec.allows_stable_landing_fallback
        and continuation is None
        and exit_direction is not None
        and following is not None
        and action_spec(following).following_fixed_route(following) is not None
    )
    return AirTransitionSolveRequest(
        kind, direction, landing, execution_window, spec.solve_damage_budget(damage_budget),
        max_candidates=min(spec.maximum_solve_candidates, len(policy.templates)),
        max_ticks=action_spec(action).solve_geometry(action, anchor).maximum_ticks,
        recovery_horizon_ticks=action_spec(action).solve_geometry(action, anchor).maximum_ticks,
        exit_direction=exit_direction,
        exit_motion_ticks=1 if exit_direction is not None else 0,
        policy=spec.solve_policy(policy, continuation),
        continuation=continuation,
        allow_stable_exit_fallback=allow_stable_exit_fallback,
    ), "ready"


def _planned_continuation(route, action_index, anchor):
    """Bound the next ordinary straight leg without crossing a turn or action.

    Geometry defines candidate search space only. The calculator must establish
    actual known support, collision clearance, recovery and dependencies there.
    Other modes and proved height legs retain their existing entry contracts.
    """
    following_index = action_index + 1
    if following_index >= len(route.action_route.actions):
        return None
    following = route.action_route.actions[following_index]
    if not action_spec(following).accepts_moving_handoff(following):
        return None
    transition = following.transition
    mode = transition.mode if transition is not None else MovementMode.WALK
    points = following.fixed_route.points
    if len(points) < 2:
        return None
    first = points[0]
    action = route.action_route.actions[action_index]
    direction = _air_action_direction(action)
    maximum_speed = (transition.entry.maximum_speed_blocks_per_second
                     if transition is not None else 4.4)
    if action_spec(action).kind_name == "long_jump":
        from mc2p.motion_nav.segment_entry import turn_exit_window
        turn = turn_exit_window(direction, tuple((p.x, p.y, p.z) for p in points[:2]),
                                maximum_speed, route_id=following.fixed_route.route_id)
        if turn is not None:
            return turn
    progress = moving_ground_continuation_progress(
        tuple((point.x, point.y, point.z) for point in points), direction)
    if progress is None:
        return None
    window = SegmentEntryWindow(
        (first.x, first.y, first.z), (float(direction[0]), float(direction[1])),
        -.2, progress, .2,
        first.y - 1.0e-7, first.y + 1.0e-7,
        0.0, maximum_speed, math.radians(5),
        frozenset({"standing"}), frozenset({mode}), None, None,
        "d053-ordinary-successor-entry-v1",
    )
    # Subtracting world-space AABB coordinates can vary by an ULP as the body
    # moves. Keep this same geometric contract stable, below physics tolerance.
    width = round(anchor.physics_state.body_width, 12)
    recovery_window = replace(window,
        minimum_longitudinal_offset_blocks=-.5 - width / 2.0 + .15 * width,
        maximum_lateral_offset_blocks=.5 + width / 2.0 - .15 * width,
        minimum_feet_y=first.y - .10, maximum_feet_y=first.y + .10,
        minimum_speed_blocks_per_second=0.0,
        maximum_velocity_direction_error_radians=math.pi,
    )
    return MotionContinuationRequirement(window, mode, following.fixed_route.route_id,
                                         recovery_window)


def prepare_planned_air_transition(
        route: ActiveRoute, action_index: int, anchor: StateAnchor,
        world: PhysicsWorldView, *, candidate_revision: int,
        intended_start_tick: int,
        changed_cells: tuple[BlockPos, ...] = (),
        damage_budget: TaskDamageBudget = TaskDamageBudget(),
        admitter: RouteAdmitter | None = None,
        precomputed: SolveResult | None = None,
        policies: dict[str, AirTransitionSolverPolicy]
        = DEFAULT_AIR_TRANSITION_POLICIES,
        input_ledger: InputApplicationLedger | None = None,
) -> GapPreparationResult:
    if (type(route) is not ActiveRoute or type(anchor) is not StateAnchor
            or type(world) is not PhysicsWorldView
            or type(changed_cells) is not tuple
            or type(damage_budget) is not TaskDamageBudget
            or type(policies) is not dict
            or (precomputed is not None and type(precomputed) is not SolveResult)):
        raise ContractViolation("air transition preparation requires typed inputs")
    require_nonnegative_int(action_index, "action index")
    require_nonnegative_int(candidate_revision, "candidate revision")
    require_nonnegative_int(intended_start_tick, "intended start tick")
    request, request_reason = _planned_air_transition_request(
        route, action_index, anchor,
        CandidateExecutionWindow(intended_start_tick, intended_start_tick + 1),
        damage_budget, policies,
    )
    if request is None:
        return GapPreparationResult(
            GapPreparationStatus.UNSUPPORTED_ROUTE_ACTION,
            reason=request_reason,
        )
    if precomputed is None:
        return GapPreparationResult(
            GapPreparationStatus.PRECOMPUTED_REQUIRED,
            reason="precomputed_required",
        )
    solved = precomputed
    if solved.status is not SolveStatus.SOLVED or solved.proof is None:
        return GapPreparationResult(
            GapPreparationStatus.SOLVE_FAILED,
            solve_result=solved, reason=solved.status.value,
        )
    proof = solved.proof
    checks_kind_and_budget = action_spec(route.action_route.actions[action_index]).checks_precomputed_kind_and_budget
    proof_exit = proof.exit_direction, proof.exit_motion_ticks
    exit_matches = (proof_exit == (request.exit_direction, request.exit_motion_ticks)
                    or (request.allow_stable_exit_fallback and proof_exit == (None, 0)))
    if ((checks_kind_and_budget and proof.kind != request.kind)
            or proof.direction != request.direction
            or not _same_landing_region(proof.landing, request.landing)
            or not exit_matches
            or proof.continuation != request.continuation
            or (checks_kind_and_budget and proof.damage_budget != request.damage_budget)):
        return GapPreparationResult(
            GapPreparationStatus.SOLVE_FAILED,
            solve_result=solved, reason="precomputed_connection_mismatch",
        )
    route_admitter = admitter or RouteAdmitter()
    reusable = route_admitter.bind_verified_motion(
        route, proof, action_index=action_index,
        candidate_revision=candidate_revision,
        damage_budget=damage_budget,
        accepted_resource_incomplete_reasons=_RESOURCE_ASSUMPTIONS,
    )
    admitted = route_admitter.admit_verified_motion(
        reusable, route, anchor, candidate_revision=candidate_revision,
        intended_start_tick=intended_start_tick,
        changed_cells=changed_cells, damage_budget=damage_budget, world=world,
        input_ledger=input_ledger,
    )
    if admitted.status is not MotionCandidateStatus.ACCEPTED:
        return GapPreparationResult(
            (GapPreparationStatus.REVALIDATION_REQUIRED
             if admitted.status is MotionCandidateStatus.NEEDS_REVALIDATION else
             GapPreparationStatus.ADMISSION_REJECTED),
            solve_result=solved, reason=admitted.reason,
            retryable=admitted.retryable,
        )
    return GapPreparationResult(
        GapPreparationStatus.READY, admitted.candidate, solved, "ready",
    )


class MotionRouteCoordinator:
    """Connect one active route to its declared motion solving timing."""

    def __init__(self, route: ActiveRoute, executor: ActionRouteExecutor,
                 worker: MotionWorkerPort | None, *,
                 damage_budget: TaskDamageBudget = TaskDamageBudget(),
                 require_landing_sight: bool = False,
                 retry_ledger: RetryLedger,
                 computation_scope: AsyncComputationScope,
                 result_inbox: MotionResultInbox | None = None,
                 owner_instance_id: str | None = None,
                 route_admitter: RouteAdmitter | None = None,
                 clock_ns=time.monotonic_ns,
                 air_transition_policies: dict[
                     str, AirTransitionSolverPolicy
                 ] = DEFAULT_AIR_TRANSITION_POLICIES) -> None:
        if (type(route) is not ActiveRoute
                or type(executor) is not ActionRouteExecutor
                or (worker is not None and not isinstance(worker, MotionWorkerPort))
                or type(damage_budget) is not TaskDamageBudget
                or type(retry_ledger) is not RetryLedger
                or type(computation_scope) is not AsyncComputationScope
                or computation_scope.world_session_id != route.world_session
                or computation_scope.task_id != retry_ledger.task_id
                or (result_inbox is not None
                    and type(result_inbox) is not MotionResultInbox)
                or not callable(clock_ns)
                or type(air_transition_policies) is not dict
                or any(not _registered_solve_kind(kind)
                       or type(policy) is not AirTransitionSolverPolicy
                       or policy.kind != kind
                       for kind, policy in air_transition_policies.items())):
            raise ContractViolation("motion route coordination requires typed owners")
        if worker is None and any(action_spec(action).needs_background_solving
                                  for action in route.action_route.actions):
            raise ContractViolation("background route actions require a motion worker")
        self.sync_takeoff_checks: deque[dict] = deque(maxlen=SYNC_TAKEOFF_CHECK_HISTORY_CAPACITY)
        self.sync_takeoff_check_count = 0
        self.sync_takeoff_checks_dropped = 0
        self._sync_takeoff_last_check: SyncTakeoffCheck | None = None
        self.route = route
        self._route_admitter = route_admitter or RouteAdmitter()
        self.executor = executor
        self.worker = worker
        self.air_transition_policies = dict(air_transition_policies)
        self.damage_budget = damage_budget
        self._require_landing_sight = require_landing_sight
        self.retry_ledger = retry_ledger
        self.computation_scope = computation_scope
        self._owns_result_inbox = result_inbox is None
        self.result_inbox = result_inbox or MotionResultInbox()
        self._clock = clock_ns
        from mc2p.motion_nav.async_work import AsyncOwnerScope
        self._owner_instance_id = owner_instance_id or AsyncOwnerScope().allocate()
        self._pending_connection: str | None = None
        self._pending_action_index: int | None = None
        self._pending_submitted_tick: int | None = None
        self._candidate_revision = 0
        from mc2p.motion_nav.async_work import AsyncWorkLifecycle
        self._work = AsyncWorkLifecycle()
        self._known_work_windows: dict[AsyncWorkIdentity, AsyncWorkWindow] = {}
        self._pending_job: GapMotionSolveJob | None = None
        self._solve_basis_job: GapMotionSolveJob | None = None
        self._delivery_ticks = 1
        self._delivery_identity: AsyncWorkIdentity | None = None
        self.last_admission: AsyncAdmissionRecord | None = None
        self._admission_records: list[AsyncAdmissionRecord] = []
        self.unidentified_results = 0
        self.last_failure_attempt_id: str | None = None
        self.last_failure_reason = ""
        self._terminal_failure: MotionTerminalFailure | None = None
        self._grounded_recovery_wait_id: str | None = None
        self._local_attempts = LocalAttemptChain(maximum_failures=3)
        self._local_attempt_action_index = executor.action_index
        self._entry_state_request: AirTransitionSolveRequest | None = None
        self._entry_state_action_index: int | None = None
        self._reanchor_after_landing_action: int | None = None
    def preserves_sync_program_window(self, decision: ActionRouteDecision) -> bool:
        index = self.executor.action_index
        return (decision.verified_command_index is not None
                and 0 <= index < len(self.route.action_route.actions)
                and action_spec(self.route.action_route.actions[index]).solve_timing
                    is SolveTiming.SYNC_TAKEOFF)

    def _sync_takeoff_index(self) -> int | None:
        index = self.executor.action_index
        actions = self.route.action_route.actions
        if not 0 <= index < len(actions):
            return None
        if type(actions[index]) is WalkSegment and index + 1 < len(actions):
            index += 1
        if (action_spec(actions[index]).solve_timing is SolveTiming.SYNC_TAKEOFF
                and not self.executor.has_verified_motion(index)):
            return index
        return None

    def _check_sync_takeoff(self, frame, anchor, world, changed_cells, ledger):
        index = self._sync_takeoff_index()
        if index is None or self.executor.hold_strict_start:
            return False
        action = self.route.action_route.actions[index]
        geometry = action_spec(action).solve_geometry(action, anchor)
        x, _, z = anchor.physics_state.position
        sx, _, sz = geometry.start
        outside_check_range = math.hypot(x - sx, z - sz) > _SYNC_TAKEOFF_CHECK_RANGE_BLOCKS
        if outside_check_range and not self._sync_takeoff_has_no_approach(index):
            return False
        direction = geometry.direction
        if index != self.executor.action_index and direction is not None:
            walk = self.route.action_route.actions[self.executor.action_index]
            for first, second in reversed(tuple(zip(walk.fixed_route.points, walk.fixed_route.points[1:]))):
                dx, dz = second.x - first.x, second.z - first.z
                if math.hypot(dx, dz) <= 1.0e-9:
                    continue
                if gap_entry_heading_is_aligned(math.atan2(-dx, dz), direction):
                    # Arm early; FixedRouteController waits for its projection
                    # to enter this final leg before changing Walk semantics.
                    self.executor.prepare_sync_takeoff_approach(
                        (sx + direction[0], sz + direction[1]), direction)
                break
        identity = (index, anchor.movement_tick_id)
        previous = self._sync_takeoff_last_check
        if (previous is not None
                and (previous.action_index, previous.movement_tick) == identity):
            self._handle_sync_takeoff_failure(previous, frame, anchor, world, ledger)
            return False
        started = time.perf_counter_ns()
        kind = _air_action_kind(action)
        policies = dict(self.air_transition_policies)
        template_subset = action_spec(action).sync_takeoff_templates
        if template_subset is not None and kind in policies:
            templates = tuple(next(t for t in policies[kind].templates if t == declared)
                              for declared in template_subset)
            policies[kind] = replace(policies[kind], templates=templates)
        tick = anchor.movement_tick_id + 1
        request, reason = _planned_air_transition_request(
            self.route, index, anchor, CandidateExecutionWindow(tick, tick),
            self.damage_budget, policies)
        record = {"movement_tick": anchor.movement_tick_id, "action_index": index,
                  "kind": kind, "reason": reason, "solve_status": None,
                  "admission_status": None}
        accepted = False
        solved = None
        prepared = GapPreparationResult(
            GapPreparationStatus.UNSUPPORTED_ROUTE_ACTION, reason=reason)
        if outside_check_range and request is not None:
            # The probe's distance gate is not a movement-reachability rule.
            # Check the existing entry corridor with only speed/yaw settled;
            # a displaced body needs a new approach, not an entry wait.
            window, _ = action_spec(action).route_entry_window(action)
            settled = replace(anchor.physics_state,
                velocity_blocks_per_tick=(0., anchor.physics_state.velocity_blocks_per_tick[1], 0.),
                yaw_radians=math.atan2(-request.direction[0], request.direction[1]))
            entry_fits = (None if window is None else physics_fits_segment_entry(
                window, settled, observed_ground_mode(frame.body)))
            record["entry_fits_when_settled"] = entry_fits
            prepared = GapPreparationResult(
                GapPreparationStatus.ADMISSION_REJECTED,
                reason=("sync_takeoff_entry_requires_new_approach" if entry_fits is False
                        else "sync_takeoff_check_not_applicable_to_current_entry"))
            record["reason"] = prepared.reason
        elif request is not None:
            solved = solve_air_transition(anchor, world, request)
            record.update(solve_status=solved.status.value, reasons=solved.reasons,
                          candidates_evaluated=solved.candidates_evaluated)
            if solved.status is SolveStatus.SOLVED:
                self._candidate_revision += 1
                prepared = prepare_planned_air_transition(
                    self.route, index, anchor, world,
                    candidate_revision=self._candidate_revision, intended_start_tick=tick,
                    changed_cells=changed_cells, damage_budget=self.damage_budget,
                    precomputed=solved, policies=policies, input_ledger=ledger,
                    admitter=self._route_admitter)
                record.update(admission_status=prepared.status.value, reason=prepared.reason)
                if prepared.status is GapPreparationStatus.READY:
                    self.executor.install_verified_motion(prepared.candidate)
                    self._end_entry_state_wait()
                    self.last_failure_attempt_id = None
                    self.last_failure_reason = ""
                    accepted = True
            else:
                # The route decision needs one code. Candidate details remain in reasons.
                record["reason"] = solved.reasons[0] if solved.reasons else solved.status.value
                prepared = GapPreparationResult(
                    GapPreparationStatus.SOLVE_FAILED, solve_result=solved,
                    reason=record["reason"])
        check = SyncTakeoffCheck(index, anchor.movement_tick_id, request, solved, prepared)
        self._sync_takeoff_last_check = check
        if not accepted:
            self._handle_sync_takeoff_failure(check, frame, anchor, world, ledger)
        record["elapsed_ns"] = time.perf_counter_ns() - started
        self.sync_takeoff_check_count += 1
        if len(self.sync_takeoff_checks) == self.sync_takeoff_checks.maxlen:
            self.sync_takeoff_checks_dropped += 1
        self.sync_takeoff_checks.append(record)
        return accepted

    def _sync_takeoff_has_no_approach(self, action_index: int) -> bool:
        return (
            (action_index == self.executor.action_index
             and self.executor.awaiting_verified_motion())
            or self.executor.sync_takeoff_approach_state() in {
                SyncTakeoffApproachState.STOPPED, SyncTakeoffApproachState.BLOCKED}
            or self.executor.state is ActionRouteState.BLOCKED
        )

    def _handle_sync_takeoff_failure(self, check, frame, anchor, world, ledger):
        if (check.preparation.status is GapPreparationStatus.READY
                or check.movement_tick != anchor.movement_tick_id
                or not self._sync_takeoff_has_no_approach(check.action_index)):
            return
        # The probe cannot revoke submitted commands or a body's safe tail.
        if (input_responsibility_status(ledger, anchor)
                is InputResponsibilityStatus.IN_FLIGHT):
            return
        uncontrolled_airborne = (
            not anchor.physics_state.on_ground
            and check.action_index == self.executor.action_index
            and self.executor.awaiting_verified_motion())
        if ((not anchor.physics_state.on_ground
             or self.executor.requires_safe_handoff(frame))
                and not uncontrolled_airborne):
            return
        self._handle_motion_failure(
            check.preparation, check.solve_result, check.action_index,
            anchor, world, request=check.request,
            connection=self._connection_id(check.action_index),
            candidate_revision=self._candidate_revision, synchronous=True,
            ground_mode=observed_ground_mode(frame.body))

    def start(self, frame: NavigationFrame) -> None:
        if type(frame) is not NavigationFrame:
            raise ContractViolation("motion route coordinator requires a frame")
        self._retire_work("motion_restarted")
        self._sync_takeoff_last_check = None
        self.last_admission = None
        self.last_failure_attempt_id = None
        self.last_failure_reason = ""
        self._terminal_failure = None
        self._reanchor_after_landing_action = None
        self._end_grounded_recovery_wait()
        self._end_entry_state_wait()
        self.retry_ledger.end_owner_waits(self._inbox_wait_owner())
        self._local_attempts.reset()
        self.executor.start(
            self.route.action_route, frame,
            damage_budget=self.damage_budget,
        )
        self._local_attempt_action_index = self.executor.action_index

    @property
    def admission_records(self) -> tuple[AsyncAdmissionRecord, ...]:
        return tuple(self._admission_records)

    @property
    def async_diagnostics(self) -> AsyncOwnerDiagnostics:
        resources = tuple((self._work_identity, name) for name, value in (
            ("pending_connection", self._pending_connection),
            ("pending_job", self._pending_job),
            ("solve_basis", self._solve_basis_job),
        ) if value is not None)
        return AsyncOwnerDiagnostics(self._owner_instance_id, self._work_identity,
                                    self._work_window, self._work.events,
                                    self.admission_records, resources)

    @property
    def _work_identity(self):
        return self._work.identity

    @property
    def _work_window(self):
        return self._work.window

    def cancel_work(self, cause: str = "motion_route_stopped") -> None:
        if not isinstance(cause, str) or not cause:
            raise ContractViolation("motion work cancellation requires a cause")
        self._retire_work(cause)
        self._end_grounded_recovery_wait()
        self._end_entry_state_wait()
        self.retry_ledger.end_owner_waits(self._inbox_wait_owner())

    def _connection_id(self, action_index: int) -> str:
        return f"{self.route.route_id}/action-{action_index}"

    @property
    def recovering_grounded_entry(self) -> bool:
        return self._grounded_recovery_wait_id is not None

    def _end_grounded_recovery_wait(self) -> None:
        if self._grounded_recovery_wait_id is not None:
            self.retry_ledger.end_wait_owned(
                self._grounded_recovery_wait_id,
                f"motion-route/{self.route.route_id}",
            )
            self._grounded_recovery_wait_id = None

    def _grounded_entry_connection_status(
            self, world: WorldView, body_box: Aabb,
            dx: float, dz: float) -> QueryStatus:
        clearance = sweep(body_box, (dx, 0., dz), world)
        if clearance.status is not QueryStatus.FEASIBLE:
            return clearance.status
        count = math.ceil(math.hypot(dx, dz) / .10)
        for index in range(1, count + 1):
            support = query_support(
                body_box.moved(dx * index / count, 0., dz * index / count),
                world, vertical_tolerance=.10)
            if support.status is not QueryStatus.FEASIBLE:
                return support.status
        return QueryStatus.FEASIBLE

    def _sync_local_attempt_chain(self) -> None:
        action_index = self.executor.action_index
        if action_index != self._local_attempt_action_index:
            if self._entry_state_action_index != action_index:
                self._end_entry_state_wait()
            self._end_inbox_wait(self._local_attempt_action_index)
            self._local_attempts.reset()
            self._local_attempt_action_index = action_index

    def _inbox_wait_owner(self) -> str:
        return f"motion-inbox/{self.route.route_id}"

    def _inbox_wait_id(self, action_index: int) -> str:
        return f"motion-inbox:{self._connection_id(action_index)}"

    def _end_inbox_wait(self, action_index: int) -> None:
        self.retry_ledger.end_wait_owned(
            self._inbox_wait_id(action_index), self._inbox_wait_owner(),
        )

    def _inbox_wait_exhausted(self, action_index: int, anchor: StateAnchor) -> bool:
        wait_id = self._inbox_wait_id(action_index)
        if not any(token.wait_id == wait_id for token in
                   self.retry_ledger.active_waits(self._inbox_wait_owner())):
            return False
        if self.retry_ledger.check_wait(
                wait_id, anchor.movement_tick_id, self._clock(),
        ) is WaitVerdict.WAITING:
            return False
        self._retire_work("motion_inbox_wait_exhausted")
        self.last_failure_reason = "motion_inbox_wait_exhausted"
        self.executor.cancel()
        return True

    def _entry_state_wait_id(self) -> str:
        index = (self._local_attempt_action_index if self._entry_state_action_index is None
                 else self._entry_state_action_index)
        return f"motion-entry-state:{self._connection_id(index)}"

    def _end_entry_state_wait(self) -> None:
        if self._entry_state_request is not None:
            self.retry_ledger.end_wait_owned(
                self._entry_state_wait_id(), f"motion-route/{self.route.route_id}",
            )
            self._entry_state_request = None
        self._entry_state_action_index = None

    @staticmethod
    def _can_settle_entry(anchor: StateAnchor, world: PhysicsWorldView,
                          request: AirTransitionSolveRequest) -> bool:
        state = anchor.physics_state
        kind = request.kind
        if (not entry_state_can_settle(kind)
                or not state.on_ground or not food_allows_sprint(state.food_points)
                or state.jumping_cooldown_ticks != 0):
            return False
        # Check the real pose, support height and movement mode using the
        # solver's unchanged rules. Only speed and yaw may settle here.
        settled = replace(anchor, physics_state=replace(
            state, velocity_blocks_per_tick=(0., state.velocity_blocks_per_tick[1], 0.),
            yaw_radians=math.atan2(-request.direction[0], request.direction[1]),
        ))
        return check_motion_entry(settled, world, request) is None

    def _record_local_failure(self, attempt_id: str) -> LocalAttemptRegistration:
        self._sync_local_attempt_chain()
        self.last_failure_attempt_id = attempt_id
        return self._local_attempts.record(attempt_id)

    def _sample_solve_delivery(
            self, result: GapMotionSolveResult, anchor: StateAnchor, *,
            current_scope: AsyncComputationScope) -> None:
        job = self._solve_basis_job
        if (job is None
                or (job.operation is MotionJobOperation.SOLVE
                    and result.solve_result.status is not SolveStatus.SOLVED)
                or result.work_identity is None
                or self._work.check(result.work_identity, self._clock(),
                                    current_scope=current_scope) is not WorkCheck.READY
                or result.connection_id != self._pending_connection
                or result.candidate_revision != self._candidate_revision
                or self._delivery_identity == result.work_identity):
            return
        # Only a successful full solve represents the cost of finding a usable
        # action. Fast rejected entry checks must not rebuild that estimate.
        # Revalidation (including failures) may only raise it. Sample before
        # any entry wait.
        observed_ticks = min(5, max(
            1, anchor.movement_tick_id - job.anchor.movement_tick_id))
        if (job.operation is MotionJobOperation.SOLVE
                and self._delivery_identity is not None
                and self._delivery_identity.subject_id != result.work_identity.subject_id):
            self._delivery_ticks = observed_ticks
        else:
            self._delivery_ticks = max(self._delivery_ticks, observed_ticks)
        self._delivery_identity = result.work_identity

    def _accept_result(
            self, result: GapMotionSolveResult, anchor: StateAnchor,
            world: PhysicsWorldView, changed_cells: tuple[BlockPos, ...],
            ledger: InputApplicationLedger | None = None, *,
            current_scope: AsyncComputationScope, ground_mode: MovementMode | None = None) -> bool:
        if result.work_identity is None:
            self.unidentified_results += 1
            return False
        check = self._work.check(result.work_identity, self._clock(), current_scope=current_scope)
        if check is not WorkCheck.READY:
            if check is WorkCheck.EXPIRED:
                self._expire_delivered_result(result, movement_tick=anchor.movement_tick_id)
            else:
                self._record_admission(AsyncAdmissionDisposition.DISCARDED_LATE,
                    identity_matched=False, facts_valid=None,
                    result_identity=result.work_identity, reason=check.value,
                    movement_tick=anchor.movement_tick_id)
            return False
        if (result.connection_id != self._pending_connection
                or result.candidate_revision != self._candidate_revision):
            self._record_admission(AsyncAdmissionDisposition.DISCARDED_LATE,
                identity_matched=True, facts_valid=False, result_identity=result.work_identity,
                reason="motion_connection_or_revision_mismatch", movement_tick=anchor.movement_tick_id)
            return False
        connection = result.connection_id
        self._sample_solve_delivery(result, anchor, current_scope=current_scope)
        action_index = (
            self._pending_action_index
            if self._pending_action_index is not None
            else self.executor.action_index
        )
        preparation_anchor = anchor
        self._pending_connection = None
        self._pending_action_index = None
        self._pending_submitted_tick = None
        self._pending_job = None
        action = self.route.action_route.actions[action_index]
        proof = result.solve_result.proof
        if proof is not None and self._solve_basis_job is not None:
            changed = set(changed_cells)
            for position in proof.world_dependencies:
                before = self._solve_basis_job.world.cell(position)
                current = world.cell(position)
                if before.knowledge != current.knowledge or before.block != current.block:
                    changed.add(position)
            changed_cells = tuple(sorted(changed))
        negative_stale = (
            result.solve_result.status not in {
                SolveStatus.SOLVED, SolveStatus.INTERNAL_ERROR, SolveStatus.BUDGET_EXHAUSTED,
            }
            and self._negative_basis_changed(preparation_anchor, world)
        )
        if negative_stale and self._solve_basis_job is not None:
            # A fresh necessary-condition rejection is already a current proof.
            # Do not spend repeated solves while a pushed body is still settling.
            current_rejection = check_motion_entry(
                preparation_anchor, world, self._solve_basis_job.request,
            )
            if current_rejection is not None:
                result = replace(result, solve_result=current_rejection)
                negative_stale = False
        if negative_stale:
            prepared = GapPreparationResult(
                GapPreparationStatus.ADMISSION_REJECTED,
                solve_result=result.solve_result,
                reason="motion_negative_basis_changed", retryable=True,
            )
        else:
            prepared = prepare_planned_air_transition(
                self.route, action_index, preparation_anchor, world,
                candidate_revision=result.candidate_revision,
                intended_start_tick=preparation_anchor.movement_tick_id + 1,
                changed_cells=changed_cells,
                damage_budget=self.damage_budget,
                precomputed=result.solve_result,
                admitter=self._route_admitter,
                policies=self.air_transition_policies,
                input_ledger=ledger,
            )
        if (prepared.status is GapPreparationStatus.SOLVE_FAILED
                and result.solve_result.status is SolveStatus.NEEDS_STATE
                and self._solve_basis_job is not None
                and self._solve_basis_job.operation is MotionJobOperation.REVALIDATE
                and not gap_entry_heading_is_aligned(
                    preparation_anchor.physics_state.yaw_radians,
                    self._solve_basis_job.request.direction,
                )):
            # A look command can change the observed yaw while old commands
            # are revalidated. Re-enter the existing bounded alignment path;
            # a current velocity/pose rejection does not gain blanket retries.
            prepared = replace(prepared, retryable=True)
        if (prepared.status is GapPreparationStatus.READY
                and proof.execution_window.latest_start_tick
                    - (anchor.movement_tick_id + 1) < 1):
            # Only a new grant needs fresh slack. An already admitted action
            # keeps its original variants and is never re-anchored in flight.
            prepared = GapPreparationResult(
                GapPreparationStatus.REVALIDATION_REQUIRED,
                solve_result=result.solve_result,
                reason="new_motion_grant_has_no_start_slack", retryable=True,
            )
        if self._work.check(result.work_identity, self._clock(), current_scope=current_scope) is not WorkCheck.READY:
            self._expire_delivered_result(result, movement_tick=anchor.movement_tick_id)
            return False
        if not self._handle_motion_failure(
                prepared, result.solve_result, action_index, anchor, world,
                request=(None if self._solve_basis_job is None else self._solve_basis_job.request),
                connection=connection, candidate_revision=result.candidate_revision,
                negative_stale=negative_stale, ground_mode=ground_mode):
            return False
        if not self._apply_admitted_work(
                result.work_identity,
                current_scope=current_scope,
                install=lambda: self.executor.install_verified_motion(
                    prepared.candidate,
                ),
                retirement_cause="motion_proof_installed",
                reason=prepared.reason, movement_tick=anchor.movement_tick_id):
            self._expire_delivered_result(result, movement_tick=anchor.movement_tick_id)
            return False
        # Candidate installation precedes computation retirement. D102 use
        # records live in result_inbox, independently of this job lifecycle.
        self.last_failure_attempt_id = None
        self.last_failure_reason = ""
        return True

    def _no_solution_failure_kind(self, action_index, state, ground_mode):
        action = self.route.action_route.actions[action_index]
        window, _ = action_spec(action).route_entry_window(action)
        if window is None:
            return MotionTerminalFailureKind.NEEDS_STATE
        if (state.on_ground and ground_mode is not None
                and physics_fits_segment_entry(window, state, ground_mode)):
            return MotionTerminalFailureKind.NO_SOLUTION
        # Use a permitted entry state at the same position to test whether
        # settling the body can suffice or a new approach is needed.
        dx, dz = window.horizontal_approach_direction
        speed = window.minimum_speed_blocks_per_second / 20.
        settled = replace(state,
            velocity_blocks_per_tick=(speed * dx, state.velocity_blocks_per_tick[1], speed * dz),
            yaw_radians=math.atan2(-dx, dz) if window.required_yaw_radians is None
                        else window.required_yaw_radians,
            pose=min(window.allowed_poses))
        if physics_fits_segment_entry(window, settled, min(window.allowed_modes)):
            return MotionTerminalFailureKind.NEEDS_STATE
        return MotionTerminalFailureKind.BASIS_CHANGED

    def _handle_motion_failure(
            self, prepared: GapPreparationResult, solved: SolveResult | None,
            action_index: int, anchor: StateAnchor, world: PhysicsWorldView, *,
            request: AirTransitionSolveRequest | None, connection: str,
            candidate_revision: int, negative_stale: bool = False,
            synchronous: bool = False, ground_mode: MovementMode | None = None) -> bool:
        """Classify physical preparation failures after delivery checks finish."""
        solve_status = None if solved is None else solved.status
        if (not anchor.physics_state.on_ground and (
                (prepared.status is GapPreparationStatus.SOLVE_FAILED
                 and solve_status is SolveStatus.NEEDS_STATE)
                or (synchronous and action_index == self.executor.action_index
                    and self.executor.awaiting_verified_motion()))):
            # A grounded retry can leave its support while the calculation is
            # in flight. Its missing entry state is not a no-solution proof.
            if not synchronous:
                self._record_admission(AsyncAdmissionDisposition.RECOMPUTE,
                                       identity_matched=True, facts_valid=False,
                                       reason=prepared.reason, movement_tick=anchor.movement_tick_id)
                self._retire_work("airborne_entry_needs_state")
            self._end_entry_state_wait()
            if (action_index == self.executor.action_index
                    and not self.executor.current_verified_action_started()):
                self._reanchor_after_landing_action = action_index
            self.last_failure_reason = ""
            return False
        if (prepared.status is GapPreparationStatus.SOLVE_FAILED
                and solve_status is SolveStatus.NEEDS_STATE
                and (action_index == self.executor.action_index or synchronous)
                and request is not None
                and self._can_settle_entry(anchor, world, request)):
            # Keep one fixed wait across every retry of this action. The
            # existing local attempt chain below also bounds failed solves.
            if synchronous:
                self._entry_state_action_index = action_index
            self.retry_ledger.begin_wait(
                self._entry_state_wait_id(), f"motion-route/{self.route.route_id}",
                _ENTRY_STATE_WAIT_POLICY, anchor.movement_tick_id, self._clock(),
            )
            self._entry_state_request = request
            prepared = replace(prepared, retryable=True)
            if synchronous:
                self.last_failure_reason = ""
                return False
        if prepared.status is not GapPreparationStatus.READY:
            failure_kind = (
                MotionTerminalFailureKind.BASIS_CHANGED if negative_stale else {
                    SolveStatus.NEEDS_WORLD: MotionTerminalFailureKind.NEEDS_WORLD,
                    SolveStatus.NO_SOLUTION_WITHIN_SEARCH: MotionTerminalFailureKind.NO_SOLUTION,
                    SolveStatus.NEEDS_STATE: MotionTerminalFailureKind.NEEDS_STATE,
                }.get(solve_status)
            )
            if failure_kind is MotionTerminalFailureKind.NO_SOLUTION:
                failure_kind = self._no_solution_failure_kind(
                    action_index, anchor.physics_state, ground_mode)
            missing = (solved.missing_cells if solved is not None
                       and failure_kind is MotionTerminalFailureKind.NEEDS_WORLD else ())
            read_cells = () if solved is None or negative_stale else solved.read_cells
            if synchronous:
                # A tick probe is not a new attempt. The fixed entry wait
                # above is the only retry for a settleable entry; other
                # current failures use the existing route terminal exit.
                if (failure_kind is None and prepared.status in {
                        GapPreparationStatus.ADMISSION_REJECTED,
                        GapPreparationStatus.REVALIDATION_REQUIRED}):
                    failure_kind = MotionTerminalFailureKind.BASIS_CHANGED
                self.last_failure_reason = prepared.reason
                self._end_entry_state_wait()
                self._record_terminal_failure(failure_kind, action_index, missing, read_cells)
                self.executor.cancel()
                return False
            self._record_admission(
                (AsyncAdmissionDisposition.RECOMPUTE
                 if prepared.retryable else AsyncAdmissionDisposition.TERMINATED),
                identity_matched=True,
                facts_valid=False,
                reason=prepared.reason,
                movement_tick=anchor.movement_tick_id,
            )
            preparation_ticks = self._delivery_ticks
            self._retire_work("motion_result_rejected")
            self.last_failure_reason = prepared.reason
            if prepared.status is GapPreparationStatus.REVALIDATION_REQUIRED:
                attempt_id = f"{connection}/revalidate-{candidate_revision}"
                registration = self._record_local_failure(attempt_id)
                if registration.verdict is LocalAttemptVerdict.RETRY:
                    self._submit_action(
                        action_index, anchor, world,
                        revalidate_proof=(None if solved is None else solved.proof),
                        entry_prefix=tuple(MotionCommandTick(
                            MovementV1(), anchor.physics_state.yaw_radians,
                        ) for _ in range(preparation_ticks)),
                    )
                else:
                    self.last_failure_reason = f"motion_retry_exhausted:{prepared.reason}"
                    self._record_terminal_failure(failure_kind, action_index, missing, read_cells)
                    self.executor.cancel()
                return False
            if action_index > self.executor.action_index:
                # An anticipated entry can differ from the next observation.
                # Keep the still-valid ground segment and try again from the
                # next applied state instead of cancelling the whole route.
                # A typed stale-basis result only supersedes that prediction;
                # it is not evidence that the real entry has failed.  Current
                # entry rejections were recomputed above and cleared the flag.
                if negative_stale:
                    self.last_failure_reason = ""
                elif prepared.retryable:
                    registration = self._record_local_failure(
                        f"{connection}/prepare-{candidate_revision}"
                    )
                    if registration.verdict is not LocalAttemptVerdict.RETRY:
                        self.last_failure_reason = (
                            f"motion_retry_exhausted:{prepared.reason}"
                        )
                        self._record_terminal_failure(failure_kind, action_index, missing, read_cells)
                        self.executor.cancel()
                return False
            if prepared.retryable:
                attempt_id = (f"{connection}/candidate-"
                              f"{candidate_revision}/{prepared.reason}")
                registration = self._record_local_failure(attempt_id)
                if registration.verdict is not LocalAttemptVerdict.RETRY:
                    self.last_failure_reason = (
                        f"motion_retry_exhausted:{prepared.reason}"
                    )
                    self._record_terminal_failure(failure_kind, action_index, missing, read_cells)
                    self.executor.cancel()
            else:
                self._record_terminal_failure(failure_kind, action_index, missing, read_cells)
                self.executor.cancel()
            return False
        return True

    @property
    def terminal_failure(self) -> MotionTerminalFailure | None:
        return self._terminal_failure

    def _record_terminal_failure(self, kind, action_index: int,
                                 missing_cells: tuple[BlockPos, ...] = (),
                                 read_cells: tuple[BlockPos, ...] = ()) -> None:
        # This describes only the failure that ends this route.  It carries no
        # history about disturbances or recovery and grants no local retries.
        self._terminal_failure = (
            None if kind is None and not read_cells else MotionTerminalFailure(
                kind, action_index, tuple(sorted(set(missing_cells))), read_cells)
        )

    def _stopped_failure_decision(self, decision: ActionRouteDecision) -> ActionRouteDecision:
        failure = self._terminal_failure
        return replace(
            decision,
            state=(ActionRouteState.UNSUPPORTED if failure is None or failure.kind is None
                   else ActionRouteState.NEEDS_REPLAN),
            reason_code=f"motion_unsolvable:{self.last_failure_reason}",
            missing_cells=() if failure is None else failure.missing_cells,
        )

    def _negative_basis_changed(self, anchor, world) -> bool:
        job = self._solve_basis_job
        if job is None:
            return False  # Legacy direct preparation does not use background admission.
        old = job.anchor.physics_state
        current = anchor.physics_state
        if replace(old, movement_tick_id=current.movement_tick_id) != current:
            return True
        if (job.anchor.health_points, job.anchor.absorption_points,
                job.anchor.ruleset_id, job.anchor.input_projection_version) != (
                anchor.health_points, anchor.absorption_points,
                anchor.ruleset_id, anchor.input_projection_version):
            return True
        bounds = _gap_physics_bounds(job.world, job.anchor, job.request)
        for x in range(bounds.min_x, bounds.max_x + 1):
            for y in range(bounds.min_y, bounds.max_y + 1):
                for z in range(bounds.min_z, bounds.max_z + 1):
                    position = (x, y, z)
                    old_cell = job.world.cell(position)
                    cell = world.cell(position)
                    if old_cell.knowledge != cell.knowledge or old_cell.block != cell.block:
                        return True
        return False

    def _expire_delivered_result(self, result, *, movement_tick: int | None = None) -> None:
        self._record_admission(
            AsyncAdmissionDisposition.RECOMPUTE,
            identity_matched=True, facts_valid=None,
            reason="motion_solver_request_expired", movement_tick=movement_tick,
        )
        attempt_id = f"{result.connection_id}/candidate-{result.candidate_revision}/solver-request-expired"
        self._retire_work("motion_solver_request_expired")
        registration = self._record_local_failure(attempt_id)
        self.last_failure_reason = ""
        if registration.verdict is not LocalAttemptVerdict.RETRY:
            self.last_failure_reason = "motion_solver_retry_exhausted"
            self.executor.cancel()

    def _submit_action(
            self, index: int, anchor: StateAnchor,
            world: PhysicsWorldView, *,
            revalidate_proof: VerifiedMotionResult | None = None,
            entry_prefix: tuple[MotionCommandTick, ...] | None = None,
            registration_failure_reason: str = "motion_inbox_capacity_exhausted") -> None:
        if not action_spec(self.route.action_route.actions[index]).needs_background_solving:
            # Recovery uses this common entry too; synchronous actions never
            # acquire a background job, prefix, revalidation or delivery wait.
            return
        if self.executor.state in {
                ActionRouteState.CANCELLING, ActionRouteState.CANCELLED}:
            # Safe shutdown still owns the body. Do not start more work or
            # erase the failure that initiated it.
            return
        if entry_prefix is None:
            # The existing one-tick waiting input is part of the prediction,
            # rather than silently consuming the first action's delay variant.
            entry_prefix = tuple(MotionCommandTick(
                MovementV1(), anchor.physics_state.yaw_radians,
            ) for _ in range(self._delivery_ticks))
        connection = self._connection_id(index)
        if (self._work_identity is not None
                and self._pending_connection == connection
                and self._pending_action_index == index):
            self._flush_pending_job()
            return
        if self._work_identity is not None:
            self._retire_work("motion_work_superseded")
        action = self.route.action_route.actions[index]
        window = CandidateExecutionWindow(
            anchor.movement_tick_id + len(entry_prefix) + 1,
            anchor.movement_tick_id + len(entry_prefix) + maximum_start_ticks(action_spec(action).solve_kind),
        )
        request, reason = _planned_air_transition_request(
            self.route, index, anchor, window, self.damage_budget,
            self.air_transition_policies,
        )
        if request is None:
            self.last_failure_reason = reason
            self.executor.cancel()
            return
        self._candidate_revision += 1
        now = self._clock()
        identity = AsyncWorkIdentity(
            self.computation_scope,
            self._owner_instance_id,
            AsyncWorkKind.MOTION_SOLVE,
            connection,
            self._candidate_revision,
        )
        window = AsyncWorkWindow(
            anchor.movement_tick_id,
            now,
            now + _MOTION_SOLVE_LIMIT_NS,
        )
        self._work.begin(identity, window)
        self._remember_work_window(self._work_identity, self._work_window)
        if self._inbox_wait_exhausted(index, anchor):
            return
        inbox_registration = self.result_inbox.register(self._work_identity)
        if inbox_registration is MotionInboxRegistration.UNFINISHED_FULL:
            # One action owns a fixed deadline, even if its proposed prefix
            # changes or another registration briefly succeeds in between.
            self.retry_ledger.begin_wait(
                self._inbox_wait_id(index), self._inbox_wait_owner(),
                _MOTION_INBOX_WAIT_POLICY, anchor.movement_tick_id, now,
            )
            self.last_failure_reason = "motion_inbox_wait"
            self._retire_work(self.last_failure_reason)
            return
        if not inbox_registration:
            self.last_failure_reason = registration_failure_reason
            self._retire_work(self.last_failure_reason)
            registration = self._record_local_failure(
                f"{connection}/candidate-{self._candidate_revision}/inbox-capacity"
            )
            # Retired requests keep their slots until real completion. Let the
            # executor continue safely and retry next tick within its existing
            # local failure budget; no new recovery allowance is created.
            if registration.verdict is not LocalAttemptVerdict.RETRY:
                self.executor.cancel()
            return
        solve_world = _gap_physics_snapshot(world, anchor, request)
        self._pending_job = GapMotionSolveJob(
            connection, self._candidate_revision, anchor, solve_world, request,
            self._work_identity,
            operation=(MotionJobOperation.SOLVE if revalidate_proof is None
                       else MotionJobOperation.REVALIDATE),
            proof=revalidate_proof, entry_prefix=entry_prefix,
        )
        self._solve_basis_job = self._pending_job
        self._pending_connection = connection
        self._pending_action_index = index
        self._pending_submitted_tick = anchor.movement_tick_id
        submitted = self.worker.submit(self._pending_job)
        if submitted:
            self.result_inbox.mark_submitted(self._pending_job.work_identity,
                job_anchor_movement_tick=self._pending_job.anchor.movement_tick_id)
            self._pending_job = None
            self.last_failure_reason = ""
        else:
            self.last_failure_reason = "motion_solver_backpressure"
        if revalidate_proof is not None:
            from mc2p.motion_nav.fixed_route import GroundHandoffTarget
            self.executor.prepare_ground_handoff(GroundHandoffTarget(
                anchor.physics_state.position, anchor.movement_tick_id + 1,
                tuple(command.movement for command in entry_prefix),
                anchor.movement_tick_id + _MOTION_SOLVE_LIMIT_TICKS,
                movement_yaws_radians=tuple(command.required_movement_yaw_radians
                                           for command in entry_prefix),
                mode=MovementMode.WALK,
            ))

    def _flush_pending_job(self) -> None:
        if self._pending_job is None:
            return
        if self.worker.submit(self._pending_job):
            self.result_inbox.mark_submitted(self._pending_job.work_identity,
                job_anchor_movement_tick=self._pending_job.anchor.movement_tick_id)
            self._pending_job = None
            self.last_failure_reason = ""

    def _submit_current(
            self, anchor: StateAnchor, world: PhysicsWorldView) -> None:
        self._submit_action(self.executor.action_index, anchor, world)

    def _work_expired(self, anchor: StateAnchor) -> bool:
        window = self._work_window
        if window is None:
            return (
                self._pending_connection is not None
                and self._pending_submitted_tick is not None
                and anchor.movement_tick_id
                    > self._pending_submitted_tick + _MOTION_SOLVE_LIMIT_TICKS
            )
        expired = (
            window.expired(self._clock())
            or anchor.movement_tick_id
                > window.started_movement_tick + _MOTION_SOLVE_LIMIT_TICKS
        )
        return expired


    def _retire_work(self, _cause: str) -> None:
        if self._solve_basis_job is not None:
            self.result_inbox.record_solve_request_context(self._solve_basis_job)
        self.executor.prepare_ground_handoff(None)
        identity = self._work_identity
        if identity is not None:
            # Ends computation only; body proof uses need ledger/handoff and
            # supervisor release evidence, even when this scope is obsolete.
            self.result_inbox.retire(identity)
            self._work.finish(identity, _cause, self._clock())
        self._pending_job = None
        self._pending_connection = None
        self._pending_action_index = None
        self._pending_submitted_tick = None
        self._solve_basis_job = None

    def _record_admission(
        self,
        disposition: AsyncAdmissionDisposition,
        *,
        identity_matched: bool,
        facts_valid: bool | None,
        result_identity: AsyncWorkIdentity | None = None,
        accepted_ns: int | None = None,
        reason: str = "",
        movement_tick: int | None = None,
    ) -> None:
        identity = result_identity or self._work_identity
        if identity is None:
            self.unidentified_results += 1
            return
        window = self._known_work_windows.get(identity)
        deadline = 0 if window is None else window.deadline_monotonic_ns
        record = AsyncAdmissionRecord(
            identity,
            self._clock() if accepted_ns is None else accepted_ns,
            deadline,
            identity_matched,
            facts_valid,
            disposition,
        )
        self.last_admission = record
        if len(self._admission_records) >= 64:
            del self._admission_records[0]
        self._admission_records.append(record)
        job = self._solve_basis_job
        if job is not None and job.work_identity != identity:
            job = None
        self.result_inbox.record_solve_admission(identity,
            movement_tick=movement_tick, disposition=disposition.value, reason=reason,
            request=None if job is None else job.request,
            entry_prefix_length=None if job is None else len(job.entry_prefix))

    def _apply_admitted_work(
            self, identity: AsyncWorkIdentity, *,
            current_scope: AsyncComputationScope, install,
            retirement_cause: str, reason: str = "",
            movement_tick: int | None = None) -> bool:
        """Apply one current result through the lifecycle before installation."""
        accepted_ns = self._clock()
        if not self._work.try_apply(
                identity, accepted_ns, current_scope=current_scope):
            return False
        install()
        self._record_admission(
            AsyncAdmissionDisposition.APPLIED,
            identity_matched=True,
            facts_valid=True,
            accepted_ns=accepted_ns,
            reason=reason, movement_tick=movement_tick,
        )
        self._retire_work(retirement_cause)
        return True

    def _remember_work_window(
        self,
        identity: AsyncWorkIdentity,
        window: AsyncWorkWindow,
    ) -> None:
        if len(self._known_work_windows) >= 64 and identity not in self._known_work_windows:
            del self._known_work_windows[next(iter(self._known_work_windows))]
        self._known_work_windows[identity] = window

    def _align_current_gap_entry(
            self, decision: ActionRouteDecision,
            anchor: StateAnchor, *, action_index: int | None = None) -> ActionRouteDecision | None:
        index = self.executor.action_index if action_index is None else action_index
        actions = self.route.action_route.actions
        if not 0 <= index < len(actions):
            return None
        action = actions[index]
        if _air_action_kind(action) is None:
            return None
        direction = _air_action_direction(action)
        if (direction is None or gap_entry_heading_is_aligned(
                anchor.physics_state.yaw_radians, direction)):
            return None
        delta_degrees = math.degrees(gap_entry_heading_delta_radians(
            anchor.physics_state.yaw_radians, direction,
        ))
        bounded_delta = max(
            -MAX_ENTRY_ALIGNMENT_DEGREES_PER_TICK,
            min(MAX_ENTRY_ALIGNMENT_DEGREES_PER_TICK, delta_degrees),
        )
        return replace(
            decision,
            movement=MovementV1(),
            look=LookV1(bounded_delta, 0.0),
            input_lease_ticks=1,
            reason_code="aligning_verified_motion_heading",
            submit_input=True,
            verified_command_index=None,
            expected_movement_tick=None,
            latest_movement_tick=None,
        )

    def _upcoming_gap_index(self) -> int | None:
        index = self.executor.action_index
        actions = self.route.action_route.actions
        if (not 0 <= index < len(actions)
                or not action_spec(actions[index]).allows_successor_prewarm
                or index + 1 >= len(actions)
                or not action_spec(actions[index + 1]).needs_background_solving
                or self.executor.has_verified_motion(index + 1)
                or self.executor.hold_strict_start):
            return None
        return index + 1

    def _prepare_upcoming_from_applied_state(
            self, decision: ActionRouteDecision, anchor: StateAnchor,
            world: PhysicsWorldView, *, require_landing_sight: bool = False) -> None:
        action_index = self._upcoming_gap_index()
        if action_index is None:
            # A future airborne exit is not a real observation or a start grant.
            # Strict successors are prepared from their actual observed entry.
            return
        upcoming = self.route.action_route.actions[action_index]
        entry = action_spec(upcoming).entry_observation(
            upcoming, EntryObservationContext(None, require_landing_sight))
        if entry is not None and entry.needs_acquisition_before_solve:
            # A multi-block drop needs fresh lower-volume evidence at its
            # actual entry.  Solving it while the preceding segment is still
            # moving would allow an already-installed proof to bypass that
            # action-boundary check.
            return
        if not decision.submit_input or decision.look is not None:
            return
        action = upcoming
        assert _air_action_kind(action) is not None
        sx, sy, sz = action_spec(action).solve_geometry(action, anchor).start
        state = anchor.physics_state
        speed = math.hypot(state.velocity_blocks_per_tick[0], state.velocity_blocks_per_tick[2])
        # This moving prewarm prefix has at most five ticks / 250 ms (the job
        # limit). Each real tick still passes arbitration, and the ledger must match it.
        if math.hypot(state.position[0] - sx, state.position[2] - sz) > max(.20, speed * 5 + .20):
            return
        prefix = []
        selected = None
        kind = _air_action_kind(upcoming)
        policy = self.air_transition_policies[kind]
        minimum_prefix = max(self._delivery_ticks, minimum_prewarm_prefix_ticks(kind))
        for _ in range(5):
            command = MotionCommandTick(decision.movement, anchor.physics_state.yaw_radians)
            projected = project_movement_command(
                state, command.movement, movement_yaw_radians=command.required_movement_yaw_radians,
            )
            if projected.status is not ProjectionStatus.READY or projected.tick_input is None:
                break
            calculated = step(state, projected.tick_input, world, JAVA_1_21_RULESET)
            if calculated.status is not CalculationStatus.OK or calculated.next_state is None:
                break
            state = calculated.next_state
            if not state.on_ground or state.horizontal_collision:
                break
            prefix.append(command)
            px, py, pz = state.position
            if (math.hypot(px - sx, pz - sz) <= .20 and abs(py - sy) <= .10
                    and math.hypot(state.velocity_blocks_per_tick[0],
                                   state.velocity_blocks_per_tick[2]) * 20
                        <= policy.maximum_entry_speed_blocks_per_second):
                selected = (tuple(prefix), state.position)
                # Leave enough prefix ticks for the background solve result to arrive.
                # If none has that margin, keep the last eligible state as before.
                if len(prefix) >= minimum_prefix:
                    break
        if selected is not None:
            commands, position = selected
            self._submit_action(action_index, anchor, world, entry_prefix=commands)
            if self._pending_connection is not None:
                # The local controller still checks support, collisions and its
                # release tail each tick. This avoids steering back to the old
                # graph centre while the conditional entry is being prepared.
                from mc2p.motion_nav.fixed_route import GroundHandoffTarget
                self.executor.prepare_ground_handoff(GroundHandoffTarget(
                    position, anchor.movement_tick_id + 1,
                    tuple(command.movement for command in commands),
                    anchor.movement_tick_id + _MOTION_SOLVE_LIMIT_TICKS,
                    movement_yaws_radians=tuple(command.required_movement_yaw_radians
                                                for command in commands),
                    mode=(self.route.action_route.actions[self.executor.action_index].transition.mode
                          if self.route.action_route.actions[self.executor.action_index].transition is not None
                          else MovementMode.WALK),
                ))

    def _recovery_tick(self, frame: NavigationFrame, anchor: StateAnchor,
                       remaining_damage_points: float):
        """Choose this tick's input without changing recovery or release state."""
        if frame.body.health_points is None:
            return MovementV1(), None
        movement, yaw, _ = recovery_tick_input(
            anchor.physics_state, frame.world,
            remaining_damage_points=remaining_damage_points,
            current_health_points=frame.body.health_points,
            preferred_supports=recovery_route_supports(
                self.route.action_route, self.executor.action_index, frame.world),
        )
        look = None
        if yaw is not None:
            delta = math.atan2(math.sin(yaw - frame.body.yaw_radians),
                               math.cos(yaw - frame.body.yaw_radians))
            look = LookV1(math.degrees(delta), 0.)
        return movement, look

    def decide(
            self, frame: NavigationFrame, anchor: StateAnchor,
            ledger: InputApplicationLedger, world: PhysicsWorldView, *,
            changed_cells: tuple[BlockPos, ...],
            current_scope: AsyncComputationScope,
            input_confirmed: bool = True,
            movement_yaw_radians: float | None = None,
            allow_grounded_reprepare: bool = True,
            result_poll_sequence: int | None = None,
            remaining_damage_points: float | None = None) -> ActionRouteDecision:
        if (type(frame) is not NavigationFrame
                or type(current_scope) is not AsyncComputationScope
                or type(anchor) is not StateAnchor
                or type(ledger) is not InputApplicationLedger
                or type(world) is not PhysicsWorldView
                or type(changed_cells) is not tuple
                or type(allow_grounded_reprepare) is not bool
                or (result_poll_sequence is not None
                    and (type(result_poll_sequence) is not int
                         or result_poll_sequence < 0))):
            raise ContractViolation("motion route decision requires current typed state")
        if remaining_damage_points is None:
            remaining_damage_points = max(
                0., self.damage_budget.maximum_expected_damage_points
                - self.executor.completed_movement_damage_points)
        installed = False
        worker_available = True
        future_work = (self._pending_action_index is not None
                       and self._pending_action_index > self.executor.action_index)
        self._sync_local_attempt_chain()
        if self.executor.current_verified_action_started():
            self._end_entry_state_wait()
            self._end_inbox_wait(self.executor.action_index)
        if (self._entry_state_request is not None
                and self.retry_ledger.check_wait(
                    self._entry_state_wait_id(), anchor.movement_tick_id, self._clock(),
                ) is not WaitVerdict.WAITING):
            waiting_action_index = (
                self.executor.action_index if self._entry_state_action_index is None
                else self._entry_state_action_index)
            self._end_entry_state_wait()
            self._retire_work("motion_entry_state_wait_exhausted")
            self.last_failure_reason = "needs_state"
            self._record_terminal_failure(
                MotionTerminalFailureKind.NEEDS_STATE, waiting_action_index)
            self.executor.cancel()
        starting_action_index = self.executor.action_index
        if current_scope != self.computation_scope:
            # Invalidation removes calculation eligibility only. cancel()
            # keeps the executor responsible for in-flight inputs and landing.
            self._retire_work("motion_scope_invalidated")
            self.last_failure_reason = "motion_scope_invalidated"
            if (not future_work
                    and not self.executor.current_verified_action_started()):
                self.executor.cancel()
            worker_available = False
        elif (any(action_spec(action).needs_background_solving
                  for action in self.route.action_route.actions)
              and not self.worker.is_alive()):
            worker_available = False
            self._retire_work("motion_solver_worker_died")
            self.last_failure_reason = "motion_solver_worker_died"
            if (not future_work
                    and not self.executor.current_verified_action_started()):
                self.executor.cancel()
        elif self._work_expired(anchor):
            expired_connection = self._pending_connection
            expired_action_index = (
                self._pending_action_index
                if self._pending_action_index is not None
                else self.executor.action_index
            )
            expired_revision = self._candidate_revision
            self._retire_work("motion_solver_request_expired")
            assert expired_connection is not None
            attempt_id = (
                f"{expired_connection}/candidate-{expired_revision}/"
                "solver-request-expired"
            )
            registration = self._record_local_failure(attempt_id)
            if registration.verdict is LocalAttemptVerdict.RETRY:
                self.last_failure_reason = ""
                if (registration.first_seen
                        and expired_action_index == self.executor.action_index):
                    self._submit_action(
                        expired_action_index, anchor, world,
                        registration_failure_reason="motion_solver_request_expired",
                    )
            else:
                self.last_failure_reason = "motion_solver_retry_exhausted"
                self.executor.cancel()
        elif self._pending_job is not None:
            self._flush_pending_job()
        available_results = ()
        discarded = () if self.worker is None else self.result_inbox.drain_once(
            self.worker,
            (frame.body.sequence_id if result_poll_sequence is None
             else result_poll_sequence),
        )
        for result in discarded:
            if result.work_identity in self._known_work_windows:
                self._record_admission(
                    AsyncAdmissionDisposition.DISCARDED_LATE,
                    identity_matched=False, facts_valid=None,
                    result_identity=result.work_identity,
                    reason="retired_motion_result", movement_tick=anchor.movement_tick_id,
                )
        if self._work_identity is not None:
            result = self.result_inbox.peek(self._work_identity)
            if result is not None:
                self._sample_solve_delivery(result, anchor, current_scope=current_scope)
            proof = None if result is None else result.solve_result.proof
            if proof is None or anchor.movement_tick_id + 1 >= proof.execution_window.earliest_start_tick:
                available_results = self.result_inbox.take(self._work_identity)
        for result in available_results:
            installed = self._accept_result(
                result, anchor, world, changed_cells, ledger,
                current_scope=current_scope, ground_mode=observed_ground_mode(frame.body),
            ) or installed
        if (not frame.body.is_on_ground
                and self.executor.state is ActionRouteState.INPUT_LOST
                and self.executor.active_verified_entry_state() is not None
                and self.executor.retain_landing_after_verified_input_loss(anchor)):
            # Ground recovery can lose its support before a fresh solve.
            # Keep the same landing owner and reanchor after the real landing.
            self._reanchor_after_landing_action = self.executor.action_index
        if (input_confirmed
                and current_scope == self.computation_scope
                and self.executor.state in {ActionRouteState.RUNNING, ActionRouteState.BLOCKED}):
            installed = self._check_sync_takeoff(
                frame, anchor, world, changed_cells, ledger) or installed
        if self._reanchor_after_landing_action == self.executor.action_index:
            if frame.body.is_on_ground:
                # Cancel only the obsolete route, after real landing. The
                # existing session recovery path verifies release and plans
                # from this observation instead of the old departure surface.
                self._reanchor_after_landing_action = None
                self.executor.cancel()
                decision = self.executor.decide(
                    frame, state_anchor=anchor, input_ledger=ledger,
                    remaining_damage_points=remaining_damage_points)
                return replace(decision, state=ActionRouteState.NEEDS_REPLAN,
                               reason_code="landed_entry_requires_reanchor")
            decision = self.executor.decide(
                frame, state_anchor=anchor, input_ledger=ledger,
                remaining_damage_points=remaining_damage_points)
            recovery_movement, recovery_look = self._recovery_tick(
                frame, anchor, remaining_damage_points)
            return replace(decision, movement=recovery_movement, look=recovery_look,
                           submit_input=True, input_lease_ticks=1,
                           requires_verified_motion=False,
                           body_phase=BodyControlPhase.ENTRY_RECOVERY,
                           reason_code="airborne_entry_waiting_for_landing")
        entry_ready = self.executor.current_verified_motion_can_start(anchor)
        if entry_ready is False:
            attempt_id = (
                f"{self._connection_id(self.executor.action_index)}:"
                f"entry-reanchor:{self._candidate_revision}"
            )
            registration = self._record_local_failure(attempt_id)
            self.last_failure_reason = "verified_entry_changed_before_submission"
            if registration.verdict is not LocalAttemptVerdict.RETRY:
                self._record_terminal_failure(
                    MotionTerminalFailureKind.NEEDS_STATE, self.executor.action_index)
                self.executor.cancel()
            else:
                self.executor.discard_unstarted_verified_motion()
                self._submit_current(anchor, world)
        decision = self.executor.decide(
            frame, input_confirmed=input_confirmed,
            state_anchor=anchor, input_ledger=ledger,
            movement_yaw_radians=movement_yaw_radians,
            remaining_damage_points=remaining_damage_points,
        )
        if (input_confirmed
                and current_scope == self.computation_scope
                and self.executor.action_index != starting_action_index
                and decision.requires_verified_motion
                and self.executor.awaiting_verified_motion()
                and action_spec(self.route.action_route.actions[self.executor.action_index]).solve_timing
                    is SolveTiming.SYNC_TAKEOFF):
            if self._check_sync_takeoff(frame, anchor, world, changed_cells, ledger):
                installed = True
                decision = self.executor.decide(
                    frame, input_confirmed=input_confirmed,
                    state_anchor=anchor, input_ledger=ledger,
                    movement_yaw_radians=movement_yaw_radians,
                    remaining_damage_points=remaining_damage_points,
                )
        if (input_confirmed
                and current_scope == self.computation_scope
                and self._sync_takeoff_last_check is not None):
            self._handle_sync_takeoff_failure(
                self._sync_takeoff_last_check, frame, anchor, world, ledger)
            if self.executor.state in {ActionRouteState.CANCELLING, ActionRouteState.CANCELLED}:
                # The Walk controller already consumed this observation.
                # Keep its proved brake and let the next frame stop it.
                decision = replace(decision, state=self.executor.state)
        self._sync_local_attempt_chain()
        if decision.state is not ActionRouteState.RUNNING:
            self._end_entry_state_wait()
        if decision.state in {
                ActionRouteState.CANCELLING, ActionRouteState.CANCELLED,
                ActionRouteState.COMPLETE, ActionRouteState.FAILED,
                ActionRouteState.BLOCKED, ActionRouteState.UNSUPPORTED}:
            # Computation and its waits end with the action route; the
            # executor retains any remaining physical shutdown responsibility.
            self.cancel_work("motion_route_terminated")
            worker_available = False
        if (self._entry_state_request is not None
                and decision.state is ActionRouteState.RUNNING
                and (decision.requires_verified_motion or self._entry_state_action_index is not None)
                and self._pending_connection is None):
            rejection = check_motion_entry(anchor, world, self._entry_state_request)
            if (rejection is not None and rejection.status is SolveStatus.NEEDS_STATE
                    and self._can_settle_entry(anchor, world, self._entry_state_request)):
                alignment = self._align_current_gap_entry(
                    decision, anchor, action_index=self._entry_state_action_index)
                return replace(
                    alignment or decision, movement=MovementV1(),
                    input_lease_ticks=1, submit_input=True,
                    body_phase=BodyControlPhase.ENTRY_RECOVERY,
                    reason_code="settling_verified_motion_entry",
                    verified_command_index=None, expected_movement_tick=None,
                    latest_movement_tick=None,
                )
        if (decision.ground_handoff_disposition is GroundHandoffDisposition.REJECTED
                and self._solve_basis_job is not None
                and self._solve_basis_job.entry_prefix):
            # The controller refused the exact projected prefix. Its result
            # cannot authorize that unrealized entry, even if it arrives later.
            self._retire_work("ground_preparation_input_rejected")
        grounded_recovery = (
            allow_grounded_reprepare
            and decision.state is ActionRouteState.INPUT_LOST
            and frame.body.is_on_ground
        )
        if not grounded_recovery:
            self._end_grounded_recovery_wait()
        if grounded_recovery:
            entry_state = self.executor.active_verified_entry_state()
            if (entry_state is not None
                    and abs(anchor.physics_state.position[1] - entry_state.position[1]) >= 1.0e-7):
                # A lost proof can land on another level. The old departure
                # surface is no longer a grounded recovery target; use the
                # same route handoff as airborne_entry_needs_state after landing.
                self._end_grounded_recovery_wait()
                self.executor.cancel()
                decision = self.executor.decide(
                    frame, state_anchor=anchor, input_ledger=ledger,
                    remaining_damage_points=remaining_damage_points)
                return replace(decision, state=ActionRouteState.NEEDS_REPLAN,
                               reason_code="landed_entry_requires_reanchor")
            if entry_state is not None:
                connection_status = self._grounded_entry_connection_status(
                    frame.world, frame.body.body_box,
                    entry_state.position[0] - anchor.physics_state.position[0],
                    entry_state.position[2] - anchor.physics_state.position[2])
                if connection_status is not QueryStatus.FEASIBLE:
                    self._end_grounded_recovery_wait()
                    self.executor.cancel()
                    decision = self.executor.decide(
                        frame, state_anchor=anchor, input_ledger=ledger,
                        remaining_damage_points=remaining_damage_points)
                    return replace(decision, state=ActionRouteState.NEEDS_REPLAN,
                        reason_code=("grounded_entry_unconnected_requires_reanchor:"
                                     f"{connection_status.name.lower()}"))
            wait_id = (
                f"grounded-entry-recovery:"
                f"{self._connection_id(self.executor.action_index)}"
            )
            if self._grounded_recovery_wait_id != wait_id:
                self._end_grounded_recovery_wait()
                self.retry_ledger.begin_wait(
                    wait_id, f"motion-route/{self.route.route_id}",
                    _GROUNDED_ENTRY_RECOVERY_POLICY,
                    anchor.movement_tick_id,
                    frame.body.stamp.received_monotonic_ns,
                )
                self._grounded_recovery_wait_id = wait_id
            wait_status = self.retry_ledger.check_wait(
                wait_id, anchor.movement_tick_id,
                frame.body.stamp.received_monotonic_ns,
            )
            if wait_status is not WaitVerdict.WAITING:
                self._end_grounded_recovery_wait()
                self.last_failure_reason = (
                    "grounded_verified_entry_recovery_exhausted"
                )
                return replace(
                    decision,
                    reason_code=self.last_failure_reason,
                )
            attempt_id = (
                f"{self._connection_id(self.executor.action_index)}:"
                f"grounded-input-reanchor:{self._candidate_revision}"
            )
            self.last_failure_attempt_id = attempt_id
            self.last_failure_reason = decision.reason_code
            horizontal_speed = math.hypot(
                anchor.physics_state.velocity_blocks_per_tick[0],
                anchor.physics_state.velocity_blocks_per_tick[2],
            )
            stopped_on_entry_support = (
                entry_state is not None
                and abs(anchor.physics_state.position[1] - entry_state.position[1]) < 1.0e-7
                and horizontal_speed <= .01
                and ground_entry_rest_tail(frame, anchor.physics_state).completed
            )
            recovery_movement = (
                None if entry_state is None or stopped_on_entry_support else
                verified_ground_target_movement(
                    frame, anchor.physics_state, entry_state.position,
                )
            )
            if recovery_movement is None and entry_state is None:
                recovery_movement = verified_ground_recovery_movement(
                    frame, anchor.physics_state,
                )
            if recovery_movement is not None:
                return replace(
                    decision,
                    state=ActionRouteState.RUNNING,
                    movement=recovery_movement,
                    look=None,
                    input_lease_ticks=1,
                    reason_code="recovering_grounded_verified_entry",
                    body_phase=BodyControlPhase.ENTRY_RECOVERY,
                    submit_input=True,
                    verified_command_index=None,
                    expected_movement_tick=None,
                    latest_movement_tick=None,
                    requires_verified_motion=True,
                )
            neutral_ground = neutral_ground_next_tick(frame, anchor.physics_state)
            if (horizontal_speed > .01 and not neutral_ground.completed
                    and self.executor
                        .retain_landing_after_verified_input_loss(anchor)):
                recovery_movement, recovery_look = self._recovery_tick(
                    frame, anchor, remaining_damage_points)
                return replace(
                    decision,
                    state=ActionRouteState.CANCELLING,
                    movement=recovery_movement,
                    look=recovery_look,
                    input_lease_ticks=1,
                    reason_code="retain_landing_after_grounded_input_loss",
                    body_phase=BodyControlPhase.ENTRY_RECOVERY,
                    submit_input=True,
                    verified_command_index=None,
                    expected_movement_tick=None,
                    latest_movement_tick=None,
                    requires_verified_motion=True,
                )
            if (horizontal_speed > .01
                    and sneak_ground_settling(frame, anchor.physics_state).completed):
                recovery_movement, recovery_look = self._recovery_tick(
                    frame, anchor, remaining_damage_points)
                return replace(
                    decision,
                    state=ActionRouteState.RUNNING,
                    movement=recovery_movement,
                    look=recovery_look,
                    input_lease_ticks=1,
                    reason_code="settling_grounded_verified_entry",
                    body_phase=BodyControlPhase.ENTRY_RECOVERY,
                    submit_input=True,
                    verified_command_index=None,
                    expected_movement_tick=None,
                    latest_movement_tick=None,
                    requires_verified_motion=True,
                )
            if frame.body.is_sneaking or frame.body.pose == "crouching":
                recovery_movement, recovery_look = self._recovery_tick(
                    frame, anchor, remaining_damage_points)
                return replace(
                    decision,
                    state=ActionRouteState.RUNNING,
                    movement=recovery_movement,
                    look=recovery_look,
                    input_lease_ticks=1,
                    reason_code="releasing_grounded_verified_entry",
                    body_phase=BodyControlPhase.ENTRY_RECOVERY,
                    submit_input=True,
                    verified_command_index=None,
                    expected_movement_tick=None,
                    latest_movement_tick=None,
                    requires_verified_motion=True,
                )
            if self.executor.reprepare_grounded_verified_motion(frame):
                if (action_spec(self.route.action_route.actions[self.executor.action_index]).solve_timing
                        is SolveTiming.SYNC_TAKEOFF):
                    self._end_grounded_recovery_wait()
                    self._sync_takeoff_last_check = None
                    if self._check_sync_takeoff(frame, anchor, world, changed_cells, ledger):
                        return self.executor.decide(
                            frame, input_confirmed=input_confirmed,
                            state_anchor=anchor, input_ledger=ledger,
                            movement_yaw_radians=movement_yaw_radians,
                            remaining_damage_points=remaining_damage_points)
                    if self.executor.state in {ActionRouteState.CANCELLING, ActionRouteState.CANCELLED}:
                        stopped = self.executor.decide(
                            frame, state_anchor=anchor, input_ledger=ledger,
                            remaining_damage_points=remaining_damage_points)
                        if stopped.state is ActionRouteState.CANCELLED:
                            return self._stopped_failure_decision(stopped)
                        return stopped
                else:
                    self._submit_current(anchor, world)
                return replace(
                    decision,
                    state=ActionRouteState.RUNNING,
                    movement=MovementV1(),
                    look=None,
                    input_lease_ticks=1,
                    reason_code="repreparing_grounded_verified_motion",
                    body_phase=BodyControlPhase.STRICT_PREPARATION,
                    submit_input=True,
                    verified_command_index=None,
                    expected_movement_tick=None,
                    latest_movement_tick=None,
                    requires_verified_motion=True,
                )
        if (decision.requires_verified_motion
                and self._pending_connection is None and not installed
                and worker_available):
            current = self.route.action_route.actions[
                self.executor.action_index
            ]
            entry = action_spec(current).entry_observation(
                current, EntryObservationContext(None, self._require_landing_sight))
            if (self.executor.action_index != starting_action_index
                    and entry is not None and entry.needs_acquisition_before_solve):
                # The executor crossed the action boundary in this call.
                # Give the session one frame to run the immediate landing
                # evidence check before any proof is solved or installed.
                return decision
            alignment = self._align_current_gap_entry(decision, anchor)
            if alignment is not None:
                return alignment
            self._submit_current(anchor, world)
        elif (self._pending_connection is None and not installed
              and worker_available):
            self._prepare_upcoming_from_applied_state(
                decision, anchor, world,
                require_landing_sight=self._require_landing_sight,
            )
        if (self.last_failure_reason
                and decision.state is ActionRouteState.CANCELLED):
            # Cancelling is the executor's safe physical shutdown mechanism;
            # it is not the task result when the solver could not construct a
            # legal action.  Preserve the concrete failure for the session and
            # its parent instead of reporting a user cancellation.
            return self._stopped_failure_decision(decision)
        if (self._pending_action_index == self.executor.action_index
                and self._solve_basis_job is not None
                and self._solve_basis_job.entry_prefix
                and decision.state is ActionRouteState.RUNNING
                and decision.requires_verified_motion
                and not decision.submit_input):
            # The existing route owner submits preparation through the normal
            # arbiter/ledger. It is not a strict command or a risk commitment.
            source_tick = self._solve_basis_job.anchor.movement_tick_id
            offset = anchor.movement_tick_id - source_tick
            prefix = self._solve_basis_job.entry_prefix
            if 0 <= offset < len(prefix):
                movement = prefix[offset].movement
                if (decision.look is None
                        and prewarm_ground_tick(frame, anchor.physics_state, movement).completed):
                    return replace(
                        decision, movement=movement, input_lease_ticks=1,
                        submit_input=True,
                        body_phase=BodyControlPhase.STRICT_PREPARATION,
                    )
        return decision
