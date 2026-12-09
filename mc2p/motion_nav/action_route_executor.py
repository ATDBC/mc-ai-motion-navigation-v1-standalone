"""Sequential Walk/JumpUp execution without merging their state machines."""
from __future__ import annotations

from mc2p.motion_nav.actions.profiles import ActionProfiles

from mc2p.motion_nav.actions.registry import action_spec
from mc2p.motion_nav.actions.contracts import (
    BodyCommitment, ActionRouteState, ActionController, ControllerFactoryContext,
    ControllerTickContext,
)
from mc2p.motion_nav.actions.common import VerifiedMotionExecutor, landed_on_action_destination

from dataclasses import field, dataclass, fields, replace
import math
import time
from typing import TYPE_CHECKING

from mc2p.contracts.action_v1 import MovementTickWindowV1, MovementV1, SafeDefaultV1
from mc2p.contracts.action_v1 import LookV1
from mc2p.contracts.common import ContractViolation
from mc2p.motion_nav.body_control import StopCause, BodyControlPhase
from mc2p.motion_nav.action_route import ActionRoute, WalkSegment
from mc2p.motion_nav.fixed_route import (
    FixedRoute, FixedRouteConfig, FixedRouteController, GroundHandoffTarget, _RouteGeometry,
    GroundHandoffDisposition,
    SyncTakeoffApproachState,
)
from mc2p.motion_nav.geometry import QueryStatus, query_support, sweep
from mc2p.motion_nav.ground_motion import GroundMotionProfile
from mc2p.motion_nav.ground_modes import GroundModeProfiles, observed_ground_mode
from mc2p.motion_nav.goal_observation import (
    ObservedGoalStatus, evaluate_observed_goal,
)
from mc2p.motion_nav.movement_transition import MovementMode
from mc2p.motion_nav.motion_candidate import (
    AdmittedMotionCandidate, verified_candidate_can_start,
)
from mc2p.motion_nav.motion_risk import (
    TaskDamageBudget,
)
from mc2p.motion_nav.motion_solver import (
    _registered_solve_kind,
    DEFAULT_AIR_TRANSITION_POLICIES,
    AirTransitionSolverPolicy, widest_start_window_ticks,
)
from mc2p.motion_nav.online_motion import (
    InputApplicationLedger, InputResponsibilityDisposition, StateAnchor,
    assess_input_responsibility,
)
from mc2p.motion_nav.physics_types import PhysicsState
from mc2p.motion_nav.runtime_adapter import NavigationFrame
from mc2p.motion_nav.route_validation import RouteProgressEvidence
from mc2p.motion_nav.segment_entry import body_fits_segment_entry
from mc2p.motion_nav.safety import (
    released_ground_tail,
)
from mc2p.motion_nav.recovery import recovery_tick_input, recovery_route_supports
from mc2p.motion_nav.world_model import BlockPos, WorldQueryCache
from mc2p.motion_nav.goal_motion import GoalMotion, GoalMotionRefreshStatus, GoalMotionSprintState

if TYPE_CHECKING:
    from mc2p.motion_nav.safety import GroundMaterialProof

@dataclass(frozen=True, slots=True)
class ActionRouteDecision:
    state: ActionRouteState
    movement: MovementV1
    look: LookV1 | None
    input_lease_ticks: int
    action_index: int
    reason_code: str
    missing_cells: tuple[BlockPos, ...]
    control_time_ns: int
    submit_input: bool = True
    verified_command_index: int | None = None
    expected_movement_tick: int | None = None
    latest_movement_tick: int | None = None
    safe_default: SafeDefaultV1 | None = field(default=None, kw_only=True)
    preloaded_end_tick: int | None = field(default=None, kw_only=True)
    requires_verified_motion: bool = False
    body_phase: BodyControlPhase | None = None
    ground_handoff_disposition: GroundHandoffDisposition = GroundHandoffDisposition.NOT_REQUESTED
    route_progress_evidence: RouteProgressEvidence | None = None
    failure_cause: StopCause | None = None
    material_proof: GroundMaterialProof | None = field(default=None, kw_only=True)

    @property
    def goal_motion_error_blocks(self): return None
    @property
    def goal_motion_neutral(self): return False
    @property
    def goal_motion_endpoint_wait(self): return False
    @property
    def goal_motion_endpoint_wait_reason(self): return None
    @property
    def goal_motion_candidate_scores(self): return ()
    @property
    def goal_motion_candidates_validated(self): return 0
    @property
    def goal_motion_expired(self): return False
    @property
    def goal_motion_desired_mode(self): return 'walk'
    @property
    def goal_motion_actual_sprinting(self): return False
    @property
    def goal_motion_sprint_available(self): return False
    @property
    def goal_motion_sprint_change_reason(self): return None
    @property
    def goal_motion_sprint_changed(self): return False
    @property
    def goal_motion_sprint_endpoint_veto(self): return False
    @property
    def goal_motion_formal_rollouts(self): return 0
    @property
    def goal_motion_frame_kind(self): return 'ordinary'


@dataclass(frozen=True, slots=True)
class GoalMotionActionRouteDecision(ActionRouteDecision):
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


@dataclass(frozen=True, slots=True)
class ActionCompletionPlan:
    """Single-use local commit plan for one exact executor action."""

    executor_token: object
    executor_epoch: int
    route: ActionRoute
    action_index: int
    next_action_index: int
    controller: object
    pending_action_boundary_index: int | None
    frame: NavigationFrame
    observation_sequence_id: int
    damage_before: float
    damage_after: float
    committed_damage_before: frozenset[int]
    committed_damage_after: frozenset[int]
    verified_motion_identity: tuple[tuple[int, int], ...]


def decision_input_window(decision: ActionRouteDecision) -> MovementTickWindowV1 | None:
    """Carry an action's proved start window without inventing timing slack."""
    if not isinstance(decision, ActionRouteDecision):
        raise ContractViolation("input window requires an action route decision")
    earliest, latest = decision.expected_movement_tick, decision.latest_movement_tick
    if earliest is None and latest is None:
        if decision.verified_command_index is not None:
            raise ContractViolation("verified command requires both movement window endpoints")
        return None
    if earliest is None or latest is None:
        raise ContractViolation("movement window requires both endpoints")
    window = MovementTickWindowV1(earliest, latest)
    # Per-kind limits live in the solver (D139); this bounds every kind.
    if window.latest_tick - window.earliest_tick >= widest_start_window_ticks():
        raise ContractViolation("action movement window exceeds the proved start tick limit")
    return window


class ActionRouteExecutor:
    """Own only segment order; each movement ability keeps its own controller."""

    def __init__(self, ground_profile: GroundMotionProfile,
                 action_profiles: ActionProfiles,
                 ground_modes: GroundModeProfiles | None = None, *,
                 goal_motion: GoalMotion | None = None,
                 goal_motion_sprint_state: GoalMotionSprintState | None = None,
                 air_transition_policies: dict[str, AirTransitionSolverPolicy]
                 = DEFAULT_AIR_TRANSITION_POLICIES) -> None:
        if type(ground_profile) is not GroundMotionProfile or type(action_profiles) is not ActionProfiles:
            raise ContractViolation("action route executor requires calibrated profiles")
        self.ground_profile = ground_profile
        self.action_profiles = action_profiles
        if ground_modes is not None and type(ground_modes) is not GroundModeProfiles:
            raise ContractViolation("action route ground modes must be typed")
        self.ground_modes = ground_modes
        if (type(air_transition_policies) is not dict
                or any(not _registered_solve_kind(kind)
                       or type(policy) is not AirTransitionSolverPolicy
                       or policy.kind != kind
                       for kind, policy in air_transition_policies.items())):
            raise ContractViolation("action route air policies must be typed")
        self.air_transition_policies = dict(air_transition_policies)
        if goal_motion is not None and type(goal_motion) is not GoalMotion:
            raise ContractViolation('route goal motion must be typed')
        self._goal_motion = goal_motion
        self.goal_motion_sprint_state = (goal_motion_sprint_state
            if goal_motion_sprint_state is not None else GoalMotionSprintState())
        self.route: ActionRoute | None = None
        self.state = ActionRouteState.IDLE
        self.action_index = 0
        # A superseded route may finish its action, but must not start its next jump/drop.
        self.hold_strict_start = False
        self._controller: ActionController | None = None
        self._cancel_requested = False
        self._stop_cause: StopCause | None = None
        self._current_action_affected = False
        self._actions_finished = False
        self._final_action_failure_cause: StopCause | None = None
        self._damage_budget = TaskDamageBudget()
        self._session = None
        self._verified_motion: dict[int, AdmittedMotionCandidate] = {}
        self._required_verified_motion: frozenset[int] = frozenset()
        self._completed_movement_damage_points = 0.0
        self._committed_damage_actions: set[int] = set()
        self._input_scope_floor: int | None = None
        self._pending_action_boundary_index: int | None = None
        self._completion_token = object()
        self._completion_epoch = 0


    def prepare_action_completion(
            self, frame: NavigationFrame, *, observation_sequence_id: int,
            expected_next_action_index: int | None = None,
    ) -> ActionCompletionPlan:
        """Describe completion without changing damage, candidates or indices."""
        if (type(frame) is not NavigationFrame
                or type(observation_sequence_id) is not int
                or observation_sequence_id < 0):
            raise ContractViolation("action completion requires an observation")
        if frame.body.sequence_id != observation_sequence_id:
            raise ContractViolation("action completion frame is stale")
        route = self.route
        if (route is None or not 0 <= self.action_index < len(route.actions)):
            raise ContractViolation("action completion requires an active action")
        next_index = self.action_index + 1
        if (expected_next_action_index is not None
                and expected_next_action_index != next_index):
            raise ContractViolation("action completion successor changed")
        completed = route.actions[self.action_index]
        damage_after = self._completed_movement_damage_points
        committed_after = set(self._committed_damage_actions)
        spec = action_spec(completed)
        if (spec.tracks_damage
                and self.action_index not in committed_after
                and spec.damage_committed(completed, frame, force=True)):
            damage_after += spec.expected_damage_points(completed)
            committed_after.add(self.action_index)
        return ActionCompletionPlan(
            self._completion_token,
            self._completion_epoch,
            route,
            self.action_index,
            next_index,
            self._controller,
            self._pending_action_boundary_index,
            frame,
            observation_sequence_id,
            self._completed_movement_damage_points,
            damage_after,
            frozenset(self._committed_damage_actions),
            frozenset(committed_after),
            tuple(sorted(
                (index, id(candidate))
                for index, candidate in self._verified_motion.items()
            )),
        )

    def can_commit_action_completion(self, plan: ActionCompletionPlan) -> bool:
        return (
            type(plan) is ActionCompletionPlan
            and plan.executor_token is self._completion_token
            and plan.executor_epoch == self._completion_epoch
            and self.route is plan.route
            and self.action_index == plan.action_index
            and self._controller is plan.controller
            and self._pending_action_boundary_index
                == plan.pending_action_boundary_index
            and plan.frame.body.sequence_id == plan.observation_sequence_id
            and plan.frame.session == self._session
            and self._completed_movement_damage_points == plan.damage_before
            and frozenset(self._committed_damage_actions)
                == plan.committed_damage_before
            and tuple(sorted(
                (index, id(candidate))
                for index, candidate in self._verified_motion.items()
            )) == plan.verified_motion_identity
        )

    def commit_action_completion(self, plan: ActionCompletionPlan) -> bool:
        """Apply the local part of one prepared completion exactly once."""
        if not self.can_commit_action_completion(plan):
            return False
        self._commit_action_completion_prechecked(plan)
        return True

    def _commit_action_completion_prechecked(
            self, plan: ActionCompletionPlan) -> None:
        """Mutate only local fields after the caller checked every owner."""
        self._completed_movement_damage_points = plan.damage_after
        self._committed_damage_actions = set(plan.committed_damage_after)
        self._pending_action_boundary_index = None
        self.action_index = plan.next_action_index
        self._completion_epoch += 1


        # The registry already retains the handle. Installation needs no map,
        # use conversion, action advance, or speculative sequence allocation.


    @property
    def completed_movement_damage_points(self) -> float:
        return self._completed_movement_damage_points

    @property
    def pending_action_boundary_index(self) -> int | None:
        return self._pending_action_boundary_index

    def clear_pending_action_boundary(self) -> None:
        self._pending_action_boundary_index = None

    def enter_upcoming_action_boundary(
        self, next_index: int, frame: NavigationFrame,
    ) -> bool:
        """Stage a proved next-action boundary until Walk progress is observed."""
        self.clear_pending_action_boundary()
        if (self.route is None
                or type(next_index) is not int
                or next_index != self.action_index + 1
                or next_index >= len(self.route.actions)
                or action_spec(self.route.actions[self.action_index]).body_commitment
                   is not BodyCommitment.GROUND
                or action_spec(self.route.actions[next_index]).entry_observation(self.route.actions[next_index], frame) is None
                or not frame.body.is_on_ground):
            return False
        upcoming = self.route.actions[next_index]
        mode = observed_ground_mode(frame.body)
        if (upcoming.entry_window is None
                or mode is None
                or not body_fits_segment_entry(
                    upcoming.entry_window, frame.body, mode,
                )):
            return False
        self._pending_action_boundary_index = next_index
        return True

    def _controller_context(self, frame: NavigationFrame | None) -> ControllerFactoryContext:
        assert self.route is not None
        return ControllerFactoryContext(
            self.route, self.action_index, frame, self.ground_profile,
            self.action_profiles, self.ground_modes, self._verified_motion, self._required_verified_motion,
            self.air_transition_policies,
            self._goal_motion,
            self.goal_motion_sprint_state,
        )

    @property
    def goal_motion(self) -> GoalMotion | None:
        return self._goal_motion

    @property
    def goal_motion_fixed_route(self) -> FixedRoute | None:
        return getattr(self._controller, 'goal_motion_fixed_route', None)

    @property
    def goal_motion_expired(self) -> bool:
        return bool(getattr(self._controller, 'goal_motion_expired', False))

    def set_goal_motion_resubmit_pending(self, pending: bool) -> None:
        if self._controller is not None and hasattr(self._controller, 'set_goal_motion_resubmit_pending'):
            self._controller.set_goal_motion_resubmit_pending(pending)

    def update_goal_motion(self, motion: GoalMotion | None, *,
                           resubmit_pending: bool = False) -> GoalMotionRefreshStatus:
        if motion is not None and type(motion) is not GoalMotion:
            raise ContractViolation('route goal motion must be typed')
        if motion is not None and self.goal_motion_expired:
            return GoalMotionRefreshStatus.EXPIRED
        self._goal_motion = motion
        from mc2p.motion_nav.actions.walk import FixedRouteController
        if (isinstance(self._controller, FixedRouteController) and self.route is not None
                and self.action_index+1 == len(self.route.actions)):
            return self._controller.update_goal_motion(motion, resubmit_pending=resubmit_pending)
        return GoalMotionRefreshStatus.APPLIED

    def goal_motion_error_at(self, frame: NavigationFrame) -> tuple[float, bool] | None:
        from mc2p.motion_nav.actions.walk import FixedRouteController
        if self._goal_motion is not None and isinstance(self._controller, FixedRouteController):
            return self._controller.goal_motion_error_at(frame)
        return None

    def _activate(self, frame: NavigationFrame) -> None:
        assert self.route is not None
        action = self.route.actions[self.action_index]
        self._controller = action_spec(action).create_controller(self._controller_context(frame))

    @staticmethod
    def _landed_on_current_action_destination(
        action,
        frame: NavigationFrame,
        continuation=None,
    ) -> bool:
        """Accept a lost proof once the observed body is on its end support.

        Use the observed support to avoid replaying an air action from its
        landing side. A recovered handoff separately checks the successor
        entry and current input responsibility before changing controllers.
        """
        return landed_on_action_destination(action, frame, continuation)

    def start(self, route: ActionRoute, frame: NavigationFrame, *,
              damage_budget: TaskDamageBudget = TaskDamageBudget(),
              verified_motion: tuple[AdmittedMotionCandidate, ...] = (),
              ) -> None:
        """Start one route under the current B10 execution contract."""
        if type(route) is not ActionRoute or type(frame) is not NavigationFrame:
            raise ContractViolation("action route start requires a route and frame")
        if type(damage_budget) is not TaskDamageBudget:
            raise ContractViolation("action route damage budget must be typed")
        if (type(verified_motion) is not tuple
                or any(type(candidate) is not AdmittedMotionCandidate
                       for candidate in verified_motion)):
            raise ContractViolation("verified route motion must be immutable and admitted")
        if self.state in {ActionRouteState.RUNNING, ActionRouteState.CANCELLING}:
            raise ContractViolation("action route executor is already active")
        self.route = route
        self.state = ActionRouteState.RUNNING
        self.action_index = 0
        self._cancel_requested = False
        self._stop_cause = None
        self._current_action_affected = False
        self._actions_finished = False
        self._final_action_failure_cause: StopCause | None = None
        self._damage_budget = damage_budget
        self._session = frame.session
        self._verified_motion = {}
        from mc2p.motion_nav.actions.registry import ACTION_REGISTRY
        self._required_verified_motion = frozenset(
            index for index, action in enumerate(route.actions)
            if ACTION_REGISTRY.require(action).requires_verified_motion
        )
        self._completed_movement_damage_points = 0.0
        self._committed_damage_actions.clear()
        self._completion_epoch += 1
        self._input_scope_floor = None
        self.clear_pending_action_boundary()
        for candidate in verified_motion:
            self._validate_verified_motion(route, candidate, damage_budget)
            index = candidate.context.action_index
            if index in self._verified_motion:
                raise ContractViolation("duplicate verified motion for one route action")
            self._verified_motion[index] = candidate
        self._activate(frame)

    @staticmethod
    def _validate_verified_motion(
            route: ActionRoute, candidate: AdmittedMotionCandidate,
            damage_budget: TaskDamageBudget) -> None:
        context = candidate.context
        if context.route_id != route.route_id:
            raise ContractViolation("verified motion belongs to another route")
        if not 0 <= context.action_index < len(route.actions):
            raise ContractViolation("verified motion action is outside the route")
        action = route.actions[context.action_index]
        expected_kind = action_spec(action).solve_kind
        if expected_kind is None or candidate.proof.kind != expected_kind:
            raise ContractViolation(
                "verified motion kind does not match its route action"
            )
        if context.damage_budget != damage_budget:
            raise ContractViolation("verified motion uses another risk policy")

    def install_verified_motion(self, candidate: AdmittedMotionCandidate) -> None:
        if type(candidate) is not AdmittedMotionCandidate or self.route is None:
            raise ContractViolation("installing verified motion requires an active route")
        self._validate_verified_motion(
            self.route, candidate, self._damage_budget,
        )
        index = candidate.context.action_index
        activating_current = (
            index == self.action_index
            and self._controller is None
            and index in self._required_verified_motion
        )
        if index < self.action_index or (index == self.action_index
                                         and not activating_current):
            raise ContractViolation("verified motion arrived after its action activated")
        current = self._verified_motion.get(index)
        if (current is not None
                and current.context.candidate_revision
                    >= candidate.context.candidate_revision):
            raise ContractViolation("verified motion revision did not advance")
        self._verified_motion[index] = candidate
        if activating_current:
            action = self.route.actions[index]
            self._controller = action_spec(action).create_controller(self._controller_context(None))

    def has_verified_motion(self, action_index: int) -> bool:
        if type(action_index) is not int or action_index < 0:
            raise ContractViolation("verified motion lookup requires an action index")
        return action_index in self._verified_motion

    def active_verified_exit_state(self) -> PhysicsState | None:
        """Expose one already-selected proof exit for bounded look-ahead."""
        return None if self._controller is None else self._controller.predicted_exit_state()

    def successor_entry_requires_route_look(self, frame) -> bool:
        """Whether the active controller would turn now for the next action's entry."""
        next_index = self.action_index + 1
        if self.route is None or next_index >= len(self.route.actions):
            return False
        entry_turn = getattr(self._controller, "successor_requires_route_look", None)
        return bool(entry_turn is not None
                    and entry_turn(frame, self.route.actions[next_index]))

    def active_verified_entry_state(self) -> PhysicsState | None:
        """Expose the stale proof entry while a grounded retry still owns it."""
        return None if self._controller is None else self._controller.entry_state()

    def active_verified_exit_hold_input(self):
        controller = self._controller
        return None if controller is None else controller.predicted_exit_hold_input()

    def current_verified_action_started(self) -> bool:
        """Return whether the current verified action owns the body already."""
        return (
            getattr(self, "_controller", None) is not None
            and self._controller.has_started()
        )

    def current_verified_motion_can_start(self, anchor: StateAnchor) -> bool | None:
        """Check the installed proof before its first command is submitted."""
        if type(anchor) is not StateAnchor:
            raise ContractViolation("verified entry check requires an anchor")
        if getattr(self, "_controller", None) is None:
            return None
        if self._controller.has_started():
            return None
        return self._controller.can_start_from(anchor)

    def discard_unstarted_verified_motion(self) -> bool:
        """Return the current action to its bounded solve boundary."""
        controller = getattr(self, "_controller", None)
        if controller is None or not controller.discard_unstarted_proof():
            return False
        self._verified_motion.pop(self.action_index, None)
        self._controller = None
        if self.state is ActionRouteState.INPUT_LOST:
            self.state = ActionRouteState.RUNNING
        return True

    def reprepare_grounded_verified_motion(
        self,
        frame: NavigationFrame,
    ) -> bool:
        """Return a failed air action to solving while it is still supported.

        A verified action may already have submitted one or more approach
        inputs without leaving the start surface.  If a later command is lost,
        the old proof no longer applies, but the body is still available for a
        fresh proof from the observed state.  Keep the route and body owner;
        only discard the stale candidate and controller.
        """
        if type(frame) is not NavigationFrame:
            raise ContractViolation(
                "grounded verified reprepare requires a navigation frame"
            )
        controller = getattr(self, "_controller", None)
        if (controller is None or not controller.can_reprepare_grounded(
                frame, self.action_index in self._required_verified_motion)):
            return False
        self._verified_motion.pop(self.action_index, None)
        self._controller = None
        self.state = ActionRouteState.RUNNING
        return True

    def retain_landing_after_verified_input_loss(
        self,
        anchor: StateAnchor,
    ) -> bool:
        """Keep a lost verified action until its residual motion lands."""
        controller = getattr(self, "_controller", None)
        if (controller is None
                or not controller.retain_landing_after_input_loss(anchor)):
            return False
        self.state = ActionRouteState.CANCELLING
        return True

    def requires_safe_handoff(self, frame: NavigationFrame) -> bool:
        """Return whether another route must wait for this action to finish."""
        if type(frame) is not NavigationFrame:
            raise ContractViolation("route handoff requires a navigation frame")
        if self.route is None or self._controller is None or self.state in {
            ActionRouteState.COMPLETE, ActionRouteState.CANCELLED,
            ActionRouteState.FAILED, ActionRouteState.UNSUPPORTED,
            ActionRouteState.INPUT_LOST,
        }:
            return False
        if not frame.body.is_on_ground:
            return True
        return self._controller.requires_safe_handoff(
            action_spec(self.route.actions[self.action_index]).body_commitment is BodyCommitment.TRANSITION)

    def ground_traversal_ready_for_direct(self, frame: NavigationFrame) -> bool:
        controller = self._controller
        return (isinstance(controller, FixedRouteController)
                and controller.ground_traversal_ready_for_direct(frame))

    def ground_traversal_owns_landing(self, frame: NavigationFrame) -> bool:
        controller = self._controller
        return (isinstance(controller, FixedRouteController)
                and controller.ground_traversal_owns_landing(frame))

    def register_verified_submission(
            self, command_index: int, *, control_sequence: int,
            requested_movement_tick: int,
            requested_latest_movement_tick: int | None = None) -> None:
        if self._controller is None:
            raise ContractViolation("current route action is not verified motion")
        self._controller.register_submission(
            command_index, control_sequence=control_sequence,
            requested_movement_tick=requested_movement_tick,
            requested_latest_movement_tick=requested_latest_movement_tick,
        )


    def request_stop(self, cause: StopCause, *, current_action_affected: bool = True) -> None:
        if type(cause) is not StopCause or type(current_action_affected) is not bool:
            raise ContractViolation("action route stop must be typed")
        if cause is StopCause.DEPENDENCY_CHANGED:
            self._current_action_affected |= current_action_affected
        self._stop_cause = cause
        self.cancel()

    def cancel(self) -> None:
        self.clear_pending_action_boundary()
        if self.state in {
            ActionRouteState.RUNNING,
            ActionRouteState.NEEDS_INFORMATION,
            ActionRouteState.BLOCKED,
            ActionRouteState.CANCELLING,
        }:
            self._cancel_requested = True
            self.state = ActionRouteState.CANCELLING
            if self._controller is None:
                self.state = ActionRouteState.CANCELLED
                return
            self._controller.request_cancel()

    def stop_protection(
        self, previous: ActionRouteDecision, frame: NavigationFrame, *,
        state_anchor: StateAnchor | None,
        input_ledger: InputApplicationLedger | None = None,
        remaining_damage_points: float | None = None,
    ) -> ActionRouteDecision:
        """Apply an accepted stop to this frame's result without advancing it.

        The ordinary decide already consumed this observation.  Only start
        cancellation and replace an unsubmitted departure; do not poll input,
        increment the action/command index or decide a controller again.
        """
        if (not isinstance(previous, ActionRouteDecision)
                or previous.action_index != self.action_index
                or self._stop_cause is None):
            raise ContractViolation("stop protection requires the current stopped action")
        started = time.perf_counter_ns()
        if self.state in {
            ActionRouteState.COMPLETE, ActionRouteState.CANCELLED,
            ActionRouteState.FAILED, ActionRouteState.UNSUPPORTED,
            ActionRouteState.INPUT_LOST,
        }:
            return self._terminal_decision(frame, started, state_anchor, remaining_damage_points=remaining_damage_points)
        controller = self._controller
        if (self._stop_cause is StopCause.DEPENDENCY_CHANGED
                and action_spec(self.route.actions[self.action_index]).stop_hold.dependency_movement is not None
                and frame.body.is_on_ground
                and math.hypot(frame.body.velocity_blocks_per_second[0],
                               frame.body.velocity_blocks_per_second[2]) > .10):
            movement, look = self._recovery_input(frame, state_anchor, remaining_damage_points)
            return replace(self._result(started, movement, 1, "grounded_dependency_stop", look=look),
                           body_phase=BodyControlPhase.ENTRY_RECOVERY)
        if controller is None:
            raise ContractViolation("same-frame stop protection requires the current air action")
        if isinstance(controller, VerifiedMotionExecutor):
            result = controller.stop_protection(
                frame, state_anchor, self._stop_cause, input_ledger=input_ledger,
                current_action_affected=self._current_action_affected,
            )
        else:
            result = controller.stop_protection(frame, state_anchor, self._stop_cause)
        if result.state is not None:
            self.state = result.state
        if result.retain_previous:
            if result.reason:
                return replace(previous, state=self.state, body_phase=None,
                               reason_code=result.reason)
            return replace(previous, state=self.state, body_phase=None)
        movement, look = self._recovery_input(frame, state_anchor, remaining_damage_points)
        return replace(self._result(started, movement, 1,
                            result.reason, look=look, submit_input=result.submit_input),
                       body_phase=BodyControlPhase.ENTRY_RECOVERY)

    def _recovery_input(self, frame, state_anchor, remaining_damage_points=None):
        if (state_anchor is None
                or state_anchor.observation_sequence_id != frame.body.sequence_id
                or frame.body.health_points is None):
            return MovementV1(), None
        movement, yaw, _ = recovery_tick_input(
            state_anchor.physics_state, frame.world,
            remaining_damage_points=(max(0., self._damage_budget.maximum_expected_damage_points
                                         - self.completed_movement_damage_points)
                                     if remaining_damage_points is None else remaining_damage_points),
            current_health_points=frame.body.health_points,
            preferred_supports=recovery_route_supports(self.route, self.action_index, frame.world),
        )
        look = (None if yaw is None else LookV1(math.degrees(math.atan2(
            math.sin(yaw-frame.body.yaw_radians), math.cos(yaw-frame.body.yaw_radians))), 0.))
        return movement, look

    def _terminal_decision(
        self, frame: NavigationFrame, started: int,
        state_anchor: StateAnchor | None,
        movement_yaw_radians: float | None = None,
        remaining_damage_points: float | None = None,
    ) -> ActionRouteDecision:
        # Keep the old handoff conditions; only choose this tick's protection.
        if (state_anchor is not None
                and state_anchor.observation_sequence_id == frame.body.sequence_id
                and (not frame.body.is_on_ground
                     or not released_ground_tail(
                         frame, state_anchor.physics_state,
                         query_cache=WorldQueryCache.for_proposal(frame.world, frame.body.sequence_id),
                     ).completed)):
            movement, look = self._recovery_input(frame, state_anchor, remaining_damage_points)
            return replace(self._result(
                started, movement, 1, "recovering_terminal_ground_support", look=look,
            ), body_phase=BodyControlPhase.STOPPING)
        return self._result(started, MovementV1(), 1, self.state.value,
                            submit_input=False)

    def _result(self, started: int, movement: MovementV1, lease: int,
                reason: str, missing: tuple[BlockPos, ...] = (),
                look: LookV1 | None = None, *,
                submit_input: bool = True,
                verified_command_index: int | None = None,
                expected_movement_tick: int | None = None,
                latest_movement_tick: int | None = None,
                requires_verified_motion: bool = False,
                ground_handoff_disposition=GroundHandoffDisposition.NOT_REQUESTED,
                route_progress_evidence: RouteProgressEvidence | None = None,
                ) -> ActionRouteDecision:
        return ActionRouteDecision(
            self.state, movement, look, lease, self.action_index, reason, missing,
            time.perf_counter_ns() - started, submit_input,
            verified_command_index, expected_movement_tick,
            latest_movement_tick, requires_verified_motion,
            ground_handoff_disposition=ground_handoff_disposition,
            route_progress_evidence=route_progress_evidence,
            failure_cause=(self._final_action_failure_cause
                           if self.state in {ActionRouteState.FAILED, ActionRouteState.NEEDS_REPLAN} else None),
        )

    def awaiting_verified_motion(self) -> bool:
        """True only at an unstarted action whose proof/controller is absent."""
        return (self.state is ActionRouteState.RUNNING and self._controller is None
                and self.action_index in self._required_verified_motion
                and not self.has_verified_motion(self.action_index))

    def sync_takeoff_approach_state(self) -> SyncTakeoffApproachState:
        """Expose the active Walk's typed state; the controller owns its latch."""
        from mc2p.motion_nav.actions.walk import FixedRouteController
        if isinstance(self._controller, FixedRouteController):
            return self._controller.sync_takeoff_approach_state()
        return SyncTakeoffApproachState.NOT_ACTIVE

    def remaining_ground_length(self, frame: NavigationFrame, *,
                                include_cross_track: bool = True) -> float | None:
        """Read the active ground owner's remainder and the unstarted suffix."""
        remaining = getattr(self._controller, 'remaining_ground_length', None)
        if self.route is None or not callable(remaining):
            return None
        return remaining(frame, include_cross_track=include_cross_track) + sum(
            action_spec(action).segment_path_length(action)
            for action in self.route.actions[self.action_index+1:])

    def prepare_sync_takeoff_approach(self, target: tuple[float, float],
                                     direction: tuple[int, int]) -> None:
        """Set a temporary target on the active ordinary Walk only."""
        from mc2p.motion_nav.actions.walk import FixedRouteController
        if isinstance(self._controller, FixedRouteController):
            self._controller.set_sync_takeoff_approach(target, direction)

    def prepare_ground_handoff(self, target: GroundHandoffTarget | None) -> None:
        """Provide a tracking target without changing route or body ownership."""
        if self._controller is not None:
            self._controller.set_handoff_target(target)

    def decide(self, frame: NavigationFrame, *, input_confirmed: bool = True,
               state_anchor: StateAnchor | None = None,
               input_ledger: InputApplicationLedger | None = None,
               movement_yaw_radians: float | None = None,
               remaining_damage_points: float | None = None) -> ActionRouteDecision:
        started = time.perf_counter_ns()
        if type(frame) is not NavigationFrame:
            raise ContractViolation("action route decision requires a navigation frame")
        if self.hold_strict_start:
            # A newer goal replaces this route: its next action must not start.
            self._verified_motion.pop(self.action_index + 1, None)
        if (movement_yaw_radians is not None
                and (type(movement_yaw_radians) not in (int, float)
                     or not math.isfinite(movement_yaw_radians))):
            raise ContractViolation("movement yaw must be finite")
        if self.route is None:
            self.state = ActionRouteState.IDLE
            return self._result(started, MovementV1(), 1, "not_started")
        if input_ledger is not None and self._input_scope_floor is None:
            self._input_scope_floor = max(
                (record.control_sequence for record in input_ledger.snapshot()),
                default=0,
            )
        if self.state in {
            ActionRouteState.COMPLETE, ActionRouteState.CANCELLED,
            ActionRouteState.FAILED, ActionRouteState.UNSUPPORTED,
            ActionRouteState.INPUT_LOST, ActionRouteState.NEEDS_REPLAN,
        }:
            if self.state is ActionRouteState.NEEDS_REPLAN:
                state_anchor = self._recovery_handoff_anchor(frame, state_anchor, input_ledger)
            return self._terminal_decision(
                frame, started, state_anchor, movement_yaw_radians, remaining_damage_points,
            )
        if self._controller is None:
            if self.action_index in self._required_verified_motion:
                self.state = ActionRouteState.RUNNING
                return self._result(
                    started, MovementV1(), 1, "awaiting_verified_motion",
                    submit_input=False, requires_verified_motion=True,
                )
            self.state = ActionRouteState.IDLE
            return self._result(started, MovementV1(), 1, "not_started")
        if (frame.session != self._session or frame.body.session != self._session
                or frame.world.session != self._session):
            self.state = ActionRouteState.FAILED
            return self._result(started, MovementV1(), 1, "world_session_changed")
        if self._actions_finished:
            if self._cancel_requested:
                self.state = ActionRouteState.CANCELLED
                return self._result(started, MovementV1(), 1,
                                    "cancelled_after_actions")
            if not input_confirmed:
                self.state = ActionRouteState.INPUT_LOST
                return self._result(started, MovementV1(), 1,
                                    "input_application_unconfirmed")
            return self._finish_goal(frame, started, input_ledger, state_anchor)
        action = self.route.actions[self.action_index]
        self._commit_action_damage_if_started(action, frame)
        if (self._cancel_requested
                and self._stop_cause is StopCause.DEPENDENCY_CHANGED
                and action_spec(action).stop_hold.dependency_movement is not None
                and frame.body.is_on_ground
                and math.hypot(
                    frame.body.velocity_blocks_per_second[0],
                    frame.body.velocity_blocks_per_second[2],
                ) > .10):
            # The landing changed while departure was still preventable.
            # Recheck a protective input from the actual body until the
            # existing cancellation condition allows handoff.
            self.state = ActionRouteState.CANCELLING
            movement, look = self._recovery_input(frame, state_anchor, remaining_damage_points)
            return replace(self._result(started, movement, 1, "grounded_dependency_stop", look=look),
                           body_phase=BodyControlPhase.ENTRY_RECOVERY)
        context = ControllerTickContext(
            action=action, action_index=self.action_index, frame=frame,
            input_confirmed=input_confirmed, state_anchor=state_anchor,
            input_ledger=input_ledger, cancel_requested=self._cancel_requested,
            stop_cause=self._stop_cause, movement_yaw_radians=movement_yaw_radians,
            next_action=(self.route.actions[self.action_index + 1]
                         if self.action_index + 1 < len(self.route.actions) else None),
            verified_candidate=self._verified_motion.get(self.action_index),
            verified_successor=self._verified_motion.get(self.action_index + 1),
            pending_action_boundary_index=self._pending_action_boundary_index,
            ground_profile=self.ground_profile,
            remaining_damage_points=(max(0., self._damage_budget.maximum_expected_damage_points
                                         - self.completed_movement_damage_points)
                                     if remaining_damage_points is None else remaining_damage_points),
            preferred_supports=recovery_route_supports(self.route, self.action_index, frame.world),
        )
        if isinstance(self._controller, VerifiedMotionExecutor):
            result = self._controller.decide_tick(
                context, current_action_affected=self._current_action_affected,
            )
        else:
            result = self._controller.decide_tick(context)
        if result.advance:
            advanced = self._advance(
                frame, started, state_anchor=state_anchor, input_ledger=input_ledger,
                movement_yaw_radians=result.advance_yaw_radians,
                completed_after_input_loss=result.completed_after_input_loss,
                remaining_damage_points=remaining_damage_points,
            )
            if result.route_progress_evidence is not None:
                return replace(advanced, route_progress_evidence=result.route_progress_evidence)
            return advanced
        if result.state is not None:
            self.state = result.state
        decision = replace(self._result(
            started, result.movement, result.input_lease_ticks, result.reason,
            result.missing_cells, result.look, submit_input=result.submit_input,
            verified_command_index=result.verified_command_index,
            expected_movement_tick=result.expected_movement_tick,
            latest_movement_tick=result.latest_movement_tick,
            ground_handoff_disposition=result.ground_handoff_disposition,
            route_progress_evidence=result.route_progress_evidence,
        ), body_phase=result.body_phase, safe_default=result.safe_default,
            preloaded_end_tick=result.preloaded_end_tick, material_proof=result.material_proof)
        if self._goal_motion is None:
            return decision
        return GoalMotionActionRouteDecision(
            **{value.name: getattr(decision, value.name) for value in fields(ActionRouteDecision)},
            goal_motion_error_blocks=result.goal_motion_error_blocks,
            goal_motion_neutral=result.goal_motion_neutral,
            goal_motion_endpoint_wait=result.goal_motion_endpoint_wait,
            goal_motion_endpoint_wait_reason=result.goal_motion_endpoint_wait_reason,
            goal_motion_candidate_scores=result.goal_motion_candidate_scores,
            goal_motion_candidates_validated=result.goal_motion_candidates_validated,
            goal_motion_expired=result.goal_motion_expired,
            goal_motion_desired_mode=result.goal_motion_desired_mode,
            goal_motion_actual_sprinting=result.goal_motion_actual_sprinting,
            goal_motion_sprint_available=result.goal_motion_sprint_available,
            goal_motion_sprint_change_reason=result.goal_motion_sprint_change_reason,
            goal_motion_sprint_changed=result.goal_motion_sprint_changed,
            goal_motion_sprint_endpoint_veto=result.goal_motion_sprint_endpoint_veto,
            goal_motion_formal_rollouts=result.goal_motion_formal_rollouts,
            goal_motion_frame_kind=result.goal_motion_frame_kind)

    def _recovery_handoff_anchor(
            self, frame: NavigationFrame, anchor: StateAnchor | None,
            ledger: InputApplicationLedger | None,
    ) -> StateAnchor | None:
        if (anchor is None or anchor.session != frame.session
                or anchor.observation_sequence_id != frame.body.sequence_id):
            return None
        responsibility = assess_input_responsibility(
            ledger, anchor, previous_sequence_floor=self._input_scope_floor or 0,
        ).disposition
        if responsibility in (InputResponsibilityDisposition.CLEAR,
                               InputResponsibilityDisposition.TRANSFERABLE_FROM_CURRENT_ANCHOR):
            return anchor
        return None

    def _recovered_successor_entry(self, frame: NavigationFrame, next_index: int) -> bool:
        """The observed landing must fit the successor before its controller starts."""
        assert self.route is not None
        action = self.route.actions[next_index]
        body = frame.body
        mode = observed_ground_mode(body)
        if not body.is_on_ground or mode is None:
            return False
        window, entry = action_spec(action).route_entry_window(action)
        config = FixedRouteConfig()
        minimum_support = config.minimum_support_fraction
        if type(action) is WalkSegment:
            previous = self._verified_motion.get(self.action_index)
            continuation = None if previous is None else previous.proof.continuation
            if (continuation is not None
                    and continuation.following_route_id == action.fixed_route.route_id):
                window = continuation.recovery_entry_window or continuation.entry_window
                minimum_support = continuation.minimum_recovery_support_fraction
            elif window is None:
                geometry = _RouteGeometry(action.fixed_route)
                limit = config.maximum_cross_track_blocks
                x, y, z = body.position
                if (abs(y - action.fixed_route.points[0].y) > .10
                        or geometry.project(x, z, 0., 0, limit).distance > limit):
                    return False
        if window is not None:
            if not body_fits_segment_entry(window, body, mode):
                return False
        elif entry is not None:
            speed = math.hypot(*body.velocity_blocks_per_second[::2])
            if (mode is not entry.mode or body.pose != entry.pose
                    or speed < entry.minimum_speed_blocks_per_second - 1.e-12
                    or speed > entry.maximum_speed_blocks_per_second
                        + config.speed_model_tolerance_blocks_per_second):
                return False
        elif (type(action) is not WalkSegment or mode is not MovementMode.WALK
                or math.hypot(*body.velocity_blocks_per_second[::2])
                    > self.ground_profile.maximum_speed_blocks_per_second
                      + config.speed_model_tolerance_blocks_per_second):
            return False
        support = query_support(body.body_box, frame.world)
        return (support.status is QueryStatus.FEASIBLE
                and support.support_fraction + 1.e-9 >= minimum_support
                and sweep(body.body_box, (0., 0., 0.), frame.world).status is QueryStatus.FEASIBLE)

    def _advance(self, frame: NavigationFrame, started: int, *,
                 state_anchor: StateAnchor | None = None,
                 input_ledger: InputApplicationLedger | None = None,
                 movement_yaw_radians: float | None = None,
                 completed_after_input_loss: bool = False,
                 remaining_damage_points: float | None = None) -> ActionRouteDecision:
        assert self.route is not None
        next_index = self.action_index + 1
        if completed_after_input_loss and next_index < len(self.route.actions):
            anchor = self._recovery_handoff_anchor(frame, state_anchor, input_ledger)
            if (anchor is None or not anchor.physics_state.on_ground
                    or not self._recovered_successor_entry(frame, next_index)):
                self.state = ActionRouteState.NEEDS_REPLAN
                self._final_action_failure_cause = StopCause.INPUT_LOST
                decision = self._terminal_decision(
                    frame, started, anchor, remaining_damage_points=remaining_damage_points,
                )
                return replace(decision, reason_code="input_lost_successor_requires_reanchor")
        completion = self.prepare_action_completion(
            frame,
            observation_sequence_id=frame.body.sequence_id,
            expected_next_action_index=next_index,
        )
        if not self.commit_action_completion(completion):
            raise ContractViolation("ordinary action completion changed after preflight")
        if self.action_index >= len(self.route.actions):
            self.action_index = len(self.route.actions) - 1
            self._actions_finished = True
            self._final_action_failure_cause = (
                StopCause.INPUT_LOST if completed_after_input_loss else None
            )
            return self._finish_goal(frame, started, input_ledger, state_anchor)
        installed = self._verified_motion.get(self.action_index)
        if (installed is not None
                and self.action_index in self._required_verified_motion
                and state_anchor is not None):
            if verified_candidate_can_start(installed, state_anchor):
                # A proof may contain multiple delayed start variants. Bind
                # the executor to the variant matching the observed boundary,
                # rather than retaining the earlier predicted start tick.
                self._verified_motion[self.action_index] = replace(
                    installed,
                    intended_start_tick=state_anchor.movement_tick_id + 1,
                )
            else:
                # The preceding action ended outside every proved start
                # variant.  No proof command has been submitted, so return to
                # solving rather than misclassifying drift as input loss.
                self._verified_motion.pop(self.action_index, None)
        self._activate(frame)
        self.state = ActionRouteState.RUNNING
        next_action = self.route.actions[self.action_index]
        if not action_spec(next_action).accepts_route_look_binding(next_action):
            movement_yaw_radians = None
        # Run the new controller immediately so a hand-off does not introduce
        # an artificial neutral-input frame.
        return self.decide(
            frame, state_anchor=state_anchor, input_ledger=input_ledger,
            movement_yaw_radians=movement_yaw_radians,
            remaining_damage_points=remaining_damage_points,
        )

    def _commit_action_damage_if_started(
        self,
        action,
        frame: NavigationFrame,
        *,
        force: bool = False,
    ) -> None:
        """Book a fall once leaving support makes its risk unavoidable."""
        spec = action_spec(action)
        if (not spec.tracks_damage
                or self.action_index in self._committed_damage_actions
                or not spec.damage_committed(action, frame, force=force)):
            return
        self._completed_movement_damage_points += spec.expected_damage_points(action)
        self._committed_damage_actions.add(self.action_index)

    def _finish_goal(
        self, frame: NavigationFrame, started: int,
        input_ledger: InputApplicationLedger | None = None,
        state_anchor: StateAnchor | None = None,
    ) -> ActionRouteDecision:
        assert self.route is not None
        responsibility = assess_input_responsibility(
            input_ledger, state_anchor,
            previous_sequence_floor=self._input_scope_floor or 0,
        ).disposition
        if responsibility is InputResponsibilityDisposition.IN_FLIGHT:
            self.state = ActionRouteState.RUNNING
            return self._result(
                started, MovementV1(), 1,
                "waiting_for_previous_input_application",
            )
        if responsibility is InputResponsibilityDisposition.AMBIGUOUS_WAITING:
            self.state = ActionRouteState.INPUT_LOST
            return self._result(
                started, MovementV1(), 1,
                "previous_input_application_ambiguous",
            )
        goal = self.route.goal_state
        if goal is None:
            self.state = ActionRouteState.COMPLETE
            return self._result(started, MovementV1(), 1, "action_route_complete")
        observed = evaluate_observed_goal(
            frame, goal, self._damage_budget.risk_policy_id,
        )
        if observed.status is ObservedGoalStatus.NEEDS_INFORMATION:
            self.state = ActionRouteState.NEEDS_INFORMATION
            return self._result(
                started, MovementV1(), 1, "goal_support_requires_information",
                observed.missing_cells,
            )
        if observed.status is ObservedGoalStatus.SATISFIED:
            self.state = ActionRouteState.COMPLETE
            return self._result(started, MovementV1(), 1, "goal_state_satisfied")
        if observed.status is ObservedGoalStatus.HEADING_ONLY:
            self.state = ActionRouteState.RUNNING
            return self._result(
                started, MovementV1(), 1, "aligning_goal_heading",
                look=LookV1(observed.heading_delta_degrees, 0.0),
            )
        if (self._final_action_failure_cause is StopCause.INPUT_LOST
                and observed.status is ObservedGoalStatus.NOT_SATISFIED
                and frame.body.is_on_ground):
            self.state = ActionRouteState.NEEDS_REPLAN
            return self._result(
                started, MovementV1(), 1,
                "input_lost_landing_requires_replan",
            )
        if (self._final_action_failure_cause is StopCause.INPUT_LOST
                and observed.status is ObservedGoalStatus.NOT_SATISFIED):
            self.state = ActionRouteState.FAILED
            return self._result(
                started, MovementV1(), 1,
                "input_lost_after_safe_landing_before_goal",
            )
        if (observed.status is ObservedGoalStatus.NOT_SATISFIED
                and observed.position_only_mismatch
                and frame.body.is_on_ground
                and state_anchor is not None
                and state_anchor.session == frame.session
                and state_anchor.observation_sequence_id == frame.body.sequence_id
                and released_ground_tail(
                         frame, state_anchor.physics_state,
                         query_cache=WorldQueryCache.for_proposal(frame.world, frame.body.sequence_id),
                     ).completed):
            self.state = ActionRouteState.NEEDS_REPLAN
            return replace(self._result(
                started, MovementV1(), 1,
                "normal_landing_goal_continuation",
            ), failure_cause=StopCause.GOAL_POSITION_NOT_REACHED)
        self._final_action_failure_cause = None
        self.state = ActionRouteState.FAILED
        return self._result(
            started, MovementV1(), 1,
            ("goal_resource_unobservable" if observed.status is
             ObservedGoalStatus.RESOURCE_UNOBSERVABLE else
             "goal_state_not_satisfied"),
        )
