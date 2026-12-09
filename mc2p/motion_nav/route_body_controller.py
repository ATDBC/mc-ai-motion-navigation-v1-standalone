"""Thin body-controller adapter for one admitted action route."""
from __future__ import annotations

from dataclasses import dataclass, replace
import math

from mc2p.contracts.action_v1 import LookV1, MovementV1
from mc2p.contracts.common import ContractViolation
from mc2p.motion_nav.action_route_executor import ActionRouteDecision, ActionRouteExecutor, ActionRouteState
from mc2p.motion_nav.body_control import (
    BodyControlDecision, BodyControlActivity, BodyControlPhase,
    HandoffDisposition, HandoffEvidence, StopCause,
)
from mc2p.motion_nav.actions.registry import action_spec
from mc2p.motion_nav.motion_coordination import MotionRouteCoordinator
from mc2p.motion_nav.async_work import AsyncComputationScope
from mc2p.motion_nav.online_motion import (
    InputApplicationLedger, StateAnchor,
)
from mc2p.motion_nav.route_admission import ActiveRoute, ActiveRouteTracker
from mc2p.motion_nav.fixed_route import FixedRouteController
from mc2p.motion_nav.route_validation import (
    ActiveRouteValidation, ActiveRouteValidationIdentity, ActiveRouteValidationDisposition,
)
from mc2p.motion_nav.runtime_adapter import NavigationFrame
from mc2p.motion_nav.world_model import BlockPos, WorldQueryCache
from mc2p.motion_nav.physics_adapter import PhysicsWorldView
from mc2p.motion_nav.physics_types import JAVA_1_21_RULESET
from mc2p.motion_nav.safety import evaluate_body_release


_TERMINAL_ROUTE_STATES = frozenset({
    ActionRouteState.COMPLETE,
    ActionRouteState.CANCELLED,
    ActionRouteState.FAILED,
    ActionRouteState.BLOCKED,
    ActionRouteState.UNSUPPORTED,
    ActionRouteState.INPUT_LOST,
    ActionRouteState.NEEDS_REPLAN,
    ActionRouteState.IDLE,
})


@dataclass(frozen=True, slots=True)
class RouteAdvance:
    """One route's raw frame facts, before task risk and Runtime selection."""

    control: RouteControl
    decision: ActionRouteDecision
    conditioned_ordinary_walk: bool
    progress_validation: ActiveRouteValidation | None = None


@dataclass(frozen=True, slots=True)
class RouteControl:
    """Keep route metadata and its concrete executor behind one adapter."""

    route: ActiveRoute
    executor: ActionRouteExecutor
    coordinator: MotionRouteCoordinator | None = None
    tracker: ActiveRouteTracker | None = None
    refinement: object | None = None

    def __post_init__(self) -> None:
        if (type(self.route) is not ActiveRoute
                or not isinstance(self.executor, ActionRouteExecutor)
                or (self.coordinator is not None
                    and type(self.coordinator) is not MotionRouteCoordinator)
                or (self.tracker is not None
                    and type(self.tracker) is not ActiveRouteTracker)):
            raise ContractViolation(
                "route control requires admitted route and executor"
            )
        if getattr(self.executor, "route", None) is not self.route.action_route:
            raise ContractViolation(
                "route control executor belongs to another route"
            )
        if (self.coordinator is not None
                and (getattr(self.coordinator, "route", None) is not self.route
                     or getattr(self.coordinator, "executor", None)
                        is not self.executor)):
            raise ContractViolation(
                "route control coordinator belongs to another owner"
            )
        if self.refinement is None and self.route.refinement_source is not None:
            from mc2p.motion_nav.rolling_ground_route import RollingGroundRefinement
            object.__setattr__(self, "refinement", RollingGroundRefinement(self.route))
        if self.tracker is None:
            object.__setattr__(self, "tracker", ActiveRouteTracker(self.route))
        elif self.tracker.route is not self.route:
            raise ContractViolation("route control tracker belongs to another route")

    @property
    def owner_id(self) -> str:
        return f"route/{self.route.route_id}"

    @property
    def action_index(self) -> int:
        return self.executor.action_index

    @property
    def effective_dependencies(self) -> tuple[BlockPos, ...]:
        assert self.tracker is not None
        return self.tracker.effective_dependencies

    @property
    def validation_identity(self) -> ActiveRouteValidationIdentity:
        route = self.route
        return ActiveRouteValidationIdentity(
            route.world_session,
            route.route_id,
            route.route_revision,
            route.source_request_id,
            route.goal_id,
            route.goal_revision,
            route.planning_generation,
            route.work_identity,
            self.action_index,
        )

    def activity(self, frame, decision=None) -> BodyControlActivity:
        index = min(self.executor.action_index, len(self.route.action_route.actions)-1)
        action = self.route.action_route.actions[index]
        phase = (None if decision is None else decision.body_phase)
        if phase is None:
            if self.executor.state is ActionRouteState.CANCELLING or self.executor.state in _TERMINAL_ROUTE_STATES:
                phase = BodyControlPhase.STOPPING
            elif action_spec(action).tracking_activity:
                phase = BodyControlPhase.TRACKING
            elif frame.body.is_on_ground:
                phase = BodyControlPhase.STRICT_PREPARATION
            else:
                phase = BodyControlPhase.STRICT_EXECUTION
        return BodyControlActivity(frame.session, frame.body.sequence_id,
            self.owner_id, self.route.route_id, self.route.route_revision, index, phase)

    def request_stop(self, cause: StopCause, *, current_action_affected: bool = True) -> None:
        if type(cause) is not StopCause:
            raise ContractViolation("route stop cause must be typed")
        if self.refinement is not None:
            self.refinement.retire(cause.value)
        self.executor.request_stop(cause, current_action_affected=current_action_affected)
        if self.coordinator is not None:
            self.coordinator.cancel_work(f"route_stop_{cause.value}")

    def requires_safe_handoff(self, frame: NavigationFrame) -> bool:
        return self.executor.requires_safe_handoff(frame)

    def changes_since_admission(self, frame: NavigationFrame) -> tuple[BlockPos, ...]:
        """Exclude the delta of the observation already used to admit this route."""
        if (frame.session.value == self.route.world_session
                and frame.body.sequence_id == self.route.admission_observation_sequence_id):
            return ()
        return frame.changed_cells

    def advance(
        self, frame: NavigationFrame,
        ledger: InputApplicationLedger | None,
        anchor: StateAnchor | None, *,
        conditioned_yaw_delta_degrees: float | None = None,
        allow_grounded_reprepare: bool = False,
        result_poll_sequence: int | None = None,
        current_scope: AsyncComputationScope | None = None,
        remaining_damage_points: float | None = None,
    ) -> RouteAdvance:
        """Advance the installed movement owner exactly once for this frame."""
        changes = self.changes_since_admission(frame)
        if changes != frame.changed_cells:
            frame = replace(frame, changed_cells=changes)
        executor_route = getattr(self.executor, "route", None)
        start_index = self.action_index
        action = (None if executor_route is None
                  or not 0 <= start_index < len(executor_route.actions)
                  else executor_route.actions[start_index])
        conditioned_walk = (
            conditioned_yaw_delta_degrees is not None
            and action is not None
            and action_spec(action).accepts_route_look_binding(action)
        )
        movement_yaw = None
        if conditioned_walk:
            yaw = frame.body.yaw_radians + math.radians(
                conditioned_yaw_delta_degrees,
            )
            movement_yaw = math.atan2(math.sin(yaw), math.cos(yaw))
        if self.coordinator is not None and anchor is not None and ledger is not None:
            decision = self.coordinator.decide(
                frame, anchor, ledger,
                PhysicsWorldView(frame.world, JAVA_1_21_RULESET, query_cache=
                                 WorldQueryCache.for_proposal(frame.world, frame.body.sequence_id)),
                changed_cells=frame.changed_cells,
                current_scope=current_scope,
                movement_yaw_radians=movement_yaw,
                remaining_damage_points=remaining_damage_points,
                allow_grounded_reprepare=allow_grounded_reprepare,
                result_poll_sequence=result_poll_sequence,
            )
        else:
            decision = self.executor.decide(
                frame, state_anchor=anchor, input_ledger=ledger,
                movement_yaw_radians=movement_yaw,
                remaining_damage_points=remaining_damage_points,
            )
        progress_validation = None
        executor_route = getattr(self.executor, "route", None)
        if (executor_route is self.route.action_route
                and (decision.state is ActionRouteState.RUNNING
                     or (decision.state is ActionRouteState.COMPLETE
                         and decision.route_progress_evidence is not None))):
            assert self.tracker is not None
            progress_validation = self.tracker.record_progress(
                decision.action_index,
                decision.route_progress_evidence,
                observation_sequence_id=frame.body.sequence_id,
            )
        decided_actions = (
            executor_route.actions[start_index:decision.action_index + 1]
            if (executor_route is not None
                and 0 <= start_index <= decision.action_index < len(executor_route.actions))
            else ()
        )
        conditioned_walk = (
            conditioned_walk
            and bool(decided_actions)
            and all(action_spec(item).accepts_route_look_binding(item) for item in decided_actions)
        )
        return RouteAdvance(
            self, decision, conditioned_walk, progress_validation,
        )

    def stop_protection(
        self, previous: RouteAdvance, frame: NavigationFrame,
        anchor: StateAnchor | None, *, input_ledger: InputApplicationLedger | None = None,
        remaining_damage_points: float | None = None,
    ) -> RouteAdvance:
        if previous.control is not self:
            raise ContractViolation("stop protection belongs to another route")
        return replace(previous, decision=self.executor.stop_protection(
            previous.decision, frame, state_anchor=anchor, input_ledger=input_ledger,
            remaining_damage_points=remaining_damage_points,
        ), conditioned_ordinary_walk=False)

    def retire_replaced_admission_proof(self, advance: RouteAdvance) -> None:
        """Called only for the selected incumbent after its current ground proof."""
        decision = advance.decision
        controller = getattr(self.executor, "_controller", None)
        evidence = decision.route_progress_evidence
        if (advance.control is not self
                or evidence is None or evidence.action_index != 0
                or decision.action_index != 0
                or decision.state is not ActionRouteState.RUNNING
                or decision.movement == MovementV1()
                or advance.progress_validation is None
                or advance.progress_validation.disposition is not ActiveRouteValidationDisposition.CONTINUE
                or not isinstance(controller, FixedRouteController)
                or not controller.has_current_ground_lease_proof(evidence.observation_sequence_id)):
            return
        assert self.tracker is not None
        self.tracker.retire_admission_proof(evidence)

    def decide(
        self, frame: NavigationFrame,
        ledger: InputApplicationLedger | None,
        anchor: StateAnchor | None, *,
        movement: MovementV1 | None = None,
        look: LookV1 | None = None,
        reason: str | None = None,
    ) -> BodyControlDecision:
        """Wrap a route decision already computed by its movement owner."""
        if movement is None or reason is None:
            raise ContractViolation("route decision requires movement and reason")
        handoff = HandoffEvidence(
            self.owner_id, frame.session, HandoffDisposition.RETAIN,
            frame.body.sequence_id,
            None if ledger is None else ledger.latest_movement_tick_id,
            movement, reason,
        )
        return BodyControlDecision(movement, look, handoff)

    def safe_to_release(
        self, frame: NavigationFrame,
        ledger: InputApplicationLedger | None,
        anchor: StateAnchor | None, *, input_floor: int,
    ) -> HandoffEvidence:
        reason = "body_owner_still_active"
        quiescent = False
        if self.executor.state not in _TERMINAL_ROUTE_STATES:
            reason = "route_controller_retains_body"
        else:
            release = evaluate_body_release(
                frame, ledger, anchor, input_floor=input_floor,
                query_cache=WorldQueryCache.for_proposal(frame.world, frame.body.sequence_id),
            )
            quiescent, reason = release.can_release, release.reason
        return HandoffEvidence(
            self.owner_id, frame.session,
            HandoffDisposition.QUIESCENT if quiescent
            else HandoffDisposition.RETAIN,
            frame.body.sequence_id,
            None if ledger is None else ledger.latest_movement_tick_id,
            MovementV1(), reason,
        )
