"""One-frame body ownership for navigation's route and edge acquisition."""
from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass
from enum import StrEnum

from mc2p.contracts.action_v1 import MovementV1
from mc2p.contracts.common import ContractViolation
from mc2p.motion_nav.body_control import (
    BodyControlDecision, BodyControlActivity, BodyControlPhase,
    BodyController, HandoffDisposition, HandoffEvidence,
    StopCause,
)
from mc2p.motion_nav.probe_body_controller import ProbeBodyController, ProbeOutcome
from mc2p.motion_nav.route_body_controller import RouteAdvance, RouteControl
from mc2p.motion_nav.action_route_executor import ActionRouteDecision, ActionRouteState
from mc2p.motion_nav.action_route import WalkSegment
from mc2p.motion_nav.actions.registry import action_spec
from mc2p.motion_nav.actions.walk import is_ordinary_walk_segment
from mc2p.motion_nav.fixed_route import FixedRouteConfig
from mc2p.motion_nav.landing_edge_probe import LandingEdgeProbeState
from mc2p.motion_nav.online_motion import (
    GroundHandoffAnchor, InputApplicationLedger, InputApplicationStatus,
    InputResponsibilityDisposition,
    StateAnchor, assess_input_responsibility,
)
from mc2p.motion_nav.runtime_adapter import NavigationFrame
from mc2p.motion_nav.async_work import AsyncComputationScope
from mc2p.motion_nav.safety import evaluate_body_release
from mc2p.motion_nav.route_validation import (
    ActiveRouteValidation,
    ActiveRouteValidationDisposition,
    RouteValidationBudget,
)
from mc2p.motion_nav.world_model import BlockPos, WorldQueryCache


_TERMINAL_DECISIONS = frozenset({
    ActionRouteState.COMPLETE, ActionRouteState.CANCELLED,
    ActionRouteState.FAILED, ActionRouteState.BLOCKED,
    ActionRouteState.UNSUPPORTED, ActionRouteState.INPUT_LOST,
    ActionRouteState.NEEDS_REPLAN,
})
_REJECTED_CANDIDATE_STATES = _TERMINAL_DECISIONS - {
    ActionRouteState.COMPLETE, ActionRouteState.CANCELLED,
}


class BodySelectionKind(StrEnum):
    ROUTE = "route"
    INCUMBENT_PREFIX = "incumbent_prefix"
    CANDIDATE_WAIT = "candidate_wait"
    PROBE_STOP = "probe_stop"


@dataclass(frozen=True, slots=True)
class BodyFrameAdvance:
    """Raw route facts; Session still owns candidate recovery and risk."""

    route_advance: RouteAdvance
    waiting_candidate: RouteAdvance | None = None
    rejected_candidate: RouteAdvance | None = None
    route_validation: BodyRouteValidation | None = None


@dataclass(frozen=True, slots=True)
class BodyRouteValidation:
    observation_sequence_id: int
    incumbent: ActiveRouteValidation | None
    pending: ActiveRouteValidation | None
    pending_optional: bool = False


@dataclass(frozen=True, slots=True)
class BodyFrameResult:
    """The one controller chosen for this frame; selection is not takeover."""

    kind: BodySelectionKind
    controller: RouteControl | ProbeBodyController
    route_advance: RouteAdvance
    decision: ActionRouteDecision
    incumbent_route: RouteControl | None
    pending_route: RouteControl | None
    handoff: HandoffEvidence | None = None
    waiting_candidate: RouteAdvance | None = None


class ExecutionSupervisor:
    """Own the active acquisition while an admitted route remains queued."""

    def __init__(self, *, route_admitter=None, rolling_guard=None) -> None:
        self._refinement_admitter = route_admitter
        self._rolling_guard = rolling_guard
        self._probe: ProbeBodyController | None = None
        self._last_handoff: HandoffEvidence | None = None
        self._last_handoff_controller: BodyController | None = None
        self._route: RouteControl | None = None
        self._pending_route: RouteControl | None = None
        self._route_input_floor = 0
        self._pending_route_input_floor = 0
        self._support_fraction: float | None = None
        self._async_history = deque(maxlen=64)
        self._selected_route_input: tuple[RouteControl, int, int | None, BodyControlPhase | None] | None = None
        self._last_offer_diagnostic: dict | None = None

    def record_selected_route_input(
        self, control: RouteControl, action_index: int, *,
        control_sequence: int | None = None,
        body_phase: BodyControlPhase | None = None,
    ) -> None:
        """Record an actual Runtime selection, never a prepared proposal."""
        if control is not self._route and control is not self._pending_route:
            raise ContractViolation("selected route input belongs to another owner")
        self._selected_route_input = (control, action_index, control_sequence, body_phase)

    @property
    def last_offer_diagnostic(self) -> dict | None:
        """Last responsibility gate result; never consulted for control."""
        return self._last_offer_diagnostic

    def route_has_selected_input(self, control: RouteControl, action_index: int | None) -> bool:
        selected = self._selected_route_input
        return (action_index is not None and selected is not None
                and (control is self._route or control is self._pending_route)
                and selected[0] is control and selected[1] == action_index)

    @property
    def async_work_diagnostics(self):
        current = tuple(control.coordinator.async_diagnostics
                        for control in (self._route, self._pending_route)
                        if control is not None and control.coordinator is not None)
        return tuple(self._async_history) + current

    def _retire_control_work(self, control, cause) -> None:
        if self._selected_route_input is not None and self._selected_route_input[0] is control:
            self._selected_route_input = None
        control.request_stop(cause)
        if control.coordinator is not None:
            self._async_history.append(control.coordinator.async_diagnostics)

    @property
    def route(self) -> RouteControl | None:
        return self._pending_route or self._route

    @property
    def incumbent_route(self) -> RouteControl | None:
        return self._route

    @property
    def effective_dependencies(self) -> tuple[BlockPos, ...]:
        return tuple(sorted({
            position
            for control in (self._route, self._pending_route)
            if control is not None
            for position in control.effective_dependencies
        }))

    def has_owned_body_control(self, *, route_source_bound: bool) -> bool:
        """Read actual retained objects, independent of diagnostic labels."""
        return (self._probe is not None and self._probe.probe.owned) or (
            self._route is not None and route_source_bound)

    def activities(self, frame: NavigationFrame, decision=None, *, source_bound=True):
        """Report current owned objects; past handoffs confer no ownership."""
        result = []
        if self._probe is not None and self._probe.probe.owned:
            result.append(BodyControlActivity(frame.session, frame.body.sequence_id,
                self._probe.owner_id, None, None, None,
                BodyControlPhase.STOPPING if self._probe.probe.state is LandingEdgeProbeState.STOPPING
                else BodyControlPhase.ACQUISITION))
        if self._route is not None and source_bound:
            result.append(self._route.activity(frame, decision))
        return tuple(result)

    @property
    def has_pending_route(self) -> bool:
        return self._pending_route is not None

    def control_by_id(self, route_id: str) -> RouteControl | None:
        for control in (self._pending_route, self._route):
            if control is not None and control.route.route_id == route_id:
                return control
        return None

    def discard_pending_route(self) -> None:
        if self._pending_route is not None:
            self._retire_control_work(self._pending_route, StopCause.ROUTE_REPLACED)
        self._pending_route = None
        self._pending_route_input_floor = 0

    def advance_body(
        self, frame: NavigationFrame,
        ledger: InputApplicationLedger | None,
        anchor: StateAnchor | None, *,
        conditioned_yaw_delta_degrees: float | None = None,
        allow_grounded_reprepare: bool = False,
        result_poll_sequence: int | None = None,
        current_scope: AsyncComputationScope | None = None,
        remaining_damage_points: float | None = None,
    ) -> BodyFrameAdvance:
        self._offer_rolling_refinement(frame, ledger, anchor, current_scope)
        validation = self._validate_routes(frame)
        control = self.route
        if control is None:
            raise ContractViolation("body advancement requires an admitted route")
        if self._probe is not None and self._probe.probe.owned:
            # Probe control is proved under the observed view, including the
            # route's first command that has yet to win Runtime selection.
            conditioned_yaw_delta_degrees = None
        advance = control.advance(
            frame, ledger, anchor,
            conditioned_yaw_delta_degrees=conditioned_yaw_delta_degrees,
            allow_grounded_reprepare=(allow_grounded_reprepare
                                     and not self.has_pending_route),
            result_poll_sequence=result_poll_sequence,
            current_scope=current_scope,
            remaining_damage_points=remaining_damage_points,
        )
        if control is self._route and control.refinement is not None:
            if self._rolling_guard is not None and not self._rolling_guard(control.route, frame, False):
                control.refinement.retire("task_or_planning_changed")
            else:
                control.refinement.advance(frame, advance.decision, current_scope,
                    physics_state=None if anchor is None else anchor.physics_state)
        progress = advance.progress_validation
        if (control is self._route
                and self.route_has_selected_input(control, control.action_index)):
            control.retire_replaced_admission_proof(advance)
        if (progress is not None
                and progress.disposition
                    is ActiveRouteValidationDisposition.STOP):
            if control is self._pending_route:
                self._retire_control_work(
                    control, StopCause.DEPENDENCY_CHANGED,
                )
                self._pending_route = None
                self._pending_route_input_floor = 0
                validation = BodyRouteValidation(
                    frame.body.sequence_id, validation.incumbent, progress,
                    control.route.refinement_parent_id is not None,
                )
                return self._advance_incumbent_prefix(
                    advance, frame, ledger, anchor,
                    conditioned_yaw_delta_degrees=(
                        conditioned_yaw_delta_degrees
                    ),
                    result_poll_sequence=result_poll_sequence,
                    current_scope=current_scope,
                    remaining_damage_points=remaining_damage_points,
                    route_validation=validation,
                )
            control.request_stop(StopCause.DEPENDENCY_CHANGED)
            advance = control.stop_protection(advance, frame, anchor, input_ledger=ledger,
                                              remaining_damage_points=remaining_damage_points)
            validation = BodyRouteValidation(
                frame.body.sequence_id, progress, validation.pending,
            )
        if self._pending_route is None:
            return BodyFrameAdvance(advance, route_validation=validation)
        if advance.decision.state in _REJECTED_CANDIDATE_STATES:
            self.discard_pending_route()
            # Session must route this fact before the incumbent advances:
            # denied recovery may have requested stopping in the same frame.
            return BodyFrameAdvance(
                advance, advance, advance, validation,
            )
        if advance.decision.submit_input:
            return BodyFrameAdvance(advance, route_validation=validation)
        return self._advance_incumbent_prefix(
            advance, frame, ledger, anchor,
            conditioned_yaw_delta_degrees=conditioned_yaw_delta_degrees,
            result_poll_sequence=result_poll_sequence,
            current_scope=current_scope,
            remaining_damage_points=remaining_damage_points,
            route_validation=validation,
        )

    def _offer_rolling_refinement(self, frame, ledger, anchor, current_scope):
        incumbent = self._route
        if (incumbent is None or incumbent.refinement is None
                or self._pending_route is not None or self._refinement_admitter is None):
            return
        work = incumbent.refinement
        if self._rolling_guard is not None and not self._rolling_guard(incumbent.route, frame, False):
            work.retire("task_or_planning_changed")
            return
        if not work.can_offer(frame, current_scope):
            return
        changed = frame.world.changes_since(work.ready.geometry_revision)
        if changed is None:
            work.retire("change_history_unavailable")
            return
        admitted = self._refinement_admitter.admit_surface(
            work.ready, frame, expected_request_id=incumbent.route.source_request_id,
            goal_id=incumbent.route.goal_id, goal_revision=incumbent.route.goal_revision,
            changed_cells=tuple(changed), connection_fallback_allowed=True,
            refinement_revision=incumbent.route.route_revision+1,
            refinement_cursor=work.next_cursor, refinement_parent_id=incumbent.route.route_id)
        if admitted.route is None:
            work.retire("admission_rejected")
            return
        remaining = incumbent.executor.remaining_ground_length(frame)
        if (remaining is None
                or admitted.route.fixed_route_length_blocks + .05 >= remaining):
            work.retire("no_remaining_saving")
            return
        first = admitted.route.action_route.actions[0]
        points = action_spec(first).following_fixed_route(first).points
        x, _, z = frame.body.position
        vx, _, vz = frame.body.velocity_blocks_per_second
        target = next((p for p in points[1:]
                       if math.hypot(p.x-x, p.z-z) > 1.e-9), None)
        if (target is not None
                and math.hypot(vx, vz) > FixedRouteConfig().stopped_speed_blocks_per_second
                and vx*(target.x-x) + vz*(target.z-z) < 0.):
            work.retire("reverse_connection")
            return
        if self._rolling_guard is not None and not self._rolling_guard(admitted.route, frame, True):
            work.retire("risk_rejected")
            return
        from mc2p.motion_nav.action_route_executor import ActionRouteExecutor
        executor = ActionRouteExecutor(incumbent.executor.ground_profile,
            incumbent.executor.action_profiles, incumbent.executor.ground_modes,
            goal_motion_sprint_state=incumbent.executor.goal_motion_sprint_state,
            goal_motion=(incumbent.executor.goal_motion
                         if admitted.route.goal_state == incumbent.route.goal_state
                         and admitted.route.goal_revision == incumbent.route.goal_revision
                         else None))
        executor.start(admitted.route.action_route, frame)
        successor = RouteControl(admitted.route, executor)
        if self.offer_route(successor, frame, ledger, anchor):
            work.retire("offered")
        else:
            work.retire("handoff_unavailable")
            successor.request_stop(StopCause.ROUTE_REPLACED)

    def _validate_routes(self, frame: NavigationFrame) -> BodyRouteValidation:
        """Validate incumbent then pending under one per-frame query budget."""
        if type(frame) is not NavigationFrame:
            raise ContractViolation("route validation requires a navigation frame")
        incumbent_control = self._route
        pending_control = self._pending_route
        budget = (
            None if not frame.changed_cells else RouteValidationBudget(4)
        )
        cache = (
            None if not frame.changed_cells else WorldQueryCache(frame.world)
        )

        def validate(
            control: RouteControl | None,
        ) -> ActiveRouteValidation | None:
            if control is None:
                return None
            assert control.tracker is not None
            kwargs = {
                "ground_profile": getattr(
                    control.executor, "ground_profile", None,
                ),
                "ground_modes": getattr(control.executor, "ground_modes", None),
                "action_index": control.action_index,
                "expected_identity": control.validation_identity,
            }
            changes = control.changes_since_admission(frame)
            if changes:
                kwargs.update(query_cache=cache, budget=budget)
            return control.tracker.validate(
                frame.world, changes, **kwargs,
            )

        incumbent = validate(incumbent_control)
        if (incumbent is not None
                and incumbent.disposition
                    is ActiveRouteValidationDisposition.STOP):
            assert incumbent_control is not None
            incumbent_control.request_stop(
                StopCause.DEPENDENCY_CHANGED,
                current_action_affected=incumbent.current_action_affected,
            )
        pending = validate(pending_control)
        if (pending is not None
                and pending.disposition
                    is ActiveRouteValidationDisposition.STOP):
            assert pending_control is not None
            self._retire_control_work(
                pending_control, StopCause.DEPENDENCY_CHANGED,
            )
            self._pending_route = None
            self._pending_route_input_floor = 0
        return BodyRouteValidation(
            frame.body.sequence_id, incumbent, pending,
            pending_control is not None and pending_control.route.refinement_parent_id is not None,
        )

    def continue_rejected_candidate(
        self, advance: BodyFrameAdvance, frame: NavigationFrame,
        ledger: InputApplicationLedger | None,
        anchor: StateAnchor | None, *,
        conditioned_yaw_delta_degrees: float | None = None,
        result_poll_sequence: int | None = None,
        current_scope: AsyncComputationScope | None = None,
        remaining_damage_points: float | None = None,
    ) -> BodyFrameAdvance:
        """Resume only after Session routes the typed candidate rejection."""
        if (advance.rejected_candidate is None
                or advance.route_advance is not advance.rejected_candidate):
            raise ContractViolation("continuation requires an unadvanced rejection")
        if self._probe is not None and self._probe.probe.owned:
            conditioned_yaw_delta_degrees = None
        return self._advance_incumbent_prefix(
            advance.rejected_candidate, frame, ledger, anchor,
            conditioned_yaw_delta_degrees=conditioned_yaw_delta_degrees,
            result_poll_sequence=result_poll_sequence,
            current_scope=current_scope,
            remaining_damage_points=remaining_damage_points,
            rejected=advance.rejected_candidate,
            route_validation=advance.route_validation,
        )

    def _advance_incumbent_prefix(
        self, candidate: RouteAdvance, frame: NavigationFrame,
        ledger: InputApplicationLedger | None,
        anchor: StateAnchor | None, *,
        conditioned_yaw_delta_degrees: float | None,
        result_poll_sequence: int | None,
        rejected: RouteAdvance | None = None,
        current_scope: AsyncComputationScope | None = None,
        remaining_damage_points: float | None = None,
        route_validation: BodyRouteValidation | None = None,
    ) -> BodyFrameAdvance:
        incumbent = self._route
        assert incumbent is not None
        # A waiting successor never retires the existing input owner.
        prefix = incumbent.advance(
            frame, ledger, anchor,
            conditioned_yaw_delta_degrees=conditioned_yaw_delta_degrees,
            allow_grounded_reprepare=False,
            result_poll_sequence=result_poll_sequence,
            current_scope=current_scope,
            remaining_damage_points=remaining_damage_points,
        )
        progress = prefix.progress_validation
        if self.route_has_selected_input(incumbent, incumbent.action_index):
            incumbent.retire_replaced_admission_proof(prefix)
        if (progress is not None
                and progress.disposition
                    is ActiveRouteValidationDisposition.STOP):
            incumbent.request_stop(StopCause.DEPENDENCY_CHANGED)
            prefix = incumbent.stop_protection(prefix, frame, anchor, input_ledger=ledger,
                                                remaining_damage_points=remaining_damage_points)
            route_validation = BodyRouteValidation(
                frame.body.sequence_id,
                progress,
                (None if route_validation is None
                 else route_validation.pending),
            )
        return BodyFrameAdvance(
            prefix, candidate, rejected, route_validation,
        )

    def select_body(
        self, advance: BodyFrameAdvance, checked_decision: ActionRouteDecision,
        frame: NavigationFrame,
        ledger: InputApplicationLedger | None,
        anchor: StateAnchor | None,
    ) -> BodyFrameResult:
        """Select after Session applies task risk; never publish task results."""
        if (advance.rejected_candidate is not None
                and advance.route_advance is advance.rejected_candidate):
            raise ContractViolation("candidate rejection must be routed before body selection")
        control = advance.route_advance.control
        if (self._probe is not None and self._probe.probe.owned
                and self._probe.probe.state is LandingEdgeProbeState.STOPPING):
            # Planning can request a probe stop after this frame's initial
            # handoff pass. Its protection takes precedence over route facts,
            # including a neutral RUNNING route without a waiting candidate.
            return BodyFrameResult(BodySelectionKind.PROBE_STOP, self._probe,
                advance.route_advance, checked_decision,
                self._route, self._pending_route,
                waiting_candidate=advance.waiting_candidate)
        if advance.waiting_candidate is None:
            return BodyFrameResult(BodySelectionKind.ROUTE, control,
                advance.route_advance, checked_decision,
                self._route, self._pending_route)
        release = None
        if checked_decision.state in _TERMINAL_DECISIONS:
            if self._probe is not None and self._probe.probe.owned:
                return BodyFrameResult(BodySelectionKind.PROBE_STOP, self._probe,
                    advance.route_advance, checked_decision,
                    self._route, self._pending_route,
                    waiting_candidate=advance.waiting_candidate)
            release = self.incumbent_release_evidence(frame, ledger, anchor)
            if release.disposition is HandoffDisposition.QUIESCENT:
                return BodyFrameResult(BodySelectionKind.CANDIDATE_WAIT, control,
                    advance.route_advance, checked_decision,
                    self._route, self._pending_route, release,
                    advance.waiting_candidate)
        return BodyFrameResult(BodySelectionKind.INCUMBENT_PREFIX, control,
            advance.route_advance, checked_decision,
            self._route, self._pending_route, release,
            advance.waiting_candidate)

    def stop_protection(
        self, advance: BodyFrameAdvance, frame: NavigationFrame,
        ledger: InputApplicationLedger | None,
        anchor: StateAnchor | None, *,
        current_scope: AsyncComputationScope | None = None,
        remaining_damage_points: float | None = None,
    ) -> BodyFrameAdvance:
        """Keep the real incumbent after Session accepts the ending request."""
        incumbent = self._route
        if incumbent is None:
            raise ContractViolation("stop protection requires a retained incumbent")
        if incumbent is advance.route_advance.control:
            protected = incumbent.stop_protection(advance.route_advance, frame, anchor, input_ledger=ledger,
                                                  remaining_damage_points=remaining_damage_points)
        else:
            # A refused pending route never owned input.  Its predecessor was
            # not advanced this frame and now supplies its normal cancel step.
            protected = incumbent.advance(frame, ledger, anchor, current_scope=current_scope,
                                          remaining_damage_points=remaining_damage_points)
        return BodyFrameAdvance(
            protected, route_validation=advance.route_validation,
        )

    def request_route_stop(self, cause: StopCause) -> None:
        self.discard_pending_route()
        if self._route is not None:
            self._route.request_stop(cause)

    def offer_route(
        self, candidate: RouteControl, frame: NavigationFrame,
        ledger: InputApplicationLedger | None = None,
        anchor: StateAnchor | None = None,
    ) -> bool:
        if type(candidate) is not RouteControl:
            raise ContractViolation("route successor must be typed")
        if candidate.route.world_session != frame.session.value:
            raise ContractViolation("route successor belongs to another world")
        if self._pending_route is candidate:
            return True
        if self._pending_route is not None:
            # A pending route has not won Runtime arbitration, so none of its
            # commands can own the body.  A newer admitted route may replace
            # that candidate while the incumbent keeps moving.  Retaining the
            # older candidate would either execute a superseded target or make
            # moving-target goal revisions crash the whole Runtime.
            self.discard_pending_route()
        if self._route is None:
            self._route = candidate
            self._route_input_floor = max(
                (record.control_sequence for record in ledger.snapshot()),
                default=0,
            ) if ledger is not None else 0
            return True
        if (anchor is None and ledger is not None and frame.body.is_on_ground
                and frame.body.movement_tick_id is not None
                and self._is_ordinary_ground_route(self._route)
                and self._is_ordinary_ground_route(candidate)):
            anchor = GroundHandoffAnchor(
                frame.session, frame.body.sequence_id, frame.body.movement_tick_id,
            )
        responsibility = assess_input_responsibility(
            ledger, anchor,
            previous_sequence_floor=self._route_input_floor,
        )
        transferable = responsibility.disposition in {
            InputResponsibilityDisposition.CLEAR,
            InputResponsibilityDisposition.TRANSFERABLE_FROM_CURRENT_ANCHOR,
        }
        ground_lease = (
            responsibility.disposition is InputResponsibilityDisposition.IN_FLIGHT
            and self._can_replace_ground_lease(
                candidate, frame, ledger, anchor, responsibility.blocking_sequences,
            )
        )
        branch = (
            "missing_ledger" if ledger is None else
            "missing_anchor" if anchor is None else
            "input_responsibility_" + responsibility.disposition.value
            if not transferable and not ground_lease else
            "incumbent_requires_safe_handoff" if self._route.requires_safe_handoff(frame) else
            "sampled_ground_lease" if ground_lease else "accepted_gates"
        )
        accepted = (ledger is not None and anchor is not None
                    and (transferable or ground_lease)
                    and not self._route.requires_safe_handoff(frame))
        self._last_offer_diagnostic = {
            "offered": accepted,
            "branch": branch,
            "blocking_records": tuple({
                "control_sequence": record.control_sequence,
                "status": record.status.value,
                "applied_ticks": record.applied_ticks,
                "remaining_lease_ticks": (None if anchor is None else
                    max(0, record.requested_last_tick - anchor.movement_tick_id)),
            } for record in (() if ledger is None else ledger.snapshot())
                if record.control_sequence in responsibility.blocking_sequences),
        }
        if not accepted:
            return False
        self._pending_route = candidate
        self._pending_route_input_floor = max(
            (record.control_sequence for record in ledger.snapshot()),
            default=0,
        )
        return True

    @staticmethod
    def _is_ordinary_ground_route(control: RouteControl) -> bool:
        return all(is_ordinary_walk_segment(action)
                   for action in control.route.action_route.actions)

    def _can_replace_ground_lease(
        self, candidate: RouteControl, frame: NavigationFrame,
        ledger: InputApplicationLedger | None, anchor: StateAnchor | GroundHandoffAnchor | None,
        blocking_sequences: tuple[int, ...],
    ) -> bool:
        """Permit the same sampled ground-input overlap as an ordinary frame.

        This admits a candidate, without resolving any ledger responsibility.
        A delayed successor may consume the remainder of this unchanged lease.
        """
        incumbent = self._route
        selected = self._selected_route_input
        if (incumbent is None or ledger is None or anchor is None
                or selected is None or selected[0] is not incumbent
                or selected[1] != incumbent.action_index
                or selected[2] is None or blocking_sequences != (selected[2],)
                or selected[3] is not BodyControlPhase.TRACKING
                or incumbent.executor.state is not ActionRouteState.RUNNING
                or not frame.body.is_on_ground
                or (isinstance(anchor, StateAnchor) and not anchor.physics_state.on_ground)
                or anchor.session != frame.session
                or anchor.observation_sequence_id != frame.body.sequence_id
                or anchor.movement_tick_id != ledger.latest_movement_tick_id
                or any(record.session == frame.session
                       and record.status is InputApplicationStatus.AMBIGUOUS
                       for record in ledger.snapshot())
                or (self._probe is not None and self._probe.probe.owned)
                or incumbent.requires_safe_handoff(frame)
                or type(incumbent.route.action_route.actions[incumbent.action_index]) is not WalkSegment
                or type(candidate.route.action_route.actions[0]) is not WalkSegment
                or (incumbent.coordinator is not None
                    and (incumbent.coordinator.recovering_grounded_entry
                         or incumbent.coordinator.retry_ledger.active_recovery_id is not None))):
            return False
        record = ledger.record(selected[2])
        if (record is None or record.session != frame.session
                or record.status is not InputApplicationStatus.PARTIALLY_APPLIED
                or record.action.safe_default is not None
                or record.action.cancel_request_sequence_id is not None
                or record.action.movement.jump
                or not record.applied_ticks
                or not record.requested_first_tick <= anchor.movement_tick_id < record.requested_last_tick):
            return False
        expected = tuple(range(record.requested_first_tick, anchor.movement_tick_id + 1))
        movement = record.action.movement
        return (record.applied_ticks == expected
                and all((sample.forward, sample.strafe, sample.jump, sample.sneak, sample.sprint)
                        == (movement.forward, movement.strafe, movement.jump, movement.sneak, movement.sprint)
                        for sample in record.samples))

    def adopt_route_selection(
        self, frame: NavigationFrame, *, selected: bool,
        control_sequence: int | None = None,
        movement: MovementV1 | None = None,
        movement_tick_id: int | None = None,
    ) -> HandoffEvidence | None:
        successor = self._pending_route
        if successor is None:
            return None
        if not selected:
            self.discard_pending_route()
            return None
        if (control_sequence is None or movement is None
                or movement == MovementV1()):
            raise ContractViolation("route transfer requires selected movement")
        predecessor = self._route
        assert predecessor is not None
        handoff = HandoffEvidence(
            predecessor.owner_id, frame.session,
            HandoffDisposition.TRANSFERABLE,
            frame.body.sequence_id, movement_tick_id, movement,
            "selected_successor_route_command",
            successor.route.route_id, control_sequence,
            successor.route.route_revision,
            successor.action_index,
        )
        self._retire_control_work(predecessor, StopCause.ROUTE_REPLACED)
        self._route = successor
        self._route_input_floor = self._pending_route_input_floor
        self._pending_route = None
        self._last_handoff = handoff
        return handoff

    def accept_route_completion(self, control: RouteControl) -> None:
        if control is not self._pending_route:
            return
        assert control.executor.state is ActionRouteState.COMPLETE
        predecessor = self._route
        assert predecessor is not None
        self._retire_control_work(predecessor, StopCause.ROUTE_REPLACED)
        # Completion without selected movement still carries the predecessor's
        # input responsibility through the normal body release check.
        self._route = control
        self._pending_route = None
        self._pending_route_input_floor = 0

    def evaluate_quiescence(
        self, frame: NavigationFrame,
        ledger: InputApplicationLedger | None,
        anchor: StateAnchor | None,
    ) -> HandoffEvidence:
        route = self._route
        probe = self._probe
        owner = (
            probe.owner_id
            if probe is not None and probe.probe.owned else
            (route.owner_id if route is not None else "navigation-session")
        )
        if probe is not None and probe.probe.owned:
            evidence = probe.safe_to_release(
                frame, ledger, anchor, input_floor=0,
            )
            self._last_handoff = evidence
            self._last_handoff_controller = probe
            return evidence
        if route is not None:
            evidence = route.safe_to_release(
                frame, ledger, anchor, input_floor=self._route_input_floor,
            )
            self._last_handoff = evidence
            self._last_handoff_controller = route
            return evidence
        release = evaluate_body_release(
            frame, ledger, anchor, input_floor=self._route_input_floor,
            query_cache=WorldQueryCache.for_proposal(frame.world, frame.body.sequence_id),
        )
        quiescent, reason = release.can_release, release.reason
        handoff = HandoffEvidence(
            owner, frame.session,
            HandoffDisposition.QUIESCENT if quiescent
            else HandoffDisposition.RETAIN,
            frame.body.sequence_id,
            None if ledger is None else ledger.latest_movement_tick_id,
            MovementV1(), reason,
        )
        self._last_handoff = handoff
        self._last_handoff_controller = None
        return handoff


    def incumbent_release_evidence(
        self, frame: NavigationFrame,
        ledger: InputApplicationLedger | None,
        anchor: StateAnchor | None,
    ) -> HandoffEvidence:
        """Check only the installed predecessor while a successor waits."""
        if self._route is None:
            raise ContractViolation("execution supervisor has no incumbent route")
        evidence = self._route.safe_to_release(
            frame, ledger, anchor, input_floor=self._route_input_floor,
        )
        self._last_handoff = evidence
        self._last_handoff_controller = self._route
        return evidence

    def retire_route(
        self, frame: NavigationFrame,
        ledger: InputApplicationLedger | None,
        anchor: StateAnchor | None,
    ) -> bool:
        if self._pending_route is not None:
            return False
        if self._route is None:
            return True
        evidence = self.evaluate_quiescence(frame, ledger, anchor)
        if (evidence.disposition is not HandoffDisposition.QUIESCENT
                or evidence.owner_id != self._route.owner_id):
            return False
        self._retire_control_work(self._route, StopCause.CLOSED)
        self._route = None
        self._route_input_floor = 0
        return True

    def transfer_body_to_successor(self, reason: str, *, input_floor: int) -> None:
        """Retire navigation controls after another owner accepted the body."""
        for control in (self._pending_route, self._route):
            if control is not None:
                self._retire_control_work(control, StopCause.CANCELLED)
        if self._probe is not None:
            self._probe.probe.end(reason)
        self._pending_route = None
        self._route = None
        self._probe = None
        self._selected_route_input = None
        self._pending_route_input_floor = 0
        self._route_input_floor = input_floor
        self._last_handoff = None
        self._last_handoff_controller = None

    @property
    def probe(self):
        return None if self._probe is None else self._probe.probe

    @probe.setter
    def probe(self, value) -> None:
        if (self._probe is not None and self._probe.probe.owned
                and value is not self._probe.probe):
            raise ContractViolation("cannot discard an active body acquisition")
        self._probe = None if value is None else ProbeBodyController(value)
        self._last_handoff = None
        self._last_handoff_controller = None

    @property
    def last_handoff(self) -> HandoffEvidence | None:
        return self._last_handoff

    def request_probe_stop(self, cause: StopCause) -> bool:
        if type(cause) is not StopCause:
            raise ContractViolation("body stop cause must be typed")
        if self._probe is None or not self._probe.probe.owned:
            return False
        self._probe.request_stop(cause)
        self._last_handoff = None
        self._last_handoff_controller = None
        return True

    def decide_probe(
        self, frame: NavigationFrame,
        ledger: InputApplicationLedger | None,
        anchor: StateAnchor | None,
    ) -> BodyControlDecision:
        controller = self._probe
        if controller is None:
            raise ContractViolation("supervisor has no edge acquisition")
        decision = controller.decide(frame, ledger, anchor)
        self._last_handoff = decision.handoff
        self._last_handoff_controller = controller
        return decision

    def probe_outcome(self, frame: NavigationFrame) -> ProbeOutcome | None:
        return None if self._probe is None else self._probe.outcome(frame)

    def finish_probe_release(self, frame: NavigationFrame) -> ProbeOutcome | None:
        if self._probe is None or not self._probe.probe.finish_release(frame):
            return None
        return self._probe.outcome(frame)

    def retire_quiescent_probe(self, frame: NavigationFrame) -> None:
        if self._probe is None:
            return
        if (self._last_handoff is None
                or self._last_handoff_controller is not self._probe
                or self._last_handoff.world_session != frame.session
                or self._last_handoff.observation_sequence_id
                    != frame.body.sequence_id
                or self._last_handoff.owner_id != self._probe.owner_id
                or self._last_handoff.disposition is not
                    HandoffDisposition.QUIESCENT):
            raise ContractViolation("edge acquisition has no release evidence")
        self._probe.probe.end(self._last_handoff.reason)
        self._probe = None
        self._last_handoff_controller = None

    def transfer_probe_to_route(
        self, frame: NavigationFrame, *, route_id: str,
        route_revision: int, action_index: int,
        movement: MovementV1, control_sequence: int,
        movement_tick_id: int | None,
    ) -> HandoffEvidence:
        controller = self._probe
        if (controller is None or not controller.probe.ready
                or type(movement) is not MovementV1
                or movement == MovementV1()
                or not controller.probe.belongs_to_action(
                    route_id, route_revision, action_index,
                )):
            raise ContractViolation("probe transfer requires a selected route movement")
        handoff = HandoffEvidence(
            controller.owner_id,
            frame.session, HandoffDisposition.TRANSFERABLE,
            frame.body.sequence_id, movement_tick_id, movement,
            "selected_route_command_owns_next_input", route_id,
            control_sequence, route_revision, action_index,
        )
        controller.probe.end("selected_route_command_handoff")
        self._probe = None
        self._last_handoff = handoff
        self._last_handoff_controller = None
        return handoff

    @property
    def support_fraction(self) -> float | None:
        return self._support_fraction

    def record_support_fraction(self, value: float | None) -> None:
        if (value is not None
                and (type(value) not in (int, float)
                     or not math.isfinite(float(value))
                     or not 0.0 <= float(value) <= 1.0)):
            raise ContractViolation("support fraction must be in [0, 1]")
        self._support_fraction = None if value is None else float(value)
