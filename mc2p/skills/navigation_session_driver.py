"""Runtime bridge for one formal navigation session.

The bridge owns only the ordered input source and the one Runtime control
frame per public tick.  Planning, route validity and execution state remain
inside ``NavigationSession``.
"""
from __future__ import annotations

import json
import time
from collections import deque
from dataclasses import dataclass, replace
from enum import StrEnum
from inspect import getattr_static
from traceback import walk_tb
from typing import Callable, Literal, cast

from mc2p.contracts.behavior import BehaviorProfileV0
from mc2p.contracts.action_v1 import MovementV1
from mc2p.contracts.common import ContractViolation, require_nonnegative_int
from mc2p.contracts.intent_source import (
    ControlFrameProposalV1, IntentSourceV1, OrderedIntentV1,
)
from mc2p.contracts.observation_request_v3 import ObservationRequestV3
from mc2p.contracts.observation_request_v3 import merge_observation_requests
from mc2p.contracts.observation_v3 import ObservationSnapshotV3
from mc2p.contracts.task import (
    ComparisonOperatorV0, SuccessCriterionV0, TaskIntentV0,
)
from mc2p.motion_nav.movement_transition import GoalState
from mc2p.motion_nav.goal_reach_policy import GoalReachPolicy
from mc2p.motion_nav.goal_motion import GoalMotion, GoalMotionRefreshStatus
from mc2p.motion_nav.goal_planning_policy import GoalPlanningPolicy
from mc2p.motion_nav.ground_modes import NavigationUrgency
from mc2p.motion_nav.body_control import HandoffDisposition, BodyControlActivity
from mc2p.motion_nav.exploration_route import StrictAdviceLeg
from mc2p.motion_nav.navigation_session import (
    NavigationSessionPort, NavigationSessionProposal, NavigationSessionState,
    NavigationSessionResourceClosePort, NavigationSessionTransportOwnerPort,
    NavigationGoalMotionPort,
    NavigationRouteAdvicePort,
)
from mc2p.motion_nav.motion_risk import TaskDamageBudget
from mc2p.motion_nav.online_motion import InputApplicationLedger, InputApplicationStatus
from mc2p.motion_nav.world_model import BlockPos
from mc2p.runtime.player_runtime_v1 import (
    PlayerRuntimeV1, RuntimeStateV1, RuntimeStepResultV1,
)
from mc2p.runtime.transport_lifecycle import (
    TransportLifecycleFactV1, TransportLifecycleKind,
)


_STEP_WINDOW_NS = 500_000_000


def remote_rejection_can_continue(
    runtime: PlayerRuntimeV1, result: RuntimeStepResultV1,
) -> bool:
    """A live Runtime has fresh state after a proven, unapplied rejection."""
    fact = result.transport_fact
    observation = result.observation
    if (fact is None
            or fact.kind is not TransportLifecycleKind.REMOTE_REJECTED_BEFORE_SAMPLING
            or runtime.state is not RuntimeStateV1.READY
            or result.report.phase == "BODY_RESPONSIBILITY_UNRESOLVED"
            or type(observation) is not ObservationSnapshotV3
            or observation is not runtime.observation):
        return False
    record = runtime.input_ledger.record(fact.request_sequence_id)
    return (
        record is not None
        and record.status is InputApplicationStatus.REJECTED
        and not record.applied_ticks
        and record.action.episode_id == fact.episode_id == observation.episode_id
        and observation.sequence_id > record.action.observation_sequence_id
        and observation.self_state.value.movement_tick_id >= fact.causal_movement_tick
    )


class RuntimeNavigationDriverState(StrEnum):
    READY = "ready"
    RUNNING = "running"
    STOPPING = "stopping"
    SUCCESS = "success"
    FAILED = "failed"
    CANCELLED = "cancelled"
    STOPPED = "stopped"
    INTERACTION_REQUIRED = "interaction_required"
    INTERACTION_SUSPENDED = "interaction_suspended"
    UNRESOLVED = "unresolved"


class _ReleaseResult(StrEnum):
    RELEASED = "released"
    PENDING = "pending"
    CONTROL_UNAVAILABLE = "control_unavailable"


class _OwnerDeadlineExpired(ContractViolation):
    """The caller's current control authority expired before dispatch."""


@dataclass(frozen=True, slots=True)
class NavigationFrameDiagnostics:
    proposed_intents: tuple[str, ...]
    proposed_movement_intents: tuple[str, ...]
    selected_intents: tuple[tuple[str, str], ...]
    candidate_intents: tuple[str, ...]
    suppressed_intents: tuple[tuple[str, str], ...]
    action_request_sequence: int | None
    action_movement: MovementV1 | None
    action_deadline_ns: int | None
    movement_activity: BodyControlActivity | None = None


@dataclass(frozen=True, slots=True)
class BodyResponsibilityUnresolvedV1:
    transport_fact: TransportLifecycleFactV1
    ledger_records: tuple[object, ...]
    source_id: str
    source_episode_id: str
    route_identity: object | None


class RuntimeNavigationDriver:
    """Submit session proposals through Runtime's sole control-frame entry."""

    def __init__(
        self,
        runtime: PlayerRuntimeV1,
        session: NavigationSessionPort,
        *,
        clock_ns: Callable[[], int] = time.perf_counter_ns,
        observation_request: ObservationRequestV3 | None = None,
        step_window_ns: int = _STEP_WINDOW_NS,
    ) -> None:
        if type(runtime) is not PlayerRuntimeV1:
            raise ContractViolation("runtime navigation requires formal Runtime")
        if not isinstance(session, NavigationSessionPort):
            raise ContractViolation("runtime navigation requires NavigationSession")
        if runtime.state is not RuntimeStateV1.READY:
            raise ContractViolation("runtime navigation requires ready Runtime")
        if type(runtime.observation) is not ObservationSnapshotV3:
            raise ContractViolation("runtime navigation requires Observation V3")
        if (observation_request is not None
                and type(observation_request) is not ObservationRequestV3):
            raise ContractViolation("runtime navigation observation request is invalid")
        if (type(step_window_ns) is not int
                or not 50_000_000 <= step_window_ns <= 30_000_000_000):
            raise ContractViolation(
                "runtime navigation step window must be within 50 ms..30 s"
            )
        session.attach_observation_adapter(
            runtime.navigation_observation_adapter,
        )
        self.runtime = runtime
        self.session = session
        self._clock = clock_ns
        self._observation_request = observation_request or ObservationRequestV3(
            "navigation_v1"
        )
        self._step_window_ns = step_window_ns
        self.source: IntentSourceV1 | None = None
        self._state = RuntimeNavigationDriverState.READY
        self.reason = "not_started"
        self._goal_id: str | None = None
        self._goal_revision: int | None = None
        self._goal: GoalState | None = None
        self._prepared_deadline_ns: int | None = None
        self._prepared_proposal: NavigationSessionProposal | None = None
        self._last_frame_diagnostics: NavigationFrameDiagnostics | None = None
        self._last_runtime_failure: str | None = None
        self._last_contract_violation: dict[str, str | tuple[str, ...]] | None = None
        self._unresolved_evidence: BodyResponsibilityUnresolvedV1 | None = None
        self._local_resources_closed = False
        self._local_not_dispatched: TransportLifecycleFactV1 | None = None
        self._parent_air_positions: tuple[BlockPos, ...] | None = None
        self._last_navigation_control_sequence = 0

    def set_parent_air_positions(self, positions: tuple[BlockPos, ...]) -> None:
        """Set parent queries in priority order; session queries keep their slots."""
        self._parent_air_positions = positions

    @property
    def observation_request(self) -> ObservationRequestV3:
        return self._observation_request

    @property
    def state(self) -> RuntimeNavigationDriverState:
        return self._state

    def _set_state(self, state: RuntimeNavigationDriverState, reason: str) -> None:
        if type(state) is not RuntimeNavigationDriverState:
            raise ContractViolation('runtime navigation state must be an enum')
        self._state = state
        self.reason = reason

    @property
    def last_frame_diagnostics(self) -> NavigationFrameDiagnostics | None:
        return self._last_frame_diagnostics

    @property
    def last_runtime_failure(self) -> str | None:
        return self._last_runtime_failure

    @property
    def last_contract_violation(self) -> dict[str, str | tuple[str, ...]] | None:
        """Latest proposal contract failure in this driver, retained through stop."""
        return self._last_contract_violation

    @property
    def has_prepared_frame(self) -> bool:
        return self._prepared_deadline_ns is not None

    @property
    def unresolved_evidence(self) -> BodyResponsibilityUnresolvedV1 | None:
        return self._unresolved_evidence

    @property
    def local_resources_closed(self) -> bool:
        return self._local_resources_closed

    @property
    def prepared_proposal(self) -> NavigationSessionProposal | None:
        """Return the proposal only while one parent frame is prepared."""
        return self._prepared_proposal

    @property
    def goal_id(self) -> str | None:
        return self._goal_id

    @property
    def goal_revision(self) -> int | None:
        return self._goal_revision

    @property
    def goal(self) -> GoalState | None:
        return self._goal

    def goal_surface(
        self, goal: GoalState,
    ) -> tuple[float, float, float] | None:
        lookup = getattr(self.session, "goal_surface", None)
        return None if not callable(lookup) else lookup(goal)

    def goal_surface_status(
        self, goal: GoalState,
    ) -> Literal["available", "needs_information", "unavailable"]:
        return self.session.goal_surface_status(goal)

    def idle_tick(
        self, profile: BehaviorProfileV0, owner_deadline_ns: int,
        *, look_proposal: ControlFrameProposalV1 | None = None,
    ) -> RuntimeStepResultV1:
        """Observe a frame with no navigation goal and an optional look."""
        if (self.source is not None
                or self.state is not RuntimeNavigationDriverState.READY):
            raise ContractViolation("runtime navigation idle tick requires no goal owner")
        if type(profile) is not BehaviorProfileV0:
            raise ContractViolation("runtime navigation idle tick requires BehaviorProfileV0")
        require_nonnegative_int(owner_deadline_ns, "runtime navigation owner deadline")
        now = self._clock()
        deadline = min(owner_deadline_ns, now + self._step_window_ns)
        if deadline <= now:
            raise ContractViolation("runtime navigation idle deadline expired")
        if look_proposal is not None and any(
            envelope.intent.movement is not None or envelope.intent.operation is not None
            for envelope in look_proposal.intents
        ):
            raise ContractViolation("runtime navigation idle proposal may only claim look")
        request = self._current_observation_request()
        proposal = (
            ControlFrameProposalV1(observation_request=request)
            if look_proposal is None else replace(look_proposal, observation_request=request)
        )
        result = self.runtime.control_frame(
            self._task(deadline), profile, deadline,
            proposals=(proposal,),
        )
        if type(result.observation) is ObservationSnapshotV3:
            self.session.ingest(result.observation)
        return result

    def start(
        self,
        goal_id: str,
        goal_revision: int,
        goal: GoalState,
        now_ns: int,
        *,
        damage_budget: TaskDamageBudget | None = None,
        task_id: str | None = None,
        reach_policy: GoalReachPolicy = GoalReachPolicy.COMPLETE_ON_REACH,
        planning_policy: GoalPlanningPolicy = (
            GoalPlanningPolicy.BACKGROUND_PLANNER
        ),
        urgency: NavigationUrgency | None = None,
        motion: GoalMotion | None = None,
    ) -> None:
        require_nonnegative_int(now_ns, "runtime navigation start time")
        if self.source is not None or self.state not in {RuntimeNavigationDriverState.READY, RuntimeNavigationDriverState.STOPPED}:
            raise ContractViolation("runtime navigation driver already owns input")
        if type(goal) is not GoalState:
            raise ContractViolation("runtime navigation requires GoalState")
        if urgency is not None and type(urgency) is not NavigationUrgency:
            raise ContractViolation("runtime navigation urgency must be typed")
        frame = self.session.ingest(self.runtime.observation)
        self.source = self.runtime.register_ordered_source("navigation-session")
        self.session.bind_source(self.source)
        report = self.session.report
        try:
            if report.goal_id is None:
                self.session.start_goal(
                    goal_id, goal_revision, goal, frame,
                    damage_budget=damage_budget,
                    task_id=task_id,
                    reach_policy=reach_policy,
                    planning_policy=planning_policy,
                    urgency=urgency,
                    **({} if motion is None else {"motion": motion}),
                )
            else:
                if urgency is not None and urgency is not report.urgency:
                    raise ContractViolation("navigation start cannot change task urgency")
                if reach_policy is not report.reach_policy:
                    raise ContractViolation("navigation start cannot change task reach policy")
                if planning_policy is not report.planning_policy:
                    raise ContractViolation(
                        "navigation start cannot change task planning policy"
                    )
                self.session.update_goal(
                    goal_id, goal_revision, goal,
                    damage_budget=damage_budget,
                    task_id=task_id,
                    **({} if motion is None else {"motion": motion}),
                )
        except BaseException:
            self._release_source()
            raise
        self._goal_id, self._goal_revision, self._goal = (
            goal_id, goal_revision, goal,
        )
        self._sync_report()

    def replace_goal(
        self,
        goal_id: str,
        goal_revision: int,
        goal: GoalState,
        now_ns: int,
        *,
        damage_budget: TaskDamageBudget | None = None,
        scope_columns: tuple[int, int, int, int] | None = None,
        planning_policy: GoalPlanningPolicy | None = None,
        motion: GoalMotion | None = None,
    ) -> bool:
        require_nonnegative_int(now_ns, "runtime navigation goal update time")
        if self.session.report.terminal:
            self._sync_report()
            return False
        if self.source is None or self._goal_id is None:
            raise ContractViolation("runtime navigation driver has no active goal")
        if (goal_id != self._goal_id or type(goal_revision) is not int
                or self._goal_revision is None
                or goal_revision <= self._goal_revision
                or type(goal) is not GoalState):
            raise ContractViolation("runtime navigation goal update is stale")
        # Runtime owns the live world projection and ingests the observation
        # returned after every control frame.  The session may still refer to
        # the frame used to produce that control frame, especially while it is
        # waiting for a world interaction.  Re-anchor before querying support
        # for the revised goal so an expired immutable view is never reused.
        self.session.ingest(self.runtime.observation)
        policy_args = {} if planning_policy is None else {"planning_policy": planning_policy}
        if motion is not None:
            policy_args['motion'] = motion
        accepted = self.session.update_goal(
            goal_id, goal_revision, goal, damage_budget=damage_budget,
            scope_columns=scope_columns, **policy_args,
        )
        if not accepted:
            self._sync_report()
            return False
        self._goal_revision, self._goal = goal_revision, goal
        self._sync_report()
        return True

    def update_goal_motion(self, motion: GoalMotion) -> GoalMotionRefreshStatus:
        return cast(NavigationGoalMotionPort, self.session).update_goal_motion(motion)

    def update_route_advice(
        self, goal_id: str, goal_revision: int, *, route_version: int,
        points: tuple[tuple[float, float, float], ...], reaches_destination: bool,
        scope_columns: tuple[int, int, int, int] | None = None,
        strict_legs: tuple[StrictAdviceLeg, ...] = (),
        traversal_groups: tuple[tuple[int, int], ...] = (),
        endpoint_half_width: float | None = None,
    ) -> bool:
        if (self.source is None or goal_id != self._goal_id
                or goal_revision != self._goal_revision or self.session.report.terminal):
            return False
        accepted = cast(NavigationRouteAdvicePort, self.session).update_route_advice(
            goal_id, goal_revision, route_version=route_version, points=points,
            reaches_destination=reaches_destination, scope_columns=scope_columns,
            strict_legs=strict_legs, traversal_groups=traversal_groups,
            **({} if endpoint_half_width is None else {'endpoint_half_width': endpoint_half_width}),
        )
        self._sync_report()
        return accepted

    def goal_motion_route_status(self) -> tuple[int | None, object | None, bool]:
        return cast(NavigationGoalMotionPort, self.session).goal_motion_route_status()

    def holds_landing_responsibility(self) -> bool:
        query = getattr(self.session, "holds_landing_responsibility", None)
        return bool(callable(query) and query())

    def current_goal_uses_background_planning(self) -> bool:
        query = getattr(self.session, "current_goal_uses_background_planning", None)
        return bool(callable(query) and query())

    def current_goal_is_cross_height(self) -> bool:
        query = getattr(self.session, "current_goal_is_cross_height", None)
        return True if not callable(query) else bool(query())

    def background_replacement_in_flight(self) -> bool:
        query = getattr(self.session, "background_replacement_in_flight", None)
        return bool(callable(query) and query())

    def tick(
        self,
        profile: BehaviorProfileV0,
        owner_deadline_ns: int,
    ) -> RuntimeStepResultV1:
        if type(profile) is not BehaviorProfileV0:
            raise ContractViolation("runtime navigation tick requires BehaviorProfileV0")
        if self.source is None or self.state in {
            RuntimeNavigationDriverState.READY, RuntimeNavigationDriverState.SUCCESS, RuntimeNavigationDriverState.FAILED, RuntimeNavigationDriverState.CANCELLED, RuntimeNavigationDriverState.STOPPED,
            RuntimeNavigationDriverState.INTERACTION_REQUIRED,
            RuntimeNavigationDriverState.UNRESOLVED,
        }:
            raise ContractViolation("runtime navigation driver cannot tick")
        if self._local_not_dispatched is not None:
            fact = self._local_not_dispatched
            now = self._clock()
            deadline = min(owner_deadline_ns, now + max(
                self._step_window_ns, self.runtime.local_not_dispatched_response_hold_ns()))
            result = self.runtime.complete_local_not_dispatched(
                self._task(deadline), profile, deadline, fact,
                observation_request=self._current_observation_request(),
            )
            if result.transport_fact is not None and result.transport_fact.unresolved:
                self._enter_transport_unresolved(result.transport_fact)
                return result
            self._local_not_dispatched = None
            if type(result.observation) is ObservationSnapshotV3:
                self.session.ingest(result.observation)
                self.session.body_handoff(
                    result.observation, self.runtime.input_ledger,
                )
            self._sync_report()
            if self.state in {
                RuntimeNavigationDriverState.FAILED,
                RuntimeNavigationDriverState.CANCELLED,
            }:
                release = self._release_if_quiescent()
                if release is _ReleaseResult.PENDING:
                    self._set_state(
                        RuntimeNavigationDriverState.STOPPING,
                        "body_handoff_waiting_for_evidence",
                    )
            return result
        try:
            proposals = self.prepare_proposals(owner_deadline_ns)
        except _OwnerDeadlineExpired:
            # Losing the caller's current lease is an expected runtime event,
            # not a broken navigation contract.  Cancel the task through the
            # existing body handoff path so an airborne controller keeps its
            # landing responsibility and a grounded task ends cleanly.
            return self.stop(profile, "owner_heartbeat_lost")
        return self.advance_prepared(profile, proposals=proposals)

    def advance_prepared(
        self,
        profile: BehaviorProfileV0,
        *,
        proposals: tuple[ControlFrameProposalV1, ...],
    ) -> RuntimeStepResultV1:
        """Advance one frame already prepared by this driver.

        Shared parent loops may time proposal preparation separately, but the
        Runtime call, exception cleanup and result adoption remain one driver
        lifecycle.  Callers must never reproduce this sequence themselves.
        """
        if type(profile) is not BehaviorProfileV0:
            raise ContractViolation(
                "prepared runtime navigation requires BehaviorProfileV0"
            )
        if self._prepared_deadline_ns is None:
            raise ContractViolation("runtime navigation has no prepared frame")
        if (type(proposals) is not tuple
                or any(type(item) is not ControlFrameProposalV1
                       for item in proposals)):
            raise ContractViolation(
                "prepared runtime navigation requires control proposals"
            )
        assert self._prepared_deadline_ns is not None
        deadline = self._prepared_deadline_ns
        try:
            result = self.runtime.control_frame(
                self._task(deadline), profile, deadline, proposals=proposals,
            )
        except BaseException:
            self.discard_prepared()
            raise
        self.adopt_result(result)
        return result

    def prepare_proposals(
        self,
        owner_deadline_ns: int,
        *,
        conditioned_look: OrderedIntentV1 | None = None,
        conditioned_look_priority: Literal["required", "preferred"] = "required",
        on_stale_background_end: Callable[[bool], bool] | None = None,
    ) -> tuple[ControlFrameProposalV1, ...]:
        """Prepare navigation for a parent-owned shared Runtime control frame."""
        if self._prepared_deadline_ns is not None:
            raise ContractViolation("runtime navigation already has a prepared frame")
        if self.source is None or self.state in {
            RuntimeNavigationDriverState.READY, RuntimeNavigationDriverState.SUCCESS, RuntimeNavigationDriverState.FAILED, RuntimeNavigationDriverState.CANCELLED, RuntimeNavigationDriverState.STOPPED,
            RuntimeNavigationDriverState.INTERACTION_REQUIRED,
            RuntimeNavigationDriverState.UNRESOLVED,
        }:
            raise ContractViolation("runtime navigation driver cannot prepare")
        now = self._clock()
        require_nonnegative_int(owner_deadline_ns, "runtime navigation owner deadline")
        deadline = min(owner_deadline_ns, now + self._step_window_ns)
        if deadline <= now:
            raise _OwnerDeadlineExpired(
                "runtime navigation action window expired"
            )
        observation = self.runtime.observation
        frame = self.session.ingest(observation)
        ledger = self.runtime.input_ledger
        anchor = self.session.execution_anchor(observation, ledger)
        conditioned_yaw_delta = None
        conditioned_look_intent_id = None
        if conditioned_look is not None:
            if (type(conditioned_look) is not OrderedIntentV1
                    or conditioned_look.intent.look is None):
                raise ContractViolation(
                    "navigation conditioning requires a typed look intent"
                )
            conditioned_yaw_delta = (
                conditioned_look.intent.look.yaw_delta_degrees
            )
            conditioned_look_intent_id = conditioned_look.intent.intent_id
        try:
            proposal = self.session.propose(
                frame, anchor, deadline, input_ledger=ledger,
                conditioned_yaw_delta_degrees=conditioned_yaw_delta,
                conditioned_look_intent_id=conditioned_look_intent_id,
                conditioned_look_priority=conditioned_look_priority,
                **({} if on_stale_background_end is None
                   else {"on_stale_background_end": on_stale_background_end}),
            )
        except ContractViolation as error:
            self._last_contract_violation = {
                "type": type(error).__name__,
                "message": str(error),
                "traceback": tuple(deque((
                    f"{frame.f_code.co_filename}:{line}:{frame.f_code.co_name}"
                    for frame, line in walk_tb(error.__traceback__)
                ), maxlen=8)),
            }
            # Direct session and simulator calls still expose programmer
            # errors.  The formal driver keeps the current body owner and
            # converts the fault into a bounded safe stop.
            proposal = self.session.contract_stop_proposal(
                frame, anchor, deadline, input_ledger=ledger,
            )
        control = proposal.control_frame
        if control is None:
            control = ControlFrameProposalV1(
                observation_request=(self._observation_request
                    if self._parent_air_positions is None
                    else self._current_observation_request()),
            )
        else:
            # The session binds its world query to the decision it just made.
            # Fetching the session request again here can observe a different
            # planning state and combine two individually valid 128-cell
            # batches into one invalid frame.  Add only the bridge-owned needs
            # (for example entity tracking) to that already-bound request.
            control = ControlFrameProposalV1(
                control.intents,
                self._merge_parent_air_request(control.observation_request),
                control.task_events,
                control.legacy_navigation_window_intent_ids,
                control.preloaded_motion_intent_ids,
            )
        if (self.source is not None
                and not any(
                    envelope.intent.movement is not None
                    for envelope in control.intents
                )):
            # Movement intents may persist until their bounded expiry.  A
            # session frame that deliberately claims no movement must revoke
            # its earlier lease before arbitration; otherwise an old neutral
            # or moving intent can be selected again with almost no deadline
            # left and fail the whole Runtime during the backend tick.
            self.runtime.cancel_source(self.source.source_id)
        if control.preloaded_motion_intent_ids:
            # The proved airborne tail keeps its approved body lease while a
            # short parent frame (including cancellation) finishes the handoff.
            deadline = max(
                envelope.intent.expires_at_monotonic_ns for envelope in control.intents
                if envelope.intent.intent_id in control.preloaded_motion_intent_ids)
        proposals = (control,)
        self._prepared_deadline_ns = deadline
        self._prepared_proposal = proposal
        return proposals

    def adopt_result(self, result: RuntimeStepResultV1) -> None:
        """Adopt the one Runtime result produced from ``prepare_proposals``."""
        if self._prepared_deadline_ns is None:
            raise ContractViolation("runtime navigation has no prepared frame")
        if type(result) is not RuntimeStepResultV1:
            raise ContractViolation("runtime navigation result is invalid")
        proposal = self._prepared_proposal
        self._prepared_deadline_ns = None
        self._prepared_proposal = None
        intents = (() if proposal is None or proposal.control_frame is None
                   else proposal.control_frame.intents)
        decision = result.decision
        if decision is not None:
            movement_intents = {item.intent.intent_id for item in intents
                                if item.intent.movement is not None}
            if any(group == "movement" and intent in movement_intents
                   for group, intent in decision.selected_intents):
                self._last_navigation_control_sequence = decision.action.request_sequence_id
        self._last_frame_diagnostics = NavigationFrameDiagnostics(
            tuple(item.intent.intent_id for item in intents),
            tuple(item.intent.intent_id for item in intents
                  if item.intent.movement is not None),
            () if decision is None else decision.selected_intents,
            () if decision is None else decision.candidate_intent_ids,
            () if decision is None else decision.suppressed_intents,
            None if decision is None else decision.action.request_sequence_id,
            None if decision is None else decision.action.movement,
            None if decision is None else decision.action.deadline_monotonic_ns,
            (proposal.body_activity if proposal is not None and decision is not None
             and any(group == "movement" and intent in {i.intent.intent_id for i in intents}
                     for group, intent in decision.selected_intents) else None),
        )
        transport_fact = result.transport_fact
        if transport_fact is not None and transport_fact.unresolved:
            self._enter_transport_unresolved(transport_fact)
            return
        if (transport_fact is not None
                and transport_fact.kind is TransportLifecycleKind.LOCAL_NOT_DISPATCHED):
            self._local_not_dispatched = transport_fact
            if not self.session.report.terminal:
                self.session.handle_internal_contract_failure(
                    "local_not_dispatched",
                )
            self._set_state(
                RuntimeNavigationDriverState.STOPPING,
                "local_not_dispatched_observation_pending",
            )
            return
        if (result.report.failure is not None
                and not remote_rejection_can_continue(self.runtime, result)):
            self._last_runtime_failure = (
                f"{result.report.failure.code.value}:"
                f"{result.report.failure.message}"
            )
            if result.report.phase == "BODY_RESPONSIBILITY_UNRESOLVED":
                self._set_state(RuntimeNavigationDriverState.STOPPING,
                                "BODY_RESPONSIBILITY_UNRESOLVED")
                return
            if self.runtime.state is not RuntimeStateV1.READY:
                self._finish_control_unavailable()
                return
            if not self.session.report.terminal:
                self.session.handle_internal_contract_failure("runtime_failure")
            # Consume the current verified stop evidence even when the task
            # was already ending. The Session owns probe/route finalization.
            self.session.body_handoff(self.runtime.observation, self.runtime.input_ledger)
            self._sync_report()
        else:
            if (not self.session.report.terminal
                    and proposal is not None
                    and proposal.route_decision is not None
                    and proposal.control_frame is not None
                    and result.decision is not None):
                navigation_intents = {
                    ordered.intent.intent_id
                    for ordered in proposal.control_frame.intents
                }
                selected_movement = {
                    intent_id for group, intent_id
                    in result.decision.selected_intents
                    if group == "movement"
                }
                if navigation_intents.intersection(selected_movement):
                    self.session.register_verified_submission(
                        proposal,
                        control_sequence=(
                            result.decision.action.request_sequence_id
                        ),
                        actual_movement=result.decision.action.movement,
                    )
                elif type(result.observation) is ObservationSnapshotV3:
                    self.session.reject_unselected_route_proposal(
                        proposal, self.session.ingest(result.observation),
                    )
            planning_deadline = self.session.report.planning_deadline_monotonic_ns
            if (planning_deadline is not None and self._clock() >= planning_deadline
                    and type(result.observation) is ObservationSnapshotV3):
                self.session.ingest(result.observation)
            self._sync_report()
        if self.state in {RuntimeNavigationDriverState.FAILED, RuntimeNavigationDriverState.CANCELLED}:
            release = self._release_if_quiescent()
            if release is _ReleaseResult.PENDING:
                self._set_state(RuntimeNavigationDriverState.STOPPING, "body_handoff_waiting_for_evidence")
            elif release is _ReleaseResult.CONTROL_UNAVAILABLE:
                self._finish_control_unavailable()

    def discard_prepared(self) -> None:
        """Forget a proposal when the parent did not advance Runtime."""
        if self._prepared_deadline_ns is None:
            raise ContractViolation("runtime navigation has no prepared frame")
        proposal = self._prepared_proposal
        if proposal is not None:
            self.session.discard_prepared_proposal(
                proposal, self.session.ingest(self.runtime.observation),
            )
        self._prepared_deadline_ns = None
        self._prepared_proposal = None

    def _enter_transport_unresolved(
        self, fact: TransportLifecycleFactV1,
    ) -> None:
        if type(fact) is not TransportLifecycleFactV1 or not fact.unresolved:
            raise ContractViolation("driver unresolved transition requires uncertain transport")
        if self._unresolved_evidence is not None:
            if self._unresolved_evidence.transport_fact != fact:
                raise ContractViolation("body responsibility unresolved result is immutable")
            return
        source = self.source
        if source is None:
            raise ContractViolation("unresolved body responsibility requires its input owner")
        try:
            getattr_static(self.session, "body_route_snapshot")
        except AttributeError as exc:
            raise ContractViolation(
                "unresolved navigation owner lacks transport owner evidence"
            ) from exc
        owner = cast(NavigationSessionTransportOwnerPort, self.session)
        self._unresolved_evidence = BodyResponsibilityUnresolvedV1(
            fact,
            tuple(self.runtime.input_ledger.snapshot()),
            source.source_id,
            source.episode_id,
            owner.body_route_snapshot,
        )
        self._prepared_deadline_ns = None
        self._prepared_proposal = None
        self._set_state(
            RuntimeNavigationDriverState.UNRESOLVED,
            "BODY_RESPONSIBILITY_UNRESOLVED",
        )
        self.runtime.seal_unresolved_after_owner_snapshot()

    def close_local_resources(self) -> None:
        """Close process-local resources without claiming physical release."""
        if self.state is not RuntimeNavigationDriverState.UNRESOLVED:
            raise ContractViolation("resource-only close requires unresolved responsibility")
        if self._local_resources_closed:
            return
        if not isinstance(self.session, NavigationSessionResourceClosePort):
            raise ContractViolation(
                "unresolved navigation owner lacks resource-only close"
            )
        runtime_report = self.runtime.close_resources_only()
        session_report = self.session.close_resources_only()
        self._local_resources_closed = (
            getattr(runtime_report, "backend_closed", False) is True
            and getattr(runtime_report, "trace_closed", False) is True
            and getattr(runtime_report, "open_handles", 1) == 0
            and getattr(runtime_report, "cleanup_failures", 0) == 0
            and getattr(session_report, "live_workers", 1) == 0
            and getattr(session_report, "live_receivers", 1) == 0
            and getattr(session_report, "live_queue_feeders", 1) == 0
            and getattr(session_report, "open_handles", 1) == 0
            and getattr(session_report, "unexpected_feeder_errors", 0) == 0
            and getattr(session_report, "timed_out", False) is False
        )

    def stop(
        self,
        profile: BehaviorProfileV0,
        reason: str,
    ) -> RuntimeStepResultV1:
        if type(profile) is not BehaviorProfileV0 or not isinstance(reason, str) \
                or not reason.strip():
            raise ContractViolation("runtime navigation stop requires profile and reason")
        if self.source is None:
            raise ContractViolation("runtime navigation driver has no input owner")
        report = self.session.report
        if report.state not in {
            NavigationSessionState.COMPLETE,
            NavigationSessionState.CANCELLED,
            NavigationSessionState.FAILED,
            NavigationSessionState.CLOSED,
        }:
            self.session.ingest(self.runtime.observation)
            if not self.session.report.terminal:
                self.session.cancel(reason)
        self._sync_report()
        # A stopping session must advance its body owner before querying
        # release; the query itself can finalize a quiescent probe.
        release = (_ReleaseResult.PENDING
                   if self.state == RuntimeNavigationDriverState.STOPPING and self.runtime.state is RuntimeStateV1.READY
                   else self._release_if_quiescent())
        if release is _ReleaseResult.CONTROL_UNAVAILABLE:
            self._finish_control_unavailable()
            raise ContractViolation("CONTROL_UNAVAILABLE: navigation cannot continue safe stop")
        if self.state == RuntimeNavigationDriverState.STOPPING or release is _ReleaseResult.PENDING:
            if self.runtime.state is not RuntimeStateV1.READY:
                self._finish_control_unavailable()
                raise ContractViolation(
                    "CONTROL_UNAVAILABLE: navigation cannot continue safe stop"
                )
            self._set_state(RuntimeNavigationDriverState.STOPPING, "body_handoff_waiting_for_evidence")
            return self.tick(profile, self._clock() + _STEP_WINDOW_NS)
        now = self._clock()
        deadline = now + _STEP_WINDOW_NS
        result = self.runtime.control_frame(
            self._task(deadline, reason), profile, deadline,
            proposals=(ControlFrameProposalV1(
                observation_request=self._current_observation_request(),
            ),),
        )
        return result

    def _current_observation_request(self) -> ObservationRequestV3:
        if self._parent_air_positions is not None:
            return self._merge_parent_air_request(self.session.observation_request())
        return merge_observation_requests((
            self._observation_request,
            self.session.observation_request(),
        ))

    def _merge_parent_air_request(
        self, session_request: ObservationRequestV3 | None,
    ) -> ObservationRequestV3:
        if self._parent_air_positions is None:
            return merge_observation_requests((session_request, self._observation_request))
        seen = set(() if session_request is None else session_request.air_positions)
        additions = []
        for position in (*self._observation_request.air_positions, *self._parent_air_positions):
            if len(seen) >= 128:
                break
            if position not in seen:
                seen.add(position)
                additions.append(position)
        return merge_observation_requests((session_request,
            replace(self._observation_request, air_positions=tuple(additions))))

    def release(self, reason: str) -> bool:
        """Release a terminal session, or begin cancellation without abandoning it."""
        if not isinstance(reason, str) or not reason.strip():
            raise ContractViolation("runtime navigation release requires reason")
        if self.state is RuntimeNavigationDriverState.UNRESOLVED:
            return False
        if self.source is None and self.session.report.terminal:
            return True
        if self.source is None:
            raise ContractViolation("runtime navigation driver has no input owner")
        if self._prepared_deadline_ns is not None:
            raise ContractViolation("prepared navigation must be adopted or discarded")
        if self.runtime.state is not RuntimeStateV1.READY:
            self._finish_control_unavailable()
            return self.source is None
        report = self.session.report
        if report.state not in {
            NavigationSessionState.COMPLETE,
            NavigationSessionState.CANCELLED,
            NavigationSessionState.FAILED,
            NavigationSessionState.CLOSED,
        }:
            self.session.ingest(self.runtime.observation)
            if not self.session.report.terminal:
                self.session.cancel(reason)
        self._sync_report()
        if self.state == RuntimeNavigationDriverState.STOPPING:
            return False
        release = self._release_if_quiescent()
        if release is _ReleaseResult.CONTROL_UNAVAILABLE:
            self._finish_control_unavailable()
            return self.source is None
        if release is _ReleaseResult.PENDING:
            self._set_state(RuntimeNavigationDriverState.STOPPING, "body_handoff_waiting_for_evidence")
            return False
        self.reason = reason
        return True

    def _release_if_quiescent(self) -> _ReleaseResult:
        if self.runtime.state is not RuntimeStateV1.READY:
            return _ReleaseResult.CONTROL_UNAVAILABLE
        evidence = self.session.body_handoff(
            self.runtime.observation, self.runtime.input_ledger,
        )
        if evidence.disposition is not HandoffDisposition.QUIESCENT:
            return _ReleaseResult.PENDING
        self._release_source()
        return _ReleaseResult.RELEASED

    def _finish_control_unavailable(self) -> None:
        if self.session.report.terminal:
            # An earlier business result stays immutable. Control loss does
            # not provide the missing physical release evidence for its tail.
            self._sync_report(unavailable_runtime=self.runtime.state)
            return
        self.session.handle_control_unavailable()
        self._sync_report()
        self._release_source()

    def transfer_to_successor(
        self, successor: "ExternalMotionRecoveryDriver", reason: str,
    ) -> None:
        """Transfer to an active recovery controller registered in this Runtime."""
        from mc2p.skills.external_motion_recovery_driver import (
            ExternalMotionRecoveryDriver,
        )
        if (type(successor) is not ExternalMotionRecoveryDriver
                or successor.runtime is not self.runtime
                or successor.source is None
                or successor.report.state not in {"running", "braking"}
                or not self.runtime.has_ordered_source(successor.source)
                or successor.source.episode_id
                    != self.runtime.observation.episode_id):
            raise ContractViolation("navigation successor has no active body owner")
        if not isinstance(reason, str) or not reason.strip():
            raise ContractViolation("runtime navigation transfer requires reason")
        if self.source is None and self.state is not RuntimeNavigationDriverState.INTERACTION_SUSPENDED:
            raise ContractViolation("runtime navigation driver has no input owner")
        if self._prepared_deadline_ns is not None:
            raise ContractViolation("prepared navigation must be adopted or discarded")
        self.session.ingest(self.runtime.observation)
        report = self.session.report
        # A navigation failure inside the same world keeps the task's hand-off evidence for
        # recovery (T418 fence_center); a world/session identity change has nothing to resume.
        if not report.terminal or report.reason != "world_session_changed":
            self.session.begin_body_transfer(
                successor.source.source_id, reason,
                input_floor=self._last_navigation_control_sequence,
                suspended_for_interaction=(
                    self.state is RuntimeNavigationDriverState.INTERACTION_SUSPENDED
                ),
            )
        self._release_source()
        self._set_state(RuntimeNavigationDriverState.STOPPED, reason)

    def complete_body_transfer(
        self, observation: ObservationSnapshotV3, ledger: InputApplicationLedger,
    ) -> bool:
        """Complete the old task's bookkeeping after its successor released."""
        if self.source is not None or self.state is not RuntimeNavigationDriverState.STOPPED:
            raise ContractViolation("navigation body transfer has not released its source")
        completed = self.session.complete_body_transfer(observation, ledger)
        if completed:
            self._sync_report()
        return completed

    def suspend_for_interaction(self, *, external: bool = False) -> bool:
        """Release movement input while preserving the final navigation goal."""
        if type(external) is not bool:
            raise ContractViolation("interaction suspension mode must be explicit")
        if (self.source is None
                or self._prepared_deadline_ns is not None
                or (self.session.report.terminal
                    if external
                    else self.session.report.state
                        is not NavigationSessionState.REQUIRES_INTERACTION)):
            raise ContractViolation("navigation has no ready world interaction")
        evidence = self.session.body_handoff(
            self.runtime.observation, self.runtime.input_ledger,
        )
        if evidence.disposition is not HandoffDisposition.QUIESCENT:
            self._set_state(RuntimeNavigationDriverState.STOPPING, "interaction_body_handoff_pending")
            return False
        self._release_source()
        self._set_state(RuntimeNavigationDriverState.INTERACTION_SUSPENDED, "world_interaction_owns_input")
        return True

    def resume_after_interaction(self) -> None:
        """Rebind after the confirmed world change has reached Runtime's world owner."""
        if self.source is not None or self.state != RuntimeNavigationDriverState.INTERACTION_SUSPENDED:
            raise ContractViolation("navigation is not suspended for interaction")
        source = self.runtime.register_ordered_source("navigation-session")
        self.session.bind_source(source)
        self.source = source
        self.session.ingest(self.runtime.observation)
        self._sync_report()

    def _release_source(self) -> None:
        source = self.source
        if source is None:
            return
        if self.runtime.state is RuntimeStateV1.READY:
            self.runtime.cancel_source(source.source_id)
            self.runtime.unregister_ordered_source(source)
        self.session.unbind_source(source)
        self.source = None

    def _sync_report(self, *, unavailable_runtime: RuntimeStateV1 | None = None) -> None:
        report = self.session.report
        mapping = {
            NavigationSessionState.CANCELLING: RuntimeNavigationDriverState.STOPPING,
            NavigationSessionState.COMPLETE: RuntimeNavigationDriverState.SUCCESS,
            NavigationSessionState.CANCELLED: RuntimeNavigationDriverState.CANCELLED,
            NavigationSessionState.FAILED: RuntimeNavigationDriverState.FAILED,
            NavigationSessionState.CLOSED: RuntimeNavigationDriverState.FAILED,
            NavigationSessionState.REQUIRES_INTERACTION: RuntimeNavigationDriverState.INTERACTION_REQUIRED,
        }
        self._set_state(mapping.get(report.state, RuntimeNavigationDriverState.RUNNING), report.reason)
        if unavailable_runtime is not None:
            if unavailable_runtime is RuntimeStateV1.READY:
                raise ContractViolation("ready Runtime still has control")
            self._set_state(RuntimeNavigationDriverState.FAILED, "control_unavailable")

    def _task(self, deadline_ns: int, reason: str | None = None) -> TaskIntentV0:
        return TaskIntentV0(
            task_id="navigation-session-runtime",
            task_type="navigate_goal",
            parameters_json=json.dumps({
                "goal_id": self._goal_id,
                "goal_revision": self._goal_revision,
                "reason": reason,
            }, sort_keys=True, separators=(",", ":")),
            success_criteria=(SuccessCriterionV0(
                "navigation_goal_reached", ComparisonOperatorV0.EQUAL,
                1, "boolean",
            ),),
            priority=100,
            deadline_monotonic_ns=deadline_ns,
            interruptible=True,
            max_risk=0.0,
        )
