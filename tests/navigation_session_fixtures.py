"""Small deterministic NavigationSession port used by C1 driver tests."""
from __future__ import annotations

from mc2p.contracts.common import ContractViolation, require_identifier

from mc2p.contracts.action import ActionPriorityV0
from mc2p.contracts.action_v1 import ActionIntentV1, LookV1, MovementV1
from mc2p.contracts.intent_source import (
    ControlFrameProposalV1, OrderedIntentV1, ordered_intent_id,
)
from mc2p.motion_nav.navigation_session import (
    ExternalMotionReentryDecision, ExternalMotionReentryStatus,
    NavigationSessionProposal, NavigationSessionReport, NavigationSessionState,
)
from mc2p.motion_nav.motion_residual import (
    MotionResidualResult, MotionResidualStatus,
)
from mc2p.motion_nav.body_control import (
    HandoffDisposition, HandoffEvidence,
)
from mc2p.motion_nav.physics_types import JAVA_1_21_RULESET, PhysicsState
from mc2p.motion_nav.world_model import WorldSessionId
from mc2p.contracts.observation_request_v3 import ObservationRequestV3


class FakeNavigationSession:
    planning_in_progress = False
    goal_stably_satisfied = False

    def __init__(self, *, cancel_steps=0):
        self.observation_adapter = None
        self.source = None
        self.goal_id = None
        self.goal_revision = None
        self.state = NavigationSessionState.READY
        self.reason = "not_started"
        self.starts = []
        self.start_options = []
        self.updates = []
        self.update_options = []
        self.frames = []
        self.movement = MovementV1(forward=1)
        self.look: LookV1 | None = None
        self.movement_look_tolerance_degrees = 0.0
        self.movement_observed_yaw_limit_degrees = None
        self.proposal_sequence = 0
        self._motion_baseline = None
        self.request_positions = ()
        self.execution_anchor_token = object()
        self.execution_anchor_requests = []
        self.proposal_anchors = []
        self.proposal_ledgers = []
        self.conditioned_look_requests = []
        self.route_decision = None
        self.verified_submissions = []
        self.cancel_steps = cancel_steps
        self.cancel_remaining = 0
        self.route_look_required = False
        self.route_look_after_propose = False
        self.handoff_ready = True
        self.closed = False
        self.same_task_rebuilds = 0
        self.task_id = None
        self._declared_successor_task_id = None

    def attach_observation_adapter(self, adapter):
        if self.frames and adapter is not self.observation_adapter:
            raise AssertionError("test session world owner changed after use")
        self.observation_adapter = adapter

    @property
    def has_owned_body_control(self) -> bool:
        # This fake admits its route synchronously in start_goal and retains
        # that route's body ownership until its input source is unbound.
        return self.source is not None and bool(self.starts)

    @property
    def report(self):
        return NavigationSessionReport(
            "fake-session", self.state, self.reason,
            self.goal_id, self.goal_revision, "request" if self.goal_id else None,
            len(self.starts) + len(self.updates), None, None, (),
            self.state in {
                NavigationSessionState.COMPLETE,
                NavigationSessionState.CANCELLED,
                NavigationSessionState.FAILED,
            },
        )

    def bind_source(self, source):
        self.source = source

    def unbind_source(self, source):
        if source != self.source:
            raise AssertionError("wrong source")
        self.source = None

    def handle_internal_contract_failure(self, reason):
        if not self.report.terminal:
            self.state = NavigationSessionState.FAILED
            self.reason = reason

    def handle_control_unavailable(self):
        if not self.report.terminal:
            self.state = NavigationSessionState.FAILED
            self.reason = "control_unavailable"

    def contract_stop_proposal(self, frame, state_anchor, deadline_ns, *, input_ledger):
        self.cancel("navigation_internal_contract_failure")
        return NavigationSessionProposal(None, self.report)

    def ingest(self, snapshot):
        frame = type("Frame", (), {
            "body": type("Body", (), {"sequence_id": snapshot.sequence_id})(),
            "world": None,
        })()
        self.frames.append(snapshot.sequence_id)
        return frame

    def goal_surface_status(self, goal):
        return "needs_information"

    def motion_residual(self, snapshot, ledger):
        """Deterministic test double; real sessions replay the Fabric input ledger."""
        own = snapshot.self_state.value
        previous = self._motion_baseline
        self._motion_baseline = snapshot
        if previous is None or own is None or own.movement_tick_id is None:
            return None
        before = previous.self_state.value
        damaged = (
            own.hurt_animation_ticks > 0
            and (own.health_points + own.absorption_points)
                < (before.health_points + before.absorption_points)
        )
        session = WorldSessionId("fake:episode:clock")
        predicted = PhysicsState(
            JAVA_1_21_RULESET.ruleset_id, JAVA_1_21_RULESET.state_schema,
            session, own.movement_tick_id,
            (own.position.x, own.position.y, own.position.z),
            (own.velocity.x, own.velocity.y, own.velocity.z),
            0.0, 0.0, "standing", 0.6, 1.8, own.is_on_ground,
            own.horizontal_collision, own.vertical_collision,
            own.is_sprinting, own.is_sneaking, 0, own.fall_distance_blocks,
            0.1, 0.6, 0.08, 0.42, own.food_points,
            own.saturation_points, own.game_mode, (), False, False,
            False, False, False, False,
        )
        return MotionResidualResult(
            MotionResidualStatus.DEVIATION if damaged
            else MotionResidualStatus.MATCHED,
            before.movement_tick_id, own.movement_tick_id,
            predicted, 0.4 if damaged else 0.0,
            0.2 if damaged else 0.0,
        )

    def execution_anchor(self, snapshot, ledger):
        self.execution_anchor_requests.append((snapshot.sequence_id, ledger))
        return self.execution_anchor_token

    def body_handoff(self, snapshot, ledger):
        terminal = self.handoff_ready and self.state in {
            NavigationSessionState.COMPLETE,
            NavigationSessionState.CANCELLED,
            NavigationSessionState.FAILED,
        }
        own = snapshot.self_state.value
        return HandoffEvidence(
            "fake-navigation-session", WorldSessionId("fake:episode:clock"),
            HandoffDisposition.QUIESCENT if terminal
            else HandoffDisposition.RETAIN,
            snapshot.sequence_id,
            None if own is None else own.movement_tick_id,
            MovementV1(), "fake_terminal_body" if terminal else "fake_active_body",
        )

    def reject_unselected_route_proposal(self, proposal, frame):
        # This fake never creates a pending route owner.
        return None

    def discard_prepared_proposal(self, proposal, frame):
        return None

    def external_motion_reentry(self, snapshot):
        own = snapshot.self_state.value
        can_continue = (
            own is not None and own.is_on_ground
            and self.state is NavigationSessionState.EXECUTING
        )
        return ExternalMotionReentryDecision(
            ExternalMotionReentryStatus.CONTINUE_NAVIGATION
            if can_continue else ExternalMotionReentryStatus.REQUIRES_BODY_RECOVERY,
            "fake_route_reentry" if can_continue else "fake_body_recovery",
        )

    def observation_request(self, *, max_positions=128):
        return ObservationRequestV3(
            "navigation_v1", tuple(self.request_positions[:max_positions]),
        )

    def current_action_requires_route_look(self):
        return self.route_look_required

    def start_goal(self, goal_id, revision, goal_state, frame, **options):
        task_id = options.get("task_id")
        task_id = goal_id if task_id is None else task_id
        require_identifier(task_id, "fake navigation task id")
        if (self._declared_successor_task_id is not None
                and task_id != self._declared_successor_task_id):
            raise ContractViolation("fake successor start changed declared task identity")
        self.task_id = task_id
        self.goal_id, self.goal_revision = goal_id, revision
        self.starts.append((goal_id, revision, goal_state))
        self.start_options.append(options)
        self.state, self.reason = NavigationSessionState.EXECUTING, "route_admitted"

    def update_goal(self, goal_id, revision, goal_state, **options):
        if goal_id != self.goal_id or revision <= self.goal_revision:
            raise AssertionError("stale goal update")
        self.goal_revision = revision
        self.updates.append((goal_id, revision, goal_state))
        self.update_options.append(options)
        self.state, self.reason = NavigationSessionState.EXECUTING, "goal_revised"
        return True

    def propose(
        self, frame, anchor, deadline_ns, *, input_ledger=None,
        conditioned_yaw_delta_degrees=None,
        conditioned_look_intent_id=None,
        conditioned_look_priority="required",
    ):
        source = self.source
        self.proposal_anchors.append(anchor)
        self.proposal_ledgers.append(input_ledger)
        if conditioned_yaw_delta_degrees is not None:
            self.conditioned_look_requests.append((
                conditioned_yaw_delta_degrees,
                conditioned_look_intent_id,
            ))
        if self.route_look_after_propose:
            self.route_look_required = True
        self.proposal_sequence += 1
        if self.state is NavigationSessionState.CANCELLING:
            self.cancel_remaining -= 1
            if self.cancel_remaining <= 0:
                self.state = NavigationSessionState.CANCELLED
        look_conditioned = (
            conditioned_look_intent_id is not None
            and not self.route_look_required
            and self.look is None
            and self.movement != MovementV1()
        )
        intent = ActionIntentV1(
            ordered_intent_id(source, self.proposal_sequence),
            source.source_id, source.episode_id,
            frame.body.sequence_id, ActionPriorityV0.TASK,
            deadline_ns - 500_000_000, deadline_ns,
            movement=self.movement, look=self.look, valid_for_ticks=1,
            movement_requires_look=(
                self.look is not None and self.movement != MovementV1()
            ),
            movement_look_tolerance_degrees=(
                self.movement_look_tolerance_degrees
                if self.look is not None and self.movement != MovementV1()
                else 0.0
            ),
            movement_observed_yaw_limit_degrees=(
                self.movement_observed_yaw_limit_degrees
                if self.movement != MovementV1() and not look_conditioned
                else None
            ),
            movement_conditioned_look_intent_id=(
                conditioned_look_intent_id if look_conditioned else None
            ),
        )
        return NavigationSessionProposal(
            ControlFrameProposalV1((OrderedIntentV1(
                source, self.proposal_sequence, intent,
            ),), self.observation_request()),
            self.report,
            self.route_decision,
        )

    def register_verified_submission(
        self, proposal, *, control_sequence, actual_movement=None,
    ):
        self.verified_submissions.append((proposal, control_sequence))

    def cancel(self, reason):
        if self.report.terminal:
            return
        self.reason = reason
        if self.cancel_steps:
            self.cancel_remaining = self.cancel_steps
            self.state = NavigationSessionState.CANCELLING
        else:
            self.state = NavigationSessionState.CANCELLED

    def spawn_successor(self, session_id, *, task_id):
        require_identifier(session_id, "fake successor session id")
        require_identifier(task_id, "fake successor task id")
        if task_id == self.task_id:
            raise ContractViolation("fake successor requires a different task identity")
        if not self.report.terminal or self.source is not None:
            raise AssertionError("fake successor requires released terminal session")
        self.closed = True
        successor = FakeNavigationSession(cancel_steps=self.cancel_steps)
        successor._declared_successor_task_id = task_id
        return successor

    def same_task_continuation_evidence(self):
        if not self.report.terminal or self.source is not None:
            return None
        return self

    def reopen_persistent_continuation(self, *, demand_changed=False):
        if not demand_changed:
            return None
        return self.same_task_continuation_evidence()

    def rebuild_same_task(self, session_id, evidence):
        if evidence is not self or not self.report.terminal or self.source is not None:
            raise AssertionError("fake continuation requires released same task")
        self.same_task_rebuilds += 1
        self.closed = True
        continuation = FakeNavigationSession(cancel_steps=self.cancel_steps)
        continuation.task_id = self.task_id
        continuation.same_task_rebuilds = self.same_task_rebuilds
        return continuation

    def close(self):
        self.closed = True
