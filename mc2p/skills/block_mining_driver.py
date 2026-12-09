"""Execute an observation-confirmed block break through the ordered Runtime."""
from __future__ import annotations

import json
import math
import time

from mc2p.contracts.action import ActionPriorityV0
from mc2p.contracts.action_v1 import ActionIntentV1, LookV1, MovementV1
from mc2p.contracts.behavior import BehaviorProfileV0
from mc2p.contracts.common import ContractViolation, require_nonnegative_int
from mc2p.contracts.intent_source import (
    ControlFrameProposalV1, IntentSourceV1, OrderedIntentV1, ordered_intent_id,
)
from mc2p.contracts.observation_request_v3 import MAX_AIR_QUERY_POSITIONS, ObservationRequestV3
from mc2p.contracts.task import ComparisonOperatorV0, SuccessCriterionV0, TaskIntentV0
from mc2p.motion_nav.body_control import HandoffDisposition
from mc2p.motion_nav.execution_supervisor import ExecutionSupervisor
from mc2p.motion_nav.fixed_route import (
    FixedRoute, FixedRouteConfig, FixedRouteController, FixedRouteState, RoutePoint,
)
from mc2p.motion_nav import hand
from mc2p.motion_nav.ground_motion import GroundMotionProfile
from mc2p.motion_nav.motion_residual import MotionResidualTracker
from mc2p.motion_nav.runtime_adapter import NavigationFrame
from mc2p.motion_nav.world_interaction import (
    BlockMiningTransaction, MiningProposal, MiningState, _FACE_OFFSETS,
)
from mc2p.motion_nav.world_model import BlockPos
from mc2p.runtime.player_runtime_v1 import PlayerRuntimeV1, RuntimeStateV1, RuntimeStepResultV1


class RuntimeBlockMiningDriver:
    """Approach, equip and aim before renewing a neutral mining action."""

    def __init__(
        self,
        runtime: PlayerRuntimeV1,
        transaction: BlockMiningTransaction,
        *,
        ground_profile: GroundMotionProfile | None = None,
        preparation_timeout_observations: int = 120,
        clock_ns=time.perf_counter_ns,
    ) -> None:
        if type(runtime) is not PlayerRuntimeV1 or runtime.state is not RuntimeStateV1.READY:
            raise ContractViolation("block mining driver requires ready Runtime")
        if type(transaction) is not BlockMiningTransaction:
            raise ContractViolation("block mining driver requires a transaction")
        if ground_profile is not None and type(ground_profile) is not GroundMotionProfile:
            raise ContractViolation("block mining ground profile must be typed")
        if (type(preparation_timeout_observations) is not int
                or not 1 <= preparation_timeout_observations <= 1_200):
            raise ContractViolation("mining preparation timeout must be within 1..1200 observations")
        if not callable(clock_ns):
            raise ContractViolation("block mining driver requires a clock")
        self.runtime = runtime
        self.transaction = transaction
        self.source: IntentSourceV1 | None = None
        self._ground_profile = ground_profile
        self._clock = clock_ns
        self._sequence = 0
        self._preparation_timeout = preparation_timeout_observations
        self._preparation_start: int | None = None
        self._approach: FixedRouteController | None = None
        self._last_movement_confirmed = True
        self._prepared: MiningProposal | None = None
        self._prepared_intent_id: str | None = None
        self._prepared_deadline_ns: int | None = None
        self._body_supervisor = ExecutionSupervisor()
        self._release_anchor = MotionResidualTracker()

    def start(self) -> None:
        if self.source is not None or self.transaction.report.terminal:
            raise ContractViolation("block mining driver cannot start")
        self.source = self.runtime.register_ordered_source("block-mining")

    @property
    def prepared_mining(self) -> MiningProposal | None:
        return self._prepared

    @property
    def has_prepared_frame(self) -> bool:
        return self._prepared is not None

    @property
    def body_release_evidence(self):
        return self._body_supervisor.last_handoff

    def prepare_proposal(self, owner_deadline_ns: int) -> ControlFrameProposalV1:
        if self.source is None or self._prepared is not None:
            raise ContractViolation("block mining driver is not ready to prepare")
        require_nonnegative_int(owner_deadline_ns, "mining owner deadline")
        now = self._clock()
        deadline = min(owner_deadline_ns, now + 500_000_000)
        if deadline <= now:
            raise ContractViolation("block mining action window expired")
        observation = self.runtime.observation
        frame = self.runtime.navigation_observation_adapter.latest_frame
        if frame is None:
            raise ContractViolation("block mining requires current world frame")
        if self._preparation_start is None:
            self._preparation_start = observation.sequence_id
        if (self.transaction.report.state is MiningState.READY
                and observation.sequence_id - self._preparation_start >= self._preparation_timeout):
            self.transaction.fail("mining_preparation_timeout")
        mining = self.transaction.propose(observation, frame)
        operation = mining.operation
        movement = MovementV1()
        look = None
        request = mining.observation_request
        if mining.target_hotbar_slot is not None:
            operation = hand.select_slot(mining.target_hotbar_slot)
        elif mining.reason == "target_not_aligned":
            look = self._aim_command()
        elif (mining.reason == "work_position_not_reached" and frame.body.is_on_ground
              and self._ground_profile is not None):
            movement, missing = self._approach_movement(frame)
            if missing:
                cells = (self.transaction.requirement.target, *missing[:MAX_AIR_QUERY_POSITIONS - 1])
                request = ObservationRequestV3("interaction_v1", cells)
                look = self._look_toward_point(tuple(axis + 0.5 for axis in missing[0]))
            if self.transaction.report.terminal:
                mining = self.transaction.propose(observation, frame)
        self.runtime.cancel_source(self.source.source_id)
        self._sequence += 1
        intent_id = ordered_intent_id(self.source, self._sequence)
        intent = ActionIntentV1(
            intent_id=intent_id,
            source_id=self.source.source_id,
            episode_id=observation.episode_id,
            observation_sequence_id=observation.sequence_id,
            priority=ActionPriorityV0.TASK,
            submitted_at_monotonic_ns=now,
            expires_at_monotonic_ns=deadline,
            movement=movement,
            look=look,
            operation=operation,
            valid_for_ticks=self.transaction.requirement.lease_ticks if mining.operation is not None else 1,
        )
        self._prepared = mining
        self._prepared_intent_id = intent_id
        self._prepared_deadline_ns = deadline
        return ControlFrameProposalV1(
            intents=(OrderedIntentV1(self.source, self._sequence, intent),),
            observation_request=request,
        )

    def _approach_movement(self, frame: NavigationFrame) -> tuple[MovementV1, tuple[BlockPos, ...]]:
        requirement = self.transaction.requirement
        if self._approach is None:
            self._approach = FixedRouteController(
                self._ground_profile,
                FixedRouteConfig(
                    endpoint_tolerance_blocks=requirement.work_position_tolerance,
                    preferred_support_fraction=0.30,
                    maximum_cross_track_blocks=0.20,
                    lookahead_min_blocks=0.20,
                    lookahead_max_blocks=0.50,
                    corner_braking_lookahead_blocks=0.50,
                    corner_speed_blocks_per_second=1.20,
                ),
            )
            self._approach.start(FixedRoute(
                requirement.interaction_id + "/mine-approach",
                (RoutePoint(*frame.body.position), RoutePoint(*requirement.work_position)),
            ), frame)
        decision = self._approach.decide(frame, input_confirmed=self._last_movement_confirmed)
        if decision.state in {FixedRouteState.INPUT_LOST, FixedRouteState.FAILED,
                              FixedRouteState.BLOCKED, FixedRouteState.UNSUPPORTED}:
            self.transaction.fail("mining_approach_" + decision.reason)
            return MovementV1(), ()
        missing = decision.missing_cells if decision.state is FixedRouteState.NEEDS_INFORMATION else ()
        return decision.movement, missing

    def _aim_command(self) -> LookV1:
        requirement = self.transaction.requirement
        offset = _FACE_OFFSETS[requirement.face]
        point = tuple(axis + 0.5 + direction * 0.5 for axis, direction in zip(requirement.target, offset))
        return self._look_toward_point(point)

    def _look_toward_point(self, point: tuple[float, float, float]) -> LookV1:
        own = self.runtime.observation.self_state.value
        if own is None:
            return LookV1()
        dx = point[0] - own.position.x
        dy = point[1] - own.position.y - (own.eye_height_blocks or 1.62)
        dz = point[2] - own.position.z
        horizontal = math.hypot(dx, dz)
        yaw = math.degrees(math.atan2(-dx, dz)) if horizontal > 1.0e-9 else own.yaw_degrees
        pitch = -math.degrees(math.atan2(dy, max(horizontal, 1.0e-9)))
        yaw_error = (yaw - own.yaw_degrees + 180.0) % 360.0 - 180.0
        return LookV1(
            max(-15.0, min(15.0, yaw_error)),
            max(-10.0, min(10.0, pitch - own.pitch_degrees)),
        )

    def adopt_result(self, result: RuntimeStepResultV1) -> None:
        if self._prepared is None or type(result) is not RuntimeStepResultV1:
            raise ContractViolation("block mining driver requires a prepared proposal and Runtime result")
        proposal = self._prepared
        intent_id = self._prepared_intent_id
        self.discard_prepared()
        decision = result.decision
        self._last_movement_confirmed = (
            decision is not None and ("movement", intent_id) in decision.selected_intents
        )
        receipt = result.backend_result.receipt if result.backend_result is not None else None
        if proposal.operation is not None and decision is not None and receipt is not None:
            self.transaction.register_dispatch(
                proposal,
                selected=("operation", intent_id) in decision.selected_intents,
                receipt_status=receipt.status,
                receipt_reason=receipt.reason,
                control_sequence=decision.action.request_sequence_id,
            )
        # Publish terrain changes before navigation can ingest the same result.
        self.transaction.observe_partial_removal(
            self.runtime.observation, self.runtime.navigation_observation_adapter,
        )

    def discard_prepared(self) -> None:
        if self._prepared is None:
            raise ContractViolation("block mining driver has no prepared proposal")
        self._prepared = None
        self._prepared_intent_id = None
        self._prepared_deadline_ns = None

    def tick(self, profile: BehaviorProfileV0, owner_deadline_ns: int) -> RuntimeStepResultV1 | None:
        if type(profile) is not BehaviorProfileV0:
            raise ContractViolation("block mining tick requires behavior profile")
        proposal = self.prepare_proposal(owner_deadline_ns)
        if self.transaction.report.terminal and self.release():
            self.discard_prepared()
            return None
        assert self._prepared_deadline_ns is not None
        result = self.runtime.control_frame(
            self._task(self._prepared_deadline_ns), profile, self._prepared_deadline_ns,
            proposals=(proposal,),
        )
        self.adopt_result(result)
        return result

    def cancel(self, reason: str) -> None:
        if self._prepared is not None:
            raise ContractViolation("prepared mining must be adopted or discarded")
        if not self.transaction.report.terminal:
            self.transaction.cancel(reason)
        if self._approach is not None:
            self._approach.cancel()
        self.release()

    def release(self) -> bool:
        source = self.source
        if source is None:
            return True
        if self.runtime.state is RuntimeStateV1.READY:
            self.runtime.cancel_source(source.source_id)
            frame = self.runtime.navigation_observation_adapter.latest_frame
            if frame is None:
                return False
            self._release_anchor.reset()
            self._release_anchor.observe(self.runtime.observation, frame, self.runtime.input_ledger)
            evidence = self._body_supervisor.evaluate_quiescence(
                frame, self.runtime.input_ledger, self._release_anchor.anchor,
            )
            if evidence.disposition is not HandoffDisposition.QUIESCENT:
                return False
            self.runtime.unregister_ordered_source(source)
        self.source = None
        return True

    def _task(self, deadline_ns: int) -> TaskIntentV0:
        requirement = self.transaction.requirement
        return TaskIntentV0(
            task_id="block-mining-runtime",
            task_type="mine_block",
            parameters_json=json.dumps({
                "interaction_id": requirement.interaction_id,
                "request_id": requirement.request_id,
                "goal_id": requirement.goal_id,
                "goal_revision": requirement.goal_revision,
            }, sort_keys=True, separators=(",", ":")),
            success_criteria=(SuccessCriterionV0(
                "block_mining_confirmed", ComparisonOperatorV0.EQUAL, 1, "boolean",
            ),),
            priority=100,
            deadline_monotonic_ns=deadline_ns,
            interruptible=True,
            max_risk=0.0,
        )
