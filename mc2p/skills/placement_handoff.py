"""Suspend navigation while a terrain interaction owns Runtime input."""
from __future__ import annotations

from dataclasses import dataclass
from enum import StrEnum
import time
from typing import Callable, Protocol

from mc2p.contracts.behavior import BehaviorProfileV0
from mc2p.contracts.common import ContractViolation, FieldStatusV0
from mc2p.motion_nav.async_work import AsyncComputationScope
from mc2p.motion_nav.known_map_planner import KnownMapBounds
from mc2p.motion_nav.movement_transition import MovementMode
from mc2p.motion_nav.support_surfaces import SurfaceNodeId
from mc2p.motion_nav.terrain_change_planner import (
    TerrainChangePolicy,
    build_required_block_mining,
    build_required_interaction,
    generate_mining_transitions,
    next_chained_placement_step,
    normalize_terrain_change_policy,
)
from mc2p.motion_nav.hand import (
    select_mining_tool,
    select_placement_material,
)
from mc2p.motion_nav.world_interaction import (
    BlockMiningTransaction,
    BlockPlacementTransaction,
    MiningState,
    MiningToolPolicy,
    PlacementFailureKind,
    PlacementPosture,
    PlacementState,
    RequiredBlockMining,
    RequiredInteraction,
    summarize_hotbar_mining_tools,
)
from mc2p.motion_nav.world_model import CellKnowledge
from mc2p.runtime.player_runtime_v1 import PlayerRuntimeV1, RuntimeStepResultV1
from mc2p.skills.block_mining_driver import RuntimeBlockMiningDriver
from mc2p.skills.block_placement_driver import RuntimeBlockPlacementDriver
from mc2p.skills.exploration_decisions import (
    ExplorationDecisions,
    PlannedExplorationMining,
    PlannedExplorationPlacement,
)
from mc2p.skills.navigation_session_driver import RuntimeNavigationDriver


class TerrainInteractionHandoffStatus(StrEnum):
    IDLE = "idle"
    SUSPENDING = "suspending"
    ACTIVE = "active"
    STOPPING = "stopping"
    CONFIRMED = "confirmed"
    DEPENDENCY_CHANGED = "dependency_changed"
    FAILED = "failed"
    CANCELLED = "cancelled"
    INVENTORY_UNAVAILABLE = "inventory_unavailable"


@dataclass(frozen=True, slots=True)
class TerrainInteractionHandoffOutcome:
    status: TerrainInteractionHandoffStatus
    reason: str
    interaction_id: str | None = None
    step_result: RuntimeStepResultV1 | None = None


PlacementHandoffStatus = TerrainInteractionHandoffStatus
PlacementHandoffOutcome = TerrainInteractionHandoffOutcome


class TerrainInteractionSource(Protocol):
    def settled(
        self,
        interaction_id: str,
        outcome: TerrainInteractionHandoffOutcome,
    ) -> None: ...

    def next_requirement(
        self,
        confirmed: RequiredInteraction,
    ) -> RequiredInteraction | None: ...

    def may_continue(self) -> bool: ...


class TerrainInteractionHandoff:
    """Coordinate one block placement or mining transaction at a time."""

    def __init__(
        self,
        runtime: PlayerRuntimeV1,
        *,
        clock_ns: Callable[[], int] = time.perf_counter_ns,
    ) -> None:
        if type(runtime) is not PlayerRuntimeV1:
            raise ContractViolation("terrain interaction handoff requires formal Runtime")
        self.runtime = runtime
        self._clock = clock_ns
        self.placement: RuntimeBlockPlacementDriver | None = None
        self.mining: RuntimeBlockMiningDriver | None = None
        self.active_interaction_id: str | None = None
        self._source: TerrainInteractionSource | None = None
        self._navigation: RuntimeNavigationDriver | None = None
        self._stop_requested = False
        self._stop_cancelled = False
        self._hard_cancel = False
        self._settled_ids: set[str] = set()

    @property
    def active(self) -> bool:
        return self.active_driver is not None

    @property
    def active_driver(self) -> RuntimeBlockPlacementDriver | RuntimeBlockMiningDriver | None:
        return self.placement if self.placement is not None else self.mining

    @property
    def stopping_body(self) -> bool:
        return self.active and (self._stop_cancelled or self._hard_cancel)

    def check_inventory(
        self,
        requirement: RequiredInteraction,
        *,
        required_count: int = 1,
    ) -> str | None:
        """Single inventory gate via Layer-1 select_placement_material."""
        inventory = self.runtime.observation.inventory
        if inventory.status is not FieldStatusV0.VALID or inventory.value is None:
            return None
        check = select_placement_material(
            inventory.value,
            requirement.effective_material_policy(),
            required_count=required_count,
        )
        if check.selection is not None:
            return None
        if requirement.material_policy is None:
            if check.failure_reason == "no_allowed_placement_material":
                return "required_bridge_item_not_in_main_hand"
            return "insufficient_bridge_materials"
        return check.failure_reason

    def start(
        self,
        navigation: RuntimeNavigationDriver,
        requirement: RequiredInteraction,
        *,
        source: TerrainInteractionSource,
        computation_scope: AsyncComputationScope,
        required_count: int = 1,
        external_suspend: bool = False,
    ) -> PlacementHandoffOutcome:
        """Verify inventory, suspend navigation cleanly, and start the placement driver."""
        if self.active:
            raise ContractViolation("handoff already owns an active terrain interaction")
        inventory_reason = self.check_inventory(
            requirement, required_count=required_count,
        )
        if inventory_reason is not None:
            outcome = PlacementHandoffOutcome(
                PlacementHandoffStatus.INVENTORY_UNAVAILABLE,
                inventory_reason,
                requirement.interaction_id,
            )
            self._emit_settled(source, requirement.interaction_id, outcome)
            return outcome
        if not navigation.suspend_for_interaction(external=external_suspend):
            return PlacementHandoffOutcome(
                PlacementHandoffStatus.SUSPENDING,
                "interaction_body_handoff_pending",
                requirement.interaction_id,
            )
        transaction = BlockPlacementTransaction(
            requirement, computation_scope=computation_scope,
        )
        profiles = navigation.session.profiles
        modes = profiles.ground_modes
        approach_mode = (
            modes.require(MovementMode.CROUCH)
            if (modes is not None
                and requirement.posture is PlacementPosture.SNEAK_EDGE)
            else None
        )
        ground_profile = (
            profiles.ground
            if requirement.posture in {PlacementPosture.STANDING, PlacementPosture.JUMP_PILLAR}
            else None
        )
        self.placement = RuntimeBlockPlacementDriver(
            self.runtime,
            transaction,
            approach_mode=approach_mode,
            ground_profile=ground_profile,
            clock_ns=self._clock,
        )
        self.placement.start()
        self.active_interaction_id = requirement.interaction_id
        self._source = source
        self._navigation = navigation
        self._stop_requested = False
        self._stop_cancelled = False
        self._hard_cancel = False
        return PlacementHandoffOutcome(
            PlacementHandoffStatus.ACTIVE,
            "world_interaction_started",
            requirement.interaction_id,
        )

    def check_mining_tool(self, requirement: RequiredBlockMining) -> str | None:
        inventory = self.runtime.observation.inventory
        if inventory.status is not FieldStatusV0.VALID or inventory.value is None:
            return "no_usable_mining_tool"
        block_id = requirement.expected_block_id
        if block_id is None:
            return None
        return select_mining_tool(inventory.value, block_id, requirement.tool_policy).failure_reason

    def start_mining(
        self,
        navigation: RuntimeNavigationDriver,
        requirement: RequiredBlockMining,
        *,
        source: TerrainInteractionSource,
        computation_scope: AsyncComputationScope,
        external_suspend: bool = False,
    ) -> TerrainInteractionHandoffOutcome:
        if self.active:
            raise ContractViolation("handoff already owns an active terrain interaction")
        reason = self.check_mining_tool(requirement)
        if reason is not None:
            outcome = TerrainInteractionHandoffOutcome(
                TerrainInteractionHandoffStatus.INVENTORY_UNAVAILABLE,
                reason,
                requirement.interaction_id,
            )
            self._emit_settled(source, requirement.interaction_id, outcome)
            return outcome
        if not navigation.suspend_for_interaction(external=external_suspend):
            return TerrainInteractionHandoffOutcome(
                TerrainInteractionHandoffStatus.SUSPENDING,
                "interaction_body_handoff_pending",
                requirement.interaction_id,
            )
        self.mining = RuntimeBlockMiningDriver(
            self.runtime,
            BlockMiningTransaction(requirement, computation_scope=computation_scope),
            ground_profile=navigation.session.profiles.ground,
            clock_ns=self._clock,
        )
        self.mining.start()
        self.active_interaction_id = requirement.interaction_id
        self._source = source
        self._navigation = navigation
        self._stop_requested = False
        self._stop_cancelled = False
        self._hard_cancel = False
        return TerrainInteractionHandoffOutcome(
            TerrainInteractionHandoffStatus.ACTIVE,
            "world_interaction_started",
            requirement.interaction_id,
        )

    def request_stop(self, reason: str) -> None:
        """Stop chaining; cancel immediately only if no click has been dispatched."""
        if not isinstance(reason, str) or not reason.strip():
            raise ContractViolation("terrain interaction stop reason is required")
        driver = self.active_driver
        if driver is None:
            return
        self._stop_requested = True
        if driver.has_prepared_frame:
            driver.discard_prepared()
        if driver.transaction.report.state in (PlacementState.READY, MiningState.READY):
            self._stop_cancelled = True
            driver.cancel(reason)
            if driver.source is None:
                interaction_id = self.active_interaction_id
                source = self._source
                navigation = self._navigation
                report = driver.transaction.report
                outcome = TerrainInteractionHandoffOutcome(
                    TerrainInteractionHandoffStatus.CANCELLED,
                    report.reason,
                    interaction_id,
                )
                self._clear()
                self._emit_settled(source, interaction_id, outcome)
                if navigation is not None:
                    navigation.resume_after_interaction()

    def tick(
        self,
        navigation: RuntimeNavigationDriver,
        profile: BehaviorProfileV0,
        owner_deadline_ns: int,
        *,
        computation_scope: AsyncComputationScope | None = None,
        resume_on_failure: bool = False,
    ) -> PlacementHandoffOutcome:
        """Advance the active interaction and return input ownership to navigation."""
        driver = self.active_driver
        if driver is None:
            raise ContractViolation("handoff has no active terrain interaction")
        placement = self.placement
        source = self._source

        def _next_tx() -> BlockPlacementTransaction | None:
            if (placement is None
                    or self._stop_requested
                    or source is None
                    or computation_scope is None):
                return None
            if not source.may_continue():
                return None
            confirmed_req = placement.transaction.requirement
            next_req = source.next_requirement(confirmed_req)
            if next_req is None:
                return None
            if self.check_inventory(next_req, required_count=1) is not None:
                return None
            confirmed_outcome = PlacementHandoffOutcome(
                PlacementHandoffStatus.CONFIRMED,
                placement.transaction.report.reason,
                confirmed_req.interaction_id,
            )
            self._emit_settled(source, confirmed_req.interaction_id, confirmed_outcome)
            self.active_interaction_id = next_req.interaction_id
            return BlockPlacementTransaction(
                next_req, computation_scope=computation_scope,
            )

        if placement is None:
            result = driver.tick(profile, owner_deadline_ns)
        else:
            result = placement.tick(
                profile,
                owner_deadline_ns,
                next_transaction_factory=(
                    _next_tx if computation_scope is not None else None
                ),
            )
        interaction_id = self.active_interaction_id
        report = driver.transaction.report
        if report.terminal and driver.source is not None:
            return PlacementHandoffOutcome(
                PlacementHandoffStatus.STOPPING,
                "placement_body_handoff_pending" if placement is not None
                else "mining_body_handoff_pending",
                interaction_id,
                result,
            )
        if not report.terminal:
            return PlacementHandoffOutcome(
                PlacementHandoffStatus.ACTIVE, report.reason, interaction_id, result,
            )
        was_hard_cancel = self._hard_cancel
        was_stop_cancel = self._stop_cancelled
        self._clear()
        if report.state in (PlacementState.COMPLETE, MiningState.COMPLETE):
            outcome = PlacementHandoffOutcome(
                PlacementHandoffStatus.CONFIRMED,
                report.reason,
                interaction_id,
                result,
            )
            self._emit_settled(source, interaction_id, outcome)
            if not was_hard_cancel:
                navigation.resume_after_interaction()
            return outcome
        driver.release()
        cancelled = report.state in (PlacementState.CANCELLED, MiningState.CANCELLED)
        dependency_changed = (
            report.failure_kind is PlacementFailureKind.WORLD_DEPENDENCY_CHANGED
        )
        if cancelled:
            status = PlacementHandoffStatus.CANCELLED
        elif dependency_changed:
            status = PlacementHandoffStatus.DEPENDENCY_CHANGED
        else:
            status = PlacementHandoffStatus.FAILED
        outcome = PlacementHandoffOutcome(status, report.reason, interaction_id, result)
        self._emit_settled(source, interaction_id, outcome)
        if not was_hard_cancel and (
            dependency_changed or resume_on_failure or (cancelled and was_stop_cancel)
        ):
            navigation.resume_after_interaction()
        return outcome

    def cancel(self, reason: str) -> tuple[bool, bool]:
        """Cancel the active transaction and report whether it released and confirmed."""
        driver = self.active_driver
        if driver is None:
            return True, False
        self._hard_cancel = True
        self._stop_requested = True
        if driver.has_prepared_frame:
            driver.discard_prepared()
        driver.cancel(reason)
        if driver.source is None:
            interaction_id = self.active_interaction_id
            source = self._source
            report = driver.transaction.report
            confirmed = report.state in (PlacementState.COMPLETE, MiningState.COMPLETE)
            if confirmed:
                status = PlacementHandoffStatus.CONFIRMED
            elif report.state in (PlacementState.CANCELLED, MiningState.CANCELLED):
                status = PlacementHandoffStatus.CANCELLED
            elif report.failure_kind is PlacementFailureKind.WORLD_DEPENDENCY_CHANGED:
                status = PlacementHandoffStatus.DEPENDENCY_CHANGED
            else:
                status = PlacementHandoffStatus.FAILED
            outcome = PlacementHandoffOutcome(status, report.reason, interaction_id)
            self._clear()
            self._emit_settled(source, interaction_id, outcome)
            return True, confirmed
        return False, False

    def release(self) -> None:
        driver = self.active_driver
        if driver is not None:
            if not driver.release():
                raise ContractViolation("terrain interaction still owns an unfinished body action")
            self._clear()

    def _emit_settled(
        self,
        source: TerrainInteractionSource | None,
        interaction_id: str | None,
        outcome: TerrainInteractionHandoffOutcome,
    ) -> None:
        if source is None or interaction_id is None or interaction_id in self._settled_ids:
            return
        self._settled_ids.add(interaction_id)
        source.settled(interaction_id, outcome)

    def _clear(self) -> None:
        self.placement = self.mining = None
        self.active_interaction_id = None
        self._source = None
        self._navigation = None
        self._stop_requested = False
        self._stop_cancelled = False
        self._hard_cancel = False


class _RequiredInteractionSource:
    def __init__(
        self,
        owner: TerrainWork,
        *,
        navigation: RuntimeNavigationDriver,
        mining: bool,
        destination: tuple[int, int, int] | None,
    ) -> None:
        self._owner = owner
        self._navigation = navigation
        self._mining = mining
        self._destination = destination

    def settled(
        self,
        interaction_id: str,
        outcome: TerrainInteractionHandoffOutcome,
    ) -> None:
        self._owner._on_required_settled(
            self._navigation,
            interaction_id,
            outcome,
            mining=self._mining,
            destination=self._destination,
        )

    def next_requirement(
        self,
        confirmed: RequiredInteraction,
    ) -> RequiredInteraction | None:
        return None

    def may_continue(self) -> bool:
        return False


class _PlannedInteractionSource:
    def __init__(
        self,
        owner: TerrainWork,
        *,
        navigation: RuntimeNavigationDriver,
        decisions: ExplorationDecisions,
    ) -> None:
        self._owner = owner
        self._navigation = navigation
        self._decisions = decisions

    def settled(
        self,
        interaction_id: str,
        outcome: TerrainInteractionHandoffOutcome,
    ) -> None:
        self._owner._on_planned_settled(
            self._navigation, self._decisions, interaction_id, outcome,
        )

    def next_requirement(
        self,
        confirmed: RequiredInteraction,
    ) -> RequiredInteraction | None:
        return self._owner._next_planned_placement(self._decisions, confirmed)

    def may_continue(self) -> bool:
        return self._owner._may_continue()


class TerrainWork:
    """Own one TerrainInteractionHandoff for both required and planned terrain sources."""

    def __init__(
        self,
        runtime: PlayerRuntimeV1,
        *,
        policy: TerrainChangePolicy | None = None,
        may_continue: Callable[[], bool] = lambda: True,
        clock_ns: Callable[[], int] = time.perf_counter_ns,
    ) -> None:
        self._handoff = TerrainInteractionHandoff(runtime, clock_ns=clock_ns)
        self.runtime = runtime
        self._policy = normalize_terrain_change_policy(policy)
        self._mining_tool_policy = (
            None if self._policy is None or self._policy.mining is None
            else MiningToolPolicy(
                self._policy.mining.allowed_tool_kinds,
                self._policy.mining.min_tool_durability_reserve,
                self._policy.mining.max_expected_break_ticks,
            )
        )
        self._may_continue = may_continue
        self._mode: str | None = None
        self._decisions: ExplorationDecisions | None = None
        self._planned_placements: dict[str, PlannedExplorationPlacement] = {}
        self._planned_minings: dict[str, PlannedExplorationMining] = {}
        self._frame = None
        self._tick = 0
        self._last_settled_mining: PlannedExplorationMining | None = None
        self._chain_sequence = 0
        self._stop_requested_for_active = False
        self._hard_cancelled_for_active = False
        self._last_required_mining = False
        self.confirmed_placements = 0
        self.confirmed_minings = 0

    @property
    def handoff(self) -> TerrainInteractionHandoff:
        return self._handoff

    @property
    def active(self) -> bool:
        return self._handoff.active

    @property
    def active_interaction_id(self) -> str | None:
        return self._handoff.active_interaction_id

    @property
    def placement(self) -> RuntimeBlockPlacementDriver | None:
        return self._handoff.placement

    @property
    def mining(self) -> RuntimeBlockMiningDriver | None:
        return self._handoff.mining

    @property
    def active_driver(self) -> RuntimeBlockPlacementDriver | RuntimeBlockMiningDriver | None:
        return self._handoff.active_driver

    @property
    def stopping_body(self) -> bool:
        return self._handoff.stopping_body

    @property
    def mode(self) -> str | None:
        return self._mode

    @property
    def last_required_is_mining(self) -> bool:
        return self._last_required_mining

    @property
    def active_planned_placement(self) -> PlannedExplorationPlacement | None:
        interaction_id = self._handoff.active_interaction_id
        return None if interaction_id is None else self._planned_placements.get(interaction_id)

    @property
    def active_planned_mining(self) -> PlannedExplorationMining | None:
        interaction_id = self._handoff.active_interaction_id
        return None if interaction_id is None else self._planned_minings.get(interaction_id)

    def _effective_policy(self, decisions: ExplorationDecisions | None = None) -> TerrainChangePolicy | None:
        if self._policy is not None:
            return self._policy
        return None if decisions is None else decisions._terrain_change_policy

    def _hotbar_mining_tools(
        self,
        observation,
        policy: TerrainChangePolicy | None,
    ) -> tuple[str, ...] | None:
        tool_policy = self._mining_tool_policy
        if tool_policy is None and policy is not None and policy.mining is not None:
            tool_policy = MiningToolPolicy(
                policy.mining.allowed_tool_kinds,
                policy.mining.min_tool_durability_reserve,
                policy.mining.max_expected_break_ticks,
            )
        if tool_policy is None:
            return None
        inventory = getattr(observation, "inventory", None)
        if (inventory is None
                or inventory.status is not FieldStatusV0.VALID
                or inventory.value is None):
            return ()
        return summarize_hotbar_mining_tools(inventory.value, tool_policy)

    def begin_required(
        self,
        navigation: RuntimeNavigationDriver,
    ) -> TerrainInteractionHandoffOutcome:
        """Start the session's current required terrain interaction."""
        session = navigation.session
        interaction = session.required_interaction
        if interaction is None:
            raise ContractViolation("navigation lost its required interaction")
        requirement = interaction.requirement
        scope = session.current_computation_scope
        mining = isinstance(requirement, RequiredBlockMining)
        self._last_required_mining = mining
        self._mode = "required"
        self._stop_requested_for_active = False
        self._hard_cancelled_for_active = False
        source = _RequiredInteractionSource(
            self,
            navigation=navigation,
            mining=mining,
            destination=None if mining else requirement.destination,
        )
        if mining:
            outcome = self._handoff.start_mining(
                navigation, requirement, source=source, computation_scope=scope,
            )
        else:
            outcome = self._handoff.start(
                navigation,
                requirement,
                source=source,
                computation_scope=scope,
                required_count=interaction.required_placements,
            )
        if outcome.status is not TerrainInteractionHandoffStatus.ACTIVE:
            self._mode = None
        return outcome

    def begin_planned(
        self,
        navigation: RuntimeNavigationDriver,
        decisions: ExplorationDecisions,
        planned: PlannedExplorationPlacement | PlannedExplorationMining,
        frame,
        tick: int,
    ) -> TerrainInteractionHandoffOutcome:
        """Start an exploration-planned placement or mining interaction."""
        session = navigation.session
        self._mode = "planned"
        self._decisions = decisions
        self._frame = frame
        self._tick = tick
        self._stop_requested_for_active = False
        self._hard_cancelled_for_active = False
        self._last_settled_mining = None
        source = _PlannedInteractionSource(self, navigation=navigation, decisions=decisions)
        interaction_id = planned.requirement.interaction_id
        if isinstance(planned, PlannedExplorationMining):
            self._planned_minings[interaction_id] = planned
            outcome = self._handoff.start_mining(
                navigation,
                planned.requirement,
                source=source,
                computation_scope=session.current_computation_scope,
                external_suspend=True,
            )
        else:
            self._planned_placements[interaction_id] = planned
            outcome = self._handoff.start(
                navigation,
                planned.requirement,
                source=source,
                computation_scope=session.current_computation_scope,
                required_count=planned.required_placements,
                external_suspend=True,
            )
        if outcome.status is not TerrainInteractionHandoffStatus.ACTIVE:
            self._planned_placements.pop(interaction_id, None)
            self._planned_minings.pop(interaction_id, None)
            self._mode = None
        return outcome

    def tick(
        self,
        navigation: RuntimeNavigationDriver,
        profile: BehaviorProfileV0,
        deadline: int,
        *,
        frame=None,
        tick: int = 0,
    ) -> TerrainInteractionHandoffOutcome:
        """Advance the active interaction and apply follow-up planned steps when permitted."""
        mode = self._mode
        if mode == "planned":
            self._frame = frame
            self._tick = tick
            self._last_settled_mining = None
            was_hard_cancel = self._hard_cancelled_for_active
            was_stop = self._stop_requested_for_active
            outcome = self._handoff.tick(
                navigation,
                profile,
                deadline,
                computation_scope=(None if was_hard_cancel else navigation.session.current_computation_scope),
                resume_on_failure=not was_hard_cancel,
            )
            if outcome.status in {
                TerrainInteractionHandoffStatus.ACTIVE,
                TerrainInteractionHandoffStatus.STOPPING,
            }:
                return outcome
            self._planned_placements.clear()
            self._planned_minings.clear()
            mining = self._last_settled_mining
            self._last_settled_mining = None
            decisions = self._decisions
            self._mode = None
            if (outcome.status is TerrainInteractionHandoffStatus.CONFIRMED
                    and mining is not None
                    and decisions is not None
                    and not was_hard_cancel
                    and not was_stop
                    and self._may_continue()):
                self._start_lower_clearance(navigation, decisions, mining, tick)
            return outcome

        mining = self._handoff.mining is not None
        outcome = self._handoff.tick(
            navigation,
            profile,
            deadline,
            resume_on_failure=mining,
        )
        if outcome.status not in {
            TerrainInteractionHandoffStatus.ACTIVE,
            TerrainInteractionHandoffStatus.STOPPING,
        }:
            self._mode = None
        return outcome

    def request_stop(self, reason: str) -> None:
        if not self._handoff.active:
            return
        self._stop_requested_for_active = True
        self._handoff.request_stop(reason)
        if not self._handoff.active:
            self._planned_placements.clear()
            self._planned_minings.clear()
            self._mode = None

    def cancel(self, reason: str) -> tuple[bool, bool]:
        if not self._handoff.active:
            return True, False
        self._stop_requested_for_active = True
        self._hard_cancelled_for_active = True
        released, confirmed = self._handoff.cancel(reason)
        if released:
            self._planned_placements.clear()
            self._planned_minings.clear()
            self._mode = None
        return released, confirmed

    def release(self) -> None:
        self._handoff.release()
        self._planned_placements.clear()
        self._planned_minings.clear()
        self._mode = None

    def _on_required_settled(
        self,
        navigation: RuntimeNavigationDriver,
        interaction_id: str,
        outcome: TerrainInteractionHandoffOutcome,
        *,
        mining: bool,
        destination: tuple[int, int, int] | None,
    ) -> None:
        session = navigation.session
        if outcome.status is TerrainInteractionHandoffStatus.CONFIRMED:
            if not session.report.terminal:
                session.confirm_required_interaction(interaction_id)
            else:
                session.terrain_ledger.settle(
                    interaction_id,
                    "mining" if mining else "placement",
                    None if mining else destination,
                )
            if mining:
                self.confirmed_minings += 1
            else:
                self.confirmed_placements += 1
            return
        if outcome.status in {
            TerrainInteractionHandoffStatus.DEPENDENCY_CHANGED,
            TerrainInteractionHandoffStatus.FAILED,
        }:
            if (mining
                    and not self._stop_requested_for_active
                    and not session.report.terminal):
                session.reject_required_mining(
                    self.runtime.observation,
                    outcome.reason,
                    dependency_changed=(
                        outcome.status is TerrainInteractionHandoffStatus.DEPENDENCY_CHANGED
                    ),
                )

    def _next_planned_placement(
        self,
        decisions: ExplorationDecisions,
        confirmed_req: RequiredInteraction,
    ) -> RequiredInteraction | None:
        active = self._planned_placements.get(confirmed_req.interaction_id)
        policy = self._effective_policy(decisions)
        frame = self._frame
        if active is None or policy is None or active.chain_count <= 1 or frame is None:
            return None
        # Budget check accounts for the block that just confirmed (remaining - 1).
        if decisions.remaining_placement_budget <= 1:
            return None
        step = next_chained_placement_step(
            frame.world, active.step_kind, confirmed_req,
        )
        if step is None:
            return None
        if ("placement", step.kind, step.destination) in decisions._excluded:
            return None
        self._chain_sequence += 1
        next_req = build_required_interaction(
            step,
            request_id=f"explore-chain-{self._chain_sequence}",
            goal_id=confirmed_req.goal_id,
            goal_revision=confirmed_req.goal_revision,
            world_session=confirmed_req.world_session,
            policy=policy,
            use_material_policy=True,
        )
        self._planned_placements[next_req.interaction_id] = PlannedExplorationPlacement(
            next_req, 1, step.kind, chain_count=active.chain_count - 1,
        )
        return next_req

    def _on_planned_settled(
        self,
        navigation: RuntimeNavigationDriver,
        decisions: ExplorationDecisions,
        interaction_id: str,
        outcome: TerrainInteractionHandoffOutcome,
    ) -> None:
        mining = self._planned_minings.pop(interaction_id, None)
        placement = self._planned_placements.pop(interaction_id, None)
        status = outcome.status
        if status is TerrainInteractionHandoffStatus.CONFIRMED:
            if mining is not None:
                if decisions.mining_settled(interaction_id):
                    self.confirmed_minings += 1
                self._last_settled_mining = mining
            elif placement is not None:
                if decisions.placement_settled(
                    interaction_id, placement.requirement.destination,
                ):
                    self.confirmed_placements += 1
            return
        if self._hard_cancelled_for_active or status is TerrainInteractionHandoffStatus.CANCELLED:
            return
        if not self._may_continue():
            return
        frame = self._frame
        tick = self._tick
        if mining is not None:
            if status is TerrainInteractionHandoffStatus.DEPENDENCY_CHANGED:
                decisions.mining_dependency_changed()
            else:
                latest = navigation.runtime.navigation_observation_adapter.latest_frame
                if outcome.reason in {"no_usable_mining_tool", "target_too_hard_for_tools"}:
                    decisions.pause_mining_for_tools()
                else:
                    decisions.exclude_mining(mining, (latest or frame).world, tick)
        elif placement is not None:
            if status is TerrainInteractionHandoffStatus.DEPENDENCY_CHANGED:
                decisions.placement_dependency_changed()
            elif (status is TerrainInteractionHandoffStatus.INVENTORY_UNAVAILABLE
                  or outcome.reason in {
                      "no_allowed_placement_material",
                      "insufficient_placement_materials",
                      "placement_material_reserved",
                  }):
                decisions.disable_placement()
            elif frame is not None:
                decisions.exclude_placement(
                    placement.step_kind,
                    placement.requirement.destination,
                    placement.requirement.dependencies,
                    frame.world,
                    tick,
                )

    def _start_lower_clearance(
        self,
        navigation: RuntimeNavigationDriver,
        decisions: ExplorationDecisions,
        planned: PlannedExplorationMining,
        tick: int,
    ) -> None:
        """Revalidate the second block of the selected clearance after the upper opens."""
        if planned.required_minings != 2 or planned.lower_block_id is None:
            return
        policy = self._effective_policy(decisions)
        budget = decisions.remaining_mining_budget
        if policy is None or budget <= 0:
            return
        request = planned.requirement
        runtime = navigation.runtime
        frame = runtime.navigation_observation_adapter.latest_frame
        if frame is None or frame.world.cell(request.target).knowledge is not CellKnowledge.AIR:
            return
        x, upper_y, z = request.target
        lower = x, upper_y - 1, z
        decisions._update_exclusions(frame.world, tick)
        if ("mine", planned.work_face, lower, request.face) in decisions._excluded:
            return
        session = navigation.session
        transitions = generate_mining_transitions(
            frame.world,
            SurfaceNodeId(*planned.work_face),
            request.work_position[1],
            KnownMapBounds(x, x, upper_y - 2, upper_y - 1, z, z, False),
            20.0 / session.profiles.ground.maximum_speed_blocks_per_second,
            policy,
            budget,
            allow_speculative_landing=True,
            hotbar_tools=self._hotbar_mining_tools(runtime.observation, policy),
            recently_placed=session.terrain_ledger.recently_placed,
            remaining_placement_budget=decisions.effective_placement_budget,
        )
        for transition in transitions:
            step = transition.first_step
            if (step.target != lower
                    or step.face != request.face
                    or step.expected_block_id != planned.lower_block_id):
                continue
            requirement = build_required_block_mining(
                step,
                request_id=request.request_id,
                goal_id=request.goal_id,
                goal_revision=request.goal_revision,
                world_session=request.world_session,
                policy=policy,
            )
            source = _PlannedInteractionSource(self, navigation=navigation, decisions=decisions)
            outcome = self._handoff.start_mining(
                navigation,
                requirement,
                source=source,
                computation_scope=session.current_computation_scope,
                external_suspend=True,
            )
            if outcome.status is TerrainInteractionHandoffStatus.ACTIVE:
                self._planned_minings[requirement.interaction_id] = PlannedExplorationMining(
                    requirement, 1, planned.work_face,
                )
                self._mode = "planned"
                self._stop_requested_for_active = False
                self._hard_cancelled_for_active = False
            return


BlockPlacementHandoff = TerrainInteractionHandoff
