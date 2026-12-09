"""Coordinate known-map navigation and terrain interactions."""
from __future__ import annotations

from dataclasses import dataclass
import time
from typing import Callable

from mc2p.contracts.behavior import BehaviorProfileV0
from mc2p.contracts.common import ContractViolation, require_nonnegative_int
from mc2p.motion_nav.movement_transition import GoalState
from mc2p.motion_nav.navigation_session import NavigationSession
from mc2p.runtime.player_runtime_v1 import PlayerRuntimeV1, RuntimeStepResultV1
from mc2p.skills.block_mining_driver import RuntimeBlockMiningDriver
from mc2p.skills.block_placement_driver import RuntimeBlockPlacementDriver
from mc2p.skills.navigation_session_driver import (
    RuntimeNavigationDriver,
    RuntimeNavigationDriverState,
)
from mc2p.skills.placement_handoff import (
    TerrainInteractionHandoffStatus,
    TerrainWork,
)


@dataclass(frozen=True, slots=True)
class WorldChangeNavigationReport:
    state: str
    reason: str
    confirmed_placements: int
    active_interaction_id: str | None
    terminal: bool
    confirmed_minings: int = 0
    remaining_mining_budget: int = 0


class RuntimeWorldChangeNavigationDriver:
    """Keep one final goal while a terrain interaction owns the input source."""

    def __init__(
        self,
        runtime: PlayerRuntimeV1,
        session: NavigationSession,
        *,
        clock_ns: Callable[[], int] = time.perf_counter_ns,
    ) -> None:
        if type(runtime) is not PlayerRuntimeV1 or type(session) is not NavigationSession:
            raise ContractViolation("world-change navigation requires formal Runtime and session")
        self.runtime = runtime
        self.session = session
        self._clock = clock_ns
        self.navigation = RuntimeNavigationDriver(
            runtime, session, clock_ns=clock_ns,
        )
        self._work = TerrainWork(runtime, may_continue=lambda: False, clock_ns=clock_ns)
        self._pending_goal_update: tuple[str, int, GoalState] | None = None
        self._pending_terminal: tuple[str, str] | None = None
        self._state = "ready"
        self._reason = "not_started"

    @property
    def placement(self) -> RuntimeBlockPlacementDriver | None:
        return self._work.placement

    @property
    def mining(self) -> RuntimeBlockMiningDriver | None:
        return self._work.mining

    @property
    def report(self) -> WorldChangeNavigationReport:
        return WorldChangeNavigationReport(
            self._state,
            self._reason,
            self._work.confirmed_placements,
            self._work.active_interaction_id,
            self._state in {"success", "failed", "cancelled"},
            self._work.confirmed_minings,
            self.session.mining_remaining,
        )

    def start(
        self,
        goal_id: str,
        goal_revision: int,
        goal: GoalState,
        now_ns: int,
    ) -> None:
        if self._state != "ready":
            raise ContractViolation("world-change navigation already started")
        self.navigation.start(goal_id, goal_revision, goal, now_ns)
        self._sync_navigation()

    def replace_goal(
        self,
        goal_id: str,
        goal_revision: int,
        goal: GoalState,
        now_ns: int,
    ) -> None:
        """Apply the latest goal after resolving any dispatched terrain interaction."""
        require_nonnegative_int(now_ns, "world-change goal update time")
        latest_revision = (
            self._pending_goal_update[1]
            if self._pending_goal_update is not None
            else self.navigation.goal_revision
        )
        if (self.navigation.goal_id is None
                or goal_id != self.navigation.goal_id
                or type(goal_revision) is not int
                or latest_revision is None or goal_revision <= latest_revision
                or type(goal) is not GoalState):
            raise ContractViolation("world-change goal update is stale")
        if not self._work.active:
            self.navigation.replace_goal(goal_id, goal_revision, goal, now_ns)
            self._sync_navigation()
            return
        mining = self._work.mining is not None
        name = "mining" if mining else "placement"
        action = "mining" if mining else "placing"
        self._work.request_stop("goal_revised_before_dispatch")
        if not self._work.active:
            self.navigation.replace_goal(goal_id, goal_revision, goal, now_ns)
            self._sync_navigation()
            return
        self._pending_goal_update = (goal_id, goal_revision, goal)
        self._state = action
        self._reason = (
            f"goal_update_waiting_for_{name}_body"
            if self._work.stopping_body
            else f"goal_update_waiting_for_{name}_result"
        )

    def tick(
        self,
        profile: BehaviorProfileV0,
        owner_deadline_ns: int,
    ) -> RuntimeStepResultV1 | None:
        if type(profile) is not BehaviorProfileV0:
            raise ContractViolation("world-change navigation requires a behavior profile")
        require_nonnegative_int(owner_deadline_ns, "world-change owner deadline")
        if self.report.terminal or self._state == "ready":
            raise ContractViolation("world-change navigation cannot tick")
        if self._pending_terminal is not None and not self._work.active:
            terminal_state, terminal_reason = self._pending_terminal
            result = None
            if self.navigation.source is not None:
                if self.navigation.state in {
                    RuntimeNavigationDriverState.RUNNING,
                    RuntimeNavigationDriverState.STOPPING,
                }:
                    result = self.navigation.tick(profile, owner_deadline_ns)
                if self.navigation.source is not None:
                    self._state = "stopping"
                    self._reason = "navigation_body_handoff_pending"
                    return result
            self._pending_terminal = None
            self._state, self._reason = terminal_state, terminal_reason
            return result
        if self._work.active:
            return self._tick_interaction(profile, owner_deadline_ns)
        if self.navigation.state is RuntimeNavigationDriverState.INTERACTION_REQUIRED:
            outcome = self._work.begin_required(self.navigation)
            mining = self._work.last_required_is_mining
            if outcome.status is TerrainInteractionHandoffStatus.INVENTORY_UNAVAILABLE:
                if mining:
                    if not self.navigation.suspend_for_interaction():
                        return self.navigation.tick(profile, owner_deadline_ns)
                    self.session.reject_required_mining(self.runtime.observation, outcome.reason)
                    self.navigation.resume_after_interaction()
                    self._sync_navigation()
                    return None
                if self.navigation.release(outcome.reason):
                    self._state = "failed"
                    self._reason = outcome.reason
                else:
                    self._pending_terminal = ("failed", outcome.reason)
                    self._state = "stopping"
                    self._reason = "navigation_body_handoff_pending"
                return None
            if outcome.status is TerrainInteractionHandoffStatus.SUSPENDING:
                self._state = "navigating"
                self._reason = outcome.reason
                return self.navigation.tick(profile, owner_deadline_ns)
            self._state = "mining" if mining else "placing"
            self._reason = outcome.reason
            return self._tick_interaction(profile, owner_deadline_ns)
        result = self.navigation.tick(profile, owner_deadline_ns)
        self._sync_navigation()
        return result

    def cancel(self, reason: str) -> None:
        if not isinstance(reason, str) or not reason.strip():
            raise ContractViolation("world-change cancellation reason is required")
        if self._work.active:
            self._work.cancel(reason)
        self._pending_goal_update = None
        if not self.session.report.terminal:
            self.session.cancel(reason)
        if self._work.active:
            self._pending_terminal = ("cancelled", reason.strip())
            self._state = "stopping"
            self._reason = ("mining_body_handoff_pending" if self._work.mining is not None
                            else "placement_body_handoff_pending")
            return
        if (self.navigation.source is not None
                and not self.navigation.release(reason)):
            self._pending_terminal = ("cancelled", reason.strip())
            self._state = "stopping"
            self._reason = "navigation_body_handoff_pending"
        else:
            self._state = "cancelled"
            self._reason = reason.strip()

    def release(self) -> None:
        """Release any remaining Runtime source after a terminal result."""
        if not self.report.terminal:
            raise ContractViolation("active world-change navigation cannot be released")
        self._work.release()
        if self.navigation.source is not None:
            if not self.navigation.release("world_change_navigation_finished"):
                raise ContractViolation(
                    "world-change navigation still owns an unfinished body action"
                )

    def _sync_navigation(self) -> None:
        mapping = {
            RuntimeNavigationDriverState.SUCCESS: "success",
            RuntimeNavigationDriverState.FAILED: "failed",
            RuntimeNavigationDriverState.CANCELLED: "cancelled",
            RuntimeNavigationDriverState.INTERACTION_REQUIRED: "interaction_required",
        }
        self._state = mapping.get(self.navigation.state, "navigating")
        self._reason = self.navigation.reason

    def _tick_interaction(
        self,
        profile: BehaviorProfileV0,
        owner_deadline_ns: int,
    ) -> RuntimeStepResultV1 | None:
        mining = self._work.mining is not None
        outcome = self._work.tick(self.navigation, profile, owner_deadline_ns)
        if outcome.status is TerrainInteractionHandoffStatus.STOPPING:
            self._state = "stopping"
            self._reason = outcome.reason
            return outcome.step_result
        if self._pending_terminal is not None and not self._work.active:
            self._state = "stopping"
            self._reason = "mining_body_released" if mining else "placement_body_released"
            return outcome.step_result
        if outcome.status in {
            TerrainInteractionHandoffStatus.CONFIRMED,
            TerrainInteractionHandoffStatus.DEPENDENCY_CHANGED,
        }:
            self._apply_pending_goal_or_sync()
        elif outcome.status is TerrainInteractionHandoffStatus.CANCELLED:
            if self._pending_goal_update is not None or mining:
                self._apply_pending_goal_or_sync()
            else:
                self._fail(outcome.reason)
        elif outcome.status is TerrainInteractionHandoffStatus.FAILED:
            if mining:
                self._apply_pending_goal_or_sync()
            else:
                self._fail(outcome.reason)
        else:
            self._state = "mining" if mining else "placing"
            self._reason = outcome.reason
        return outcome.step_result

    def _apply_pending_goal_or_sync(self) -> None:
        pending = self._pending_goal_update
        self._pending_goal_update = None
        if pending is None:
            self._sync_navigation()
            return
        goal_id, goal_revision, goal = pending
        self.navigation.replace_goal(
            goal_id, goal_revision, goal, self._clock(),
        )
        self._sync_navigation()

    def _fail(self, reason: str) -> None:
        if not self.session.report.terminal:
            self.session.cancel(reason)
        self._state = "failed"
        self._reason = reason
