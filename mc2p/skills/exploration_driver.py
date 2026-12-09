"""Explore through known walkable destinations using formal navigation frames."""
from __future__ import annotations

import time

from mc2p.contracts.common import FieldStatusV0
from mc2p.motion_nav.goal_planning_policy import GoalPlanningPolicy
from mc2p.motion_nav.goal_observation import ObservedGoalStatus
from mc2p.motion_nav.goal_reach_policy import GoalReachPolicy
from mc2p.motion_nav.motion_risk import TaskDamageBudget
from mc2p.motion_nav.movement_transition import GoalState
from mc2p.motion_nav.retry_ledger import TaskDemandState
from mc2p.motion_nav.terrain_change_planner import (
    TerrainChangePolicy,
    normalize_terrain_change_policy,
)
from mc2p.motion_nav.world_interaction import (
    MiningToolPolicy, spendable_placement_blocks,
    summarize_hotbar_mining_tools,
)
from mc2p.runtime.player_runtime_v1 import RuntimeStepResultV1
from mc2p.skills.exploration_decisions import (
    ExplorationDecisions, ExplorationState, PlannedExplorationMining,
    PlannedExplorationPlacement,
)
from mc2p.skills.exploration_step import ExplorationStep
from mc2p.skills.navigation_session_driver import RuntimeNavigationDriver
from mc2p.skills.placement_handoff import (
    TerrainInteractionHandoffStatus,
    TerrainWork,
)


class ExplorationDriver:
    def __init__(self, navigation: RuntimeNavigationDriver, *, task_id: str,
                 goal_id: str, goal: GoalState, profiles,
                 clock_ns=time.perf_counter_ns, search_worker=None,
                 damage_budget: TaskDamageBudget | None = None,
                 terrain_change_policy: TerrainChangePolicy | None = None):
        self._navigation = navigation
        navigation.session.enable_ground_route_optimization()
        self.task_id = task_id
        self.goal_id = goal_id
        self._clock = clock_ns
        self._damage_budget = damage_budget
        policy = self._terrain_change_policy = normalize_terrain_change_policy(terrain_change_policy)
        if policy is not None:
            navigation.session.set_terrain_authorization(policy, known_map_planning=False)
        self._decisions = ExplorationDecisions(
            goal=goal, profiles=profiles,
            search_worker=search_worker,
            terrain_change_policy=policy,
            ledger=(None if policy is None else (lambda: self.navigation.session.terrain_ledger)))
        self._terrain_work = (
            None if policy is None
            else TerrainWork(
                navigation.runtime,
                policy=policy,
                may_continue=lambda: not self._stop_requested,
                clock_ns=clock_ns,
            )
        )
        self._mining_tool_policy = (
            None if policy is None or policy.mining is None
            else MiningToolPolicy(policy.mining.allowed_tool_kinds,
                                  policy.mining.min_tool_durability_reserve,
                                  policy.mining.max_expected_break_ticks)
        )
        self._state = ExplorationState.READY
        self._reason = "not_started"
        self._revision = 1
        self._generation = 0
        self._checkpoint_history = []
        self._session_root_id = navigation.session.report.session_id
        self._step = ExplorationStep(task_id=task_id, goal_id=goal_id, clock_ns=clock_ns)
        self._stop_requested = False

    @property
    def _terrain_handoff(self):
        return None if self._terrain_work is None else self._terrain_work.handoff

    @property
    def confirmed_placements(self) -> int:
        return 0 if self._terrain_work is None else self._terrain_work.confirmed_placements

    @property
    def confirmed_minings(self) -> int:
        return 0 if self._terrain_work is None else self._terrain_work.confirmed_minings

    @property
    def _active_placement(self) -> PlannedExplorationPlacement | None:
        return None if self._terrain_work is None else self._terrain_work.active_planned_placement

    @property
    def _active_mining(self) -> PlannedExplorationMining | None:
        return None if self._terrain_work is None else self._terrain_work.active_planned_mining

    @property
    def _look_source(self):
        return self._step.look_source

    @property
    def goal(self):
        return self._decisions.goal

    @goal.setter
    def goal(self, goal):
        self._decisions.goal = goal

    @property
    def gate_events(self):
        snapshot = self.navigation.session.checkpoint_snapshot
        return (*self._checkpoint_history, *snapshot.events)

    @property
    def search_diagnostics(self):
        return self._decisions.search_diagnostics

    @property
    def route_recompute_timings(self):
        return self._decisions.route_recompute_timings

    @property
    def logic_timings(self):
        return self._decisions.logic_timings

    @property
    def _current(self):
        return self._decisions._current

    @property
    def _current_position(self):
        return self._decisions._current_position

    @property
    def _view(self):
        return self._decisions._view

    @property
    def _information(self):
        return self._decisions._information

    @property
    def _submitted(self):
        return self._decisions._submitted

    @property
    def _submitted_position(self):
        return self._decisions._submitted_position

    @property
    def _excluded(self):
        return self._decisions._excluded

    @property
    def _watch(self):
        return self._decisions._watch

    @property
    def _suggested_route(self):
        return self._decisions._suggested_route

    @property
    def _goal_position(self):
        return self._decisions._goal_position

    @property
    def _destination(self):
        return self._decisions._destination

    def close(self):
        """End the search task and release its binding to the worker."""
        self._decisions.close()

    @property
    def state(self):
        return self._state

    @property
    def reason(self):
        return self._reason

    @property
    def navigation(self):
        return self._navigation

    @property
    def remaining_mining_budget(self) -> int:
        return self._decisions.remaining_mining_budget

    @property
    def remaining_placement_budget(self) -> int:
        return self._decisions.remaining_placement_budget

    @property
    def released(self) -> bool:
        return (self._stop_requested and self._look_source is None
                and (self._terrain_work is None or not self._terrain_work.active)
                and self.navigation.source is None)

    def stop(self, reason: str) -> None:
        if not self._stop_requested:
            self._reason = reason
            self._stop_requested = True
        self._release_look()
        if self._terrain_work is not None and self._terrain_work.active:
            self._terrain_work.cancel(self.reason)
        if ((self._terrain_work is None or not self._terrain_work.active)
                and self.navigation.source is not None):
            self.navigation.release(self.reason)
        self.close()

    def _finish(self, state, reason):
        self._state, self._reason = state, reason
        self.stop(reason)

    def _release_tick(self, profile, owner_deadline_ns):
        if self.released:
            return None
        if self._terrain_work is not None and self._terrain_work.active:
            return self._terrain_work.tick(
                self.navigation, profile, owner_deadline_ns,
            ).step_result
        self.navigation.release(self.reason)
        if self.released:
            return None
        return self.navigation.tick(profile, owner_deadline_ns)

    def _subgoal(self, position):
        return self._decisions._subgoal(position)

    @staticmethod
    def _inside(position, goal):
        region = goal.region.as_tuple()
        return all(lo <= value <= hi for lo, value, hi in
                   zip(region[:3], position, region[3:]))

    def _available_placement_blocks(self, observation) -> int | None:
        policy = self._terrain_change_policy
        if policy is None or policy.placement is None:
            return None
        inventory = getattr(observation, "inventory", None)
        if (inventory is None
                or inventory.status is not FieldStatusV0.VALID
                or inventory.value is None):
            return None
        return spendable_placement_blocks(
            inventory.value, policy.placement.material,
        )

    def _hotbar_mining_tools(self, observation) -> tuple[str, ...] | None:
        if self._mining_tool_policy is None:
            return None
        inventory = getattr(observation, "inventory", None)
        if (inventory is None or inventory.status is not FieldStatusV0.VALID
                or inventory.value is None):
            return ()
        return summarize_hotbar_mining_tools(inventory.value, self._mining_tool_policy)

    def start(self, now_ns: int) -> None:
        observation = self.navigation.runtime.observation
        frame = self.navigation.session.ingest(observation)
        self.navigation.start(
            self.goal_id, self._revision, self.goal, now_ns,
            task_id=self.task_id, reach_policy=GoalReachPolicy.KEEP_ACTIVE_ON_REACH,
            planning_policy=GoalPlanningPolicy.FOLLOW_ROUTE_ADVICE,
            **({} if self._damage_budget is None else {"damage_budget": self._damage_budget}),
        )
        tick = frame.body.movement_tick_id
        self._decisions.destination_submitted(
            frame, frame.body.sequence_id if tick is None else tick)
        self._decisions.bind(
            frame, state_anchor=self._state_anchor(),
            damage_budget=getattr(self.navigation.session, "remaining_damage_budget", None),
            available_placement_blocks=self._available_placement_blocks(observation),
            hotbar_mining_tools=self._hotbar_mining_tools(observation),
            session=self.navigation.session)
        self._state, self._reason = ExplorationState.EXPLORING, "exploring"

    def _unknowns(self, world, node):
        return self._decisions._unknowns(world, node)

    def _request_air(self, frame, view, forward_missing=()):
        ExplorationStep.request_air(
            self.navigation, self._decisions, frame, view, forward_missing)

    def _next_revision(self):
        self._revision += 1
        return self._revision

    def _continue_failed_subgoal(self, frame, profile, owner_deadline_ns):
        session = self.navigation.session
        tick = frame.body.movement_tick_id
        if tick is None:
            tick = self.navigation.runtime.observation.sequence_id
        terminal = self._decisions.failed_subgoal(frame, tick, session.report.reason)
        if terminal is not None:
            self._finish(terminal.state, terminal.reason)
            return None
        self._release_look()
        if not self.navigation.release(session.report.reason):
            return self.navigation.tick(profile, owner_deadline_ns)
        continuation = session.same_task_continuation_evidence()
        if continuation is None:
            self._finish(ExplorationState.FAILED, "navigation_task_continuation_unavailable")
            return None
        self._generation += 1
        self._checkpoint_history.extend(session.checkpoint_snapshot.events)
        successor = session.rebuild_same_task(
            f"{self._session_root_id}-explore-{self._generation}", continuation)
        self._navigation = RuntimeNavigationDriver(
            self.navigation.runtime, successor, clock_ns=self._clock)
        # Restart with the registered limit. The transferred ledger accounts for spending.
        self.navigation.start(
            self.goal_id, self._revision, self.goal, self._clock(),
            task_id=self.task_id, reach_policy=GoalReachPolicy.KEEP_ACTIVE_ON_REACH,
            planning_policy=GoalPlanningPolicy.FOLLOW_ROUTE_ADVICE,
            **({} if self._damage_budget is None else {"damage_budget": continuation.damage_budget}),
        )
        self._decisions.destination_submitted(frame, tick)
        self._decisions.restarted()
        return None

    def _state_anchor(self):
        runtime = self.navigation.runtime
        ledger = getattr(runtime, 'input_ledger', None)
        return (None if ledger is None else
                self.navigation.session.execution_anchor(runtime.observation, ledger))

    def tick(self, profile, owner_deadline_ns: int) -> RuntimeStepResultV1 | None:
        if self._stop_requested:
            return self._release_tick(profile, owner_deadline_ns)
        session = self.navigation.session
        observation = self.navigation.runtime.observation
        frame = session.ingest(observation)
        tick = frame.body.movement_tick_id
        if tick is None:
            tick = observation.sequence_id
        if self._terrain_work is not None and self._terrain_work.active:
            return self._terrain_work.tick(
                self.navigation, profile, owner_deadline_ns, frame=frame, tick=tick,
            ).step_result
        if session.report.terminal:
            result = self._continue_failed_subgoal(frame, profile, owner_deadline_ns)
            if self.state is ExplorationState.FAILED or self.navigation.session is session:
                return result
            session = self.navigation.session
            frame = session.ingest(self.navigation.runtime.observation)
        decisions = self._decisions
        own = observation.self_state.value
        decision = decisions.decide(frame, tick, session=session, state_anchor=self._state_anchor(),
            look_granted=self._step._control_path == 'conditioned_look',
            eye_height=None if own is None else own.eye_height_blocks,
            available_placement_blocks=self._available_placement_blocks(observation),
            hotbar_mining_tools=self._hotbar_mining_tools(observation),
            recently_placed=(() if self._mining_tool_policy is None
                             else tuple(sorted(session.terrain_ledger.recently_placed))))
        if decision.terminal is not None:
            self._finish(decision.terminal.state, decision.terminal.reason)
            return self._release_tick(profile, owner_deadline_ns)
        planned = decision.planned_mining or decision.planned_placement
        if planned is not None and self._terrain_work is not None:
            self._release_look()
            if session.active_route is not None:
                self._step.clear_advice(self.navigation)
            outcome = self._terrain_work.begin_planned(
                self.navigation, decisions, planned, frame, tick,
            )
            if outcome.status is TerrainInteractionHandoffStatus.SUSPENDING:
                return self.navigation.tick(profile, owner_deadline_ns)
            if outcome.status is TerrainInteractionHandoffStatus.ACTIVE:
                return self._terrain_work.tick(
                    self.navigation, profile, owner_deadline_ns, frame=frame, tick=tick,
                ).step_result
        return self._step.tick(
            self.navigation, decisions, decision, frame, tick, profile, owner_deadline_ns,
            next_revision=self._next_revision, request_air=self._request_air,
            look_target=self._look_target, control=self._control).result

    def _look_target(self, cells, *, target=None):
        return ExplorationStep.look_target(
            self.navigation, self._decisions, cells, target=target)

    def _release_look(self):
        self._step.release_look(self.navigation)

    def _control(self, profile, owner_deadline_ns, aim):
        step = self._step.control(self.navigation, profile, owner_deadline_ns, aim)
        if self._goal_stably_satisfied():
            self._finish(ExplorationState.ARRIVED, "arrived")
        return step.result

    def _goal_stably_satisfied(self):
        session = self.navigation.session
        return (self.navigation.goal == self.goal
                and session.task_demand_state is TaskDemandState.STABLE_SATISFIED
                and session.report.goal_revision == self.navigation.goal_revision
                and session.report.observed_goal_status is ObservedGoalStatus.SATISFIED)
