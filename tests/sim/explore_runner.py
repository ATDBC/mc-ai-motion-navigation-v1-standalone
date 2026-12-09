"""Exploration simulation using real Runtime, session, control and native vision.

Only the calculator owns complete collision truth. The actor starts with its
reset observation and obtains every later fact through ordinary observations.
"""
from __future__ import annotations

from contextlib import ExitStack
from copy import deepcopy
from dataclasses import asdict, dataclass, field
import math
import pickle
import tempfile
import time
from unittest.mock import patch

from mc2p.contracts.behavior import BehaviorProfileV0
from mc2p.contracts.action_v1 import MovementV1
from mc2p.contracts.reset import ResetRequestV0
from mc2p.motion_nav.actions.registry import action_spec
from mc2p.motion_nav.execution_supervisor import ExecutionSupervisor
from mc2p.motion_nav.fixed_route import SyncTakeoffApproachState
from mc2p.motion_nav.motion_risk import TaskDamageBudget
from mc2p.motion_nav.navigation_session import NavigationSession, NavigationSessionProfiles
from mc2p.motion_nav.physics_adapter import PhysicsWorldView
from mc2p.motion_nav.physics_types import JAVA_1_21_RULESET
from mc2p.motion_nav import exploration_route
from mc2p.motion_nav.exploration_search import ExplorationSearchClient, fact_value
from tests.sim.exploration_search_worker import DeterministicExplorationSearchWorker
from mc2p.motion_nav.world_model import CellKnowledge, ObservationStamp
from mc2p.runtime.player_runtime_v1 import PlayerRuntimeV1
from mc2p.runtime.trace import NullTraceWriterV0
from mc2p.skills.exploration_driver import ExplorationDriver, ExplorationState
from mc2p.skills.navigation_session_driver import RuntimeNavigationDriver
from scripts.exploration_fabric_runtime import segment_geometry
from tests.sim.backend import Perturbations, Scene
from tests.sim.native_vision import NativeVisionBackend
from tests.sim.runner import CONFIG, InlineMotionWorker, InlinePlannerWorker, LatencyMotionWorker, _goal


class _FrameRows:
    """Spool complete diagnostics until control has finished, preserving tuples."""
    def __init__(self):
        self._stream = tempfile.TemporaryFile(mode="w+b")

    def append(self, row):
        # A fresh dump has no persistent memo retaining prior frame objects.
        pickle.dump(row, self._stream, protocol=pickle.HIGHEST_PROTOCOL)

    def read(self):
        self._stream.seek(0)
        rows = []
        while True:
            try:
                rows.append(pickle.load(self._stream))
            except EOFError:
                return rows

    def close(self):
        self._stream.close()


def complete_truth_halo(backend):
    """Complete calculator truth without changing sensor or actor knowledge."""
    scene = backend.scene
    original_volume = scene.volume
    original_solids = dict(scene.solids)
    sensor_geometry = getattr(backend, "_vision_geometry", None)
    sensor_cells = getattr(backend, "_vision_cells", None)
    sensor_cache = getattr(backend, "_vision_cache", None)
    (x0, x1), (y0, y1), (z0, z1) = original_volume
    bounds = ((x0 - 2, x1 + 2), (y0 - 2, y1), (z0 - 2, z1 + 2))
    view = backend.truth.view()
    missing = tuple((x, y, z)
                    for x in range(bounds[0][0], bounds[0][1] + 1)
                    for y in range(bounds[1][0], bounds[1][1] + 1)
                    for z in range(bounds[2][0], bounds[2][1] + 1)
                    if (x, y, z) not in scene.solids
                    and view.cell((x, y, z)).knowledge is CellKnowledge.UNKNOWN)
    sequence = backend.sequence
    stamp = ObservationStamp(backend._truth_session, sequence, sequence, "sim", sequence)
    backend.truth.confirm_air(stamp, missing)
    backend.world = PhysicsWorldView(backend.truth.view(), JAVA_1_21_RULESET)
    return dict(kind="calculator_test_truth_floor_halo", bounds=bounds,
                added_air_cells=len(missing), solid_unchanged=scene.solids == original_solids,
                volume_unchanged=scene.volume == original_volume,
                sensor_unchanged=(getattr(backend, "_vision_geometry", None) is sensor_geometry
                                  and getattr(backend, "_vision_cells", None) is sensor_cells
                                  and getattr(backend, "_vision_cache", None) is sensor_cache),
                actor_knowledge_accessed=False)


@dataclass
class ExploreResult:
    result: str
    reason: str
    arrival_tick: int | None
    total_ticks: int
    distance: float
    first_movement_tick: int | None
    stalls: list[dict]
    collision_frames: int
    submissions: list[dict]
    trace: list[dict]
    driver_arrival_tick: int | None
    same_task_continuations: int
    final_position: tuple[float, float, float]
    fixture_truth_padding: dict
    exploration_targets: list[dict] = field(default_factory=list)
    segment_events: list[dict] = field(default_factory=list)
    prefix_events: list[dict] = field(default_factory=list)
    gate_events: list[dict] = field(default_factory=list)
    logic_timings: list[dict] = field(default_factory=list)
    search_diagnostics: dict = field(default_factory=dict)

    @property
    def stall_count(self):
        return len(self.stalls)

    @property
    def stall_ticks(self):
        return sum(stall["ticks"] for stall in self.stalls)


def _inside(position, region):
    return all(lo <= value <= hi for lo, value, hi in
               zip(region.as_tuple()[:3], position, region.as_tuple()[3:]))


def _horizontal(a, b):
    return math.hypot(a[0] - b[0], a[2] - b[2])


def _unknowns(explorer, node=None):
    node = explorer._current if node is None else node
    view = explorer._view
    frame = explorer.navigation.runtime.navigation_observation_adapter.latest_frame
    if view is None or frame is None:
        return ()
    information = explorer._information
    required = (information[1] if information is not None and information[0] == node
                else tuple(p for p,source in view.questions if source==node))
    return tuple(cell for cell in required
                 if frame.world.cell(cell).knowledge is CellKnowledge.UNKNOWN)


def _node_key(node):
    return None if node is None else str(node)


def _planning_result(candidate):
    return dict(status=candidate.status.value, reasons=candidate.reasons,
                goal_revision=candidate.goal_revision,
                expanded_nodes=candidate.expanded_nodes,
                nodes=len(candidate.path), information_need=(None if candidate.information_need is None
                                                            else asdict(candidate.information_need)))


def _body_route_snapshot(session):
    route = session.body_route_snapshot
    if route is None:
        return None
    return dict(route_id=route.route_id, route_revision=route.route_revision,
                source_request_id=route.source_request_id,
                goal_id=route.goal_id, goal_revision=route.goal_revision,
                fixed_route_length_blocks=route.fixed_route_length_blocks,
                connection_length_blocks=route.connection_length_blocks)


def _legacy_need_reason(selected_revision, gate_revision, remaining):
    if selected_revision is None:
        return "no_executable_prefix"
    if gate_revision is not None and selected_revision == gate_revision and remaining < 4.:
        return "checkpoint_lead"
    return None


def _legacy_after_tick_start(reason, before, after, input_remaining):
    if reason == "checkpoint_lead" and (input_remaining is None or input_remaining >= 4.):
        return after
    return before


_BRAKING_REASONS = frozenset({
    "goal_braking", "completion_region_tail_braking", "fixed_route_stall_braking",
    "cancel_braking", "corner_speed_control", "sync_takeoff_no_safe_approach",
    "braking_release_requires_information", "braking_release_unsupported_geometry",
    "braking_release_no_safe_reverse", "inherited_sprint_deceleration",
})


def _strict_prefix_at_need(control, active_strict):
    if control is None or control.executor.state.value not in ('running', 'cancelling'):
        return None
    actions = control.route.action_route.actions
    index = control.action_index
    if not 0 <= index < len(actions):
        return None
    kind = action_spec(actions[index]).kind_name
    if kind != 'walk':
        already_applied = (active_strict is not None and active_strict[0] is control
                           and active_strict[1]['action_index'] == index)
        if already_applied or control.executor.current_verified_action_started():
            return 'executing', kind
    elif (index + 1 < len(actions)
          and control.executor.sync_takeoff_approach_state() is SyncTakeoffApproachState.APPROACHING):
        following = action_spec(actions[index + 1]).kind_name
        if following != 'walk':
            return 'approach', following
    return None


class _NavigationTrace:
    """Correlate simulator input samples with the arbiter and the incumbent route."""

    def __init__(self, runtime, goal):
        self.runtime = runtime
        self.goal = goal
        self.events = []
        self.dispatches = {}
        self.commands = {}
        self.selections = {}
        self.applied_cursor = 0
        self.observed = {runtime.observation.sequence_id: time.perf_counter_ns()}
        self.fact_observations = {}
        self.observed_fact_frame = None
        self.latest_selected = None
        self.takeovers = set()
        self.offer_facts = {}
        self.goal_search_sequence = {}
        self.advice_search_sequence = {}
        self.advice_published_tick = {}
        self.pending_triggers = {}
        self.search_triggers = {}
        self.search_from_tick = {}
        self.gate_revisions = {}
        self.need = None
        self.serial = 0
        self.last_owner_id = None
        self.task_started_ns = 0
        self.advice_control_ns = 0
        self.active_strict = None
        self.strict_execution = None
        self.was_on_ground = True

    def observe_fact_changes(self, frame, observed_ns):
        key = frame.session, frame.body.sequence_id
        if self.observed_fact_frame == key:
            return
        self.observed_fact_frame = key
        for position in frame.changed_cells:
            value = fact_value(frame.world.cell(position))
            fact_key = frame.session, position
            previous = self.fact_observations.get(fact_key)
            if previous is None or previous[0] != value:
                self.fact_observations[fact_key] = value, observed_ns, frame.body.movement_tick_id

    def install(self, stack):
        native_dispatch = self.runtime._backend_step
        adapter = self.runtime.navigation_observation_adapter
        native_ingest = adapter.ingest
        native_register = NavigationSession.register_verified_submission
        native_offer = ExecutionSupervisor.offer_route
        native_queue = ExplorationSearchClient._queue
        native_flush = ExplorationSearchClient._flush
        native_advance = NavigationSession._advance_route_advice

        def advance(session, *args, **kwargs):
            started = time.perf_counter_ns()
            try:
                return native_advance(session, *args, **kwargs)
            finally:
                self.advice_control_ns += time.perf_counter_ns() - started

        def ingest(observation):
            at = self.observed.setdefault(observation.sequence_id, time.perf_counter_ns())
            frame = native_ingest(observation)
            self.observe_fact_changes(frame, at)
            return frame

        def dispatch(action, deadline, request):
            self.dispatches[action.request_sequence_id] = time.perf_counter_ns()
            result = native_dispatch(action, deadline, request)
            self.observed.setdefault(result.observation.sequence_id, time.perf_counter_ns())
            return result

        def offer(supervisor, control, frame, *args, **kwargs):
            accepted = native_offer(supervisor, control, frame, *args, **kwargs)
            route = control.route
            key = route.route_id, route.route_revision
            at = time.perf_counter_ns()
            diagnostic = supervisor.last_offer_diagnostic or {}
            self.events.append(dict(kind="offer", route_id=route.route_id,
                route_revision=route.route_revision, goal_revision=route.goal_revision, offered_ns=at,
                accepted=accepted, reason=diagnostic.get("branch")))
            if accepted:
                latest_observed, facts_complete = None, True
                for cell in route.corridor.dependencies:
                    known = self.fact_observations.get((frame.session, cell))
                    value = fact_value(frame.world.cell(cell))
                    observed_ns = None if known is None or known[0] != value else known[1]
                    facts_complete &= observed_ns is not None
                    if observed_ns is not None:
                        latest_observed = max(latest_observed or observed_ns, observed_ns)
                self.offer_facts[key] = latest_observed, facts_complete
            return accepted

        def queue(client, reasons):
            native_queue(client, reasons)
            when = self.observed.get(self.runtime.observation.sequence_id)
            stamped = self.pending_triggers.setdefault(client, {})
            for reason in reasons:
                stamped[reason] = when

        def flush(client):
            requests = client.diagnostics["requests"]
            count = len(requests)
            native_flush(client)
            if len(requests) > count:
                stamped = self.pending_triggers.pop(client, {})
                for request in requests[count:]:
                    self.search_triggers[request["sequence"]] = tuple(
                        (reason, stamped.get(reason)) for reason in request["triggers"])
                    self.search_from_tick[request["sequence"]] = client._inflight.body.movement_tick_id

        def register(session, proposal, *, control_sequence, actual_movement=None):
            progress = getattr(session, "route_advice_progress", None)
            need = None if progress is None else progress.need
            native_register(session, proposal, control_sequence=control_sequence,
                            actual_movement=actual_movement)
            progress_after = getattr(session, "route_advice_progress", None)
            takeover = getattr(progress_after, "takeover", None)
            if takeover is not None and takeover.control_sequence != control_sequence:
                takeover = None
            selected = session._supervisor._selected_route_input
            control, decision = proposal.route_control, proposal.route_decision
            dispatch_ns = self.dispatches.get(control_sequence)
            if (control is None or decision is None or selected is None or dispatch_ns is None
                    or selected[0] is not control or selected[2] != control_sequence):
                return
            route = control.route
            key = route.route_id, route.route_revision
            self.commands[control_sequence] = dict(control_sequence=control_sequence,
                route_id=route.route_id, goal_revision=route.goal_revision,
                action_index=decision.action_index, reason=decision.reason_code,
                braking=decision.reason_code in _BRAKING_REASONS,
                destination=(route.goal_state == self.goal
                             and decision.action_index == len(route.action_route.actions) - 1))
            if (session._supervisor.incumbent_route is not control or not decision.submit_input
                    or decision.state.value != "running" or decision.movement == MovementV1()):
                return
            search_sequence = self.goal_search_sequence.get((session.session_id, route.goal_revision))
            version = None
            if progress is not None:
                if takeover is not None:
                    version = takeover.version
                elif progress.accepted.accepted_prefix_id == route.route_id:
                    version = progress.accepted_version
                elif '/fallback-' in route.source_request_id:
                    version = progress.version
                search_sequence = self.advice_search_sequence.get(
                    (session.session_id, route.goal_revision, version))
            last_fact, facts_complete = self.offer_facts.get(key, (None, False))
            need_id = None if takeover is None else takeover.need_id
            if progress_after is not None and not hasattr(progress_after, "takeover"):
                need_id = None if need is None else need.need_id
            self.selections[control_sequence] = (control, decision.action_index, dict(
                kind="takeover", session_id=session.session_id,
                route_id=route.route_id, route_revision=route.route_revision,
                goal_revision=route.goal_revision, control_sequence=control_sequence,
                route_version=version, need_id=need_id, dispatch_ns=dispatch_ns,
                confirmed_ns=(time.perf_counter_ns() if takeover is None else takeover.confirmed_ns),
                search_sequence=search_sequence, last_dependency_observed_ns=last_fact,
                fact_provenance_complete=(facts_complete and
                    (search_sequence is None or search_sequence in self.search_triggers)),
                trigger_fact_observations=self.search_triggers.get(search_sequence, ())))

        initial = adapter.latest_frame
        if initial is not None:
            self.observe_fact_changes(initial, self.observed[initial.body.sequence_id])
        stack.enter_context(patch.object(adapter, "ingest", ingest))
        stack.enter_context(patch.object(self.runtime, "_backend_step", dispatch))
        stack.enter_context(patch.object(ExecutionSupervisor, "offer_route", offer))
        stack.enter_context(patch.object(NavigationSession, "register_verified_submission", register))
        stack.enter_context(patch.object(ExplorationSearchClient, "_queue", queue))
        stack.enter_context(patch.object(ExplorationSearchClient, "_flush", flush))
        stack.enter_context(patch.object(NavigationSession, "_advance_route_advice", advance))
        if hasattr(NavigationSession, "_begin_route_advice_need"):
            native_need = NavigationSession._begin_route_advice_need
            native_cancel = NavigationSession._cancel_route_advice_need

            def begin_need(session, *args, **kwargs):
                existing = session.route_advice_progress.need
                started = time.perf_counter_ns()
                need = native_need(session, *args, **kwargs)
                if existing is None:
                    event = asdict(need)
                    event.setdefault("started_ns", started)
                    control = session._supervisor.incumbent_route
                    same_route = (control is not None
                                  and control.route.route_id == need.incumbent_route_id)
                    if "has_executable_prefix" not in event:
                        event["has_executable_prefix"] = (
                            same_route
                            and control.executor.state.value == "running"
                            and need.remaining_blocks > 1.e-8)
                    strict = _strict_prefix_at_need(control, self.active_strict) if same_route else None
                    if strict is not None:
                        event["has_executable_prefix"] = True
                        event["strict_prefix_phase"], event["strict_prefix_kind"] = strict
                    self.events.append(dict(event, kind="need", basis="navigation",
                                            session_id=session.session_id))
                return need

            def cancel_need(session, reason):
                progress = session.route_advice_progress
                need = None if progress is None else progress.need
                if need is not None and reason != "takeover":
                    self.events.append(dict(kind="need_cancelled", basis="navigation",
                        need_id=need.need_id, at_ns=time.perf_counter_ns(), reason=reason))
                return native_cancel(session, reason)

            stack.enter_context(patch.object(NavigationSession, "_begin_route_advice_need", begin_need))
            stack.enter_context(patch.object(NavigationSession, "_cancel_route_advice_need", cancel_need))

    def selection(self, session):
        if self.latest_selected is None:
            return None
        control, action_index = self.latest_selected
        if (session._supervisor.incumbent_route is not control
                or control.action_index != action_index or session._state.value != "executing"):
            return None
        return control.route

    def legacy_gate(self, explorer, position):
        gates = getattr(explorer, "_gates", None)
        gate = None if gates is None else gates.current
        if gate is None:
            return None, None, None
        session_id = explorer.navigation.session.session_id
        active = gates.active
        if active is not None and active.point == explorer._submitted_position:
            self.gate_revisions[(session_id, active.gate_id)] = explorer.navigation.goal_revision
        return (gate.gate_id, self.gate_revisions.get((session_id, gate.gate_id)),
                gates.remaining(explorer._suggested_route, position, gate))

    def observe_legacy(self, explorer, frame, observation_stamp, *, opened_phase):
        session = explorer.navigation.session
        if getattr(session, "route_advice_progress", None) is not None:
            return
        selected = self.selection(session)
        gate_id, gate_revision, remaining = self.legacy_gate(explorer, frame.body.position)
        selected_revision = None if selected is None else selected.goal_revision
        reason = _legacy_need_reason(selected_revision, gate_revision, remaining)
        goal_reached = (explorer._submitted == "G"
                        and explorer._submitted_position == explorer._goal_position
                        and session.task_demand_state.value == "stable_satisfied")
        tracking = (explorer.state is ExplorationState.EXPLORING
                    and not explorer._stop_requested and not goal_reached)
        if self.need is not None:
            if any(self._delivers_legacy_need(event) for event in self.events):
                self.need = None
            elif (not tracking or self.need["session_id"] != session.session_id
                  or (self.need["reason"] == "checkpoint_lead" and gate_id == self.need["gate_id"]
                      and remaining >= 4. and selected_revision == self.need["goal_revision"])):
                self.events.append(dict(kind="need_cancelled", basis="legacy",
                    need_id=self.need["need_id"], at_ns=time.perf_counter_ns(),
                    reason="need_released" if tracking else explorer.reason or "task_ended"))
                self.need = None
        if self.need is not None or not reason or not tracking:
            return
        self.serial += 1
        sequence, started_ns = observation_stamp
        self.need = dict(kind="need", basis="legacy", need_id=f"legacy-{self.serial}",
            session_id=session.session_id, goal_revision=(
                selected_revision if reason == "checkpoint_lead"
                else explorer.navigation.goal_revision or 0),
            incumbent_route_id=None if selected is None else selected.route_id,
            reason=reason, started_ns=max(self.task_started_ns, started_ns), observation_sequence=sequence,
            cold=not bool(self.takeovers),
            opened_phase=opened_phase, gate_id=gate_id, movement_tick=frame.body.movement_tick_id)
        self.events.append(self.need)

    def _delivers_legacy_need(self, event):
        need = self.need
        return (event["kind"] == "takeover" and event["session_id"] == need["session_id"]
                and event["dispatch_ns"] >= need["started_ns"]
                and event["route_id"] != need["incumbent_route_id"]
                and event["goal_revision"] >= need["goal_revision"]
                and (need["reason"] != "checkpoint_lead"
                     or event["goal_revision"] > need["goal_revision"]))

    def observe_applied(self, backend, incumbent):
        samples = backend.applied_commands
        for movement_tick, sequence, movement in samples[self.applied_cursor:]:
            selected = self.selections.pop(sequence, None)
            if selected is None:
                continue
            control, action_index, event = selected
            self.latest_selected = control, action_index
            key = event["session_id"], event["route_id"], event["route_revision"]
            actions = control.route.action_route.actions
            if key not in self.takeovers:
                self.takeovers.add(key)
                self.events.append(dict(event, applied_movement_tick=movement_tick,
                    previous_route_id=self.last_owner_id,
                    actions=tuple(segment_geometry(action) for action in actions),
                    applied_sprint=movement.sprint,
                    speed_blocks_per_second=math.hypot(
                        backend.state.velocity_blocks_per_tick[0],
                        backend.state.velocity_blocks_per_tick[2]) * 20.))
                self.last_owner_id = event["route_id"]
            if not 0 <= action_index < len(actions):
                continue
            action = actions[action_index]
            spec = action_spec(action)
            begins = (not backend.state.on_ground and self.was_on_ground
                      if spec.needs_solving else spec.kind_name == "step")
            if begins and self.active_strict is None:
                geometry = segment_geometry(action)
                world_session = self.runtime.navigation_observation_adapter.latest_frame.session
                candidate = control.executor._verified_motion.get(action_index)
                dependencies = set(action.dependencies)
                if candidate is not None:
                    dependencies.update(candidate.proof.world_dependencies)
                fact_ticks = [self.fact_observations.get((world_session, cell))
                              for cell in dependencies]
                evidence_tick = (max(item[2] for item in fact_ticks)
                                 if fact_ticks and all(
                                     item is not None and item[0][0] != CellKnowledge.UNKNOWN.value
                                     and item[2] is not None for item in fact_ticks) else None)
                following = actions[action_index + 1:action_index + 2]
                next_leg = None
                if following and action_spec(following[0]).kind_name == "walk":
                    next_leg = segment_geometry(following[0])["points"][:2]
                action_event = dict(action_index=action_index,
                    route_id=control.route.route_id, action=geometry, next_walk_leg=next_leg)
                self.events.append(dict(action_event, kind="strict_start", tick=movement_tick,
                    control_sequence=sequence, evidence_tick=evidence_tick,
                    search_from_tick=self.search_from_tick.get(event["search_sequence"]),
                    advice_published_tick=self.advice_published_tick.get(
                        (event["session_id"], event["goal_revision"], event["route_version"])),
                    selected_route_version=event["route_version"], jump=movement.jump,
                    sprint=movement.sprint, position=backend.state.position))
                self.active_strict = control, action_event, spec.needs_solving
        self.strict_execution = None
        if self.active_strict is not None:
            control, event, airborne = self.active_strict
            landed = airborne and backend.state.on_ground and not self.was_on_ground
            departed = (control.action_index != event["action_index"]
                        or control.executor.state.value != "running")
            if not departed or landed:
                self.strict_execution = event["action"]["kind"]
            if landed or departed:
                self.events.append(dict(event, kind="strict_end", tick=backend.movement_tick,
                    landed=landed, position=backend.state.position,
                    velocity=backend.state.velocity_blocks_per_tick))
                self.active_strict = None
        if self.strict_execution is None and (not backend.state.on_ground or not self.was_on_ground):
            # A drop can leave support on a neutral tick after its driven approach.
            strict = _strict_prefix_at_need(incumbent, None)
            if strict is not None and strict[0] == 'executing':
                self.strict_execution = strict[1]
        self.was_on_ground = backend.state.on_ground
        self.applied_cursor = len(samples)

    def drain(self, backend):
        applied = backend.applied_commands[-1] if backend.applied_commands else None
        command = None if applied is None or applied[0] != backend.movement_tick else self.commands.get(applied[1])
        events, self.events = self.events, []
        advice_ns, self.advice_control_ns = self.advice_control_ns, 0
        return dict(applied_route_input=command, navigation_events=events,
                    advice_control_ns=advice_ns, strict_execution=self.strict_execution)


def run_exploration(scene, start, goal, *, yaw_degrees=0., max_ticks=800,
                    planner_factory=InlinePlannerWorker, motion_factory=LatencyMotionWorker,
                    backend_factory=NativeVisionBackend,
                    trace_sink=None, perturbations: Perturbations | None = None,
                    add_floor=True, search_worker_mode="deterministic", frame_hook=None,
                    search_worker=None, capture_navigation=False,
                    damage_points: float = 0.0) -> ExploreResult:
    """Run until all exploration input sources have released.

    The driver's observed ARRIVED can follow the calculator's physical arrival
    by a frame. Both are retained; result always reports the driver's state.
    The caller's tick limit requests stop, then continues the release frames.
    All timings and diagnostic wrappers live in this test fixture.
    """
    if search_worker_mode not in ("deterministic", "process"):
        raise ValueError("search_worker_mode must be deterministic or process")
    class HaloBackend(backend_factory):
        def _build_truth(self):
            super()._build_truth()
            self.fixture_truth_padding = complete_truth_halo(self)

    clock = [100_000_000]
    fixture_scene = Scene(dict(scene.solids), scene.volume)
    if add_floor:
        fixture_scene = fixture_scene.with_floor()
    backend = HaloBackend(clock, fixture_scene,
                          start, yaw_degrees, perturbations=deepcopy(perturbations))
    runtime = PlayerRuntimeV1(backend, NullTraceWriterV0(), lambda: clock[0])
    reset = runtime.reset(ResetRequestV0("reset-explore", backend.episode, "test", 1,
                                        10_000_000_000))
    if not reset.succeeded:
        runtime.close()
        raise RuntimeError("exploration reset failed")
    profiles = NavigationSessionProfiles.load(CONFIG)
    planner = planner_factory()
    motion = motion_factory()
    motion.observe_simulated_movement_tick(backend.movement_tick)
    session = NavigationSession("explore-sim", profiles, planner_worker=planner,
                                motion_worker=motion, planning_margin_cells=1,
                                clock_ns=lambda: clock[0])
    if isinstance(motion, InlineMotionWorker):
        inbox = session._motion_result_inbox
        original_drain = inbox.drain_once

        def fixture_drain(worker, sequence):
            inbox.attach_worker(worker)
            if not inbox.wait_for_receiver(timeout=10.):
                raise AssertionError("motion receiver failed the fixture delivery barrier")
            return original_drain(worker, sequence)

        inbox.drain_once = fixture_drain
    driver = RuntimeNavigationDriver(runtime, session, clock_ns=lambda: clock[0])
    goal_state = _goal(goal)
    budget_args = {}
    if damage_points > 0.0:
        policy = "sim-budget"
        goal_state = _goal(goal, policy)
        budget_args["damage_budget"] = TaskDamageBudget(policy, damage_points)
    owned_search_worker = None
    if search_worker is None and search_worker_mode == "deterministic":
        owned_search_worker = search_worker = DeterministicExplorationSearchWorker()
    explorer = ExplorationDriver(driver, task_id="explore-task", goal_id="goal",
                                 goal=goal_state, profiles=profiles,
                                 clock_ns=lambda: clock[0],
                                 search_worker=search_worker, **budget_args)
    submissions, trace = [], _FrameRows()
    information_targets, segment_events, prefix_events = [], [], []
    previous_prefix = None
    previous_advance = 0
    progress_session_id = session.report.session_id
    previous_information = None
    previous_information_origin = None
    arrivals = dict(physical=None, driver=None)
    timing = dict(air_ns=0, search_client_ns=0)
    planner_results = []
    original_replace = RuntimeNavigationDriver.replace_goal
    original_observe = ExplorationSearchClient.observe
    original_air = ExplorationDriver._request_air
    original_control = ExplorationDriver._control
    original_poll = planner.poll_available
    navigation_trace = _NavigationTrace(runtime, goal_state) if capture_navigation else None
    original_advice = getattr(RuntimeNavigationDriver, "update_route_advice", None)

    def record_advice(active_driver, goal_id, revision, **kwargs):
        accepted = original_advice(active_driver, goal_id, revision, **kwargs)
        if accepted:
            sequence = None if explorer._view is None else explorer._view.sequence or None
            identity = active_driver.session.session_id, revision, kwargs["route_version"]
            frame = runtime.navigation_observation_adapter.latest_frame
            navigation_trace.advice_search_sequence[identity] = sequence
            tick = None if frame is None else frame.body.movement_tick_id
            navigation_trace.advice_published_tick[identity] = tick
            navigation_trace.events.append(dict(
                kind="route_advice", session_id=identity[0], goal_revision=revision,
                route_version=identity[2], search_sequence=sequence,
                tick=tick,
                points=kwargs["points"],
                strict_legs=tuple(dict(leg_index=leg.leg_index, kind=leg.kind, profile_id=leg.profile_id,
                    start_node_id=asdict(leg.start_node_id), end_node_id=asdict(leg.end_node_id))
                    for leg in kwargs.get("strict_legs", ())),
                reaches_destination=kwargs["reaches_destination"], at_ns=time.perf_counter_ns()))
        return accepted

    def record_replace(active_driver, goal_id, revision, subgoal, now_ns, **kwargs):
        body = active_driver.session.ingest(runtime.observation).body
        view = explorer._view
        old = explorer._submitted
        old_position = explorer._submitted_position
        old_reached = False
        if old_position is not None:
            if old == "G" and old_position == tuple(goal):
                old_reached = _inside(body.position, goal_state.region)
            else:
                x, y, z = old_position
                old_reached = (abs(body.position[0] - x) <= .5
                               and abs(body.position[1] - y) <= .08
                               and abs(body.position[2] - z) <= .5)
        target_position = tuple((a + b) / 2 for a, b in zip(
            subgoal.region.as_tuple()[:3], subgoal.region.as_tuple()[3:]))
        information = explorer._information
        remaining = _unknowns(explorer) if information is not None else ()
        purpose = ("final" if target_position == tuple(goal) else
                   "exploration" if information is not None
                   and target_position == explorer._current_position else "segment")
        extension = False
        record = dict(purpose=purpose,
                      update_kind="extension" if extension else "replacement",
                      exploration_target=(None if information is None else explorer._current_position),
                      information_satisfied=None if information is None else not remaining,
                      information_remaining_count=None if information is None else len(remaining),
                      tick=body.movement_tick_id if body.movement_tick_id is not None
                      else runtime.observation.sequence_id,
                      revision=revision, target=_node_key(explorer._current),
                      position=explorer._current_position, body_position=body.position,
                      unknowns=_unknowns(explorer), is_final_goal=explorer._current == "G",
                      scope_columns=kwargs.get("scope_columns"),
                      planning_in_progress=active_driver.session.planning_in_progress,
                      old_unreachable=old not in (None, "G") and view is not None
                      and not any(face.surface_id==old for face in view.prefix_faces),
                      old_reached=old_reached, goal_region=subgoal.region.as_tuple())
        accepted = original_replace(active_driver, goal_id, revision, subgoal, now_ns, **kwargs)
        record.update(accepted=accepted,
                      navigation_revision_after_replace=active_driver.session.diagnostics.goal_revision)
        submissions.append(record)
        if navigation_trace is not None and accepted and view is not None and view.sequence:
            navigation_trace.goal_search_sequence[(active_driver.session.session_id, revision)] = view.sequence
        return accepted

    def timed_observe(client, *args, **kwargs):
        before = time.perf_counter_ns()
        try:
            return original_observe(client, *args, **kwargs)
        finally:
            timing['search_client_ns'] += time.perf_counter_ns() - before

    def timed_air(active_explorer, *args, **kwargs):
        before = time.perf_counter_ns()
        try:
            return original_air(active_explorer, *args, **kwargs)
        finally:
            timing["air_ns"] += time.perf_counter_ns() - before

    def record_poll():
        candidates = original_poll()
        planner_results.extend(_planning_result(candidate) for candidate in candidates)
        return candidates

    def record_information(active_explorer, *args, **kwargs):
        nonlocal previous_information, previous_information_origin
        frame = runtime.navigation_observation_adapter.latest_frame
        information = active_explorer._information
        origin = (None if information is None else
            (information[0], active_explorer._current_position, information[1]))
        current_information = origin if _unknowns(active_explorer) else None
        if origin != previous_information_origin or current_information != previous_information:
            tick = frame.body.movement_tick_id
            if previous_information is not None:
                remaining = tuple(p for p in previous_information[2]
                                  if frame.world.cell(p).knowledge is CellKnowledge.UNKNOWN)
                information_targets.append(dict(tick=tick, status="cleared",
                    position=previous_information[1], missing=remaining,
                    reason="satisfied" if not remaining else "superseded"))
            if origin is not None and origin != previous_information_origin:
                remaining = tuple(p for p in origin[2]
                                  if frame.world.cell(p).knowledge is CellKnowledge.UNKNOWN)
                information_targets.append(dict(tick=tick, status="selected",
                    source=_node_key(origin[0]), position=origin[1], missing=remaining))
                if not remaining:
                    information_targets.append(dict(tick=tick, status="cleared",
                        position=origin[1], missing=(), reason="satisfied"))
            previous_information = current_information
            previous_information_origin = origin
        return original_control(active_explorer, *args, **kwargs)

    planner.poll_available = record_poll
    previous = tuple(start)
    timed_out = False
    terminal_states = {ExplorationState.ARRIVED, ExplorationState.NO_ROUTE,
                       ExplorationState.FAILED}
    try:
        with ExitStack() as navigation_stack, \
                patch.object(RuntimeNavigationDriver, "replace_goal", record_replace), \
                patch.object(ExplorationSearchClient, "observe", timed_observe), \
                patch.object(ExplorationDriver, "_request_air", timed_air), \
                patch.object(ExplorationDriver, "_control", record_information):
            if navigation_trace is not None:
                navigation_trace.install(navigation_stack)
                if original_advice is not None:
                    navigation_stack.enter_context(patch.object(
                        RuntimeNavigationDriver, "update_route_advice", record_advice))
                navigation_trace.task_started_ns = time.perf_counter_ns()
            explorer.start(clock[0])
            loop_tick = 0
            while True:
                loop_tick += 1
                if loop_tick > max_ticks and explorer.state not in terminal_states and not timed_out:
                    timed_out = True
                    explorer.stop("max_ticks_reached")
                movement_before = backend.movement_tick
                active_search = explorer._decisions._search.worker
                if hasattr(active_search, "begin_frame"):
                    active_search.begin_frame(movement_before)
                motion.observe_simulated_movement_tick(movement_before)
                if hasattr(planner, "begin_propose"):
                    planner.begin_propose()
                timing.update(air_ns=0, search_client_ns=0)
                planner_results.clear()
                pending_before = explorer.navigation.session.planning_in_progress
                pre_position = backend.state.position
                recomputes_before = len(getattr(explorer, "route_recompute_timings", ()))
                logic_before = len(getattr(explorer, "logic_timings", ()))
                if navigation_trace is not None:
                    input_frame = runtime.navigation_observation_adapter.latest_frame
                    input_sequence = runtime.observation.sequence_id
                    input_ns = navigation_trace.observed.setdefault(input_sequence, time.perf_counter_ns())
                    input_stamp = input_sequence, input_ns
                    if input_frame is not None:
                        navigation_trace.observe_legacy(explorer, input_frame, input_stamp,
                                                        opened_phase="before_tick")
                if frame_hook is not None:
                    frame_hook(loop_tick, explorer, runtime, session, backend)
                started = time.perf_counter_ns()
                explorer.tick(BehaviorProfileV0(), clock[0] + 500_000_000)
                tick_ns = time.perf_counter_ns() - started
                progress_session = explorer.navigation.session
                if progress_session.report.session_id != progress_session_id:
                    previous_prefix,previous_advance = None,0
                    progress_session_id = progress_session.report.session_id
                progress = progress_session.ground_progress
                if progress.accepted_prefix_id is not None and progress.accepted_prefix_id != previous_prefix:
                    prefix_events.append(dict(kind="accepted",prefix_id=progress.accepted_prefix_id,
                        position=progress.accepted_position,tick=progress.accepted_tick,
                        goal_revision=progress.goal_revision, destination_position=explorer._submitted_position,
                        body_position=pre_position))
                    previous_prefix = progress.accepted_prefix_id
                if progress.advance_count != previous_advance:
                    segment_events.append(dict(tick=progress.advance_tick,status="advanced",
                        position=progress.advanced_position,next_position=progress.boundary_position,
                        body_position=pre_position))
                    previous_advance = progress.advance_count
                if backend.movement_tick == movement_before:
                    backend.free_tick()
                if navigation_trace is not None:
                    navigation_trace.observe_applied(backend, progress_session._supervisor.incumbent_route)
                    post_frame = runtime.navigation_observation_adapter.latest_frame
                    if post_frame is not None:
                        post_sequence = post_frame.body.sequence_id
                        post_ns = navigation_trace.observed.setdefault(post_sequence, time.perf_counter_ns())
                        _, post_gate_revision, post_remaining = navigation_trace.legacy_gate(
                            explorer, post_frame.body.position)
                        _, _, input_remaining = navigation_trace.legacy_gate(explorer, pre_position)
                        selection = navigation_trace.selection(explorer.navigation.session)
                        need_reason = _legacy_need_reason(
                            None if selection is None else selection.goal_revision,
                            post_gate_revision, post_remaining)
                        basis = _legacy_after_tick_start(
                            need_reason, input_stamp, (post_sequence, post_ns), input_remaining)
                        navigation_trace.observe_legacy(explorer, post_frame, basis,
                                                        opened_phase="after_tick")
                session = explorer.navigation.session
                report, diagnostics = session.report, session.diagnostics
                position = backend.state.position
                speed = math.hypot(backend.state.velocity_blocks_per_tick[0],
                                   backend.state.velocity_blocks_per_tick[2]) * 20.
                if arrivals["physical"] is None and _inside(position, goal_state.region) and speed <= .6:
                    arrivals["physical"] = backend.movement_tick
                if arrivals["driver"] is None and explorer.state is ExplorationState.ARRIVED:
                    arrivals["driver"] = backend.movement_tick
                view = explorer._view
                observation = runtime.observation
                perception = observation.perception.value
                sources = tuple(sorted({source for block in perception.blocks
                                        for source in block.sources})) if perception is not None else ()
                recomputes = getattr(explorer, "route_recompute_timings", ())
                logic = getattr(explorer, "logic_timings", ())[logic_before:]
                suggested = getattr(explorer, "_suggested_route", None)
                gates = getattr(explorer, "_gates", None)
                checkpoints = getattr(session, "checkpoint_snapshot", None)
                advice_progress = getattr(session, "route_advice_progress", None)
                current_gates = (checkpoints.pending if checkpoints is not None else
                                 () if gates is None else (gates.current, gates.next_gate))
                search_diagnostics = explorer.search_diagnostics
                row = dict(loop_tick=loop_tick, movement_tick=backend.movement_tick,
                           position=position, velocity=backend.state.velocity_blocks_per_tick,
                           pre_position=pre_position,
                           horizontal_speed=speed, displacement=_horizontal(position, previous),
                           horizontal_collision=backend.state.horizontal_collision,
                           damage=backend.damage_taken,
                           applied_movement=(None if not backend.applied else
                                             asdict(backend.applied[-1])),
                           applied_impulses=tuple(dict(kind=kind, movement_tick=tick,
                                                       velocity=backend.perturbations.impulses.get(tick))
                                                  for kind, tick in backend.applied_perturbations
                                                  if tick == backend.movement_tick
                                                  and kind.startswith("external_push")),
                           yaw_radians=backend.state.yaw_radians,
                           pitch_radians=backend.state.pitch_radians,
                           on_ground=backend.state.on_ground,
                           exploration_state=explorer.state.value, exploration_reason=explorer.reason,
                           released=explorer.released,
                           session_state=report.state.value, session_reason=str(report.reason),
                           report_state=report.state.value, report_reason=str(report.reason),
                           session_id=report.session_id, session_terminal=report.terminal,
                           missing_cells=report.missing_cells,
                           driver_state=explorer.navigation.state.value,
                           driver_reason=explorer.navigation.reason,
                           runtime_failure=explorer.navigation.last_runtime_failure,
                           navigation_contract_violation=explorer.navigation.last_contract_violation,
                           goal_revision=diagnostics.goal_revision,
                           navigation_goal_revision=diagnostics.goal_revision,
                           exploration_goal_revision=explorer._revision,
                           source_bound=explorer.navigation.source is not None,
                           planning_in_progress_before=pending_before,
                           planning_in_progress=session.planning_in_progress,
                           planning_results=tuple(planner_results),
                           s=_node_key(explorer._current), s_position=explorer._current_position,
                           s_unknown=_unknowns(explorer),
                           submitted=_node_key(explorer._submitted),
                           submitted_position=explorer._submitted_position,
                           segment_boundary=progress.boundary_position,
                           ground_prefix_position=(progress.accepted_position
                               if session.active_route is not None and session.active_route.route_id == progress.accepted_prefix_id
                               else None),
                           excluded=tuple(dict(node=_node_key(node), questions=tuple(cells))
                                          for node, cells in explorer._excluded.items()),
                           watching=tuple(dict(node=_node_key(node), since=value[0], questions=value[1])
                                          for node, value in explorer._watch.items()),
                           same_task_continuations=explorer._generation,
                           search_status=None if view is None or not timing['search_client_ns'] else view.status,
                           search_all_known=False if view is None else view.all_known,
                           search_prefix_faces=0 if view is None else len(view.prefix_faces),
                           route_recompute_ns=sum(item["elapsed_ns"]
                               for item in recomputes[recomputes_before:]),
                           new_logic_ns=sum(item["elapsed_ns"] for item in logic),
                           new_logic_recomputed=any(item["recomputed"] for item in logic),
                           new_logic_parts={key: sum(item["parts"].get(key, 0)
                                                    for item in logic)
                                            for key in {key for item in logic
                                                        for key in item["parts"]}},
                           suggested_route_points=() if suggested is None else suggested.points,
                           search_pending=search_diagnostics['pending'],
                           search_submitted=search_diagnostics['submitted'],
                           suggested_route_search_failed=bool(suggested and suggested.search_failed),
                           suggested_route_source=(None if suggested is None
                                                   else _node_key(suggested.source)),
                           candidate_recomputations=getattr(explorer, "candidate_recomputations", 0),
                           body_route_snapshot=_body_route_snapshot(session),
                           body_route_control_tick=movement_before,
                            gate_ids=tuple(gate.gate_id for gate in current_gates if gate is not None),
                            route_advice_version=None if advice_progress is None else advice_progress.version,
                           route_id=diagnostics.route_id, action_kind=diagnostics.action_kind,
                           active_waits=diagnostics.active_waits,
                           world_sources=sources, observed_goal_status=(None if report.observed_goal_status is None
                                                                       else report.observed_goal_status.value),
                           observed_air_answers=() if perception is None else tuple(
                               dict(position=answer.position, status=answer.status)
                               for answer in perception.air_query_results),
                           tick_ns=tick_ns, **timing)
                if navigation_trace is not None:
                    row.update(navigation_trace.drain(backend))
                previous = position
                try:
                    if trace_sink is not None:
                        trace_sink(row)
                finally:
                    trace.append(row)
                if explorer.released:
                    break
        state, reason = explorer.state.value, explorer.reason
        if timed_out or explorer.state not in terminal_states:
            state, reason = "timeout", "max_ticks_reached"
        generation = explorer._generation
        final_position = backend.state.position
        padding = backend.fixture_truth_padding
    finally:
        try:
            explorer.close()
            if owned_search_worker is not None:
                owned_search_worker.close()
            explorer.navigation.session.close()
            runtime.close()
        finally:
            spool = trace
            try:
                trace = spool.read()
            finally:
                spool.close()
    measured = [row for row in trace if arrivals["physical"] is None
                or row["movement_tick"] <= arrivals["physical"]]
    distance = sum(row["displacement"] for row in measured)
    first = next((row["movement_tick"] for row in measured if row["displacement"] > 1e-6), None)
    stalls, active = [], []

    def finish_stall():
        if len(active) >= 2:
            stalls.append(dict(start_tick=active[0]["movement_tick"],
                               end_tick=active[-1]["movement_tick"], ticks=len(active),
                               start_position=active[0]["position"], end_position=active[-1]["position"]))
        active.clear()

    for row in measured:
        before_arrival = arrivals["physical"] is None or row["movement_tick"] < arrivals["physical"]
        if first is not None and row["movement_tick"] > first and before_arrival and row["displacement"] < .03:
            active.append(row)
        else:
            finish_stall()
    finish_stall()
    return ExploreResult(state, reason, arrivals["physical"], backend.movement_tick,
                         distance, first, stalls,
                         sum(bool(row["horizontal_collision"]) for row in measured),
                         submissions, trace, arrivals["driver"], generation,
                         final_position, padding, information_targets, segment_events, prefix_events,
                         list(getattr(explorer, "gate_events", ())),
                         list(getattr(explorer, "logic_timings", ())),
                         explorer.search_diagnostics)
