"""Deterministic Runtime handoff scenarios and local observation hooks.

No production state is changed by the recording hooks. Planner latency is measured
only against CalculatorBackend.movement_tick, never against polling frequency.
"""
from __future__ import annotations

from contextlib import ExitStack
from dataclasses import asdict, is_dataclass, replace
from enum import Enum
import math
import traceback
import uuid
from unittest.mock import patch

from mc2p.motion_nav import planner_worker, route_admission, route_docking
from mc2p.motion_nav.actions.registry import ACTION_REGISTRY
from mc2p.motion_nav.ground_modes import NavigationUrgency
from mc2p.motion_nav.motion_risk import TaskDamageBudget
from mc2p.motion_nav.navigation_owners import GoalRequestLedger
from scripts.risk_tiered_tracking import tracking_admitter
from tests.sim.async_monitor import ObservedAsyncActivity
from tests.sim.backend import CalculatorBackend, Scene
from tests.sim.planning_clock import deterministic_planning_clock
from tests.sim.runner import Event, InlinePlannerWorker, LatencyMotionWorker, Scenario, _goal, run
from tests.sim.transport import production_transport

STONE = "minecraft:stone"
TERMINAL = {"complete", "failed", "cancelled", "closed", "requires_interaction"}
EXPECTED_ACTION = {
    "corner-jumpup": "JumpUp", "corner-jumpup-near": "JumpUp",
    "corner-gap": "JumpGap", "corner-gap-near": "JumpGap",
    "corner-longgap": "LongJump", "corner-drop": "ControlledDrop",
    "corner-drop-near": "ControlledDrop", "landing-drop": "ControlledDrop",
    "landing-jumpup": "JumpUp", "landing-gap": "JumpGap",
}
SCENARIOS = (
    "flat", "t-walled", "t-walkway", "wall-backtrack", "wall-forward",
    "corner-jumpup", "corner-gap", "corner-longgap", "corner-drop",
    "corner-jumpup-near", "corner-gap-near", "corner-drop-near",
    "landing-drop", "landing-jumpup", "landing-gap", "pocket", "pocket-narrow",
)


def plain(value):
    """Return stable JSON-compatible evidence without timing measurements."""
    if isinstance(value, Enum):
        return value.value
    if is_dataclass(value):
        return plain(asdict(value))
    if isinstance(value, dict):
        return {str(k): plain(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [plain(v) for v in value]
    if isinstance(value, (set, frozenset)):
        return sorted(plain(v) for v in value)
    return value


def actual_mode(backend):
    state = backend.state
    if state.pose == "swimming":
        return "crawl"
    if state.sneaking:
        return "crouch"
    return "sprint" if state.sprinting else "walk"


def body_evidence(backend):
    return dict(position=list(backend.state.position),
                velocity=list(backend.state.velocity_blocks_per_tick),
                on_ground=backend.state.on_ground, pose=backend.state.pose,
                yaw_radians=backend.state.yaw_radians)


class DelayedPlannerWorker(InlinePlannerWorker):
    """Compute at submission and release against the backend movement clock."""

    def __init__(self, backend_provider, delay_ticks, events=None):
        super().__init__()
        if type(delay_ticks) is not int or delay_ticks < 0:
            raise ValueError("planner delay must be a nonnegative integer")
        self.backend_provider = backend_provider
        self.delay_ticks = delay_ticks
        self.events = [] if events is None else events
        self.pending_results = []
        self.submission_count = 0

    def submit_surface_snapshot(self, snapshot, ground_profile, action_profiles, request,
                                *, ground_mode_profile=None):
        if len(self.pending_results) >= 2:
            return planner_worker.PlanningSubmissionStatus.BUSY
        backend = self.backend_provider()
        submitted = backend.movement_tick
        delay = 0 if self.submission_count == 0 else self.delay_ticks
        job = planner_worker._PlanningJob(snapshot, ground_profile, ground_mode_profile,
                                          action_profiles, request)
        with deterministic_planning_clock():
            result = planner_worker._execute_job(job)
        self.pending_results.append((submitted + delay, result))
        self.submission_count += 1
        self.activity.append(ObservedAsyncActivity(request.work_identity, "submit"))
        self.events.append(dict(operation="submit", tick=submitted,
            due_tick=submitted + delay, revision=request.goal_revision,
            request_id=request.request_id, body=body_evidence(backend),
            actual_mode=actual_mode(backend), maximum_planning_seconds=request.maximum_planning_seconds,
            candidate_status=plain(result.status), candidate_reasons=plain(result.reasons),
            snapshot_bounds=plain(snapshot.bounds), expanded_nodes=result.expanded_nodes))
        return True

    def poll_latest(self):
        backend = self.backend_provider()
        if not self.pending_results or backend.movement_tick < self.pending_results[0][0]:
            return None
        due_tick, result = self.pending_results.pop(0)
        self.activity.append(ObservedAsyncActivity(result.work_identity, "poll"))
        self.events.append(dict(operation="delivery", tick=backend.movement_tick,
            due_tick=due_tick, revision=result.goal_revision, request_id=result.request_id,
            body=body_evidence(backend), actual_mode=actual_mode(backend),
            candidate_status=plain(result.status), candidate_reasons=plain(result.reasons)))
        return result

    def poll_available(self):
        result = self.poll_latest()
        return () if result is None else (result,)

    def close(self):
        self.pending_results.clear()


def _rectangle(solids, xs, zs, y=63):
    solids.update({(x, y, z): STONE for x in xs for z in zs})


def geometry(name):
    """Return the specified terrain, endpoints and body-state trigger."""
    solids = {}
    start, first, second, yaw = (.5, 64., .5), (.5, 64., 12.5), None, 0.
    if name == "flat":
        _rectangle(solids, range(-24, 25), range(-24, 46))
        first = (.5, 64., 30.5)
    elif name == "corridor-uturn":
        _rectangle(solids, [0], range(-24, 46))
        for y in (64, 65, 66):
            _rectangle(solids, (-1, 1), range(-25, 47), y)
            _rectangle(solids, [0], (-25, 46), y)
        first = (.5, 64., 30.5)
    elif name == "platform-end":
        _rectangle(solids, range(-4, 5), range(-4, 15))
        _rectangle(solids, range(-4, 5), range(17, 25))
        first = (.5, 64., 20.5)
    elif name.startswith("t-"):
        _rectangle(solids, [0], range(0, 23))
        _rectangle(solids, range(0, 15), [10])
        if name == "t-walled":
            walls = {(x, z) for x in (-1, 1) for z in range(-1, 24)}
            walls.remove((1, 10))
            walls.update((x, z) for x in range(1, 16) for z in (9, 11))
            walls.update((0, z) for z in (-1, 23))
            walls.add((15, 10))
            for x, z in walls:
                _rectangle(solids, [x], [z], 64)
                _rectangle(solids, [x], [z], 65)
                _rectangle(solids, [x], [z], 66)
        first, second = (.5, 64., 21.5), (13.5, 64., 10.5)
    elif name.startswith("wall-"):
        _rectangle(solids, range(-6, 11), range(-6, 25))
        wall_end = 9 if name == "wall-backtrack" else 12
        for y in (64, 65, 66):
            _rectangle(solids, [1], range(-6, wall_end + 1), y)
        if name == "wall-backtrack":
            start, yaw = (.5, 64., 8.5), 180.
            first, second = (.5, 64., -4.5), (3.5, 64., 3.5)
        else:
            first, second = (.5, 64., 18.5), (3.5, 64., 8.5)
    elif name.startswith("corner-"):
        near = name.endswith("-near")
        boundary = 1 if near else 4
        _rectangle(solids, range(-4, boundary + 1), range(-4, 15))
        if "jumpup" in name:
            _rectangle(solids, range(boundary + 1, boundary + 5), range(-4, 15), 64)
            second = (boundary + 3.5, 65., 5.5)
        elif "longgap" in name:
            _rectangle(solids, range(8, 14), range(-4, 15))
            second = (10.5, 64., 5.5)
        elif "gap" in name:
            _rectangle(solids, range(boundary + 2, boundary + 8), range(-4, 15))
            second = (boundary + 4.5, 64., 5.5)
        else:
            _rectangle(solids, range(boundary + 1, boundary + 9), range(-4, 15), 62)
            second = (boundary + 4.5, 63., 5.5)
    elif name.startswith("landing-"):
        _rectangle(solids, range(-2, 3), range(-3, 4))
        _rectangle(solids, range(-2, 3), range(5, 10))
        start, first = (.5, 64., -1.5), (.5, 64., 8.5)
        if name == "landing-drop":
            _rectangle(solids, range(3, 9), range(4, 13), 62)
            second = (5.5, 63., 7.5)
        elif name == "landing-jumpup":
            _rectangle(solids, range(3, 9), range(5, 10), 64)
            second = (5.5, 65., 7.5)
        else:
            _rectangle(solids, range(4, 9), range(5, 10))
            second = (6.5, 64., 7.5)
    elif name.startswith("pocket"):
        _rectangle(solids, range(-6, 9), range(-6, 25))
        sides = (-1, 1) if name.endswith("narrow") else (-2, 3)
        walls = {(x, z) for x in sides for z in range(8, 18)}
        walls.update((x, 17) for x in range(sides[0], sides[1] + 1))
        for x, z in walls:
            for y in (64, 65, 66):
                solids[(x, y, z)] = STONE
        start, first, second = (.5, 64., 2.5), (.5, 64., 15.5), (6.5, 64., 10.5)
    else:
        raise ValueError(name)
    xs, zs = [p[0] for p in solids], [p[2] for p in solids]
    scene = Scene(solids, ((min(xs)-2, max(xs)+2), (52, 70), (min(zs)-2, max(zs)+2)))
    return scene, start, first, second, yaw


def build_tasks(include_references=True):
    """Return stable paired tasks; references intentionally share no revisions."""
    tasks = []
    for name in SCENARIOS:
        variants = ("0", "90", "180") if name == "flat" else (
            ("early", "late") if name.startswith("t-") else ("normal",))
        family = ("A" if name == "flat" else "B" if name.startswith("t-") else
                  "C" if name.startswith("wall-") else "D" if name.startswith("corner-") else
                  "E" if name.startswith("landing-") else "F")
        for variant in variants:
            for urgency in ("unhurried", "default"):
                for delay in ((1, 8, 14) if name == "flat" else (1, 5, 8, 14)):
                    for setting in ("off", "full"):
                        task = dict(family=family, scenario=name, variant=variant, urgency=urgency,
                                    delay=delay, setting=setting, reference=False, group="normal")
                        task["sample_id"] = f"{name}__{variant}__{urgency}__n{delay}__{setting}"
                        tasks.append(task)
        if include_references and name != "flat":
            for urgency in ("unhurried", "default"):
                task = dict(family=family, scenario=name, variant="reference", urgency=urgency,
                            delay=0, setting="off", reference=True, group="reference")
                task["sample_id"] = f"{name}__reference__{urgency}"
                tasks.append(task)
    for group, delays in (("slow-default", (30, 60)), ("slow-pressure", (30, 60, 120))):
        for name, variant in (("flat", "90"), ("t-walled", "early"),
                              ("wall-backtrack", "normal"), ("corner-jumpup", "normal")):
            for urgency in ("unhurried", "default"):
                for delay in delays:
                    for setting in ("off", "full"):
                        task = dict(family="G", scenario=name, variant=variant, urgency=urgency,
                                    delay=delay, setting=setting, reference=False, group=group)
                        task["sample_id"] = f"{group}__{name}__{variant}__{urgency}__n{delay}__{setting}"
                        tasks.append(task)
    return tasks


def _distance_to_polyline(position, nodes):
    if not nodes:
        return None
    if len(nodes) == 1:
        return math.hypot(position[0]-nodes[0][0], position[2]-nodes[0][2])
    result = math.inf
    for a, b in zip(nodes, nodes[1:]):
        dx, dz = b[0]-a[0], b[2]-a[2]
        denom = dx*dx + dz*dz
        t = 0. if denom == 0 else max(0., min(1., ((position[0]-a[0])*dx+(position[2]-a[2])*dz)/denom))
        result = min(result, math.hypot(position[0]-a[0]-t*dx, position[2]-a[2]-t*dz))
    return result


def _candidate_evidence(candidate, position):
    from mc2p.motion_nav.action_route import canonical_surface_node_path
    nodes = [list(node.position) for node in candidate.path]
    prefix = nodes[:1]
    traversal_pairs = {(a, b) for plan in candidate.ground_traversal_plans
                       for a, b in zip(canonical_surface_node_path(plan.surface_node_path),
                                       canonical_surface_node_path(plan.surface_node_path)[1:])}
    for edge, first, following in zip(candidate.segments, candidate.path, candidate.path[1:]):
        spec = ACTION_REGISTRY.for_edge(type(edge))
        if (not spec.allows_forward_route_entry(edge)
                or abs(first.position[1]-following.position[1]) > 1.e-9
                or (first.node_id, following.node_id) in traversal_pairs):
            break
        prefix.append(list(following.position))
    return dict(original_nodes=nodes,
                original_edge_kinds=[ACTION_REGISTRY.for_edge(type(edge)).kind_name for edge in candidate.segments],
                original_prefix=prefix, gap_prefix=_distance_to_polyline(position, prefix),
                gap_route=_distance_to_polyline(position, nodes))


def _actions_evidence(route):
    return [dict(index=i, action_type=type(action).__name__.removesuffix("Segment"),
                 action_kind=ACTION_REGISTRY.require(action).kind_name,
                 segment_type=type(action).__name__,
                 entry_window=plain(getattr(action, "entry_window", None)))
            for i, action in enumerate(route.action_route.actions)]


def _entry_evidence(session):
    executor = session._executor
    if executor is None:
        return None, None
    route = getattr(executor, "route", None)
    if route is None:
        return None, None
    actions = getattr(route, "actions", ())
    start = session.diagnostics.action_index or 0
    for action in actions[start:]:
        window = getattr(action, "entry_window", None)
        if window is not None:
            return plain(window), type(action).__name__.removesuffix("Segment")
    return None, None


def run_one(task):
    """Run one task and retain all raw events and post-terminal frames."""
    task = dict(task)
    holder = {}
    admissions, dockings, connections, planner_events, route_map, trace = [], [], [], [], {}, []
    revision_event = {}
    active_admission = []
    scene, start, first, second, yaw = geometry(task["scenario"])

    def backend_factory(*args, **kwargs):
        backend = CalculatorBackend(*args, **kwargs)
        original_step = backend.step
        backend.handoff_submission_ticks = {}
        def step(action, deadline, **step_kwargs):
            backend.handoff_submission_ticks[action.request_sequence_id] = backend.movement_tick
            return original_step(action, deadline, **step_kwargs)
        backend.step = step
        holder["backend"] = backend
        return backend

    def backend():
        return holder["backend"]

    def when(context):
        x, y, z = context.backend.state.position
        name = task["scenario"]
        if name.startswith("landing-"):
            return not context.backend.state.on_ground and context.backend.state.velocity_blocks_per_tick[1] > 0
        if name == "corridor-uturn":
            return z >= 8.5
        if name == "platform-end":
            return z >= 15. - float(task["variant"]) - .28 * task["delay"]
        threshold = (8.5 if task["variant"] == "early" else 10.2) if name.startswith("t-") else {
            "flat": 8.5, "wall-backtrack": 5.5, "wall-forward": 6.5,
            "pocket": 11.5, "pocket-narrow": 11.5,
        }.get(name, 5.5)
        return z <= threshold if name == "wall-backtrack" else z >= threshold

    def revise(context):
        nonlocal second
        holder["context"] = context
        if task["scenario"] == "flat":
            angle = math.radians(int(task["variant"]))
            p = context.backend.state.position
            second = (p[0] + 20*math.sin(angle), p[1], p[2] + 20*math.cos(angle))
        elif task["scenario"] == "corridor-uturn":
            p = context.backend.state.position
            second = (p[0], p[1], p[2] - 20.)
        elif task["scenario"] == "platform-end":
            p = context.backend.state.position
            second = (p[0], p[1], p[2] - 12.)
        goal = _goal(second, context.risk_policy_id)
        revision_event.update(tick=backend().movement_tick, body=body_evidence(backend()),
                              actual_mode=actual_mode(backend()), goal=list(second))
        accepted = context.driver.replace_goal("goal", 2, goal, context.clock[0],
            damage_budget=TaskDamageBudget(context.risk_policy_id, context.damage_points))
        revision_event["accepted"] = accepted
        revision_event["session_reason"] = context.session.report.reason
        context.goal_state, context.goal_position = goal, second

    original_admit = route_admission.RouteAdmitter.admit_surface
    original_dock = route_docking.dock_route_entry
    original_connection = route_docking.query_standable_connection

    def admit(self, candidate, frame, **kwargs):
        record = dict(tick=backend().movement_tick, revision=candidate.goal_revision,
            request_id=candidate.request_id, body=body_evidence(backend()), actual_mode=actual_mode(backend()),
            **_candidate_evidence(candidate, frame.body.position))
        active_admission.append(record)
        try:
            result = original_admit(self, candidate, frame, **kwargs)
            record.update(status=plain(result.status), reason=plain(result.reason), route_id=None,
                          dock_kind=record.get("dock_kind"))
            if result.route is not None:
                route_id = result.route.route_id
                record["route_id"] = route_id
                route_map[route_id] = dict(revision=candidate.goal_revision,
                    request_id=candidate.request_id, actions=_actions_evidence(result.route),
                    nodes=record["original_nodes"])
            admissions.append(record)
            return result
        finally:
            active_admission.pop()

    def dock(candidate, frame, **kwargs):
        result = original_dock(candidate, frame, **kwargs)
        record = dict(tick=backend().movement_tick, revision=candidate.goal_revision,
            request_id=candidate.request_id, kind=plain(result.kind), entry_index=result.entry_index)
        dockings.append(record)
        if active_admission:
            active_admission[-1].update(dock_kind=plain(result.kind), entry_index=result.entry_index)
        return result

    def connection(world, surface, edge_end, body_start, *args, **kwargs):
        result = original_connection(world, surface, edge_end, body_start, *args, **kwargs)
        record = dict(tick=backend().movement_tick, edge_end=list(edge_end),
                      connection_start=list(body_start), status=plain(result.status),
                      query_result=plain(result))
        if active_admission:
            record.update(request_id=active_admission[-1]["request_id"], revision=active_admission[-1]["revision"])
            nodes = active_admission[-1]["original_nodes"]
            index = next((i for i, node in enumerate(nodes) if node == list(edge_end)), None)
            record["edge_start"] = nodes[index - 1] if index is not None and index > 0 else None
        connections.append(record)
        return result

    original_advance = GoalRequestLedger.advance

    def advance(self, session_id, **changes):
        if changes.get("goal_revision", getattr(self.request, "goal_revision", 1)) >= 2:
            changes["maximum_planning_seconds"] = 10.
        return original_advance(self, session_id, **changes)

    command_routes = {}
    uuid_counter = 0

    def fixture_uuid4():
        nonlocal uuid_counter
        uuid_counter += 1
        return uuid.UUID(int=uuid_counter, version=4)

    def control(context):
        from mc2p.contracts.behavior import BehaviorProfileV0
        holder["context"] = context
        context.driver.tick(BehaviorProfileV0(), context.clock[0] + production_transport.owner_timeout_ns)

    def record(frame):
        frame["actual_mode"] = actual_mode(backend())
        frame["horizontal_collision"] = backend().state.horizontal_collision
        submitted = frame.get("submitted_body_activity")
        applied = frame.get("applied_body_activity")
        frame["submitted_route_id"] = None if submitted is None else submitted.get("route_id")
        if frame.get("action_request_sequence") is not None:
            command_routes[frame["action_request_sequence"]] = frame["submitted_route_id"]
        frame["applied_route_id"] = (None if applied is None else applied.get("route_id"))
        frame["sampled_route_id"] = command_routes.get(frame.get("applied_request"))
        frame["submitted_input_tick"] = backend().handoff_submission_ticks.get(frame.get("action_request_sequence"))
        frame["sampled_input_request_sequence"] = backend()._sample_records[-1].get("request_sequence_id")
        context = holder.get("context")
        window, kind = (None, None) if context is None else _entry_evidence(context.session)
        frame["strict_entry_window"], frame["strict_entry_action_type"] = window, kind
        frame["session_report_state"] = (frame["session_state"] if context is None else context.session.report.state.value)
        if frame["session_report_state"] in TERMINAL:
            holder.setdefault("terminal_tick", frame["movement_tick"])
        trace.append(plain(frame))

    events = [] if task["reference"] else [Event("goal_revision_2", when, revise,
        kind="goal_revision", goal_revision=2)]
    scenario = Scenario(task["sample_id"], scene, start, second if task["reference"] else first,
                        yaw_degrees=yaw, events=events, max_ticks=1200)
    try:
        with ExitStack() as hooks:
            from mc2p.motion_nav import async_work, online_motion
            from mc2p.runtime import intent_sources
            hooks.enter_context(patch.object(uuid, "uuid4", fixture_uuid4))
            for module in (async_work, online_motion, intent_sources):
                hooks.enter_context(patch.object(module, "uuid4", fixture_uuid4))
            hooks.enter_context(patch.object(route_admission.RouteAdmitter, "admit_surface", admit))
            hooks.enter_context(patch.object(route_docking, "dock_route_entry", dock))
            hooks.enter_context(patch.object(route_admission, "dock_route_entry", dock))
            hooks.enter_context(patch.object(route_docking, "query_standable_connection", connection))
            if task["group"] == "slow-pressure":
                hooks.enter_context(patch.object(GoalRequestLedger, "advance", advance))
            result = run(scenario, motion_factory=LatencyMotionWorker,
                planner_factory=lambda: DelayedPlannerWorker(backend, task["delay"], planner_events),
                backend_factory=backend_factory, route_admitter=tracking_admitter(task["setting"]),
                transport=production_transport, trace_sink=record, control_step=control,
                urgency=NavigationUrgency.UNHURRIED if task["urgency"] == "unhurried" else NavigationUrgency.DEFAULT)
        row = dict(task, outcome=result.outcome, terminal_reason=result.reason, damage=result.damage,
                   violations=plain(result.violations), terminal_tick=holder.get("terminal_tick"),
                   result_ticks=result.ticks, expected_action=EXPECTED_ACTION.get(task["scenario"]),
                   end_tick=backend().movement_tick, final_position=list(backend().state.position),
                   goal=list(second) if second is not None else None)
    except Exception as error:
        row = dict(task, outcome="error", terminal_reason=f"{type(error).__name__}: {error}",
                   traceback=traceback.format_exc(), damage=0 if "backend" not in holder else backend().damage_taken,
                   terminal_tick=holder.get("terminal_tick"), expected_action=EXPECTED_ACTION.get(task["scenario"]),
                   goal=list(second) if second is not None else None)
    row.update(admissions=admissions, dockings=dockings, connections=connections,
               planner_events=planner_events, route_map=route_map, revision_event=revision_event)
    return plain(row), trace
