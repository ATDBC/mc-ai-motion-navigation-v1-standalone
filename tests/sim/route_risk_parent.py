"""Test-only parent: read generic signals, revise a goal, then prepare once."""
from __future__ import annotations

from dataclasses import asdict, dataclass, field
import math
from pathlib import Path
from time import perf_counter_ns

from mc2p.contracts.behavior import BehaviorProfileV0
from mc2p.contracts.reset import ResetRequestV0
from mc2p.motion_nav.goal_planning_policy import GoalPlanningPolicy
from mc2p.motion_nav.known_map_planner import SurfacePlanningRequest
from mc2p.motion_nav.navigation_session import NavigationSession, NavigationSessionProfiles
from mc2p.motion_nav.route_costs import RouteCostBasis, RouteCostSnapshot
from mc2p.motion_nav.support_surfaces import SurfaceNodeId
from mc2p.runtime.player_runtime_v1 import PlayerRuntimeV1
from mc2p.skills.navigation_session_driver import RuntimeNavigationDriver
from tests.sim.backend import CalculatorBackend, Scene
from tests.sim.runner import InlineMotionWorker, _goal, seed_memory
from tests.test_player_runtime import _RecordingTrace


@dataclass(frozen=True, slots=True)
class FlatCostRecipe:
    """A simple immutable cost input; its worker receipt is delayed by the test."""

    sampled_at_ns: int = 100_000_000
    geometry_coverage: tuple[int, ...] = (-5, 5, 64, 64, -5, 13)

    @property
    def identity(self):
        return "flat-parent-recipe", 1

    def build(self, world_view):
        count = math.prod(self.geometry_coverage[i + 1] - self.geometry_coverage[i] + 1
                          for i in (0, 2, 4))
        basis = RouteCostBasis(self.identity, world_view.session.value,
            world_view.geometry_revision, 1, self.sampled_at_ns, self.geometry_coverage)
        return RouteCostSnapshot(self.identity[0], self.identity[1], 0, 1,
            world_view.geometry_revision, self.geometry_coverage, (1.0,) * count,
            bytes(count), basis)


class HoldingPlanner:
    """Accept jobs but withhold every receipt until the experiment has ended."""

    def __init__(self):
        self.requests = []
        self.polls = 0
        self.closed = False

    def is_alive(self):
        return not self.closed

    def submit_surface_snapshot(self, snapshot, ground, profiles, request,
                                *, ground_mode_profile=None):
        self.requests.append(request)
        return True

    def poll_available(self):
        self.polls += 1
        return ()

    def poll_latest(self):
        self.polls += 1
        return None

    def close(self):
        self.closed = True


@dataclass(slots=True)
class ParentRun:
    case: str
    warning_tick: int | None = None
    goal_submit_tick: int | None = None
    successor_selected_tick: int | None = None
    first_effective_tick: int | None = None
    first_route_id: str | None = None
    first_body_owner_id: str | None = None
    successor_route_id: str | None = None
    reached: bool = False
    terminal: bool = False
    retained_source: bool = False
    trace: list[dict] = field(default_factory=list)
    assessments: list[dict] = field(default_factory=list)
    prepare_timings: list[dict] = field(default_factory=list)
    stall_ticks: list[int] = field(default_factory=list)
    delayed_requests: int = 0
    returned_tables: int = 0
    planning_owned_at_submission: bool = False
    planning_owned_after_selection: bool = False
    body_owner_at_warning: str | None = None
    final_position: tuple[float, ...] = ()


class FakeRiskPolicy:
    """Generic spatial policy. It reads the supplied immutable data only."""

    def __init__(self, case, records):
        self.case = case
        self.records = records
        self.armed = False
        self.original_route_id = None

    def __call__(self, value):
        from mc2p.motion_nav.route_risk import RouteRiskDisposition, RouteRiskHook, RouteRiskVerdict
        disposition = RouteRiskDisposition.ALLOW
        if self.case == "reject" and value.hook is RouteRiskHook.ADMISSION:
            disposition = RouteRiskDisposition.RETREAT_REQUIRED
        elif self.case == "unsupported-initial" and value.hook is RouteRiskHook.EXECUTION:
            disposition = RouteRiskDisposition.UNSUPPORTED
        elif (self.case in {"unsupported-running", "unsupported-pending"}
              and self.armed and value.hook is RouteRiskHook.EXECUTION
              and (self.case == "unsupported-running"
                   or value.route_id != self.original_route_id)):
            disposition = RouteRiskDisposition.UNSUPPORTED
        elif self.case == "prefer":
            disposition = RouteRiskDisposition.PREFER_REPLAN
        elif self.case in {"report", "parent", "parent-no-table"} and self.armed:
            if value.hook is RouteRiskHook.EXECUTION and value.position[0] < 1.5:
                disposition = RouteRiskDisposition.RETREAT_REQUIRED
            elif value.hook is RouteRiskHook.ADMISSION:
                # The current point is included. A sideward route improves the
                # state even while that first point still lies in the region.
                endpoint = value.route_geometry[-1][-1]
                if endpoint[0] < 3.0:
                    disposition = RouteRiskDisposition.RETREAT_REQUIRED
        self.records.append({
            "hook": value.hook.value,
            "movement_tick": value.movement_tick,
            "observation_sequence": value.observation_sequence,
            "fact_basis": value.fact_basis,
            "route_id": value.route_id,
            "route_revision": value.route_revision,
            "position": value.position,
            "route_geometry": value.route_geometry,
            "preview": value.preview,
            "timing_quality": value.timing_quality,
            "unknown_after_tick": value.unknown_after_tick,
            "proposed_movement": value.proposed_movement,
            "disposition": disposition.value,
        })
        return RouteRiskVerdict(disposition, "test spatial assessment")


def flat_scene():
    return Scene({(x, 63, z): "minecraft:stone" for x in range(-5, 6)
                  for z in range(-5, 14)}, ((-5, 5), (60, 68), (-5, 13)))


def run_parent(case="parent", *, max_frames=120):
    """Run a complete parent loop; tick values are backend movement ticks.

    The report from a prepare at observation tick t can change the next target
    at t+1. The same observation is never prepared twice. Selection is read
    from the Runtime result and actual input effects from CalculatorBackend.
    """
    if case not in {"none", "allow", "reject", "report", "prefer", "parent", "parent-no-table",
                    "unsupported-initial", "unsupported-running", "unsupported-pending"}:
        raise ValueError(case)
    clock = [100_000_000]
    backend = CalculatorBackend(clock, flat_scene().with_floor(), (.5, 64., .5))
    runtime = PlayerRuntimeV1(backend, _RecordingTrace(), lambda: clock[0])
    reset = runtime.reset(ResetRequestV0("risk-reset", backend.episode, "test", 1, 10_000_000_000))
    if not reset.succeeded:
        raise AssertionError("simulation reset failed")
    seed_memory(runtime, backend.scene)
    planner = HoldingPlanner()
    session = NavigationSession("risk-parent", NavigationSessionProfiles.load(
        Path(__file__).resolve().parents[2] / "config/motion-navigation"),
        planner_worker=planner, motion_worker=InlineMotionWorker(), clock_ns=lambda: clock[0])
    driver = RuntimeNavigationDriver(runtime, session, clock_ns=lambda: clock[0])
    result = ParentRun(case)
    policy = FakeRiskPolicy(case, result.assessments)
    if case != "none":
        from mc2p.motion_nav.route_risk import RouteRiskDisposition, RouteRiskHook
        session.select_route_risk(policy, fact_basis="flat-facts-0")
    driver.start("goal", 1, _goal((.5, 64., 6.5)), clock[0],
        planning_policy=GoalPlanningPolicy.PROVED_LOCAL_DIRECT_THEN_BACKGROUND)
    pending_replacement = False
    bootstrapped_costs = False
    alternate_goal = None
    try:
        for _ in range(max_frames):
            if session.report.terminal:
                break
            tick = backend.movement_tick
            if case == "parent-no-table" and tick >= 3 and not bootstrapped_costs:
                current = session.ingest(runtime.observation)
                x, y, z = current.body.position
                request = SurfacePlanningRequest(session.report.planning_generation + 1,
                    "risk-parent-cost-build", "goal", 1, current.session.value,
                    SurfaceNodeId(math.floor(x), math.floor(z), math.floor(y), 0),
                    SurfaceNodeId(0, 6, 64, 0),
                    goal_state=_goal((.5, 64., 6.5)), cost_recipe=FlatCostRecipe(),
                    build_costs_only=True)
                session.start(request, current)
                bootstrapped_costs = True
            policy.armed = tick >= 8
            policy.original_route_id = result.first_route_id
            if case != "none":
                session.select_route_risk(policy, fact_basis=f"flat-facts-{tick}")
            # This decision is deliberately before the one prepare call.
            if ((pending_replacement or (case == "unsupported-pending" and tick >= 8))
                    and result.goal_submit_tick is None):
                alternate_goal = (3.5, 64., backend.state.position[2])
                result.planning_owned_at_submission = session.diagnostics.planning_work_owned
                if not driver.replace_goal("goal", 2, _goal(alternate_goal), clock[0]):
                    raise AssertionError("short replacement goal was rejected")
                result.goal_submit_tick = tick
            deadline = clock[0] + 500_000_000
            started = perf_counter_ns()
            proposals = driver.prepare_proposals(deadline)
            elapsed = perf_counter_ns() - started
            prepared = driver.prepared_proposal
            if prepared is None:
                raise AssertionError("driver did not expose its prepared proposal")
            decision = prepared.route_decision
            phase = None if decision is None else decision.body_phase
            result.prepare_timings.append({"movement_tick": tick,
                "frame_type": phase.value if phase is not None else prepared.report.state.value,
                "prepare_ns": elapsed})
            signals = getattr(prepared, "route_risk_signals", ())
            urgent = any(signal.disposition is RouteRiskDisposition.RETREAT_REQUIRED
                         for signal in signals if signal.hook is RouteRiskHook.EXECUTION)
            if urgent and result.warning_tick is None:
                result.warning_tick = tick
                result.body_owner_at_warning = prepared.route_owner_id
                pending_replacement = case in {"parent", "parent-no-table"}
            if (case.startswith("unsupported-") and result.warning_tick is None
                    and any(signal.disposition is RouteRiskDisposition.UNSUPPORTED
                            for signal in signals)):
                result.warning_tick = tick
                result.body_owner_at_warning = (None if prepared.body_activity is None
                                                else prepared.body_activity.owner_id)
            if result.first_route_id is None and prepared.route_owner_id is not None:
                result.first_route_id = prepared.route_owner_id
                result.first_body_owner_id = (None if prepared.body_activity is None
                                             else prepared.body_activity.owner_id)
            previous_position = backend.state.position
            step_result = driver.advance_prepared(BehaviorProfileV0(), proposals=proposals)
            diagnostics = session.diagnostics
            handoff = diagnostics.handoff
            if (result.goal_submit_tick is not None and result.successor_selected_tick is None
                    and handoff is not None and handoff.successor_id is not None
                    and handoff.successor_id == prepared.route_owner_id
                    and handoff.owner_id == result.first_body_owner_id
                    and any(kind == "movement" for kind, _ in step_result.decision.selected_intents)):
                result.successor_selected_tick = backend.movement_tick
                result.successor_route_id = handoff.successor_id
                result.planning_owned_after_selection = diagnostics.planning_work_owned
            sampled = backend.sampled_inputs[-1]
            if (result.goal_submit_tick is not None and result.first_effective_tick is None
                    and backend.state.position[0] > previous_position[0] + 1e-6
                    and (sampled.forward or sampled.strafe)):
                result.first_effective_tick = backend.movement_tick
            speed = math.hypot(backend.state.velocity_blocks_per_tick[0],
                               backend.state.velocity_blocks_per_tick[2])
            if tick >= 2 and not session.report.terminal and speed < .03:
                result.stall_ticks.append(backend.movement_tick)
            result.trace.append({
                "movement_tick": backend.movement_tick,
                "position": backend.state.position,
                "velocity": backend.state.velocity_blocks_per_tick,
                "sampled_input": asdict(sampled),
                "session_state": session.report.state.value,
                "driver_state": driver.state.value,
                "goal_revision": driver.goal_revision,
                "route_owner_id": prepared.route_owner_id,
                "body_activity_owner_id": (None if prepared.body_activity is None
                                           else prepared.body_activity.owner_id),
                "proposed_movements": [asdict(item.intent.movement)
                                       for item in proposals[0].intents
                                       if item.intent.movement is not None],
                "selected_intents": step_result.decision.selected_intents,
                "incumbent_route_id": diagnostics.incumbent_route_id,
                "pending_route_id": diagnostics.pending_route_id,
                "source_bound": driver.source is not None,
                "signals": [{"hook": signal.hook.value, "disposition": signal.disposition.value,
                             "fact_basis": signal.fact_basis} for signal in signals],
                "generation": session.current_computation_scope.generation,
                "retry_total_failures": diagnostics.retry_total_failures,
                "retry_round_failures": diagnostics.retry_round_failures,
                "recovery_total_starts": diagnostics.recovery_total_starts,
                "planning_work_owned": diagnostics.planning_work_owned,
                "handoff": None if handoff is None else {
                    "owner_id": handoff.owner_id,
                    "successor_id": handoff.successor_id,
                    "movement_tick_id": handoff.movement_tick_id,
                    "control_sequence": handoff.control_sequence,
                    "disposition": handoff.disposition.value,
                },
            })
            if case == "reject" and tick >= 4:
                break
            if case == "report" and tick >= 12:
                break
            if (case == "unsupported-initial" and tick >= 6
                    or case == "unsupported-pending" and tick >= 14):
                break
        result.terminal = session.report.terminal
        result.reached = session.report.state.value == "complete"
        result.retained_source = driver.source is not None
        result.delayed_requests = len(planner.requests)
        result.final_position = backend.state.position
        if case == "parent-no-table" and not any(request.cost_recipe is not None
                and request.route_costs is None for request in planner.requests):
            raise AssertionError("no cost-only work reached the delayed worker")
        return result
    finally:
        session.close_resources_only()
        runtime.close()
