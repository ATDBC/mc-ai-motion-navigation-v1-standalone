"""T119 event-aligned deterministic impulses for the single takeoff behavior.

The CLI first measures 24 baselines and writes a plan. A separate --matrix
invocation executes that plan. Each simulation has its own spawned process and
the same 120 second wall limit used by d142_disturbance_matrix.py.
"""
from __future__ import annotations

import argparse
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict, is_dataclass
import gzip
import json
import math
import multiprocessing as mp
from pathlib import Path
import subprocess
import time
import traceback
from unittest.mock import patch

from scripts.risk_tiered_tracking import add_risk_tiered_tracking_argument, tracking_admitter

from tests.sim.backend import CalculatorBackend


ROOT = Path(__file__).resolve().parents[2]
TIMEOUT_SECONDS = 120
TIMINGS = (("takeoff", 0), ("takeoff", 2), ("takeoff", 6), ("landing", 1))
DISTURBANCES = tuple(f"{level}-{direction}" for level in ("knock", "light")
                     for direction in ("fwd", "back", "left", "right"))
TERMINAL = {"success", "failed", "cancelled", "stopped", "interaction_required"}


def _json_default(value):
    if isinstance(value, (set, frozenset)):
        return sorted(value, key=repr)
    if is_dataclass(value):
        return asdict(value)
    raise TypeError(f"cannot serialize {type(value).__name__}")


def write_json(path, value):
    Path(path).write_text(json.dumps(value, ensure_ascii=False, indent=2, default=_json_default) + "\n",
                          encoding="utf-8", newline="\n")


def write_trace(path, trace):
    with gzip.open(path, "wt", encoding="utf-8", newline="\n") as stream:
        for row in trace:
            stream.write(json.dumps(row, ensure_ascii=False, separators=(",", ":"), default=_json_default) + "\n")


def pair_status(off, on):
    """Classify a pair from historical off/on evidence without running control."""
    if "event_missing" in (off["status"], on["status"]):
        return "event_missing"
    return "paired" if off["status"] == on["status"] == "applied" else "not_both_applied"


def _normal_navigation(row):
    phases = {activity["phase"] for activity in row.get("body_control_activities", ())}
    return (row.get("session_state") == "executing" and row.get("source_bound")
            and row.get("driver_state") not in TERMINAL and row.get("action_kind") is not None
            and bool(phases & {"tracking", "strict_execution"})
            and not phases.intersection({"entry_recovery", "stopping", "acquisition", "strict_preparation"})
            and not row.get("active_waits") and row.get("recovery_wait_status") is None)


def recovery_measurement(trace, injection_tick, end_tick):
    """First three consecutive normal-control frames with >= .01 block progress.

    Preparation, waiting and stopping are excluded. Only physical frames at or
    after the injection count; the returned duration uses the window's first
    frame, so an uninterrupted continuation can measure zero.
    """
    if injection_tick is None:
        return dict(recovery_ticks=None, recovery_tick=None, recovery_censored_ticks=None)
    window = []
    for row in trace:
        tick = row["movement_tick"]
        if tick < injection_tick:
            continue
        if (not _normal_navigation(row)
                or (window and tick != window[-1]["movement_tick"] + 1)):
            window = []
        if not _normal_navigation(row):
            continue
        window.append(row)
        window = window[-3:]
        if len(window) == 3 and math.dist(window[0]["position"], window[-1]["position"]) >= .01:
            recovered = window[0]["movement_tick"]
            return dict(recovery_ticks=recovered - injection_tick, recovery_tick=recovered,
                        recovery_censored_ticks=None)
    return dict(recovery_ticks=None, recovery_tick=None,
                recovery_censored_ticks=max(0, end_tick - injection_tick))


def sample_id(task):
    if task["target_jump"] is None:
        return f"{task['course']}--baseline--sync"
    return (f"{task['course']}--j{task['target_jump']}--{task['timing']}{task['offset']}"
            f"--{task['disturbance']}--sync")


def _mapping(value):
    return asdict(value) if is_dataclass(value) else value


class EventRecordingBackend(CalculatorBackend):
    """Keep measuring physical events after the runner has disabled disturbances."""

    def advance(self, *args, **kwargs):
        provider = getattr(self, "matrix_action_context_provider", lambda: {})
        self.matrix_action_context = provider()
        previous = self.state
        actual = getattr(self, "matrix_trigger", self.perturbations.event_impulses)
        super().advance(*args, **kwargs)
        if actual is not None and actual is not self.perturbations.event_impulses:
            actual.observe(self.movement_tick, previous, self.state, enabled=False)


def _simulate(task, connection):
    backend = None
    holder = {}
    last_tick = 0
    try:
        from mc2p.contracts.behavior import BehaviorProfileV0
        from mc2p.motion_nav.actions.registry import action_spec
        from mc2p.motion_nav.motion_coordination import MotionRouteCoordinator
        from scripts.d142_disturbance_matrix import disturbance_impulse
        from tests.sim.backend import CalculatorBackend, Perturbations
        from tests.sim.continuity_courses import all_courses, course_scene, long_jump_courses
        from tests.sim.event_impulses import EventImpulse
        from tests.sim.runner import LatencyMotionWorker, Scenario, run
        from tests.sim.transport import production_transport

        course = next(c for c in (*all_courses(), *long_jump_courses()) if c.name == task["course"])
        original_decide = MotionRouteCoordinator.decide

        def decide(coordinator, *args, **kwargs):
            decision = original_decide(coordinator, *args, **kwargs)
            holder["decision"] = decision
            holder["decision_route"] = coordinator.route.route_id
            return decision

        def action_context():
            context = holder.get("context")
            if context is None or context.session._coordinator is None:
                return {}
            coordinator = context.session._coordinator
            decision = holder.get("decision")
            valid_decision = (decision is not None
                              and holder.get("decision_route") == coordinator.route.route_id)
            index = decision.action_index if valid_decision else coordinator.executor.action_index
            actions = coordinator.route.action_route.actions
            if not 0 <= index < len(actions):
                return dict(route_id=coordinator.route.route_id, action_index=index)
            action = actions[index]
            edge = getattr(action, "edge", None)
            geometry = None if edge is None else dict(
                start=(action.start_surface.position if hasattr(action, "start_surface") else _mapping(edge.start)),
                end=(action.end_surface.position if hasattr(action, "end_surface") else _mapping(edge.end)),
                action_kind=type(action).__name__)
            return dict(action_kind=type(action).__name__, motion_kind=action_spec(action).kind_name,
                        route_id=coordinator.route.route_id, action_index=index, geometry=geometry,
                        edge=None if edge is None else _mapping(edge),
                        program_tick=decision.verified_command_index if valid_decision else None,
                        expected_movement_tick=decision.expected_movement_tick if valid_decision else None,
                        latest_movement_tick=decision.latest_movement_tick if valid_decision else None,
                        decision_reason=decision.reason_code if valid_decision else None,
                        decision_body_phase=(None if not valid_decision or decision.body_phase is None
                                             else decision.body_phase.value),
                        controller_phase=context.session.diagnostics.controller_phase,
                        loop_tick=context.tick)

        impulse = ((0., 0., 0.) if task["disturbance"] == "none" else
                   disturbance_impulse(course.start, course.goal, task["disturbance"]))
        trigger = EventImpulse(target_jump=task["target_jump"], timing=task["timing"],
                               offset=task["offset"], impulse=impulse,
                               action_context_provider=action_context)

        def backend_factory(*args, **kwargs):
            nonlocal backend
            backend = EventRecordingBackend(*args, **kwargs)
            backend.matrix_action_context_provider = action_context
            backend.matrix_trigger = backend.perturbations.event_impulses
            holder["actual_trigger"] = backend.perturbations.event_impulses
            return backend

        def control_step(context):
            holder["context"] = context
            context.driver.tick(BehaviorProfileV0(), context.clock[0] + production_transport.owner_timeout_ns)

        def record(frame):
            nonlocal last_tick
            last_tick = frame["movement_tick"]
            frame["event_action_context"] = backend.matrix_action_context
            if frame["driver_state"] in TERMINAL or frame["session_state"] in {
                    "complete", "failed", "cancelled", "closed", "requires_interaction"}:
                holder.setdefault("terminal_movement_tick", frame["movement_tick"])
            connection.send(("trace", frame))
            actual = holder["actual_trigger"]
            signature = (len(actual.events), tuple(e["landing_tick"] for e in actual.events),
                         len(actual.injections), actual.status)
            if signature != holder.get("tracker_signature"):
                connection.send(("tracker", dict(status=actual.status, events=actual.events,
                                                  injections=actual.injections)))
                holder["tracker_signature"] = signature

        scenario = Scenario(course.name, course_scene(course), course.start, course.goal,
                            yaw_degrees=course.yaw_degrees, max_ticks=600,
                            damage_points=course.damage_budget,
                            perturbations=Perturbations(event_impulses=trigger))
        with patch.object(MotionRouteCoordinator, "decide", decide):
            result = run(scenario, trace_sink=record, control_step=control_step,
                         motion_factory=LatencyMotionWorker, backend_factory=backend_factory,
                         transport=production_transport,
                         route_admitter=tracking_admitter(task.get("risk_tiered_tracking", "off")))
        actual = holder["actual_trigger"]
        row = dict(task, sample_id=sample_id(task), outcome=result.outcome, reason=result.reason,
                   ticks=result.ticks, end_movement_tick=backend.movement_tick,
                   observed_end_tick=backend.movement_tick,
                   terminal_movement_tick=holder.get("terminal_movement_tick"),
                   damage=result.damage, damage_budget=course.damage_budget,
                   over_budget=result.damage > course.damage_budget,
                   violations=result.violations,
                   violation_kinds=dict(Counter(v[1] for v in result.violations)),
                   compliant_success=(result.outcome == "success" and result.damage <= course.damage_budget
                                      and not result.violations),
                   status=actual.status, events=actual.events, injections=actual.injections,
                   applied_perturbations=result.applied_perturbations,
                   transport="production_transport", solve_latency="LatencyMotionWorker",
                   max_ticks=600)
    except Exception as error:
        actual = holder.get("actual_trigger")
        row = dict(task, sample_id=sample_id(task), outcome="exception",
                   reason=f"{type(error).__name__}: {error}", traceback=traceback.format_exc(),
                   ticks=last_tick, end_movement_tick=last_tick,
                   observed_end_tick=last_tick,
                   terminal_movement_tick=holder.get("terminal_movement_tick"),
                   damage=0. if backend is None else backend.damage_taken,
                   damage_budget=None, over_budget=None, violations=[], violation_kinds={},
                   compliant_success=False, status="exception" if actual is None else actual.status,
                   events=[] if actual is None else actual.events,
                   injections=[] if actual is None else actual.injections)
    connection.send(("result", row))
    connection.close()


def run_one(task):
    """Keep per-run state isolated and retain all frames on a hard wall timeout."""
    context = mp.get_context("spawn")
    receiver, sender = context.Pipe(duplex=False)
    process = context.Process(target=_simulate, args=(task, sender))
    started, trace, row = time.monotonic(), [], None
    tracker = dict(status="event_missing", events=[], injections=[])
    process.start()
    sender.close()
    deadline = started + TIMEOUT_SECONDS
    try:
        while time.monotonic() < deadline:
            if not receiver.poll(min(.1, max(0., deadline - time.monotonic()))):
                if not process.is_alive():
                    break
                continue
            try:
                kind, value = receiver.recv()
            except EOFError:
                break
            if kind == "result":
                row = value
                break
            if kind == "tracker":
                tracker = value
                continue
            trace.append(value)
        if row is None:
            timeout = time.monotonic() >= deadline
            last = trace[-1] if trace else {}
            row = dict(task, sample_id=sample_id(task),
                       outcome="timeout" if timeout else "exception",
                       reason="run exceeded 120 seconds" if timeout else
                       f"simulation exited without result (exitcode={process.exitcode})",
                       ticks=last.get("movement_tick", 0), end_movement_tick=last.get("movement_tick", 0),
                       observed_end_tick=last.get("movement_tick", 0),
                       terminal_movement_tick=next((r["movement_tick"] for r in trace
                           if r.get("driver_state") in TERMINAL), None),
                       damage=last.get("damage", 0.), damage_budget=None, over_budget=None,
                       violations=[], violation_kinds={}, compliant_success=False,
                       status=tracker["status"], events=tracker["events"], injections=tracker["injections"])
    finally:
        if process.is_alive() and row is not None and row["outcome"] in {"timeout", "exception"}:
            process.terminate()
        process.join(timeout=2)
        if process.is_alive():
            process.kill()
            process.join()
        receiver.close()
    injection = next((r for r in row["injections"] if r["applied"]), None)
    row.update(recovery_measurement(trace, None if injection is None else injection["tick"],
                                    row["end_movement_tick"]))
    row["seconds"] = time.monotonic() - started
    return row, trace, row["seconds"]


def baseline_tasks():
    from tests.sim.continuity_courses import all_courses, long_jump_courses
    return [dict(course=course.name, target_jump=None,
                 timing="takeoff", offset=0, disturbance="none")
            for course in (*all_courses(), *long_jump_courses())]


def make_plan(rows, workers):
    groups = {}
    for row in rows:
        groups.setdefault(row["course"], []).append(row)
    counts = {name: max(len(r["events"]) for r in sides) for name, sides in groups.items()}
    full_runs = sum(counts.values()) * 4 * 8
    # Preserve the T119 sample selection after removing its second behavior.
    clipped = full_runs * 2 > 4000
    selected = {name: min(3, n) if clipped else n for name, n in counts.items()}
    tasks = [dict(course=name, target_jump=ordinal,
                  timing=timing, offset=offset, disturbance=disturbance)
             for name, count in selected.items() for ordinal in range(1, count + 1)
             for timing, offset in TIMINGS for disturbance in DISTURBANCES]
    estimates = {r["course"]: r["seconds"] for r in rows}
    estimated_seconds = sum(estimates[t["course"]] for t in tasks) / workers
    return dict(full_jump_count=sum(counts.values()),
                full_runs=full_runs, clipped=clipped,
                clipping_rule="每条地形最多取前3个JumpUp/LongJump实际离地事件" if clipped else None,
                baseline_jump_counts=counts, selected_jump_counts=selected,
                selected_runs=len(tasks), workers=workers,
                estimated_seconds=estimated_seconds,
                estimated_full_seconds=(sum(estimates[name] * count * 32
                                            for name, count in counts.items())
                                        / workers), tasks=tasks)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--baseline-only", action="store_true")
    mode.add_argument("--matrix", action="store_true")
    parser.add_argument("--baseline", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--workers", type=int, default=8)
    parser.add_argument("--course", action="append", help="select a small baseline or matrix batch")
    parser.add_argument("--keep-all-traces", action="store_true",
                        help="also keep traces of successful runs (about 3 GiB for the full matrix)")
    add_risk_tiered_tracking_argument(parser)
    args = parser.parse_args(argv)
    if args.workers < 1:
        parser.error("--workers must be positive")
    if args.matrix and args.baseline is None:
        parser.error("--matrix requires --baseline")
    output = args.output.resolve()
    if output.exists() and any(output.iterdir()):
        parser.error(f"output must be empty: {output}")
    (output / "traces").mkdir(parents=True, exist_ok=True)
    tasks = (baseline_tasks() if args.baseline_only else
             json.loads((args.baseline / "plan.json").read_text(encoding="utf-8"))["tasks"])
    if args.course:
        available = {task["course"] for task in tasks}
        if set(args.course) - available:
            parser.error("selected --course absent from tasks")
        tasks = [task for task in tasks if task["course"] in args.course]
    # Old plans can still select samples, but cannot select the removed path.
    tasks = [{key: value for key, value in task.items() if key != 'enabled'} for task in tasks]
    tasks = [dict(task, risk_tiered_tracking=args.risk_tiered_tracking) for task in tasks]
    write_json(output / "execution.json", dict(risk_tiered_tracking=args.risk_tiered_tracking, git_commit=subprocess.check_output(
        ["git", "rev-parse", "HEAD"], cwd=ROOT, text=True).strip(),
        workers=args.workers, tasks=tasks, timeout_seconds=TIMEOUT_SECONDS,
        transport="production_transport", motion_worker="LatencyMotionWorker"))
    started, rows = time.monotonic(), []
    filename = "rows.jsonl" if args.baseline_only else "runs.jsonl"
    with (output / filename).open("w", encoding="utf-8", newline="\n") as stream, \
            ProcessPoolExecutor(max_workers=args.workers, mp_context=mp.get_context("spawn")) as pool:
        for offset in range(0, len(tasks), args.workers):
            for row, trace, elapsed in pool.map(run_one, tasks[offset:offset + args.workers]):
                path = output / "traces" / (row["sample_id"] + ".jsonl.gz")
                if args.keep_all_traces or row["outcome"] != "success":
                    write_trace(path, trace)
                    row["trace_path"] = str(path)
                else:
                    row["trace_path"] = None
                rows.append(row)
                stream.write(json.dumps(row, ensure_ascii=False, separators=(",", ":"), default=_json_default) + "\n")
                stream.flush()
                if args.baseline_only or row["outcome"] in {"exception", "timeout"}:
                    print(f"{row['sample_id']}: {row['outcome']} status={row['status']} "
                          f"jumps={len(row['events'])} ticks={row['ticks']} {elapsed:.2f}s", flush=True)
            print(f"completed {len(rows)}/{len(tasks)}, elapsed={time.monotonic()-started:.1f}s", flush=True)
            write_json(output / "progress.json", dict(risk_tiered_tracking=args.risk_tiered_tracking, completed=len(rows), total=len(tasks),
                       elapsed_seconds=time.monotonic()-started,
                       outcomes=dict(Counter(r["outcome"] for r in rows)),
                       statuses=dict(Counter(r["status"] for r in rows))))
            if args.baseline_only and any(r["outcome"] in {"exception", "timeout"} for r in rows):
                print("baseline failed; matrix plan not generated", flush=True)
                return 1
    if args.baseline_only:
        plan = make_plan(rows, args.workers)
        plan["risk_tiered_tracking"] = args.risk_tiered_tracking
        write_json(output / "plan.json", plan)
        print(json.dumps({k: v for k, v in plan.items() if k != "tasks"}, ensure_ascii=False), flush=True)
    return int(any(r["outcome"] in {"exception", "timeout"} for r in rows))


if __name__ == "__main__":
    mp.freeze_support()
    raise SystemExit(main())
