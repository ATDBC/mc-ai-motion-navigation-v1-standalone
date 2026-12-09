"""Closed-loop probe for the single capability-declared takeoff behavior.

Use --source-root for another tree with capability-declared takeoff timing.
The process mode retains production_motion_probe's worker and 50 ms scheduler.
The enabled=True output label only supports historical T113 analysis.
"""
from __future__ import annotations

import argparse
import hashlib
from contextlib import ExitStack, contextmanager
from dataclasses import asdict
import json
import math
import os
from pathlib import Path
import sys
import threading
import time
import traceback
from unittest.mock import patch

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[2]))


def write_json(path, value):
    Path(path).write_text(json.dumps(value, ensure_ascii=False, indent=2, default=str) + "\n",
                          encoding="utf-8", newline="\n")


@contextmanager
def solver_measurements(sink, context=None):
    """Count complete solver calls and entry into the unchanged release proof."""
    from mc2p.motion_nav import motion_solver, motion_worker, motion_coordination
    local = threading.local()
    original_solve = motion_solver.solve_air_transition
    original_release = motion_solver._release_recovery_evidence
    original_revalidate = motion_solver.revalidate_air_transition
    original_job = motion_worker._execute_job

    def release(*args, **kwargs):
        row = getattr(local, "row", None)
        started = time.perf_counter_ns()
        if row is not None:
            row["release_proof_calls"] += 1
        try:
            return original_release(*args, **kwargs)
        finally:
            if row is not None:
                row["release_elapsed_ns"] += time.perf_counter_ns() - started

    def solve(anchor, world, request):
        row = {"anchor_tick": anchor.movement_tick_id, "kind": request.kind,
               "operation": "solve",
               "execution_window": asdict(request.execution_window),
               "release_proof_calls": 0, "release_elapsed_ns": 0,
               "identity": getattr(local, "identity", None),
               "job_anchor_tick": getattr(local, "job_anchor_tick", None)}
        if context is not None:
            row.update(context())
        local.row = row
        started = time.perf_counter_ns()
        try:
            result = original_solve(anchor, world, request)
            row.update(status=result.status.value, reasons=list(result.reasons),
                       candidates_evaluated=result.candidates_evaluated)
            if result.proof is not None:
                row["program"] = [asdict(command) for command in result.proof.commands]
            return result
        finally:
            row["completed_monotonic_ns"] = time.perf_counter_ns()
            row["elapsed_ns"] = row["completed_monotonic_ns"] - started
            local.row = None
            sink(row)

    def revalidate(proof, anchor, world, execution_window, **kwargs):
        row = {"anchor_tick": anchor.movement_tick_id, "kind": proof.kind,
               "operation": "revalidate", "execution_window": asdict(execution_window),
               "release_proof_calls": 0, "release_elapsed_ns": 0,
               "identity": getattr(local, "identity", None),
               "job_anchor_tick": getattr(local, "job_anchor_tick", None)}
        if context is not None:
            row.update(context())
        local.row = row
        started = time.perf_counter_ns()
        try:
            result = original_revalidate(proof, anchor, world, execution_window, **kwargs)
            row.update(status=result.status.value, reasons=list(result.reasons),
                       candidates_evaluated=result.candidates_evaluated)
            if result.proof is not None:
                row["program"] = [asdict(command) for command in result.proof.commands]
            return result
        finally:
            row["completed_monotonic_ns"] = time.perf_counter_ns()
            row["elapsed_ns"] = row["completed_monotonic_ns"] - started
            local.row = None
            sink(row)

    def execute(job):
        local.identity = None if job.work_identity is None else asdict(job.work_identity)
        local.job_anchor_tick = job.anchor.movement_tick_id
        try:
            return original_job(job)
        finally:
            local.identity = None
            local.job_anchor_tick = None

    with ExitStack() as stack:
        stack.enter_context(patch.object(motion_solver, "_release_recovery_evidence", release))
        stack.enter_context(patch.object(motion_worker, "_execute_job", execute))
        for module in (motion_solver, motion_worker, motion_coordination):
            for name, value in tuple(vars(module).items()):
                if value is original_solve:
                    stack.enter_context(patch.object(module, name, solve))
                elif value is original_revalidate:
                    stack.enter_context(patch.object(module, name, revalidate))
        yield


def measured_process_worker(requests, results):
    """Run the production worker loop with a diagnostic file as a side channel."""
    from mc2p.motion_nav.motion_worker import _worker
    path = Path(os.environ["MC2P_T113_WORKER_LOG"])
    with path.open("w", encoding="utf-8", newline="\n") as stream:
        def record(row):
            stream.write(json.dumps(row, ensure_ascii=False, default=str) + "\n")
            stream.flush()
        with solver_measurements(record):
            _worker(requests, results)


def percentiles(values):
    if not values:
        return {"n": 0, "p50_ms": None, "p95_ms": None, "max_ms": None}
    values = sorted(values)
    def quantile(q):
        i = (len(values) - 1) * q
        return (values[math.floor(i)] * (1 - i % 1) + values[math.ceil(i)] * (i % 1)) / 1e6
    return {"n": len(values), "p50_ms": quantile(.5), "p95_ms": quantile(.95),
            "max_ms": values[-1] / 1e6}


def read_jsonl(path):
    return [json.loads(line) for line in Path(path).read_text(encoding="utf-8").splitlines() if line]


def solve_identity_key(solve):
    from mc2p.motion_nav.async_work import AsyncComputationScope, AsyncWorkIdentity, AsyncWorkKind
    identity = solve.get("identity")
    if identity is None:
        return None
    return repr(AsyncWorkIdentity(AsyncComputationScope(**identity["scope"]),
                                 identity["owner_instance_id"], AsyncWorkKind(identity["work_kind"]),
                                 identity["subject_id"], identity["revision"]).key)


def approach_metrics(trace, checks, solves, routes):
    """Keep route revisions separate, and report physical flight transitions."""
    from tests.sim.production_motion_probe import TERMINAL
    speeds = {}
    for previous, row in zip(trace, trace[1:]):
        dt = row["movement_tick"] - previous["movement_tick"]
        if dt > 0:
            speeds[row["movement_tick"]] = 20 * math.hypot(
                row["position"][0] - previous["position"][0],
                row["position"][2] - previous["position"][2]) / dt
    stop_ticks = {r["movement_tick"] for r in trace if r.get("on_ground")
                  and r.get("source_bound") and not r.get("goal_satisfied")
                  and r.get("driver_state") not in TERMINAL
                  and speeds.get(r["movement_tick"], math.inf) < .5}
    flights = []
    for before, row in zip(trace, trace[1:]):
        if before["on_ground"] and not row["on_ground"]:
            landing = next((r["movement_tick"] for r in trace
                            if r["movement_tick"] > row["movement_tick"] and r["on_ground"]), None)
            flights.append({"takeoff_tick": row["movement_tick"], "landing_tick": landing,
                            "route_id": row.get("route_id") or before.get("route_id"),
                            "action_index": (row.get("applied_verified_decision") or {}).get("action_index", row.get("action_index")),
                            "kind": row.get("action_kind") or before.get("action_kind")})
    segments = {}
    received = {}
    for row in trace:
        for event in row.get("motion_solve_timing", ()):
            if event.get("event") == "receiver_observed_result":
                received[event["identity"]] = event
    for route in routes:
        for action in route["actions"]:
            if action["kind"] not in ("jump_up", "long_jump"):
                continue
            key = (route["route_id"], action["index"])
            segments[key] = {"route_id": key[0], "action_index": key[1], "kind": action["kind"],
                             "route_first_seen_tick": route["tick"], "start": action["start"]}
    result = []
    for key, segment in segments.items():
        relevant = [r for r in trace if r.get("route_id") == key[0] and
                    r.get("action_index") in (key[1] - 1, key[1])]
        own_checks = [c for c in checks if c.get("route_id") == key[0] and c["action_index"] == key[1]]
        own_flights = [f for f in flights if f["route_id"] == key[0] and f["action_index"] == key[1]]
        if not relevant and not own_checks and not own_flights:
            continue
        takeoff = own_flights[0]["takeoff_tick"] if own_flights else None
        near = [r for r in relevant if segment["start"] is None or math.hypot(
            r["position"][0] - segment["start"][0], r["position"][2] - segment["start"][2]) <= 3]
        start_tick = min([r["movement_tick"] for r in near] +
                         [c["movement_tick"] for c in own_checks] or [segment["route_first_seen_tick"]])
        end_tick = takeoff or max([r["movement_tick"] for r in relevant] +
                                 [c["movement_tick"] for c in own_checks] or [start_tick])
        # Prefix execution belongs to the air action; first sampled input under
        # that action is the program start, even when jump remains false.
        program_rows = [r for r in trace if r.get("route_id") == key[0]
                        and (r.get("applied_verified_decision") or {}).get("action_index") == key[1]
                        and (r.get("applied_verified_decision") or {}).get("verified_command_index") == 0
                        and start_tick <= r["movement_tick"] <= end_tick]
        first_pass = next((c["movement_tick"] for c in own_checks if c.get("solve_status") == "solved"), None)
        admitted = next((c for c in own_checks if c.get("admission_status") in ("ready", "prepared", "accepted")), None)
        program_start = program_rows[0]["movement_tick"] if program_rows else None
        own_solves = []
        for s in solves:
            identity = s.get("identity")
            subject = "" if identity is None else identity.get("subject_id", "")
            if (s.get("route_id") == key[0] and s.get("action_index") == key[1]) or (
                    subject == f"{key[0]}/action-{key[1]}"):
                event = received.get(solve_identity_key(s))
                completion_tick = (s["anchor_tick"] if identity is None else
                                   None if event is None else event["movement_tick"])
                if takeoff is None or (completion_tick is not None and completion_tick < takeoff):
                    own_solves.append(s)
        if first_pass is None:
            passed = [s for s in own_solves if s["status"] == "solved"]
            visible = [received.get(solve_identity_key(s)) for s in passed]
            first_pass = min((event["movement_tick"] for event in visible if event is not None), default=None)
        previous_landings = [f["landing_tick"] for f in flights if f["landing_tick"] is not None
                             and (takeoff is None or f["landing_tick"] < takeoff)
                             and f["takeoff_tick"] < end_tick]
        preceding_landing = max(previous_landings, default=None)
        admission_tick = next((c["movement_tick"] for c in own_checks
                               if c.get("admission_status") == "ready"), None)
        if admission_tick is None:
            identities = {solve_identity_key(s) for s in own_solves}
            admission_tick = min((event["movement_tick"] for row in trace
                                  for event in row.get("motion_solve_timing", ())
                                  if event.get("event") == "coordinator_processed_result"
                                  and event.get("identity") in identities
                                  and event.get("disposition") == "applied"), default=None)
        if preceding_landing is not None:
            start_tick = max(start_tick, preceding_landing)
        stops = sorted(t for t in stop_ticks if start_tick <= t < end_tick)
        rejection_reasons = {}
        for c in own_checks:
            reason = ",".join(c.get("reasons") or ()) or c.get("reason", "")
            rejection_reasons[reason] = rejection_reasons.get(reason, 0) + 1
        result.append({**segment, "approach_start_tick": start_tick, "approach_end_tick": end_tick,
                       "first_check_pass_tick": first_pass, "program_start_tick": program_start,
                       "first_admission_tick": admission_tick,
                       "first_check_pass_basis": "actual_anchor_sync" if own_checks else "receiver_observed_result (completion<=visible)",
                       "takeoff_tick": takeoff, "ground_stop_ticks": stops,
                       "found_before_stop": (admission_tick is not None and (not stops or admission_tick < stops[0])),
                       "previous_landing_tick": preceding_landing,
                       "landing_to_takeoff_ticks": None if takeoff is None or preceding_landing is None
                           else takeoff - preceding_landing,
                       "full_checks": len(own_solves),
                       "checks_entering_release_proof": sum(s["release_proof_calls"] > 0 for s in own_solves),
                       "release_proof_calls_before_takeoff": sum(s["release_proof_calls"] for s in own_solves),
                       "accepted_check_timing": percentiles([s["elapsed_ns"] for s in own_solves if s["status"] == "solved"]),
                       "rejected_check_timing": percentiles([s["elapsed_ns"] for s in own_solves if s["status"] != "solved"]),
                       "check_reasons": rejection_reasons,
                       "route_first_decision_anchor_tick": min([c["movement_tick"] for c in own_checks]
                           + [item["decision"].get("decision_anchor_tick", r["movement_tick"] - 1)
                              for r in trace for item in r.get("issued_movement_v1", ())
                              if item.get("decision", {}).get("route_id") == key[0]]
                           or [segment["route_first_seen_tick"] - 1]),
                       "stop_reasons": sorted({r.get("session_reason") for r in trace
                                               if r["movement_tick"] in stops}, key=str)})
    return result


def run_sample(course_name, output, *, process=False, late=None, repeat=0, instrument=True):
    from mc2p.contracts.behavior import BehaviorProfileV0
    from mc2p.motion_nav import motion_worker, motion_coordination
    from mc2p.motion_nav.actions.registry import action_spec
    from tests.sim.backend import CalculatorBackend, Perturbations
    from tests.sim.continuity_courses import all_courses, long_jump_courses, course_scene
    from tests.sim.runner import Scenario, run, InlineMotionWorker
    from tests.sim.production_motion_probe import CapturingProcessWorker, measured_metrics
    from tests.sim.transport import production_transport
    from scripts.d138_continuity_baseline import result_metrics
    course = next(c for c in (*all_courses(), *long_jump_courses()) if c.name == course_name)
    output = Path(output)
    output.mkdir(parents=True, exist_ok=False)
    solves, checks, routes, trace, issued = [], [], [], [], []
    holder = {"decisions_by_request": {}}
    original_init = motion_coordination.MotionRouteCoordinator.__init__
    original_decide = motion_coordination.MotionRouteCoordinator.decide
    coordinators = []

    def coordinator_init(self, *args, **kwargs):
        original_init(self, *args, **kwargs)
        coordinators.append(self)

    def coordinator_decide(self, *args, **kwargs):
        decision = original_decide(self, *args, **kwargs)
        holder["last_decision"] = {"route_id": self.route.route_id,
                                   "decision_anchor_tick": (args[1].movement_tick_id if len(args) > 1 else
                                                            kwargs["anchor"].movement_tick_id),
                                   "action_index": decision.action_index,
                                   "verified_command_index": decision.verified_command_index,
                                   "expected_movement_tick": decision.expected_movement_tick,
                                   "latest_movement_tick": decision.latest_movement_tick,
                                   "movement": asdict(decision.movement),
                                   "look": None if decision.look is None else asdict(decision.look),
                                   "submit_input": decision.submit_input,
                                   "reason": decision.reason_code,
                                   "preserve_sync_window": (getattr(self, "preserves_sync_program_window", lambda d: False)(decision))}
        return decision

    def context():
        ctx = holder.get("ctx")
        if ctx is None or ctx.session._coordinator is None:
            return {}
        co = ctx.session._coordinator
        return {"route_id": co.route.route_id,
                "action_index": getattr(co, "_sync_takeoff_action_index", None),
                "control_tick": ctx.backend.movement_tick}

    class CapturingBackend(CalculatorBackend):
        def step(self, action, deadline, *, observation_request=None):
            decision = holder.get("last_decision")
            item = {"request_sequence_id": action.request_sequence_id,
                    "movement": asdict(action.movement),
                    "look": None if action.look is None else asdict(action.look),
                    "first_effect_window": None if action.first_effect_window is None else asdict(action.first_effect_window),
                    "safe_default": None if action.safe_default is None else asdict(action.safe_default)}
            if decision is not None and decision["submit_input"] and decision["movement"] == item["movement"]:
                item["decision"] = decision
                holder["decisions_by_request"][action.request_sequence_id] = decision
                if decision["preserve_sync_window"]:
                    item["strict_wire_window_matches"] = item["first_effect_window"] == {
                        "earliest_tick": decision["expected_movement_tick"],
                        "latest_tick": decision["latest_movement_tick"]}
            issued.append(item)
            return super().step(action, deadline, observation_request=observation_request)

    def control(ctx):
        holder["ctx"] = ctx
        ctx.session._motion_result_inbox.publish_diagnostic_movement_tick(ctx.backend.movement_tick)
        ctx.driver.tick(BehaviorProfileV0(), ctx.clock[0] + production_transport.owner_timeout_ns)
        for co in coordinators:
            for check in getattr(co, "sync_takeoff_checks", ()):
                item = {**check, "route_id": co.route.route_id}
                identity = (id(co), item["movement_tick"], item["action_index"])
                if identity not in holder.setdefault("seen_checks", set()):
                    holder["seen_checks"].add(identity)
                    checks.append(item)
            if co.route.route_id not in holder.setdefault("seen_routes", set()):
                holder["seen_routes"].add(co.route.route_id)
                routes.append({"route_id": co.route.route_id, "tick": ctx.backend.movement_tick,
                               "actions": [{"index": index, "type": type(a).__name__,
                                            "kind": action_spec(a).solve_kind,
                                            "has_traversal_plan": getattr(a, "traversal_plan", None) is not None,
                                            "direction": (None if action_spec(a).solve_kind not in ("jump_up", "long_jump") else
                                                          action_spec(a).solve_geometry(a, None).direction),
                                            "start": (None if action_spec(a).solve_kind not in ("jump_up", "long_jump") else
                                                      action_spec(a).solve_geometry(a, None).start)}
                                           for index, a in enumerate(co.route.action_route.actions)]})
        holder["diagnostics"] = [asdict(item) for item in ctx.session.async_work_diagnostics]
        holder["wait_tokens"] = [asdict(token) for token in ctx.session._retry_ledger.active_waits()]

    worker_log = output / "worker-solves.jsonl"
    started = time.monotonic()
    with ExitStack() as stack:
        stack.enter_context(patch.object(motion_coordination.MotionRouteCoordinator, "__init__", coordinator_init))
        stack.enter_context(patch.object(motion_coordination.MotionRouteCoordinator, "decide", coordinator_decide))
        if instrument:
            stack.enter_context(solver_measurements(solves.append, context))
        if process and instrument:
            stack.enter_context(patch.dict(os.environ, {"MC2P_T113_WORKER_LOG": str(worker_log.resolve())}))
            stack.enter_context(patch.object(motion_worker, "_worker", measured_process_worker))
        worker = CapturingProcessWorker(.05) if process else InlineMotionWorker()
        stream = stack.enter_context((output / "trace.jsonl").open("w", encoding="utf-8", newline="\n"))

        def record(row):
            row["issued_movement_v1"] = list(issued)
            row["recorded_monotonic_ns"] = time.perf_counter_ns()
            row["applied_verified_decision"] = holder["decisions_by_request"].get(row.get("applied_request"))
            issued.clear()
            row["motion_solve_diagnostics"] = holder.get("diagnostics", [])
            row["retry_wait_tokens"] = holder.get("wait_tokens", [])
            ctx = holder.get("ctx")
            if ctx is not None:
                row["motion_solve_timing"] = list(ctx.session._motion_result_inbox.drain_receiver_diagnostics())
            trace.append(row)
            stream.write(json.dumps(row, ensure_ascii=False, default=str) + "\n")
            stream.flush()

        try:
            result = run(Scenario(course.name, course_scene(course), course.start, course.goal,
                                  yaw_degrees=course.yaw_degrees, max_ticks=600,
                                  damage_points=course.damage_budget,
                                  perturbations=Perturbations(late_ticks=frozenset({late}) if late is not None else frozenset())),
                         transport=production_transport, motion_factory=lambda: worker,
                         backend_factory=CapturingBackend, control_step=control, trace_sink=record)
            metrics = {**result_metrics(result), "violations": result.violations,
                       "verification_complete": result.verification_complete, "verdict": result.verdict}
        except Exception as error:
            metrics = {"name": course.name, "outcome": "exception", "reason": str(error),
                       "traceback": traceback.format_exc(), "ticks": len(trace),
                       "damage": trace[-1].get("damage") if trace else None,
                       "verification_complete": False, "verdict": "INCOMPLETE"}
        finally:
            close_report = worker.close()
    if worker_log.exists():
        solves.extend(read_jsonl(worker_log))
    # Exact coordinator metadata is authoritative for synchronous calls.
    for solve in solves:
        if solve.get("identity") is None:
            matching = [c for c in checks if c["movement_tick"] == solve["anchor_tick"]
                        and c["kind"] == solve["kind"]]
            if len(matching) == 1:
                solve.update(route_id=matching[0]["route_id"], action_index=matching[0]["action_index"])
    jobs = getattr(worker, "jobs", [])
    notifications = getattr(worker, "tick_notifications", [])
    metrics.update(measured_metrics(trace, jobs, notifications))
    wire_checks = [item for row in trace for item in row.get("issued_movement_v1", ())
                   if "strict_wire_window_matches" in item]
    # Retain this output label for historical T113 analysis, never as a switch.
    metrics.update(enabled=True, process=process, late=late, repeat=repeat,
                   duration_seconds=time.monotonic() - started,
                   strict_wire_requests=len(wire_checks),
                   strict_wire_window_failures=sum(not item["strict_wire_window_matches"] for item in wire_checks),
                   worker_close_report=None if close_report is None else asdict(close_report),
                   full_checks=len(solves), release_proof_calls=sum(s["release_proof_calls"] for s in solves),
                   accepted_check_timing=percentiles([s["elapsed_ns"] for s in solves if s["status"] == "solved"]),
                   rejected_check_timing=percentiles([s["elapsed_ns"] for s in solves if s["status"] != "solved"]))
    approaches = approach_metrics(trace, checks, solves, routes)
    for name, data in (("metrics.json", metrics), ("checks.json", checks), ("solves.json", solves),
                       ("routes.json", routes), ("approaches.json", approaches), ("jobs.json", jobs),
                       ("tick-notifications.json", notifications)):
        write_json(output / name, data)
    # Post-run diagnostic only: the worker is closed and duration_seconds was
    # recorded above. Retain intermediate client ticks that lack an observation.
    completed_context = holder.get("ctx")
    if completed_context is not None:
        completed_backend = completed_context.backend
        write_json(output / "client-samples.json", {
            "diagnostic_revision": "round2-postrun-client-samples-v1",
            "recorded_after_worker_close_and_duration": True,
            "command_events": list(completed_backend.command_events),
            "input_samples": list(completed_backend._sample_records),
            "submitted_commands": [{"request_sequence_id": sequence, "movement": asdict(movement),
                                    "arrival_tick": arrival, "deadline_ns": deadline}
                                   for sequence, movement, arrival, deadline in completed_backend.submitted_commands],
            "dispatched_perturbations": list(completed_backend.dispatched_perturbations),
            "applied_perturbations": list(completed_backend.applied_perturbations)})
    return metrics


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source-root", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--process", action="store_true")
    parser.add_argument("--repeats", type=int, default=1)
    parser.add_argument("--course", action="append")
    parser.add_argument("--exclude-course", action="append", default=[])
    parser.add_argument("--late", type=int)
    parser.add_argument("--reference", type=Path)
    parser.add_argument("--no-instrument", action="store_true")
    args = parser.parse_args(argv)
    if args.source_root:
        sys.path.insert(0, str(args.source_root.resolve()))
        os.chdir(args.source_root)
    from tests.sim.continuity_courses import all_courses, long_jump_courses
    names = [name for name in (args.course or [c.name for c in (*all_courses(), *long_jump_courses())])
             if name not in args.exclude_course]
    args.output.mkdir(parents=True, exist_ok=True)
    from mc2p.motion_nav import motion_coordination, motion_solver
    from tests.sim import runner
    write_json(args.output / "sources.json", {"cwd": str(Path.cwd()),
        "modules": {module.__name__: {"path": str(Path(module.__file__).resolve()),
                                      "sha256": hashlib.sha256(Path(module.__file__).read_bytes()).hexdigest()}
                    for module in (motion_coordination, motion_solver, runner)},
        "tool": str(Path(__file__).resolve()), "tool_sha256": hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
        "diagnostic_revision": "round2-postrun-client-samples-v1 (only post-run diagnostics added)",
        "instrumented": not args.no_instrument,
        "process": args.process, "sync_takeoff": "capability_declarations_only"})
    summary_path = args.output / "summary.json"
    summary = json.loads(summary_path.read_text(encoding="utf-8")) if summary_path.exists() else []
    for name in names:
        for repeat in range(args.repeats):
            label = name if args.late is None else f"{name}-late-{args.late}"
            sample = args.output / label / str(repeat)
            metrics = run_sample(name, sample, process=args.process,
                                 late=args.late, repeat=repeat, instrument=not args.no_instrument)
            summary.append(metrics)
            write_json(args.output / "summary.json", summary)
            print(json.dumps({k: metrics.get(k) for k in ("name", "outcome", "reason", "ticks", "damage", "violations", "repeat")},
                             ensure_ascii=False, default=str), flush=True)
            if (metrics.get("violations") or (metrics.get("damage") or 0) > 0
                                 or metrics.get("strict_wire_window_failures", 0)):
                trace = read_jsonl(sample / "trace.jsonl")
                first_damage = next((r for r in trace if r["damage"] > 0), None)
                difference = None
                if args.reference is not None:
                    previous_path = args.reference / label / str(repeat) / "trace.jsonl"
                    if previous_path.exists():
                        fields = ("sampled_input", "position", "velocity", "on_ground", "action_index",
                                  "action_kind", "session_state", "session_reason", "driver_state", "driver_reason", "input_window")
                        for a, b in zip(read_jsonl(previous_path), trace):
                            changed = [key for key in fields if a.get(key) != b.get(key)]
                            if changed:
                                difference = {"movement_tick": b["movement_tick"], "fields": changed,
                                              "off": {key: a.get(key) for key in changed},
                                              "on": {key: b.get(key) for key in changed}}
                                break
                write_json(args.output / "STOP.json", {"sample": str(sample), "metrics": metrics,
                           "first_damage_tick": None if first_damage is None else first_damage["movement_tick"],
                           "first_violation": (metrics.get("violations") or [None])[0],
                           "strict_wire_window_failures": [item for row in trace for item in row.get("issued_movement_v1", ())
                                                          if item.get("strict_wire_window_matches") is False],
                           "first_behavior_difference": difference})
                return 2
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
