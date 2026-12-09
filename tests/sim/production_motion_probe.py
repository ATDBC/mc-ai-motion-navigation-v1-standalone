"""Run navigation with the spawned motion worker and a real 50 ms tick pace.

The pace follows the T109 reproducer: every harness tick notification observes
the same wall-clock spacing, including repeated notifications for one movement
tick. It never waits for solver completion or asks the inbox for a barrier.
"""
from __future__ import annotations

import argparse
from collections import Counter
from dataclasses import asdict
import json
import math
from pathlib import Path
import pickle
import time
import traceback

from mc2p.contracts.behavior import BehaviorProfileV0
from mc2p.motion_nav.motion_worker import MotionSolverWorker
from scripts.d138_continuity_baseline import result_metrics
from tests.sim.async_monitor import ObservedAsyncActivity
from tests.sim.backend import CalculatorBackend, Perturbations
from tests.sim.continuity_courses import all_courses, course_scene, long_jump_courses
from tests.sim.runner import LatencyMotionWorker, Scenario, run
from tests.sim.transport import production_transport


TERMINAL = {"success", "failed", "cancelled", "stopped", "interaction_required"}


def write_json(path: Path, value) -> None:
    path.write_text(json.dumps(value, ensure_ascii=False, indent=2, default=str) + "\n",
                    encoding="utf-8", newline="\n")


class CapturingProcessWorker(MotionSolverWorker):
    """Add harness observations to the unchanged production worker protocol."""

    def __init__(self, pace_seconds: float = .05):
        self.activity = []
        self.jobs = []
        self.typed_jobs = []
        self.tick_notifications = []
        self.pace_seconds = pace_seconds
        self._next_tick_at_ns = None
        self._movement_tick = 0
        super().__init__()

    def observe_simulated_movement_tick(self, movement_tick: int) -> None:
        if self.pace_seconds:
            if self._next_tick_at_ns is not None:
                remaining_ns = self._next_tick_at_ns-time.perf_counter_ns()
                while remaining_ns > 0:
                    time.sleep(remaining_ns/1e9)
                    remaining_ns = self._next_tick_at_ns-time.perf_counter_ns()
        checkpoint_ns = time.perf_counter_ns()
        self._next_tick_at_ns = checkpoint_ns + round(self.pace_seconds*1e9)
        self._movement_tick = movement_tick
        self.tick_notifications.append({"movement_tick": movement_tick,
                                        "monotonic_ns": checkpoint_ns})

    def submit(self, job):
        accepted = super().submit(job)
        self.typed_jobs.append(job)
        self.jobs.append({
            "tick": self._movement_tick, "ns": time.perf_counter_ns(),
            "accepted": accepted, "identity": asdict(job.work_identity),
            "operation": job.operation.value, "anchor": asdict(job.anchor),
            "request": asdict(job.request),
            "entry_prefix": [asdict(command) for command in job.entry_prefix],
        })
        if accepted:
            self.activity.append(ObservedAsyncActivity(job.work_identity, "submit"))
        return accepted

    def poll_available(self):
        results = super().poll_available()
        self.activity.extend(ObservedAsyncActivity(result.work_identity, "poll")
                             for result in results)
        return results


def measured_metrics(trace, jobs=(), tick_notifications=()) -> dict:
    """Measure displacement and public lifecycle facts, without changing control."""
    speeds = {}
    reverse_goal = 0.
    reverse_heading = 0.
    for previous, row in zip(trace, trace[1:]):
        elapsed = row["movement_tick"] - previous["movement_tick"]
        if elapsed <= 0:
            continue
        dx = row["position"][0] - previous["position"][0]
        dz = row["position"][2] - previous["position"][2]
        speeds[row["movement_tick"]] = 20 * math.hypot(dx, dz) / elapsed
        eligible = (previous.get("source_bound") and not previous.get("goal_satisfied")
                    and previous.get("driver_state") not in TERMINAL)
        if eligible:
            goal = previous.get("goal_position")
            if goal is not None:
                gx, gz = goal[0]-previous["position"][0], goal[2]-previous["position"][2]
                length = math.hypot(gx, gz)
                if length > 1e-9:
                    reverse_goal += max(0., -(dx*gx + dz*gz)/length)
            yaw = previous.get("yaw_radians", 0.)
            reverse_heading += max(0., -(-math.sin(yaw)*dx + math.cos(yaw)*dz))

    pauses = []
    active = None
    terminal_seen = False
    for row in trace:
        tick = row["movement_tick"]
        terminal_seen |= row.get("driver_state") in TERMINAL
        eligible = (row.get("on_ground") and row.get("source_bound")
                    and not row.get("goal_satisfied") and not terminal_seen
                    and tick in speeds and speeds[tick] < .5)
        if eligible:
            if active is None or tick != active["end_tick"] + 1:
                active = {"start_tick": tick, "end_tick": tick, "ticks": [],
                          "action_kinds": [], "session_reasons": []}
                pauses.append(active)
            active["end_tick"] = tick
            active["ticks"].append(tick)
            for key, target in (("action_kind", "action_kinds"),
                                ("session_reason", "session_reasons")):
                if row.get(key) not in active[target]:
                    active[target].append(row.get(key))
        else:
            active = None

    jumps = []
    previous_jump = False
    for index, row in enumerate(trace):
        jump = bool(row.get("sampled_input", {}).get("jump"))
        if jump and not previous_jump:
            landing = next((later for later in trace[index+1:] if later.get("on_ground")), None)
            nearby = trace[max(0, index-1):index+1]
            action = next((r for r in reversed(nearby)
                           if r.get("action_kind") not in (None, "WalkSegment")), row)
            jumps.append({"takeoff_tick": row["movement_tick"],
                          "landing_tick": None if landing is None else landing["movement_tick"],
                          "action_kind": action.get("action_kind"),
                          "route_id": action.get("route_id"),
                          "action_index": action.get("action_index")})
        previous_jump = jump
    for jump, successor in zip(jumps, jumps[1:]):
        landing = jump["landing_tick"]
        jump["next_takeoff_tick"] = successor["takeoff_tick"]
        jump["landing_to_next_takeoff_ticks"] = (None if landing is None else
                                                  successor["takeoff_tick"]-landing)
    if jumps:
        jumps[-1].update(next_takeoff_tick=None, landing_to_next_takeoff_ticks=None)

    lifecycle = {}
    events = []
    for row in trace:
        for event in row.get("async_events", ()):
            if event.get("identity", {}).get("work_kind") != "motion_solve":
                continue
            key = json.dumps(event, sort_keys=True)
            if key not in lifecycle:
                lifecycle[key] = True
                events.append(event)
    finishes = [event for event in events if event.get("operation") == "finish"]
    adopted = {json.dumps(event["identity"], sort_keys=True)
               for event in events if event.get("operation") == "apply"}
    # Receiver admission records also have an explicit applied disposition.
    for row in trace:
        for diagnostic in row.get("motion_solve_diagnostics", ()):
            for admission in diagnostic.get("admissions", ()):
                identity = admission.get("identity", {})
                if identity.get("work_kind") == "motion_solve" and admission.get("disposition") == "applied":
                    adopted.add(json.dumps(identity, sort_keys=True))
    tokens = {}
    for row in trace:
        tick = row["movement_tick"]
        for token in row.get("retry_wait_tokens", ()):
            wait_id = token.get("wait_id", "")
            if "inbox" not in wait_id:
                continue
            key = (wait_id, token.get("started_movement_tick"), token.get("started_monotonic_ns"))
            tokens.setdefault(key, {"wait_id": wait_id, "start_tick": tick,
                                   "end_tick": tick, "observed_ticks": []})
            tokens[key]["end_tick"] = tick
            tokens[key]["observed_ticks"].append(tick)
    wait_events = [event for event in finishes if event.get("cause") == "motion_inbox_wait"]
    waits = []
    latest_by_action = {}
    for event in wait_events:
        tick = event["window"]["started_movement_tick"]
        action = event["identity"]["subject_id"]
        previous = latest_by_action.get(action)
        if previous is None or tick > previous["end_tick"]+1:
            previous = {"action": action, "start_tick": tick, "end_tick": tick, "ticks": 1}
            latest_by_action[action] = previous
            waits.append(previous)
        else:
            previous["end_tick"] = max(tick, previous["end_tick"])
    for wait in waits:
        wait["ticks"] = wait["end_tick"]-wait["start_tick"]+1
    submitted = {json.dumps(job["identity"], sort_keys=True) for job in jobs
                 if job.get("accepted", True) and job.get("identity") is not None}
    spacing = [(b["monotonic_ns"]-a["monotonic_ns"])/1e9
               for a, b in zip(tick_notifications, tick_notifications[1:])]
    return {
        "jump_connections": jumps,
        "landing_to_next_takeoff_ticks": [jump["landing_to_next_takeoff_ticks"]
                                           for jump in jumps[:-1]],
        "ground_pause_events_below_0_5_bps": pauses,
        "ground_pause_count_below_0_5_bps": len(pauses),
        "ground_pause_ticks_below_0_5_bps": sum(len(pause["ticks"]) for pause in pauses),
        "reverse_distance_from_goal_blocks": reverse_goal,
        "reverse_distance_from_heading_blocks": reverse_heading,
        "motion_submissions": sum(bool(job.get("accepted", True)) for job in jobs),
        "motion_invalidations": sum(json.dumps(event["identity"], sort_keys=True) in submitted
                                     and json.dumps(event["identity"], sort_keys=True) not in adopted
                                     for event in finishes),
        "motion_finish_causes": {cause: sum(event.get("cause") == cause for event in finishes)
                                  for cause in sorted({event.get("cause", "") for event in finishes})},
        "motion_adoptions": len(adopted),
        "capacity_wait_count": len(waits),
        "capacity_wait_rejected_submissions": len(wait_events),
        "capacity_wait_longest_ticks": max((wait["ticks"] for wait in waits), default=0),
        "capacity_wait_exhausted_count": max(
            sum(event.get("cause") == "motion_inbox_wait_exhausted" for event in finishes),
            int(any("motion_inbox_wait_exhausted" in str(row.get(key, ""))
                    for row in trace for key in ("session_reason", "driver_reason")))),
        "capacity_waits": waits,
        "capacity_wait_budget_tokens": list(tokens.values()),
        "tick_notification_count": len(tick_notifications),
        "minimum_tick_notification_spacing_seconds": min(spacing, default=None),
    }


METRIC_DEFINITIONS = {
    "ground_pause": "T108: consecutive on-ground active-source actual displacement speed <0.5 b/s; excludes goal/terminal cleanup, includes startup waits",
    "landing_to_next_takeoff": "next sampled jump rising-edge movement_tick minus first on_ground movement_tick after preceding rising edge",
    "reverse_goal": "sum of negative actual displacement projected onto preceding position-to-global-goal direction; ordinary route detours can contribute",
    "reverse_heading": "sum of negative actual displacement projected onto preceding yaw's forward direction; includes deliberate backward braking",
    "capacity_wait": "maximal consecutive action-local motion_inbox_wait register-refusal events; excludes token lifetime after successful register; longest span=end-start+1",
    "motion_invalidations": "finish events for actually submitted identities that have no apply/admission; all causes also retained separately",
    "pace": "perf_counter_ns scheduler enforces >=50_000_000ns between harness tick notifications, including repeated tick ids; same T109 spacing semantics with Windows high-resolution clock; no worker completion wait/barrier",
}


def run_probe(course_name: str, output: Path, *, mode: str = "process-paced",
              late: int | None = None, repeat: int = 0, max_ticks: int = 600) -> dict:
    """Run one sample and retain its full trace, jobs, pacing, and verdict."""
    course = next(course for course in (*long_jump_courses(), *all_courses())
                  if course.name == course_name)
    output.mkdir(parents=True, exist_ok=False)
    worker = (LatencyMotionWorker() if mode == "latency" else
              CapturingProcessWorker(.05 if mode == "process-paced" else 0.))
    holder = {}
    trace = []
    issued = []
    started = time.monotonic()

    class CapturingBackend(CalculatorBackend):
        def step(self, action, deadline, *, observation_request=None):
            issued.append({"request_sequence_id": action.request_sequence_id,
                           "movement": asdict(action.movement)})
            return super().step(action, deadline, observation_request=observation_request)

    with (output / "trace.jsonl").open("w", encoding="utf-8", newline="\n") as stream:
        def control(ctx):
            holder["ctx"] = ctx
            ctx.session._motion_result_inbox.publish_diagnostic_movement_tick(ctx.backend.movement_tick)
            ctx.driver.tick(BehaviorProfileV0(), ctx.clock[0] + production_transport.owner_timeout_ns)
            holder["diagnostics"] = [asdict(item) for item in ctx.session.async_work_diagnostics]
            holder["wait_tokens"] = [asdict(token) for token in ctx.session._retry_ledger.active_waits()]

        def record(row):
            row["issued_movement_v1"] = list(issued)
            issued.clear()
            row["motion_solve_diagnostics"] = holder.get("diagnostics", [])
            row["retry_wait_tokens"] = holder.get("wait_tokens", [])
            ctx = holder.get("ctx")
            if ctx is not None:
                inbox = ctx.session._motion_result_inbox
                row["motion_solve_timing"] = list(inbox.drain_receiver_diagnostics())
                with inbox._lock:
                    row["inbox_records"] = [
                        {"identity": asdict(identity), "submitted": item.submitted,
                         "finished": item.finished, "retired": item.retired}
                        for identity, item in inbox._active.items()]
            trace.append(row)
            stream.write(json.dumps(row, ensure_ascii=False, default=str) + "\n")
            stream.flush()

        try:
            result = run(Scenario(course.name, course_scene(course), course.start, course.goal,
                                  yaw_degrees=course.yaw_degrees, max_ticks=max_ticks,
                                  damage_points=course.damage_budget,
                                  perturbations=Perturbations(late_ticks=frozenset({late})
                                                             if late is not None else frozenset())),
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
            # The runner injects this worker into the session, so the session
            # does not own its process. Close only after all simulated ticks.
            close_report = worker.close()
    jobs = getattr(worker, "jobs", getattr(worker, "solve_requests", []))
    notifications = getattr(worker, "tick_notifications", [])
    metrics.update(measured_metrics(trace, jobs, notifications))
    metrics.update(mode=mode, late=late, repeat=repeat, duration_seconds=time.monotonic()-started)
    # The harness precreates a borrowed worker to preserve its 50ms clock.
    # Session-owned worker creation is checked separately without this fixture.
    metrics['fixture_precreated_worker'] = True
    kinds_complete = all(job.get('request', {}).get('kind') is not None for job in jobs)
    metrics['motion_submission_kind_diagnostics_complete'] = kinds_complete
    counts = (dict(Counter(job['request']['kind'] for job in jobs if job.get('accepted', True)))
              if kinds_complete else None)
    metrics['submitted_motion_kinds'] = None if counts is None else sorted(counts)
    metrics['motion_submissions_by_kind'] = counts
    metrics["worker_close_report"] = None if close_report is None else asdict(close_report)
    write_json(output / "metrics.json", metrics)
    write_json(output / "jobs.json", jobs)
    if hasattr(worker, "typed_jobs"):
        # Trusted local diagnostic artifact only; no loading of external pickle.
        with (output / "jobs.pkl").open("wb") as stream:
            pickle.dump(worker.typed_jobs, stream, protocol=pickle.HIGHEST_PROTOCOL)
    write_json(output / "tick-notifications.json", notifications)
    return metrics


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mode", choices=("process-fast", "process-paced", "latency"), required=True)
    parser.add_argument("--repeats", type=int, default=5)
    parser.add_argument("--course", choices=[course.name for course in (*long_jump_courses(), *all_courses())],
                        default="lj-gap2-then-up")
    parser.add_argument("--late", type=int)
    parser.add_argument("--output", type=Path, default=Path(".tmp/production-motion-probe"))
    args = parser.parse_args(argv)
    if args.repeats < 1:
        parser.error("--repeats must be positive")
    label = args.mode if args.late is None else f"{args.mode}-{args.course}-late-{args.late}"
    root = args.output / label
    summary = []
    for repeat in range(args.repeats):
        metrics = run_probe(args.course, root / str(repeat), mode=args.mode,
                            late=args.late, repeat=repeat)
        summary.append(metrics)
        write_json(root / "summary.json", summary)
        write_json(root / "metric-definitions.json", METRIC_DEFINITIONS)
        print(json.dumps(metrics, ensure_ascii=False, default=str), flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
