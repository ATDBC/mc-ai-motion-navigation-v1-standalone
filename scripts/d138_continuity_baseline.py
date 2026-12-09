"""测量正式模拟链在 D138 地形上的停顿；不调整导航行为。"""
from __future__ import annotations

import argparse
from collections.abc import Mapping, Sequence
import json
import math
from pathlib import Path
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tests.sim.continuity_courses import all_courses, course_scene
from tests.sim.product_metrics import TERMINAL, window_stalls
from tests.sim.runner import InlineMotionWorker, LatencyMotionWorker, Result, Scenario, run

DEFAULT_OUTPUT = ROOT / "evidence/motion_navigation/d138-continuity-baseline-v1/sim"
STALL_CATEGORIES = ("walking", "strict_preparation", "strict_execution", "planning_wait",
                    "entry_recovery", "stopping", "unclassified")


def continuity_metrics(trace: Sequence[Mapping]) -> dict:
    """按 movement_tick 计算短停顿和跳跃；落地后的输入从下一 tick 开始查。"""
    stalls = {category: 0 for category in STALL_CATEGORIES}
    for interval in window_stalls(trace):
        stalls[interval["category"]] += interval["end_tick"] - interval["start_tick"] + 1

    stops = []
    active = None
    count = 0
    terminal_seen = False

    def finish_stop():
        nonlocal active, count
        if active is not None and count >= 2:
            active["grounded"] = len(active["grounded_ticks"]) >= 2
            stops.append(active)
        active, count = None, 0

    for row in trace:
        terminal_seen |= row.get("driver_state") in TERMINAL
        velocity = row["velocity"]
        eligible = (row.get("source_bound") and not row.get("goal_satisfied")
                    and not terminal_seen and math.hypot(velocity[0], velocity[2]) < .03)
        tick = row["movement_tick"]
        if not eligible:
            finish_stop()
        else:
            if active is not None and tick != active["end_tick"] + 1:
                finish_stop()
            if active is None:
                active = {"start_tick": tick, "end_tick": tick,
                          "action_kind": row.get("action_kind"),
                          "controller_phase": row.get("controller_phase"),
                          "grounded_ticks": []}
            active["end_tick"] = tick
            # Airborne low horizontal speed is a takeoff blocked by a step face,
            # not a visible stop. Only >=2 grounded ticks count as stopping.
            if row.get("on_ground"):
                active["grounded_ticks"].append(tick)
            count += 1
    finish_stop()

    movement_start_tick = next((row["movement_tick"] for row in trace
                                if row.get("sampled_input", {}).get("forward", 0)
                                or row.get("sampled_input", {}).get("strafe", 0)), None)
    startup_wait_ticks = sum(
        movement_start_tick is None or tick < movement_start_tick
        for event in stops if event["grounded"] for tick in event["grounded_ticks"])
    jumps = []
    previous_jump = False
    # Initial planning waits stay visible as stops, but do not stop the first step.
    previous_landing = None if movement_start_tick is None else movement_start_tick - 1
    for index, row in enumerate(trace):
        jump = bool(row.get("sampled_input", {}).get("jump"))
        if jump and not previous_jump:
            takeoff = row["movement_tick"]
            landing_index = next((i for i in range(index + 1, len(trace))
                                  if trace[i].get("on_ground")), None)
            landing = None if landing_index is None else trace[landing_index]["movement_tick"]
            next_move = None if landing_index is None else next((
                later["movement_tick"] for later in trace[landing_index + 1:]
                if later.get("sampled_input", {}).get("forward", 0)
                or later.get("sampled_input", {}).get("strafe", 0)), None)
            # A step counts as stopped when >=2 grounded slow ticks fall between
            # the previous landing (exclusive) and this takeoff.
            stopped = previous_landing is not None and any(
                sum(previous_landing < tick <= takeoff for tick in event["grounded_ticks"]) >= 2
                for event in stops)
            jumps.append({"takeoff_tick": takeoff, "landing_tick": landing,
                          "action_kind": row.get("action_kind"), "stopped_before": stopped,
                          "landing_to_next_move_ticks": (
                              None if next_move is None else next_move - landing)})
            previous_landing = landing
        previous_jump = jump
    return {"goal_reached": any(row.get("goal_satisfied") for row in trace),
            "movement_start_tick": movement_start_tick, "startup_wait_ticks": startup_wait_ticks,
            "stall_ticks_by_category": stalls, "stop_events": stops, "jumps": jumps,
            "steps_stopped": sum(jump["stopped_before"] for jump in jumps),
            "grounded_stop_events": sum(event["grounded"] for event in stops),
            "airborne_blocked_events": sum(not event["grounded"] for event in stops),
            "total_jumps": len(jumps),
            "terminal_tick": next((row["movement_tick"] for row in trace
                                   if row.get("driver_state") in TERMINAL), None),
            "driver_state": trace[-1].get("driver_state") if trace else None,
            "source_released": not trace[-1]["source_bound"] if trace else None}


def result_metrics(result: Result) -> dict:
    """Result 的结果字段原样保留，包括默认收尾 tick。"""
    return {"name": result.scenario, "outcome": result.outcome, "reason": result.reason,
            "ticks": result.ticks, "damage": result.damage,
            "final_position": result.final_position, **continuity_metrics(result.trace)}


def main(argv=None) -> int:
    courses = all_courses()
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--course", nargs="+", choices=[course.name for course in courses])
    parser.add_argument("--output", type=Path, default=DEFAULT_OUTPUT)
    parser.add_argument("--solve-latency", choices=("none", "modeled"), default="none")
    args = parser.parse_args(argv)
    selected = [course for course in courses if args.course is None or course.name in args.course]
    args.output.mkdir(parents=True, exist_ok=True)
    commit = subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=ROOT, text=True).strip()
    summary = {"git_commit": commit, "courses": [], "stopped": False, "stop_reason": None}
    summary["solve_latency"] = args.solve_latency
    if args.solve_latency == "modeled":
        summary["physics_step_ms"] = LatencyMotionWorker.PHYSICS_STEP_US / 1000

    def write_summary():
        (args.output / "summary.json").write_text(
            json.dumps(summary, ensure_ascii=False, indent=2) + "\n", encoding="utf-8", newline="\n")

    for course in selected:
        trace = []
        motion = LatencyMotionWorker() if args.solve_latency == "modeled" else InlineMotionWorker()
        started = time.monotonic()
        print(f"Running {course.name}", flush=True)
        with (args.output / f"trace-{course.name}.jsonl").open("w", encoding="utf-8", newline="\n") as stream:
            def record(row):
                trace.append(row)
                stream.write(json.dumps(row, ensure_ascii=False) + "\n")
                stream.flush()
                if time.monotonic() - started > 600:
                    raise TimeoutError("course simulation exceeded 600 seconds")

            try:
                scenario = Scenario(course.name, course_scene(course), course.start, course.goal,
                                    yaw_degrees=course.yaw_degrees, max_ticks=600,
                                    damage_points=course.damage_budget)
                # run() builds the standard _goal() region and seeds known map memory.
                result = run(scenario, trace_sink=record, motion_factory=lambda: motion)
                metrics = result_metrics(result)
                if time.monotonic() - started > 600:
                    raise TimeoutError("course simulation exceeded 600 seconds")
            except Exception as error:
                # No Result exists on exceptions; partial physical evidence stays in trace.
                metrics = {"name": course.name, "outcome": "timeout" if isinstance(error, TimeoutError)
                           else "exception", "reason": str(error), "ticks": None,
                           "damage": None, "final_position": None,
                           **continuity_metrics(trace),
                           "exception": {"type": type(error).__name__, "message": str(error)}}
        if args.solve_latency == "modeled":
            metrics["solve_requests"] = motion.solve_requests
        summary["courses"].append(metrics)
        if metrics["outcome"] == "timeout":
            summary["stopped"], summary["stop_reason"] = True, f"{course.name}: timeout"
        elif course.name in {"flat", "gap-walk-gap"} and not metrics["goal_reached"]:
            summary["stopped"], summary["stop_reason"] = True, f"{course.name}: goal not reached"
        write_summary()
        print(f"{course.name}: {metrics['outcome']}, ticks={metrics['ticks']}, "
              f"goal_reached={metrics['goal_reached']}, reason={metrics['reason']}", flush=True)
        if summary["stopped"]:
            return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
