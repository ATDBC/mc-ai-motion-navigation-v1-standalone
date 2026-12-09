"""在确定性模拟中测量单次推力／输入晚到；不调整导航行为。"""
from __future__ import annotations

import argparse
from concurrent.futures import ProcessPoolExecutor
import json
import math
import multiprocessing as mp
import os
from pathlib import Path
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from scripts.risk_tiered_tracking import add_risk_tiered_tracking_argument, tracking_admitter

from scripts.d142_classify_runs import category_of, render_summary, summarize_rows
from mc2p.motion_nav.ground_modes import NavigationUrgency

DISTURBANCES = tuple(f"{level}-{direction}" for level in ("light", "knock")
                     for direction in ("fwd", "back", "left", "right")) + ("late",)
PHASES = ("walk", "air-entry", "airborne", "step", "other")
DEFAULT_OUTPUT = ROOT / "evidence/motion_navigation/d142-disturbance-v1/baseline"
TIMEOUT_SECONDS = 120
FAILURE_TRACE_LIMIT = 300


def can_recover(state, world, remaining_damage, *, initial_damage=0.):
    """用 18 个恒定输入检查能否在 60 tick 内安全落地并停稳。"""
    from dataclasses import replace
    from mc2p.contracts.action_v1 import MovementV1
    from mc2p.motion_nav.online_motion import ProjectionStatus, project_movement_command
    from mc2p.motion_nav.physics_1_21 import step as physics_step
    from mc2p.motion_nav.physics_types import JAVA_1_21_RULESET

    candidates = [(math.radians(yaw), MovementV1(forward=1, sneak=sneak))
                  for yaw in range(0, 360, 45) for sneak in (False, True)]
    candidates += [(state.yaw_radians, MovementV1()),
                   (state.yaw_radians, MovementV1(sneak=True))]
    for yaw, movement in candidates:
        current, damage = state, initial_damage
        try:
            for _ in range(60):
                if damage > remaining_damage:
                    break
                current = replace(current, yaw_radians=yaw)
                projected = project_movement_command(current, movement)
                if projected.status is not ProjectionStatus.READY or projected.tick_input is None:
                    projected = project_movement_command(current, MovementV1())
                sampled = projected.tick_input
                assert sampled is not None
                was_on_ground = current.on_ground
                falling_from = current.fall_distance_blocks
                result = physics_step(current, sampled, world, JAVA_1_21_RULESET)
                if result.next_state is None:
                    break
                current = result.next_state
                if current.on_ground and not was_on_ground:
                    damage += max(0.0, math.ceil(max(falling_from, current.fall_distance_blocks) - 3.0))
                vx, _, vz = current.velocity_blocks_per_tick
                if current.on_ground and math.hypot(vx, vz) < .002 and damage <= remaining_damage:
                    return True
        except Exception:
            # 越出完整场景等计算错误只使当前候选失败。
            continue
    return False


def disturbance_impulse(start, goal, name):
    """俯视地图北朝上：+X 东、+Z 南；左转为 (fz, -fx)。"""
    dx, dz = goal[0] - start[0], goal[2] - start[2]
    length = math.hypot(dx, dz)
    if not length:
        raise ValueError("course needs a horizontal direction")
    fx, fz = dx / length, dz / length
    level, direction = name.split("-")
    x, z = {"fwd": (fx, fz), "back": (-fx, -fz),
            "left": (fz, -fx), "right": (-fz, fx)}[direction]
    speed, vy = {"light": (.15, 0.), "knock": (.4, .36)}[level]
    # Avoid negative zero in stored definitions.
    return tuple(v if v else 0. for v in (x * speed, vy, z * speed))


def disturbance_ticks(t0):
    return list(range(5, t0 - 5 + 1, 6))


def phase_of(row):
    kind, grounded = row.get("action_kind"), row.get("on_ground", False)
    if kind is not None:
        kind = kind.removesuffix("Segment")
    if kind == "Walk" and grounded:
        return "walk"
    if kind in {"JumpUp", "JumpGap", "ControlledDrop"}:
        return "air-entry" if grounded else "airborne"
    return "step" if kind == "Step" else "other"


def _applied(records, task):
    if task["disturbance"] == "none":
        return False
    expected = {"late_input"} if task["disturbance"] == "late" else {
        "external_push", "external_push_backward"}
    return any(kind in expected and tick == task["tick"] for kind, tick in records)


def _make_row(task, *, outcome, reason, ticks, damage, violations, records):
    budget = task["damage_budget"]
    row = dict(course=task["course"], disturbance=task["disturbance"], tick=task["tick"],
                urgency=task.get("urgency", NavigationUrgency.DEFAULT.value),
                risk_tiered_tracking=task.get("risk_tiered_tracking", "off"),
                phase=task["phase"], outcome=outcome, reason=reason, ticks=ticks,
                extra_ticks=ticks - task["t0"] if outcome == "success" and task["t0"] is not None
                else None, damage=damage, damage_budget=budget,
                over_budget=damage > budget,
                violations=dict(count=len(violations), first=violations[:3]),
                applied=_applied(records, task), recoverable=None)
    row["category"] = category_of(row)
    return row


def _simulate(task, connection):
    """独立子进程：每帧回传证据，父进程可以硬终止超时模拟。"""
    backend = None
    last_tick = 0
    try:
        from tests.sim.backend import CalculatorBackend, Perturbations
        from tests.sim.continuity_courses import all_courses, course_scene
        from tests.sim.runner import LatencyMotionWorker, Scenario, run
        from tests.sim.transport import legacy_sim_transport, production_transport

        class RecordingBackend(CalculatorBackend):
            def advance(self, *args, **kwargs):
                damage_before = self.damage_taken
                count_before = len(self.applied_perturbations)
                super().advance(*args, **kwargs)
                added = self.applied_perturbations[count_before:]
                if any(kind in {"external_push", "external_push_backward"} for kind, _ in added):
                    # advance 后 self.state 就是叠加冲量后的 next_state。
                    # 当帧落地伤害在叠加之后结算，单列计入推演的初始伤害。
                    connection.send(("impulse", dict(
                        tick=self.movement_tick, state=self.state.to_mapping(),
                        damage_before=damage_before,
                        landing_damage=self.damage_taken-damage_before)))

        course = next(c for c in all_courses() if c.name == task["course"])
        disturbance, tick = task["disturbance"], task["tick"]
        perturbations = Perturbations()
        if disturbance == "late":
            perturbations.late_ticks = frozenset({tick})
        elif disturbance != "none":
            perturbations.impulses = {tick: disturbance_impulse(course.start, course.goal, disturbance)}

        def backend_factory(*args, **kwargs):
            nonlocal backend
            backend = RecordingBackend(*args, **kwargs)
            return backend

        def record(row):
            nonlocal last_tick
            last_tick = row["movement_tick"]
            connection.send(("trace", row, tuple(backend.applied_perturbations)))

        scenario = Scenario(course.name, course_scene(course), course.start, course.goal,
                            yaw_degrees=course.yaw_degrees, max_ticks=600,
                            damage_points=course.damage_budget, perturbations=perturbations)
        result = run(scenario, trace_sink=record, motion_factory=LatencyMotionWorker,
                     route_admitter=tracking_admitter(task.get("risk_tiered_tracking", "off")),
                     urgency=NavigationUrgency(task.get("urgency", NavigationUrgency.DEFAULT.value)),
                     backend_factory=backend_factory,
                     transport=(legacy_sim_transport if task.get("legacy_sim_transport", False)
                                else production_transport))
        row = _make_row(task, outcome=result.outcome, reason=result.reason, ticks=result.ticks,
                        damage=result.damage, violations=result.violations,
                        records=result.applied_perturbations)
    except Exception as error:
        row = _make_row(task, outcome="exception", reason=f"{type(error).__name__}: {error}",
                        ticks=last_tick, damage=backend.damage_taken if backend else 0.,
                        violations=[], records=backend.applied_perturbations if backend else ())
    connection.send(("result", row))
    connection.close()


def run_one(task):
    """ProcessPool worker 负责计时；每次模拟使用全新的 spawn 子进程。"""
    context = mp.get_context("spawn")
    receiver, sender = context.Pipe(duplex=False)
    process = context.Process(target=_simulate, args=(task, sender))
    trace, records, row, impulse = [], (), None, None
    started = time.monotonic()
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
                message = receiver.recv()
            except EOFError:
                break
            if message[0] == "result":
                row = message[1]
                break
            if message[0] == "impulse":
                impulse = message[1]
                continue
            _, frame, records = message
            if impulse is not None and frame["movement_tick"] == impulse["tick"]:
                frame["impulse_physics"] = impulse
            trace.append(frame)
        if row is None:
            timed_out = time.monotonic() >= deadline
            row = _make_row(task, outcome="timeout" if timed_out else "exception",
                            reason="run exceeded 120 seconds" if timed_out else
                            f"simulation process exited without result (exitcode={process.exitcode})",
                            ticks=trace[-1]["movement_tick"] if trace else 0,
                            damage=trace[-1]["damage"] if trace else 0.,
                            violations=[], records=records)
    finally:
        if process.is_alive() and row is not None and row["outcome"] in {"timeout", "exception"}:
            process.terminate()
        process.join(timeout=2)
        if process.is_alive():
            process.kill()
            process.join()
        receiver.close()
    if impulse is not None:
        from tests.sim.backend import CalculatorBackend
        from tests.sim.continuity_courses import all_courses, course_scene
        from mc2p.motion_nav.physics_types import PhysicsState
        course = next(c for c in all_courses() if c.name == task["course"])
        world = CalculatorBackend([0], course_scene(course), course.start).world
        row["recoverable"] = can_recover(
            PhysicsState.from_mapping(impulse["state"]), world,
            task["damage_budget"]-impulse["damage_before"], initial_damage=impulse["landing_damage"])
        row["category"] = category_of(row)
    elif row["applied"] and task["disturbance"] != "late":
        raise RuntimeError("applied impulse has no captured physics state")
    return row, trace, time.monotonic() - started


def write_json(path, value):
    path.write_text(json.dumps(value, ensure_ascii=False, indent=2) + "\n",
                    encoding="utf-8", newline="\n")


def write_trace(path, trace):
    with path.open("w", encoding="utf-8", newline="\n") as stream:
        for row in trace:
            stream.write(json.dumps(row, ensure_ascii=False, separators=(",", ":")) + "\n")


def main(argv=None):
    from mc2p.motion_nav.actions.contracts import SolveTiming
    from mc2p.motion_nav.actions.registry import ACTION_REGISTRY
    from tests.sim.continuity_courses import all_courses
    sync_takeoff_kinds = sorted(spec.kind_name for spec in ACTION_REGISTRY.specs
                                if spec.solve_timing is SolveTiming.SYNC_TAKEOFF)
    courses = all_courses()
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--course", nargs="+", action="extend", choices=[c.name for c in courses])
    parser.add_argument("--disturbance", nargs="+", action="extend", choices=DISTURBANCES)
    parser.add_argument("--output", type=Path, default=DEFAULT_OUTPUT)
    parser.add_argument("--trace-output", type=Path,
                        help="将 trace 和运行计划写到独立临时目录")
    parser.add_argument("--workers", type=int, default=max(1, (os.cpu_count() or 1) - 2))
    parser.add_argument("--urgency", choices=[value.value for value in NavigationUrgency],
                        default=NavigationUrgency.DEFAULT.value)
    parser.add_argument("--legacy-sim-transport", action="store_true",
                        help="使用旧模拟传输，复现 T106 及更早量尺")
    add_risk_tiered_tracking_argument(parser)
    args = parser.parse_args(argv)
    if args.workers < 1:
        parser.error("--workers must be >= 1")
    selected = [c for c in courses if args.course is None or c.name in args.course]
    disturbances = [d for d in DISTURBANCES if args.disturbance is None or d in args.disturbance]
    output = args.output.resolve()
    # Avoid silently replacing earlier evidence.
    if output.exists() and any(output.iterdir()):
        parser.error(f"output must be empty: {output}")
    output.mkdir(parents=True, exist_ok=True)
    trace_output = args.trace_output.resolve() if args.trace_output else output
    if trace_output != output and trace_output.exists() and any(trace_output.iterdir()):
        parser.error(f"trace output must be empty: {trace_output}")
    trace_output.mkdir(parents=True, exist_ok=True)
    (trace_output / "unperturbed").mkdir()
    (trace_output / "failures").mkdir()
    commit = subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=ROOT, text=True).strip()
    started = time.monotonic()
    unperturbed, rows, durations, base_traces = [], [], [], {}
    candidates = saved = 0
    stop_reason = None

    def task_for(course, disturbance="none", tick=None, phase="other", t0=None):
        return dict(course=course.name, disturbance=disturbance, tick=tick, phase=phase,
                    urgency=args.urgency, risk_tiered_tracking=args.risk_tiered_tracking,
                    t0=t0, damage_budget=course.damage_budget,
                    legacy_sim_transport=args.legacy_sim_transport)

    def save_summary():
        summary = dict(git_commit=commit, workers=args.workers, solve_latency="modeled",
                       urgency=args.urgency, risk_tiered_tracking=args.risk_tiered_tracking,
                       sim_transport="legacy" if args.legacy_sim_transport else "production",
                       sync_takeoff_kinds=sync_takeoff_kinds,
                       timeout_seconds=TIMEOUT_SECONDS, total_runs=len(rows)+len(unperturbed),
                       elapsed_seconds=time.monotonic()-started, unperturbed=unperturbed,
                       selected_disturbances=disturbances, stop_reason=stop_reason,
                       failure_trace_candidates=candidates, failure_traces_saved=saved,
                       **summarize_rows(rows))
        write_json(output / "summary.json", summary)
        (output / "summary.md").write_text(render_summary(summary), encoding="utf-8", newline="\n")

    # Ordered map makes result ordering and the first 300 failure traces repeatable.
    # Bound in-flight traces to workers rather than submitting the whole matrix.
    with ProcessPoolExecutor(max_workers=args.workers, mp_context=mp.get_context("spawn")) as pool:
        baseline_tasks = [task_for(c) for c in selected]
        for course, (row, trace, elapsed) in zip(selected, pool.map(run_one, baseline_tasks)):
            unperturbed.append(row)
            base_traces[course.name] = trace
            durations.append(elapsed)
            write_trace(trace_output / "unperturbed" / f"{course.name}.jsonl", trace)
            print(f"unperturbed {course.name}: {row['outcome']} ticks={row['ticks']} {elapsed:.2f}s", flush=True)
            if row["outcome"] != "success":
                stop_reason = f"unperturbed {course.name}: {row['outcome']} / {row['reason']}"
                save_summary()
                return 1
        t0s = {row["course"]: row["ticks"] for row in unperturbed}
        tasks = []
        for course in selected:
            frames = {row["movement_tick"]: row for row in base_traces[course.name]}
            for tick in disturbance_ticks(t0s[course.name]):
                for disturbance in disturbances:
                    tasks.append(task_for(course, disturbance, tick, phase_of(frames[tick]), t0s[course.name]))
        estimate = sum(durations[i] * sum(t["course"] == c.name for t in tasks)
                       for i, c in enumerate(selected)) / args.workers
        print(f"matrix runs={len(tasks)}, estimated seconds={estimate:.1f}, workers={args.workers}", flush=True)
        write_json(trace_output / "plan.json", dict(tasks=tasks, estimated_seconds=estimate,
                                              unperturbed_run_seconds=durations))
        with (output / "runs.jsonl").open("w", encoding="utf-8", newline="\n") as stream, \
                (trace_output / "impulse_states.jsonl").open("w", encoding="utf-8", newline="\n") as states:
            for offset in range(0, len(tasks), args.workers):
                for row, trace, _elapsed in pool.map(run_one, tasks[offset:offset+args.workers]):
                    rows.append(row)
                    stream.write(json.dumps(row, ensure_ascii=False, separators=(",", ":")) + "\n")
                    stream.flush()
                    for frame in trace:
                        if "impulse_physics" in frame:
                            states.write(json.dumps(dict(course=row["course"], disturbance=row["disturbance"],
                                                         recoverable=row["recoverable"],
                                                         **frame["impulse_physics"]),
                                                    ensure_ascii=False, separators=(",", ":")) + "\n")
                            states.flush()
                    if row["outcome"] != "success" or row["over_budget"]:
                        candidates += 1
                        if saved < FAILURE_TRACE_LIMIT:
                            name = f"{row['course']}-{row['disturbance']}-{row['tick']}.jsonl"
                            write_trace(trace_output / "failures" / name, trace)
                            saved += 1
                save_summary()
                print(f"completed {len(rows)}/{len(tasks)}, elapsed={time.monotonic()-started:.1f}s", flush=True)
    save_summary()
    return 0


if __name__ == "__main__":
    mp.freeze_support()
    raise SystemExit(main())
