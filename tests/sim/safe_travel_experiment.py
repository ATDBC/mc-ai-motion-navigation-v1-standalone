"""T147 paired experiment; TEST_ORACLE is confined to simulator and evidence.

Run with ``python -m tests.sim.safe_travel_experiment --output PATH``. Inline
jobs run between control frames, outside the timed parent tick. Spawn mode
uses production workers and the T145 run_spawn.py minimum-50ms tick cadence;
it never waits for an inbox receipt in a control frame.
"""
from __future__ import annotations

import argparse
from collections import Counter, defaultdict
from dataclasses import asdict
import json
import math
import traceback
from pathlib import Path
from time import monotonic_ns, perf_counter, perf_counter_ns, sleep
from types import SimpleNamespace
from unittest.mock import patch

from mc2p.contracts.behavior import BehaviorProfileV0
from mc2p.contracts.reset import ResetRequestV0
from mc2p.contracts.server_aggro import SERVER_AGGRO_MAX_AGE_NS
from mc2p.motion_nav.goal_planning_policy import GoalPlanningPolicy
from mc2p.motion_nav.goal_reach_policy import GoalReachPolicy
from mc2p.motion_nav.ground_modes import NavigationUrgency
from mc2p.motion_nav import planner_worker
from mc2p.motion_nav.motion_worker import MotionSolverWorker
from mc2p.motion_nav.navigation_session import NavigationSession, NavigationSessionProfiles
from mc2p.motion_nav.planner_worker import PlannerWorker
from mc2p.runtime.player_runtime_v1 import PlayerRuntimeV1
from mc2p.skills.navigation_session_driver import RuntimeNavigationDriver
from mc2p.skills.threat_facts import POSITION_FRESHNESS_NS
from mc2p.skills.threat_cost_recipe import usable_threat_route_costs
from tests.sim.hostile_mobs import NOMINAL, ROBUST
from tests.sim.planning_clock import deterministic_planning_clock
from tests.sim.runner import InlineMotionWorker, _goal, seed_memory
from tests.sim.safe_travel_scenarios import (
    EpisodeMetrics, TRAVEL_EXPERIMENT_SCENARIOS, make_backend, travel_experiment_variants,
)
from tests.test_player_runtime import _RecordingTrace

ROOT = Path(__file__).resolve().parents[2]
MAX_FRAMES = 400  # 待实验校准；超时单列，不算到达或上层决定。
PARENT_OVERHEAD_P99_REPORT_NS = 2_000_000
PREPARE_INCREMENT_P99_REPORT_NS = 3_000_000
TICK_INTERVAL_SECONDS = .05
LOW_SPEED_BLOCKS_PER_TICK = .1


def write_json(path, value):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(value, ensure_ascii=False, indent=2, default=str)+"\n",
                    encoding="utf-8", newline="\n")


def percentile(values, percentile_value):
    if not values:
        return None
    ordered = sorted(values)
    return ordered[max(0, math.ceil(len(ordered)*percentile_value/100)-1)]


def distribution(values):
    if not values:
        return dict(n=0, p50_ms=None, p95_ms=None, p99_ms=None, maximum_ms=None)
    return dict(n=len(values), p50_ms=percentile(values, 50)/1e6,
        p95_ms=percentile(values, 95)/1e6, p99_ms=percentile(values, 99)/1e6,
        maximum_ms=max(values)/1e6)


def timing_summary(frames, field="parent_tick_ns"):
    by_type = defaultdict(list)
    for frame in frames:
        by_type[frame["frame_type"]].append(frame[field])
        by_type["all"].append(frame[field])
    return {kind: distribution(values) for kind, values in sorted(by_type.items())}


def table_remaining_ns(table, now_ns):
    if table.basis is None:
        return None
    basis = table.basis
    remaining = SERVER_AGGRO_MAX_AGE_NS-(now_ns-basis.sampled_at_ns)
    if len(basis.source_basis) == 3:
        for _, sources in basis.source_basis[2]:
            lifetimes = [(SERVER_AGGRO_MAX_AGE_NS if sample[0] == "server_aggro"
                          else POSITION_FRESHNESS_NS)-sample[3]-(now_ns-sample[2])
                         for sample in sources if sample[4] == "valid"]
            # Usability permits any valid original source for an identity.
            # All identities and the population sample must remain usable.
            if lifetimes:
                remaining = min(remaining, max(lifetimes))
    return remaining


def comparable_frame_type(prepared, previous_owner):
    phase = None if prepared.route_decision is None else prepared.route_decision.body_phase
    owner = prepared.route_owner_id
    route = ("no_route" if owner is None else "initial_route" if previous_owner is None
             else "changed_route" if previous_owner != owner else "same_route")
    return "/".join((prepared.report.state.value, phase.value if phase else "no_phase", route))


def sample_table_availability(parent, navigation, table_before, business_frames_before,
                              business_tables_before, now_ns):
    """Observe cleanup frames outside timing; business frames keep actor counts."""
    if parent is None:
        return "ordinary", None
    if parent.stats.total_frames > business_frames_before:
        return "business", parent.stats.table_frames > business_tables_before
    frame = navigation.session.ingest(navigation.runtime.observation)
    facts = parent.facts.snapshot(now_ns)
    usable = usable_threat_route_costs(table_before, facts,
        world_session=frame.session.value, geometry_version=frame.world.geometry_revision,
        body_position=frame.body.position, now_ns=now_ns)
    return "cleanup", usable.usable


def no_mob_regression(ordinary_frames, safe_frames, ordinary, safe):
    """Exclude normal initial acceleration and final braking from stop evidence.

    Compare the same physical ticks once ordinary navigation has moved. A
    safe-only low-speed tick away from the goal is an observed extra stop;
    evidence includes the frame and previous frame, rather than inferring a
    stop from the total count of low-speed samples.
    """
    ordinary_by_tick = {f["movement_tick"]: f for f in ordinary_frames}
    moved = False
    extra = []
    for index, frame in enumerate(safe_frames):
        peer = ordinary_by_tick.get(frame["movement_tick"])
        moved |= bool(peer and peer["speed"] >= LOW_SPEED_BLOCKS_PER_TICK)
        if (moved and peer and frame["low_speed"] and not peer["low_speed"]
                and frame["distance_to_goal"] > 1. and peer["distance_to_goal"] > 1.):
            extra.append(dict(safe=frame, ordinary=peer,
                previous_safe=safe_frames[index-1] if index else None))
    regression = safe["arrived"] < ordinary["arrived"] or bool(extra)
    return dict(regression=regression,
        arrival_regression=safe["arrived"] < ordinary["arrived"],
        extra_en_route_stops=extra)


def paired_prepare_timings(rows):
    """Pair scenario, parameter, variant and navigation frame type."""
    groups = defaultdict(dict)
    for row in rows:
        groups[(row["scenario"], row["parameter"])][row["group"]] = row
    result = []
    for (scenario, parameter), pair in sorted(groups.items()):
        if set(pair) != {"ordinary", "safe"}:
            continue
        ordinary, safe = (pair[key]["prepare_timing"] for key in ("ordinary", "safe"))
        for kind in sorted((ordinary.keys() & safe.keys())-{"all"}):
            a, b = ordinary[kind], safe[kind]
            result.append(dict(scenario=scenario, parameter=parameter, frame_type=kind,
                ordinary=a, safe=b,
                p50_increment_ms=b["p50_ms"]-a["p50_ms"],
                p99_increment_ms=b["p99_ms"]-a["p99_ms"],
                exceeds_report_threshold=(b["p99_ms"]-a["p99_ms"])*1e6
                    > PREPARE_INCREMENT_P99_REPORT_NS))
    return result


def performance_report(rows):
    pooled = defaultdict(list)
    for row in rows:
        pooled[row["group"]].extend(row["timing_samples"])
    return dict(groups={group: dict(total=timing_summary(samples),
                    prepare=timing_summary(samples, "prepare_ns"),
                    parent_overhead=timing_summary(samples, "parent_overhead_ns"),
                    overhead_p99_exceeds_report_threshold=(
                        percentile([s["parent_overhead_ns"] for s in samples], 99)
                        > PARENT_OVERHEAD_P99_REPORT_NS))
                for group, samples in sorted(pooled.items())},
        paired_prepare=paired_prepare_timings(rows),
        note="Thresholds are reported only; no performance stop is applied.")


def attach_stage_timers(parent, navigation):
    """Observe parent helpers and public prepare; no navigation internals read."""
    stages = {}
    targets = [(navigation, "prepare_proposals")]
    if parent is not None:
        targets.extend((parent, name) for name in (
            "_baseline_preview", "_refresh_costs", "retreat_candidates", "_retreat"))
    for target, name in targets:
        original = getattr(target, name)
        def timed(*args, _original=original, _name=name, **kwargs):
            started = perf_counter_ns()
            try:
                return _original(*args, **kwargs)
            finally:
                stages[_name] = stages.get(_name, 0)+perf_counter_ns()-started
        setattr(target, name, timed)
    return stages


def start_policy_timers(stages):
    from mc2p.skills.safe_travel_driver import KnownWorldThreatGeometry, SafeTravelRiskPolicy
    patches = []
    for target, name, label in ((SafeTravelRiskPolicy, "__call__", "risk_policy"),
            (KnownWorldThreatGeometry, "flat_path", "flat_geometry")):
        original = getattr(target, name)
        def timed(*args, _original=original, _label=label, **kwargs):
            started = perf_counter_ns()
            try:
                return _original(*args, **kwargs)
            finally:
                stages[_label] = stages.get(_label, 0)+perf_counter_ns()-started
        patcher = patch.object(target, name, timed)
        patcher.start()
        patches.append(patcher)
    return patches


class ExperimentPlanner:
    """Public worker protocol wrapper with recorded submissions and receipts.

    Inline jobs are pumped outside parent tick, then delivered on its next
    ordinary poll. This retains the production job implementation without
    presenting synchronous test-worker computation as main-thread overhead.
    """

    def __init__(self, clock, *, spawned=False):
        self.clock = clock
        self.spawned = spawned
        started = perf_counter_ns()
        self.worker = PlannerWorker() if spawned else None
        self.events = [dict(kind="created", elapsed_ns=perf_counter_ns()-started,
                            spawned=spawned)]
        self.pending = []
        self.ready = []
        self.cache = {}
        self.tick = 1
        self.submissions = {}
        self.cost_returns = []

    def is_alive(self):
        return self.worker.is_alive() if self.worker else True

    def submit_surface_snapshot(self, snapshot, ground, profiles, request,
                                *, ground_mode_profile=None):
        started = perf_counter_ns()
        if self.worker:
            accepted = self.worker.submit_surface_snapshot(snapshot, ground, profiles,
                request, ground_mode_profile=ground_mode_profile)
        elif len(self.pending)+len(self.ready) >= 2:
            accepted = planner_worker.PlanningSubmissionStatus.BUSY
        else:
            self.pending.append(planner_worker._PlanningJob(snapshot, ground,
                ground_mode_profile, profiles, request, submitted_ns=self.clock[0]))
            accepted = planner_worker.PlanningSubmissionStatus.ACCEPTED
        event = dict(kind="submit", movement_tick=self.tick,
            now_ns=self.clock[0], request_id=request.request_id,
            accepted=bool(accepted), build_only=request.build_costs_only,
            recipe=None if request.cost_recipe is None else request.cost_recipe.identity,
            submitted_wall_ns=started, call_ns=perf_counter_ns()-started)
        if self.spawned:
            event.update(actor_clock_ns=self.clock[0],
                submitted_monotonic_ns=monotonic_ns(), submitted_perf_counter_ns=started,
                request_preparation_started_ns=request.preparation_started_ns)
        self.events.append(event)
        if accepted:
            self.submissions[request.request_id] = event
        return accepted

    def pump(self):
        pending, self.pending = self.pending, []
        for job in pending:
            started = perf_counter_ns()
            # The request is on the simulation clock. Never compare its
            # 100ms origin with the host's multi-hour monotonic clock.
            with patch.object(planner_worker, "time", SimpleNamespace(
                    monotonic_ns=lambda: self.clock[0])), deterministic_planning_clock():
                result = planner_worker._execute_job(job, self.cache)
            self.ready.append(result)
            self.events.append(dict(kind="inline_job", movement_tick=self.tick,
                request_id=job.request.request_id, elapsed_ns=perf_counter_ns()-started))

    def poll_available(self):
        if self.worker:
            result = self.worker.poll_available()
        else:
            result, self.ready = tuple(self.ready), []
        for item in result:
            wall_now = perf_counter_ns()
            if self.spawned:
                monotonic_now = monotonic_ns()
            event = dict(kind="deliver", movement_tick=self.tick,
                now_ns=self.clock[0], request_id=item.request_id,
                delivered_wall_ns=wall_now,
                status=item.status.value,
                costs=None if item.route_costs is None else dict(
                    snapshot_id=item.route_costs.snapshot_id,
                    version=item.route_costs.version,
                    remaining_ns=table_remaining_ns(item.route_costs,
                        monotonic_now if self.spawned else self.clock[0]),
                    sampled_at_ns=item.route_costs.basis.sampled_at_ns
                    if item.route_costs.basis is not None else None),
                timings=None if item.cost_timings is None else asdict(item.cost_timings))
            if self.spawned:
                event.update(actor_clock_ns=self.clock[0], delivered_monotonic_ns=monotonic_now,
                    delivered_perf_counter_ns=wall_now)
            self.events.append(event)
            submitted = self.submissions.get(item.request_id)
            if submitted is not None and submitted["recipe"] is not None:
                timing = item.cost_timings
                self.cost_returns.append(dict(
                    request_id=item.request_id,
                    temperature="cold" if not self.cost_returns else "warm",
                    build_only=submitted["build_only"], status=item.status.value,
                    request_to_delivery_ms=(wall_now-submitted["submitted_wall_ns"])/1e6,
                    # Inline worker clocks are deliberately deterministic;
                    # only spawn timings describe real worker durations.
                    worker_build_ms=(timing.build_finished_ns-timing.build_started_ns)/1e6
                        if timing is not None and self.spawned else None,
                    worker_search_ms=(timing.search_finished_ns-timing.build_finished_ns)/1e6
                        if timing is not None and self.spawned else None,
                    worker_queue_ms=(timing.build_started_ns-timing.submitted_ns)/1e6
                        if timing is not None and self.spawned else None,
                    preparation_to_delivery_ms=(monotonic_now-timing.preparation_started_ns)/1e6
                        if timing is not None and self.spawned else None,
                    remaining_ns=None if event["costs"] is None else event["costs"]["remaining_ns"]))
        return result

    def poll_latest(self):
        result = self.poll_available()
        return result[-1] if result else None

    def close(self):
        if self.worker:
            self.worker.close()


def episode(scenario, parameters, group, *, output, spawned=False, max_frames=MAX_FRAMES):
    # Production spawned jobs share the host monotonic clock with their
    # request preparation deadline. Inline jobs use the explicit sim clock.
    clock = [monotonic_ns() if spawned else 100_000_000]
    game = make_backend(clock, scenario, parameters=parameters,
                        with_mob=not scenario.name.startswith("no_mob-"))
    physical_ticks = []
    if spawned:
        original_step = game.step
        last_start = [perf_counter()]
        def paced_step(*args, **kwargs):
            target = last_start[0]+TICK_INTERVAL_SECONDS
            sleep(max(0., target-perf_counter()))
            wall_start = perf_counter()
            last_start[0] = wall_start
            wall_ns = perf_counter_ns()
            monotonic_now = monotonic_ns()
            # CalculatorBackend.step adds one nominal tick before sampling
            # the command. Synchronize before that addition, so admission,
            # deadlines and the returned observation all use the host clock.
            clock[0] = monotonic_now-50_000_000
            record = dict(wall_start_ns=wall_ns, wall_start_monotonic_ns=monotonic_now,
                lateness_ms=max(0., wall_start-target)*1000)
            result = original_step(*args, **kwargs)
            completed_monotonic_ns = monotonic_ns()
            record.update(observation_ns=clock[0], movement_tick=game.movement_tick,
                          completed_monotonic_ns=completed_monotonic_ns,
                          clock_skew_ns=clock[0]-completed_monotonic_ns,
                          step_clock_alignment_ns=clock[0]-monotonic_now)
            physical_ticks.append(record)
            return result
        game.step = paced_step
    runtime = PlayerRuntimeV1(game, _RecordingTrace(), lambda: clock[0])
    reset_deadline = clock[0]+10_000_000_000 if spawned else 10_000_000_000
    reset_request = ResetRequestV0("safe-travel-reset", game.episode, "test", 1, reset_deadline)
    reset = runtime.reset(reset_request)
    if not reset.succeeded:
        write_json(output/parameters.name/(scenario.name+"-"+group+".reset-failure.json"),
            dict(spawned=spawned, clock_ns=clock[0], request=asdict(reset_request), result=asdict(reset)))
        runtime.close()
        raise AssertionError("simulation reset failed")
    seed_memory(runtime, game.scene)
    profiles = NavigationSessionProfiles.load(ROOT/"config/motion-navigation")
    planner = ExperimentPlanner(clock, spawned=spawned)
    motion = MotionSolverWorker() if spawned else InlineMotionWorker()
    session = NavigationSession("safe-travel-experiment", profiles,
        planner_worker=planner, motion_worker=motion, clock_ns=lambda: clock[0])
    navigation = RuntimeNavigationDriver(runtime, session, clock_ns=lambda: clock[0])
    parent = None
    if group == "safe":
        from mc2p.skills.safe_travel_driver import SafeTravelDriver
        parent = SafeTravelDriver(navigation, task_id="safe-travel", goal_id="goal",
                                  goal=_goal(scenario.goal), profiles=profiles)
        parent.start(clock[0])
    else:
        navigation.start("goal", 1, _goal(scenario.goal), clock[0], task_id="safe-travel",
            reach_policy=GoalReachPolicy.KEEP_ACTIVE_ON_REACH,
            planning_policy=GoalPlanningPolicy.PROVED_LOCAL_DIRECT_THEN_BACKGROUND,
            urgency=NavigationUrgency.URGENT)
    stages = attach_stage_timers(parent, navigation)
    stage_patches = start_policy_timers(stages) if parent is not None else []
    frames, timings = [], []
    metrics = EpisodeMetrics()
    outcome, stop_reason = "timeout", None
    exception_evidence = None
    terminal_prepare = None
    all_table_frames = cleanup_frames = cleanup_table_frames = 0
    path = output/parameters.name/(scenario.name+"-"+group)
    path.parent.mkdir(parents=True, exist_ok=True)
    def finish():
        for oracle in game.oracle_frames:
            metrics.observe(oracle)
        summary = metrics.result(arrived=outcome=="arrived", outcome=outcome)
        summary.update(scenario=scenario.name, parameter=parameters.name, group=group,
            spawned=spawned, stop_reason=stop_reason,
            low_speed_ticks=[frame["movement_tick"] for frame in frames if frame["low_speed"]],
            low_speed_en_route_ticks=[frame["movement_tick"] for frame in frames
                if frame["low_speed"] and frame["distance_to_goal"]>1.],
            parent_stats=None if parent is None else asdict(parent.stats),
            timing=timing_summary(timings), prepare_timing=timing_summary(timings, "prepare_ns"),
            parent_overhead_timing=timing_summary(timings, "parent_overhead_ns"),
            timing_samples=timings, final_position=game.state.position,
            first_effective_movement_tick=next((f["movement_tick"] for f in frames
                if (f["input"]["forward"] or f["input"]["strafe"])
                and math.dist(f["position"], f["previous_position"])>1.e-6), None),
            worker_cost_returns=planner.cost_returns,
            table_frames=0 if parent is None else all_table_frames,
            total_frames=len(frames), table_usable_ratio=(None if parent is None else
                all_table_frames/max(1, len(frames))),
            table_business_frames=0 if parent is None else parent.stats.total_frames,
            table_cleanup_frames=cleanup_frames, table_cleanup_usable_frames=cleanup_table_frames,
            table_unassessed_terminal_frames=0,
            table_measurement_note="All actual control frames are sampled before advance. Business frames use parent counter deltas; cleanup frames check the pre-tick table and current lawful observation outside the timed tick.",
            pacing="minimum 50ms between backend step starts; host clock, no inbox barrier"
                if spawned else "inline jobs between control frames; simulation clock",
            final_state=parent.state.value if parent else navigation.state.value,
            final_reason=parent.reason if parent else navigation.reason,
            navigation_report=dict(state=session.report.state.value, reason=session.report.reason),
            exception=exception_evidence, terminal_prepare=terminal_prepare,
            retained_source=navigation.source is not None,
            dead=game.health<=0,
            secondary_hits=max(0, metrics.result(arrived=False, outcome="metrics")["hit_count"]-1),
            searches=sum(event["kind"]=="submit" and event.get("accepted", False)
                         and not event["build_only"] for event in planner.events),
            route_changes=(parent.stats.route_changes if parent else
                sum(a["route_owner_id"] is not None and b["route_owner_id"] is not None
                    and a["route_owner_id"]!=b["route_owner_id"] for a,b in zip(frames,frames[1:]))))
        with path.with_suffix(".frames.jsonl").open("w", encoding="utf-8", newline="\n") as stream:
            for frame in frames:
                stream.write(json.dumps(frame, ensure_ascii=False, default=str)+"\n")
        with path.with_suffix(".oracle.jsonl").open("w", encoding="utf-8", newline="\n") as stream:
            for frame in game.oracle_frames:
                stream.write(json.dumps(frame, ensure_ascii=False, default=str)+"\n")
        write_json(path.with_suffix(".worker.json"), planner.events)
        if spawned:
            write_json(path.with_suffix(".clock.json"), physical_ticks)
        if exception_evidence is not None:
            write_json(path.with_suffix(".exception.json"), exception_evidence)
        if terminal_prepare is not None:
            write_json(path.with_suffix(".terminal.json"), terminal_prepare)
        write_json(path.with_suffix(".summary.json"), summary)
        return summary

    try:
        for _ in range(max_frames):
            planner.tick = game.movement_tick
            # Deliberately outside the timed parent tick.
            if not spawned:
                planner.pump()
            previous_position = game.state.position
            stages.clear()
            table_before = session.latest_route_costs
            business_before = 0 if parent is None else parent.stats.total_frames
            business_tables_before = 0 if parent is None else parent.stats.table_frames
            started = perf_counter_ns()
            proposals = (parent.tick(clock[0]+2_000_000_000, now_ns=clock[0]) if parent
                         else navigation.prepare_proposals(clock[0]+2_000_000_000))
            elapsed = perf_counter_ns()-started
            prepared = navigation.prepared_proposal
            if prepared is None:
                state = parent.state.value if parent else navigation.state.value
                failed = state in {"failed", "unresolved", "stopped", "cancelled"}
                if failed or session.report.terminal or state in {"arrived", "needs_decision"}:
                    outcome = state if state in {"arrived", "needs_decision"} else "failed"
                    prepare_ns = stages.get("prepare_proposals", 0)
                    terminal_prepare = dict(movement_tick=game.movement_tick, state=state,
                        reason=parent.reason if parent else navigation.reason,
                        parent_tick_ns=elapsed, prepare_ns=prepare_ns,
                        parent_overhead_ns=elapsed-prepare_ns, stage_ns=dict(stages))
                    timings.append(dict(terminal_prepare, frame_type="terminal/no_phase/no_route"))
                    break
                raise AssertionError("one prepared proposal required per tick")
            previous_owner = next((f["route_owner_id"] for f in reversed(frames)
                                   if f["route_owner_id"] is not None), None)
            frame_type = comparable_frame_type(prepared, previous_owner)
            prepare_ns = stages.get("prepare_proposals", 0)
            timing = dict(movement_tick=game.movement_tick, frame_type=frame_type,
                          parent_tick_ns=elapsed, prepare_ns=prepare_ns,
                          parent_overhead_ns=elapsed-prepare_ns)
            timings.append(timing)
            table_kind, table_available = sample_table_availability(parent, navigation,
                table_before, business_before, business_tables_before, clock[0])
            result = (parent.advance_prepared(BehaviorProfileV0(), proposals=proposals) if parent
                      else navigation.advance_prepared(BehaviorProfileV0(), proposals=proposals))
            post = game.state
            speed = math.hypot(post.velocity_blocks_per_tick[0], post.velocity_blocks_per_tick[2])
            reached = (parent.state.value == "arrived" if parent else
                       session.report.observed_goal_status is not None and
                       session.report.observed_goal_status.value == "satisfied")
            diagnostics = session.diagnostics
            frame = dict(movement_tick=game.movement_tick, position=post.position,
                previous_position=previous_position, velocity=post.velocity_blocks_per_tick,
                on_ground=post.on_ground, health=game.health, damage=game.damage_taken,
                input=asdict(game.sampled_inputs[-1]), state=parent.state.value if parent else navigation.state.value,
                reason=parent.reason if parent else navigation.reason,
                arrived=reached, speed=speed, low_speed=speed<LOW_SPEED_BLOCKS_PER_TICK and not reached,
                distance_to_goal=math.dist(post.position, scenario.goal),
                route_owner_id=prepared.route_owner_id, goal_revision=navigation.goal_revision,
                incumbent_route_id=diagnostics.incumbent_route_id,
                pending_route_id=diagnostics.pending_route_id,
                recovery_starts=diagnostics.recovery_total_starts,
                planning_work_owned=diagnostics.planning_work_owned,
                frame_type=frame_type, parent_tick_ns=elapsed, prepare_ns=prepare_ns,
                parent_overhead_ns=elapsed-prepare_ns,
                tick_lateness_ms=physical_ticks[-1]["lateness_ms"] if physical_ticks else 0.,
                observation_ns=clock[0], wall_ns=perf_counter_ns() if spawned else None,
                stage_ns=dict(stages),
                source_bound=navigation.source is not None,
                selected_intents=() if result.decision is None else result.decision.selected_intents,
                signals=[asdict(signal) for signal in prepared.route_risk_signals],
                stats=asdict(parent.stats) if parent else None)
            if spawned:
                frame.update(host_monotonic_ns=monotonic_ns())
            frame.update(table_sample_kind=table_kind, table_usable=table_available)
            frames.append(frame)
            all_table_frames += int(bool(table_available))
            cleanup_frames += int(table_kind == "cleanup")
            cleanup_table_frames += int(table_kind == "cleanup" and table_available)
            oracle = game.oracle_frames[-1]
            oracle["context"].update(recovery=diagnostics.recovery_total_starts>0,
                                     phase=frame_type)
            metrics.observe(oracle)
            if game.health <= 0:
                outcome = "dead"
                break
            if reached:
                outcome = "arrived"
                break
            if parent and parent.state.value == "needs_decision":
                outcome = "needs_decision"
                break
            if (parent and parent.state.value == "failed") or (not parent and session.report.terminal):
                outcome = "failed"
                break
        return finish()
    except Exception as error:
        outcome, stop_reason = "driver_exception", "driver_exception"
        exception_evidence = dict(type=type(error).__name__, message=str(error),
            traceback=traceback.format_exc(), movement_tick=game.movement_tick,
            completed_frames=len(frames), stage_ns=dict(stages))
        return finish()
    finally:
        for patcher in reversed(stage_patches):
            patcher.stop()
        session.close_resources_only()
        runtime.close()


def aggregate(rows):
    groups = defaultdict(list)
    for row in rows:
        groups[(row["scenario"].rsplit("-",1)[0], row["parameter"], row["group"])].append(row)
    return [dict(scenario=key[0], parameter=key[1], group=key[2], n=len(values),
        outcomes=dict(Counter(row["outcome"] for row in values)),
        damage=sum(row["total_damage"] for row in values),
        deaths=sum(row["dead"] for row in values),
        repeat_hits=sum(max(0,row["hit_count"]-1) for row in values),
        low_speed_ticks=sum(len(row["low_speed_ticks"]) for row in values),
        searches=sum(row["searches"] for row in values),
        route_changes=sum(row["route_changes"] for row in values),
        goal_changes=sum((row.get("parent_stats") or {}).get("goal_changes", 0) for row in values),
        retreats=sum((row.get("parent_stats") or {}).get("retreats", 0) for row in values),
        warning_to_effective_ticks=[delay for row in values
            for delay in (row.get("parent_stats") or {}).get("warning_to_effective_ticks", [])],
        table_frames=sum(row.get("table_frames", 0) for row in values),
        table_unassessed_terminal_frames=sum(row.get("table_unassessed_terminal_frames", 0) for row in values),
        total_frames=sum(row.get("total_frames", 0) for row in values),
        table_usable_ratio=(sum(row.get("table_frames", 0) for row in values)
            /max(1, sum(row.get("total_frames", 0) for row in values)))
            if key[2] == "safe" else None)
        for key,values in sorted(groups.items())]


def worker_report(rows):
    groups = defaultdict(list)
    for row in rows:
        if row["spawned"]:
            for record in row["worker_cost_returns"]:
                groups[(row["scenario"].rsplit("-", 1)[0], row["parameter"],
                        row["group"], record["temperature"], record["build_only"])].append(record)
    return [dict(scenario=key[0], parameter=key[1], group=key[2],
        temperature=key[3], build_only=key[4], n=len(records),
        statuses=dict(Counter(r["status"] for r in records)),
        metrics={field: distribution([r[field]*1e6 for r in records if r[field] is not None])
            for field in ("request_to_delivery_ms", "worker_build_ms", "worker_search_ms",
                          "worker_queue_ms", "preparation_to_delivery_ms")},
        remaining_valid_ms=distribution([r["remaining_ns"] for r in records
                                        if r["remaining_ns"] is not None]))
        for key, records in sorted(groups.items())]


def save_results(output, rows, *, final=False):
    # Detailed samples remain in each immutable episode summary and JSONL.
    write_json(output/"episodes.json", [{k: v for k, v in row.items()
                                      if k != "timing_samples"} for row in rows])
    write_json(output/"aggregate.json", aggregate(rows))
    if final:
        write_json(output/"performance.json", performance_report(rows))
        write_json(output/"worker-performance.json", worker_report(rows))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--scenarios", nargs="+", default=list(TRAVEL_EXPERIMENT_SCENARIOS))
    parser.add_argument("--parameters", nargs="+", choices=("nominal","robust"), default=["nominal","robust"])
    parser.add_argument("--count", type=int, default=20)
    parser.add_argument("--max-frames", type=int, default=MAX_FRAMES)
    parser.add_argument("--spawn", action="store_true")
    parser.add_argument("--groups", nargs="+", choices=("ordinary","safe"), default=["ordinary","safe"])
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    rows = []
    for kind in args.scenarios:
        for parameters in args.parameters:
            for scenario in travel_experiment_variants(kind, count=args.count):
                pair = {}
                for group in args.groups:
                    row = episode(scenario, {"nominal":NOMINAL,"robust":ROBUST}[parameters],
                        group, output=args.output, spawned=args.spawn, max_frames=args.max_frames)
                    rows.append(row)
                    pair[group] = row
                    save_results(args.output, rows)
                    print(parameters, scenario.name, group, row["outcome"],
                          "damage", row["total_damage"], "timing",row["timing"].get("all"), flush=True)
                    if row["stop_reason"]:
                        write_json(args.output/"STOP.json", row)
                        save_results(args.output, rows, final=True)
                        return 2
                if kind == "no_mob" and set(pair)=={"ordinary","safe"}:
                    ordinary, safe = pair["ordinary"], pair["safe"]
                    base = args.output/safe["parameter"]
                    def read_frames(group):
                        path = base/(scenario.name+"-"+group+".frames.jsonl")
                        return [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines()]
                    check = no_mob_regression(read_frames("ordinary"), read_frames("safe"), ordinary, safe)
                    if check["regression"]:
                        write_json(args.output/"STOP.json", dict(reason="no_mob_regression", pair=pair,
                            evidence=check))
                        save_results(args.output, rows, final=True)
                        return 2
    save_results(args.output, rows, final=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
