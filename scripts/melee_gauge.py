"""Deterministic real-driver melee gauge; timing runs are separate and serial.

Motion-quality and destination metrics match ``scripts/entity_follow_metrics.py``
(evaluated on simulation frames, replacing leader with target and setting the
``far`` horizontal threshold to > 3.0 blocks, the melee reach; vertical > 1.0,
moving >= 0.05 b/t, stopped < 0.01 b/t, stop_go >= 2 stopped frames after
moving while far, reversals > 135 deg vs 5 frames earlier, destination_changes
when ``reach.goal`` changes between non-None regions). Missing evidence is
reported as "证据不足", never estimated.
"""
from __future__ import annotations

import argparse
from concurrent.futures import ProcessPoolExecutor
import csv
import json
import math
from pathlib import Path
import sys

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from tests.sim.melee_gauge import (
    ALL_SCENARIOS, DUEL_SCENARIOS, SCENARIOS, run_scenario, scenario_definition,
)

INSUFFICIENT = "证据不足"


def distribution(values):
    """Nearest-rank percentiles; empty samples remain explicitly unavailable."""
    ordered = sorted(values)
    def rank(p):
        return ordered[max(0, math.ceil(len(ordered) * p) - 1)] if ordered else None
    return {"count": len(ordered), "p50": rank(.5), "p95": rank(.95),
            "max": ordered[-1] if ordered else None}


def _frame_motion_and_destination_metrics(frames):
    """Exact port of scripts/entity_follow_metrics.py summarize on sim frames.

    Differences explicitly required by D173 gauge spec:
    - leader -> target;
    - far horizontal threshold: > 3.0 blocks (melee reach) instead of 3.5;
      vertical threshold remains > 1.0 block.
    All other thresholds (moving >= 0.05, stopped < 0.01, stop_go >= 2 frames,
    reversals > 135 deg over 5 frames) are identical.
    """
    if not frames:
        return {
            "destination_changes": INSUFFICIENT,
            "destination_changes_per_minute": INSUFFICIENT,
            "stop_go": INSUFFICIENT,
            "reversals": INSUFFICIENT,
            "reversal_segments": INSUFFICIENT,
        }
    has_vel = any(f.get("velocity_blocks_per_tick") is not None for f in frames)
    if has_vel:
        stop_go = reversals = reversal_segments = 0
        in_reversal = False
        stopped_run = 0
        was_moving = False
        headings = []
        for index, frame in enumerate(frames):
            vel = frame.get("velocity_blocks_per_tick")
            robot = frame.get("position")
            target = frame.get("target")
            if vel is None or robot is None or target is None:
                headings.append(None)
                in_reversal = False
                continue
            speed = math.hypot(vel[0], vel[2])
            far = (math.hypot(robot[0] - target[0], robot[2] - target[2]) > 3.0
                   or abs(robot[1] - target[1]) > 1.0)
            moving, stopped = speed >= .05, speed < .01
            if stopped:
                stopped_run += 1
                if stopped_run == 2 and was_moving and far:
                    stop_go += 1
            else:
                stopped_run = 0
            if moving:
                was_moving = True
            elif stopped and stopped_run >= 2:
                was_moving = False
            heading = math.atan2(vel[2], vel[0]) if moving else None
            headings.append(heading)
            is_rev = False
            if heading is not None and index >= 5 and headings[index - 5] is not None:
                delta = abs((heading - headings[index - 5] + math.pi) % (2 * math.pi) - math.pi)
                if delta > math.radians(135):
                    reversals += 1
                    is_rev = True
            if is_rev and not in_reversal:
                reversal_segments += 1
            in_reversal = is_rev
    else:
        stop_go = INSUFFICIENT
        reversals = INSUFFICIENT
        reversal_segments = INSUFFICIENT

    has_reach = any(isinstance(f.get("reach"), dict) for f in frames)
    if has_reach:
        changes = 0
        last_goal = None
        for frame in frames:
            reach = frame.get("reach") or {}
            goal = reach.get("goal")
            if goal is not None and last_goal is not None and goal != last_goal:
                changes += 1
            if goal is not None:
                last_goal = goal
        minutes = len(frames) / 20.0 / 60.0
        changes_per_min = round(changes / minutes, 1) if minutes else None
    else:
        changes = INSUFFICIENT
        changes_per_min = INSUFFICIENT

    return {
        "destination_changes": changes,
        "destination_changes_per_minute": changes_per_min,
        "stop_go": stop_go,
        "reversals": reversals,
        "reversal_segments": reversal_segments,
    }


def _ready_to_attack_latencies(result):
    attacks = result.get("attacks", ())
    ticks = result.get("ticks", ())
    frames = result.get("frames", ())
    if not attacks or not frames:
        return distribution([])
    first = frames[0]
    init_dist = math.hypot(first["target"][0] - first["position"][0],
                           first["target"][2] - first["position"][2])
    ready_samples = []
    if init_dist <= 3.0 and first.get("on_ground", True):
        ready_samples.append(first["elapsed_tick"])
    for r in ticks:
        if (r.get("target_health", 0.0) > 0.0
                and r.get("on_ground", False)
                and r.get("cooldown", 0.0) >= 1.0 - 1e-9
                and r.get("distance", 99.0) <= 3.0):
            ready_samples.append(r["elapsed_tick"])
    latencies = []
    prev_attack_tick = -1
    for a in attacks:
        atk_tick = a["elapsed_tick"]
        t_ready = next((t for t in ready_samples if prev_attack_tick < t <= atk_tick), None)
        latencies.append(0 if t_ready is None else atk_tick - t_ready)
        prev_attack_tick = atk_tick
    return distribution(latencies)


def _knockback_landings(result):
    ticks = result.get("ticks", ())
    trace = result.get("trace_records", ())
    rec_events = [p for k, p in trace if k == "external_motion_recovery"]
    if not rec_events or not ticks:
        return []
    # Match knockback airborne episodes (on_ground True -> False -> True).
    kb_start_ticks = []
    for p in rec_events:
        stage = p.get("stage")
        if stage == "navigation_reanchored" and p.get("mode") == "flat_airborne_continuous":
            mt = p.get("movement_tick_id")
            if mt is not None:
                kb_start_ticks.append((mt - 1, "continuous"))
        elif stage == "started":
            mt = p.get("movement_tick_id")
            if mt is not None:
                kb_start_ticks.append((mt - 1, "external_recovery"))
    landings = []
    for kb_tick, kind in kb_start_ticks:
        land_idx = None
        saw_air = False
        for idx, r in enumerate(ticks):
            t = r["elapsed_tick"]
            if t < kb_tick - 1:
                continue
            if not r["on_ground"]:
                saw_air = True
            elif saw_air and r["on_ground"]:
                land_idx = idx
                break
        if land_idx is None:
            continue
        land_tick = ticks[land_idx]["elapsed_tick"]
        first_decision_tick = land_tick + 1
        first_move_tick = None
        for r in ticks[land_idx + 1:]:
            mv = r["movement"]
            if mv.get("forward") or mv.get("strafe"):
                first_move_tick = r["elapsed_tick"]
                break
        mode_detail = kind
        if kind == "continuous":
            for p in rec_events:
                if p.get("stage") in ("continuous_recovery_completed", "continuous_recovery_aborted"):
                    mt = p.get("movement_tick_id")
                    if mt is not None and abs((mt - 1) - land_tick) <= 2:
                        if p["stage"] == "continuous_recovery_completed":
                            mode_detail = f"continuous:{p.get('resume_mode')}"
                        else:
                            mode_detail = f"continuous_aborted:{p.get('reason')}"
                        break
        landings.append({
            "knockback_tick": kb_tick,
            "landing_obs_tick": land_tick,
            "first_decision_tick": first_decision_tick,
            "first_move_tick": first_move_tick,
            "landing_to_move_ticks": (None if first_move_tick is None
                                      else first_move_tick - first_decision_tick),
            "recovery_mode": mode_detail,
        })
    return landings


def metrics(result):
    ticks, attacks = result["ticks"], result["attacks"]
    summary = dict(result["summary"])
    stalled = longest = total = starved = 0
    for row in ticks:
        outside = row["distance"] > 3.
        velocity = row["velocity_blocks_per_tick"]
        target_velocity = row["target_velocity_blocks_per_tick"]
        chasing = outside and math.hypot(target_velocity[0], target_velocity[2]) > 1e-9
        slow = chasing and math.hypot(velocity[0], velocity[2]) * 20 < .2
        stalled = stalled + 1 if slow else 0
        longest = max(longest, stalled)
        total += int(slow)
        movement = row["movement"]
        starved += int(outside and not movement["forward"] and not movement["strafe"])

    # Preserve both hit-displacement endpoints, ordered around movement according
    # to the fixture that produced the artifact (older baselines attacked last).
    attack_first = result.get('attack_timing') == 'before_movement'
    events = [(r["elapsed_tick"], len(attacks) * 2 + 1 if attack_first else 0,
               r["distance"]) for r in ticks]
    for index, attack in enumerate(attacks):
        for phase, key in enumerate(("distance_before", "distance_after"), 1):
            if key in attack:
                events.append((attack["elapsed_tick"], 1 + index * 2 + phase, attack[key]))
    events.sort()
    previous = None
    left_at = None
    excursions = []
    for tick, _, distance in events:
        inside = distance <= 3.
        if previous is True and not inside:
            left_at = tick
        elif previous is False and inside and left_at is not None:
            excursions.append({"left_tick": left_at, "returned_tick": tick,
                               "ticks": tick - left_at})
            left_at = None
        previous = inside

    intervals, distances = [], []
    for first, second in zip(attacks, attacks[1:]):
        samples = [r["distance"] for r in ticks
                   if first["elapsed_tick"] < r["elapsed_tick"] < second["elapsed_tick"]]
        distances.extend(samples)
        intervals.append({"after_attack_tick": first["elapsed_tick"],
                          "next_attack_tick": second["elapsed_tick"],
                          "samples": len(samples),
                          "mean": sum(samples) / len(samples) if samples else None,
                          "max": max(samples) if samples else None})
    first_confirmed = next((r["elapsed_tick"] for r in result["frames"]
                            if r["report"]["confirmed_hits"] > 0), None)
    first = result['frames'][0]
    initially_inside = math.hypot(first['target'][0] - first['position'][0],
                                  first['target'][2] - first['position'][2]) <= 3.
    entered = (first['elapsed_tick'] if initially_inside else
               next((row['elapsed_tick'] for row in ticks if row['distance'] <= 3.), None))
    first_attack = attacks[0]['elapsed_tick'] if attacks else None
    first_physical_hit = result["hits"][0]["elapsed_tick"] if result["hits"] else None
    kill_tick = summary.get("kill_tick")
    if not attacks:
        under_cooldown_attacks = 0
    elif all(a.get("cooldown") is not None for a in attacks):
        under_cooldown_attacks = sum(a["cooldown"] < 1.0 - 1e-9 for a in attacks)
    else:
        under_cooldown_attacks = INSUFFICIENT
    attack_details = [
        {
            "elapsed_tick": a.get("elapsed_tick"),
            "held_item": a.get("held_item", INSUFFICIENT),
            "cooldown": a.get("cooldown", INSUFFICIENT),
            "damage": a.get("damage", INSUFFICIENT),
            "outcome": a.get("outcome"),
        }
        for a in attacks
    ]
    entity_type = (summary.get("target_entity_type")
                   or (result.get("definition") or {}).get("entity_type"))
    if entity_type == "minecraft:zombie":
        overlap = summary.get("zombie_attack_box_overlap_ticks")
        if overlap is None:
            if ticks and all("zombie_in_attack_range" in r for r in ticks):
                overlap = sum(bool(r["zombie_in_attack_range"]) for r in ticks)
            else:
                overlap = INSUFFICIENT
        if ticks and all("cooldown" in r and "target_health" in r for r in ticks):
            cd_dists = [r["distance"] for r in ticks
                        if r["target_health"] > 0 and r["cooldown"] < 1.0 - 1e-9]
            if cd_dists:
                ordered_cd = sorted(cd_dists)
                p10_cd = ordered_cd[max(0, math.ceil(len(ordered_cd) * .10) - 1)]
                cd_dist_stats = {
                    "count": len(ordered_cd),
                    "min": ordered_cd[0],
                    "p10": p10_cd,
                    "p50": distribution(ordered_cd)["p50"],
                }
            else:
                cd_dist_stats = {"count": 0, "min": INSUFFICIENT, "p10": INSUFFICIENT, "p50": INSUFFICIENT}
        else:
            cd_dist_stats = INSUFFICIENT
    else:
        overlap = INSUFFICIENT
        cd_dist_stats = INSUFFICIENT

    lags = [r["client_position_lag_blocks"] for r in ticks
            if r.get("client_position_lag_blocks") is not None]
    if lags:
        lag_stats = {
            "count": len(lags),
            "mean": sum(lags) / len(lags),
            "p50": distribution(lags)["p50"],
            "max": max(lags),
        }
    else:
        lag_stats = INSUFFICIENT

    first_hit_to_kill = (
        kill_tick - first_physical_hit
        if first_physical_hit is not None and kill_tick is not None
        else INSUFFICIENT
    )
    if ticks and all("position" in r for r in ticks):
        traveled = sum(
            math.hypot(b["position"][0] - a["position"][0],
                       b["position"][2] - a["position"][2])
            for a, b in zip(ticks, ticks[1:])
        )
    else:
        traveled = INSUFFICIENT
    if ticks and all("sprinting" in r for r in ticks):
        sprint_ratio = sum(bool(r["sprinting"]) for r in ticks) / len(ticks)
    else:
        sprint_ratio = INSUFFICIENT

    frame_quality = _frame_motion_and_destination_metrics(result.get("frames", ()))
    summary.update(
        lifecycle_passed=bool(summary.get("terminal") and summary.get("within_deadline")
                              and summary.get("sources_released")),
        first_hit_tick=first_confirmed,
        first_physical_hit_tick=first_physical_hit,
        first_hit_to_kill_ticks=first_hit_to_kill,
        hits=len(result["hits"]), attacks=len(attacks),
        under_cooldown_attacks=under_cooldown_attacks,
        attack_details=attack_details,
        hotbar_switches=summary.get("hotbar_switches", INSUFFICIENT),
        robot_hits_taken=summary.get("robot_hits_taken", INSUFFICIENT),
        robot_died=summary.get("robot_died", INSUFFICIENT),
        zombie_attack_box_overlap_ticks=overlap,
        under_cooldown_zombie_distance=cd_dist_stats,
        client_position_lag_blocks=lag_stats,
        robot_distance_traveled=traveled,
        sprint_tick_ratio=sprint_ratio,
        misses=sum(a["outcome"] == "miss" for a in attacks),
        invulnerable_attacks=sum(a["outcome"] == "invulnerable" for a in attacks),
        attack_arbitration_rejections=len(result["attack_arbitration_rejections"]),
        pursuit_pause_total_ticks=total, pursuit_pause_longest_ticks=longest,
        reapproach_events=excursions,
        reapproach_ticks=distribution([r["ticks"] for r in excursions]),
        reapproach_unfinished_since_tick=left_at,
        cooldown_spacing={"samples": len(distances),
                          "mean": sum(distances) / len(distances) if distances else None,
                          "max": max(distances) if distances else None,
                          "intervals": intervals},
        input_starvation_ticks=starved,
        navigation_starvation_frames=sum(row['omitted'] for row in result.get('navigation_submissions', ())),
        strike_yield_frames=summary['report'].get('strike_yield_frames', 0),
        first_enter_attack_range_tick=entered,
        first_attack_tick=first_attack,
        enter_range_to_first_attack_ticks=(None if entered is None or first_attack is None
                                           else first_attack - entered),
        ready_to_attack_latency_ticks=_ready_to_attack_latencies(result),
        knockback_landings=_knockback_landings(result),
        **frame_quality,
    )
    return summary


def write_json(path, value):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(value, ensure_ascii=False, sort_keys=True, indent=2,
                               allow_nan=False) + "\n", encoding="utf-8", newline="\n")


def run_one(name):
    result = run_scenario(name)
    result["metrics"] = metrics(result)
    return result


def write_summary(directory, summaries):
    write_json(directory / "summary.json", summaries)
    if not summaries:
        return
    with (directory / "summary.csv").open("w", encoding="utf-8", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=list(summaries[0]), lineterminator="\n")
        writer.writeheader()
        for row in summaries:
            writer.writerow({key: json.dumps(value, ensure_ascii=False, sort_keys=True)
                             if isinstance(value, (dict, list)) else value
                             for key, value in row.items()})


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scenarios", nargs="+", default=["all"],
                        help="space or comma separated scenario names, or all")
    parser.add_argument("--workers", type=int, default=1)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--measure", action="store_true", help="serial timing pass only")
    parser.add_argument("--verify-determinism", action="store_true",
                        help="repeat each scenario and compare every field")
    args = parser.parse_args(argv)
    names = [n for item in args.scenarios for n in item.split(",")]
    if names == ["all"]:
        names = list(SCENARIOS)
    elif names == ["duel"]:
        names = list(DUEL_SCENARIOS)
    elif names == ["everything"]:
        names = list(ALL_SCENARIOS)
    if not names or any(n not in ALL_SCENARIOS for n in names) or len(set(names)) != len(names):
        parser.error("select unique known scenarios: " + ", ".join(ALL_SCENARIOS))
    if not 1 <= args.workers <= 8:
        parser.error("workers must be between 1 and 8")
    if args.measure and (args.workers != 1 or args.verify_determinism):
        parser.error("timing requires workers=1 and a separate determinism pass")
    args.output.mkdir(parents=True, exist_ok=True)
    write_json(args.output / "scenarios.json", [scenario_definition(n) for n in names])
    if args.measure:
        timings = {}
        for name in names:
            result = run_scenario(name, measure=True)
            write_json(args.output / (name + ".json"), result)
            samples = [r["driver_preparation_and_bookkeeping_ns"] for r in result["timings_ns"]]
            timings[name] = {"frames": result["timings_ns"],
                             "ns": distribution(samples),
                             "exception": result.get("exception"),
                             "definition": result["timing_definition"]}
            print(name + ": timing complete", flush=True)
        write_json(args.output / "timings.json", timings)
        return 0
    summaries, comparisons = [], []
    pool = ProcessPoolExecutor(max_workers=args.workers) if args.workers > 1 else None
    try:
        # A driver exception belongs to its scenario; finish every selected case.
        for offset in range(0, len(names), args.workers):
            batch = names[offset:offset + args.workers]
            results = list(pool.map(run_one, batch)) if pool else [run_one(n) for n in batch]
            for name, result in zip(batch, results):
                write_json(args.output / (name + ".json"), result)
                summaries.append({"scenario": name, **result["metrics"]})
                if args.verify_determinism:
                    repeated = run_one(name)
                    equal = repeated == result
                    comparisons.append({"scenario": name, "all_fields_equal": equal})
                    write_json(args.output / "determinism.json", comparisons)
                    if not equal:
                        write_json(args.output / (name + "-repeat.json"), repeated)
                        print(name + ": deterministic comparison failed", flush=True)
                print(name + ": " + result["metrics"].get("reason", result["metrics"]["report"]["reason"]), flush=True)
    finally:
        if pool:
            pool.shutdown(wait=True, cancel_futures=True)
    write_summary(args.output, summaries)
    if comparisons:
        write_json(args.output / "determinism.json", comparisons)
    return 3 if any(not row["all_fields_equal"] for row in comparisons) else 0


if __name__ == "__main__":
    raise SystemExit(main())
