"""Summarize T263 corridor evidence without estimating unobserved ticks.

The first health decrease in client observations anchors movement metrics.
Fixture server ticks are retained as separate fixture evidence.
"""
from __future__ import annotations

import argparse
from collections import defaultdict
from copy import deepcopy
import json
import math
from pathlib import Path


INSUFFICIENT = "证据不足"
ABSENT = "未发生"
VARIANTS = ("nav_keeps", "current")


def _integer(value):
    return type(value) is int


def _number(value):
    return type(value) in (int, float) and math.isfinite(value)


def _jsonl(path):
    if not path.is_file():
        return []
    return [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines()
            if line.strip()]


def _ticks(rows):
    """Retain latest state and all transitions, preserving confirmed input."""
    result = {}
    for original in rows:
        tick = original.get("tick")
        if not _integer(tick):
            continue
        row = deepcopy(original)
        previous = result.get(tick)
        if previous is not None:
            row["transitions"] = previous.get("transitions", []) + row.get("transitions", [])
            if not row.get("detection") and previous.get("detection"):
                row["detection"] = previous["detection"]
            if previous.get("application_known") and not row.get("application_known"):
                for key in ("application_known", "movement", "look", "input_sample"):
                    if key in previous:
                        row[key] = previous[key]
        result[tick] = row
    return dict(sorted(result.items()))


def _continuous(rows, start, end):
    return (_integer(start) and _integer(end) and end >= start
            and all(tick in rows for tick in range(start, end + 1)))


def _first(rows, start, predicate, required):
    """A first event requires evidence for every preceding movement tick."""
    if not _integer(start) or not rows:
        return INSUFFICIENT
    for tick in range(start, max(rows) + 1):
        row = rows.get(tick)
        if row is None or not required(row):
            return INSUFFICIENT
        if predicate(row):
            return tick
    return INSUFFICIENT


def _velocity_known(row):
    velocity = row.get("velocity")
    return isinstance(velocity, dict) and all(_number(velocity.get(axis)) for axis in ("x", "z"))


def _movement_known(row):
    return row.get("application_known") is True and isinstance(row.get("movement"), dict)


def _moving(row):
    return any(row["movement"].get(key, 0) for key in ("forward", "strafe", "jump", "sneak", "sprint"))


def _landing(rows, anchor):
    if not _integer(anchor):
        return INSUFFICIENT
    airborne = _first(rows, anchor, lambda row: row["on_ground"] is False,
                      lambda row: type(row.get("on_ground")) is bool)
    if not _integer(airborne):
        return INSUFFICIENT
    return _first(rows, airborne + 1, lambda row: row["on_ground"] is True,
                  lambda row: type(row.get("on_ground")) is bool)


def _window(rows, anchor):
    if not _integer(anchor):
        return INSUFFICIENT
    keys = ("server_tick", "client_world_tick", "position", "velocity", "on_ground",
            "health", "movement", "look", "application_known", "owner",
            "navigation_state", "navigation_reason", "detection", "recovery_state")
    result = []
    for tick in range(anchor - 2, anchor + 41):
        source = rows.get(tick)
        row = dict(tick=tick, relative_tick=tick - anchor,
                   evidence=source.get("evidence_source", "observed") if source is not None else INSUFFICIENT)
        row.update({key: source.get(key, INSUFFICIENT) if source else INSUFFICIENT for key in keys})
        if source is not None and isinstance(source.get("movement_look"), dict):
            row["look"] = source["movement_look"]
        result.append(row)
    return result


def _relative(rows, anchor, end, arrived):
    landing = _landing(rows, anchor)
    forward = _first(rows, landing, lambda row: row["movement"].get("forward", 0) > 0,
                     _movement_known)
    speed_tick = _first(rows, anchor + 1 if _integer(anchor) else anchor,
                        lambda row: row["velocity"]["x"] >= .1, _velocity_known)
    pause = INSUFFICIENT
    if (arrived and _continuous(rows, anchor, end)
            and all(_velocity_known(rows[tick]) and type(rows[tick].get("on_ground")) is bool
                    for tick in range(anchor + 1, end + 1))):
        pause = sum(rows[tick]["on_ground"] and
                    math.hypot(rows[tick]["velocity"]["x"], rows[tick]["velocity"]["z"]) <= .03
                    for tick in range(anchor + 1, end + 1))
    return dict(anchor_tick=anchor,
                to_landing_ticks=landing - anchor if _integer(landing) else INSUFFICIENT,
                landing_tick=landing,
                first_forward_after_landing_tick=forward,
                to_target_speed_ticks=speed_tick - anchor if _integer(speed_tick) else INSUFFICIENT,
                target_speed_tick=speed_tick, pause_ticks=pause,
                window=_window(rows, anchor))


def _health_hit(rows, end):
    """Use observed health, skipping physics-only rows that have no health."""
    observed = [(tick, row["health"]) for tick, row in rows.items()
                if _number(row.get("health"))]
    final_health = rows.get(end, {}).get("health")
    for (_, previous), (tick, health) in zip(observed, observed[1:]):
        if health < previous:
            return tick, previous - final_health if _number(final_health) else INSUFFICIENT
    if len(observed) >= 2:
        complete = (_continuous(rows, min(rows), max(rows))
                    and all(_number(row.get("health")) for row in rows.values()))
        loss = observed[0][1] - final_health if _number(final_health) else INSUFFICIENT
        return ABSENT if complete else INSUFFICIENT, loss
    return INSUFFICIENT, INSUFFICIENT


def _horizontal_speed(rows, tick):
    if not _integer(tick) or tick not in rows or not _velocity_known(rows[tick]):
        return INSUFFICIENT
    velocity = rows[tick]["velocity"]
    return math.hypot(velocity["x"], velocity["z"])


def _post_hit_metrics(rows, anchor, landing):
    first_forward = _first(rows, anchor + 1 if _integer(anchor) else anchor,
                           lambda row: row["movement"].get("forward", 0) > 0, _movement_known)
    released = _first(rows, anchor + 1 if _integer(anchor) else anchor,
                      lambda row: row["movement"].get("forward", 0) <= 0, _movement_known)
    forward = _first(rows, released + 1 if _integer(released) else released,
                     lambda row: row["movement"].get("forward", 0) > 0, _movement_known)
    idle, distance, sprint = INSUFFICIENT, INSUFFICIENT, INSUFFICIENT
    if _integer(anchor) and _integer(forward):
        if (_continuous(rows, anchor + 1, forward)
                and all(_movement_known(rows[tick]) for tick in range(anchor + 1, forward))):
            idle = sum(not _moving(rows[tick]) for tick in range(anchor + 1, forward))
        if _continuous(rows, anchor, forward):
            positions = [rows[tick].get("position") for tick in range(anchor, forward)]
            if all(isinstance(position, dict) and _number(position.get("x")) for position in positions):
                distance = positions[0]["x"] - min(position["x"] for position in positions)
        window = [rows.get(tick) for tick in range(forward, forward + 11)]
        if any(row is not None and _movement_known(row) and row["movement"].get("sprint") for row in window):
            sprint = True
        elif all(row is not None and _movement_known(row) for row in window):
            sprint = False
    return dict(first_forward_after_hit_tick=first_forward, resumed_forward_tick=forward, no_input_ticks=idle,
                knockback_distance=distance, sprint_after_forward=sprint,
                landing_horizontal_speed=_horizontal_speed(rows, landing),
                forward_horizontal_speed=_horizontal_speed(rows, forward))


def _transition_name(item):
    return item.get("kind", item.get("event", item.get("stage"))) if isinstance(item, dict) else item


def _recovery(rows, trace):
    starts, returns, navigation_starts = [], [], []
    for tick, row in rows.items():
        names = [_transition_name(item) for item in row.get("transitions", [])]
        for name, values in (("recovery_started", starts), ("recovery_returned", returns),
                             ("navigation_started", navigation_starts)):
            if name in names:
                values.append(tick)
    cycles = []
    for start in starts:
        returned = next((tick for tick in returns if tick >= start), INSUFFICIENT)
        restarted = next((tick for tick in navigation_starts
                          if _integer(returned) and tick >= returned), INSUFFICIENT)
        first_move = _first(rows, restarted, lambda row: row.get("owner") == "navigation" and _moving(row),
                            _movement_known)
        submissions = [row["submitted_tick"] for row in trace
                       if _integer(returned) and _integer(row.get("submitted_tick"))
                       and row["submitted_tick"] >= returned
                       and row.get("submitted_owner") == "navigation"
                       and isinstance(row.get("submitted_action"), dict)
                       and isinstance(row["submitted_action"].get("movement"), dict)
                       and any(row["submitted_action"]["movement"].get(key, 0)
                               for key in ("forward", "strafe", "jump", "sneak", "sprint"))]
        cycles.append(dict(start_tick=start, return_tick=returned,
                           new_navigation_start_tick=restarted,
                           first_new_navigation_submission_tick=min(submissions) if submissions else INSUFFICIENT,
                           first_new_navigation_movement_tick=first_move))
    return cycles


def summarize_trial(trial, trace):
    rows = _ticks(trace)
    start, end = trial.get("start_tick"), trial.get("end_tick")
    arrived = trial.get("state") == "complete"
    hits = [event for event in trial.get("fixture_events", [])
            if event.get("event") == "damage_allowed"]
    hit_server = hits[0].get("hit_tick", hits[0].get("server_tick")) if hits else INSUFFICIENT
    if not _integer(hit_server):
        hit_server = INSUFFICIENT
    vanished = [event for event in trial.get("fixture_events", []) if event.get("event") == "vanished"]
    vanish_server = (vanished[0].get("vanish_tick", vanished[0].get("server_tick"))
                     if vanished else INSUFFICIENT)
    hit_movement, health_loss = _health_hit(rows, end)
    detections = [row for row in rows.values()
                  if isinstance(row.get("detection"), dict) and row["detection"].get("event")]
    detected = detections[0] if detections else None
    detection_tick = detected["tick"] if detected else INSUFFICIENT
    first_detection = (dict(tick=detection_tick, on_ground=detected.get("on_ground", INSUFFICIENT),
                            velocity=detected.get("velocity", INSUFFICIENT), event=detected["detection"]["event"])
                       if detected else INSUFFICIENT)
    relative = _relative(rows, hit_movement, end, arrived)
    cycles = _recovery(rows, trace)
    no_recovery = ABSENT if _continuous(rows, start, end) else INSUFFICIENT
    result = {key: trial.get(key, INSUFFICIENT) for key in ("trial_id", "variant", "ai_seed", "state", "reason")}
    result.update(arrived=arrived, start_tick=start, end_tick=end,
                  total_ticks=end - start if arrived and _integer(start) and _integer(end) else INSUFFICIENT,
                  observed_elapsed_ticks=end - start if _integer(start) and _integer(end) else INSUFFICIENT,
                  hit_server_tick=hit_server, vanish_server_tick=vanish_server,
                  hit_observation_tick=hit_movement, hit_movement_tick=hit_movement,
                  hit_tick_alignment="client_health_decrease" if _integer(hit_movement) else INSUFFICIENT,
                  first_detection=first_detection,
                  hit_to_landing_ticks=relative["to_landing_ticks"],
                  landing_tick=relative["landing_tick"],
                  first_forward_after_landing_tick=relative["first_forward_after_landing_tick"],
                  hit_to_target_speed_ticks=relative["to_target_speed_ticks"],
                  pause_ticks=relative["pause_ticks"],
                  recovery_start_tick=cycles[0]["start_tick"] if cycles else no_recovery,
                  recovery_return_tick=cycles[0]["return_tick"] if cycles else no_recovery,
                  first_new_navigation_submission_tick=cycles[0]["first_new_navigation_submission_tick"] if cycles else no_recovery,
                  first_new_navigation_movement_tick=cycles[0]["first_new_navigation_movement_tick"] if cycles else no_recovery,
                  recovery_cycles=cycles, health_loss_points=health_loss,
                  hit_window=relative["window"],
                  detection_relative=_relative(rows, detection_tick, end, arrived),
                  fixture_events=trial.get("fixture_events", []),
                  recorded_ticks=len(rows),
                  missing_movement_ticks=([tick for tick in range(start, end + 1) if tick not in rows]
                                          if _integer(start) and _integer(end) else INSUFFICIENT))
    result.update(_post_hit_metrics(rows, hit_movement, relative["landing_tick"]))
    return result


def _display(value):
    if value is None:
        return INSUFFICIENT
    if value is True:
        return "是"
    if value is False:
        return "否"
    if isinstance(value, (dict, list)):
        return json.dumps(value, ensure_ascii=False, separators=(",", ":"))
    return str(value).replace("|", "\\|").replace("\n", " ")


def _table(headers, rows):
    lines = ["| " + " | ".join(headers) + " |", "| " + " | ".join("---" for _ in headers) + " |"]
    lines.extend("| " + " | ".join(_display(value) for value in row) + " |" for row in rows)
    return "\n".join(lines)


def _markdown(summary):
    lines = ["# T263 长廊受击对照", "",
             "受击窗口以客户端正式观察中生命首次下降的 tick 为命中观察 tick；服务端命中和消失 tick 仅作夹具证据。缺失帧和未知实际输入标为证据不足。", "",
             "总时长是到达 tick 减开始 tick；停顿计数区间为（命中观察 tick，到达 tick]，按唯一 movement tick 计数。朝目标速度使用 +x 分量。掉血为首次下降前生命减结束生命。", "",
             "恢复前进取命中后松开前进键再按下的首个生效帧；无输入计数区间为（命中观察 tick，恢复前进 tick），只计 forward、strafe、jump、sneak、sprint 全松的帧。击退距离为命中位置 x 减该区间及命中帧的最小 x。水平速度为 hypot(vx,vz)；疾跑窗口含恢复前进帧及之后 10 tick。", "",
             "## 按种子并排", ""]
    metrics = (("到达", "arrived"), ("原因", "reason"), ("总 tick", "total_ticks"),
               ("命中观察 tick", "hit_observation_tick"), ("命中→落地", "hit_to_landing_ticks"),
               ("落地首个前进 tick", "first_forward_after_landing_tick"),
               ("命中→目标速度≥0.1", "hit_to_target_speed_ticks"), ("停顿 tick", "pause_ticks"),
               ("恢复开始 tick", "recovery_start_tick"), ("交还 tick", "recovery_return_tick"),
               ("新导航首提交 tick", "first_new_navigation_submission_tick"),
               ("新导航首生效 tick", "first_new_navigation_movement_tick"), ("掉血", "health_loss_points"),
               ("命中后首个前进 tick", "first_forward_after_hit_tick"), ("恢复前进 tick", "resumed_forward_tick"),
               ("无输入 tick", "no_input_ticks"), ("击退距离", "knockback_distance"),
               ("恢复前进后疾跑", "sprint_after_forward"), ("落地水平速度", "landing_horizontal_speed"),
               ("恢复前进水平速度", "forward_horizontal_speed"))
    comparisons = []
    for group in summary["comparison"]:
        for label, key in metrics:
            comparisons.append([group["ai_seed"], label,
                                *[([row[key] for row in group["variants"].get(variant, [])]
                                   if len(group["variants"].get(variant, [])) != 1
                                   else group["variants"][variant][0][key])
                                  if group["variants"].get(variant) else INSUFFICIENT for variant in VARIANTS]])
    lines.extend([_table(["AI 种子", "指标", *VARIANTS], comparisons), ""])
    for row in summary["trials"]:
        lines.extend([f"## {row['variant']} / {row['ai_seed']} / {row['trial_id']}", "",
                      _table(["指标", "值"], [[label, row[key]] for label, key in metrics] + [
                          ["服务端命中 tick", row["hit_server_tick"]], ["服务端消失 tick", row["vanish_server_tick"]],
                          ["首检帧", row["first_detection"]],
                          ["全部恢复周期", row["recovery_cycles"]], ["缺失 movement tick", row["missing_movement_ticks"]]]), "",
                      "### 命中前 2 tick 至命中后 40 tick", ""])
        windows = [("命中窗口", row["hit_window"])]
        if row["hit_window"] == INSUFFICIENT:
            lines.extend([INSUFFICIENT, "",
                          "### 首检帧前 2 tick 至首检帧后 40 tick（客户端诊断）", "",
                          "本节以首个检测事件所在帧为基准，时间轴独立于服务端命中 tick。", "",
                          _table(["诊断指标", "值"], [[key, value] for key, value in row["detection_relative"].items() if key != "window"]), ""])
            windows = [("首检帧窗口", row["detection_relative"]["window"])]
        for _, window in windows:
            if not isinstance(window, list):
                lines.extend([INSUFFICIENT, ""])
                continue
            lines.extend([_table(["tick", "相对 tick", "位置", "速度", "着地", "生命", "按键", "视角", "归属", "导航状态", "导航原因", "恢复状态", "输入证据", "帧证据"],
                                  [[item["tick"], item["relative_tick"], item["position"], item["velocity"],
                                    item["on_ground"], item["health"], item["movement"], item["look"], item["owner"],
                                    item["navigation_state"], item["navigation_reason"], item["recovery_state"],
                                    "confirmed" if item["application_known"] is True else INSUFFICIENT, item["evidence"]]
                                   for item in window]), ""])
        lines.extend(["### 夹具服务端时间轴", "", _table(["事件", "原始字段"],
                      [[event.get("event", INSUFFICIENT), event] for event in row["fixture_events"]]), ""])
    return "\n".join(lines)


def enrich_physics_trace(trace, physics, trials):
    """Fill missing movement ticks using native input timestamps as identity.

    The diagnostics counter and the input-ledger counter are independent. Every
    exact timestamp match must establish the same offset. Request identities
    supply owner and navigation diagnostics only when a recorded submission
    exists; health and server time are never inferred.
    """
    samples = defaultdict(set)
    requests = {}
    for row in trace:
        sample = row.get("input_sample")
        if (isinstance(sample, dict) and _integer(sample.get("sampled_at_jvm_ns"))
                and _integer(sample.get("movement_tick_id"))):
            samples[sample["sampled_at_jvm_ns"]].add(sample["movement_tick_id"])
        action = row.get("submitted_action")
        if isinstance(action, dict) and _integer(action.get("request_sequence_id")):
            key = (action.get("episode_id", row.get("episode_id")), action["request_sequence_id"])
            requests[key] = {name: row.get("submitted_" + name)
                             for name in ("owner", "navigation_state", "navigation_reason")}
    offsets, matches = set(), 0
    for row in physics:
        stamp, tick = row.get("sampled_at_jvm_ns"), row.get("movement_tick_id")
        if stamp not in samples or not _integer(tick):
            continue
        offsets.update(sample_tick - tick for sample_tick in samples[stamp])
        matches += 1
    metadata = dict(timestamp_matches=matches, physics_rows=len(physics), added_ticks=0, filled_input_samples=0)
    if len(offsets) != 1:
        metadata["status"] = "inconsistent_movement_tick_mapping" if offsets else "no_exact_timestamp_mapping"
        return deepcopy(trace), metadata
    offset = next(iter(offsets))
    metadata.update(status="aligned", movement_tick_offset=offset)
    result = deepcopy(trace)
    existing = {(row.get("trial_id"), row.get("variant"), row.get("tick")) for row in trace}
    observed_by_tick = defaultdict(list)
    for item in result:
        observed_by_tick[item.get("tick")].append(item)
    for row in physics:
        tick = row.get("movement_tick_id")
        if not _integer(tick):
            continue
        tick += offset
        post, actual = row.get("post_state"), row.get("actual_input")
        if not isinstance(post, dict) or not isinstance(actual, dict):
            continue
        for observed in observed_by_tick.get(tick, []):
            observed["movement_look"] = dict(yaw=row.get("movement_yaw"), pitch=row.get("movement_pitch"))
            if observed.get("application_known") is not True:
                observed.update(movement=deepcopy(actual), application_known=True,
                                input_evidence_source="physics_tick")
                metadata["filled_input_samples"] += 1
        for trial in trials:
            start, end = trial.get("start_tick"), trial.get("end_tick")
            key = (trial.get("trial_id"), trial.get("variant"), tick)
            if (not _integer(start) or not _integer(end) or not start <= tick <= end or key in existing):
                continue
            identity = (row.get("episode_id"), row.get("request_sequence_id"))
            submission = requests.get(identity, {})
            result.append(dict(trial_id=trial.get("trial_id"), variant=trial.get("variant"),
                               ai_seed=trial.get("ai_seed"), tick=tick, server_tick=None,
                               client_world_tick=None, episode_id=row.get("episode_id"),
                               position=post.get("position"), velocity=post.get("velocity"),
                               on_ground=post.get("on_ground"), health=None,
                               movement=actual, application_known=True,
                               look=dict(yaw=row.get("movement_yaw"), pitch=row.get("movement_pitch")),
                               post_look=dict(yaw=post.get("yaw"), pitch=post.get("pitch")),
                               owner=submission.get("owner"),
                               navigation_state=submission.get("navigation_state"),
                               navigation_reason=submission.get("navigation_reason"),
                               recovery_state=None, detection=None, transitions=[],
                               evidence_source="physics_tick", physics_movement_tick_id=row["movement_tick_id"],
                               sampled_at_jvm_ns=row.get("sampled_at_jvm_ns"),
                               request_sequence_id=row.get("request_sequence_id")))
            existing.add(key)
            metadata["added_ticks"] += 1
    result.sort(key=lambda row: row.get("tick") if _integer(row.get("tick")) else -1)
    return result, metadata


def summarize_directory(directory, *, write_outputs=True):
    directory = Path(directory)
    trials = []
    for trial_path in sorted(directory.rglob("t263-trials.jsonl")):
        traces = _jsonl(trial_path.with_name("t263-trace.jsonl"))
        run_trials = _jsonl(trial_path)
        physics = [row for path in sorted((trial_path.parent / "physics-tick-events").glob("segment-*.jsonl"))
                   for row in _jsonl(path)]
        traces, enrichment = enrich_physics_trace(traces, physics, run_trials)
        if physics and write_outputs:
            trial_path.with_name("t263-enriched-trace.jsonl").write_text(
                "".join(json.dumps(row, ensure_ascii=False, separators=(",", ":")) + "\n" for row in traces),
                encoding="utf-8", newline="\n")
        for trial in run_trials:
            trace = [row for row in traces if row.get("trial_id") == trial.get("trial_id")
                     and row.get("variant") == trial.get("variant")]
            result = summarize_trial(trial, trace)
            result["run_directory"] = str(trial_path.parent)
            result["physics_enrichment"] = enrichment
            trials.append(result)
    grouped = defaultdict(lambda: defaultdict(list))
    for trial in trials:
        grouped[trial["ai_seed"]][trial["variant"]].append(trial)
    result = dict(schema_version="mc2p.t263-summary.v1", trials=trials,
                  comparison=[dict(ai_seed=seed, variants=dict(variants))
                              for seed, variants in sorted(grouped.items(), key=lambda item: str(item[0]))])
    if write_outputs:
        (directory / "t263-summary.json").write_text(json.dumps(result, ensure_ascii=False, indent=2) + "\n",
                                                     encoding="utf-8", newline="\n")
        (directory / "t263-summary.md").write_text(_markdown(result), encoding="utf-8", newline="\n")
    return result


def summarize_run(directory):
    """Worker entry point after the native segmented writers are closed."""
    return summarize_directory(directory)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    args = parser.parse_args(argv)
    result = summarize_directory(args.directory)
    print(f"T263: {len(result['trials'])} trials -> {args.directory / 't263-summary.md'}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
