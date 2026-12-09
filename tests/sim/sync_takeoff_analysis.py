"""Read-only comparison of historical T113 off/on evidence.

The enabled labels classify saved experiments; they never select live behavior.
"""
from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path
import re
from collections import defaultdict
from contextlib import redirect_stdout
import hashlib
import importlib.util
import shutil
import math

from tests.sim.sync_takeoff_probe import approach_metrics, read_jsonl, write_json, percentiles, solve_identity_key


NORMALIZATION = {
    "excluded_trace_keys": ["motion_solve_timing", "recorded_monotonic_ns"],
    "random_identifiers": "Canonicalize full 32/64 hex tokens by first occurrence in each trace; retain equality and ordering.",
    "compared": "All remaining trace fields, including sampled/applied input, body, route/action, reasons, driver/session, actual encoded windows/defaults, input ledger, arbitration and verification facts.",
    "metrics": ["outcome", "reason", "ticks", "damage", "violations", "verification_complete", "verdict"],
}


def collapse_checks(solves):
    """One production work identity is one check, including recursive prefix replay.

    The outer revalidation immediately returns its recursive prepared call.
    Its release counters are zero; the inner row owns those calls. Keep the
    outer timing/result, and sum the disjoint release counters.
    """
    groups = defaultdict(list)
    for index, solve in enumerate(solves):
        identity = solve.get("identity")
        key = ("sync", index) if identity is None else ("worker", json.dumps(identity, sort_keys=True))
        groups[key].append((index, solve))
    result = []
    for items in groups.values():
        outer_index, outer = max(items, key=lambda item: (item[1]["elapsed_ns"], item[1].get("completed_monotonic_ns", 0)))
        result.append({**outer, "source_rows": [index for index, _ in items],
                       "recursive_rows_collapsed": len(items) - 1,
                       "release_proof_calls": sum(row["release_proof_calls"] for _, row in items),
                       "release_elapsed_ns": sum(row["release_elapsed_ns"] for _, row in items)})
    return result


def enrich_approaches(trace, checks, solves, routes, notifications, jobs):
    base_segments = approach_metrics(trace, checks, solves, routes)
    segments = []
    for base in base_segments:
        departures = [row["movement_tick"] for before, row in zip(trace, trace[1:])
                      if before["on_ground"] and not row["on_ground"]
                      and row.get("route_id") == base["route_id"]
                      and (row.get("applied_verified_decision") or {}).get("action_index", row.get("action_index")) == base["action_index"]]
        if len(departures) <= 1:
            segments.append({**base, "attempt_number": 1, "attempt_lower_tick": None})
            continue
        for attempt, departure in enumerate(departures, start=1):
            previous_departure = departures[attempt - 2] if attempt > 1 else None
            lower = (next((r["movement_tick"] for r in trace if previous_departure is not None
                           and previous_departure < r["movement_tick"] < departure and r["on_ground"]), None))
            subset = [r for r in trace if r["movement_tick"] <= departure
                      and (lower is None or r["movement_tick"] >= lower - 1)]
            subset_checks = [c for c in checks if c["movement_tick"] < departure
                             and (lower is None or c["movement_tick"] >= lower)]
            candidates = approach_metrics(subset, subset_checks, solves, routes)
            item = next(r for r in candidates if r["route_id"] == base["route_id"]
                        and r["action_index"] == base["action_index"])
            item.update(attempt_number=attempt, attempt_lower_tick=lower)
            if lower is not None:
                item.update(approach_start_tick=lower, previous_landing_tick=lower,
                            landing_to_takeoff_ticks=departure - lower)
                item["ground_stop_ticks"] = [t for t in item["ground_stop_ticks"] if t >= lower]
            segments.append(item)
    markers = sorted([(r["recorded_monotonic_ns"], r["movement_tick"]) for r in trace
                      if r.get("recorded_monotonic_ns") is not None] +
                     [(r["monotonic_ns"], r["movement_tick"]) for r in notifications])
    events = [event for row in trace for event in row.get("motion_solve_timing", ())]
    received = {event["identity"]: event for event in events if event.get("event") == "receiver_observed_result"}
    processed = {event["identity"]: event for event in events if event.get("event") == "coordinator_processed_result"}
    def bounds(completed_ns):
        lower = max((marker for marker in markers if marker[0] <= completed_ns), default=None)
        upper = min((marker for marker in markers if marker[0] >= completed_ns), default=None)
        return [None if lower is None else lower[1], None if upper is None else upper[1]]
    for segment in segments:
        route, index = segment["route_id"], segment["action_index"]
        own = [s for s in solves if ((s.get("identity") or {}).get("subject_id") == f"{route}/action-{index}"
               or (s.get("identity") is None and s.get("route_id") == route and s.get("action_index") == index))]
        takeoff = segment["takeoff_tick"]
        departure_ns = next((r.get("recorded_monotonic_ns") for r in trace
                             if r["movement_tick"] == takeoff), None)
        lower_ns = next((r.get("recorded_monotonic_ns") for r in trace
                         if r["movement_tick"] == segment.get("attempt_lower_tick")), None)
        if departure_ns is not None:
            own = [s for s in own if s.get("completed_monotonic_ns", 0) <= departure_ns]
        elif takeoff is not None:
            own = [s for s in own if s["anchor_tick"] < takeoff]
        if lower_ns is not None:
            own = [s for s in own if s.get("completed_monotonic_ns", 0) >= lower_ns]
        solved = [s for s in own if s["status"] == "solved"]
        first = min(solved, key=lambda s: s.get("completed_monotonic_ns", 0), default=None)
        if first is not None and first.get("identity") is None:
            bound = [first["anchor_tick"], first["anchor_tick"]]
            visible = None
            basis = "actual_anchor_sync"
        elif first is not None:
            bound = bounds(first.get("completed_monotonic_ns", 0))
            visible = received.get(solve_identity_key(first), {}).get("movement_tick")
            basis = "completed_monotonic_ns bounded by actual state markers"
        else:
            bound, visible, basis = [None, None], None, "no_complete_check_passed"
        segment.update(first_check_pass_tick_bound=bound, first_check_pass_visible_tick=visible,
                       first_check_pass_tick=bound[0] if bound[0] == bound[1] else None,
                       first_check_pass_basis=basis, full_checks=len(own),
                       checks_entering_release_proof=sum(s["release_proof_calls"] > 0 for s in own),
                       release_proof_calls_before_takeoff=sum(s["release_proof_calls"] for s in own),
                       accepted_check_timing=percentiles([s["elapsed_ns"] for s in own if s["status"] == "solved"]),
                       rejected_check_timing=percentiles([s["elapsed_ns"] for s in own if s["status"] != "solved"]))
        own_jobs = [job for job in jobs if job.get("accepted", True)
                    and (job.get("identity") or {}).get("subject_id") == f"{route}/action-{index}"
                    and (takeoff is None or job["tick"] < takeoff)
                    and (segment.get("attempt_lower_tick") is None or job["tick"] >= segment["attempt_lower_tick"])]
        full_identities = {solve_identity_key(s) for s in solves if s.get("identity") is not None}
        skipped = []
        for job in own_jobs:
            identity = solve_identity_key({"identity": job["identity"]})
            if identity not in full_identities:
                event = received.get(identity, {})
                skipped.append({"identity": job["identity"], "submitted_tick": job["tick"],
                                "operation": job["operation"], "prefix_ticks": len(job["entry_prefix"]),
                                "receiver_status": event.get("solve_status"),
                                "receiver_visible_tick": event.get("movement_tick"),
                                "worker_elapsed_ns": event.get("worker_elapsed_ns"),
                                "coordinator_reason": processed.get(identity, {}).get("reason")})
        captured_jobs = bool(notifications)
        segment.update(worker_requests=len(own_jobs) if captured_jobs else None,
                       worker_request_count_basis="captured process submissions" if captured_jobs else "inline fixture submissions not captured",
                       worker_requests_without_full_check=skipped)
    return segments


def canonical_trace(trace):
    tokens = {}
    def walk(value):
        if isinstance(value, dict):
            return {k: walk(v) for k, v in value.items() if k not in NORMALIZATION["excluded_trace_keys"]}
        if isinstance(value, list):
            return [walk(v) for v in value]
        if isinstance(value, str):
            def token(match):
                item = match.group()
                if item not in tokens:
                    tokens[item] = f"<id-{len(tokens)}>"
                return tokens[item]
            return re.sub(r"(?<![a-f0-9])(?:[a-f0-9]{64}|[a-f0-9]{32})(?![a-f0-9])", token, value)
        return value
    return walk(trace)


def first_difference(left, right, path=""):
    if type(left) is not type(right):
        return {"path": path, "head": left, "candidate": right}
    if isinstance(left, dict):
        if left.keys() != right.keys():
            return {"path": path, "head_keys": list(left), "candidate_keys": list(right)}
        for key in left:
            found = first_difference(left[key], right[key], path + "/" + key)
            if found is not None:
                return found
    elif isinstance(left, list):
        if len(left) != len(right):
            return {"path": path, "head_length": len(left), "candidate_length": len(right)}
        for index, (a, b) in enumerate(zip(left, right)):
            found = first_difference(a, b, path + f"/{index}")
            if found is not None:
                return found
    elif left != right:
        return {"path": path, "head": left, "candidate": right}
    return None


def compare(head, candidate):
    rows = []
    for metrics_path in sorted(Path(head).glob("*/0/metrics.json")):
        relative = metrics_path.relative_to(head)
        other = Path(candidate) / relative
        if not other.exists():
            rows.append({"sample": str(relative.parent), "equal": False, "missing": True})
            continue
        a = read_jsonl(metrics_path.with_name("trace.jsonl"))
        b = read_jsonl(other.with_name("trace.jsonl"))
        normalized_a, normalized_b = canonical_trace(a), canonical_trace(b)
        difference = first_difference(normalized_a, normalized_b)
        first_tick = None
        for old, new in zip(normalized_a, normalized_b):
            if old != new:
                first_tick = new["movement_tick"]
                difference = first_difference(old, new)
                break
        ma = json.loads(metrics_path.read_text(encoding="utf-8"))
        mb = json.loads(other.read_text(encoding="utf-8"))
        metric_difference = first_difference({k: ma.get(k) for k in NORMALIZATION["metrics"]},
                                             {k: mb.get(k) for k in NORMALIZATION["metrics"]})
        rows.append({"sample": str(relative.parent), "equal": difference is None and metric_difference is None,
                     "head_trace_rows": len(a), "candidate_trace_rows": len(b),
                     "first_difference_tick": first_tick, "difference": difference,
                     "metric_difference": metric_difference})
    return {"normalization": NORMALIZATION, "samples": rows,
            "equal": all(r["equal"] for r in rows), "sample_count": len(rows)}


def official_compare(left, right, output, comparator_path):
    """Use the project owner's comparator unchanged, with exact raw trace copies.

    The probe's list summary is wrapped as ``{courses: [...]}`` because that is
    the comparator's course-level input contract. No behavior value is changed.
    """
    output = Path(output)
    output.mkdir(parents=True, exist_ok=True)
    projections = []
    for label, source in (("left", Path(left)), ("right", Path(right))):
        target = output / label
        target.mkdir(exist_ok=False)
        courses, manifest = [], []
        for path in sorted(source.glob("*/0/metrics.json")):
            relative = path.parent.relative_to(source)
            trace_path = path.with_name("trace.jsonl")
            destination = target / relative / "trace.jsonl"
            destination.parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(trace_path, destination)
            courses.append(json.loads(path.read_text(encoding="utf-8")))
            manifest.append({"sample": str(relative), "trace_source": str(trace_path.resolve()),
                             "trace_sha256": hashlib.sha256(trace_path.read_bytes()).hexdigest(),
                             "metrics_sha256": hashlib.sha256(path.read_bytes()).hexdigest()})
        write_json(target / "summary.json", {"courses": courses})
        write_json(output / f"{label}-projection.json", {"source": str(source.resolve()), "samples": manifest})
        projections.append(target)
    spec = importlib.util.spec_from_file_location("t113_official_comparator", comparator_path)
    comparator = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(comparator)
    with (output / "comparison.log").open("w", encoding="utf-8", newline="\n") as stream:
        with redirect_stdout(stream):
            code = comparator.compare(*projections, output / "comparison.json")
    write_json(output / "comparison-exit.json", {
        "exit_code": code, "comparator_path": str(Path(comparator_path).resolve()),
        "comparator_sha256": hashlib.sha256(Path(comparator_path).read_bytes()).hexdigest(),
        "behavior_normalized": False, "course_wrapper": "summary list wrapped as courses, values unchanged",
        "trace_copied_verbatim": True})
    result = json.loads((output / "comparison.json").read_text(encoding="utf-8"))
    print(json.dumps({"exit_code": code, "behavior": result["behavior"]["status"],
                      "diagnostic": result["diagnostic"]["status"]}))
    return code


def snapshot_manifest(commit, root, archive, output):
    root, archive = Path(root), Path(archive)
    paths = [path for path in root.rglob("*") if path.is_file()
             and "__pycache__" not in path.parts and path.suffix != ".pyc"]
    write_json(Path(output) / "snapshot.json", {
        "commit": commit, "root": str(root.resolve()), "archive": str(archive.resolve()),
        "archive_sha256": hashlib.sha256(archive.read_bytes()).hexdigest(),
        "included_paths": ["mc2p", "tests", "config", "scripts", "tools", "AGENTS.md", "environment.yml", "requirements-craftground.txt"],
        "files": {path.relative_to(root).as_posix(): hashlib.sha256(path.read_bytes()).hexdigest()
                  for path in sorted(paths)}})
    print(json.dumps({"commit": commit, "files": len(paths)}))
    return 0


def csv_file(path, rows):
    if not rows:
        return
    keys = list(dict.fromkeys(key for row in rows for key in row))
    with Path(path).open("w", encoding="utf-8", newline="\n") as stream:
        writer = csv.DictWriter(stream, fieldnames=keys, lineterminator="\n")
        writer.writeheader()
        for row in rows:
            writer.writerow({key: json.dumps(value, ensure_ascii=False) if isinstance(value, (dict, list)) else value
                             for key, value in row.items()})


def collect(root):
    terrains, approaches = [], []
    for path in sorted(Path(root).glob("**/metrics.json")):
        metrics = json.loads(path.read_text(encoding="utf-8"))
        trace = read_jsonl(path.with_name("trace.jsonl"))
        checks = json.loads(path.with_name("checks.json").read_text(encoding="utf-8"))
        solves = collapse_checks(json.loads(path.with_name("solves.json").read_text(encoding="utf-8")))
        metrics["raw_full_checks"] = metrics.get("full_checks")
        metrics["full_checks"] = len(solves)
        metrics["accepted_check_timing"] = percentiles([s["elapsed_ns"] for s in solves if s["status"] == "solved"])
        metrics["rejected_check_timing"] = percentiles([s["elapsed_ns"] for s in solves if s["status"] != "solved"])
        routes = json.loads(path.with_name("routes.json").read_text(encoding="utf-8"))
        notifications = json.loads(path.with_name("tick-notifications.json").read_text(encoding="utf-8"))
        jobs = json.loads(path.with_name("jobs.json").read_text(encoding="utf-8"))
        common = {"sample": str(path.parent.relative_to(root)), "enabled": metrics["enabled"],
                  "process": metrics["process"], "course": metrics["name"],
                  "late": metrics["late"], "repeat": metrics["repeat"]}
        terrains.append({**common, **metrics})
        approaches.extend({**common, **segment} for segment in enrich_approaches(trace, checks, solves, routes, notifications, jobs))
    return terrains, approaches


def markdown_table(headers, rows):
    def cell(value):
        if value is None:
            return "—"
        if isinstance(value, float):
            return f"{value:.3f}"
        if isinstance(value, (dict, list)):
            value = json.dumps(value, ensure_ascii=False, separators=(",", ":"))
        return str(value).replace("|", "\\|").replace("\n", " ")
    return "\n".join(["| " + " | ".join(headers) + " |", "| " + " | ".join("---" for _ in headers) + " |"]
                     + ["| " + " | ".join(cell(value) for value in row) + " |" for row in rows]) + "\n"


def round_details(root, round1_root, output, terrains, approaches):
    """Diagnose actual turns and air boundaries, without changing simulation."""
    root, round1_root, output = Path(root), Path(round1_root), Path(output)
    turn_rows, boundary_rows, comparison_rows, late_rows = [], [], [], []
    first_terrains, first_approaches = collect(round1_root)
    for round_name, source, rows, segments in (("round1", round1_root, first_terrains, first_approaches),
                                               ("round2", root, terrains, approaches)):
        for row in rows:
            if not row["enabled"]:
                continue
            trace = read_jsonl(source / row["sample"] / "trace.jsonl")
            checks = json.loads((source / row["sample"] / "checks.json").read_text(encoding="utf-8"))
            if row["course"] == "lj-gap3-then-turn":
                measured_solves = collapse_checks(json.loads((source / row["sample"] / "solves.json").read_text(encoding="utf-8")))
                target_yaw = next((math.degrees(s["program"][0]["required_movement_yaw_radians"])
                                   for s in measured_solves if s["kind"] == "long_jump" and s.get("program")), None)
                departure = min((s["takeoff_tick"] for s in segments if s["sample"] == row["sample"]
                                 and s["takeoff_tick"] is not None), default=max(r["movement_tick"] for r in trace))
                for previous, state in zip(trace, trace[1:]):
                    if state["movement_tick"] > departure:
                        continue
                    delta = state["movement_tick"] - previous["movement_tick"]
                    vx, _, vz = state["velocity"]
                    heading = None if math.hypot(vx, vz) < 1e-12 else math.degrees(math.atan2(-vx, vz))
                    actual_speed = None if delta <= 0 else 20 * math.hypot(
                        state["position"][0] - previous["position"][0],
                        state["position"][2] - previous["position"][2]) / delta
                    turn_rows.append({"round": round_name, "sample": row["sample"],
                                      "movement_tick": state["movement_tick"], "position": state["position"],
                                      "stored_speed_bps": 20 * math.hypot(vx, vz), "actual_speed_bps": actual_speed,
                                      "yaw_degrees": math.degrees(state["yaw_radians"]),
                                      "velocity_heading_degrees": heading, "executed_air_program_yaw_degrees": target_yaw,
                                      "velocity_error_to_air_degrees": None if heading is None or target_yaw is None else
                                          (heading - target_yaw + 180) % 360 - 180,
                                      "sampled_input": state["sampled_input"], "on_ground": state["on_ground"],
                                      "action_index": state["action_index"], "session_reason": state["session_reason"],
                                      "checks_at_anchor": [c for c in checks if c["movement_tick"] == state["movement_tick"]],
                                      "issued_requests": state.get("issued_movement_v1", [])})
            if row["course"] == "hill-switchback":
                if row["late"] == 89:
                    previous = max((state for state in trace if state["movement_tick"] < 89),
                                   key=lambda state: state["movement_tick"], default=None)
                    following = min((state for state in trace if state["movement_tick"] > 89),
                                    key=lambda state: state["movement_tick"], default=None)
                    client_path = source / row["sample"] / "client-samples.json"
                    client = json.loads(client_path.read_text(encoding="utf-8")) if client_path.exists() else None
                    intended = [item for state in trace for item in state.get("issued_movement_v1", ())
                                if item.get("decision", {}).get("decision_anchor_tick") == 88]
                    route_actions = {route["route_id"]: route["actions"] for route in json.loads(
                        (source / row["sample"] / "routes.json").read_text(encoding="utf-8"))}
                    phases = []
                    for item in intended:
                        decision = item["decision"]
                        actions = route_actions.get(decision["route_id"], ())
                        action = next((a for a in actions if a["index"] == decision["action_index"]), {})
                        phases.append({"request_sequence_id": item["request_sequence_id"],
                                       "action_index": decision["action_index"], "action_kind": action.get("type"),
                                       "verified_command_index": decision["verified_command_index"]})
                    late_rows.append({"round": round_name, "sample": row["sample"],
                                      "previous_observation_tick": None if previous is None else previous["movement_tick"],
                                      "previous_action_kind": None if previous is None else previous["action_kind"],
                                      "previous_action_index": None if previous is None else previous["action_index"],
                                      "previous_on_ground": None if previous is None else previous["on_ground"],
                                      "following_observation_tick": None if following is None else following["movement_tick"],
                                      "following_action_kind": None if following is None else following["action_kind"],
                                      "following_action_index": None if following is None else following["action_index"],
                                      "following_on_ground": None if following is None else following["on_ground"],
                                      "intended_tick89_requests": intended, "intended_tick89_phases": phases,
                                      "tick89_client_samples": None if client is None else
                                          [sample for sample in client["input_samples"] if sample["movement_tick_id"] == 89],
                                      "tick89_command_events": None if client is None else
                                          [event for event in client["command_events"] if event["tick"] == 89],
                                      "nearby_observations": [{key: state.get(key) for key in
                                          ("movement_tick", "on_ground", "action_kind", "action_index", "sampled_input",
                                           "session_reason", "command_event", "applied_verified_decision")}
                                          for state in trace if 87 <= state["movement_tick"] <= 92]})
                for segment in segments:
                    if segment["sample"] != row["sample"] or segment["kind"] != "jump_up":
                        continue
                    landing, departure = segment["previous_landing_tick"], segment["takeoff_tick"]
                    lower = (segment["approach_start_tick"] if landing is None else landing) - 2
                    upper = segment["approach_end_tick"] + 1
                    ticks = [{"movement_tick": state["movement_tick"], "on_ground": state["on_ground"],
                              "action_index": state["action_index"], "session_reason": state["session_reason"],
                              "verified_command_index": (state.get("applied_verified_decision") or {}).get("verified_command_index"),
                              "sampled_input": state["sampled_input"]}
                             for state in trace if lower <= state["movement_tick"] <= upper]
                    boundary_rows.append({"round": round_name, "sample": row["sample"],
                                          "route_id": segment["route_id"], "action_index": segment["action_index"],
                                          "attempt_number": segment["attempt_number"], "landing_tick": landing,
                                          "first_check_pass_tick_bound": segment["first_check_pass_tick_bound"],
                                          "first_admission_tick": segment["first_admission_tick"],
                                          "program_start_tick": segment["program_start_tick"], "takeoff_tick": departure,
                                          "ground_stop_ticks": segment["ground_stop_ticks"], "boundary_ticks": ticks})
        grouped = defaultdict(list)
        for row in rows:
            grouped[(row["process"], row["enabled"], row["course"], row["late"])].append(row)
        for (process, enabled, course, late), selected in grouped.items():
            normalized = [s for row in selected for s in collapse_checks(json.loads(
                (source / row["sample"] / "solves.json").read_text(encoding="utf-8")))]
            target = [s for s in normalized if s["kind"] in ("jump_up", "long_jump")]
            comparison_rows.append({"round": round_name, "process": process, "enabled": enabled,
                                    "course": course, "late": late, "samples": len(selected),
                                    "total_ticks": sum(r["ticks"] for r in selected),
                                    "ground_stop_ticks": sum(r["ground_pause_ticks_below_0_5_bps"] for r in selected),
                                    "all_full_checks": len(normalized), "target_full_checks": len(target),
                                    "accepted_target_timing": percentiles([s["elapsed_ns"] for s in target if s["status"] == "solved"])})
    write_json(output / "turn-ticks.json", turn_rows)
    csv_file(output / "turn-ticks.csv", turn_rows)
    write_json(output / "hill-boundaries.json", boundary_rows)
    csv_file(output / "hill-boundaries.csv", boundary_rows)
    write_json(output / "round-comparison.json", comparison_rows)
    csv_file(output / "round-comparison.csv", comparison_rows)
    write_json(output / "late89-phases.json", late_rows)
    (output / "late89-phases.md").write_text(
        "# late89实际命中的阶段\n\n保持原定89扰动，不移动到另一动作。跨轮轨迹已不同，89可能命中不同阶段，不能把总用时变化全部解释成同一阶段恢复改善。旧样本没有保存89子步时明确记未采集，不补跑。本轮late组的client子步仅在worker关闭且duration已记录后补存，控制、节拍和计时未改。\n\n" +
        markdown_table(["轮次", "样本", "前一观察tick/动作/着地", "计划于89执行的动作", "后一观察tick/动作/着地", "89实际client采样", "89实际command事件"],
            [[r["round"], r["sample"], [r["previous_observation_tick"], r["previous_action_kind"], r["previous_action_index"], r["previous_on_ground"]],
              r["intended_tick89_phases"],
              [r["following_observation_tick"], r["following_action_kind"], r["following_action_index"], r["following_on_ground"]],
              "未采集" if r["tick89_client_samples"] is None else r["tick89_client_samples"],
              "未采集" if r["tick89_command_events"] is None else r["tick89_command_events"]] for r in late_rows]),
        encoding="utf-8", newline="\n")
    (output / "turn-ticks.md").write_text(
        "# 长跳前拐弯的逐tick行为\n\n按实际观察逐行列出接近到首次离地；yaw和存储速度方向为角度，速度为格/秒。速度方向误差在运行后相对实际执行的空中程序朝向计算，仅用于诊断，没有回灌给控制器。完整发包与当时检查原因见JSON/CSV。\n\n" +
        markdown_table(["轮次", "样本", "tick", "位置", "存储速度", "位移速度", "yaw", "速度方向", "相对空中程序方向误差", "着地", "实际输入", "动作", "原因", "当前锚点检查原因"],
            [[r["round"], r["sample"], r["movement_tick"], r["position"], r["stored_speed_bps"], r["actual_speed_bps"],
              r["yaw_degrees"], r["velocity_heading_degrees"], r["velocity_error_to_air_degrees"], r["on_ground"], r["sampled_input"], r["action_index"],
              r["session_reason"], [c.get("reason") for c in r["checks_at_anchor"]]] for r in turn_rows]),
        encoding="utf-8", newline="\n")
    (output / "hill-boundaries.md").write_text(
        "# hill连续JumpUp的边界tick\n\n每次实际离地分别列一行；同一动作重试用try编号分开。边界附近每tick的动作、实际输入和程序索引见hill-boundaries.json/csv。\n\n" +
        markdown_table(["轮次", "样本", "动作/try", "上次落地", "检查通过[L,U]", "准入", "程序开始", "离地", "地面停止tick"],
            [[r["round"], r["sample"], f"a{r['action_index']}/try{r['attempt_number']}", r["landing_tick"],
              r["first_check_pass_tick_bound"], r["first_admission_tick"], r["program_start_tick"], r["takeoff_tick"], r["ground_stop_ticks"]]
             for r in boundary_rows]), encoding="utf-8", newline="\n")
    (output / "round-comparison.md").write_text(
        "# 第一轮与第二轮\n\n第二轮基线已合并T114的solver记忆化优化，耗时变化不能全部归给本轮控制修复。以下总tick/停止tick/检查数均为同组实测样本求和；通过耗时仅计JumpUp/LongJump，单位ms，P50/P95/最大。\n\n" +
        markdown_table(["轮次", "正式worker", "开关", "地形", "late", "样本数", "总tick", "停止tick", "全部完整检查", "JumpUp/LongJump完整检查", "通过耗时P50/P95/最大"],
            [[r["round"], r["process"], r["enabled"], r["course"], r["late"], r["samples"], r["total_ticks"],
              r["ground_stop_ticks"], r["all_full_checks"], r["target_full_checks"],
              [r["accepted_target_timing"][key] for key in ("p50_ms", "p95_ms", "max_ms")]] for r in comparison_rows]),
        encoding="utf-8", newline="\n")


def failure_details(root, round1_root, output, terrains):
    from tests.sim.runner import _goal
    root, output = Path(root), Path(output)
    failed = []
    fields = ("tick", "movement_tick", "position", "velocity", "on_ground", "applied_movement",
              "sampled_input", "action_index", "action_kind", "session_state", "driver_state", "damage")
    def first_difference_against(path, trace):
        if not path.exists():
            return None
        for left, right in zip(read_jsonl(path), trace):
            differences_here = [field for field in fields if left.get(field) != right.get(field)]
            left_issued = [item["movement"] for item in left.get("issued_movement_v1", ())]
            right_issued = [item["movement"] for item in right.get("issued_movement_v1", ())]
            if left_issued != right_issued:
                differences_here.append("issued_movement_v1[*].movement")
            if differences_here:
                return {"movement_tick": right["movement_tick"], "fields": differences_here,
                        "left": {field: left_issued if field == "issued_movement_v1[*].movement" else left.get(field)
                                 for field in differences_here},
                        "right": {field: right_issued if field == "issued_movement_v1[*].movement" else right.get(field)
                                  for field in differences_here}}
        return None
    for row in terrains:
        if row["outcome"] == "success":
            continue
        trace = read_jsonl(root / row["sample"] / "trace.jsonl")
        terminal = next((state for state in trace if state.get("driver_state") == "failed"), trace[-1])
        issued_decisions = [item.get("decision", {}) for item in terminal.get("issued_movement_v1", ())]
        anchor_tick = next((decision["decision_anchor_tick"] for decision in issued_decisions
                            if decision.get("reason") == "goal_state_not_satisfied"
                            and decision.get("decision_anchor_tick") is not None), terminal["movement_tick"] - 1)
        anchor_state = next((state for state in trace if state["movement_tick"] == anchor_tick), None)
        position = terminal["position"]
        bounds = _goal(tuple(terminal["goal_position"])).region.as_tuple()
        outside = {axis: {"value": position[index], "minimum": bounds[index], "maximum": bounds[index + 3]}
                   for index, axis in enumerate(("x", "y", "z"))
                   if not bounds[index] <= position[index] <= bounds[index + 3]}
        sample = Path(row["sample"])
        opposite = Path(sample.parts[0].replace("-on", "-off"), *sample.parts[1:])
        failed.append({"sample": row["sample"], "outcome": row["outcome"], "reason": row["reason"],
                       "verdict": row["verdict"], "wider_metric_goal_reached": row.get("goal_reached"),
                       "failure_movement_tick": terminal["movement_tick"], "failure_position": position,
                       "decision_anchor_tick": anchor_tick,
                       "decision_anchor_position": None if anchor_state is None else anchor_state["position"],
                       "decision_anchor_velocity": None if anchor_state is None else anchor_state["velocity"],
                       "next_neutral_horizontal_position": None if anchor_state is None else [
                           anchor_state["position"][axis] + anchor_state["velocity"][axis] for axis in (0, 2)],
                       "strict_goal_bounds": list(bounds), "outside_axes": outside,
                       "first_difference_vs_current_off": first_difference_against(root / opposite / "trace.jsonl", trace),
                       "first_difference_vs_round1_on": None if round1_root is None else
                           first_difference_against(Path(round1_root) / sample / "trace.jsonl", trace),
                       "failure_context": [{key: state.get(key) for key in
                           ("movement_tick", "position", "velocity", "on_ground", "goal_satisfied", "action_index", "action_kind",
                            "sampled_input", "session_reason", "driver_state", "driver_reason")}
                           for state in trace if terminal["movement_tick"] - 8 <= state["movement_tick"] <= terminal["movement_tick"] + 3]})
    write_json(output / "failure-analysis.json", failed)
    render_failure_markdown(failed, output)


def render_failure_markdown(failed, output):
    output = Path(output)
    def brief_difference(row, field):
        difference = row[field]
        if difference is None:
            return None
        if "irregular-field" in row["sample"]:
            return f"tick{difference['movement_tick']}，JumpUp2提前1拍（完整字段见JSON）"
        return f"tick{difference['movement_tick']}：" + ",".join(difference["fields"])
    text = "# 失败样本\n\n以outcome/verdict判定正式成功。metrics.goal_reached=any(row.goal_satisfied)，只说明曾有观察的位置进入目标区域，不能代替终态和松手安全判定。以下是实际失败帧、目标范围、首行为分岔和前后观察；不修改控制规则。\n\n"
    text += "完整的首分岔left/right字段保存在[failure-analysis.json](failure-analysis.json)。\n\n"
    text += markdown_table(["样本", "结果/verdict", "原因", "失败tick", "失败位置", "目标区域外的轴", "曾进区goal_reached", "对本轮OFF首分岔", "对第一轮ON首分岔"],
        [[row["sample"], f"{row['outcome']}/{row['verdict']}", row["reason"], row["failure_movement_tick"],
          row["failure_position"], row["outside_axes"], row["wider_metric_goal_reached"],
          brief_difference(row, "first_difference_vs_current_off"),
          brief_difference(row, "first_difference_vs_round1_on")] for row in failed])
    for row in failed:
        text += f"\n## {row['sample']}\n\n"
        if "irregular-field" in row["sample"]:
            text += ("最早行为分岔是本轮tick30（anchor29）：JumpUp2比第一轮早1tick离地。"
                     "但本轮68–87与第一轮69–88按+1tick对齐后，身体、输入、动作和原因重新重合。"
                     "不能把最早起跳单独归为终点失败的原因。\n\n"
                     "后面的局部分岔发生在Walk6：本轮tick88用tracking_fixed_route并strafe=-1，"
                     "第一轮tick89用corner_speed_control并neutral。JumpUp7随后在本轮90离地，"
                     "第一轮为93，本轮OFF为95。进入Drop8的实际状态不同。\n\n"
                     "Drop8边界状态：本轮ON tick100 z=13.601223、vz=0.037557；"
                     "第一轮ON tick103 z=13.524904、vz=0.035131；本轮OFF tick105 z=13.706172、vz=0.029215。"
                     "两轮ON的Drop程序与yaw相同，都是12条输入（4条forward、8条neutral）。"
                     "证据支持Walk6和JumpUp7改变了Drop的实际入口，随后停车尾迹超出了目标。"
                     "未做单因素重放，不能把失败独立归给本轮的某一项修正。\n\n")
        if row["reason"] == "goal_state_not_satisfied":
            text += (f"目标判定基于anchor {row['decision_anchor_tick']}，位置{row['decision_anchor_position']}，"
                     f"存储速度{row['decision_anchor_velocity']}。evaluate_observed_goal还检查松手后的状态；"
                     f"下一neutral的水平位置为{row['next_neutral_horizontal_position']}。"
                     "本样本曾短暂进入目标范围，但不能因goal_reached=True就改写最终FAIL。\n\n")
        text += markdown_table(["tick", "位置", "速度", "着地", "当前位置在目标区域内", "动作", "原因", "driver"],
            [[state["movement_tick"], state["position"], state["velocity"], state["on_ground"], state["goal_satisfied"],
              f"{state['action_kind']}/a{state['action_index']}", state["session_reason"], state["driver_state"]]
             for state in row["failure_context"]])
    (output / "failure-analysis.md").write_text(text, encoding="utf-8", newline="\n")


def report(root, output, *, preserve_report=False, round1_root=None):
    root, output = Path(root), Path(output)
    output.mkdir(parents=True, exist_ok=True)
    terrains, approaches = collect(root)
    if round1_root is not None:
        round_details(root, round1_root, output, terrains, approaches)
        failure_details(root, round1_root, output, terrains)
    write_json(output / "terrains.json", terrains)
    write_json(output / "approaches.json", approaches)
    csv_file(output / "terrains.csv", terrains)
    csv_file(output / "approaches.csv", approaches)
    normalized = [{"sample": r["sample"], "checks": collapse_checks(json.loads(
        (root / r["sample"] / "solves.json").read_text(encoding="utf-8")))} for r in terrains]
    write_json(output / "normalized-checks.json", normalized)
    def label(row):
        return ("正式worker" if row["process"] else "确定性") + ("/开" if row["enabled"] else "/关")
    def sample(row):
        return row["course"] + (" late/89" if row["late"] == 89 else "") + f" #{row['repeat']}"
    def timing(value):
        return "—" if not value["n"] else "/".join(f"{value[key]:.3f}" for key in ("p50_ms", "p95_ms", "max_ms"))
    approach_rows = [[label(r), sample(r), f"{r['route_id']}/a{r['action_index']}/try{r['attempt_number']}", r["kind"],
                      r["found_before_stop"], r["first_check_pass_tick_bound"], r["first_check_pass_visible_tick"], r["first_admission_tick"],
                      r["program_start_tick"], r["takeoff_tick"], r["ground_stop_ticks"],
                      r["landing_to_takeoff_ticks"], r["worker_requests"],
                      None if r["worker_requests"] is None else len(r["worker_requests_without_full_check"]),
                      r["full_checks"], r["checks_entering_release_proof"],
                      r["release_proof_calls_before_takeoff"], timing(r["accepted_check_timing"]),
                      timing(r["rejected_check_timing"])] for r in approaches]
    text = "# T113 每个接近段的开关对照\n\n每个样本的每个实际接近段单独列一行。单位为 tick；耗时为毫秒 P50/P95/最大。‘找到’按准入通过判断，检查通过、程序首输入采样和真正离地分开记录。\n\n"
    text += "首次检查通过列为完成tick区间[L,U]：用计算完成墙钟两侧最近的实际状态标记夹定，L=U才是精确tick；接收器首次可见V另列。V是接收器最后发布的movement_tick标签，可能落后于当前身体状态，不能当作完成tick。开关打开时直接使用实际锚点t，写[t,t]。松手次数是完整松手证明函数的进入/尝试次数，包含起跳前完成的solve、revalidate和延迟变体；函数可能提前拒绝，不代表每次都通过全部边界。\n\n"
    text += markdown_table(["量尺/开关", "样本", "路线/动作", "种类", "停车前找到", "首次检查通过[L,U]", "首次可见V", "首次准入", "程序开始", "真正离地", "地面停止tick", "上次落地→离地", "worker请求", "未进入完整检查", "完整检查数", "进入松手检查数", "完整松手尝试", "通过耗时", "拒绝耗时"], approach_rows)
    text += "\nCSV/JSON另含路线首次决策锚点、观察到路线的tick、接近起止、全部拒绝原因和停车原因。路线来自当时的coordinator，不读取最终路线回灌。\n"
    text += "确定性夹具未保存inline worker提交清单，worker请求数写‘—’；完整solve/revalidate检查及松手函数进入次数有独立包装，正常计数。正式worker请求有真实jobs.json作证。\n"
    (output / "approach-comparison.md").write_text(text, encoding="utf-8", newline="\n")
    terrain_rows = [[label(r), sample(r), r["outcome"], r["damage"], len(r.get("violations", ())),
                     r["ticks"], f"{r['ground_pause_count_below_0_5_bps']}/{r['ground_pause_ticks_below_0_5_bps']}",
                     r["reverse_distance_from_goal_blocks"], r["reverse_distance_from_heading_blocks"],
                     r.get("strict_wire_requests"), r.get("strict_wire_window_failures"), r["reason"]] for r in terrains]
    (output / "terrain-comparison.md").write_text(
        "# T113 每个地形样本的开关对照\n\n停止口径：活动期间着地，按实际位置差计算的水平速度小于0.5格/秒；总tick包含原runner收尾。反向距离同时列相对目标和前一tick朝向的值。\n\n" +
        markdown_table(["量尺/开关", "样本", "结果", "伤害", "违规", "总tick", "停止段/tick", "反向/目标", "反向/朝向", "严格wire请求", "wire窗口失配", "结束原因"], terrain_rows),
        encoding="utf-8", newline="\n")
    groups = {}
    for row in terrains:
        groups.setdefault(label(row), []).append(row)
    summary_rows = [[name, len(rows), sum(r["outcome"] == "success" for r in rows),
                     sum(r["damage"] or 0 for r in rows), sum(len(r.get("violations", ())) for r in rows),
                     sum(r["ticks"] for r in rows), sum(r["ground_pause_ticks_below_0_5_bps"] for r in rows),
                     sum(r.get("strict_wire_window_failures", 0) for r in rows)] for name, rows in groups.items()]
    timing_rows = []
    timing_json = []
    for name, rows in groups.items():
        for kind in ("jump_up", "long_jump"):
            solves = [s for r in rows for s in collapse_checks(json.loads((root / r["sample"] / "solves.json").read_text(encoding="utf-8")))
                      if s["kind"] == kind]
            checks = [c for r in rows for c in json.loads((root / r["sample"] / "checks.json").read_text(encoding="utf-8"))
                      if c["kind"] == kind]
            for status in ("solved", "rejected"):
                selected = [s for s in solves if (s["status"] == "solved") == (status == "solved")]
                coordination = [c for c in checks if (c.get("solve_status") == "solved") == (status == "solved")]
                quantiles = percentiles([s["elapsed_ns"] for s in selected])
                coordination_quantiles = percentiles([c["elapsed_ns"] for c in coordination])
                timing_rows.append([name, kind, "通过" if status == "solved" else "拒绝", f"{len(selected)}/{len(coordination)}", timing(quantiles),
                                    timing(coordination_quantiles), sum(s["release_proof_calls"] > 0 for s in selected),
                                    sum(s["release_proof_calls"] for s in selected)])
                timing_json.append({"group": name, "kind": kind, "status": status, **quantiles,
                                    "coordination_check_timing": coordination_quantiles,
                                    "entered_release": sum(s["release_proof_calls"] > 0 for s in selected),
                                    "release_proof_calls": sum(s["release_proof_calls"] for s in selected)})
    write_json(output / "timing-summary.json", timing_json)
    precheck_rows = [{"sample": r["sample"], "group": label(r), "course": r["course"],
                     "route_id": r["route_id"], "action_index": r["action_index"], "kind": r["kind"], **job}
                    for r in approaches for job in r["worker_requests_without_full_check"]]
    write_json(output / "worker-requests-without-full-check.json", precheck_rows)
    precheck_table = markdown_table(["量尺/开关", "样本", "动作", "提交tick", "operation", "prefix长", "receiver状态", "首次可见tick", "job耗时ms", "准入原因"],
        [[r["group"], r["sample"], r["action_index"], r["submitted_tick"], r["operation"], r["prefix_ticks"],
          r["receiver_status"], r["receiver_visible_tick"],
          None if r["worker_elapsed_ns"] is None else r["worker_elapsed_ns"] / 1e6, r["coordinator_reason"]] for r in precheck_rows])
    (output / "worker-precheck-rejections.md").write_text("# 未进入完整求解函数的worker请求\n\n这些请求已被worker接收，但没有进入被包装的solve/revalidate完整检查。常见情况是准备前缀或入口条件先拒绝；状态和job整体耗时来自receiver原始事件。没有收到结果的请求保留未知，不计为前缀拒绝。它们不混入完整solver的耗时分位数。\n\n" + precheck_table,
        encoding="utf-8", newline="\n")
    problem_rows = [r for r in approaches if r["enabled"] and (r["ground_stop_ticks"] or r["takeoff_tick"] is None)]
    problems = markdown_table(["量尺", "样本", "动作", "停止tick", "离地tick", "停车当时原因", "完整检查的直接原因"],
        [[label(r), sample(r), f"a{r['action_index']}/try{r['attempt_number']}", r["ground_stop_ticks"], r["takeoff_tick"], r["stop_reasons"], r["check_reasons"]]
         for r in problem_rows])
    (output / "approach-stop-reasons.md").write_text("# T113 停车或没有找到程序的接近段\n\n下表逐样本列出直接原因。首段可能含规划期间的初始静止，应按原因区分，不统一归因于同步检查。\n\n" + problems,
        encoding="utf-8", newline="\n")
    stops = list(root.glob("*/STOP.json"))
    report_text = "# T113 同步起跳闭环模拟结果\n\n## 1. 结论\n\n"
    def comparison_key(row):
        return row["process"], row["course"], row["late"], row["repeat"]
    off_by_key = {comparison_key(row): row for row in terrains if not row["enabled"]}
    matched = [(off_by_key[comparison_key(row)], row) for row in terrains
               if row["enabled"] and comparison_key(row) in off_by_key]
    regressions = {"new_failures": sum(a["outcome"] == "success" and b["outcome"] != "success" for a, b in matched),
                   "additional_damage_samples": sum((b["damage"] or 0) > (a["damage"] or 0) for a, b in matched),
                   "additional_violations_samples": sum(len(b.get("violations", ())) > len(a.get("violations", ())) for a, b in matched)}
    write_json(output / "regression-summary.json", {"matched_samples": len(matched), **regressions})
    report_text += f"已完成{len(matched)}组开关对照：新增失败{regressions['new_failures']}、新增伤害样本{regressions['additional_damage_samples']}、新增违规样本{regressions['additional_violations_samples']}。\n\n"
    if round1_root is None:
        report_text += "then-up的两跳间停顿消除了；其他段仍有初始静止和动作边界等待，不能称全部停顿消除。长跳后转弯场景变慢，保留为结果。\n\n"
    else:
        report_text += "本轮重点检查拐弯接近和连续JumpUp边界；是否消除停顿按下列逐段实测判断。T114已经合并，耗时变化不全归给本轮控制修改。\n\n"
    report_text += markdown_table(["量尺/开关", "样本数", "成功", "累计伤害", "违规", "累计tick", "地面停止tick", "wire失配"], summary_rows)
    report_text += "\n结果按实测保留。是否消除停顿要看每个接近段，不能由总tick下降推出。未测样本不计成功。\n\n## 2. 改动与开关接线\n\n"
    report_text += "开关位于 MotionRouteCoordinator，默认空集合；模拟工具只在构造协调器时注入 jump_up/long_jump。实际输入继续走原runtime、仲裁和客户端输入执行器。每个严格同步程序请求都比较decision的expected/latest与backend收到的first_effect_window。核心行号与定向验证由主导最终审查补全。\n\n"
    if round1_root is None:
        report_text += "[独立最终审计](final-audit.json)确认：关闭开关24条逐tick等于HEAD；ON共2135个严格wire请求零窗口失配（确定性405、正式worker1730）；ON正式worker没有JumpUp/LongJump作业；worker全部正常关闭；motion_solver.py字节哈希仍与HEAD相同。\n\n"
    else:
        strict_count = sum(r.get("strict_wire_requests", 0) for r in terrains if r["enabled"])
        strict_failures = sum(r.get("strict_wire_window_failures", 0) for r in terrains if r["enabled"])
        report_text += f"本轮ON共{strict_count}个严格wire请求，窗口失配{strict_failures}。关闭开关的门禁使用主工作区compare_baseline.py原始TRACE/COURSE行为字段，不对行为做UUID或数值归一化；诊断差异单列。[route-reset行为比较](off-route-reset-comparison/comparison.json)、[本worktree HEAD比较](off-head-comparison/comparison.json)、[独立最终审计](final-audit.json)。\n\n"
    report_text += "## 3. 每个接近段与地形\n\n完整数据：[接近段表](approach-comparison.md)、[地形表](terrain-comparison.md)、[接近段CSV](approaches.csv)、[地形CSV](terrains.csv)。CSV/JSON保留每个重复样本，不以中位数代替原始行。\n\n"
    report_text += "首次完整检查通过用完成tick区间[L,U]表示；L=U才精确。V另列接收器最后发布的movement_tick标签，可能落后，不能当作完成tick。确定性夹具未保存inline worker提交清单，其请求数与前置拒绝数标‘—’，不把未采集当作0。\n\n"
    report_text += "## 4. 完整检查耗时与松手次数\n\n以下只统计JumpUp/LongJump；耗时单位为ms，顺序P50/P95/最大。包括拒绝检查，包含旧链的完整revalidate，不对solver删项。逐段起跳前的松手次数另见接近段表。\n\n"
    report_text += markdown_table(["量尺/开关", "动作", "结果", "solver/协调器次数", "solver P50/P95/最大", "协调器检查P50/P95/最大", "进入松手检查", "完整松手尝试"], timing_rows)
    report_text += "\n[worker前置拒绝与job整体耗时](worker-precheck-rejections.md)单列未进入完整求解函数的请求，不把它们漏报或混入solver耗时。\n"
    report_text += "\n松手次数指完整松手证明函数的进入/尝试次数，函数可能提前拒绝，不能称每次都完成且通过全部边界。带准备前缀的revalidate会递归进入包装；最终统计按同一work identity归为一次检查，取外层状态/最长耗时，累加互不重叠的松手计数。原始solves.json不改，归并结果和原始行号另存[normalized-checks.json](normalized-checks.json)。\n\n"
    report_text += "solver计时含工具对程序的序列化；协调器检查计时含请求构造、solve及准入，两个口径都不是观察到派发的整帧延迟。正式worker使用production_motion_probe的CapturingProcessWorker与50ms高精度节拍。子进程原_worker外仅加诊断包装，不改队列协议、不等求解完成、不加接收屏障。诊断计时和写文件会有小额成本，两边使用相同包装；不把它当作Fabric观察到派发的完整延迟。\n\n"
    report_text += "## 5. 停车或没有程序的直接原因\n\n[逐段逐样本原因表](approach-stop-reasons.md)。接近控制和模板覆盖缺口如实保留，未增加新停车距离规则或同步失败后的异步兜底。\n\n"
    if round1_root is None:
        report_text += "hill-switchback的首个JumpUp含tick4的snapshot_building初始静止。后一个JumpUp的tick15为awaiting_verified_motion：前一个空中动作本帧完成并推进索引，新动作到下一观察才同步检查。这两处不能归为模板覆盖不足或没有安全前进候选。\n\n"
    else:
        report_text += "第二轮补充：[拐弯逐tick行为](turn-ticks.md)、[hill连续起跳边界](hill-boundaries.md)、[第一轮与第二轮对照](round-comparison.md)。第二轮已合并T114，耗时差不能全部归给本轮控制修复。\n\n"
        report_text += "[late89实际命中的阶段](late89-phases.md)单列跨轮输入/动作事实。固定89已可能命中不同动作，不把全部用时变化解释成同一阶段恢复改善。\n\n"
        report_text += "失败样本另见[失败分析](failure-analysis.md)。成功以outcome/verdict为准；metrics.goal_reached只表示曾经进区，不能覆盖正式失败。\n\n"
    if stops:
        report_text += "触发停止条件的原始记录：" + "、".join(f"[{p.parent.name}/STOP.json]({p.relative_to(output).as_posix()})" for p in stops) + "。\n\n"
    report_text += "## 6. 需要主导者决定的事\n\n是否接受仍有停顿或变慢的接近段；是否继续下一阶段时序验收。原型默认关闭，本轮不决定推广，也不修改安全阈值、模板或motion_solver.py。\n"
    if not preserve_report:
        (output / "report.md").write_text(report_text, encoding="utf-8", newline="\n")
    return {"terrains": len(terrains), "approaches": len(approaches), "problem_segments": len(problem_rows)}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--compare", nargs=2, type=Path, metavar=("HEAD", "CANDIDATE"))
    parser.add_argument("--official-compare", nargs=2, type=Path, metavar=("HEAD", "CANDIDATE"))
    parser.add_argument("--snapshot-manifest", nargs=3, metavar=("COMMIT", "ROOT", "ARCHIVE"))
    parser.add_argument("--render-failures", type=Path)
    parser.add_argument("--comparator-path", type=Path,
                        default=Path("D:/My_project/mc_ai/.tmp/d143-baseline/compare_baseline.py"))
    parser.add_argument("--collect", type=Path)
    parser.add_argument("--report", action="store_true")
    parser.add_argument("--preserve-report", action="store_true")
    parser.add_argument("--round1-root", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args(argv)
    args.output.mkdir(parents=True, exist_ok=True)
    if args.render_failures:
        render_failure_markdown(json.loads(args.render_failures.read_text(encoding="utf-8")), args.output)
        return 0
    if args.snapshot_manifest:
        return snapshot_manifest(*args.snapshot_manifest, args.output)
    if args.official_compare:
        return official_compare(*args.official_compare, args.output, args.comparator_path)
    if args.compare:
        result = compare(*args.compare)
        write_json(args.output / "comparison.json", result)
        print(json.dumps({"samples": result["sample_count"], "equal": result["equal"]}))
        return 0 if result["equal"] else 2
    if args.collect:
        if args.report:
            print(json.dumps(report(args.collect, args.output, preserve_report=args.preserve_report,
                                    round1_root=args.round1_root)))
            return 0
        terrains, approaches = collect(args.collect)
        write_json(args.output / "terrains.json", terrains)
        write_json(args.output / "approaches.json", approaches)
        csv_file(args.output / "terrains.csv", terrains)
        csv_file(args.output / "approaches.csv", approaches)
        print(json.dumps({"terrains": len(terrains), "approaches": len(approaches)}))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
