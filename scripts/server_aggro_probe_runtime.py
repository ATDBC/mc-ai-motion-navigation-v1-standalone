"""D146 Fabric fixture driver and exact three-source evidence joins.

Fixture files are read only here, outside the actor. Wall time is used only for
the same-host latency measurement; freshness always uses the typed contract.
Importing this module starts no process or game.
"""
from __future__ import annotations

from dataclasses import dataclass
import hashlib
import json
import math
import os
from pathlib import Path
import shutil
import subprocess
import time
import uuid

from scripts.control_probe_core import append_jsonl, write_json_atomic

ROOT = Path(__file__).resolve().parents[1]
HEAD = ("server_session_id", "subscription_id", "observer_uuid", "dimension", "sequence", "server_tick")
SCENARIOS = (
    "controlled-two", "natural-two", "unseen", "untracked", "switch-controlled",
    "switch-natural", "stream", "dedup-reload", "server-unload", "far", "scaled",
    "bbox", "path-open", "path-wall",
)


def source_hashes() -> dict[str, str]:
    paths = [ROOT / "scripts/server_aggro_probe_runtime.py", ROOT / "scripts/build_fabric_server_observation.py"]
    for name in ("deployment/fabric-aggro-protocol", "deployment/fabric-server-observation", "deployment/fabric-c1-fixture-server"):
        paths.extend((ROOT / name / "src").rglob("*.java"))
        paths.extend((ROOT / name / "src").rglob("*.json"))
        if (ROOT / name / "build.gradle").exists():
            paths.append(ROOT / name / "build.gradle")
    return {p.relative_to(ROOT).as_posix(): hashlib.sha256(p.read_bytes()).hexdigest() for p in paths}


def offline_uuid(name: str) -> str:
    return str(uuid.UUID(bytes=hashlib.md5(("OfflinePlayer:" + name).encode("utf-8")).digest(), version=3))


def head(value: dict) -> tuple:
    result = tuple(value.get(key) for key in HEAD)
    if any(v is None for v in result):
        raise ValueError("evidence missing exact server identity")
    return result


def read_jsonl(path: Path) -> list[dict]:
    if not path.exists():
        return []
    # A writer can be in the middle of its last append. Ignore only that tail;
    # malformed complete records remain evidence failures.
    content = path.read_bytes()
    return [json.loads(line) for line in content.split(b"\n")[:-1] if line]


def wait_for_scenario_started(events: Path, scenario: str, deadline_ns: int) -> dict:
    end = min(deadline_ns, time.perf_counter_ns() + 25_000_000_000)
    while time.perf_counter_ns() < end:
        rows = [row for row in read_jsonl(events)
                if row.get("event") == "scenario_started" and row.get("scenario_id") == scenario]
        if rows:
            started = rows[-1]
            if scenario == "path-wall" and started.get("wall_verified") is not True:
                raise RuntimeError("path wall was not verified before natural targeting")
            return started
        time.sleep(.01)
    raise TimeoutError("aggro scenario start evidence timeout: " + scenario)


def evaluate_stream_initial(aligned: dict, client_rows: list[dict], token: str) -> dict:
    result = evaluate_phase("stream", "initial", aligned, count=1)
    if not result["passed"]:
        return result
    latched = {head(row["head"]) for row in client_rows
               if row.get("event") == "stream_sample_latched" and row.get("control_token") == token}
    selected = dict(aligned, joined=[row for row in aligned["joined"]
                                    if head(row["server"]["snapshot"]) in latched])
    result = evaluate_phase("stream", "initial", selected, count=1)
    if not result["passed"]:
        result["reasons"] = sorted(set(result["reasons"] + ["stream_sample_not_latched"]))
    return result


def phase_wait_complete(passed: bool, now_ns: int, dwell_until: int | None,
                        *, record_chase: bool) -> tuple[bool, int | None]:
    if not passed:
        return False, dwell_until
    if not record_chase:
        return True, dwell_until
    if dwell_until is None:
        dwell_until = now_ns + 8_000_000_000
    return now_ns >= dwell_until, dwell_until


def complete_phase_result(result: dict, *, record_chase: bool, complete: bool) -> dict:
    if record_chase and result["passed"] and not complete:
        return dict(result, passed=False,
                    reasons=sorted(set(result["reasons"] + ["chase_recording_duration_incomplete"])))
    return result


def _vector(value, names):
    return [value[n] for n in names] if isinstance(value, dict) else value


def wire_entity(entity: dict) -> dict:
    """Normalize typed trace geometry without guessing identity or position."""
    return dict(
        entity_uuid=entity.get("entity_uuid", entity.get("key", {}).get("entity_uuid")),
        network_entity_id=entity["network_entity_id"], entity_type=entity["entity_type"],
        position=_vector(entity["position"], ("x", "y", "z")),
        velocity_blocks_per_tick=_vector(entity["velocity_blocks_per_tick"], ("x", "y", "z")),
        bounding_box=_vector(entity["bounding_box"], ("min_x", "min_y", "min_z", "max_x", "max_y", "max_z")),
    )


def align_evidence(server_rows: list[dict], client_rows: list[dict], python_rows: list[dict]) -> dict:
    """Join exact snapshots; duplicates never create additional measurements."""
    server, client = {}, {}
    errors = []
    for rows, index, kind in ((server_rows, server, "server"), (client_rows, client, "client")):
        for row in rows:
            snapshot = row.get("snapshot")
            if snapshot is None or (kind == "server" and row.get("event") != "sample"):
                continue
            key = head(snapshot)
            if key in index and index[key]["snapshot"] != snapshot:
                errors.append(f"{kind}:conflicting_duplicate:{key}")
            else:
                index.setdefault(key, row)
    joined, seen = [], set()
    for row in python_rows:
        group = row.get("server_aggro", {})
        metadata = group.get("metadata")
        if metadata is None:
            continue
        key = head(metadata)
        if key not in server or key not in client:
            continue
        sample, received = server[key], client[key]
        raw = sample["snapshot"]
        reasons = []
        if raw != received["snapshot"]:
            reasons.append("server_client_payload_mismatch")
        for name in ("protocol_revision", "scope_id", "availability", "completeness", "total_matching_count"):
            if raw.get(name) != metadata.get(name):
                reasons.append("metadata_mismatch:" + name)
        if raw["probe_sequence"] != metadata.get("echoed_probe_sequence"):
            reasons.append("probe_mismatch")
        if group.get("status") == "valid":
            value = group.get("value")
            if value is None or [wire_entity(e) for e in value["entities"]] != raw["entities"]:
                reasons.append("server_python_entities_mismatch")
            if value is not None and any(value[n] != raw[n] for n in ("observer_uuid", "scope_id", "sequence", "server_tick")):
                reasons.append("python_value_header_mismatch")
        elif group.get("value") is not None:
            reasons.append("unknown_state_has_coordinates")
        latency_ms = None
        if key not in seen and group.get("status") == "valid":
            stamp = sample.get("sampled_at_epoch_ms")
            if stamp is not None and row.get("received_at_epoch_ns") is not None:
                latency_ms = row["received_at_epoch_ns"] / 1_000_000 - stamp
                if latency_ms < -1:
                    reasons.append("wall_clock_measurement_regressed")
            seen.add(key)
        joined.append(dict(server=sample, client=received, python=row, reasons=reasons,
                           latency_ms=latency_ms, encoded_bytes=sample.get("encoded_bytes")))
    return dict(joined=joined, errors=errors)


def _bbox_transition(row: dict, aligned: dict) -> bool:
    entities = row["python"]["server_aggro"].get("value", {}).get("entities", [])
    if len(entities) != 1:
        return False
    current = wire_entity(entities[0])
    box = current["bounding_box"]
    size = [box[i+3]-box[i] for i in range(3)]
    initial = evaluate_phase("bbox", "initial", aligned, count=1, evidence_limit=None)
    accepted = {tuple(key) for key in initial["evidence_heads"]} if initial["passed"] else set()
    for previous in aligned["joined"]:
        old_head = head(previous["server"]["snapshot"])
        new_head = head(row["server"]["snapshot"])
        if old_head not in accepted or old_head[:4] != new_head[:4] or old_head[4] >= new_head[4]:
            continue
        old = wire_entity(previous["python"]["server_aggro"]["value"]["entities"][0])
        old_box = old["bounding_box"]
        if old["entity_uuid"] == current["entity_uuid"] and any(
                not math.isclose(size[i], old_box[i+3]-old_box[i], rel_tol=0, abs_tol=1e-6)
                for i in range(3)):
            return True
    return False


def unload_ack_command(result: dict) -> str | None:
    if (result.get("scenario"), result.get("phase"), result.get("passed")) != ("server-unload", "unload", True):
        return None
    return "mc2p_aggro_fixture observed " + " ".join(map(str, result["evidence_heads"][0]))


def evaluate_identity_continuity(scenario: str, aligned: dict) -> dict:
    wanted = ("initial", "scale") if scenario == "bbox" else ("initial", "bot-near", "untrack", "reload")
    by_phase = {}
    for phase in wanted:
        result = evaluate_phase(scenario, phase, aligned, count=1,
                                presence=("loaded" if phase in {"bot-near", "reload"}
                                          else "not_loaded" if phase == "untrack" else None)
                                if scenario == "dedup-reload" else None, evidence_limit=None)
        accepted = {tuple(key) for key in result["evidence_heads"]} if result["passed"] else set()
        by_phase[phase] = [row for row in aligned["joined"]
                           if head(row["server"]["snapshot"]) in accepted]
    same = False
    for first in by_phase[wanted[0]]:
        initial = first["python"]["server_aggro"]["value"]["entities"][0]
        identity = initial["key"]
        matches = {phase: [row["python"]["server_aggro"]["value"]["entities"][0]
                           for row in by_phase[phase]
                           if row["python"]["server_aggro"]["value"]["entities"][0]["key"] == identity
                           and head(row["server"]["snapshot"])[:4] == head(first["server"]["snapshot"])[:4]]
                   for phase in wanted}
        if not all(matches.values()):
            continue
        if scenario == "bbox":
            same = any(_bbox_transition(row, aligned) for row in by_phase["scale"]
                       if row["python"]["server_aggro"]["value"]["entities"][0]["key"] == identity)
        else:
            same = (initial["visual_track_id"] is None
                    and any(e["visual_track_id"] is None for e in matches["untrack"])
                    and any(a["visual_track_id"] != b["visual_track_id"]
                            for a in matches["bot-near"] for b in matches["reload"]))
        if same:
            break
    return dict(scenario=scenario, phase="identity_continuity", passed=same,
                reasons=[] if same else ["identity_or_geometry_transition_missing"])


def evaluate_phase(scenario: str, phase: str, aligned: dict, *, count: int | None = None,
                   presence: str | None = None, expected_status: str = "valid",
                   evidence_limit: int | None = 3) -> dict:
    candidates = [r for r in aligned["joined"]
                  if r["server"].get("scenario_id") == scenario and r["server"].get("phase") == phase]
    reasons = list(aligned["errors"])
    passing = []
    for row in candidates:
        group = row["python"]["server_aggro"]
        issues = list(row["reasons"])
        if group.get("status") != expected_status:
            continue
        entities = [] if group.get("value") is None else group["value"]["entities"]
        if count is not None and len(entities) != count:
            continue
        if scenario == "bbox" and phase == "scale" and not _bbox_transition(row, aligned):
            continue
        if scenario == "path-wall" and row["server"].get("wall_verified") is not True:
            continue
        snapshot = row["server"]["snapshot"]
        expected = row["server"].get("expected_entities", [])
        matched = [e for e in expected if e.get("current_target_uuid") == snapshot["observer_uuid"]
                   and e.get("is_baby") is False and e.get("entity_type") == "minecraft:zombie"
                   and e.get("alive", True) and not e.get("removed", False)]
        if expected_status == "valid" and [wire_entity(e) for e in sorted(matched, key=lambda e:e["entity_uuid"])] != snapshot["entities"]:
            issues.append("fixture_truth_mismatch")
        if presence and not any(e.get("client_presence") == presence for e in entities):
            continue
        if scenario == "dedup-reload" and phase in {"bot-near", "reload"} and not any(e.get("visual_track_id") is not None for e in entities):
            continue
        if scenario == "dedup-reload":
            visible = set(row["python"].get("visible_zombie_track_ids", []))
            linked = {e.get("visual_track_id") for e in entities if e.get("visual_track_id") is not None}
            if phase in {"bot-near", "reload"} and not visible.intersection(linked):
                continue
            if len(entities) + len(visible - linked) != 1:
                issues.append("visual_and_server_identity_did_not_merge_to_one")
        if scenario == "unseen" and any(e.get("visual_track_id") is not None for e in entities):
            issues.append("unseen_has_visual_identity")
        natural = scenario in {"natural-two", "switch-natural", "path-open", "path-wall"}
        if row["server"].get("evidence_kind") != ("natural" if natural else "controlled"):
            issues.append("wrong_target_selection_evidence_kind")
        if phase in {"target-other", "natural-transfer"}:
            other_uuid = row["server"].get("other_uuid") or offline_uuid("MC2PAggroOther")
            if not any(e.get("current_target_uuid") == other_uuid for e in row["server"].get("all_entities", [])):
                continue
        if scenario == "scaled":
            all_entities = row["server"].get("all_entities", [])
            adults = [e for e in all_entities if e.get("is_baby") is False]
            babies = [e for e in all_entities if e.get("is_baby") is True]
            if not adults or not babies or babies[0]["bounding_box"][4]-babies[0]["bounding_box"][1] <= adults[0]["bounding_box"][4]-adults[0]["bounding_box"][1]:
                issues.append("scaled_adult_and_larger_baby_not_proven")
        if scenario == "far" and matched:
            bot = row["server"].get("observer_position")
            if bot is None or not any(sum((a-b)**2 for a,b in zip(e["position"],bot)) > 35**2 for e in matched):
                issues.append("far_object_not_beyond_35_blocks")
        if expected_status == "missing" and group.get("reason_code") != "server_population_changed":
            continue
        if not issues:
            passing.append(row)
        else:
            reasons.extend(issues)
    if not passing:
        reasons.append("no_matching_three_source_evidence")
    # Any contradiction invalidates this phase, even if another frame passed.
    return dict(scenario=scenario, phase=phase, passed=bool(passing) and not reasons,
                reasons=sorted(set(reasons)), aligned_frames=len(candidates),
                evidence_heads=[list(head(r["server"]["snapshot"])) for r in passing[:evidence_limit]],
                latency_ms=[r["latency_ms"] for r in passing if r["latency_ms"] is not None],
                encoded_bytes=sorted({r["encoded_bytes"] for r in passing if r["encoded_bytes"] is not None}))


def evaluate_stream(server_rows, client_rows, python_rows, *, scenario="stream") -> dict:
    aligned = align_evidence(server_rows, client_rows, python_rows)
    stale = [r for r in aligned["joined"] if r["server"].get("scenario_id") == scenario
             and r["python"].get("phase") == "drop-on"
             and r["python"]["server_aggro"].get("status") == "stale"
             and r["python"]["server_aggro"].get("value") is None and not r["reasons"]]
    dropped = [r for r in server_rows if r.get("scenario_id") == scenario and r.get("event") == "dropped"]
    original_fields = ("received_at_client_monotonic_ns", "probe_sent_at_client_monotonic_ns", "echoed_probe_sequence", "client_clock_id")
    preserved = []
    for row in stale:
        metadata = row["python"]["server_aggro"]["metadata"]
        initial = [r for r in aligned["joined"] if head(r["server"]["snapshot"]) == head(metadata)
                   and r["python"]["server_aggro"].get("status") == "valid"
                   and r["python"].get("observation_sequence_id", -1) < row["python"].get("observation_sequence_id", -1)]
        if any(all(metadata[f] == r["python"]["server_aggro"]["metadata"][f] for f in original_fields) for r in initial):
            preserved.append(row)
    passed = any(any(head(d["snapshot"]) != head(r["server"]["snapshot"])
                     and d["snapshot"]["server_tick"] > r["server"]["snapshot"]["server_tick"]
                     for d in dropped) for r in preserved)
    return dict(scenario=scenario, phase="drop-on", passed=passed and not aligned["errors"],
                reasons=[] if passed else ["no_stale_old_sample_with_continuing_server_samples"],
                dropped_samples=len(dropped), stale_observations=len(stale))


def prepare_aggro_artifacts(server_dir: Path, *, record_paths: bool = False) -> dict:
    from scripts.build_fabric_server_observation import build_server_observation
    artifact = build_server_observation()
    # The C1 build creates the separate test-only client jar as well.
    fixture = ROOT / "deployment/fabric-c1-fixture-server/build/libs/mc2p-aggro-client-fixture-0.1.0.jar"
    if not fixture.is_file():
        raise FileNotFoundError("aggro client fixture jar missing after C1 build")
    destination = server_dir / "fixture-artifacts"
    destination.mkdir(exist_ok=True)
    installed = []
    for source in (artifact.named_jar, fixture):
        target = destination / source.name
        before = hashlib.sha256(source.read_bytes()).hexdigest()
        shutil.copyfile(source, target)
        if hashlib.sha256(target.read_bytes()).hexdigest() != before:
            raise ValueError("aggro artifact changed during installation")
        installed.append((str(target.absolute()), before))
    return dict(server_named_jar=installed[0][0], server_sha256=installed[0][1],
                client_fixture_jar=installed[1][0], client_fixture_sha256=installed[1][1],
                observer_uuid=offline_uuid("MC2PProbe"), record_paths=record_paths)


def server_aggro_jvm_args(artifacts: dict) -> list[str]:
    return ["-Dfabric.addMods=" + artifacts["server_named_jar"],
            "-Dmc2p.serverObservation.observers=" + artifacts["observer_uuid"],
            "-Dmc2p.aggroFixture.recordPaths=" + str(artifacts["record_paths"]).lower()]


def client_aggro_jvm_args(artifacts: dict) -> list[str]:
    return ["-Dfabric.addMods=" + artifacts["client_fixture_jar"]]


@dataclass
class HelperClient:
    process: subprocess.Popen
    output: object
    stop_file: Path
    identity: object


def start_helper_client(launch: dict, run_dir: Path, artifacts: dict, *, server_port: int,
                        ipc_port: int, timeout: float, deadline_ns: int) -> HelperClient:
    import psutil
    from mc2p.backends.deployment_transport import ClientProcessIdentity
    from scripts.fabric_deployment_sandbox import JAVA, client_environment, write_argument_file
    directory = run_dir / "aggro-helper"
    directory.mkdir()
    with (directory / "options.txt").open("w", encoding="utf-8", newline="\n") as stream:
        stream.write("pauseOnLostFocus:false\nrenderDistance:2\nmaxFps:20\nenableVsync:false\nskipMultiplayerWarning:true\nsoundCategory_master:0.0\n")
    stop_file = directory / "stop"
    args = ["-Xms128M", "-Xmx768M", *client_aggro_jvm_args(artifacts),
            "-Dmc2p.aggroFixture.helper=true", "-Dmc2p.aggroFixture.helperStopFile=" + str(stop_file),
            *launch["jvm_args"], "-cp", os.pathsep.join(str(ROOT / i["path"]) for i in launch["classpath"]),
            launch["main_class"], "--username", "MC2PAggroOther", "--uuid", offline_uuid("MC2PAggroOther"),
            "--accessToken", "0", "--version", "1.21", "--gameDir", str(directory),
            "--quickPlayMultiplayer", f"127.0.0.1:{server_port}"]
    write_argument_file(directory / "client.args", args)
    env = client_environment(dict(os.environ), token="0"*64, server_port=server_port,
                             ipc_port=ipc_port, session_timeout_seconds=timeout)
    output = (directory / "console.log").open("xb")
    process = subprocess.Popen([str(JAVA), "@" + str(directory / "client.args")], cwd=directory,
        env=env, stdin=subprocess.DEVNULL, stdout=output, stderr=subprocess.STDOUT,
        creationflags=subprocess.CREATE_NO_WINDOW)
    helper = HelperClient(process, output, stop_file,
                          ClientProcessIdentity(process.pid, psutil.Process(process.pid).create_time()))
    write_json_atomic(directory / "identity.json", dict(pid=helper.identity.pid, create_time=helper.identity.create_time))
    try:
        end = min(deadline_ns, time.perf_counter_ns() + 75_000_000_000)
        while time.perf_counter_ns() < end:
            if process.poll() is not None:
                raise RuntimeError("aggro second client exited before join; see helper console")
            if "MC2PAggroOther joined the game" in (run_dir / "server-console.log").read_text("utf-8", errors="replace"):
                return helper
            time.sleep(.05)
        raise TimeoutError("aggro second client join timeout")
    except BaseException:
        stop_helper_client(helper)
        raise


def stop_helper_client(helper: HelperClient) -> dict:
    with helper.stop_file.open("w", encoding="utf-8", newline="\n") as stream:
        stream.write("stop\n")
    graceful = True
    try:
        helper.process.wait(timeout=12)
    except subprocess.TimeoutExpired:
        graceful = False
        from scripts.process_tree import ProcessIdentityV0, capture_registered_tree, terminate_registered_tree
        root = ProcessIdentityV0(helper.identity.pid, helper.identity.create_time)
        tree = capture_registered_tree(root)
        terminate_registered_tree(root, tree.identities)
        helper.process.wait(timeout=10)
    finally:
        helper.output.close()
    return dict(passed=graceful and helper.process.returncode == 0,
                graceful=graceful, return_code=helper.process.returncode)


def _plans(scenario):
    initial_count = 2 if scenario in {"controlled-two", "natural-two", "switch-controlled", "switch-natural"} else 1
    phases = [("initial", None, initial_count, "not_loaded" if scenario == "untracked" else None, "valid")]
    if scenario in {"controlled-two", "natural-two"}:
        phases.append(("clear", "clear", 0, None, "valid"))
    if scenario == "switch-controlled":
        phases.extend((("target-other", "target-other", 1, None, "valid"),
                       ("target-observer", "target-observer", 2, None, "valid")))
    if scenario == "switch-natural":
        phases.append(("natural-transfer", "natural-transfer", 0, None, "valid"))
    if scenario == "stream":
        phases.extend((("drop-on", "drop-on", None, None, "stale"),
                       ("drop-off", "drop-off", 1, None, "valid")))
    if scenario == "dedup-reload":
        phases.extend((("bot-near", "bot-near", 1, "loaded", "valid"),
                       ("untrack", "untrack", 1, "not_loaded", "valid"),
                       ("reload", "reload", 1, "loaded", "valid")))
    if scenario == "server-unload":
        phases.extend((("untrack", "untrack", 1, "not_loaded", "valid"),
                       ("unload", "unload", None, None, "missing")))
    if scenario == "bbox":
        phases.append(("scale", "scale", 1, None, "valid"))
    if scenario == "path-wall":
        phases.append(("wall", "wall", 1, None, "valid"))
    return phases


def run_server_aggro_runtime(runtime, backend, episode: str, directory: Path, deadline: int,
                             *, fixture_writer, fixture_events: Path, world_seed: int):
    from mc2p.contracts.behavior import BehaviorProfileV0
    from mc2p.contracts.observation_request_v3 import ObservationRequestV3
    from mc2p.contracts.task import TaskIntentV0, SuccessCriterionV0, ComparisonOperatorV0
    from mc2p.runtime.trace import trace_projection
    task = TaskIntentV0("aggro-observe", "server_aggro_fixture_observation", "{}",
        (SuccessCriterionV0("observation_received", ComparisonOperatorV0.GREATER_THAN, 0, "frames"),),
        50000, deadline, True, 0.0)
    python_rows, results, diagnostics = [], [], []
    client_file = directory / "server-aggro-client-events.jsonl"
    stream_control = None
    stream_control_file = directory / "server-aggro-stream-control.json"
    try:
        for scenario in SCENARIOS:
            fixture_writer((f"mc2p_aggro_fixture start {scenario} MC2PProbe {world_seed}",
                            "mc2p_aggro_fixture other MC2PAggroOther"))
            if scenario in {"stream", "path-wall"}:
                started = wait_for_scenario_started(fixture_events, scenario, deadline)
                if scenario == "stream":
                    stream_control = dict(token=str(uuid.uuid4()), state="arm",
                                          server_session_id=started["server_session_id"],
                                          min_server_tick=started["server_tick"])
                    write_json_atomic(stream_control_file, stream_control)
            for phase, action, count, presence, status in _plans(scenario):
                if scenario == "stream" and phase == "drop-off":
                    stream_control["state"] = "release"
                    write_json_atomic(stream_control_file, stream_control)
                if action:
                    fixture_writer(("mc2p_aggro_fixture action " + action,))
                end = min(deadline, time.perf_counter_ns() + 25_000_000_000)
                result = dict(scenario=scenario, phase=phase, passed=False, reasons=["phase_timeout"])
                record_chase = scenario == "path-open" or (scenario == "path-wall" and phase == "wall")
                dwell_until = None
                complete = False
                while time.perf_counter_ns() < end:
                    step = runtime.step(task, BehaviorProfileV0(), min(end, time.perf_counter_ns()+5_000_000_000),
                                        observation_request=ObservationRequestV3("navigation_v1"))
                    if step.observation is None:
                        raise RuntimeError(f"aggro observation failed: {step.report}")
                    observation = runtime.observation
                    recorded_epoch_ns = time.time_ns()
                    recorded_monotonic_ns = time.perf_counter_ns()
                    received_epoch_ns = recorded_epoch_ns - (recorded_monotonic_ns - observation.received_at_monotonic_ns)
                    row = dict(scenario=scenario, phase=phase, observation_sequence_id=observation.sequence_id,
                               recorded_at_epoch_ns=recorded_epoch_ns, received_at_epoch_ns=received_epoch_ns,
                               python_received_at_monotonic_ns=observation.received_at_monotonic_ns,
                               visible_zombie_track_ids=[] if observation.perception.value is None else [
                                   e.track_id for e in observation.perception.value.visible_entities if e.entity_type == "minecraft:zombie"],
                               server_aggro=trace_projection(observation.server_aggro))
                    python_rows.append(row)
                    append_jsonl(directory / "server-aggro-python-events.jsonl", row)
                    diagnostic = dict(observation_sequence_id=observation.sequence_id, diagnostics=backend.last_diagnostics)
                    diagnostics.append(diagnostic)
                    append_jsonl(directory / "diagnostics.jsonl", diagnostic)
                    server, client = read_jsonl(fixture_events), read_jsonl(client_file)
                    if status == "stale":
                        result = evaluate_stream(server, client, python_rows)
                    elif scenario == "stream" and phase == "initial":
                        result = evaluate_stream_initial(align_evidence(server, client, python_rows), client, stream_control["token"])
                    else:
                        result = evaluate_phase(scenario, phase, align_evidence(server, client, python_rows),
                                                count=count, presence=presence, expected_status=status)
                    complete, dwell_until = phase_wait_complete(result["passed"], time.perf_counter_ns(), dwell_until,
                                                                 record_chase=record_chase)
                    if complete:
                        acknowledgement = unload_ack_command(result)
                        if acknowledgement is not None:
                            fixture_writer((acknowledgement,))
                        break
                result = complete_phase_result(result, record_chase=record_chase, complete=complete)
                results.append(result)
                write_json_atomic(directory / "server-aggro-progress.json", results)
            fixture_writer(("mc2p_aggro_fixture stop",))
    finally:
        if stream_control is not None:
            stream_control["state"] = "release"
            write_json_atomic(stream_control_file, stream_control)
        fixture_writer(("mc2p_aggro_fixture stop",))
    # Check cross-phase identity and geometry, rather than just individual counts.
    aligned = align_evidence(read_jsonl(fixture_events), read_jsonl(client_file), python_rows)
    for scenario in ("bbox", "dedup-reload"):
        results.append(evaluate_identity_continuity(scenario, aligned))
    server_rows = read_jsonl(fixture_events)
    path_recording = any(r.get("path_recording") is True for r in server_rows)
    if path_recording:
        for scenario in ("path-open", "path-wall"):
            present = [r for r in server_rows if r.get("scenario_id") == scenario
                       and r.get("event") == "path_changed" and r.get("path_present") is True]
            ticks = [r for r in server_rows if r.get("scenario_id") == scenario and r.get("event") == "path_tick"]
            recorded = bool(present and ticks)
            results.append(dict(scenario=scenario, phase="path_recording", passed=recorded,
                                reasons=[] if recorded else ["raw_path_evidence_missing"]))
    report = dict(schema_version="mc2p.server-aggro-fabric.v1", scenarios=results,
                  latency_clock="same-host Unix wall clock; server millisecond resolution; diagnostic only",
                  passed=all(r["passed"] for r in results),
                  path_recording=path_recording,
                  combat_events={kind:sum(r.get("event") == kind for r in server_rows) for kind in ("attack", "damage")},
                  paths="optional fixture recording only; no path analysis")
    write_json_atomic(directory / "server-aggro-summary.json", report)
    checks = [dict(name=f"aggro:{r['scenario']}:{r['phase']}", passed=r["passed"]) for r in results]
    return report, diagnostics, checks
