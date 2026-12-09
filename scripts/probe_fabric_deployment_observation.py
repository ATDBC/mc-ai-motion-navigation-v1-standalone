"""Supervised local vanilla server + independent Fabric client Runtime/reconnect probe."""
from __future__ import annotations

import argparse
from dataclasses import asdict, replace
import hashlib
import json
import math
import os
from pathlib import Path
import runpy
import secrets
import shutil
import socket
import subprocess
import sys
import time
import traceback
import uuid

ROOT = Path(__file__).resolve().parents[1]
if __package__ in {None, ""}:
    sys.path.insert(0, str(ROOT))

import psutil
from mc2p.backends.deployment_transport import ClientProcessIdentity, DeploymentTransport
from mc2p.backends.fabric_behavior import FabricBehaviorBackendV1
from mc2p.contracts.action import ActionPriorityV0
from mc2p.contracts.action_v1 import ActionIntentV1, MovementV1, LookV1, OpenInventoryV1, CloseScreenV1, ClickSlotV1, SelectHotbarV1
from mc2p.contracts.action_receipt import behavior_receipt_from_mapping
from mc2p.contracts.behavior import BehaviorProfileV0
from mc2p.contracts.observation_request_v3 import OBSERVATION_V3, ObservationRequestV3
from mc2p.contracts.reset import ResetRequestV0
from mc2p.contracts.task import TaskIntentV0, SuccessCriterionV0, ComparisonOperatorV0
from mc2p.runtime.player_runtime_v1 import PlayerRuntimeV1
from mc2p.runtime.async_trace import BoundedAsyncTraceWriter
from mc2p.runtime.trace import JsonlTraceWriterV0, trace_projection
from mc2p.skills.perception_needs import PerceptionConfig
from scripts.control_probe_core import append_jsonl, write_json_atomic
from scripts.combat_input_timing import summarize_input_application_timing
from scripts.client_time_evidence import export_runtime_time_evidence
from scripts.experiment_storage import drop_fabric_server_binaries
from scripts.fabric_deployment_launch import export_launch, inspect_launch, verify_assets, _hash
from scripts.build_fabric_deployment_probe import (
    select_probe_gradle_home, validate_probe_gradle_home,
)
from scripts.fabric_deployment_sandbox import JAVA, SERVER_SHA1, prepare_server, write_argument_file, client_environment
from scripts.fabric_container_scenario import run_container_scenario, evaluate_container, evaluate_container_reconnect
from scripts.bounded_process import run_bounded_process, make_run_id
from scripts.formal_observation_v3_evidence import (
    formal_observation_violations,
    validate_formal_observations_v3,
)
from scripts.fabric_runtime_smoke_evidence import (
    STAGES as RUNTIME_STAGES,
    evaluate_stages,
)
from scripts.process_tree import ProcessIdentityV0, terminate_registered_tree
from scripts.visibility_fixture_world import _no_links, build_visibility_fixture, install_visibility_fixture

PROXY_ARGS = ["-Dhttp.proxyHost=127.0.0.1", "-Dhttp.proxyPort=7897", "-Dhttps.proxyHost=127.0.0.1",
              "-Dhttps.proxyPort=7897", "-Dhttp.nonProxyHosts=localhost|127.*|[::1]|repo.huaweicloud.com"]
_FULL_MATRIX_TRIAL_COUNT = 800
_DEFAULT_PROBE_TIMEOUT_SECONDS = 240.0
_DEFAULT_FULL_MATRIX_TIMEOUT_SECONDS = 1200.0
_D165_MATERIAL_SCRIPT = "scripts/d165_material_trajectories.py"


def finalize_combat_input_timing(
    directory: Path, stages: dict, checks: list[dict], prefix: str,
) -> None:
    """Replace the pending gate only after Runtime has sealed its trace."""
    filenames = {
        "c1b": "c1-moving-melee-summary.json",
        "c1c": "c1-external-motion-summary.json",
        "b12b": "b12b-partial-combat-runtime.json",
    }
    fixture_waits = []
    waits_filenames = {
        "c1b": "c1-moving-melee-fixture-waits.jsonl",
        "c1c": "c1-external-motion-fixture-waits.jsonl",
        "b12b": "b12b-fixture-waits.jsonl",
    }
    if prefix in waits_filenames:
        waits_path = directory / waits_filenames[prefix]
        if waits_path.is_file():
            fixture_waits = [json.loads(line) for line in waits_path.read_text("utf-8").splitlines()]
    options = {"fixture_waits": fixture_waits}
    if prefix in {"c1b", "c1c", "b12b"}:
        options["trial_windows"] = [
            row.get("input_timing_window") for row in stages.get("trials", ())
            if row.get("fixture_valid") is not False
            and row.get("terminal_state") != "fixture_rejected"
        ]
    timing = summarize_input_application_timing(directory / "runtime-trace/trace", **options)
    summary = stages if prefix == "b12b" else stages["summary"]
    summary["input_application_timing"] = timing
    check = {"name": prefix + "_input_application_timing", "passed": timing["passed"] is True}
    for index, previous in enumerate(checks):
        if previous["name"] == check["name"]:
            checks[index] = check
            break
    else:
        checks.append(check)
    write_json_atomic(directory / filenames[prefix], summary)


def minimum_full_matrix_timeout_seconds(shard_count: int) -> int:
    """Reserve startup time plus a conservative wall-clock share per trial."""
    if type(shard_count) is not int or not 1 <= shard_count <= 64:
        raise ValueError("full matrix shard count must be in [1, 64]")
    selected_trials = math.ceil(_FULL_MATRIX_TRIAL_COUNT / shard_count)
    return 120 + 4 * selected_trials


DEPLOYMENT_BASE_SOURCES = (
    "scripts/probe_fabric_deployment_observation.py",
    "scripts/surface_perception_cost_runtime.py",
    "scripts/visual_air_runtime.py",
    "scripts/bounded_process.py",
    "scripts/process_tree.py",
    "scripts/formal_observation_v3_evidence.py",
    "scripts/formal_observation_v3_trace.py",
    "scripts/fabric_runtime_smoke_evidence.py",
    "scripts/build_fabric_deployment_probe.py",
    "scripts/fabric_deployment_launch.py",
    "scripts/fabric_deployment_sandbox.py",
    "mc2p/backends/deployment_transport.py",
    "mc2p/backends/fabric_behavior.py",
    "mc2p/backends/client_behavior_payload.py",
    "mc2p/backends/client_observation_payload_v3.py",
    "mc2p/runtime/player_runtime_v1.py",
    "mc2p/contracts/observation_v3.py",
)
B03_SOURCES = (
    "mc2p/motion_nav/fixed_route.py",
    "mc2p/motion_nav/geometry.py",
    "mc2p/motion_nav/ground_motion.py",
    "mc2p/motion_nav/runtime_adapter.py",
    "mc2p/motion_nav/observed_block_adapter.py",
    "scripts/fixed_route_runtime_core.py",
    "config/motion-navigation/ordinary-ground-v1.json",
)
B03_SHAPE_SOURCES = (
    "mc2p/motion_nav/shape_trials.py",
    "scripts/fixed_route_shape_runtime.py",
)
B04_SOURCES = (
    "mc2p/motion_nav/known_map_planner.py",
    "mc2p/motion_nav/planner_worker.py",
    "mc2p/motion_nav/route_admission.py",
)
B05_CALIBRATION_SOURCES = (
    "scripts/jump_up_calibration_runtime.py",
    "mc2p/motion_nav/jump_up.py",
    "config/motion-navigation/jump-up-v1.json",
)
B06_MATERIAL_SOURCES = (
    "scripts/b06_ordinary_material_runtime.py",
    "mc2p/motion_nav/block_motion_traits.py",
    "mc2p/motion_nav/environment_identity.py",
    "mc2p/motion_nav/movement_transition.py",
    "config/motion-navigation/environment-v1.json",
    "config/motion-navigation/block-motion-facts-1_21.json",
    "config/motion-navigation/vanilla-block-registry-1_21.json",
    "config/motion-navigation/ordinary-ground-b06-v1.json",
    "config/motion-navigation/jump-up-b06-v1.json",
)
B07_STEP_SOURCES = (
    "scripts/step_transition_runtime.py",
    "mc2p/motion_nav/support_surfaces.py",
    "mc2p/motion_nav/step_transition.py",
    "config/motion-navigation/step-b07-v1.json",
)
B08_GROUND_MODE_SOURCES = (
    "scripts/ground_modes_runtime.py",
    "mc2p/motion_nav/ground_modes.py",
    "config/motion-navigation/ground-modes-b08-v1.json",
)
B09_AIR_MOTION_SOURCES = (
    "mc2p/motion_nav/air_motion.py",
    "mc2p/motion_nav/jump_gap.py",
    "mc2p/motion_nav/controlled_drop.py",
    "config/motion-navigation/air-motions-b09-v1.json",
)
NAVIGATION_SESSION_SOURCES = (
    "mc2p/motion_nav/navigation_session.py",
    "mc2p/motion_nav/execution_supervisor.py",
    "mc2p/motion_nav/navigation_handoff.py",
    "mc2p/motion_nav/goal_motion.py",
    "mc2p/motion_nav/planning_coordinator.py",
    "mc2p/motion_nav/navigation_owners.py",
    "mc2p/skills/navigation_session_driver.py",
    "mc2p/motion_nav/known_map_planner.py",
    "mc2p/motion_nav/planner_worker.py",
    "mc2p/motion_nav/route_admission.py",
    "mc2p/motion_nav/action_route.py",
    "mc2p/motion_nav/action_route_executor.py",
    "mc2p/motion_nav/motion_coordination.py",
    "mc2p/motion_nav/motion_worker.py",
    "mc2p/motion_nav/runtime_adapter.py",
    "mc2p/motion_nav/support_surfaces.py",
    "mc2p/motion_nav/ground_motion.py",
    "mc2p/motion_nav/ground_modes.py",
    "mc2p/motion_nav/step_transition.py",
    "mc2p/motion_nav/jump_up.py",
    "mc2p/motion_nav/air_motion.py",
    "mc2p/motion_nav/movement_transition.py",
    "mc2p/motion_nav/physics_adapter.py",
    "config/motion-navigation/environment-v1.json",
    "config/motion-navigation/block-motion-facts-1_21.json",
    "config/motion-navigation/vanilla-block-registry-1_21.json",
    "config/motion-navigation/ordinary-ground-b07-v1.json",
    "config/motion-navigation/jump-up-b06-v1.json",
    "config/motion-navigation/step-b07-v1.json",
    "config/motion-navigation/ground-modes-b08-v1.json",
    "config/motion-navigation/air-motions-b09-v1.json",
)
B10_GAP_SOLVER_SOURCES = (
    "scripts/b10_gap_solver_runtime.py",
    *NAVIGATION_SESSION_SOURCES,
    "mc2p/motion_nav/motion_candidate.py",
    "mc2p/motion_nav/motion_solver.py",
    "mc2p/motion_nav/online_motion.py",
    "mc2p/motion_nav/physics_adapter.py",
    "mc2p/motion_nav/physics_1_21.py",
)
CONTINUOUS_HEIGHT_SOURCES = (
    "scripts/continuous_height_runtime.py",
    "tests/sim/manifests/continuous-height-full-matrix.json",
    *NAVIGATION_SESSION_SOURCES,
    "mc2p/motion_nav/ground_traversal.py",
    "mc2p/motion_nav/motion_candidate.py",
    "mc2p/motion_nav/motion_solver.py",
    "mc2p/motion_nav/motion_risk.py",
    "mc2p/motion_nav/online_motion.py",
    "mc2p/motion_nav/physics_1_21.py",
    "config/motion-navigation/verified-height-transitions-v1.json",
)
B11_WORLD_CHANGE_SOURCES = (
    "scripts/b11_world_change_runtime.py",
    "scripts/r27_world_change_stop_runtime.py",
    "scripts/r27_placement_runtime.py",
    "scripts/r27_successor_gap_runtime.py",
    "scripts/r25_planning_information_runtime.py",
    *NAVIGATION_SESSION_SOURCES,
    "mc2p/motion_nav/bridge_planner.py",
    "mc2p/motion_nav/world_interaction.py",
    "mc2p/skills/block_placement_driver.py",
    "mc2p/skills/navigation_session_driver.py",
    "mc2p/skills/world_change_navigation_driver.py",
)
R25_PLANNING_INFORMATION_SOURCES = (
    "scripts/r25_planning_information_runtime.py",
    *NAVIGATION_SESSION_SOURCES,
)
INPUT_BUFFER_IDLE_SOURCES = (
    "scripts/input_buffer_idle_runtime.py",
)
DAMAGE_SOURCE_SOURCES = (
    "mc2p/contracts/observation_v3.py",
    "mc2p/backends/client_observation_payload_v3.py",
    "mc2p/backends/runtime_overlays/mc121_observation/ClientDamageEventBuffer.java",
    "mc2p/backends/runtime_overlays/mc121_observation/ClientObservationCollector.java",
    "deployment/fabric-observation-probe/src/main/java/com/mc2p/deployment/mixin/ClientDamagePacketMixin.java",
    "deployment/fabric-observation-probe/src/main/resources/mc2p-deployment.mixins.json",
)
C1_MELEE_CORE_SOURCES = (
    *NAVIGATION_SESSION_SOURCES,
    *DAMAGE_SOURCE_SOURCES,
    "mc2p/skills/fixed_melee.py",
    "mc2p/skills/melee_strike_driver.py",
    "mc2p/skills/attack_evidence.py",
    "mc2p/skills/attack_evidence_replay.py",
    "mc2p/skills/targeting.py",
    "mc2p/skills/control_capabilities.py",
    "mc2p/contracts/action_v1.py",
    "mc2p/contracts/observation_v2.py",
    "mc2p/runtime/async_trace.py",
    "scripts/c1_melee_evidence.py",
    "mc2p/backends/runtime_overlays/mc121_actions/ClientBehaviorExecutor.java",
    "mc2p/backends/runtime_overlays/mc121_observation/ClientEntityIndex.java",
    "config/motion-navigation/c1-control-capability-v1.json",
)
C1_MOVING_MELEE_SOURCES = (
    *C1_MELEE_CORE_SOURCES,
    "mc2p/contracts/observation_request_v3.py",
    "mc2p/contracts/observation_v3.py",
    "mc2p/backends/client_observation_payload_v3.py",
    "mc2p/backends/fabric_behavior.py",
    "mc2p/skills/engagement_memory.py",
    "mc2p/skills/combat_aim.py",
    "mc2p/skills/entity_frame.py",
    "mc2p/skills/gaze_arbiter.py",
    "mc2p/skills/reach.py",
    "mc2p/skills/stand_policy.py",
    "mc2p/skills/target_track.py",
    "mc2p/skills/exploration_decisions.py",
    "mc2p/skills/exploration_step.py",
    "mc2p/skills/follow_trail.py",
    "mc2p/skills/follow_tracking.py",
    "mc2p/skills/gaze_controller.py",
    "mc2p/skills/interaction_selection.py",
    "mc2p/skills/navigation_memory.py",
    "mc2p/skills/navigation_views.py",
    "mc2p/skills/standoff.py",
    "mc2p/skills/melee_strike_driver.py",
    "mc2p/skills/moving_melee.py",
    "mc2p/skills/moving_melee_driver.py",
    "scripts/c1_moving_melee_runtime.py",
    "mc2p/runtime/gc_policy.py",
    "scripts/c1_moving_melee_evidence.py",
    "scripts/combat_input_timing.py",
    "scripts/build_fabric_c1_fixture.py",
    "deployment/fabric-c1-fixture-server/src/main/java/com/mc2p/fixture/C1FixtureServer.java",
)
C1_MELEE_JUMP_SOURCES = (
    *C1_MOVING_MELEE_SOURCES,
    "scripts/c1_melee_jump_runtime.py",
    "scripts/d122_fabric_timing.py",
)
C1_EXTERNAL_MOTION_SOURCES = (
    *C1_MOVING_MELEE_SOURCES,
    "mc2p/motion_nav/external_motion.py",
    "mc2p/motion_nav/external_motion_recovery.py",
    "mc2p/skills/external_motion_recovery_driver.py",
    "mc2p/backends/runtime_overlays/mc121_actions/ClientBehaviorInput.java",
    "mc2p/backends/runtime_overlays/mc121_observation/ClientObservationCollector.java",
    "scripts/c1_external_motion_runtime.py",
    "scripts/c1_external_motion_evidence.py",
)
C1R_CONTROL_FRAME_SOURCES = (
    *C1_MELEE_CORE_SOURCES,
    "mc2p/contracts/intent_source.py",
    "mc2p/contracts/observation_request_v3.py",
    "mc2p/runtime/arbiter_v1.py",
    "mc2p/runtime/player_runtime_v1.py",
    "mc2p/skills/combat_aim.py",
    "mc2p/skills/melee_strike_driver.py",
    "mc2p/backends/runtime_overlays/mc121_actions/ClientActionRequest.java",
    "mc2p/backends/runtime_overlays/mc121_actions/ClientOperationCompatibility.java",
    "mc2p/backends/runtime_overlays/mc121_actions/ClientBehaviorInput.java",
    "mc2p/backends/runtime_overlays/mc121_diagnostics/ClientControlDiagnostics.java",
    "scripts/c1r_control_frame_runtime.py",
)
B12A_ATTACK_EVIDENCE_SOURCES = (
    *C1_MELEE_CORE_SOURCES,
    "scripts/b12_attack_evidence_runtime.py",
    "scripts/b12a_fabric_runtime.py",
)
B12B_PARTIAL_COMBAT_SOURCES = (
    *C1_MOVING_MELEE_SOURCES,
    "mc2p/contracts/intent_source.py",
    "mc2p/contracts/observation_request_v3.py",
    "mc2p/runtime/arbiter_v1.py",
    "mc2p/runtime/player_runtime_v1.py",
    "mc2p/motion_nav/navigation_session.py",
    "mc2p/skills/navigation_session_driver.py",
    "mc2p/backends/runtime_overlays/mc121_diagnostics/ClientControlDiagnostics.java",
    "scripts/b12b_partial_combat_runtime.py",
)


def frozen_deployment_sources(*, b03_fixed_route_probe: bool,
                              b03_shape_probe: bool = False,
                              r25_planning_information_probe: bool = False,
                              b05_jump_calibration_probe: bool = False,
                              b07_step_probe: bool = False,
                              b08_ground_modes_probe: bool = False,
                              d165_material_physics_probe: bool = False,
                              b10_gap_solver_probe: bool = False,
                              continuous_height_probe: bool = False,
                              b11_world_change_probe: bool = False,
                              input_buffer_idle_probe: bool = False,
                              c1_moving_melee_probe: bool = False,
                              c1_melee_jump_probe: bool = False,
                              c1_external_motion_probe: bool = False,
                              c1r_control_frame_probe: bool = False,
                              b12a_attack_evidence_probe: bool = False,
                              b12b_partial_combat_probe: bool = False,
                              t263_corridor_probe: bool = False,
                              shield_hold_probe: bool = False,
                              sound_probe: bool = False,
                              ranged_weapon_probe: bool = False) -> dict[str, str]:
    sources = {name: _hash(ROOT / name) for name in DEPLOYMENT_BASE_SOURCES}
    if b03_fixed_route_probe or b03_shape_probe:
        sources.update({name: _hash(ROOT / name) for name in B03_SOURCES})
    if b03_shape_probe:
        sources.update({name: _hash(ROOT / name) for name in B03_SHAPE_SOURCES})
    if r25_planning_information_probe:
        sources.update({name: _hash(ROOT / name) for name in (
            *B03_SOURCES, *B04_SOURCES, *R25_PLANNING_INFORMATION_SOURCES,
        )})
    if b05_jump_calibration_probe:
        sources.update({name: _hash(ROOT / name) for name in (*B03_SOURCES, *B05_CALIBRATION_SOURCES)})
    if b07_step_probe:
        sources.update({name: _hash(ROOT / name) for name in (
            *B03_SOURCES, *B06_MATERIAL_SOURCES, *B07_STEP_SOURCES,
        )})
    if b08_ground_modes_probe:
        sources.update({name: _hash(ROOT / name) for name in (
            *B03_SOURCES, *B06_MATERIAL_SOURCES, *B08_GROUND_MODE_SOURCES,
        )})
    if d165_material_physics_probe:
        sources.update({name: _hash(ROOT / name) for name in (
            _D165_MATERIAL_SCRIPT,
            "mc2p/backends/runtime_overlays/mc121_diagnostics/ClientPhysicsTickDiagnostics.java",
        )})
    if b10_gap_solver_probe:
        sources.update({name: _hash(ROOT / name) for name in (
            *B03_SOURCES, *B09_AIR_MOTION_SOURCES, *B10_GAP_SOLVER_SOURCES,
        )})
    if continuous_height_probe:
        sources.update({name: _hash(ROOT / name) for name in (
            *B03_SOURCES, *B09_AIR_MOTION_SOURCES, *CONTINUOUS_HEIGHT_SOURCES,
        )})
    if b11_world_change_probe:
        sources.update({name: _hash(ROOT / name) for name in (
            *B03_SOURCES, *B04_SOURCES, *B09_AIR_MOTION_SOURCES,
            *B11_WORLD_CHANGE_SOURCES,
        )})
    if input_buffer_idle_probe:
        sources.update({name: _hash(ROOT / name) for name in INPUT_BUFFER_IDLE_SOURCES})
    if c1_moving_melee_probe:
        sources.update({name: _hash(ROOT / name) for name in C1_MOVING_MELEE_SOURCES})
    if c1_melee_jump_probe:
        sources.update({name: _hash(ROOT / name) for name in C1_MELEE_JUMP_SOURCES})
    if c1_external_motion_probe:
        sources.update({name: _hash(ROOT / name) for name in C1_EXTERNAL_MOTION_SOURCES})
    if t263_corridor_probe:
        sources.update({name: _hash(ROOT / name) for name in (
            *C1_EXTERNAL_MOTION_SOURCES, "scripts/t263_knockback_corridor_runtime.py",
            "scripts/t263_summarize.py", "scripts/continuous_height_runtime.py",
        )})
    if c1r_control_frame_probe:
        sources.update({name: _hash(ROOT / name) for name in C1R_CONTROL_FRAME_SOURCES})
    if b12a_attack_evidence_probe:
        sources.update({name: _hash(ROOT / name) for name in B12A_ATTACK_EVIDENCE_SOURCES})
    if b12b_partial_combat_probe:
        sources.update({name: _hash(ROOT / name) for name in B12B_PARTIAL_COMBAT_SOURCES})
    if shield_hold_probe:
        sources.update({name: _hash(ROOT / name) for name in (
            "config/combat/weapons-v1.json",
            "mc2p/contracts/action_v1.py",
            "mc2p/motion_nav/hand.py",
            "mc2p/motion_nav/physics_1_21.py",
            "mc2p/motion_nav/evidence/physics_validation.py",
            "config/motion-navigation/block-motion-facts-1_21.json",
            "mc2p/backends/runtime_overlays/mc121_actions/ClientActionRequest.java",
            "mc2p/backends/runtime_overlays/mc121_actions/ClientBehaviorExecutor.java",
            "mc2p/backends/runtime_overlays/mc121_actions/ClientRequestGate.java",
            "mc2p/backends/runtime_overlays/mc121_actions/ClientUseLease.java",
            "scripts/c1_external_motion_runtime.py",
            "scripts/build_fabric_c1_fixture.py",
            "deployment/fabric-c1-fixture-server/src/main/java/com/mc2p/fixture/C1FixtureServer.java",
        )})
    if ranged_weapon_probe:
        sources.update({name: _hash(ROOT / name) for name in (
            "scripts/ranged_weapon_probe.py",
            "scripts/build_fabric_c1_fixture.py",
            "deployment/fabric-c1-fixture-server/src/main/java/com/mc2p/fixture/EntityTruthFixture.java",
            "mc2p/motion_nav/hand.py",
            "mc2p/contracts/observation_v2.py",
            "mc2p/backends/client_observation_payload.py",
            "mc2p/backends/runtime_overlays/mc121_actions/ClientBehaviorExecutor.java",
            "mc2p/backends/runtime_overlays/mc121_actions/ClientUseLease.java",
            "mc2p/backends/runtime_overlays/mc121_observation/ClientObservationCollector.java",
        )})
    if sound_probe:
        sources.update({path.relative_to(ROOT).as_posix(): _hash(path) for path in (
            ROOT / "config/perception/sounds-v1.json",
            ROOT / "mc2p/perception/sound_profile.py",
            ROOT / "scripts/build_fabric_c1_fixture.py",
            ROOT / "mc2p/contracts/observation_v3.py",
            ROOT / "mc2p/backends/client_observation_payload_v3.py",
            *sorted((ROOT / "mc2p/backends/runtime_overlays/mc121_observation").glob("*Sound*.java")),
            *sorted((ROOT / "deployment/fabric-observation-probe/src/main/java/com/mc2p/deployment/mixin").glob("*Sound*.java")),
        )})
    return sources


def create_deployment_backend(transport, identity, token: str, server_port: int, *,
                              d138_continuity: bool = False,
                              melee_navigation: bool = False):
    """D138 and melee navigation need action windows and preinstalled tails."""
    action_options = ({"requested_action_schema": "mc2p.client_action.v3"}
                      if d138_continuity or melee_navigation else {})
    return FabricBehaviorBackendV1(transport=transport, client_identity=identity, token=token,
                                   server_port=server_port, observation_schema_version=OBSERVATION_V3,
                                   **action_options)


def port_free(port: int) -> bool:
    with socket.socket() as handle:
        try:
            handle.bind(("127.0.0.1", port))
            return True
        except OSError:
            return False


def validate_connection_evidence(value: dict, *, server_port: int, ipc_port: int) -> bool:
    try:
        server, client, peer = value["server_identity"], value["client_identity"], value["peer_proof"]
        for identity in (server, client):
            ClientProcessIdentity(**identity)
        outgoing, incoming = value["client_game_connection"], value["server_game_connection"]
        return (server["pid"] != client["pid"] and client["pid"] == peer["pid"]
            and client["create_time"] == peer["create_time"]
            and list(peer["controller_address"]) == ["127.0.0.1", ipc_port]
            and peer["client_address"][0] == "127.0.0.1"
            and list(value["server_listener"]) == list(outgoing["remote"]) == ["127.0.0.1", server_port]
            and outgoing["local"][0] == "127.0.0.1"
            and incoming["local"] == outgoing["remote"] and incoming["remote"] == outgoing["local"])
    except (KeyError, TypeError, ValueError, IndexError):
        return False


def evaluate_trace(records: list[dict], rows: list[dict], *, server_port: int,
                   expected_steps: int = 28, require_gui_attempts: bool = True) -> list[dict]:
    if type(expected_steps) is not int or not 1 <= expected_steps <= 8000:
        raise ValueError("expected Runtime step count must be within 1..8000")
    try:
        reset = [r["payload"]["result"] for r in records if r["record_type"] == "reset"]
        steps = [r["payload"] for r in records if r["record_type"] == "step"]
        obs = [r["observation"] for r in reset] + [r["backend_result"]["observation"] for r in steps]
        receipts = [behavior_receipt_from_mapping(r["backend_result"]["receipt"]) for r in steps]
        dispatch = [r["payload"]["decision"] for r in records if r["record_type"] == "dispatch"]
        order = [r["record_type"] for r in records if r["record_type"] in {"reset", "dispatch", "step"}]
        checks = dict(
            one_reset_28_runtime_steps=len(reset) == 1 and len(steps) == len(dispatch) == expected_steps
                and dispatch == [r["decision"] for r in steps] and order == ["reset"] + ["dispatch", "step"] * expected_steps,
            exact_continuous_v3=len(obs) == expected_steps + 1 and not validate_formal_observations_v3(obs)
                and [o["sequence_id"] for o in obs] == list(range(expected_steps + 1)) and len({o["episode_id"] for o in obs}) == 1
                and all(o["source_backend"] == "fabric" and o["is_dead"]["value"] is False for o in obs),
            separate_monotonic_client_samples=len({o["client_sample"]["clock_id"] for o in obs}) == 1
                and all(a["client_sample"]["completed_at_monotonic_ns"] <= b["client_sample"]["started_at_monotonic_ns"] for a, b in zip(obs, obs[1:])),
            exact_action_receipt_association=len(receipts) == expected_steps and all(
                p["decision"]["action"]["schema_version"] == "mc2p.action-snapshot.v1"
                and p["decision"]["action"]["request_sequence_id"] == i == receipts[i].request_sequence_id
                and p["decision"]["action"]["observation_sequence_id"] == i
                and p["decision"]["action"]["episode_id"] == receipts[i].episode_id == obs[i + 1]["episode_id"]
                and obs[i + 1]["request_sequence_id"] == i and receipts[i].generation_id == i + 1
                and receipts[i].world_tick == obs[i + 1]["world_time_ticks"]["value"]
                and receipts[i].on_client_thread and receipts[i].status != "idle"
                and receipts[i].action_keyboard_callbacks == receipts[i].action_mouse_callbacks == receipts[i].handled_screen_render_completions == 0
                for i, p in enumerate(steps)),
            normal_input_ticks_continue=bool(receipts) and receipts[0].input_samples >= 1
                and all(a.input_samples < b.input_samples for a, b in zip(receipts, receipts[1:])),
            no_image_fields_or_binary_projection=not formal_observation_violations(records, path="trace"),
            continuous_zero_image_diagnostics=len(rows) == len(obs) == expected_steps + 1 and all(
                row["episode_id"] == obs[i]["episode_id"] and row["observation_sequence_id"] == i
                and row["diagnostics"]["schema_version"] in {
                    "mc2p.deployment_diagnostics.v1",
                    "mc2p.deployment_diagnostics.v2",
                }
                and row["diagnostics"]["remote_address"] == f"127.0.0.1:{server_port}"
                and row["diagnostics"]["has_integrated_server"] is False
                and row["diagnostics"]["window_recorded"] is True
                and row["diagnostics"]["window_visible"] is row["diagnostics"]["window_visible_at_creation"] is False
                and all(type(row["diagnostics"][key]) is int and row["diagnostics"][key] >= 0
                    for key in ("client_tick", "world_render_attempts", "gui_render_attempts"))
                and all(type(row["diagnostics"][key]) is int and row["diagnostics"][key] == 0 for key in
                    ("world_render_completions", "gui_render_completions", "framebuffer_capture_attempts", "image_encode_attempts"))
                for i, row in enumerate(rows))
                and all(a["diagnostics"]["client_tick"] < b["diagnostics"]["client_tick"]
                    and a["diagnostics"]["world_render_attempts"] <= b["diagnostics"]["world_render_attempts"]
                    and a["diagnostics"]["gui_render_attempts"] <= b["diagnostics"]["gui_render_attempts"]
                    for a, b in zip(rows, rows[1:]))
                and rows[-1]["diagnostics"]["world_render_attempts"]
                    > rows[0]["diagnostics"]["world_render_attempts"]
                and (not require_gui_attempts
                     or rows[-1]["diagnostics"]["gui_render_attempts"]
                        > rows[0]["diagnostics"]["gui_render_attempts"]),
        )
        if expected_steps != 28:
            checks[f"one_reset_{expected_steps}_runtime_steps"] = checks.pop("one_reset_28_runtime_steps")
        return [{"name": name, "passed": bool(value)} for name, value in checks.items()]
    except (KeyError, TypeError, ValueError, IndexError) as error:
        return [{"name": "well_formed_deployment_trace", "passed": False, "detail": str(error)}]


def finalize_result(worker: dict, supervision, ports_free: bool) -> dict:
    result = dict(worker)
    okay = (worker.get("status") == "passed" and worker.get("primary_failure") is None
        and worker.get("cleanup_failures") == [] and bool(worker.get("checks"))
        and all(c.get("passed") is True for c in worker["checks"])
        and supervision.return_code == 0 and supervision.primary_failure is None
        and not supervision.cleanup_failures and supervision.process_stopped and ports_free)
    result.update(status="passed" if okay else "failed", parent_supervision=trace_projection(supervision), ports_free=ports_free)
    if not okay:
        # A cleanup failure makes the batch fail, but it is not the execution's
        # primary failure. Preserve None for cleanup-only outcomes so callers
        # can inspect the typed secondary list directly.
        primary = worker.get("primary_failure") or supervision.primary_failure
        if primary is None and supervision.return_code != 0:
            primary = "parent_process_failed_without_primary"
        evidence_failed = (
            not worker.get("checks")
            or not all(c.get("passed") is True for c in worker.get("checks", ()))
        )
        if primary is None and evidence_failed:
            primary = "worker_evidence_failed"
        result["primary_failure"] = primary
    result["cleanup_failures"] = list(worker.get("cleanup_failures", [])) + list(supervision.cleanup_failures)
    return result


def _live(identity: ClientProcessIdentity) -> psutil.Process:
    process = psutil.Process(identity.pid)
    if process.create_time() != identity.create_time or not process.is_running():
        raise RuntimeError("registered JVM identity changed")
    return process


def _connection_proof(server, client, peer, server_port):
    outgoing = [item for item in _live(client).net_connections(kind="tcp4")
                if tuple(item.raddr) == ("127.0.0.1", server_port) and item.status == psutil.CONN_ESTABLISHED]
    server_connections = _live(server).net_connections(kind="tcp4")
    listeners = [item for item in server_connections if tuple(item.laddr) == ("127.0.0.1", server_port) and item.status == psutil.CONN_LISTEN]
    if len(outgoing) != 1 or len(listeners) != 1:
        raise RuntimeError("independent server/client OS connection evidence is missing")
    connection = outgoing[0]
    incoming = [item for item in server_connections if tuple(item.laddr) == tuple(connection.raddr)
                and tuple(item.raddr) == tuple(connection.laddr) and item.status == psutil.CONN_ESTABLISHED]
    if len(incoming) != 1:
        raise RuntimeError("server has no matching client connection")
    return dict(server_identity=asdict(server), client_identity=asdict(client), peer_proof=peer,
        server_listener=list(listeners[0].laddr),
        client_game_connection=dict(local=list(connection.laddr), remote=list(connection.raddr)),
        server_game_connection=dict(local=list(incoming[0].laddr), remote=list(incoming[0].raddr)))


def _exception_details(error: BaseException) -> dict:
    return dict(type=type(error).__name__, message=str(error),
                traceback=''.join(traceback.format_exception(error)))


def _stop(process, identity, *, server: bool = False) -> dict:
    graceful = False
    errors = []
    cleanup = None
    if identity is None:
        errors.append(dict(stage="identity_registration", type="MissingProcessIdentity"))
        try:
            # Windows Popen owns a native process HANDLE, not a looked-up PID.
            # This closes the narrow Popen -> psutil registration failure window.
            if os.name != "nt":
                raise RuntimeError("owned-handle cleanup requires Windows")
            if process.poll() is None:
                process.terminate()
            process.wait(timeout=5)
        except BaseException as error:
            errors.append(dict(stage="owned_handle_termination", **_exception_details(error)))
        finally:
            if process.stdin is not None:
                try:
                    process.stdin.close()
                except BaseException as error:
                    errors.append(dict(stage="stdin_close", **_exception_details(error)))
        return dict(graceful=False, return_code=process.poll(), cleanup=None, errors=errors, passed=False)
    try:
        if process.poll() is None:
            _live(identity)
            if server:
                process.stdin.write(b"stop\n")
                process.stdin.flush()
            try:
                process.wait(timeout=10)
                graceful = True
            except subprocess.TimeoutExpired:
                pass
        else:
            graceful = True
    except BaseException as error:
        errors.append(dict(stage="graceful_stop", **_exception_details(error)))
    registered = ProcessIdentityV0(identity.pid, identity.create_time)
    try:
        cleanup = terminate_registered_tree(registered, (registered,), grace_seconds=2)
    except BaseException as error:
        errors.append(dict(stage="registered_termination", **_exception_details(error)))
    finally:
        if process.stdin is not None:
            try:
                process.stdin.close()
            except BaseException as error:
                errors.append(dict(stage="stdin_close", **_exception_details(error)))
    return dict(graceful=graceful, return_code=process.poll(), cleanup=trace_projection(cleanup),
                errors=errors, passed=not errors and cleanup is not None
                and not cleanup.surviving and not cleanup.errors and process.poll() == 0)


def _close_client(
        runtime, backend, transport, process, identity, *,
        b10_lifecycle: dict | None = None,
) -> tuple[dict | None, list]:
    failures, cleanup = [], None
    runtime_state_after_close = None
    if runtime is not None:
        try:
            runtime.close()
        except BaseException as error:
            failures.append(dict(stage="runtime_close", **_exception_details(error)))
        runtime_state_after_close = getattr(
            getattr(runtime, "state", None), "value", None,
        )
        try:
            failures.extend(trace_projection(runtime.cleanup_failures))
        except BaseException as error:
            failures.append(dict(stage="runtime_cleanup_report", **_exception_details(error)))
    if b10_lifecycle:
        try:
            from scripts.b10_gap_solver_runtime import finalize_b10_source_release
            finalize_b10_source_release(
                b10_lifecycle,
                runtime_state=runtime_state_after_close,
            )
        except BaseException as error:
            b10_lifecycle.setdefault("cleanup_failures", []).append({
                "stage": "ordered_source_lifecycle_finalize",
                "type": type(error).__name__,
                "message": str(error),
                "traceback": ''.join(traceback.format_exception(error)),
            })
    if backend is not None:
        try:
            backend.close()
        except BaseException as error:
            failures.append(dict(stage="backend_close", **_exception_details(error)))
    try:
        transport.close()
    except BaseException as error:
        failures.append(dict(stage="transport_close", **_exception_details(error)))
    if process is not None:
        try:
            cleanup = _stop(process, identity)
        except BaseException as error:
            failures.append(dict(stage="client_stop", **_exception_details(error)))
    return cleanup, failures


def _runtime_trace(
        directory: Path,
        backend,
        *,
        capture_close_diagnostics: bool,
        async_delivery: bool = False,
):
    if capture_close_diagnostics:
        from scripts.fabric_visibility_scenario import CloseDiagnosticsTrace
        return CloseDiagnosticsTrace(directory, backend, async_delivery=async_delivery)
    sink = JsonlTraceWriterV0(directory / "trace.jsonl")
    if async_delivery:
        return BoundedAsyncTraceWriter(sink, capacity=16_384)
    return sink


class _DiagnosticsJsonlSink:
    """Write diagnostic rows on the async trace worker, not the control thread."""

    def __init__(self, directory: Path) -> None:
        self.path = Path(directory) / "diagnostics.jsonl"
        self.summary_path = Path(directory) / "diagnostics-delivery.json"
        self._stream = None

    def write(self, kind: str, payload: object) -> None:
        if kind == "trace_delivery_summary":
            write_json_atomic(self.summary_path, payload)
            return
        if kind != "diagnostics":
            raise ValueError("unexpected diagnostics record type")
        if self._stream is None:
            self.path.parent.mkdir(parents=True, exist_ok=True)
            self._stream = self.path.open("x", encoding="utf-8", newline="\n")
        self._stream.write(json.dumps(
            trace_projection(payload), ensure_ascii=False, allow_nan=False,
            sort_keys=True, separators=(",", ":"),
        ) + "\n")
        self._stream.flush()

    def close(self) -> None:
        if self._stream is None:
            return
        self._stream.flush()
        os.fsync(self._stream.fileno())
        self._stream.close()
        self._stream = None


class _RuntimeDiagnosticsTrace:
    """Pair each formal observation with the same-tick client diagnostics."""

    def __init__(self, directory: Path, backend, delegate):
        self.directory = Path(directory)
        self.backend = backend
        self.delegate = delegate
        self._diagnostics = None
        self.runtime = None

    def bind_runtime(self, runtime) -> None:
        self.runtime = runtime

    @property
    def stats(self):
        return self.delegate.stats

    def write(self, kind, payload):
        self.delegate.write(kind, payload)
        if kind not in {"reset", "step", "close_release"}:
            return
        result = payload["result"] if kind == "reset" else payload["backend_result"]
        observation = result.observation
        if observation is None:
            return
        if self._diagnostics is None:
            self._diagnostics = BoundedAsyncTraceWriter(
                _DiagnosticsJsonlSink(self.directory), capacity=2048,
            )
        row = dict(
            episode_id=observation.episode_id,
            observation_sequence_id=observation.sequence_id,
            diagnostics=self.backend.last_diagnostics,
        )
        if getattr(self.backend, "last_observation_timing", None) is not None:
            row["observation_pipeline"] = observation_pipeline_diagnostics(
                self.runtime, self.backend,
            )
        self._diagnostics.write("diagnostics", row)

    def close(self):
        error = None
        try:
            result = self.delegate.close()
            if getattr(result, "sealed", True) is not True:
                raise RuntimeError(
                    "runtime trace evidence was not sealed: "
                    f"{getattr(result, 'cleanup_failure', None)!r}"
                )
        except BaseException as caught:
            error = caught
        try:
            if self._diagnostics is not None:
                result = self._diagnostics.close()
                if getattr(result, "sealed", True) is not True:
                    raise RuntimeError(
                        "runtime diagnostics evidence was not sealed: "
                        f"{getattr(result, 'cleanup_failure', None)!r}"
                    )
                if self._diagnostics.stats.dropped_records:
                    raise RuntimeError("runtime diagnostics queue dropped records")
        except BaseException as caught:
            if error is None:
                error = caught
        if error is not None:
            raise error


def observation_pipeline_diagnostics(runtime, backend) -> dict:
    """Join measurements without moving ownership of any pipeline stage."""
    python = getattr(backend, "last_observation_timing", None) or {}
    diagnostics = getattr(backend, "last_diagnostics", None) or {}
    jvm = diagnostics.get("observation_pipeline") or {}
    observation = None if runtime is None else getattr(runtime, "observation", None)
    perception = None if observation is None else getattr(observation, "perception", None)
    perception_value = None if perception is None else getattr(perception, "value", None)
    visible_blocks = None if perception_value is None else getattr(perception_value, "blocks", None)
    return {
        "schema_version": "mc2p.observation-pipeline-diagnostics.v1",
        "payload_bytes": jvm.get(
            "observation_payload_bytes", python.get("transport_payload_bytes", 0),
        ),
        "transport_payload_bytes": python.get("transport_payload_bytes", 0),
        "json_decode_ns": python.get("json_decode_ns", 0),
        "typed_decode_ns": python.get("typed_decode_ns", 0),
        "snapshot_build_ns": python.get("snapshot_build_ns", 0),
        "navigation_ingest_ns": (
            None if runtime is None
            else getattr(runtime, "last_navigation_ingest_ns", None)
        ),
        "visible_block_count": (
            None if visible_blocks is None else len(visible_blocks)
        ),
        "jvm": jvm,
    }


def _record_observation_diagnostic(
        rows: list[dict], directory: Path, runtime, backend) -> dict:
    """Synchronously bind one formal observation to its client diagnostics."""
    observation = runtime.observation
    row = {
        "episode_id": observation.episode_id,
        "observation_sequence_id": observation.sequence_id,
        "diagnostics": backend.last_diagnostics,
        "observation_pipeline": observation_pipeline_diagnostics(
            runtime, backend,
        ),
    }
    rows.append(row)
    append_jsonl(Path(directory) / "diagnostics.jsonl", row)
    return row


def summarize_observation_pipeline(rows: list[dict]) -> dict:
    """Summarize same-unit stage samples without mixing clocks together."""
    samples = [row.get("observation_pipeline") for row in rows]
    samples = [sample for sample in samples if type(sample) is dict]
    metric_names = (
        "payload_bytes", "transport_payload_bytes", "json_decode_ns",
        "typed_decode_ns", "snapshot_build_ns", "navigation_ingest_ns",
        "visible_block_count",
        "block_read_ns", "surface_pack_ns", "surface_compute_ns", "air_query_ns",
        "block_read_count", "store_record_count", "packed_block_count",
        "packed_box_count", "culled_block_count", "halo_read_count",
    )

    def values(name: str) -> list[int]:
        result = []
        for sample in samples:
            value = (sample.get("jvm") or {}).get(name, sample.get(name))
            if type(value) is int and value >= 0:
                result.append(value)
        return sorted(result)

    def percentile(numbers: list[int], percent: int) -> int:
        if not numbers:
            raise ValueError("empty observation metric")
        index = max(0, math.ceil(len(numbers) * percent / 100) - 1)
        return numbers[index]

    metrics = {}
    for name in metric_names:
        numbers = values(name)
        if numbers:
            metrics[name] = {
                "p50": percentile(numbers, 50),
                "p95": percentile(numbers, 95),
                "p99": percentile(numbers, 99),
                "maximum": numbers[-1],
            }
    return {
        "schema_version": "mc2p.observation-pipeline-report.v1",
        "frame_count": len(samples),
        "metrics": metrics,
    }


def export_observation_pipeline_evidence(directory: Path) -> dict:
    path = Path(directory) / "diagnostics.jsonl"
    rows = []
    if path.is_file():
        with path.open("r", encoding="utf-8") as stream:
            for line in stream:
                if line.strip():
                    rows.append(json.loads(line))
    report = summarize_observation_pipeline(rows)
    write_json_atomic(Path(directory) / "observation-pipeline-report.json", report)
    return report


def _scenario(runtime, backend, episode, directory, deadline, previous_gui=None):
    task = TaskIntentV0("deployment-probe", "control-gui-probe", "{}",
        (SuccessCriterionV0("horizontal_displacement", ComparisonOperatorV0.GREATER_THAN, .1, "blocks"),),
        200, deadline, True, 0.0)
    profile, stages, rows = BehaviorProfileV0(), {}, []
    last, counter = None, 0
    def diagnostic():
        obs = runtime.observation
        row = dict(
            episode_id=episode,
            observation_sequence_id=obs.sequence_id,
            diagnostics=backend.last_diagnostics,
            observation_pipeline=observation_pipeline_diagnostics(runtime, backend),
        )
        rows.append(row)
        append_jsonl(directory / "diagnostics.jsonl", row)
    def submit(source, **kwargs):
        nonlocal counter
        counter += 1
        runtime.submit_intent(ActionIntentV1(f"intent-{counter}", source, episode, runtime.observation.sequence_id,
            ActionPriorityV0.TASK, time.perf_counter_ns(), deadline, **kwargs))
    def step(operation=None, expected="running", observation_request=None):
        nonlocal last
        if operation is not None:
            submit("gui", operation=operation)
        last = runtime.step(task, profile, min(deadline, time.perf_counter_ns() + 5_000_000_000),
                            observation_request=observation_request)
        if last.observation is None or last.report.status.value != expected:
            raise RuntimeError(f"unexpected independent Runtime result: {last.report}")
        diagnostic()
    def mark(label):
        obs = runtime.observation
        p, velocity, gui = obs.position.value, obs.self_state.value.velocity, obs.gui.value
        receipt = None if last is None else last.backend_result.receipt
        operation = None if last is None else last.decision.action.operation
        stages[label] = dict(sequence=obs.sequence_id, x=p.x, z=p.z, yaw=obs.yaw_degrees.value,
            speed=math.hypot(velocity.x, velocity.z), gui_open=gui.open, gui_session=gui.gui_session_id,
            hotbar=obs.inventory.value.selected_hotbar_slot, status=None if last is None else last.report.status.value,
            receipt_status=None if receipt is None else receipt.status, reason=None if receipt is None else receipt.reason,
            operation=None if operation is None else operation.kind)
        append_jsonl(directory / "stages.jsonl", dict(label=label, state=stages[label]))
        print(f"FABRIC_RUNTIME_STAGE={episode}:{label}", flush=True)
    diagnostic()
    mark("start")
    submit("movement", movement=MovementV1(forward=1))
    submit("camera", look=LookV1(12, 0))
    for index in range(11):
        step()
    submit("camera", look=LookV1(90, 0))
    runtime.cancel_source("camera")
    step(); mark("moving")
    runtime.cancel_source("movement")
    for _ in range(6): step()
    mark("released")
    step(OpenInventoryV1()); mark("open")
    old_gui = runtime.observation.gui.value
    step(OpenInventoryV1()); mark("open_again")
    step(CloseScreenV1()); mark("closed")
    step(CloseScreenV1()); mark("closed_again")
    step(OpenInventoryV1()); mark("reopened")
    stale = old_gui if previous_gui is None else previous_gui
    step(ClickSlotV1(stale.gui_session_id, stale.sync_id, stale.revision, 0, 0, "pickup"), "failed"); mark("stale_rejected")
    step(CloseScreenV1()); mark("recovered")
    step(SelectHotbarV1(2)); mark("hotbar")
    step(); mark("no_repeat")
    runtime.cancel("player_stop")
    step(expected="cancelled"); mark("cancelled")
    return stages, rows, old_gui


def _run_shield_hold_probe(backend, initial, directory, fixture_events, write_commands,
                           deadline, seed, repeats):
    """Drive the real action transport against the C1 fixture's controlled zombie attack."""
    from mc2p.contracts.action_v1 import ActionSnapshotV1, AttackEntityV1
    from mc2p.motion_nav import hand
    from scripts.c1_external_motion_runtime import _await_controlled_attack

    observation = initial
    state = hand.use_state(observation)
    track = None
    trials, rows, checks = [], [], []
    main_item, off_item = hand.shield_probe_equipment()
    hold = hand.hold_use("off_hand")
    write_commands((
        "difficulty normal", "time set midnight", "gamerule doDaylightCycle false",
        "gamerule doMobSpawning false", "gamerule naturalRegeneration false",
        "fill -5 99 -6 5 99 5 minecraft:stone replace",
        "fill -5 100 -6 5 103 5 minecraft:air replace",
        "attribute MC2PProbe minecraft:generic.knockback_resistance base set 1",
    ))

    def step(label, operation=None, *, movement=None, look=None, ticks=1, cancel=None):
        nonlocal observation, state
        limit = min(deadline, time.perf_counter_ns() + 2_000_000_000)
        identity = dict(request_sequence_id=observation.sequence_id + 1,
                        observation_sequence_id=observation.sequence_id,
                        deadline_monotonic_ns=limit)
        action = (hand.cancel_use(cancel, **identity) if cancel is not None else
                  ActionSnapshotV1(observation.episode_id, **identity,
                                   movement=MovementV1() if movement is None else movement,
                                   look=LookV1() if look is None else look,
                                   operation=operation, valid_for_ticks=ticks))
        result = backend.step(action, limit, observation_request=ObservationRequestV3(
            "interaction_v1", entity_track_id=track,
        ))
        observation = result.observation
        state = hand.use_state(observation, state)
        if state is None or observation.health_points.value is None:
            raise RuntimeError(f"{trial_id}: own use or health observation missing in {label}")
        tracked = observation.tracked_entity.value
        row = dict(trial=trial_id, phase=label, action=asdict(action),
                   use=asdict(state), health=observation.health_points.value,
                   position=asdict(observation.position.value),
                   yaw=observation.yaw_degrees.value,
                   target_health=None if tracked is None else tracked.health_points,
                   receipt_status=result.receipt.status, receipt_reason=result.receipt.reason,
                   diagnostics=backend.last_diagnostics,
                   damage_events=[asdict(event) for event in observation.damage_events],
                   block_events=(
                       None if not hasattr(observation, "self_block_events") else
                       [asdict(event) for event in observation.self_block_events]
                   ))
        rows.append(row)
        append_jsonl(directory / "shield-hold-frames.jsonl", row)
        return action, result.receipt

    def check(label, passed):
        checks.append(dict(name=f"{trial_id}:{label}", passed=bool(passed)))

    for index in range(repeats):
        trial_id = f"shield-hold-{index + 1}"
        first_row = len(rows)
        track = None
        zombie = f"@e[tag=mc2p-c1-fixture-{trial_id},limit=1]"
        write_commands((
            "effect give MC2PProbe minecraft:instant_health 1 5 true",
            "tp MC2PProbe 0.5 100 -2 0 8",
            f"item replace entity MC2PProbe weapon.mainhand with {main_item}",
            f"item replace entity MC2PProbe weapon.offhand with {off_item}",
            f"mc2p_c1_spawn {trial_id} {seed + index} 0.5 100 0 real",
            f"data merge entity {zombie} {{NoAI:1b,Silent:1b}}",
            f"attribute {zombie} minecraft:generic.knockback_resistance base set 1",
        ))
        for _ in range(40):
            step("setup")
            target = observation.targeting.value
            inventory = observation.inventory.value
            health = observation.self_state.value
            if (target is not None and target.hit_kind == "entity"
                    and inventory is not None and inventory.main_hand.item_id == main_item
                    and inventory.offhand.item_id == off_item and health is not None
                    and health.is_on_ground and not state.is_using_item
                    and health.health_points == health.max_health_points
                    and health.hurt_animation_ticks in (None, 0)
                    and health.attack_cooldown >= 1.0):
                track = target.entity_ref
                step("bind_zombie")
                tracked = observation.tracked_entity.value
                if tracked is not None and tracked.entity_type == "minecraft:zombie":
                    break
                track = None
        else:
            raise RuntimeError(f"{trial_id}: equipped stationary fixture did not become ready")

        stationary = observation.position.value
        hp = observation.health_points.value
        step("raise", hold, ticks=20)
        for tick in range(12):
            if hand.blocking_effective(observation, state):
                break
            step("warmup", hold if tick == 3 else None, ticks=20 if tick == 3 else 1)
        check("warmup", hand.blocking_effective(observation, state))
        _, receipt = step("guard_other_hand", hand.hold_use("main_hand"))
        check("hand_conflict", receipt.reason == "item_use_hand_conflict"
              and hand.blocking_effective(observation, state))
        _, receipt = step("guard_attack_while_held", AttackEntityV1(track))
        check("held_attack_rejected", receipt.reason == "item_use_in_progress" and state.is_using_item)
        step("renew", hold, ticks=20)
        check("renewal_preserves_warmup", hand.blocking_effective(observation, state))
        check("stationary", all(
            math.hypot(row["position"]["x"] - stationary.x, row["position"]["z"] - stationary.z) < .05
            for row in rows[first_row:] if row["phase"] not in {"setup", "bind_zombie"}
        ))
        for yaw_delta in (30, -30):
            yaw_before = observation.yaw_degrees.value
            action, receipt = step(
                "held_move_and_look", hold, movement=MovementV1(forward=1),
                look=LookV1(yaw_delta, 0), ticks=20,
            )
            yaw_change = (observation.yaw_degrees.value - yaw_before + 180) % 360 - 180
            check(f"held_move_and_look_{yaw_delta:+d}",
                  receipt.status == "pending_confirmation" and receipt.reason == "item_use_held"
                  and math.isclose(yaw_change, yaw_delta, abs_tol=.01)
                  and any(sample.request_sequence_id == action.request_sequence_id
                          and sample.forward == 1 for sample in receipt.input_applications)
                  and hand.blocking_effective(observation, state))
        short_renewal = []
        for frame in range(15):
            # Finish the sequence facing the zombie and stay within its reach.
            yaw_delta = (6, -6, -6, -6, 12)[frame % 5]
            yaw_before = observation.yaw_degrees.value
            remaining_before = state.item_use_ticks_remaining
            action, receipt = step(
                "renew_one_tick_with_controls", hold, movement=MovementV1(forward=1),
                look=LookV1(yaw_delta, 0), ticks=1,
            )
            yaw_change = (observation.yaw_degrees.value - yaw_before + 180) % 360 - 180
            short_renewal.append(
                receipt.status == "pending_confirmation" and receipt.reason == "item_use_held"
                and math.isclose(yaw_change, yaw_delta, abs_tol=.01)
                and any(sample.request_sequence_id == action.request_sequence_id
                        and sample.forward == 1 for sample in receipt.input_applications)
                and state.item_use_ticks_remaining == remaining_before - 1
                and hand.blocking_effective(observation, state)
            )
        check("fifteen_one_tick_renewals_count_down", all(short_renewal))
        # Keep the same vanilla use while the server harness schedules the hit.
        step("stop_moving_before_hit", hold, ticks=20)
        write_commands((f"mc2p_c1_strike {trial_id} held",))
        blocked_attempt = _await_controlled_attack(fixture_events, trial_id, 1, deadline)
        before_block_results = len(rows)
        for _ in range(4):
            step("frontal_hit")
        blocked_rows = rows[before_block_results:]
        check("frontal_hit_zero_damage", blocked_attempt is not None
              and all(row["health"] == hp and row["use"]["is_using_item"]
                      and not any(event["target_is_self"] for event in row["damage_events"])
                      for row in blocked_rows))
        block_event_check = "not verified"
        if blocked_rows[0]["block_events"] is not None:
            block_event_seen = any(row["block_events"] for row in blocked_rows)
            check("own_block_event", block_event_seen)
            block_event_check = "passed" if block_event_seen else "failed"

        step("release", hand.release_use())
        check("explicit_release", not state.is_using_item)
        target_hp = observation.tracked_entity.value.health_points
        hit_start = len(rows)
        _, receipt = step("attack_after_release", AttackEntityV1(track))
        for _ in range(5):
            step("confirm_player_hit")
        hit_rows = rows[hit_start:]
        check("attack_after_release", receipt.reason == "entity_attack_dispatched"
              and any(row["target_health"] is not None and row["target_health"] < target_hp
                      for row in hit_rows)
              and any(event["source_is_self"] and event["target_entity_ref"] == track
                      for row in hit_rows for event in row["damage_events"]))

        write_commands((f"mc2p_c1_strike {trial_id} released",))
        open_attempt = _await_controlled_attack(fixture_events, trial_id, 2, deadline)
        hurt_start = len(rows)
        for _ in range(4):
            step("unblocked_hit")
        hurt_rows = rows[hurt_start:]
        check("unblocked_positive_control", open_attempt is not None and open_attempt["success"]
              and any(row["health"] < hp for row in hurt_rows)
              and any(event["target_is_self"] and event["damage_type"] == "minecraft:mob_attack"
                      for row in hurt_rows for event in row["damage_events"]))

        owner, _ = step("raise_for_cancel", hold, ticks=20)
        step("before_cancel")
        was_using = state.is_using_item
        _, receipt = step("cancel", cancel=owner)
        check("cancel_release", was_using and receipt.status == "cancelled" and not state.is_using_item)
        step("raise_for_expiry", hold, ticks=3)
        was_using = state.is_using_item
        # Java ClientUseLease holds RENEWAL_GRACE_TICKS (3) past the requested ticks.
        for _ in range(3 + 3 + 1):
            step("await_expiry")
        check("lease_expiry", was_using and not state.is_using_item)
        trials.append(dict(trial=trial_id, block_event_check=block_event_check,
                           frontal_attack=blocked_attempt, unblocked_attack=open_attempt))
        write_commands((f"mc2p_c1_remove {trial_id}",))
    trial_id, track = "shield-walk", None
    write_commands(("tp MC2PProbe -2.5 100 -3.5 0 0",))
    for _ in range(40):
        step("walk_setup")
        own = observation.self_state.value
        if (own.is_on_ground and not state.is_using_item
                and math.dist((own.position.x, own.position.y, own.position.z),
                              (-2.5, 100., -3.5)) < .01
                and abs(own.velocity.x) + abs(own.velocity.z) < .001):
            break
    else:
        raise RuntimeError("shield walking fixture did not settle at its start")
    step("walking_raise", hold, ticks=20)
    for _ in range(12):
        if hand.blocking_effective(observation, state):
            break
        step("walking_warmup")
    check("warmup", hand.blocking_effective(observation, state))

    phases = {}
    for phase, movement in (
            ("forward", MovementV1(forward=1)),
            ("sideways", MovementV1(strafe=1)),
            ("diagonal", MovementV1(forward=1, strafe=1)),
            ("sprint_attempt", MovementV1(forward=1, sprint=True)),
            ("released_forward", MovementV1(forward=1))):
        held = phase != "released_forward"
        if not held:
            release, _ = step("walking_release", hand.release_use())
            check("explicit_release", not state.is_using_item)
        requested = []
        use_matches = []
        for tick in range(20):
            # Keep a separate renewal sample in the walking physics trace.
            if held and tick % 5 == 0:
                step("walking_renew", hold, ticks=20)
                use_matches.append(hand.blocking_effective(observation, state))
            action, _ = step(f"walking_{phase}", movement=movement)
            requested.append(action.request_sequence_id)
            use_matches.append(hand.blocking_effective(observation, state)
                               if held else not state.is_using_item)
        phases[phase] = dict(requests=requested, movement=asdict(movement))
        check(f"{phase}_observed_use_state", all(use_matches))
    return {"trials": trials, "walking": {"phases": phases,
            "release_request": release.request_sequence_id}}, rows, checks, observation


def _seal_shield_walk(directory, walking, checks):
    from mc2p.motion_nav.evidence.physics_validation import (
        input_from_tick_evidence, ordinary_flat_validation_world, state_from_tick_evidence,
    )
    from mc2p.motion_nav.physics_1_21 import step
    from mc2p.motion_nav.physics_types import CalculationStatus, JAVA_1_21_RULESET
    from mc2p.runtime.segmented_trace import iter_segmented_jsonl

    tolerance = 1.e-6  # D165 movement parity, per component.
    phases = walking["phases"]
    movement_requests = {request: name for name, phase in phases.items()
                         for request in phase["requests"]}
    release_request = walking["release_request"]
    recorded = tuple(iter_segmented_jsonl(directory / "physics-tick-events"))
    indexes = [index for index, row in enumerate(recorded)
               if row["request_sequence_id"] in movement_requests]
    release_indexes = [index for index, row in enumerate(recorded)
                       if row["request_sequence_id"] == release_request]
    release_index = release_indexes[0] if release_indexes else None
    window = recorded[indexes[0]:indexes[-1] + 1] if indexes else ()
    tick_ids = [row["movement_tick_id"] for row in window]

    def check(label, passed):
        checks.append(dict(name=f"shield-walk:{label}", passed=bool(passed)))

    contiguous = bool(tick_ids) and tick_ids == list(range(tick_ids[0], tick_ids[-1] + 1))
    release_in_window = bool(indexes) and release_index is not None and indexes[0] < release_index < indexes[-1]
    check("tick_window_contiguous", contiguous)
    check("release_sample_in_window", release_in_window)
    if not (contiguous and release_in_window):
        return
    release_tick = recorded[release_index]["movement_tick_id"]
    world = ordinary_flat_validation_world(window, JAVA_1_21_RULESET)
    state = state_from_tick_evidence(window[0], world, JAVA_1_21_RULESET)
    by_phase = {name: [] for name in phases}
    replay_errors = []
    held_sprinting = []
    release_parity = False
    for row in window:
        tick = row["movement_tick_id"]
        request = row["request_sequence_id"]
        phase = movement_requests.get(request, "release" if tick == release_tick else "between_inputs")
        command = input_from_tick_evidence(row)
        after = row["post_state"]
        held = tick < release_tick
        result = step(replace(state, is_using_item=held), command, world, JAVA_1_21_RULESET)
        if result.status is not CalculationStatus.OK:
            replay_errors.append(dict(tick=tick, status=result.status.value,
                                      reasons=result.unsupported_reasons,
                                      missing_cells=result.missing_cells))
            break
        state = result.next_state
        position = tuple(after["position"][axis] for axis in "xyz")
        velocity = tuple(after["velocity"][axis] for axis in "xyz")
        position_error = max(abs(a - b) for a, b in zip(position, state.position))
        velocity_error = max(abs(a - b) for a, b in zip(velocity, state.velocity_blocks_per_tick))
        sprint_matches = state.sprinting == after["actual_sprinting"]
        if held:
            held_sprinting.append(after["actual_sprinting"])
        evidence = dict(tick=tick, phase=phase, request=request, using_item=held, input=asdict(command),
                        position=position, velocity=velocity, predicted_position=state.position,
                        predicted_velocity=state.velocity_blocks_per_tick,
                        position_error=position_error, velocity_error=velocity_error,
                        sprinting=after["actual_sprinting"], predicted_sprinting=state.sprinting)
        append_jsonl(directory / "shield-walk-physics.jsonl", evidence)
        if phase in by_phase:
            by_phase[phase].append((evidence, sprint_matches))
        elif phase == "release":
            release_parity = max(position_error, velocity_error) <= tolerance and sprint_matches

    walking["replay_errors"] = replay_errors
    check("physics_replay_completed", not replay_errors)
    check("release_tick_physics_parity", release_parity)
    check("held_never_sprints", bool(held_sprinting) and not any(held_sprinting))
    for name, phase in phases.items():
        evidence = by_phase[name]
        input_matches = [item["request"] for item, _ in evidence
                         if all(item["input"][key] == value for key, value in phase["movement"].items())]
        complete = len(evidence) == len(input_matches) == 20 and input_matches == phase["requests"]
        position_error = max((item["position_error"] for item, _ in evidence), default=None)
        velocity_error = max((item["velocity_error"] for item, _ in evidence), default=None)
        phase.update(sampled_ticks=len(evidence), position_error_max=position_error,
                     velocity_error_max=velocity_error)
        check(f"{name}_20_sampled_ticks", complete)
        check(f"{name}_physics_parity", complete and max(position_error, velocity_error) <= tolerance
              and all(matches for _, matches in evidence))
    held_forward = by_phase["sprint_attempt"]
    released_forward = by_phase["released_forward"]
    check("release_resumes_walking", bool(held_forward and released_forward)
          and math.hypot(*released_forward[0][0]["velocity"][::2])
              > math.hypot(*held_forward[-1][0]["velocity"][::2])
          and all(not item["using_item"] and not item["sprinting"] for item, _ in released_forward))


def _run_sound_probe(backend, initial, directory, truth_path, write_commands, deadline):
    """Exercise the ordinary world-sound path with a muted, stationary listener."""
    from mc2p.contracts.action_v1 import ActionSnapshotV1
    from mc2p.perception.sound_profile import SOUND_PROFILES

    observation = initial
    rows, checks, phases = [], [], {}
    ignition = next(sound for sound in SOUND_PROFILES.values() if sound.meaning == "creeper_ignition")
    primed = ignition.subtitle_key
    ignition_event, = ignition.source_events
    listener = (0.5, 100.0, 0.5)

    def step(phase, *, jump=False):
        nonlocal observation
        limit = min(deadline, time.perf_counter_ns() + 2_000_000_000)
        action = ActionSnapshotV1(
            observation.episode_id, observation.sequence_id + 1, observation.sequence_id,
            limit, movement=MovementV1(jump=jump),
        )
        result = backend.step(action, limit, observation_request=ObservationRequestV3("navigation_v1"))
        observation = result.observation
        state = observation.self_state.value
        row = dict(
            phase=phase, movement_tick=state.movement_tick_id, world_tick=observation.world_time_ticks.value,
            position=(state.position.x, state.position.y, state.position.z), yaw=state.yaw_degrees,
            on_ground=state.is_on_ground, jump_requested=jump, receipt_status=result.receipt.status,
            heard_sounds=[asdict(event) for event in observation.heard_sounds],
            heard_sounds_dropped=observation.heard_sounds_dropped,
        )
        rows.append(row)
        append_jsonl(directory / "sound-frames.jsonl", row)
        return row

    def phase(label, command=None, *, jump=False, key=primed):
        if command is not None:
            write_commands((command,))
        observations = [step(label, jump=jump)]
        observations.extend(step(label) for _ in range(15))
        hits = [dict(event, observation_world_tick=row["world_tick"],
                     observation_movement_tick=row["movement_tick"])
                for row in observations for event in row["heard_sounds"]
                if event["subtitle_key"] == key]
        phases[label] = hits
        return observations, hits

    def check(name, passed, **details):
        checks.append(dict(name=name, passed=bool(passed), **details))

    def one(hits, direction, loudness):
        return len(hits) == 1 and (
            hits[0]["direction"], hits[0]["loudness"], hits[0]["count"]
        ) == (direction, loudness, 1)

    def play(sound, dx, dz):
        x, y, z = listener
        return f"playsound minecraft:{sound} hostile MC2PProbe {x + dx} {y + 1.625} {z + dz} 1 1 0"

    write_commands((
        "gamerule doMobSpawning false", "gamerule mobGriefing false", "difficulty normal",
        "fill -24 99 -24 24 99 24 minecraft:stone replace",
        "fill -24 100 -24 24 104 24 minecraft:air replace",
        "tp MC2PProbe 0.5 100 0.5 0 0",
    ))
    for _ in range(40):
        row = step("settle")
        if row["on_ground"] and math.dist(row["position"], listener) < .01 and row["yaw"] == 0:
            break
    else:
        raise RuntimeError("sound fixture did not settle at the declared pose")

    for label, dx, dz, direction, loudness in (
        ("front_4", 0, 4, "front", "loud"),
        ("left_8", 8, 0, "left", "medium"),
        ("right_12", -12, 0, "right", "faint"),
        ("behind_6", 0, -6, "front", "medium"),
    ):
        _, hits = phase(label, play(ignition_event, dx, dz))
        check(label, one(hits, direction, loudness), direction=direction, loudness=loudness)
    _, hits = phase("front_20", play(ignition_event, 0, 20))
    check("front_20_out_of_range", not hits)

    # Vanilla's command sends no packet at 20. The piston at 12 is within
    # packet range (16) and outside its client-side sample radius (8).
    piston = next(sound.subtitle_key for sound in SOUND_PROFILES.values()
                  if "block.piston.extend" in sound.source_events)
    _, hits = phase("piston_4", play("block.piston.extend", 0, 4), key=piston)
    check("piston_4_control", one(hits, "front", "medium"))
    _, hits = phase("piston_12", play("block.piston.extend", 0, 12), key=piston)
    check("piston_12_client_range", not hits)

    before_ignition = rows[-1]["movement_tick"]
    _, hits = phase("creeper_ignition", 'summon minecraft:creeper 0.5 100 -2 '
                    '{NoAI:1b,ignited:1b,Fuse:100s,PersistenceRequired:1b,Tags:["mc2p-sound-probe"]}')
    write_commands(("kill @e[tag=mc2p-sound-probe]",))
    check("creeper_ignition", one(hits, "front", "loud"))
    truth = [json.loads(line) for line in truth_path.read_text(encoding="utf-8").splitlines()
             if line.endswith("}")] if truth_path.is_file() else []
    ignition_tick = next((row["world_tick"] for row in truth
                          if any(mob["fuse_progress"] == 1 for mob in row["creepers"])), None)
    if ignition_tick is not None:
        check("creeper_ignition_not_early", bool(hits) and all(
            sound["observation_world_tick"] >= ignition_tick
            and before_ignition <= sound["heard_movement_tick"] <= sound["observation_movement_tick"]
            for sound in hits), truth_world_tick=ignition_tick, previous_movement_tick=before_ignition)
    else:
        check("creeper_ignition_not_early", True, status="unavailable")

    phase("creeper_cleanup")
    jump_rows, _ = phase("jump", jump=True)
    check("jump_applied_and_landed", any(not row["on_ground"] for row in jump_rows)
          and jump_rows[-1]["on_ground"])
    check("own_jump_sounds_ignored", all(not row["heard_sounds"] for row in jump_rows))
    _, hits = phase("centered_sound", play(primed, 0, 0))
    check("centered_sound_ignored", not hits)
    check("no_extra_creeper_primed_playbacks", sum(
        event["count"] for row in rows for event in row["heard_sounds"]
        if event["subtitle_key"] == primed) == 5)
    check("listener_stationary_facing_positive_z", all(
        math.hypot(row["position"][0] - listener[0], row["position"][2] - listener[2]) < .01
        and row["yaw"] == 0 for row in rows if row["phase"] != "settle"))
    check("no_sound_overflow", all(row["heard_sounds_dropped"] == 0 for row in rows))
    master_zero = "soundCategory_master:0.0" in (directory / "options.txt").read_text(
        encoding="utf-8").splitlines()
    audible_phases = {"front_4", "left_8", "right_12", "behind_6", "creeper_ignition"}
    check("headless_master_volume_zero", master_zero and all(
        check["passed"] for check in checks if check["name"] in audible_phases))
    return dict(phases=phases, truth_ignition_world_tick=ignition_tick), rows, checks, observation


def prepare_scenario(run_dir: Path, *, seed: int, port: int, container_probe: bool,
                     visibility_probe: bool = False, c1_fixture=None,
                     gradle_home: Path | None = None) -> dict:
    if type(container_probe) is not bool or type(visibility_probe) is not bool or (container_probe and visibility_probe):
        raise ValueError('probe scene selection must be exclusive booleans')
    world_name = f"mc2p-visibility-deployment-{seed}" if container_probe or visibility_probe else "world"
    result = {"server": prepare_server(run_dir / "server", seed=seed, port=port,
                                       world_name=world_name, fixture_animals=visibility_probe,
                                        c1_fixture=c1_fixture,
                                        gradle_home=gradle_home)}
    if container_probe or visibility_probe:
        result["fixture"] = build_visibility_fixture(run_dir / "fixture", seed=seed, level_name=world_name)
        installed = install_visibility_fixture(run_dir / "fixture", run_dir / "server")
        if installed != (run_dir / "server" / world_name).absolute():
            raise RuntimeError("installed fixture does not match the declared server world")
    return result


def collect_time_evidence(directory: Path, *, enabled: bool) -> tuple[dict, dict | None]:
    """Keep diagnostic failures separate from an already propagating Runtime failure."""
    name = "complete_time_event_attribution" if enabled else "no_time_sidecar_when_disabled"
    try:
        if enabled:
            passed = export_runtime_time_evidence(directory)["status"] == "passed"
        else:
            passed = not any((directory / item).exists()
                for item in ("mc2p-client-time.jsonl", "time-events.jsonl", "time-report.json"))
        return dict(name=name, passed=passed), None
    except BaseException as error:
        # This is called from the owner finally; even report-write failures must
        # leave the original exception intact while making the probe fail.
        return dict(name=name, passed=False), dict(stage="time_evidence_export", **_exception_details(error))


_SINGLE_CLIENT_SESSION_PROBES = frozenset({
    "b03_shape",  "r25_planning_information",
    "b05_jump_calibration",
     "b07_step", "b08_ground_modes", "d165_material_physics",
     "b10_gap_solver",
    "continuous_height", "b11_world_change", "input_buffer_idle",
    "c1", "surface_cost", "server_aggro", "shield_hold", "sound", "ranged_weapon",
})


def _uses_single_client_session(active_probes: set[str]) -> bool:
    """Return the one-client lifecycle policy from one shared probe table."""
    unknown = active_probes - _SINGLE_CLIENT_SESSION_PROBES - {
        "container", "mining", "visibility", "b02_air", "b03_fixed_route",
    }
    if unknown:
        raise ValueError(f"unknown deployment probe names: {sorted(unknown)!r}")
    return bool(active_probes & _SINGLE_CLIENT_SESSION_PROBES)


def _captures_close_diagnostics(
        active_probes: set[str], *, time_diagnostics: bool) -> bool:
    if active_probes & {"visibility", "surface_cost"}:
        return True
    return time_diagnostics and bool(active_probes & {
        "b11_world_change", "b10_gap_solver", "continuous_height", "d165_material_physics",
    })


def run_worker(run_dir: Path, launch: dict, seed: int, server_port: int, ipc_port: int, timeout: float,
               container_probe: bool = False, time_diagnostics: bool = False, mining_probe: bool = False,
               visibility_probe: bool = False, block_parity: bool = False, b02_air_probe: bool = False,
               b03_fixed_route_probe: bool = False, b03_shape_probe: bool = False,
               r25_planning_information_probe: bool = False,
               b05_jump_calibration_probe: bool = False,
               b07_step_probe: bool = False,
               b08_ground_modes_probe: bool = False,
               b10_gap_solver_probe: bool = False,
               continuous_height_probe: bool = False,
               continuous_height_full_matrix: bool = False,
               matrix_shard_index: int = 0,
               matrix_shard_count: int = 1,
               navigation_review20_probe: bool = False,
               b11_world_change_probe: bool = False,
               input_buffer_idle_probe: bool = False,
               c1_moving_melee_probe: bool = False,
               c1_external_motion_probe: bool = False,
               c1r_control_frame_probe: bool = False,
               b12a_attack_evidence_probe: bool = False,
               b12b_partial_combat_probe: bool = False,
               surface_cost_probe: bool = False,
               physics_tick_diagnostics: bool = False,
               ftick_diagnostics: bool = False,
               b10_targeted_probe: str | None = None,
               gradle_home: Path | None = None,
               c1_melee_jump_probe: bool = False,
               server_aggro_probe: bool = False,
               server_aggro_record_paths: bool = False,
               t263_variant: str | None = None,
               t263_seeds: tuple[int, ...] = (26301, 26302, 26303, 26304, 26305),
               runtime_probe=None, *, d165_material_physics_probe: bool = False,
               shield_hold_probe: bool = False, shield_hold_repeats: int = 5,
               sound_probe: bool = False, ranged_weapon_probe: bool = False) -> int:
    if gradle_home is None:
        raise ValueError("worker requires an explicitly selected Gradle home")
    gradle_home = validate_probe_gradle_home(gradle_home)
    if b10_targeted_probe is not None:
        from scripts.b10_gap_solver_runtime import _selected_b10_coordinator_scenarios
        _selected_b10_coordinator_scenarios(b10_targeted_probe)
        if not b10_gap_solver_probe:
            raise ValueError("targeted B10 probe requires B10 mode")
    t263_probe = t263_variant is not None
    direct_probe = shield_hold_probe or sound_probe or ranged_weapon_probe
    if shield_hold_probe:
        time_diagnostics = physics_tick_diagnostics = True
    c1_probe = (t263_probe or c1_moving_melee_probe
                or c1_melee_jump_probe
                or c1_external_motion_probe or c1r_control_frame_probe
                or b12a_attack_evidence_probe or b12b_partial_combat_probe)
    if sum((container_probe,mining_probe,visibility_probe,b02_air_probe,
            b03_fixed_route_probe,b03_shape_probe,
            r25_planning_information_probe,
            b05_jump_calibration_probe,
            b07_step_probe,b08_ground_modes_probe,d165_material_physics_probe,
            b10_gap_solver_probe,continuous_height_probe,
            navigation_review20_probe,b11_world_change_probe,
            input_buffer_idle_probe,
            c1_moving_melee_probe,c1_melee_jump_probe,c1_external_motion_probe,
            c1r_control_frame_probe,b12a_attack_evidence_probe,
            b12b_partial_combat_probe,surface_cost_probe,server_aggro_probe,t263_probe,
            shield_hold_probe,sound_probe,ranged_weapon_probe))>1:
        raise ValueError('probe scenarios are mutually exclusive')
    if block_parity:
        raise ValueError('first-hit block parity was retired with sensor profile 3')
    if (c1r_control_frame_probe or b12b_partial_combat_probe or surface_cost_probe) and not time_diagnostics:
        raise ValueError('selected probe requires --time-diagnostics')
    if d165_material_physics_probe and not (time_diagnostics and physics_tick_diagnostics):
        raise ValueError('D165 material physics requires --time-diagnostics --physics-tick-diagnostics')
    review20_only = navigation_review20_probe
    continuous_height_probe = (
        continuous_height_probe or navigation_review20_probe
    )
    active_probes = {
        name for name, enabled in (
            ("container", container_probe),
            ("mining", mining_probe),
            ("visibility", visibility_probe),
            ("b02_air", b02_air_probe),
            ("b03_fixed_route", b03_fixed_route_probe),
            ("b03_shape", b03_shape_probe),
            ("r25_planning_information", r25_planning_information_probe),
            ("b05_jump_calibration", b05_jump_calibration_probe),
            ("b07_step", b07_step_probe),
            ("b08_ground_modes", b08_ground_modes_probe),
            ("d165_material_physics", d165_material_physics_probe),
            ("b10_gap_solver", b10_gap_solver_probe),
            ("continuous_height", continuous_height_probe),
            ("b11_world_change", b11_world_change_probe),
            ("input_buffer_idle", input_buffer_idle_probe),
            ("c1", c1_probe),
            ("surface_cost", surface_cost_probe),
            ("server_aggro", server_aggro_probe),
            ("shield_hold", shield_hold_probe),
            ("sound", sound_probe),
            ("ranged_weapon", ranged_weapon_probe),
        ) if enabled
    }
    single_client_session = _uses_single_client_session(active_probes)
    source_before = frozen_deployment_sources(
        b03_fixed_route_probe=b03_fixed_route_probe,
        b03_shape_probe=b03_shape_probe,
        r25_planning_information_probe=r25_planning_information_probe,
        b05_jump_calibration_probe=b05_jump_calibration_probe,
        b07_step_probe=b07_step_probe,
        b08_ground_modes_probe=b08_ground_modes_probe,
        d165_material_physics_probe=d165_material_physics_probe,
        b10_gap_solver_probe=b10_gap_solver_probe,
        continuous_height_probe=continuous_height_probe,
        b11_world_change_probe=b11_world_change_probe,
        input_buffer_idle_probe=input_buffer_idle_probe,
        c1_moving_melee_probe=c1_moving_melee_probe,
        c1_melee_jump_probe=c1_melee_jump_probe,
        c1_external_motion_probe=c1_external_motion_probe,
        c1r_control_frame_probe=c1r_control_frame_probe,
        b12a_attack_evidence_probe=b12a_attack_evidence_probe,
        b12b_partial_combat_probe=b12b_partial_combat_probe,
        t263_corridor_probe=t263_probe,
        shield_hold_probe=shield_hold_probe,
        sound_probe=sound_probe,
        ranged_weapon_probe=ranged_weapon_probe,
    )
    if server_aggro_probe:
        from scripts.server_aggro_probe_runtime import source_hashes as aggro_source_hashes
        source_before.update(aggro_source_hashes())
    deadline = time.perf_counter_ns() + round((timeout - 25) * 1e9)
    failure, cleanup_failures, checks, sessions = None, [], [], []
    b10_lifecycles = []
    diagnostic_failures = []
    session_records = []
    server = server_identity = None
    aggro_helper = None
    server_log = None
    provenance = {}
    try:
        provenance["launch"] = inspect_launch(launch, gradle_home=gradle_home)
        provenance["assets"] = verify_assets(gradle_home=gradle_home)
        c1_artifact = None
        if (t263_probe or c1_moving_melee_probe or c1_melee_jump_probe or c1_external_motion_probe
                or b12b_partial_combat_probe or server_aggro_probe or direct_probe):
            from scripts.build_fabric_c1_fixture import build_fixture
            c1_artifact = build_fixture()
        provenance.update(prepare_scenario(
            run_dir, seed=seed, port=server_port, container_probe=container_probe,
            visibility_probe=visibility_probe, c1_fixture=c1_artifact,
            gradle_home=gradle_home,
        ))
        aggro_artifacts = None
        if server_aggro_probe:
            from scripts.server_aggro_probe_runtime import prepare_aggro_artifacts
            aggro_artifacts = prepare_aggro_artifacts(run_dir / "server", record_paths=server_aggro_record_paths)
            provenance["server_aggro_artifacts"] = aggro_artifacts
        server_log = (run_dir / "server-console.log").open("xb")
        server_env = client_environment(dict(os.environ), token="0" * 64, server_port=server_port, ipc_port=ipc_port)
        for key in tuple(server_env):
            if key.startswith("MC2P_"): del server_env[key]
        if c1_artifact is None:
            server_command = [str(JAVA), "-Xms256M", "-Xmx1G", *PROXY_ARGS,
                              "-jar", str(run_dir / "server/server.jar"), "nogui"]
        else:
            server_command = [str(JAVA), "-Xms256M", "-Xmx1G", *PROXY_ARGS,
                *c1_artifact.launch["jvm_args"], "-cp",
                os.pathsep.join(str(ROOT / item["path"])
                                for item in c1_artifact.launch["classpath"]),
                c1_artifact.launch["main_class"], *c1_artifact.launch["game_args"]]
        if server_aggro_probe:
            from scripts.server_aggro_probe_runtime import server_aggro_jvm_args
            server_command[1:1] = server_aggro_jvm_args(aggro_artifacts)
        if sound_probe or ranged_weapon_probe:
            server_command.insert(1, "-Dmc2p.fixtureTruth.player=MC2PProbe")
        write_json_atomic(run_dir / "server-command.json", server_command)
        server = subprocess.Popen(server_command, cwd=run_dir / "server", env=server_env, stdin=subprocess.PIPE,
            stdout=server_log, stderr=subprocess.STDOUT, creationflags=subprocess.CREATE_NO_WINDOW)
        server_identity = ClientProcessIdentity(server.pid, psutil.Process(server.pid).create_time())
        write_json_atomic(run_dir / "server-identity.json", asdict(server_identity))
        ready_deadline = min(deadline, time.perf_counter_ns() + 60_000_000_000)
        while True:
            _live(server_identity)
            if 'Done (' in (run_dir / "server-console.log").read_text("utf-8", errors="replace"):
                break
            if time.perf_counter_ns() >= ready_deadline:
                raise TimeoutError("independent server startup deadline exceeded")
            time.sleep(.05)
        if server_aggro_probe:
            from scripts.server_aggro_probe_runtime import start_helper_client
            aggro_helper = start_helper_client(launch, run_dir, aggro_artifacts,
                server_port=server_port, ipc_port=ipc_port, timeout=timeout, deadline_ns=deadline)
        previous_gui = None
        client_count = 1 if single_client_session else 2
        for number in range(client_count):
            directory = run_dir / f"client-{number}"
            directory.mkdir(exist_ok=False)
            options = "pauseOnLostFocus:false\nrenderDistance:2\nsimulationDistance:5\nmaxFps:60\nenableVsync:false\ntutorialStep:none\njoinedFirstServer:true\nskipMultiplayerWarning:true\nsoundCategory_master:0.0\n"
            if (r25_planning_information_probe or b05_jump_calibration_probe or b07_step_probe or b08_ground_modes_probe or d165_material_physics_probe or b10_gap_solver_probe or continuous_height_probe or b11_world_change_probe or input_buffer_idle_probe or c1_probe or direct_probe):
                options += "autoJump:false\n"
            (directory / "options.txt").write_text(options, encoding="utf-8")
            token = secrets.token_hex(32)
            environment = client_environment(dict(os.environ), token=token, server_port=server_port, ipc_port=ipc_port,
                time_diagnostics=time_diagnostics,block_parity_diagnostics=block_parity,
                physics_tick_diagnostics=physics_tick_diagnostics,
                ftick_diagnostics=ftick_diagnostics,
                session_timeout_seconds=timeout,
                control_diagnostics=(
                    c1r_control_frame_probe or b12b_partial_combat_probe
                ))
            player_uuid = str(uuid.UUID(bytes=hashlib.md5(b"OfflinePlayer:MC2PProbe").digest(), version=3))
            aggro_client_args = []
            if server_aggro_probe:
                from scripts.server_aggro_probe_runtime import client_aggro_jvm_args
                aggro_client_args = client_aggro_jvm_args(aggro_artifacts)
            exploration_jvm_args = []
            if os.environ.get('MC2P_EXPLORATION_PROBE') == '1':
                environment['MC2P_EXPLORATION_PROBE'] = '1'
                exploration_jvm_args = json.loads(os.environ.get('MC2P_EXPLORATION_JVM_ARGS', '[]'))
                if exploration_jvm_args not in ([], ['-Dmc2p.surface.fullViewAir=true'],
                                                ['-Dmc2p.surface.fullViewAir=false']):
                    raise ValueError('invalid exploration JVM arguments')
            arguments = ["-Xms256M", "-Xmx2G", *aggro_client_args, *PROXY_ARGS, "-Djava.net.preferIPv4Stack=true", *launch["jvm_args"], *exploration_jvm_args,
                "-cp", os.pathsep.join(str(ROOT / item["path"]) for item in launch["classpath"]), launch["main_class"],
                "--username", "MC2PProbe", "--uuid", player_uuid, "--accessToken", "0", "--version", "1.21",
                "--gameDir", str(directory), "--quickPlayMultiplayer", f"127.0.0.1:{server_port}"]
            write_argument_file(directory / "client.args", arguments)
            process = identity = backend = runtime = None
            b10_lifecycle = {} if b10_gap_solver_probe else None
            client_preclosed = False
            with (directory / "console.log").open("xb") as output:
                transport = DeploymentTransport(port=ipc_port)
                try:
                    process = subprocess.Popen([str(JAVA), "@" + str(directory / "client.args")], cwd=directory, env=environment,
                        stdin=subprocess.DEVNULL, stdout=output, stderr=subprocess.STDOUT, creationflags=subprocess.CREATE_NO_WINDOW)
                    identity = ClientProcessIdentity(process.pid, psutil.Process(process.pid).create_time())
                    write_json_atomic(directory / "identity.json", asdict(identity))
                    backend = create_deployment_backend(transport, identity, token, server_port,
                        d138_continuity=(r25_planning_information_probe
                            and (os.environ.get("MC2P_D138_CONTINUITY_PROBE") == "1"
                                 or os.environ.get("MC2P_EXPLORATION_PROBE") == "1")),
                        melee_navigation=(t263_probe or c1_moving_melee_probe
                            or c1_melee_jump_probe
                            or c1_external_motion_probe or b12b_partial_combat_probe))
                    if b11_world_change_probe:
                        from scripts.r27_placement_runtime import InventoryDelayTestBackend
                        backend = InventoryDelayTestBackend(backend)
                    if direct_probe:
                        trace = None
                    elif c1_probe:
                        from mc2p.runtime.async_trace import BoundedAsyncTraceWriter
                        from mc2p.runtime.segmented_trace import SegmentedTraceWriter
                        trace = BoundedAsyncTraceWriter(
                            SegmentedTraceWriter(directory / "runtime-trace" / "trace"),
                            # A full C1 batch emits short bursts of leases,
                            # intents and observations faster than the JSONL
                            # sink can serialize them. Keep the control thread
                            # non-blocking while retaining the bounded evidence.
                            capacity=2048,
                        )
                    else:
                        trace = _runtime_trace(
                            directory,
                            backend,
                            capture_close_diagnostics=(
                                _captures_close_diagnostics(
                                    active_probes,
                                    time_diagnostics=time_diagnostics,
                                )
                            ),
                            async_delivery=b10_gap_solver_probe,
                        )
                    if c1_probe and time_diagnostics:
                        trace = _RuntimeDiagnosticsTrace(directory, backend, trace)
                    if r25_planning_information_probe and time_diagnostics:
                        trace = _RuntimeDiagnosticsTrace(directory, backend, trace)
                    if not direct_probe:
                        runtime = PlayerRuntimeV1(backend,trace)
                    if runtime is not None and os.environ.get('MC2P_EXPLORATION_PROBE') == '1':
                        from scripts.full_view_air_telemetry import install_adapter_timing
                        install_adapter_timing(runtime.navigation_observation_adapter)
                    if isinstance(trace, _RuntimeDiagnosticsTrace):
                        trace.bind_runtime(runtime)
                    episode = f"fabric-{seed}-{number}"
                    session_owner = backend if direct_probe else runtime
                    reset = session_owner.reset(ResetRequestV0(f"reset-{number}", episode, "remote-session", 0,
                        min(deadline, time.perf_counter_ns() + 90_000_000_000)))
                    if not reset.succeeded:
                        raise RuntimeError(str(reset.failure))
                    proof = _connection_proof(server_identity, identity, backend.peer_identity_proof, server_port)
                    write_json_atomic(directory / "connection-proof.json", proof)
                    if not validate_connection_evidence(proof, server_port=server_port, ipc_port=ipc_port):
                        raise RuntimeError("independent OS connection proof failed")
                    initial = reset.observation if direct_probe else runtime.observation
                    air_evidence = None
                    if ranged_weapon_probe:
                        from scripts.ranged_weapon_probe import run_ranged_weapon_probe

                        def write_ranged_fixture(commands):
                            server.stdin.write(("\n".join(commands) + "\n").encode("utf-8"))
                            server.stdin.flush()
                            append_jsonl(directory / "ranged-weapon-fixture-commands.jsonl",
                                         {"commands": list(commands)})
                        stages, rows, episode_checks, direct_final = run_ranged_weapon_probe(
                            backend, initial, directory, write_ranged_fixture, deadline,
                            truth_path=run_dir / "server" / "fixture-entity-truth.jsonl",
                        )
                    elif sound_probe:
                        def write_sound_fixture(commands):
                            server.stdin.write(("\n".join(commands) + "\n").encode("utf-8"))
                            server.stdin.flush()
                            append_jsonl(directory / "sound-fixture-commands.jsonl",
                                         {"commands": list(commands)})
                        stages, rows, episode_checks, direct_final = _run_sound_probe(
                            backend, initial, directory,
                            run_dir / "server" / "fixture-entity-truth.jsonl",
                            write_sound_fixture, deadline,
                        )
                    elif shield_hold_probe:
                        def write_shield_fixture(commands):
                            server.stdin.write(("\n".join(commands) + "\n").encode("utf-8"))
                            server.stdin.flush()
                            append_jsonl(directory / "shield-hold-fixture-commands.jsonl",
                                         {"commands": list(commands)})
                        stages, rows, episode_checks, direct_final = _run_shield_hold_probe(
                            backend, initial, directory,
                            run_dir / "server" / "c1-fixture-events.jsonl",
                            write_shield_fixture, deadline, seed, shield_hold_repeats,
                        )
                    elif server_aggro_probe:
                        from scripts.server_aggro_probe_runtime import run_server_aggro_runtime
                        def write_aggro_fixture(commands):
                            if server is None or server.stdin is None:
                                raise RuntimeError("aggro fixture command channel unavailable")
                            server.stdin.write(("\n".join(commands) + "\n").encode("utf-8"))
                            server.stdin.flush()
                            append_jsonl(directory / "server-aggro-commands.jsonl", {"commands": list(commands)})
                        stages, rows, episode_checks = run_server_aggro_runtime(
                            runtime, backend, episode, directory, deadline,
                            fixture_writer=write_aggro_fixture,
                            fixture_events=run_dir / "server" / "server-aggro-fixture-events.jsonl",
                            world_seed=seed)
                    elif b02_air_probe:
                        from scripts.visual_air_runtime import run_visual_air_runtime

                        def write_visual_air_fixture(commands, label):
                            if server is None or server.stdin is None:
                                raise RuntimeError("visual air fixture command channel is unavailable")
                            server.stdin.write(("\n".join(commands) + "\n").encode("utf-8"))
                            server.stdin.flush()
                            append_jsonl(directory / "visual-air-fixture-commands.jsonl", {
                                "label": label,
                                "commands": list(commands),
                            })

                        stages, rows, episode_checks = run_visual_air_runtime(
                            runtime, backend, episode, directory, deadline,
                            fixture_writer=write_visual_air_fixture,
                            diagnostics_builder=observation_pipeline_diagnostics,
                        )
                        air_evidence = stages["fixed_cases"]
                    elif surface_cost_probe:
                        from scripts.surface_perception_cost_runtime import run_surface_cost_runtime

                        def write_surface_cost_fixture(scene):
                            if server is None or server.stdin is None:
                                raise RuntimeError("surface cost fixture command channel is unavailable")
                            commands = [
                                "difficulty peaceful",
                                "gamerule doDaylightCycle false",
                                "time set noon",
                                "weather clear",
                                "gamemode creative MC2PProbe",
                                *scene.commands,
                                (f"tp MC2PProbe {scene.x + .5} {scene.y} {scene.z + .5} "
                                 f"{scene.yaw} {scene.pitch}"),
                            ]
                            server.stdin.write(("\n".join(commands) + "\n").encode("utf-8"))
                            server.stdin.flush()
                            append_jsonl(directory / "surface-cost-fixture-commands.jsonl", {
                                "scene": scene.name,
                                "commands": commands,
                            })

                        stages, rows, episode_checks = run_surface_cost_runtime(
                            runtime, backend, episode, directory, deadline,
                            fixture_writer=write_surface_cost_fixture,
                            diagnostics_builder=observation_pipeline_diagnostics,
                        )
                    elif visibility_probe and number==0:
                        from scripts.fabric_visibility_scenario import (
                            evaluate_visibility_stages,
                            run_visibility_runtime,
                        )
                        stages,rows,episode_checks=run_visibility_runtime(runtime,backend,episode,directory,deadline)
                        episode_checks+=evaluate_visibility_stages(stages)
                    elif mining_probe:
                        from scripts.mining_runtime_core import run_mining_scenario, run_mining_reconnect, evaluate_mining
                        rows, stages, episode_checks = [], {}, []
                        def mining_diagnostic():
                            row = dict(episode_id=episode, observation_sequence_id=runtime.observation.sequence_id,
                                       diagnostics=backend.last_diagnostics)
                            rows.append(row)
                            append_jsonl(directory / "diagnostics.jsonl", row)
                        if number == 0:
                            stages = run_mining_scenario(runtime, directory, deadline, on_observation=mining_diagnostic)
                        else:
                            episode_checks = run_mining_reconnect(runtime, directory, deadline, sessions[0]["final"],
                                                                  on_observation=mining_diagnostic)
                    elif b03_fixed_route_probe:
                        from scripts.fixed_route_runtime_core import run_fixed_route_runtime
                        def write_b03_fixture(positions, material):
                            if material not in {
                                "minecraft:stone", "minecraft:air", "minecraft:grass_block",
                            }:
                                raise ValueError("undeclared B03 fixture material")
                            if server is None or server.stdin is None:
                                raise RuntimeError("B03 fixture server command channel is unavailable")
                            commands = [
                                f"setblock {x} {y} {z} {material} replace"
                                for x, y, z in positions
                            ]
                            server.stdin.write(("\n".join(commands) + "\n").encode("utf-8"))
                            server.stdin.flush()
                            append_jsonl(directory / "b03-fixture-commands.jsonl", dict(
                                material=material, positions=[list(position) for position in positions],
                            ))
                        stages, rows, episode_checks = run_fixed_route_runtime(
                            runtime, backend, episode, directory, deadline,
                            fixture_writer=write_b03_fixture,
                        )
                    elif b03_shape_probe:
                        from scripts.fixed_route_shape_runtime import run_fixed_route_shape_runtime
                        stages, rows, episode_checks = run_fixed_route_shape_runtime(
                            runtime, backend, episode, directory, deadline,
                        )
                    elif r25_planning_information_probe:
                        from scripts.r25_planning_information_runtime import (
                            run_r25_planning_information_runtime,
                        )
                        if os.environ.get("MC2P_R28_PRODUCT_PROBE") == "1":
                            from scripts.r28_product_fabric_runtime import run_r28_product_runtime
                            run_r25_planning_information_runtime = run_r28_product_runtime
                        if os.environ.get("MC2P_F2_GROUND_ROUTE_PROBE") == "1":
                            from scripts.f2_ground_route_runtime import run_f2_ground_route_runtime
                            run_r25_planning_information_runtime = run_f2_ground_route_runtime
                        if os.environ.get("MC2P_ACTION_CONTINUITY_PROBE") == "1":
                            from scripts.action_continuity_fabric_runtime import run_action_continuity_runtime
                            run_r25_planning_information_runtime = run_action_continuity_runtime
                        if os.environ.get("MC2P_D138_CONTINUITY_PROBE") == "1":
                            from scripts.d138_continuity_fabric_runtime import run_d138_continuity_runtime
                            run_r25_planning_information_runtime = run_d138_continuity_runtime
                        if os.environ.get("MC2P_EXPLORATION_PROBE") == "1":
                            from scripts.exploration_fabric_runtime import run_exploration_fabric_runtime
                            run_r25_planning_information_runtime = run_exploration_fabric_runtime
                        if runtime_probe is not None:
                            run_r25_planning_information_runtime = runtime_probe
                        def write_r25_fixture(commands):
                            if server is None or server.stdin is None:
                                raise RuntimeError(
                                    "R25 fixture server command channel is unavailable"
                                )
                            server.stdin.write(("\n".join(commands) + "\n").encode("utf-8"))
                            server.stdin.flush()
                            append_jsonl(
                                directory / "r25-fixture-commands.jsonl",
                                {"commands": list(commands)},
                            )
                        stages, rows, episode_checks = (
                            run_r25_planning_information_runtime(
                                runtime,
                                backend,
                                episode,
                                directory,
                                deadline,
                                fixture_writer=write_r25_fixture,
                                trace_owns_diagnostics=time_diagnostics,
                            )
                        )
                    elif b05_jump_calibration_probe:
                        from scripts.jump_up_calibration_runtime import run_jump_up_calibration_runtime
                        def write_b05_fixture(positions, material):
                            if material not in {"minecraft:air", "minecraft:grass_block"}:
                                raise ValueError("undeclared B05 fixture material")
                            if server is None or server.stdin is None:
                                raise RuntimeError("B05 fixture server command channel is unavailable")
                            commands = [
                                f"setblock {x} {y} {z} {material} replace"
                                for x, y, z in positions
                            ]
                            server.stdin.write(("\n".join(commands) + "\n").encode("utf-8"))
                            server.stdin.flush()
                            append_jsonl(directory / "b05-fixture-commands.jsonl", dict(
                                material=material,
                                positions=[list(position) for position in positions],
                            ))
                        stages, rows, episode_checks = run_jump_up_calibration_runtime(
                            runtime, backend, episode, directory, deadline,
                            fixture_writer=write_b05_fixture,
                        )
                    elif b07_step_probe:
                        from scripts.step_transition_runtime import run_step_transition_runtime
                        allowed_materials = {
                            "minecraft:air", "minecraft:grass_block",
                            "minecraft:smooth_stone_slab[type=bottom]",
                            "minecraft:smooth_stone_slab[type=top]",
                            "minecraft:oak_stairs[facing=south,half=bottom,shape=straight,waterlogged=false]",
                            "minecraft:oak_stairs[facing=south,half=bottom,shape=inner_left,waterlogged=false]",
                            "minecraft:white_carpet", "minecraft:snow[layers=2]",
                            "minecraft:snow[layers=4]", "minecraft:snow[layers=5]",
                            "minecraft:snow[layers=6]",
                            "minecraft:oak_stairs[facing=east,half=bottom,shape=straight,waterlogged=false]",
                            "minecraft:dirt_path", "minecraft:oak_fence",
                            "minecraft:cobblestone_wall", "minecraft:iron_bars",
                            "minecraft:oak_trapdoor[facing=north,half=bottom,open=false,powered=false,waterlogged=false]",
                            "minecraft:oak_trapdoor[facing=north,half=bottom,open=true,powered=false,waterlogged=false]",
                            "minecraft:farmland[moisture=0]",
                        }
                        def write_b07_fixture(positions, material):
                            if material not in allowed_materials:
                                raise ValueError("undeclared B07 Step fixture material")
                            if server is None or server.stdin is None:
                                raise RuntimeError("B07 fixture server command channel is unavailable")
                            commands = [f"setblock {x} {y} {z} {material} replace"
                                        for x, y, z in positions]
                            server.stdin.write(("\n".join(commands) + "\n").encode("utf-8"))
                            server.stdin.flush()
                            append_jsonl(directory / "b07-step-fixture-commands.jsonl", dict(
                                material=material,
                                positions=[list(position) for position in positions],
                            ))
                        def teleport_b07_player(x, y, z, yaw, pitch):
                            if server is None or server.stdin is None:
                                raise RuntimeError("B07 fixture server command channel is unavailable")
                            command = f"tp MC2PProbe {x:.6f} {y:.6f} {z:.6f} {yaw:.6f} {pitch:.6f}"
                            server.stdin.write((command + "\n").encode("utf-8"))
                            server.stdin.flush()
                            append_jsonl(directory / "b07-step-teleports.jsonl", dict(
                                x=x, y=y, z=z, yaw=yaw, pitch=pitch,
                            ))
                        stages, rows, episode_checks = run_step_transition_runtime(
                            runtime, backend, episode, directory, deadline,
                            fixture_writer=write_b07_fixture,
                            player_teleporter=teleport_b07_player,
                        )
                    elif b08_ground_modes_probe:
                        from scripts.ground_modes_runtime import run_ground_modes_runtime
                        allowed_materials = {"minecraft:air", "minecraft:grass_block"}
                        def write_b08_fixture(positions, material):
                            if material not in allowed_materials:
                                raise ValueError("undeclared B08 ground-mode fixture material")
                            if server is None or server.stdin is None:
                                raise RuntimeError("B08 fixture server command channel is unavailable")
                            commands = [f"setblock {x} {y} {z} {material} replace"
                                        for x, y, z in positions]
                            server.stdin.write(("\n".join(commands) + "\n").encode("utf-8"))
                            server.stdin.flush()
                            append_jsonl(directory / "b08-fixture-commands.jsonl", dict(
                                material=material, positions=[list(position) for position in positions],
                            ))
                        def teleport_b08_player(x, y, z, yaw, pitch):
                            if server is None or server.stdin is None:
                                raise RuntimeError("B08 fixture server command channel is unavailable")
                            command = f"tp MC2PProbe {x:.6f} {y:.6f} {z:.6f} {yaw:.6f} {pitch:.6f}"
                            server.stdin.write((command + "\n").encode("utf-8"))
                            server.stdin.flush()
                            append_jsonl(directory / "b08-teleports.jsonl", dict(
                                x=x, y=y, z=z, yaw=yaw, pitch=pitch,
                            ))
                        stages, rows, episode_checks = run_ground_modes_runtime(
                            runtime, backend, episode, directory, deadline,
                            fixture_writer=write_b08_fixture,
                            player_teleporter=teleport_b08_player,
                        )
                    elif d165_material_physics_probe:
                        material_probe = runpy.run_path(str(ROOT / _D165_MATERIAL_SCRIPT))

                        def write_material_commands(commands):
                            if server is None or server.stdin is None:
                                raise RuntimeError("D165 fixture server command channel is unavailable")
                            server.stdin.write(("\n".join(commands) + "\n").encode("utf-8"))
                            server.stdin.flush()

                        stages, rows, episode_checks = material_probe["run"](
                            runtime, episode, directory, deadline,
                            command_writer=write_material_commands,
                            record_diagnostic=lambda rows: _record_observation_diagnostic(
                                rows, directory, runtime, backend,
                            ),
                        )
                    elif b10_gap_solver_probe:
                        from scripts.b10_gap_solver_runtime import run_b10_gap_solver_runtime
                        allowed_materials = {
                            "minecraft:air", "minecraft:grass_block", "minecraft:stone",
                        }
                        def write_b10_fixture(positions, material):
                            if material not in allowed_materials:
                                raise ValueError("undeclared B10 gap-solver fixture material")
                            if server is None or server.stdin is None:
                                raise RuntimeError("B10 fixture server command channel is unavailable")
                            commands = [f"setblock {x} {y} {z} {material} replace"
                                        for x, y, z in positions]
                            server.stdin.write(("\n".join(commands) + "\n").encode("utf-8"))
                            server.stdin.flush()
                            append_jsonl(directory / "b10-fixture-commands.jsonl", dict(
                                material=material,
                                positions=[list(position) for position in positions],
                            ))
                        def teleport_b10_player(x, y, z, yaw, pitch):
                            if server is None or server.stdin is None:
                                raise RuntimeError("B10 fixture server command channel is unavailable")
                            command = f"tp MC2PProbe {x:.6f} {y:.6f} {z:.6f} {yaw:.6f} {pitch:.6f}"
                            server.stdin.write((command + "\n").encode("utf-8"))
                            server.stdin.flush()
                            append_jsonl(directory / "b10-teleports.jsonl", dict(
                                x=x, y=y, z=z, yaw=yaw, pitch=pitch,
                            ))
                        stages, rows, episode_checks = run_b10_gap_solver_runtime(
                            runtime, backend, episode, directory, deadline,
                            fixture_writer=write_b10_fixture,
                            player_teleporter=teleport_b10_player,
                            pipeline_diagnostic=lambda: observation_pipeline_diagnostics(runtime, backend),
                            lifecycle_report=b10_lifecycle,
                            targeted_probe=b10_targeted_probe,
                        )
                    elif continuous_height_probe:
                        from scripts.continuous_height_runtime import (
                            run_continuous_height_runtime,
                        )
                        def write_continuous_height_fixture(commands, trial):
                            if server is None or server.stdin is None:
                                raise RuntimeError(
                                    "continuous-height fixture server command "
                                    "channel is unavailable"
                                )
                            server.stdin.write(
                                ("\n".join(commands) + "\n").encode("utf-8")
                            )
                            server.stdin.flush()
                            append_jsonl(
                                directory / "continuous-height-fixture-commands.jsonl",
                                {"trial_id": trial["trial_id"],
                                 "commands": list(commands)},
                            )
                        stages, rows, episode_checks = run_continuous_height_runtime(
                            runtime, backend, episode, directory, deadline,
                            fixture_writer=write_continuous_height_fixture,
                            pipeline_diagnostic=lambda: observation_pipeline_diagnostics(
                                runtime, backend,
                            ),
                            review20_only=review20_only,
                            full_matrix=continuous_height_full_matrix,
                            shard_index=matrix_shard_index,
                            shard_count=matrix_shard_count,
                        )
                    elif b11_world_change_probe:
                        from scripts.b11_world_change_runtime import run_b11_world_change_runtime
                        def write_b11_fixture(commands, trial):
                            if server is None or server.stdin is None:
                                raise RuntimeError("B11 fixture server command channel is unavailable")
                            server.stdin.write(("\n".join(commands) + "\n").encode("utf-8"))
                            server.stdin.flush()
                            append_jsonl(directory / "b11-fixture-commands.jsonl", {
                                "trial_id": trial["trial_id"],
                                "commands": list(commands),
                            })
                        stages, rows, episode_checks = run_b11_world_change_runtime(
                            runtime, backend, episode, directory, deadline,
                            fixture_writer=write_b11_fixture,
                            pipeline_diagnostic=lambda: observation_pipeline_diagnostics(
                                runtime, backend,
                            ),
                        )
                    elif input_buffer_idle_probe:
                        from scripts.input_buffer_idle_runtime import run_input_buffer_idle_runtime
                        stages, rows, episode_checks = run_input_buffer_idle_runtime(
                            runtime, backend, episode, directory, deadline,
                        )
                    elif b12a_attack_evidence_probe:
                        from scripts.b12a_fabric_runtime import run_b12a_fabric_runtime
                        def write_b12a_fixture(commands, trial):
                            if server is None or server.stdin is None:
                                raise RuntimeError("B12-A fixture server command channel is unavailable")
                            server.stdin.write(("\n".join(commands) + "\n").encode("utf-8"))
                            server.stdin.flush()
                            append_jsonl(directory / "b12a-fixture-commands.jsonl", {
                                "trial_id": trial["trial_id"], "commands": list(commands),
                            })
                        stages, rows, episode_checks = run_b12a_fabric_runtime(
                            runtime, episode, directory, deadline, world_seed=seed,
                            code_hashes=source_before, fixture_writer=write_b12a_fixture,
                        )
                    elif b12b_partial_combat_probe:
                        from scripts.b12b_partial_combat_runtime import (
                            run_b12b_partial_combat_runtime,
                        )
                        def write_b12b_fixture(commands, trial):
                            if server is None or server.stdin is None:
                                raise RuntimeError(
                                    "B12-B fixture server command channel is unavailable"
                                )
                            server.stdin.write(
                                ("\n".join(commands) + "\n").encode("utf-8")
                            )
                            server.stdin.flush()
                            append_jsonl(
                                directory / "b12b-fixture-commands.jsonl",
                                {
                                    "trial_id": trial["trial_id"],
                                    "commands": list(commands),
                                },
                            )
                        stages, rows, episode_checks = (
                            run_b12b_partial_combat_runtime(
                                runtime, backend, episode, directory, deadline,
                                world_seed=seed,
                                code_hashes=source_before,
                                fixture_writer=write_b12b_fixture,
                                fixture_events=(
                                    run_dir / "server" / "c1-fixture-events.jsonl"
                                ),
                            )
                        )
                    elif c1r_control_frame_probe:
                        from scripts.c1r_control_frame_runtime import run_c1r_control_frame_runtime
                        def write_c1r_fixture(commands, trial):
                            if server is None or server.stdin is None:
                                raise RuntimeError("R1 fixture server command channel is unavailable")
                            server.stdin.write(("\n".join(commands) + "\n").encode("utf-8"))
                            server.stdin.flush()
                            append_jsonl(directory / "c1r-control-frame-fixture-commands.jsonl", {
                                "trial_id": trial["trial_id"], "commands": list(commands),
                            })
                        stages, rows, episode_checks = run_c1r_control_frame_runtime(
                            runtime, episode, directory, deadline, world_seed=seed,
                            code_hashes=source_before, fixture_writer=write_c1r_fixture,
                        )
                    elif c1_melee_jump_probe:
                        from scripts.c1_melee_jump_runtime import run_c1_melee_jump_runtime
                        def write_c1_jump_fixture(commands, trial):
                            if server is None or server.stdin is None:
                                raise RuntimeError("C1 jump fixture command channel is unavailable")
                            server.stdin.write(("\n".join(commands) + "\n").encode("utf-8"))
                            server.stdin.flush()
                            append_jsonl(directory / "c1-melee-jump-fixture-commands.jsonl", {
                                "trial_id": trial["trial_id"], "commands": list(commands),
                            })
                        stages, rows, episode_checks = run_c1_melee_jump_runtime(
                            runtime, backend, episode, directory, deadline, world_seed=seed,
                            code_hashes=source_before, fixture_writer=write_c1_jump_fixture,
                            fixture_events=run_dir / "server" / "c1-fixture-events.jsonl",
                        )
                    elif t263_probe:
                        from scripts.t263_knockback_corridor_runtime import run_t263_runtime, append_row
                        def write_t263_fixture(commands, trial):
                            if server is None or server.stdin is None:
                                raise RuntimeError("T263 fixture command channel unavailable")
                            server.stdin.write(("\n".join(commands) + "\n").encode("utf-8"))
                            server.stdin.flush()
                            append_row(directory / "t263-fixture-commands.jsonl", {
                                "trial_id": trial["trial_id"], "commands": list(commands),
                            })
                        stages, rows, episode_checks = run_t263_runtime(
                            runtime, backend, episode, directory, deadline, world_seed=seed,
                            code_hashes=source_before, fixture_writer=write_t263_fixture,
                            fixture_events=run_dir / "server" / "c1-fixture-events.jsonl",
                            variant=t263_variant, seeds=t263_seeds,
                        )
                    elif c1_moving_melee_probe:
                        from scripts.c1_moving_melee_runtime import run_c1_moving_melee_runtime
                        def write_c1b_fixture(commands, trial):
                            if server is None or server.stdin is None:
                                raise RuntimeError("C1-B fixture server command channel is unavailable")
                            server.stdin.write(("\n".join(commands) + "\n").encode("utf-8"))
                            server.stdin.flush()
                            append_jsonl(directory / "c1-moving-fixture-commands.jsonl", {
                                "trial_id": trial["trial_id"], "commands": list(commands),
                            })
                        stages, rows, episode_checks = run_c1_moving_melee_runtime(
                            runtime, backend, episode, directory, deadline, world_seed=seed,
                            code_hashes=source_before, fixture_writer=write_c1b_fixture,
                            fixture_events=run_dir / "server" / "c1-fixture-events.jsonl",
                        )
                    elif c1_external_motion_probe:
                        from scripts.c1_external_motion_runtime import run_c1_external_motion_runtime
                        def write_c1c_fixture(commands, trial):
                            if server is None or server.stdin is None:
                                raise RuntimeError("C1-C fixture server command channel is unavailable")
                            server.stdin.write(("\n".join(commands) + "\n").encode("utf-8"))
                            server.stdin.flush()
                            append_jsonl(directory / "c1-external-motion-fixture-commands.jsonl", {
                                "trial_id": trial["trial_id"], "commands": list(commands),
                            })
                        stages, rows, episode_checks = run_c1_external_motion_runtime(
                            runtime, backend, episode, directory, deadline, world_seed=seed,
                            code_hashes=source_before, fixture_writer=write_c1c_fixture,
                            fixture_events=run_dir / "server" / "c1-fixture-events.jsonl",
                        )
                    else:
                        scenario = run_container_scenario if container_probe else _scenario
                        stages, rows, previous_gui = scenario(runtime, backend, episode, directory, deadline, previous_gui)
                        air_evidence = None
                    final = direct_final if direct_probe else runtime.observation
                    if (b03_fixed_route_probe or b03_shape_probe or r25_planning_information_probe or b05_jump_calibration_probe or b07_step_probe or b08_ground_modes_probe or d165_material_physics_probe or b10_gap_solver_probe or continuous_height_probe or b11_world_change_probe or input_buffer_idle_probe or c1_probe or surface_cost_probe or server_aggro_probe or direct_probe):
                        # Motion scenarios can produce large offline reports. Close
                        # the live control session before parsing and serializing
                        # them, otherwise the fixed client input-sample ledger can
                        # fill while no Runtime step is consuming receipts.
                        cleanup, close_failures = _close_client(
                            runtime, backend, transport, process, identity,
                            b10_lifecycle=b10_lifecycle,
                        )
                        client_preclosed = True
                        cleanup_failures.extend(close_failures)
                        if cleanup is not None:
                            write_json_atomic(directory / "cleanup.json", cleanup)
                            if not cleanup["passed"] or not cleanup["graceful"]:
                                cleanup_failures.append(dict(client=number, **cleanup))
                        runtime = backend = process = None
                    if d165_material_physics_probe:
                        material_probe["seal"](directory, stages)
                    if shield_hold_probe:
                        _seal_shield_walk(directory, stages["walking"], episode_checks)
                    if t263_probe:
                        from scripts.t263_summarize import summarize_run
                        stages["summary"] = summarize_run(directory)
                    if (b12b_partial_combat_probe or c1_moving_melee_probe
                            or c1_external_motion_probe):
                        finalize_combat_input_timing(
                            directory, stages, episode_checks,
                            "b12b" if b12b_partial_combat_probe else
                            "c1b" if c1_moving_melee_probe else "c1c",
                        )
                    if b12a_attack_evidence_probe:
                        from mc2p.runtime.segmented_trace import iter_segmented_jsonl
                        from scripts.b12a_fabric_runtime import evaluate_b12a_fabric_records
                        records = list(iter_segmented_jsonl(
                            directory / "runtime-trace" / "trace",
                        ))
                        evaluated, b12a_checks = evaluate_b12a_fabric_records(
                            rows, records,
                        )
                        rows[:] = evaluated
                        stages["trials"] = evaluated
                        stages["trace_stats"] = asdict(trace.stats)
                        write_json_atomic(
                            directory / "b12a-fabric-evidence.json", stages,
                        )
                        episode_checks += b12a_checks + [{
                            "name": "b12a_trace_has_no_delivery_gap",
                            "passed": trace.stats.dropped_records == 0,
                        }]
                    elif b12b_partial_combat_probe:
                        from mc2p.runtime.segmented_trace import iter_segmented_jsonl
                        from scripts.b12b_partial_combat_runtime import (
                            evaluate_b12b_active_target_evidence,
                            evaluate_b12b_positive_evidence,
                        )
                        records = list(iter_segmented_jsonl(
                            directory / "runtime-trace" / "trace",
                        ))
                        control_events = list(iter_segmented_jsonl(
                            directory / "control-events",
                        ))
                        positive_evaluated, b12b_checks = evaluate_b12b_positive_evidence(
                            rows, records, control_events,
                        )
                        active_evaluated, active_checks = (
                            evaluate_b12b_active_target_evidence(
                                rows, records, control_events,
                            )
                        )
                        by_id = {
                            row["trial_id"]: row
                            for row in (
                                *positive_evaluated,
                                *active_evaluated,
                                *stages["evaluated_boundaries"],
                            )
                        }
                        evaluated = [
                            by_id.get(row["trial_id"], row) for row in rows
                        ]
                        rows[:] = evaluated
                        stages["trials"] = evaluated
                        stages["control_event_count"] = len(control_events)
                        stages["trace_stats"] = asdict(trace.stats)
                        write_json_atomic(
                            directory / "b12b-partial-combat-evidence.json",
                            {"trials": evaluated,
                             "checks": b12b_checks + active_checks},
                        )
                        episode_checks += b12b_checks + active_checks + [{
                            "name": "b12b_trace_has_no_delivery_gap",
                            "passed": trace.stats.dropped_records == 0,
                        }]
                    elif c1r_control_frame_probe:
                        from mc2p.runtime.segmented_trace import iter_segmented_jsonl
                        from scripts.c1r_control_frame_runtime import (
                            evaluate_c1r_control_frame_evidence,
                        )
                        records = list(iter_segmented_jsonl(
                            directory / "runtime-trace" / "trace",
                        ))
                        control_events = list(iter_segmented_jsonl(
                            directory / "control-events",
                        ))
                        evaluated, control_checks = evaluate_c1r_control_frame_evidence(
                            rows, control_events,
                        )
                        rows[:] = evaluated
                        stages["trials"] = evaluated
                        stages["control_event_count"] = len(control_events)
                        stages["trace_stats"] = asdict(trace.stats)
                        write_json_atomic(
                            directory / "c1r-control-frame-evidence.json",
                            {"trials": evaluated, "checks": control_checks},
                        )
                        episode_checks += control_checks + [{
                            "name": "r1_trace_has_no_delivery_gap",
                            "passed": trace.stats.dropped_records == 0,
                        }]
                    elif c1_melee_jump_probe:
                        from mc2p.runtime.segmented_trace import iter_segmented_jsonl
                        records = list(iter_segmented_jsonl(directory / "runtime-trace" / "trace"))
                        stages["trace_stats"] = asdict(trace.stats)
                        episode_checks += [{
                            "name": "c1_jump_trace_has_no_delivery_gap",
                            "passed": trace.stats.dropped_records == 0,
                        }]
                    elif c1_moving_melee_probe:
                        from mc2p.runtime.segmented_trace import iter_segmented_jsonl
                        from scripts.c1_moving_melee_evidence import replay_c1_moving_melee
                        records = list(iter_segmented_jsonl(directory / "runtime-trace" / "trace"))
                        replay = replay_c1_moving_melee(
                            directory / "runtime-trace" / "trace",
                        )
                        write_json_atomic(directory / "c1-moving-melee-replay.json", replay)
                        stages["replay"] = replay
                        stages["trace_stats"] = asdict(trace.stats)
                        episode_checks += [
                            {"name": "c1b_offline_replay_matches", "passed": replay["passed"]},
                            {"name": "c1b_trace_has_no_delivery_gap",
                             "passed": trace.stats.dropped_records == 0},
                        ]
                    elif c1_external_motion_probe:
                        from mc2p.runtime.segmented_trace import iter_segmented_jsonl
                        from scripts.c1_external_motion_evidence import replay_c1_external_motion
                        records = list(iter_segmented_jsonl(directory / "runtime-trace" / "trace"))
                        replay = replay_c1_external_motion(
                            directory / "runtime-trace" / "trace",
                        )
                        write_json_atomic(directory / "c1-external-motion-replay.json", replay)
                        stages["replay"] = replay
                        stages["trace_stats"] = asdict(trace.stats)
                        episode_checks += [
                            {"name": "c1c_offline_replay_matches", "passed": replay["passed"]},
                            {"name": "c1c_trace_has_no_delivery_gap",
                             "passed": trace.stats.dropped_records == 0},
                        ]
                    elif t263_probe:
                        from mc2p.runtime.segmented_trace import iter_segmented_jsonl
                        records = list(iter_segmented_jsonl(directory / "runtime-trace" / "trace"))
                        stages["trace_stats"] = asdict(trace.stats)
                        episode_checks += [{
                            "name": "t263_trace_has_no_delivery_gap",
                            "passed": trace.stats.dropped_records == 0,
                        }]
                    elif direct_probe:
                        records = rows
                    else:
                        records = [json.loads(line) for line in (directory / "trace.jsonl").read_text("utf-8").splitlines()]
                    session_records.append(records)
                    if visibility_probe and number==0:
                        pass  # Shared visibility stages already evaluated above.
                    elif mining_probe:
                        if number == 0: episode_checks = evaluate_mining(records, stages)
                    elif (b02_air_probe or b03_fixed_route_probe or b03_shape_probe or r25_planning_information_probe or b05_jump_calibration_probe or b07_step_probe or b08_ground_modes_probe or d165_material_physics_probe or b10_gap_solver_probe or continuous_height_probe or b11_world_change_probe or input_buffer_idle_probe or c1_probe or surface_cost_probe or server_aggro_probe or direct_probe):
                        pass
                    else:
                        episode_checks = (evaluate_container(stages, records) if container_probe else evaluate_stages(
                            {name: stages[name] for name in RUNTIME_STAGES if name in stages}
                        ))
                    if not c1_probe and not server_aggro_probe and not direct_probe:
                        episode_checks += evaluate_trace(records, rows, server_port=server_port,
                        expected_steps=final.sequence_id if (container_probe or mining_probe or visibility_probe or b02_air_probe or b03_fixed_route_probe or b03_shape_probe or r25_planning_information_probe or b05_jump_calibration_probe or b07_step_probe or b08_ground_modes_probe or d165_material_physics_probe or b10_gap_solver_probe or continuous_height_probe or b11_world_change_probe or input_buffer_idle_probe or surface_cost_probe) else 28,
                        require_gui_attempts=not (
                            b02_air_probe or b03_fixed_route_probe or b03_shape_probe or r25_planning_information_probe or b05_jump_calibration_probe or b07_step_probe or b08_ground_modes_probe or d165_material_physics_probe or b10_gap_solver_probe or continuous_height_probe or b11_world_change_probe or input_buffer_idle_probe or surface_cost_probe))
                    checks.extend({**check, "name": f"client-{number}:" + check["name"]} for check in episode_checks)
                    sessions.append(dict(identity=asdict(identity), episode=episode, initial=trace_projection(initial),
                        final=trace_projection(final), stages=stages, proof=proof,
                        b02_air_query=air_evidence,
                        b03_fixed_route=stages if b03_fixed_route_probe else None,
                        b03_shape=stages if b03_shape_probe else None,
                        b04_known_map=None,
                        r25_planning_information=(
                            stages if r25_planning_information_probe else None
                        ),
                        b05_jump_calibration=stages if b05_jump_calibration_probe else None,
                        b05_jump_route=None,
                        b05_jump_acceptance=None,
                        b06_ordinary_material=None,
                        b07_step=stages if b07_step_probe else None))
                    if b08_ground_modes_probe:
                        sessions[-1]["b08_ground_modes"] = stages
                    if b10_gap_solver_probe:
                        sessions[-1]["b10_gap_solver"] = stages
                    if continuous_height_probe:
                        sessions[-1]["continuous_height"] = stages
                    if b11_world_change_probe:
                        sessions[-1]["b11_world_change"] = stages
                    if input_buffer_idle_probe:
                        sessions[-1]["input_buffer_idle"] = stages
                    if c1r_control_frame_probe:
                        sessions[-1]["c1r_control_frame"] = stages
                    if b12a_attack_evidence_probe:
                        sessions[-1]["b12a_attack_evidence"] = stages
                    if b12b_partial_combat_probe:
                        sessions[-1]["b12b_partial_combat"] = stages
                    if surface_cost_probe:
                        sessions[-1]["surface_cost"] = stages
                    if server_aggro_probe:
                        sessions[-1]["server_aggro"] = stages
                    if c1_moving_melee_probe:
                        sessions[-1]["c1_moving_melee"] = stages
                    if c1_melee_jump_probe:
                        sessions[-1]["c1_melee_jump"] = stages
                    if c1_external_motion_probe:
                        sessions[-1]["c1_external_motion"] = stages
                    if t263_probe:
                        sessions[-1]["t263_corridor"] = stages
                    write_json_atomic(directory / "episode.json", sessions[-1])
                finally:
                    if not client_preclosed:
                        cleanup, close_failures = _close_client(
                            runtime, backend, transport, process, identity,
                            b10_lifecycle=b10_lifecycle,
                        )
                        cleanup_failures.extend(close_failures)
                        if cleanup is not None:
                            write_json_atomic(directory / "cleanup.json", cleanup)
                            if not cleanup["passed"] or not cleanup["graceful"]:
                                cleanup_failures.append(dict(client=number, **cleanup))
                    if b10_lifecycle:
                        for item in b10_lifecycle.get("cleanup_failures", ()):
                            cleanup_failures.append({"client": number, **item})
                        b10_lifecycles.append(dict(b10_lifecycle))
                        try:
                            write_json_atomic(
                                directory / "b10-lifecycle.json",
                                b10_lifecycles[-1],
                            )
                        except BaseException as error:
                            cleanup_failures.append({
                                "client": number,
                                "stage": "b10_lifecycle_evidence_write",
                                "type": type(error).__name__,
                                "message": str(error),
                                "traceback": ''.join(traceback.format_exception(error)),
                            })
                    if not direct_probe or not time_diagnostics:
                        time_check, diagnostic_failure = collect_time_evidence(directory, enabled=time_diagnostics)
                        checks.append({**time_check, "name": f"client-{number}:" + time_check["name"]})
                        if diagnostic_failure is not None:
                            diagnostic_failures.append(dict(client=number, **diagnostic_failure))
                    if time_diagnostics and not direct_probe:
                        try:
                            pipeline_report = export_observation_pipeline_evidence(directory)
                            checks.append({
                                "name": f"client-{number}:observation_pipeline_frames_recorded",
                                "passed": pipeline_report["frame_count"] > 0,
                            })
                        except BaseException as error:
                            checks.append({
                                "name": f"client-{number}:observation_pipeline_frames_recorded",
                                "passed": False,
                            })
                            diagnostic_failures.append({
                                "client": number,
                                "stage": "observation_pipeline_export",
                                "type": type(error).__name__,
                                "message": str(error),
                                "traceback": ''.join(traceback.format_exception(error)),
                            })
                    parity_check = dict(
                        name="legacy_block_parity_disabled",
                        passed=not block_parity,
                    )
                    checks.append(dict(parity_check,name=f'client-{number}:'+parity_check['name']))
            _live(server_identity)
            if not port_free(ipc_port):
                raise RuntimeError("old client IPC port survived close")
        first = sessions[0]
        if b03_shape_probe:
            scenarios = first["stages"].get("scenarios", [])
            checks += [
                dict(name="b03_shape_session_has_seven_replays", passed=len(scenarios) == 7),
                dict(name="b03_shape_session_has_line_and_six_circles", passed=
                     {scenario.get("kind") for scenario in scenarios} == {"line", "circle"}
                     and sum(scenario.get("kind") == "circle" for scenario in scenarios) == 6),
            ]
        elif not single_client_session:
            first, second = sessions
            if container_probe:
                checks += evaluate_container_reconnect(first["stages"], session_records[0], second["stages"], session_records[1])
        if b03_fixed_route_probe:
            all_trials = first["stages"]["trials"] + second["stages"]["trials"]
            scenario_counts = {
                scenario: sum(trial["scenario"] == scenario for trial in all_trials)
                for scenario in {trial["scenario"] for trial in all_trials}
            }
            checks += [
                dict(name="b03_each_critical_scenario_has_ten_real_runs",
                     passed=len(all_trials) == 50 and len(scenario_counts) == 5
                     and set(scenario_counts.values()) == {10}),
                dict(name="b03_nonzero_pitch_routes_executed",
                     passed=any(abs(trial["pitch_degrees"]) >= 15 for trial in all_trials)),
            ]
        if not single_client_session:
            start, end = second["initial"], first["final"]
            checks += [dict(name="new_jvm_episode_and_client_clock", passed=first["identity"] != second["identity"]
                and first["episode"] != second["episode"] and end["client_sample"]["clock_id"] != start["client_sample"]["clock_id"]),
                dict(name="same_server_preserves_normal_player_state", passed=start["inventory"]["value"]["selected_hotbar_slot"] == end["inventory"]["value"]["selected_hotbar_slot"]
                    and math.dist([start["position"]["value"][key] for key in ("x", "y", "z")],
                                  [end["position"]["value"][key] for key in ("x", "y", "z")]) < .1)]
        checks.append(dict(name="source_cache_and_launch_unchanged", passed=
            inspect_launch(launch, gradle_home=gradle_home) == provenance["launch"]
            and _hash(run_dir / "server/server.jar", "sha1") == SERVER_SHA1))
    except BaseException as error:
        failure = _exception_details(error)
        (run_dir / "failure.txt").write_text(failure['traceback'], encoding="utf-8", newline='\n')
    finally:
        if aggro_helper is not None:
            from scripts.server_aggro_probe_runtime import stop_helper_client
            try:
                helper_cleanup = stop_helper_client(aggro_helper)
                write_json_atomic(run_dir / "aggro-helper-cleanup.json", helper_cleanup)
                if not helper_cleanup["passed"]:
                    cleanup_failures.append({"aggro_helper": helper_cleanup})
            except BaseException as error:
                cleanup_failures.append({"aggro_helper": _exception_details(error)})
        if server is not None:
            try:
                cleanup = _stop(server, server_identity, server=True)
                write_json_atomic(run_dir / "server-cleanup.json", cleanup)
                if not cleanup["passed"] or not cleanup["graceful"] or cleanup["return_code"] != 0:
                    cleanup_failures.append(dict(server=cleanup))
            except BaseException as error:
                cleanup_failures.append(_exception_details(error))
        if server_log is not None:
            server_log.close()
    source_after = frozen_deployment_sources(
        b03_fixed_route_probe=b03_fixed_route_probe,
        b03_shape_probe=b03_shape_probe,
        r25_planning_information_probe=r25_planning_information_probe,
        b05_jump_calibration_probe=b05_jump_calibration_probe,
        b07_step_probe=b07_step_probe,
        b08_ground_modes_probe=b08_ground_modes_probe,
        d165_material_physics_probe=d165_material_physics_probe,
        b10_gap_solver_probe=b10_gap_solver_probe,
        continuous_height_probe=continuous_height_probe,
        b11_world_change_probe=b11_world_change_probe,
        input_buffer_idle_probe=input_buffer_idle_probe,
        c1_moving_melee_probe=c1_moving_melee_probe,
        c1_melee_jump_probe=c1_melee_jump_probe,
        c1_external_motion_probe=c1_external_motion_probe,
        c1r_control_frame_probe=c1r_control_frame_probe,
        b12a_attack_evidence_probe=b12a_attack_evidence_probe,
        b12b_partial_combat_probe=b12b_partial_combat_probe,
        t263_corridor_probe=t263_probe,
        shield_hold_probe=shield_hold_probe,
        sound_probe=sound_probe,
        ranged_weapon_probe=ranged_weapon_probe,
    )
    if server_aggro_probe:
        source_after.update(aggro_source_hashes())
    checks.append(dict(name='v3_python_and_java_sources_unchanged',passed=source_before==source_after))
    if failure is None and (not checks or not all(check["passed"] for check in checks)):
        failure = dict(type="DeploymentEvidenceFailure", message=str([c["name"] for c in checks if not c["passed"]]))
    result = dict(schema_version="mc2p.fabric-deployment-probe.v2", observation_schema_version="mc2p.observation.v3",
        knowledge_model="block_state_v1", sensor_profile_revision=4,
        visibility_rules_id="surface_visibility_1_21_v1", default_field_profile="navigation_v1",
        field_profiles=["navigation_v1", "interaction_v1"] if (
            mining_probe or container_probe or visibility_probe
            or b11_world_change_probe or c1_probe or surface_cost_probe or shield_hold_probe or ranged_weapon_probe
        ) else ["navigation_v1"],
        seed=seed, provenance=provenance,
        scenario="ranged-weapon" if ranged_weapon_probe else "sound" if sound_probe else "shield-hold" if shield_hold_probe else "t263-corridor" if t263_probe else "server-aggro" if server_aggro_probe else "visibility" if visibility_probe else "mining" if mining_probe else "container" if container_probe
            else "b02-air-query" if b02_air_probe else "b03-fixed-route" if b03_fixed_route_probe
            else "b03-shape-tracking" if b03_shape_probe
            else "r25-planning-information" if r25_planning_information_probe
            else "b05-jump-calibration" if b05_jump_calibration_probe
            else "b07-step" if b07_step_probe
            else "b08-ground-modes" if b08_ground_modes_probe
            else "d165-material-physics" if d165_material_physics_probe
            else "b10-gap-solver" if b10_gap_solver_probe
            else "continuous-height" if continuous_height_probe
            else "b11-world-change" if b11_world_change_probe
            else "input-buffer-idle" if input_buffer_idle_probe
            else "c1r-control-frame" if c1r_control_frame_probe
            else "b12a-attack-evidence" if b12a_attack_evidence_probe
            else "b12b-partial-combat" if b12b_partial_combat_probe
            else "surface-perception-cost" if surface_cost_probe
            else "c1-moving-melee" if c1_moving_melee_probe
            else "c1-melee-jump" if c1_melee_jump_probe
            else "c1-external-motion" if c1_external_motion_probe else "runtime-controls-gui",
        block_parity=block_parity,
        core_sources_before=source_before,core_sources_after=source_after,
        perception_variant='active_perception_v1' if mining_probe else None,
        perception_config=asdict(PerceptionConfig()) if mining_probe else None,
        time_diagnostics=time_diagnostics,
        physics_tick_diagnostics=physics_tick_diagnostics,
        ftick_diagnostics=ftick_diagnostics,
        status="passed" if failure is None and not cleanup_failures else "failed", checks=checks,
        primary_failure=failure, cleanup_failures=cleanup_failures, diagnostic_failures=diagnostic_failures, sessions=sessions,
        b10_lifecycle=(b10_lifecycles[0] if b10_lifecycles else None),
        limits=["local vanilla server/direct client interface slice only", "no complete timing, visibility or training acceptance"])
    write_json_atomic(run_dir / "result.json", result)
    drop_fabric_server_binaries(run_dir)
    return 0 if result["status"] == "passed" else 1


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seed", type=int, choices=(21001, 21002, 21003), default=21001)
    parser.add_argument("--server-port", type=int, default=25597)
    parser.add_argument("--ipc-port", type=int, default=8140)
    parser.add_argument("--timeout-seconds", type=float)
    parser.add_argument("--launch-json", type=Path)
    parser.add_argument("--gradle-home", type=Path, help=argparse.SUPPRESS)
    parser.add_argument("--container-probe", action="store_true", help="verify nonempty normal chest transfer and reconnect")
    parser.add_argument("--mining-probe", action="store_true", help="verify shared Runtime mining, pickup, placement and persisted server state")
    parser.add_argument("--time-diagnostics", action="store_true", help="record read-only tick/time-packet attribution outside actor payloads")
    parser.add_argument("--physics-tick-diagnostics", action="store_true",
                        help="join pre-state, sampled input and post-state for each actor movement tick")
    parser.add_argument("--ftick-diagnostics", action="store_true",
                        help="record a read-only action-to-movement tick sidecar")
    parser.add_argument('--visibility-probe',action='store_true',help='run the shared original-speed visibility scene')
    parser.add_argument('--block-parity', action='store_true', help=argparse.SUPPRESS)
    parser.add_argument('--b02-air-probe',action='store_true',help='measure bounded positive-only air confirmation')
    parser.add_argument('--b03-fixed-route-probe',action='store_true',help='run B03 fixed-route walking, cancellation and lease checks')
    parser.add_argument('--b03-shape-probe',action='store_true',
                        help='run B03 rotating-view line and fixed-view circle trials')
    parser.add_argument('--r25-planning-information-probe', action='store_true',
                        help='verify profile-4 planning blockers and information acquisition')
    parser.add_argument('--b05-jump-calibration-probe',action='store_true',
                        help='calibrate one observed low-speed adjacent one-block JumpUp')
    parser.add_argument('--b07-step-probe',action='store_true',
                        help='calibrate observed half-block StepUp and StepDown')
    parser.add_argument('--b08-ground-modes-probe',action='store_true',
                        help='calibrate and validate Sprint and Crouch fixed routes')
    parser.add_argument('--d165-material-physics-probe', action='store_true',
                        help='record the six D165 material alignment trajectories')
    parser.add_argument('--b10-gap-solver-probe', action='store_true',
                        help='solve and validate one-cell gaps in a controlled session')
    parser.add_argument('--b10-targeted-probe', choices=['coordinator-worker-delay-5-0-0'],
                        help='run only the D113 5-tick diagnostic case; never formal acceptance')
    parser.add_argument('--continuous-height-probe', action='store_true',
                        help='run continuous low-height and descending routes')
    parser.add_argument('--continuous-height-full-matrix', action='store_true',
                        help='run a deterministic shard of the frozen M3 matrix')
    parser.add_argument('--matrix-shard-index', type=int, default=0,
                        help=argparse.SUPPRESS)
    parser.add_argument('--matrix-shard-count', type=int, default=1,
                        help=argparse.SUPPRESS)
    parser.add_argument('--navigation-review20-probe', action='store_true',
                        help='run review-20 interruption and late-input matrix')
    parser.add_argument('--b11-world-change-probe', action='store_true',
                        help='place full blocks and cross one-to-three-cell gaps')
    parser.add_argument('--input-buffer-idle-probe', action='store_true',
                        help='idle past the 64-sample input ledger and resume control')
    from scripts.risk_tiered_tracking import add_risk_tiered_tracking_argument
    add_risk_tiered_tracking_argument(parser)
    parser.add_argument('--c1-moving-melee-probe', action='store_true',
                        help='run the frozen moving-target melee slice')
    from scripts.t263_knockback_corridor_runtime import VARIANTS, parse_seeds
    parser.add_argument('--t263-variant', choices=VARIANTS,
                        help='run the fixed-point knockback corridor experiment')
    parser.add_argument('--t263-seeds', type=parse_seeds,
                        default=(26301, 26302, 26303, 26304, 26305),
                        help='comma-separated C1 zombie AI seeds, in trial order')
    parser.add_argument('--c1-melee-jump-probe', action='store_true',
                        help='run step/gap2 melee, airborne target movement and cancellation')
    parser.add_argument('--c1-external-motion-probe', action='store_true',
                        help='run the frozen real-damage external-motion slice')
    parser.add_argument('--c1r-control-frame-probe', action='store_true',
                        help='prove movement and fixed-target attack share one client tick')
    parser.add_argument('--b12a-attack-evidence-probe', action='store_true',
                        help='run B12-A game-dependent attack evidence negatives')
    parser.add_argument('--b12b-partial-combat-probe', action='store_true',
                        help='run B12-B bounded ground movement with melee')
    parser.add_argument('--surface-cost-probe', action='store_true',
                        help='measure 200 stationary profile-4 frames in seven fixed scene classes')
    parser.add_argument("--shield-hold-probe", action="store_true",
                        help="verify offhand shield use, blocking, release, and walking physics")
    parser.add_argument("--ranged-weapon-probe", action="store_true",
                        help="verify vanilla bow and crossbow use, ammo, and hit observations")
    parser.add_argument("--sound-probe", action="store_true",
                        help="verify subtitle sound direction, loudness and range with master volume zero")
    parser.add_argument("--shield-hold-repeats", type=int, default=5, choices=range(1, 21),
                        metavar="N", help="repeat the stationary hold trial N times (1–20)")
    parser.add_argument("--server-aggro-probe", action="store_true",
                        help="verify D146 server attack-target facts using isolated Fabric fixtures")
    parser.add_argument("--server-aggro-record-paths", action="store_true",
                        help="record full fixture AI paths when they change (requires aggro probe)")
    parser.add_argument("--worker", action="store_true", help=argparse.SUPPRESS)
    parser.add_argument("--run-dir", type=Path, help=argparse.SUPPRESS)
    args = parser.parse_args(argv)
    if args.t263_variant is not None or args.shield_hold_probe:
        args.time_diagnostics = True
        args.physics_tick_diagnostics = True
    os.environ["MC2P_RISK_TIERED_TRACKING"] = args.risk_tiered_tracking
    if sum((args.container_probe,args.mining_probe,args.visibility_probe,args.b02_air_probe,
            args.b03_fixed_route_probe,args.b03_shape_probe,
            args.r25_planning_information_probe,
            args.b05_jump_calibration_probe,
            args.b07_step_probe,args.b08_ground_modes_probe,args.d165_material_physics_probe,
            args.b10_gap_solver_probe,
            args.continuous_height_probe,args.navigation_review20_probe,
            args.b11_world_change_probe,
            args.input_buffer_idle_probe,
            args.c1_moving_melee_probe,args.c1_melee_jump_probe,args.c1_external_motion_probe,
            args.c1r_control_frame_probe,args.b12a_attack_evidence_probe,
            args.b12b_partial_combat_probe,args.surface_cost_probe,args.server_aggro_probe,
            args.t263_variant is not None,args.shield_hold_probe,args.sound_probe,args.ranged_weapon_probe))>1:
        parser.error('probe scenarios are mutually exclusive')
    if args.server_aggro_record_paths and not args.server_aggro_probe:
        parser.error("path recording requires --server-aggro-probe")
    if args.block_parity:
        parser.error('first-hit block parity was retired with sensor profile 3')
    if (args.continuous_height_full_matrix
            and not args.continuous_height_probe):
        parser.error('--continuous-height-full-matrix requires --continuous-height-probe')
    if (not 1 <= args.matrix_shard_count <= 64
            or not 0 <= args.matrix_shard_index < args.matrix_shard_count):
        parser.error('invalid continuous-height matrix shard')
    if (not args.continuous_height_full_matrix
            and (args.matrix_shard_index != 0 or args.matrix_shard_count != 1)):
        parser.error('matrix shards require --continuous-height-full-matrix')
    if args.physics_tick_diagnostics and not args.time_diagnostics:
        parser.error('physics tick diagnostics require --time-diagnostics')
    if args.d165_material_physics_probe and not (args.time_diagnostics and args.physics_tick_diagnostics):
        parser.error('--d165-material-physics-probe requires --time-diagnostics --physics-tick-diagnostics')
    if args.ftick_diagnostics and not args.time_diagnostics:
        parser.error('F-TICK diagnostics requires --time-diagnostics')
    if args.ftick_diagnostics and not (
            args.b10_gap_solver_probe):
        parser.error(
            'F-TICK diagnostics requires --b10-gap-solver-probe'
        )
    if args.b10_targeted_probe is not None and not args.b10_gap_solver_probe:
        parser.error('targeted B10 probe requires --b10-gap-solver-probe')
    if (args.c1r_control_frame_probe or args.b12b_partial_combat_probe
            or args.surface_cost_probe) \
            and not args.time_diagnostics:
        parser.error('selected probe requires --time-diagnostics')
    if args.timeout_seconds is None:
        args.timeout_seconds = (
            _DEFAULT_FULL_MATRIX_TIMEOUT_SECONDS
            if args.continuous_height_full_matrix
            else 900.0 if args.server_aggro_probe
            else _DEFAULT_PROBE_TIMEOUT_SECONDS
        )
    if (args.continuous_height_full_matrix
            and args.timeout_seconds
            < minimum_full_matrix_timeout_seconds(args.matrix_shard_count)):
        parser.error(
            'full matrix timeout is too short for the selected shard'
        )
    maximum_timeout = 3600 if args.continuous_height_full_matrix else 1200 if (args.c1_moving_melee_probe
                               or args.c1_melee_jump_probe
                               or args.c1_external_motion_probe
                               or args.c1r_control_frame_probe
                               or args.b12a_attack_evidence_probe
                               or args.b12b_partial_combat_probe
                               or args.surface_cost_probe
                               or args.server_aggro_probe
                               or args.b11_world_change_probe
                               or args.continuous_height_probe
                               or args.navigation_review20_probe) else 600
    if (not math.isfinite(args.timeout_seconds) or not 120 <= args.timeout_seconds <= maximum_timeout
            or not 1 <= args.server_port <= 65535 or not 1 <= args.ipc_port <= 65535 or args.server_port == args.ipc_port):
        parser.error("invalid bounded probe configuration")
    if args.worker:
        if args.launch_json is None or args.run_dir is None or args.gradle_home is None:
            parser.error("worker requires prepared inputs")
        _no_links(args.run_dir.absolute())
        return run_worker(args.run_dir.absolute(), json.loads(args.launch_json.read_text("utf-8")), args.seed,
                          args.server_port, args.ipc_port, args.timeout_seconds, args.container_probe, args.time_diagnostics, args.mining_probe,
                          args.visibility_probe,args.block_parity,args.b02_air_probe,
                          args.b03_fixed_route_probe,args.b03_shape_probe,
                          args.r25_planning_information_probe,
                          args.b05_jump_calibration_probe,
                          args.b07_step_probe,
                          args.b08_ground_modes_probe,
                          args.b10_gap_solver_probe,
                          args.continuous_height_probe,
                          args.continuous_height_full_matrix,
                          args.matrix_shard_index,
                          args.matrix_shard_count,
                          args.navigation_review20_probe,
                          args.b11_world_change_probe,
                          args.input_buffer_idle_probe,
                          args.c1_moving_melee_probe,
                          args.c1_external_motion_probe,
                          args.c1r_control_frame_probe,
                          args.b12a_attack_evidence_probe,
                          args.b12b_partial_combat_probe,
                          args.surface_cost_probe,
                          args.physics_tick_diagnostics,
                          args.ftick_diagnostics,
                          b10_targeted_probe=args.b10_targeted_probe,
                          gradle_home=args.gradle_home,
                          c1_melee_jump_probe=args.c1_melee_jump_probe,
                          server_aggro_probe=args.server_aggro_probe,
                          server_aggro_record_paths=args.server_aggro_record_paths,
                          t263_variant=args.t263_variant,
                          t263_seeds=args.t263_seeds,
                          d165_material_physics_probe=args.d165_material_physics_probe,
                          shield_hold_probe=args.shield_hold_probe,
                          shield_hold_repeats=args.shield_hold_repeats,
                          sound_probe=args.sound_probe,
                          ranged_weapon_probe=args.ranged_weapon_probe)

    if not port_free(args.server_port) or not port_free(args.ipc_port):
        parser.error("a local test port is occupied")
    if psutil.virtual_memory().available < 6 * 1024 ** 3 or shutil.disk_usage(ROOT).free < 10 * 1024 ** 3:
        parser.error("insufficient local memory or disk headroom")
    with socket.create_connection(("127.0.0.1", 7897), timeout=2):
        pass
    gradle_home = (select_probe_gradle_home() if args.gradle_home is None
                   else validate_probe_gradle_home(args.gradle_home))
    launch_path = args.launch_json or export_launch(gradle_home=gradle_home)
    _no_links(launch_path.absolute())
    launch = json.loads(launch_path.read_text("utf-8"))
    inspect_launch(launch, gradle_home=gradle_home)
    root = ROOT / "artifacts/fabric-deployment"
    _no_links(root.parent)
    root.mkdir(exist_ok=True)
    _no_links(root)
    run_dir = root / make_run_id()
    run_dir.mkdir(exist_ok=False)
    write_json_atomic(run_dir / "launch.json", launch)
    print(f"FABRIC_DEPLOYMENT_RUN_DIR={run_dir}", flush=True)
    command = [sys.executable, str(Path(__file__).absolute()), "--worker", "--run-dir", str(run_dir),
        "--launch-json", str(run_dir / "launch.json"), "--seed", str(args.seed), "--server-port", str(args.server_port),
        "--ipc-port", str(args.ipc_port), "--timeout-seconds", str(args.timeout_seconds),
        "--gradle-home", str(gradle_home)]
    command.extend(["--risk-tiered-tracking", args.risk_tiered_tracking])
    if args.t263_variant is not None:
        command.extend(["--t263-variant", args.t263_variant, "--t263-seeds",
                        ",".join(str(seed) for seed in args.t263_seeds)])
    if args.container_probe:
        command.append("--container-probe")
    if args.mining_probe:
        command.append("--mining-probe")
    if args.time_diagnostics:
        command.append("--time-diagnostics")
    if args.physics_tick_diagnostics:
        command.append("--physics-tick-diagnostics")
    if args.ftick_diagnostics:
        command.append("--ftick-diagnostics")
    if args.visibility_probe: command.append('--visibility-probe')
    if args.block_parity: command.append('--block-parity')
    if args.b02_air_probe: command.append('--b02-air-probe')
    if args.b03_fixed_route_probe: command.append('--b03-fixed-route-probe')
    if args.b03_shape_probe: command.append('--b03-shape-probe')
    if args.r25_planning_information_probe:
        command.append('--r25-planning-information-probe')
    if args.b05_jump_calibration_probe: command.append('--b05-jump-calibration-probe')
    if args.b07_step_probe: command.append('--b07-step-probe')
    if args.b08_ground_modes_probe: command.append('--b08-ground-modes-probe')
    if args.d165_material_physics_probe: command.append('--d165-material-physics-probe')
    if args.b10_gap_solver_probe: command.append('--b10-gap-solver-probe')
    if args.b10_targeted_probe is not None:
        command.extend(['--b10-targeted-probe', args.b10_targeted_probe])
    if args.continuous_height_probe: command.append('--continuous-height-probe')
    if args.continuous_height_full_matrix:
        command.extend([
            '--continuous-height-full-matrix',
            '--matrix-shard-index', str(args.matrix_shard_index),
            '--matrix-shard-count', str(args.matrix_shard_count),
        ])
    if args.navigation_review20_probe:
        command.append('--navigation-review20-probe')
    if args.b11_world_change_probe: command.append('--b11-world-change-probe')
    if args.input_buffer_idle_probe: command.append('--input-buffer-idle-probe')
    if args.c1_moving_melee_probe: command.append('--c1-moving-melee-probe')
    if args.c1_melee_jump_probe: command.append('--c1-melee-jump-probe')
    if args.shield_hold_probe:
        command.extend(("--shield-hold-probe", "--shield-hold-repeats", str(args.shield_hold_repeats)))
    if args.sound_probe:
        command.append("--sound-probe")
    if args.ranged_weapon_probe:
        command.append("--ranged-weapon-probe")
    if args.c1_external_motion_probe: command.append('--c1-external-motion-probe')
    if args.c1r_control_frame_probe: command.append('--c1r-control-frame-probe')
    if args.b12a_attack_evidence_probe: command.append('--b12a-attack-evidence-probe')
    if args.b12b_partial_combat_probe: command.append('--b12b-partial-combat-probe')
    if args.surface_cost_probe: command.append('--surface-cost-probe')
    if args.server_aggro_probe: command.append('--server-aggro-probe')
    if args.server_aggro_record_paths: command.append('--server-aggro-record-paths')
    supervision = run_bounded_process(command, cwd=ROOT, environment=dict(os.environ), log_path=run_dir / "worker.log",
                                      timeout_seconds=args.timeout_seconds)
    write_json_atomic(run_dir / "supervision.json", trace_projection(supervision))
    result_path = run_dir / "result.json"
    worker = json.loads(result_path.read_text("utf-8")) if result_path.is_file() else dict(status="failed", primary_failure="worker_result_missing", checks=[], cleanup_failures=[])
    write_json_atomic(run_dir / "worker-result.json", worker)
    result = finalize_result(worker, supervision, port_free(args.server_port) and port_free(args.ipc_port))
    write_json_atomic(result_path, result)
    if result["status"] == "passed":
        print("FABRIC_DEPLOYMENT_MINING_OK" if args.mining_probe else "FABRIC_DEPLOYMENT_CONTAINER_OK" if args.container_probe else "FABRIC_DEPLOYMENT_RUNTIME_OK")
        return 0
    print("FABRIC_DEPLOYMENT_MINING_FAILED" if args.mining_probe else "FABRIC_DEPLOYMENT_CONTAINER_FAILED" if args.container_probe else "FABRIC_DEPLOYMENT_RUNTIME_FAILED")
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
