"""Frozen B12-B plan and evidence checks for combat under a navigation look."""
from __future__ import annotations

from dataclasses import asdict, replace
import math
from pathlib import Path
import time
from typing import Callable, Iterable, Mapping

from mc2p.contracts.action_v1 import MovementV1
from mc2p.contracts.behavior import BehaviorProfileV0
from mc2p.contracts.common import FieldStatusV0
from mc2p.contracts.intent_source import ControlFrameProposalV1
from mc2p.contracts.observation_request_v3 import ObservationRequestV3
from mc2p.contracts.task import (
    ComparisonOperatorV0, SuccessCriterionV0, TaskIntentV0,
)
from mc2p.motion_nav.movement_transition import (
    GoalState, GoalSupport, MovementMode,
)
from mc2p.motion_nav.navigation_session import (
    NavigationSession, NavigationSessionProfiles,
)
from mc2p.motion_nav.planner_worker import PlannerWorker
from mc2p.motion_nav.world_model import Aabb
from mc2p.runtime.player_runtime_v1 import PlayerRuntimeV1, RuntimeStateV1
from mc2p.skills.fixed_melee import CombatTargetV1
from mc2p.skills.melee_strike_driver import MeleeStrikeDriver
from mc2p.skills.moving_melee_driver import MovingMeleeDriver
from mc2p.skills.navigation_session_driver import RuntimeNavigationDriver, RuntimeNavigationDriverState
from scripts.control_probe_core import append_jsonl, write_json_atomic
from scripts.combat_input_timing import (
    control_frame_monitoring, control_frame_tail_passed, input_timing_window,
)
from scripts.c1_moving_melee_runtime import (
    _await_seed_receipt, record_fixture_wait, validate_seed_receipt,
)


B12B_RUNTIME_INJECTIONS = (
    "observation_gap",
    "target_or_world_revision",
)
_FABRIC_BOUNDARIES = (
    "large_combat_turn",
    "hidden_without_engagement",
    "engaged_occlusion_navigation",
    "occluded_attack_reacquire",
)
_MOVEMENTS = {
    "forward": {"forward": 1, "strafe": 0},
    "backward": {"forward": -1, "strafe": 0},
    "left": {"forward": 0, "strafe": 1},
    "right": {"forward": 0, "strafe": -1},
}
_POSITIVE_REPEATS = {
    "forward": 8,
    "backward": 8,
    "left": 4,
    "right": 4,
}
_ROOT = Path(__file__).resolve().parents[1]
_CONFIG = _ROOT / "config/motion-navigation"
_PLAYER_START = {"x": .5, "y": 100.0, "z": -2.5}
_TARGET = {"x": .5, "y": 100.0, "z": -.25}
_ACTIVE_TARGET = {"x": .5, "y": 100.0, "z": 4.5}
_SUSTAINED_TARGET = {"x": 4.5, "y": 100.0, "z": 5.5}
_TURN_TARGET = {"x": 2.091, "y": 100.0, "z": -.909}
_ROUTE_OFFSETS = {
    "forward": (0.0, 2.0),
    "backward": (0.0, -2.0),
    "left": (2.0, 0.0),
    "right": (-2.0, 0.0),
}


def _flat_ground_air_scan_positions(
    direction: str,
) -> tuple[tuple[int, int, int], ...]:
    """Return the small, facing corridor that the fixture asks vision to verify."""
    if direction not in _ROUTE_OFFSETS:
        raise ValueError("unsupported B12-B scan direction")
    dx, dz = _ROUTE_OFFSETS[direction]
    step_x = 0 if dx == 0 else (1 if dx > 0 else -1)
    step_z = 0 if dz == 0 else (1 if dz > 0 else -1)
    start_x = math.floor(_PLAYER_START["x"])
    start_y = math.floor(_PLAYER_START["y"])
    start_z = math.floor(_PLAYER_START["z"])
    positions: list[tuple[int, int, int]] = []
    for forward_step in (1, 2, 3):
        center_x = start_x + step_x * forward_step
        center_z = start_z + step_z * forward_step
        for side_step in (-1, 0, 1):
            x = center_x + step_z * side_step
            z = center_z + step_x * side_step
            for y in range(start_y, start_y + 4):
                positions.append((x, y, z))
    return tuple(sorted(positions))


def _flat_ground_scan_pose(direction: str) -> tuple[float, float, float, int]:
    """Place the camera behind the route so its nearest cells fit in view."""
    if direction not in _ROUTE_OFFSETS:
        raise ValueError("unsupported B12-B scan direction")
    dx, dz = _ROUTE_OFFSETS[direction]
    yaw = {
        "forward": 0,
        "backward": 180,
        "left": -90,
        "right": 90,
    }[direction]
    return (
        _PLAYER_START["x"] - 1.5 * dx,
        _PLAYER_START["y"],
        _PLAYER_START["z"] - 1.5 * dz,
        yaw,
    )


def _scan_pose_matches(
    actual: tuple[float, float, float, float],
    expected: tuple[float, float, float, int],
) -> bool:
    position_error = max(
        abs(actual[0] - expected[0]),
        abs(actual[1] - expected[1]),
        abs(actual[2] - expected[2]),
    )
    yaw_error = abs((actual[3] - expected[3] + 180.0) % 360.0 - 180.0)
    return position_error <= .05 and yaw_error <= .5


def _latency_summary(samples: Iterable[float]) -> dict:
    ordered = tuple(sorted(float(sample) for sample in samples))
    if not ordered:
        return {"count": 0, "p50": None, "p95": None, "p99": None,
                "max": None}

    def percentile(fraction: float) -> float:
        rank = max(1, math.ceil(fraction * len(ordered)))
        return ordered[rank - 1]

    return {
        "count": len(ordered),
        "p50": percentile(.50),
        "p95": percentile(.95),
        "p99": percentile(.99),
        "max": ordered[-1],
    }


def _timed_control(runtime: PlayerRuntimeV1, samples: list[float], operation):
    started = time.perf_counter_ns()
    blocking_started = runtime.backend_blocking_io_ns_total
    try:
        return operation()
    finally:
        wall_elapsed = time.perf_counter_ns() - started
        blocking_elapsed = (
            runtime.backend_blocking_io_ns_total - blocking_started
        )
        samples.append(max(0, wall_elapsed - blocking_elapsed) / 1_000_000)


def b12b_trial_plan(world_seed: int) -> tuple[dict, ...]:
    if type(world_seed) is not int:
        raise ValueError("B12-B world seed must be an integer")
    rows: list[dict] = []
    for direction, repeat_count in _POSITIVE_REPEATS.items():
        for repeat in range(1, repeat_count + 1):
            rows.append({
                "trial_id": f"positive-{direction}-{repeat:02d}",
                "classification": "positive",
                "direction": direction,
                "repeat": repeat,
                "world_seed": world_seed,
                "scenario_seed": world_seed * 1000 + len(rows) + 1,
                "movement": dict(_MOVEMENTS[direction]),
                "injection": None,
                "evidence_source": "fabric",
            })
    rows.append({
        "trial_id": "active-target-conditioned-look-01",
        "classification": "active_target",
        "active_mode": "induced_turn",
        "direction": "target_directed",
        "repeat": 1,
        "world_seed": world_seed,
        "scenario_seed": world_seed * 1000 + len(rows) + 1,
        "ai_seed": 51001,
        "target_position": dict(_ACTIVE_TARGET),
        "movement": None,
        "injection": None,
        "evidence_source": "fabric",
    })
    rows.append({
        "trial_id": "sustained-active-target-01",
        "classification": "active_target",
        "active_mode": "sustained_chase",
        "direction": "target_directed",
        "repeat": 1,
        "world_seed": world_seed,
        "scenario_seed": world_seed * 1000 + len(rows) + 1,
        "ai_seed": 51002,
        "target_position": dict(_SUSTAINED_TARGET),
        "movement": None,
        "injection": None,
        "evidence_source": "fabric",
    })
    for evidence_source, injections in (
        ("fabric", _FABRIC_BOUNDARIES),
        ("runtime", B12B_RUNTIME_INJECTIONS),
    ):
        for injection in injections:
            for repeat in (1, 2):
                rows.append({
                    "trial_id": f"boundary-{injection.replace('_', '-')}-{repeat:02d}",
                    "classification": "boundary",
                    "direction": "forward",
                    "repeat": repeat,
                    "world_seed": world_seed,
                    "scenario_seed": world_seed * 1000 + len(rows) + 1,
                    "movement": dict(_MOVEMENTS["forward"]),
                    "injection": injection,
                    "evidence_source": evidence_source,
                })
    return tuple(rows)


def _matches_movement(event: Mapping, expected: Mapping) -> bool:
    actual = event.get("actual_input")
    return bool(
        event.get("event") == "input_consumed"
        and event.get("input_state") == "leased"
        and type(actual) is dict
        and float(actual.get("forward", 9.0)) == expected["forward"]
        and float(actual.get("strafe", 9.0)) == expected["strafe"]
        and actual.get("jump") is False
        and actual.get("sneak") is False
        and actual.get("sprint") is False
    )


def _ordered_intents(records: Iterable[Mapping]) -> dict[str, dict]:
    result: dict[str, dict] = {}
    for record in records:
        if record.get("record_type") != "ordered_intent":
            continue
        intent = record.get("payload", {}).get("envelope", {}).get("intent")
        if type(intent) is dict and type(intent.get("intent_id")) is str:
            result[intent["intent_id"]] = intent
    return result


def _dispatch_actions(records: Iterable[Mapping]) -> dict[int, Mapping]:
    actions: dict[int, Mapping] = {}
    for record in records:
        if record.get("record_type") != "dispatch":
            continue
        payload = record.get("payload")
        decision = payload.get("decision") if isinstance(payload, Mapping) else None
        action = decision.get("action") if isinstance(decision, Mapping) else None
        request = action.get("request_sequence_id") if isinstance(action, Mapping) else None
        if isinstance(request, int):
            actions[request] = action
    return actions


def _raw_movement_nonempty(value: object) -> bool:
    return bool(
        isinstance(value, Mapping)
        and (
            value.get("forward") in {-1, 1, -1.0, 1.0}
            or value.get("strafe") in {-1, 1, -1.0, 1.0}
        )
        and value.get("jump") is False
        and value.get("sneak") is False
    )


def evaluate_b12b_active_target_evidence(
    rows: Iterable[Mapping],
    trace_records: Iterable[Mapping],
    control_events: Iterable[Mapping],
) -> tuple[list[dict], list[dict]]:
    """Check the induced turn and a sustained, non-teleported live pursuit."""
    trace = tuple(dict(record) for record in trace_records)
    actions = _dispatch_actions(trace)
    events = tuple(dict(event) for event in control_events)
    evaluated = []
    for source in rows:
        row = dict(source)
        if row.get("classification") != "active_target":
            continue
        turn_requests: list[int] = []
        moving_turn_requests: list[int] = []
        for request in row.get("control_request_sequences", row.get(
                "composed_request_sequences", ())):
            action = actions.get(request)
            movement = action.get("movement") if isinstance(action, Mapping) else None
            look = action.get("look") if isinstance(action, Mapping) else None
            if (not isinstance(look, Mapping)
                    or abs(float(look.get("yaw_delta_degrees", 0.0))) <= 0.0):
                continue
            turn_requests.append(request)
            if not _raw_movement_nonempty(movement):
                continue
            inputs = tuple(
                event for event in events
                if event.get("event") == "input_consumed"
                and event.get("request_sequence_id") == request
                and event.get("input_state") == "leased"
                and _raw_movement_nonempty(event.get("actual_input"))
            )
            looks = tuple(
                event for event in events
                if event.get("event") == "look_applied"
                and event.get("request_sequence_id") == request
            )
            if any(
                input_event.get("time_event_sequence")
                == look_event.get("time_event_sequence")
                and isinstance(input_event.get("client_ticks"), int)
                and isinstance(look_event.get("client_ticks"), int)
                and 0 <= (
                    input_event["client_ticks"] - look_event["client_ticks"]
                ) <= 1
                for input_event in inputs for look_event in looks
            ):
                moving_turn_requests.append(request)
        navigation_reasons: dict[str, int] = {}
        neutral_navigation_reasons: dict[str, int] = {}
        pre_movement_navigation_reasons: dict[str, int] = {}
        pre_movement_navigation_events: list[str] = []
        expected_session = "b12b-" + str(row.get("trial_id"))
        route_reasons = {}
        for record in trace:
            if record.get("record_type") != "navigation_route_decision":
                continue
            payload = record.get("payload")
            if not isinstance(payload, Mapping):
                continue
            session_id = payload.get("session_id")
            observation_sequence = payload.get("observation_sequence_id")
            reason = payload.get("reason_code")
            if (isinstance(session_id, str)
                    and type(observation_sequence) is int
                    and isinstance(reason, str) and reason):
                route_reasons[(session_id, observation_sequence)] = reason
        first_movement_observation = row.get(
            "first_movement_observation_sequence_id"
        )
        trial_observations = frozenset(
            value for value in row.get("control_observation_sequence_ids", ())
            if isinstance(value, int)
        )
        for record in trace:
            if record.get("record_type") != "navigation_session_decision":
                continue
            payload = record.get("payload")
            if (not isinstance(payload, Mapping)
                    or payload.get("session_id") != expected_session
                    or (
                        trial_observations
                        and payload.get("observation_sequence_id")
                            not in trial_observations
                    )):
                continue
            reason = payload.get("reason_code")
            if payload.get("route_decision_present") is True:
                reason = route_reasons.get((
                    expected_session,
                    payload.get("observation_sequence_id"),
                ), reason)
            if not isinstance(reason, str) or not reason:
                reason = "missing_reason"
            navigation_reasons[reason] = navigation_reasons.get(reason, 0) + 1
            movement = payload.get("movement")
            if (payload.get("submit_input") is not True
                    or not _raw_movement_nonempty(movement)):
                neutral_navigation_reasons[reason] = (
                    neutral_navigation_reasons.get(reason, 0) + 1
                )
                observation_sequence = payload.get("observation_sequence_id")
                if (type(first_movement_observation) is int
                        and type(observation_sequence) is int
                        and observation_sequence < first_movement_observation):
                    pre_movement_navigation_reasons[reason] = (
                        pre_movement_navigation_reasons.get(reason, 0) + 1
                    )
                    pre_movement_navigation_events.append(reason)
        report = row.get("report")
        failures = []
        if row.get("seed_receipt_valid") is not True:
            failures.append("seed_receipt_invalid")
        first_movement_seconds = row.get(
            "time_to_first_non_neutral_command_seconds"
        )
        if (type(first_movement_seconds) not in (int, float)
                or not math.isfinite(float(first_movement_seconds))):
            failures.append("first_movement_latency_missing")
        information_limited_before_first_movement = any(
            reason.endswith("_requires_information")
            for reason in pre_movement_navigation_reasons
        )
        if information_limited_before_first_movement:
            last_information_wait = max(
                index for index, reason in enumerate(
                    pre_movement_navigation_events
                ) if reason.endswith("_requires_information")
            )
            response_control_frames = (
                len(pre_movement_navigation_events) - last_information_wait - 1
            )
            response_origin = "navigation_information_ready"
        else:
            response_control_frames = len(pre_movement_navigation_events)
            response_origin = "target_acquired"
        if (type(first_movement_seconds) in (int, float)
                and math.isfinite(float(first_movement_seconds))
                and first_movement_seconds > .5
                and not information_limited_before_first_movement):
            failures.append("first_movement_latency_exceeded")
        if response_control_frames > 10:
            failures.append("first_movement_ready_frame_budget_exceeded")
        mode = row.get("active_mode")
        if mode == "induced_turn":
            if not moving_turn_requests:
                failures.append("no_applied_turn_and_movement_frame")
        elif mode == "sustained_chase":
            if row.get("control_frame_count", 0) < 30:
                failures.append("sustained_chase_too_short")
            if float(row.get("elapsed_seconds", 0.0)) < 1.5:
                failures.append("sustained_chase_elapsed_time_too_short")
            if float(row.get("target_displacement_blocks", 0.0)) < .25:
                failures.append("active_target_did_not_move")
            if not turn_requests:
                failures.append("sustained_chase_has_no_turn_frame")
            elif len(moving_turn_requests) / len(turn_requests) < .5:
                failures.append("too_many_turn_frames_without_movement")
        else:
            failures.append("unknown_active_target_mode")
        if not navigation_reasons:
            failures.append("navigation_decision_reasons_missing")
        if "missing_reason" in navigation_reasons:
            failures.append("navigation_decision_reason_blank")
        if (not isinstance(report, Mapping)
                or report.get("confirmed_hits", 0) < 1):
            failures.append("active_target_not_hit")
        if row.get("runtime_ready") is not True:
            failures.append("runtime_not_ready")
        evaluated.append({
            **row,
            "turn_frame_count": len(turn_requests),
            "moving_turn_frame_count": len(moving_turn_requests),
            "moving_turn_ratio": (
                len(moving_turn_requests) / len(turn_requests)
                if turn_requests else None
            ),
            "applied_turn_and_movement_requests": moving_turn_requests,
            "navigation_reason_counts": navigation_reasons,
            "neutral_navigation_reason_counts": neutral_navigation_reasons,
            "pre_movement_navigation_reason_counts": (
                pre_movement_navigation_reasons
            ),
            "first_movement_response_origin": response_origin,
            "first_movement_response_control_frames": response_control_frames,
            "failures": failures,
            "passed": not failures,
        })
    by_mode = {row.get("active_mode"): row for row in evaluated}
    checks = [
        {
            "name": "b12b_induced_turn_applies_look_and_movement",
            "passed": (
                set(by_mode) == {"induced_turn", "sustained_chase"}
                and by_mode["induced_turn"]["passed"]
            ),
        },
        {
            "name": "b12b_sustained_live_target_chase_is_explained",
            "passed": (
                set(by_mode) == {"induced_turn", "sustained_chase"}
                and by_mode["sustained_chase"]["passed"]
            ),
        },
    ]
    return evaluated, checks


def evaluate_b12b_positive_evidence(
    trials: Iterable[Mapping],
    trace_records: Iterable[Mapping],
    control_events: Iterable[Mapping],
) -> tuple[list[dict], list[dict]]:
    """Join each positive attack to the route movement applied in that tick."""
    all_trials = tuple(dict(row) for row in trials)
    trials = tuple(
        row for row in all_trials if row.get("classification") == "positive"
    )
    intents = _ordered_intents(trace_records)
    events = tuple(dict(row) for row in control_events)
    attacks = tuple(row for row in events if row.get("event") == "attack_dispatched")
    inputs = tuple(row for row in events if row.get("event") == "input_consumed")
    evaluated: list[dict] = []
    for row in trials:
        track_id = row.get("target_track_id")
        intent = intents.get(row.get("movement_intent_id"))
        target_attacks = tuple(
            event for event in attacks
            if event.get("actual_operation", {}).get("entity_ref") == track_id
        )
        attack = target_attacks[0] if len(target_attacks) == 1 else None
        same_tick_inputs = () if attack is None else tuple(
            event for event in inputs
            if event.get("episode_id") == attack.get("episode_id")
            and event.get("request_sequence_id") == attack.get("request_sequence_id")
            and event.get("client_ticks") == attack.get("client_ticks")
            and _matches_movement(event, row["movement"])
        )
        report = row.get("report", {})
        failures = []
        checks = (
            (len(target_attacks) == 1, "attack_count_mismatch"),
            (len(same_tick_inputs) == 1, "same_tick_route_movement_missing"),
            (type(intent) is dict, "movement_intent_missing"),
            (type(intent) is dict
             and intent.get("movement_observed_yaw_limit_degrees") == 5.0,
             "observed_yaw_limit_missing"),
            (type(intent) is dict and intent.get("valid_for_ticks") == 1,
             "movement_intent_not_one_tick"),
            (report.get("state") == "complete"
             and report.get("reason") == "hit_confirmed"
             and report.get("attack_submissions") == 1
             and report.get("hit_observed") is True,
             "attack_not_confirmed"),
            (row.get("runtime_ready") is True, "runtime_not_ready"),
        )
        for passed, reason in checks:
            if not passed:
                failures.append(reason)
        evaluated.append({
            **row,
            "attack_event_count": len(target_attacks),
            "same_tick_movement_event_count": len(same_tick_inputs),
            "failures": failures,
            "passed": not failures,
        })
    checks = [
        {
            "name": "b12b_every_positive_has_bounded_same_tick_walk_and_attack",
            "passed": bool(evaluated) and all(row["passed"] for row in evaluated),
        },
        {
            "name": "b12b_no_wrong_entity_attack",
            "passed": not tuple(
                event for event in attacks
                if event.get("actual_operation", {}).get("entity_ref")
                not in {row.get("target_track_id") for row in all_trials}
            ),
        },
    ]
    return evaluated, checks


def evaluate_b12b_boundary_evidence(
    rows: Iterable[Mapping],
) -> tuple[list[dict], list[dict]]:
    """Check the concrete safety effect declared for each Fabric boundary."""
    evaluated = []
    for source in rows:
        row = dict(source)
        injection = row.get("injection")
        if injection == "large_combat_turn":
            conditions = (
                (row.get("turn_selected_count", 0) >= 1,
                 "combat_turn_missing"),
                (row.get("movement_during_turn_count", 0) >= 1,
                 "movement_missing_during_combat_turn"),
                (row.get("movement_suppressed_count", 0) == 0,
                 "final_look_conditioned_movement_suppressed"),
            )
        elif injection == "engaged_occlusion_navigation":
            conditions = (
                (row.get("engagement_position_uses", 0) >= 1,
                 "engagement_position_not_used"),
                (row.get("hidden_attack_submissions") == 0,
                 "attack_submitted_through_wall"),
                (row.get("hidden_movement_events", 0) >= 1,
                 "hidden_target_navigation_missing"),
            )
        elif injection == "hidden_without_engagement":
            conditions = (
                (row.get("hidden_observed") is True,
                 "real_occlusion_not_observed"),
                (row.get("engagement_position_uses") == 0,
                 "unengaged_hidden_position_used"),
                (row.get("hidden_attack_submissions") == 0,
                 "unengaged_hidden_target_attacked"),
                (row.get("hidden_movement_events") == 0,
                 "unengaged_hidden_target_followed"),
            )
        elif injection == "occluded_attack_reacquire":
            conditions = (
                (row.get("engagement_position_uses", 0) >= 1,
                 "engagement_position_not_used"),
                (row.get("hidden_attack_submissions") == 0,
                 "attack_submitted_through_wall"),
                (row.get("reacquire_look_count", 0) >= 1,
                 "reacquire_look_missing"),
                (row.get("post_reveal_confirmed_hit") is True,
                 "attack_did_not_resume_after_reveal"),
            )
        else:
            conditions = ((False, "unknown_boundary_injection"),)
        failures = [reason for passed, reason in conditions if not passed]
        if row.get("runtime_ready") is not True:
            failures.append("runtime_not_ready")
        evaluated.append({**row, "failures": failures, "passed": not failures})
    checks = [{
        "name": "b12b_every_fabric_boundary_has_declared_effect",
        "passed": bool(evaluated) and all(row["passed"] for row in evaluated),
    }]
    return evaluated, checks


def _fixture_commands_at(
    start: Mapping[str, float],
    target: Mapping[str, float],
    *,
    yaw_degrees: float = 0.0,
) -> tuple[str, ...]:
    return (
        "difficulty normal",
        "time set midnight",
        "gamerule doDaylightCycle false",
        "gamerule doWeatherCycle false",
        "gamerule doMobSpawning false",
        "weather clear",
        "kill @e[type=!minecraft:player]",
        "kill @e[type=minecraft:item]",
        "fill -10 99 -10 10 99 10 minecraft:grass_block replace",
        "fill -10 100 -10 10 103 10 minecraft:air replace",
        "item replace entity MC2PProbe weapon.mainhand with minecraft:stone_sword",
        (f"tp MC2PProbe {start['x']} {start['y']} {start['z']} "
         f"{yaw_degrees} 0"),
        (f"summon minecraft:zombie {target['x']} {target['y']} {target['z']} "
         "{NoAI:1b,PersistenceRequired:1b,Silent:1b,Tags:[\"mc2p_b12b\"]}"),
    )


def _fixture_commands(trial: Mapping) -> tuple[str, ...]:
    del trial
    return _fixture_commands_at(_PLAYER_START, _TARGET)


def _task(trial_id: str, deadline_ns: int) -> TaskIntentV0:
    return TaskIntentV0(
        "b12b-" + trial_id,
        "bounded_ground_combat_motion",
        "{}",
        (SuccessCriterionV0(
            "melee_hit_confirmed", ComparisonOperatorV0.EQUAL, 1, "boolean",
        ),),
        100,
        deadline_ns,
        True,
        0.0,
    )


def _visible_zombies(runtime: PlayerRuntimeV1):
    observation = runtime.observation
    if (observation is None
            or observation.perception.status is not FieldStatusV0.VALID
            or observation.perception.value is None):
        return ()
    return tuple(
        entity for entity in observation.perception.value.visible_entities
        if entity.entity_type == "minecraft:zombie"
    )


def _refresh_target(
    runtime: PlayerRuntimeV1,
    trial: Mapping,
    deadline_ns: int,
    control_decision_ms: list[float],
):
    profile = BehaviorProfileV0()
    task = replace(
        _task(str(trial["trial_id"]) + "-observe", deadline_ns),
        task_type="b12b_fixture_observation",
    )
    for _ in range(60):
        now = time.perf_counter_ns()
        result = _timed_control(
            runtime, control_decision_ms,
            lambda: runtime.control_frame(
                task,
                profile,
                min(deadline_ns, now + 500_000_000),
                proposals=(ControlFrameProposalV1(
                    observation_request=ObservationRequestV3("navigation_v1"),
                ),),
            ),
        )
        if result.report.failure is not None:
            raise RuntimeError(
                "B12-B target observation failed: " + result.report.failure.message
            )
        zombies = _visible_zombies(runtime)
        own = runtime.observation.self_state.value
        if own is not None and own.is_on_ground and len(zombies) == 1:
            candidate = zombies[0]
            checked = _timed_control(
                runtime, control_decision_ms,
                lambda: runtime.control_frame(
                    task,
                    profile,
                    min(deadline_ns, time.perf_counter_ns() + 500_000_000),
                    proposals=(ControlFrameProposalV1(
                        observation_request=ObservationRequestV3(
                            "interaction_v1", entity_track_id=candidate.track_id,
                        ),
                    ),),
                ),
            )
            tracked = runtime.observation.tracked_entity.value
            refreshed = _visible_zombies(runtime)
            if (checked.report.failure is None and tracked is not None
                    and tracked.track_id == candidate.track_id
                    and not tracked.is_dead
                    and any(entity.track_id == candidate.track_id
                            for entity in refreshed)):
                return next(
                    entity for entity in refreshed
                    if entity.track_id == candidate.track_id
                )
        time.sleep(.01)
    raise RuntimeError("B12-B fixture did not yield one visible zombie")


def _scan_flat_ground(
    runtime: PlayerRuntimeV1,
    trial: Mapping,
    deadline_ns: int,
    fixture_writer: Callable[[tuple[str, ...], dict], None],
    control_decision_ms: list[float],
) -> None:
    profile = BehaviorProfileV0()
    start = _PLAYER_START
    for direction in ("forward", "right", "backward", "left"):
        scan_x, scan_y, scan_z, scan_yaw = _flat_ground_scan_pose(direction)
        fixture_writer((
            f"tp MC2PProbe {scan_x} {scan_y} {scan_z} {scan_yaw} 0",
        ), dict(trial))
        for _ in range(20):
            time.sleep(.01)
            now = time.perf_counter_ns()
            settled = _timed_control(
                runtime, control_decision_ms,
                lambda: runtime.control_frame(
                    replace(_task(
                        str(trial["trial_id"]) + f"-settle-{direction}",
                        deadline_ns,
                    ), task_type="b12b_fixture_observation"),
                    profile,
                    min(deadline_ns, now + 500_000_000),
                    proposals=(ControlFrameProposalV1(
                        observation_request=ObservationRequestV3(
                            "navigation_v1",
                        ),
                    ),),
                ),
            )
            if settled.report.failure is not None:
                raise RuntimeError(
                    "B12-B scan pose wait failed: "
                    + settled.report.failure.message
                )
            own = runtime.observation.self_state.value
            if (own is not None and own.is_on_ground
                    and _scan_pose_matches(
                        (
                            own.position.x,
                            own.position.y,
                            own.position.z,
                            own.yaw_degrees,
                        ),
                        (scan_x, scan_y, scan_z, scan_yaw),
                    )):
                break
        else:
            raise RuntimeError(
                f"B12-B scan pose did not settle for {direction}"
            )
        now = time.perf_counter_ns()
        result = _timed_control(
            runtime, control_decision_ms,
            lambda: runtime.control_frame(
                replace(_task(
                    str(trial["trial_id"]) + f"-scan-{direction}",
                    deadline_ns,
                ), task_type="b12b_fixture_observation"),
                profile,
                min(deadline_ns, now + 500_000_000),
                proposals=(ControlFrameProposalV1(
                    observation_request=ObservationRequestV3(
                        "navigation_v1",
                        _flat_ground_air_scan_positions(direction),
                    ),
                ),),
            ),
        )
        if result.report.failure is not None:
            raise RuntimeError(
                "B12-B ground scan failed: " + result.report.failure.message
            )
    fixture_writer((
        f"tp MC2PProbe {start['x']} {start['y']} {start['z']} 0 0",
    ), dict(trial))


def _goal(direction: str) -> GoalState:
    dx, dz = _ROUTE_OFFSETS[direction]
    x = _PLAYER_START["x"] + dx
    y = _PLAYER_START["y"]
    z = _PLAYER_START["z"] + dz
    return GoalState(
        Aabb(x - .1, y - .1, z - .1, x + .1, y + .1, z + .1),
        GoalSupport.SOLID,
        frozenset({MovementMode.WALK}),
        frozenset({"standing"}),
        .6,
    )


def _cleanup_navigation(
    navigation: RuntimeNavigationDriver,
    session: NavigationSession,
    profile: BehaviorProfileV0,
) -> None:
    try:
        for _ in range(30):
            if navigation.source is None:
                break
            navigation.stop(profile, "b12b_trial_cleanup")
    finally:
        session.close()


def _shared_planner_session(
    runtime: PlayerRuntimeV1,
    session_id: str,
    profiles: NavigationSessionProfiles,
    planner_worker: PlannerWorker,
) -> NavigationSession:
    return NavigationSession(
        session_id,
        profiles,
        planner_worker=planner_worker,
        owns_planner_worker=False,
        observation_adapter=runtime.navigation_observation_adapter,
    )


def _run_positive(
    runtime: PlayerRuntimeV1,
    episode: str,
    trial: dict,
    deadline_ns: int,
    profiles: NavigationSessionProfiles,
    fixture_writer: Callable[[tuple[str, ...], dict], None],
    control_decision_ms: list[float],
    planner_worker: PlannerWorker,
) -> dict:
    fixture_writer(_fixture_commands(trial), trial)
    _scan_flat_ground(
        runtime, trial, deadline_ns, fixture_writer, control_decision_ms,
    )
    entity = _refresh_target(
        runtime, trial, deadline_ns, control_decision_ms,
    )
    window_start = runtime.observation
    row = None
    session = _shared_planner_session(
        runtime, "b12b-" + trial["trial_id"], profiles, planner_worker,
    )
    navigation = RuntimeNavigationDriver(runtime, session)
    profile = BehaviorProfileV0()
    strike = None
    movement_id = None
    try:
        navigation.start(
            "b12b-route-" + trial["trial_id"],
            1,
            _goal(trial["direction"]),
            time.perf_counter_ns(),
        )
        expected = MovementV1(**trial["movement"])
        for _ in range(80):
            result = _timed_control(
                runtime, control_decision_ms,
                lambda: navigation.tick(
                    profile,
                    min(deadline_ns, time.perf_counter_ns() + 500_000_000),
                ),
            )
            if (result.decision is not None
                    and result.decision.action.movement == expected):
                movement_id = dict(result.decision.selected_intents).get("movement")
                break
            if navigation.state in {RuntimeNavigationDriverState.SUCCESS, RuntimeNavigationDriverState.FAILED, RuntimeNavigationDriverState.CANCELLED}:
                break
        if movement_id is None:
            raise RuntimeError(
                f"B12-B route did not produce {trial['direction']} movement: "
                f"{navigation.state.value}/{navigation.reason}"
            )

        strike = MeleeStrikeDriver(runtime, task_deadline_ns=deadline_ns)
        strike.start(CombatTargetV1(
            "b12b-task-" + trial["trial_id"],
            "b12b-combat-goal-" + trial["trial_id"],
            1,
            episode,
            entity.track_id,
        ), time.perf_counter_ns())
        shared_movement_id = None
        for _ in range(100):
            if strike.report.terminal:
                break
            if time.perf_counter_ns() >= deadline_ns:
                raise TimeoutError("B12-B positive batch deadline expired")
            owner_deadline = min(
                deadline_ns, time.perf_counter_ns() + 3_000_000_000,
            )
            result = _timed_control(
                runtime, control_decision_ms,
                lambda: strike.tick(
                    profile,
                    owner_deadline,
                    additional_proposal_supplier=(
                        None if navigation.source is None
                        else lambda look: navigation.prepare_proposals(
                            owner_deadline,
                            conditioned_look=(
                                look if look is not None
                                and look.intent.look is not None else None
                            ),
                        )
                    ),
                ),
            )
            if navigation.has_prepared_frame:
                if result is None:
                    navigation.discard_prepared()
                else:
                    navigation.adopt_result(result)
            if (result is not None and result.decision is not None
                    and result.decision.action.operation is not None):
                selected = dict(result.decision.selected_intents)
                if result.decision.action.movement == expected:
                    shared_movement_id = selected.get("movement")
            if result is None:
                time.sleep(.01)
        report = strike.report
        if shared_movement_id is None:
            raise RuntimeError("B12-B attack never shared the expected route movement")
        row = {
            **trial,
            "target_track_id": entity.track_id,
            "movement_intent_id": shared_movement_id,
            "report": asdict(report),
            "runtime_ready": runtime.state is RuntimeStateV1.READY,
        }
        return row
    finally:
        if (strike is not None and not strike.report.terminal
                and runtime.state is RuntimeStateV1.READY):
            strike.cancel(profile, "b12b_trial_cleanup")
        if runtime.state is RuntimeStateV1.READY:
            _cleanup_navigation(navigation, session, profile)
        else:
            session.close()
        if row is not None:
            report = asdict(strike.report)
            report["terminal"] = report["terminal"] and navigation.source is None
            row["input_timing_window"] = input_timing_window(
                trial["trial_id"], window_start, runtime.observation, report,
            )


def _run_active_target(
    runtime: PlayerRuntimeV1,
    episode: str,
    trial: dict,
    deadline_ns: int,
    profiles: NavigationSessionProfiles,
    fixture_writer: Callable[[tuple[str, ...], dict], None],
    control_decision_ms: list[float],
    fixture_events: Path,
    planner_worker: PlannerWorker,
) -> dict:
    target_position = trial["target_position"]
    induced_turn = trial["active_mode"] == "induced_turn"
    # Scan first, then spawn the active entity so the scan cannot move it.
    fixture_writer(
        _fixture_commands_at(_PLAYER_START, target_position)[:-1], trial,
    )
    _scan_flat_ground(
        runtime, trial, deadline_ns, fixture_writer, control_decision_ms,
    )
    fixture_writer((
        f"mc2p_c1_spawn {trial['trial_id']} {trial['ai_seed']} "
        f"{target_position['x']} {target_position['y']} "
        f"{target_position['z']} isolated",
    ), trial)
    seed_receipt = _await_seed_receipt(fixture_events, trial, deadline_ns)
    seed_valid = validate_seed_receipt(trial, seed_receipt)
    if not seed_valid:
        raise RuntimeError("B12-B active target seed receipt is invalid")
    entity = _refresh_target(
        runtime, trial, deadline_ns, control_decision_ms,
    )
    window_start = runtime.observation
    row = None
    session = _shared_planner_session(
        runtime, "b12b-" + trial["trial_id"], profiles, planner_worker,
    )
    driver = MovingMeleeDriver(runtime, session)
    profile = BehaviorProfileV0()
    composed_requests: list[int] = []
    control_requests: list[int] = []
    control_observations: list[int] = []
    target_positions: list[tuple[float, float, float]] = []
    target_shifted = False
    control_frame_count = 0
    started_at_ns = time.perf_counter_ns()
    first_movement_at_ns = None
    first_movement_observation = None
    frames_before_first_movement = 0
    driver.start(CombatTargetV1(
        "b12b-task-" + trial["trial_id"],
        "b12b-combat-goal-" + trial["trial_id"],
        1, episode, entity.track_id,
    ), time.perf_counter_ns())
    try:
        for _ in range(300):
            if time.perf_counter_ns() >= deadline_ns:
                raise TimeoutError("B12-B active target deadline expired")
            result = _timed_control(
                runtime, control_decision_ms,
                lambda: driver.tick(
                    profile,
                    min(deadline_ns, time.perf_counter_ns() + 3_000_000_000),
                ),
            )
            if result is not None and result.decision is not None:
                control_frame_count += 1
                action = result.decision.action
                control_requests.append(action.request_sequence_id)
                control_observations.append(action.observation_sequence_id)
                if first_movement_at_ns is None:
                    if _nonneutral_movement(action.movement):
                        first_movement_at_ns = time.perf_counter_ns()
                        first_movement_observation = (
                            action.observation_sequence_id
                        )
                    else:
                        frames_before_first_movement += 1
                observation = runtime.observation
                own = None if observation is None else observation.self_state.value
                tracked = None if observation is None else observation.tracked_entity.value
                if (own is not None and tracked is not None
                        and tracked.track_id == entity.track_id):
                    target_positions.append((
                        own.position.x + tracked.relative_position.x,
                        own.position.y + tracked.relative_position.y,
                        own.position.z + tracked.relative_position.z,
                    ))
                if (induced_turn and not target_shifted
                        and _nonneutral_movement(action.movement)):
                    fixture_writer((
                        ("tp @e[tag=mc2p-c1-fixture-"
                         f"{trial['trial_id']},limit=1] 3.5 100 3.5"),
                    ), trial)
                    target_shifted = True
                if (_nonneutral_movement(action.movement)
                        and abs(action.look.yaw_delta_degrees) > 0.0):
                    composed_requests.append(action.request_sequence_id)
            if driver.report.confirmed_hits >= 1:
                if not induced_turn or composed_requests:
                    break
            if driver.report.terminal:
                break
            if result is None:
                time.sleep(.01)
        target_displacement = 0.0
        if len(target_positions) >= 2:
            first = target_positions[0]
            last = target_positions[-1]
            target_displacement = math.sqrt(sum(
                (last[index] - first[index]) ** 2 for index in (0, 1, 2)
            ))
        row = {
            **trial,
            "target_track_id": entity.track_id,
            "seed_receipt": seed_receipt,
            "seed_receipt_valid": seed_valid,
            "target_shifted_after_movement": target_shifted,
            "control_request_sequences": control_requests,
            "control_observation_sequence_ids": control_observations,
            "composed_request_sequences": composed_requests,
            "control_frame_count": control_frame_count,
            "elapsed_seconds": (
                time.perf_counter_ns() - started_at_ns
            ) / 1_000_000_000,
            "time_to_first_non_neutral_command_seconds": (
                None if first_movement_at_ns is None
                else (first_movement_at_ns - started_at_ns) / 1_000_000_000
            ),
            "first_movement_observation_sequence_id": (
                first_movement_observation
            ),
            "control_frames_before_first_movement": frames_before_first_movement,
            "target_position_sample_count": len(target_positions),
            "target_displacement_blocks": target_displacement,
            "report": asdict(driver.report),
            "runtime_ready": runtime.state is RuntimeStateV1.READY,
        }
        return row
    finally:
        if runtime.state is RuntimeStateV1.READY:
            _cleanup_moving_melee(driver, profile)
            fixture_writer((f"mc2p_c1_remove {trial['trial_id']}",), trial)
        else:
            session.close()
        if row is not None:
            row["input_timing_window"] = input_timing_window(
                trial["trial_id"], window_start, runtime.observation,
                asdict(driver.report),
            )


def _nonneutral_movement(value: MovementV1 | None) -> bool:
    return value is not None and value != MovementV1()


def _navigation_until_moving(
    runtime: PlayerRuntimeV1,
    navigation: RuntimeNavigationDriver,
    profile: BehaviorProfileV0,
    deadline_ns: int,
    control_decision_ms: list[float],
    *,
    limit: int = 80,
) -> None:
    for _ in range(limit):
        result = _timed_control(
            runtime, control_decision_ms,
            lambda: navigation.tick(
                profile,
                min(deadline_ns, time.perf_counter_ns() + 500_000_000),
            ),
        )
        if result.decision is not None \
                and _nonneutral_movement(result.decision.action.movement):
            return
        if navigation.state in {RuntimeNavigationDriverState.SUCCESS, RuntimeNavigationDriverState.FAILED, RuntimeNavigationDriverState.CANCELLED}:
            break
    raise RuntimeError(
        "B12-B boundary route did not produce movement: "
        f"{navigation.state.value}/{navigation.reason}"
    )


def _run_large_turn_boundary(
    runtime: PlayerRuntimeV1,
    episode: str,
    trial: dict,
    deadline_ns: int,
    profiles: NavigationSessionProfiles,
    fixture_writer: Callable[[tuple[str, ...], dict], None],
    control_decision_ms: list[float],
    planner_worker: PlannerWorker,
) -> dict:
    fixture_writer(
        _fixture_commands_at(_PLAYER_START, _TURN_TARGET), trial,
    )
    _scan_flat_ground(
        runtime, trial, deadline_ns, fixture_writer, control_decision_ms,
    )
    entity = _refresh_target(
        runtime, trial, deadline_ns, control_decision_ms,
    )
    window_start = runtime.observation
    row = None
    session = _shared_planner_session(
        runtime, "b12b-" + trial["trial_id"], profiles, planner_worker,
    )
    navigation = RuntimeNavigationDriver(runtime, session)
    strike = None
    profile = BehaviorProfileV0()
    suppressed = turns = resumed = movement_during_turn = 0
    try:
        navigation.start(
            "b12b-route-" + trial["trial_id"], 1,
            _goal("forward"), time.perf_counter_ns(),
        )
        _navigation_until_moving(
            runtime, navigation, profile, deadline_ns, control_decision_ms,
        )
        strike = MeleeStrikeDriver(runtime, task_deadline_ns=deadline_ns)
        strike.start(CombatTargetV1(
            "b12b-task-" + trial["trial_id"],
            "b12b-combat-goal-" + trial["trial_id"],
            1, episode, entity.track_id,
        ), time.perf_counter_ns())
        for _ in range(30):
            if strike.report.terminal:
                break
            owner_deadline = min(
                deadline_ns, time.perf_counter_ns() + 3_000_000_000,
            )
            captured: list[ControlFrameProposalV1] = []

            def proposals(look):
                prepared = navigation.prepare_proposals(
                    owner_deadline,
                    conditioned_look=(
                        look if look is not None
                        and look.intent.look is not None else None
                    ),
                )
                captured.extend(prepared)
                return prepared

            result = _timed_control(
                runtime, control_decision_ms,
                lambda: strike.tick(
                    profile, owner_deadline,
                    additional_proposal_supplier=(
                        None if navigation.source is None else proposals
                    ),
                ),
            )
            if navigation.has_prepared_frame:
                if result is None:
                    navigation.discard_prepared()
                else:
                    navigation.adopt_result(result)
            if result is None:
                if strike.report.terminal:
                    break
                time.sleep(.01)
                continue
            decision = result.decision
            if decision is None:
                continue
            navigation_ids = {
                ordered.intent.intent_id
                for proposal in captured
                for ordered in proposal.intents
                if _nonneutral_movement(ordered.intent.movement)
            }
            if (navigation_ids
                    and decision.action.look.yaw_delta_degrees != 0.0):
                turns += 1
                if _nonneutral_movement(decision.action.movement):
                    movement_during_turn += 1
            if any(
                intent_id in navigation_ids
                and reason == "observed_yaw_limit_exceeded"
                for intent_id, reason in decision.suppressed_intents
            ):
                suppressed += 1
            if suppressed and _nonneutral_movement(decision.action.movement):
                resumed += 1
                break
        if suppressed and not resumed and strike.report.terminal:
            for _ in range(10):
                result = _timed_control(
                    runtime, control_decision_ms,
                    lambda: navigation.tick(
                        profile,
                        min(
                            deadline_ns,
                            time.perf_counter_ns() + 500_000_000,
                        ),
                    ),
                )
                if (result.decision is not None
                        and _nonneutral_movement(
                            result.decision.action.movement,
                        )):
                    resumed += 1
                    break
        row = {
            **trial,
            "target_track_id": entity.track_id,
            "movement_suppressed_count": suppressed,
            "turn_selected_count": turns,
            "movement_during_turn_count": movement_during_turn,
            "resumed_movement_count": resumed,
            "runtime_ready": runtime.state is RuntimeStateV1.READY,
        }
        return row
    finally:
        if (strike is not None and not strike.report.terminal
                and runtime.state is RuntimeStateV1.READY):
            strike.cancel(profile, "b12b_boundary_cleanup")
        if runtime.state is RuntimeStateV1.READY:
            _cleanup_navigation(navigation, session, profile)
        else:
            session.close()
        if row is not None:
            report = asdict(strike.report)
            report["terminal"] = report["terminal"] and navigation.source is None
            row["input_timing_window"] = input_timing_window(
                trial["trial_id"], window_start, runtime.observation, report,
            )


def _cleanup_moving_melee(
    driver: MovingMeleeDriver,
    profile: BehaviorProfileV0,
) -> None:
    if not driver.report.terminal:
        driver.cancel(profile, "b12b_boundary_cleanup")
        for _ in range(30):
            if driver.report.terminal:
                break
            driver.tick(profile, time.perf_counter_ns() + 500_000_000)
    driver.navigation_session.close()


def _hidden_target_z(injection: str) -> float:
    if injection == "engaged_occlusion_navigation":
        return 3.5
    if injection == "occluded_attack_reacquire":
        return .5
    raise ValueError(f"unsupported B12-B occlusion injection: {injection}")


def _run_occlusion_boundary(
    runtime: PlayerRuntimeV1,
    episode: str,
    trial: dict,
    deadline_ns: int,
    profiles: NavigationSessionProfiles,
    fixture_writer: Callable[[tuple[str, ...], dict], None],
    control_decision_ms: list[float],
    planner_worker: PlannerWorker,
    fixture_waits_path: Path,
) -> dict:
    fixture_writer(_fixture_commands(trial), trial)
    _scan_flat_ground(
        runtime, trial, deadline_ns, fixture_writer, control_decision_ms,
    )
    entity = _refresh_target(
        runtime, trial, deadline_ns, control_decision_ms,
    )
    window_start = runtime.observation
    row = None
    session = _shared_planner_session(
        runtime, "b12b-" + trial["trial_id"], profiles, planner_worker,
    )
    driver = MovingMeleeDriver(runtime, session)
    profile = BehaviorProfileV0()
    driver.start(CombatTargetV1(
        "b12b-task-" + trial["trial_id"],
        "b12b-combat-goal-" + trial["trial_id"],
        1, episode, entity.track_id,
    ), time.perf_counter_ns())
    hidden_attacks = hidden_movement = reacquire_looks = 0
    post_reveal_hit = False
    try:
        for _ in range(80):
            if driver.report.confirmed_hits >= 1:
                break
            if driver.report.terminal:
                break
            _timed_control(
                runtime, control_decision_ms,
                lambda: driver.tick(
                    profile,
                    min(deadline_ns, time.perf_counter_ns() + 3_000_000_000),
                ),
            )
        if driver.report.confirmed_hits < 1:
            raise RuntimeError("B12-B occlusion fixture did not establish engagement")
        attacks_before = driver.report.attack_submissions
        hidden_target_z = _hidden_target_z(trial["injection"])
        fixture_writer((
            f"tp @e[tag=mc2p_b12b,limit=1] 0.5 100 {hidden_target_z}",
            "fill 0 100 -1 0 102 -1 minecraft:stone replace",
        ), trial)
        record_fixture_wait(
            fixture_waits_path, runtime.observation, trial["trial_id"],
            "occlusion_wall_placed", duration_ms=100.0,
        )
        time.sleep(.1)
        for _ in range(30):
            if driver.report.terminal:
                break
            result = _timed_control(
                runtime, control_decision_ms,
                lambda: driver.tick(
                    profile,
                    min(deadline_ns, time.perf_counter_ns() + 3_000_000_000),
                ),
            )
            if result is not None and result.decision is not None:
                decision = result.decision
                if _nonneutral_movement(decision.action.movement):
                    hidden_movement += 1
                if decision.action.look != type(decision.action.look)():
                    reacquire_looks += 1
            hidden_attacks = max(
                hidden_attacks,
                driver.report.attack_submissions - attacks_before,
            )
            if (trial["injection"] == "engaged_occlusion_navigation"
                    and driver.report.engagement_position_uses >= 1
                    and hidden_movement >= 1):
                break
            if (trial["injection"] == "occluded_attack_reacquire"
                    and driver.report.engagement_position_uses >= 1
                    and reacquire_looks >= 1):
                break
        if trial["injection"] == "occluded_attack_reacquire":
            fixture_writer((
                "fill 0 100 -1 0 102 -1 minecraft:air replace",
            ), trial)
            record_fixture_wait(
                fixture_waits_path, runtime.observation, trial["trial_id"],
                "occlusion_wall_removed", duration_ms=100.0,
            )
            time.sleep(.1)
            for _ in range(80):
                if driver.report.confirmed_hits >= 2:
                    post_reveal_hit = True
                    break
                if driver.report.terminal:
                    break
                _timed_control(
                    runtime, control_decision_ms,
                    lambda: driver.tick(
                        profile,
                        min(deadline_ns, time.perf_counter_ns() + 3_000_000_000),
                    ),
                )
        row = {
            **trial,
            "target_track_id": entity.track_id,
            "engagement_position_uses": driver.report.engagement_position_uses,
            "hidden_attack_submissions": hidden_attacks,
            "hidden_movement_events": hidden_movement,
            "reacquire_look_count": reacquire_looks,
            "post_reveal_confirmed_hit": post_reveal_hit,
            "runtime_ready": runtime.state is RuntimeStateV1.READY,
        }
        return row
    finally:
        if runtime.state is RuntimeStateV1.READY:
            _cleanup_moving_melee(driver, profile)
        else:
            session.close()
        if row is not None:
            row["input_timing_window"] = input_timing_window(
                trial["trial_id"], window_start, runtime.observation,
                asdict(driver.report),
            )


def _run_hidden_without_engagement_boundary(
    runtime: PlayerRuntimeV1,
    episode: str,
    trial: dict,
    deadline_ns: int,
    profiles: NavigationSessionProfiles,
    fixture_writer: Callable[[tuple[str, ...], dict], None],
    control_decision_ms: list[float],
    planner_worker: PlannerWorker,
) -> dict:
    fixture_writer(_fixture_commands(trial), trial)
    _scan_flat_ground(
        runtime, trial, deadline_ns, fixture_writer, control_decision_ms,
    )
    entity = _refresh_target(
        runtime, trial, deadline_ns, control_decision_ms,
    )
    window_start = runtime.observation
    row = None
    fixture_writer((
        "fill 0 100 -1 0 102 -1 minecraft:stone replace",
    ), trial)
    profile = BehaviorProfileV0()
    hidden_observed = False
    tracked_target_present_when_hidden = False
    for _ in range(20):
        result = _timed_control(
            runtime, control_decision_ms,
            lambda: runtime.control_frame(
                _task(str(trial["trial_id"]) + "-hide", deadline_ns),
                profile,
                min(deadline_ns, time.perf_counter_ns() + 500_000_000),
                proposals=(ControlFrameProposalV1(
                    observation_request=ObservationRequestV3(
                        "interaction_v1", entity_track_id=entity.track_id,
                    ),
                ),),
            ),
        )
        if result.report.failure is not None:
            raise RuntimeError(
                "B12-B hidden-target observation failed: "
                + result.report.failure.message
            )
        tracked = runtime.observation.tracked_entity.value
        if not any(item.track_id == entity.track_id
                   for item in _visible_zombies(runtime)):
            hidden_observed = True
            tracked_target_present_when_hidden = bool(
                tracked is not None and tracked.track_id == entity.track_id
            )
            break
    session = _shared_planner_session(
        runtime, "b12b-" + trial["trial_id"], profiles, planner_worker,
    )
    driver = MovingMeleeDriver(runtime, session)
    hidden_movement = 0
    driver.start(CombatTargetV1(
        "b12b-task-" + trial["trial_id"],
        "b12b-combat-goal-" + trial["trial_id"],
        1, episode, entity.track_id,
    ), time.perf_counter_ns())
    try:
        for _ in range(12):
            if driver.report.terminal:
                break
            result = _timed_control(
                runtime, control_decision_ms,
                lambda: driver.tick(
                    profile,
                    min(deadline_ns, time.perf_counter_ns() + 500_000_000),
                ),
            )
            if (result is not None and result.decision is not None
                    and _nonneutral_movement(
                        result.decision.action.movement,
                    )):
                hidden_movement += 1
        row = {
            **trial,
            "target_track_id": entity.track_id,
            "hidden_observed": hidden_observed,
            "tracked_target_present_when_hidden": (
                tracked_target_present_when_hidden
            ),
            "engagement_position_uses": driver.report.engagement_position_uses,
            "hidden_attack_submissions": driver.report.attack_submissions,
            "hidden_movement_events": hidden_movement,
            "report": asdict(driver.report),
            "runtime_ready": runtime.state is RuntimeStateV1.READY,
        }
        return row
    finally:
        if runtime.state is RuntimeStateV1.READY:
            _cleanup_moving_melee(driver, profile)
        else:
            session.close()
        if row is not None:
            row["input_timing_window"] = input_timing_window(
                trial["trial_id"], window_start, runtime.observation,
                asdict(driver.report),
            )


def _run_fabric_boundary(
    runtime: PlayerRuntimeV1,
    episode: str,
    trial: dict,
    deadline_ns: int,
    profiles: NavigationSessionProfiles,
    fixture_writer: Callable[[tuple[str, ...], dict], None],
    control_decision_ms: list[float],
    planner_worker: PlannerWorker,
    fixture_waits_path: Path,
) -> dict:
    if trial["injection"] == "large_combat_turn":
        return _run_large_turn_boundary(
            runtime, episode, trial, deadline_ns, profiles, fixture_writer,
            control_decision_ms, planner_worker,
        )
    if trial["injection"] == "hidden_without_engagement":
        return _run_hidden_without_engagement_boundary(
            runtime, episode, trial, deadline_ns, profiles, fixture_writer,
            control_decision_ms, planner_worker,
        )
    return _run_occlusion_boundary(
        runtime, episode, trial, deadline_ns, profiles, fixture_writer,
        control_decision_ms, planner_worker, fixture_waits_path,
    )


def run_b12b_partial_combat_runtime(
    runtime: PlayerRuntimeV1,
    backend,
    episode: str,
    directory: Path,
    deadline_ns: int,
    *,
    world_seed: int,
    code_hashes: dict[str, str],
    fixture_writer: Callable[[tuple[str, ...], dict], None],
    fixture_events: Path,
) -> tuple[dict, list[dict], list[dict]]:
    if type(runtime) is not PlayerRuntimeV1 or runtime.state is not RuntimeStateV1.READY:
        raise ValueError("B12-B runtime requires ready PlayerRuntimeV1")
    directory = Path(directory)
    full_plan = b12b_trial_plan(world_seed)
    plan = tuple(
        row for row in full_plan
        if (row["classification"] in {"positive", "active_target"}
            or row["evidence_source"] == "fabric")
    )
    write_json_atomic(directory / "b12b-partial-combat-manifest.json", {
        "schema_version": "mc2p.b12b-partial-combat-manifest.v1",
        "world_seed": world_seed,
        "code_hashes": dict(sorted(code_hashes.items())),
        "trials": list(plan),
    })
    profiles = NavigationSessionProfiles.load(_CONFIG)
    rows = []
    control_decision_ms: list[float] = []
    with PlannerWorker() as planner_worker:
        for trial in plan:
            if trial["classification"] == "positive":
                row = _run_positive(
                    runtime, episode, dict(trial), deadline_ns, profiles,
                    fixture_writer, control_decision_ms, planner_worker,
                )
            elif trial["classification"] == "active_target":
                row = _run_active_target(
                    runtime, episode, dict(trial), deadline_ns, profiles,
                    fixture_writer, control_decision_ms, Path(fixture_events),
                    planner_worker,
                )
            else:
                row = _run_fabric_boundary(
                    runtime, episode, dict(trial), deadline_ns, profiles,
                    fixture_writer, control_decision_ms, planner_worker,
                    directory / "b12b-fixture-waits.jsonl",
                )
            rows.append(row)
            append_jsonl(directory / "b12b-partial-combat-trials.jsonl", row)
    stages = {
        "schema_version": "mc2p.b12b-partial-combat-runtime.v1",
        "action_schema": getattr(backend, "negotiated_action_schema", None),
        "planned_trials": len(plan),
        "completed_trials": len(rows),
        "control_decision_ms": _latency_summary(control_decision_ms),
        "input_application_timing": {
            "status": "pending_trace_close", "passed": False,
        },
        "trials": rows,
    }
    stages.update(control_frame_monitoring(stages["control_decision_ms"]))
    positive_rows = tuple(
        row for row in rows if row["classification"] == "positive"
    )
    boundary_rows = tuple(
        row for row in rows if row["classification"] == "boundary"
    )
    evaluated_boundaries, boundary_checks = evaluate_b12b_boundary_evidence(
        boundary_rows,
    )
    checks = [{
        "name": "b12b_twenty_four_positive_driver_trials_completed",
        "passed": len(positive_rows) == 24 and all(
            row["report"]["state"] == "complete"
            and row["report"]["reason"] == "hit_confirmed"
            and row["runtime_ready"] is True
            for row in positive_rows
        ),
    }, {
        "name": "b12b_eight_fabric_boundaries_completed",
        "passed": len(boundary_rows) == 8
        and all(row["passed"] for row in evaluated_boundaries),
    }, {
        "name": "b12b_control_frame_tail",
        "passed": control_frame_tail_passed(stages["control_decision_ms"]),
    }, {
        "name": "b12b_input_application_timing", "passed": False,
    }] + boundary_checks
    stages["evaluated_boundaries"] = evaluated_boundaries
    write_json_atomic(directory / "b12b-partial-combat-runtime.json", stages)
    return stages, rows, checks
