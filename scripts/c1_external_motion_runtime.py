"""Frozen C1-C real-damage trials and runtime result accounting."""
from __future__ import annotations

from dataclasses import asdict, replace
import gc
import json
import math
import os
from pathlib import Path
import time
from typing import Callable, Iterable

from mc2p.contracts.action import ActionPriorityV0
from mc2p.contracts.action_v1 import ActionIntentV1, LookV1, MovementV1
from mc2p.contracts.behavior import BehaviorProfileV0
from mc2p.contracts.common import ContractViolation
from mc2p.contracts.intent_source import ControlFrameProposalV1, OrderedIntentV1, ordered_intent_id
from mc2p.contracts.observation import Vec3V0
from mc2p.contracts.observation_request_v3 import ObservationRequestV3
from mc2p.runtime.player_runtime_v1 import PlayerRuntimeV1, RuntimeStateV1
from mc2p.runtime.gc_policy import GcFreezePolicy
from mc2p.motion_nav.async_work import (
    AsyncAdmissionDisposition, AsyncWorkIdentity, AsyncWorkKind,
)
from mc2p.motion_nav.external_motion import DamageKnockbackDetector
from mc2p.motion_nav.external_motion_recovery import (
    ExternalMotionRecoveryController, RecoveryDirective,
)
from mc2p.motion_nav.known_map_planner import SurfacePlanningStatus, SurfaceRouteCandidate
from mc2p.motion_nav.navigation_session import (
    NavigationSession, NavigationSessionProfiles, NavigationSessionState,
)
from mc2p.motion_nav.support_surfaces import SurfaceNodeId
from mc2p.skills.fixed_melee import CombatTargetV1
from mc2p.skills.moving_melee_driver import MovingMeleeDriver
from mc2p.skills.interaction_selection import (
    CapabilityUnavailable, InteractionDependencies, InteractionRequest,
    InteractionTask, select_interaction,
)
from scripts.c1_moving_melee_runtime import (
    PLAYER_START,
    _DIRECTIONS,
    _absolute_target,
    _await_seed_receipt,
    _await_target_motion,
    _distance,
    _latency_summary,
    _observation_task,
    _read_seed_receipt,
    _refresh_target,
    record_fixture_wait,
    release_melee_trial,
)
from scripts.control_probe_core import append_jsonl, write_json_atomic
from scripts.combat_input_timing import (
    control_frame_monitoring, control_frame_tail_passed,
)


ROOT = Path(__file__).resolve().parents[1]
CONFIG = ROOT / "config/motion-navigation"
C1C_AI_SEEDS = tuple(range(51001, 51021))
C1C_NEGATIVE_INJECTIONS = (
    "route_deviation_without_damage",
    "missing_or_regressed_hurt_evidence",
    "late_old_plan",
    "cancel_during_recovery",
    "target_revision_during_recovery",
    "world_change_during_recovery",
    "target_death_during_recovery",
    "recovery_tick_budget_exhausted",
    "fifth_damage_event",
    "duplicate_attack_after_damage",
)


def wait_after_fast_poll(result) -> None:
    """Yield until the next 20 Hz driver window after a non-control poll."""
    if result is None:
        time.sleep(.01)


def selected_retired_route(
    selected_movement: str | None,
    retired_movement_sources: Iterable[str],
) -> bool:
    """Return whether this frame selected a route retired before the frame."""
    return bool(
        selected_movement is not None
        and any(
            selected_movement.startswith(source_id + "/")
            for source_id in retired_movement_sources
        )
    )


_POSITIVE_STAGES = (
    "pursuing", "pursuing", "aim_or_cooldown",
    "attack_submitted", "post_recovery_rehit",
)


def c1c_trial_plan(world_seed: int) -> tuple[dict, ...]:
    if type(world_seed) is not int:
        raise ValueError("C1-C world seed must be an integer")
    rows: list[dict] = []
    seed_index = 0
    for direction, (target, yaw) in _DIRECTIONS.items():
        for repeat, stage in enumerate(_POSITIVE_STAGES, 1):
            rows.append({
                "trial_id": f"positive-{stage.replace('_', '-')}-{direction}-{repeat:02d}",
                "classification": "positive",
                "direction": direction,
                "repeat": repeat,
                "world_seed": world_seed,
                "ai_seed": C1C_AI_SEEDS[seed_index],
                "tiebreak_seed": world_seed * 1000 + len(rows) + 1,
                "start_position": dict(PLAYER_START),
                "target_position": dict(target),
                "yaw_degrees": yaw,
                "pitch_degrees": 0.0,
                "damage_stage": stage,
                "damage_mode": "real",
                "attack_trigger": "controlled_vanilla_attack",
                "maximum_recovery_ticks": 40,
                "maximum_external_motion_events": 4,
                "injection": None,
            })
            seed_index += 1
    target, yaw = _DIRECTIONS["north"]
    for index, injection in enumerate(C1C_NEGATIVE_INJECTIONS, 1):
        rows.append({
            "trial_id": "negative-" + injection.replace("_", "-"),
            "classification": "negative",
            "direction": "north",
            "repeat": index,
            "world_seed": world_seed,
            "ai_seed": 61000 + index,
            "tiebreak_seed": world_seed * 1000 + len(rows) + 1,
            "start_position": dict(PLAYER_START),
            "target_position": dict(target),
            "yaw_degrees": yaw,
            "pitch_degrees": 0.0,
            "damage_stage": None,
            "damage_mode": "real",
            "attack_trigger": "controlled_vanilla_attack",
            "maximum_recovery_ticks": 40,
            "maximum_external_motion_events": 4,
            "injection": injection,
        })
    return tuple(rows)


def validate_c1c_seed_receipt(trial: dict, receipt: object) -> bool:
    return bool(
        type(receipt) is dict
        and receipt.get("event") == "spawned"
        and receipt.get("scenario_id") == trial.get("trial_id")
        and receipt.get("seed") == trial.get("ai_seed")
        and receipt.get("seed_applied_before_first_ai_tick") is True
        and receipt.get("seed_applied_tick") == receipt.get("spawn_tick")
        and receipt.get("damage_mode") == "real"
    )


def evaluate_c1c_positive(trial: dict, evidence: dict) -> tuple[str, ...]:
    failures: list[str] = []
    minimum_events = 2 if trial.get("damage_stage") == "post_recovery_rehit" else 1
    checks = (
        (evidence.get("fixture_valid") is True, "fixture_invalid"),
        (evidence.get("controlled_attack_requests", 0) == minimum_events,
         "controlled_attack_request_mismatch"),
        (evidence.get("controlled_attack_successes", 0) == minimum_events,
         "controlled_attack_failed"),
        (evidence.get("real_damage_events", 0) >= minimum_events,
         "real_damage_missing"),
        (evidence.get("observed_damage_stage") == trial.get("damage_stage"),
         "damage_stage_mismatch"),
        (evidence.get("damage_transitions", 0) >= minimum_events,
         "damage_transition_missing"),
        (evidence.get("external_motion_events", 0) >= minimum_events,
         "external_motion_event_missing"),
        (evidence.get("external_recoveries_completed", 0)
         + evidence.get("continuous_recoveries_completed", 0) >= 1,
         "recovery_not_completed"),
        (evidence.get("continuous_recoveries_completed", 0) >= minimum_events,
         "flat_knockback_recovery_missing"),
        (evidence.get("flat_knockback_admission_rate") == 1.0, "flat_knockback_admission_lost"),
        (evidence.get("external_recovery_fallbacks", 0) == 0, "flat_knockback_external_fallback"),
        (evidence.get("landing_to_effective_move_ticks") == [0] * minimum_events,
         "flat_knockback_landing_movement_delayed"),
        (evidence.get("maximum_recovery_elapsed_ticks", 41) <= 40,
         "recovery_tick_budget_exceeded"),
        (evidence.get("parallel_recovery_owners", 1) == 0,
         "parallel_recovery_owner"),
        (evidence.get("stale_route_takeovers", 1) == 0,
         "stale_route_takeover"),
        (evidence.get("duplicate_attacks", 1) == 0,
         "duplicate_attack"),
        (evidence.get("reanchors", 0) >= 1, "reanchor_missing"),
        (evidence.get("explicit_death") is True, "explicit_death_absent"),
        (evidence.get("terminal_state") == "complete", "task_not_complete"),
    )
    for passed, reason in checks:
        if not passed:
            failures.append(reason)
    return tuple(failures)


def summarize_c1c_trials(rows: Iterable[dict]) -> dict:
    rows = tuple(rows)
    valid = tuple(row for row in rows if row.get("fixture_valid") is True)
    positives = tuple(row for row in valid if row.get("classification") == "positive")
    negatives = tuple(row for row in valid if row.get("classification") == "negative")
    control_ms = tuple(
        value for row in rows for value in row.get("control_decision_ms", ())
        if type(value) in {int, float} and value >= 0
    )
    response_ms = tuple(
        value for row in rows for value in row.get("recovery_response_ms", ())
        if type(value) in {int, float} and value >= 0
    )
    control_stats = _latency_summary(control_ms)
    hits = sum(row.get("external_motion_events", 0) for row in positives)
    admissions = sum(row.get("flat_knockback_admissions", 0) for row in positives)
    return {
        "schema_version": "mc2p.c1-external-motion-summary.v1",
        "planned_trials": len(rows),
        "completed_trials": len(rows),
        "positive_passed": sum(row.get("passed") is True for row in positives),
        "positive_total": len(positives),
        "negative_passed": sum(row.get("passed") is True for row in negatives),
        "negative_total": len(negatives),
        "fixture_invalid": sum(row.get("fixture_valid") is not True for row in rows),
        "control_decision_ms": control_stats,
        **control_frame_monitoring(control_stats),
        "recovery_response_ms": _latency_summary(response_ms),
        "flat_knockback_admission_rate": admissions / hits if hits else None,
        "continuous_recoveries_completed":
            sum(row.get("continuous_recoveries_completed", 0) for row in positives),
        "external_recoveries_completed":
            sum(row.get("external_recoveries_completed", 0) for row in positives),
        "external_recovery_fallbacks":
            sum(row.get("external_recovery_fallbacks", 0) for row in positives),
        **{field: _latency_summary(value for row in positives for value in row.get(field, ()))
           for field in ("landing_to_effective_move_ticks", "hit_frame_ms", "landing_frame_ms")},
    }


def _uses_ledge_fixture(trial: dict) -> bool:
    return trial["classification"] == "negative" and trial["injection"] not in {
        "route_deviation_without_damage", "missing_or_regressed_hurt_evidence",
    }


def _fixture_commands(trial: dict) -> tuple[str, ...]:
    start, target = trial["start_position"], trial["target_position"]
    ledge = (
        "fill -10 98 -10 10 98 -1 minecraft:grass_block replace",
        "fill -10 99 -10 10 99 -1 minecraft:air replace",
    ) if _uses_ledge_fixture(trial) else ()
    return (
        "difficulty normal", "time set midnight", "gamerule doDaylightCycle false",
        "gamerule doWeatherCycle false", "gamerule doMobSpawning false", "weather clear",
        "kill @e[type=!minecraft:player]", "kill @e[type=minecraft:item]",
        "fill -10 99 -10 10 99 10 minecraft:grass_block replace",
        "fill -10 100 -10 10 103 10 minecraft:air replace",
        # D173 step 0: the arena is a 21x21 island; two C1-B positives on
        # 12-02 ended because a knocked-back zombie fell off the edge.
        "fill -11 99 -11 11 101 -11 minecraft:stone", "fill -11 99 11 11 101 11 minecraft:stone",
        "fill -11 99 -10 -11 101 10 minecraft:stone", "fill 11 99 -10 11 101 10 minecraft:stone",
        *ledge,
        "effect clear MC2PProbe", "attribute MC2PProbe minecraft:generic.max_health base set 20",
        "effect give MC2PProbe minecraft:instant_health 1 10 true",
        # C1-C isolates recovery rather than repeating C1-B's long pursuit
        # endurance test. Three genuine sword hits still exercise cadence and
        # post-recovery re-engagement while leaving deadline headroom.
        "item replace entity MC2PProbe weapon.mainhand with minecraft:diamond_sword",
        (f"tp MC2PProbe {start['x']} {start['y']} {start['z']} "
         f"{trial['yaw_degrees']} {trial['pitch_degrees']}"),
        (f"mc2p_c1_spawn {trial['trial_id']} {trial['ai_seed']} "
         f"{target['x']} {target['y']} {target['z']} real"),
    )


def _observe_flat_fixture(runtime: PlayerRuntimeV1, trial: dict, deadline_ns: int) -> None:
    """Observe the space behind the player before the zombie is spawned."""
    task = _observation_task(trial["trial_id"] + "-flat-survey", deadline_ns)
    profile = BehaviorProfileV0()
    request = ObservationRequestV3("navigation_v1")
    start = Vec3V0(**trial["start_position"])
    for _ in range(20):
        runtime.step(task, profile, min(deadline_ns, time.perf_counter_ns() + 3_000_000_000),
                     observation_request=request)
        own = runtime.observation.self_state.value
        if (own is not None and own.is_on_ground and _distance(own.position, start) <= .05
                and abs((own.yaw_degrees - trial["yaw_degrees"] + 180.) % 360. - 180.) <= 1.):
            break
    else:
        raise RuntimeError("C1-C fixture teleport was not observed before the floor survey")
    source = runtime.register_ordered_source("c1c-fixture-look")
    try:
        for sequence, offset in enumerate(range(45, 361, 45), 1):
            observation = runtime.observation
            own = observation.self_state.value
            yaw_delta = (trial["yaw_degrees"] + offset - own.yaw_degrees + 180.) % 360. - 180.
            pitch = trial["pitch_degrees"] if offset == 360 else 27.
            now = time.perf_counter_ns()
            deadline = min(deadline_ns, now + 3_000_000_000)
            intent = ActionIntentV1(
                ordered_intent_id(source, sequence), source.source_id, source.episode_id,
                observation.sequence_id, ActionPriorityV0.TASK, now, deadline,
                look=LookV1(yaw_delta, pitch - own.pitch_degrees), valid_for_ticks=1,
            )
            result = runtime.control_frame(task, profile, deadline, proposals=(
                ControlFrameProposalV1((OrderedIntentV1(source, sequence, intent),), request),
            ))
            if result.observation is None or result.report.failure is not None:
                raise RuntimeError(f"C1-C flat fixture observation failed: {result.report}")
    finally:
        if runtime.state is RuntimeStateV1.READY:
            runtime.cancel_source(source.source_id)
            runtime.unregister_ordered_source(source)


def _tick_until(
    driver: MovingMeleeDriver,
    profile: BehaviorProfileV0,
    deadline_ns: int,
    predicate,
    limit: int = 1200,
) -> bool:
    for _ in range(limit):
        if predicate() or driver.report.terminal or time.perf_counter_ns() >= deadline_ns:
            return predicate()
        result = driver.tick(profile, min(deadline_ns, time.perf_counter_ns() + 3_000_000_000))
        wait_after_fast_poll(result)
    return predicate()


def _has_active_route(driver: MovingMeleeDriver) -> bool:
    session = driver.navigation_session
    incumbent = session._supervisor.incumbent_route
    return (incumbent is not None
            and session.report.state in {NavigationSessionState.PLANNING, NavigationSessionState.EXECUTING}
            and session._handoff.stop_request is None
            and not incumbent.executor._cancel_requested and not incumbent.executor._actions_finished)


def controlled_attack_due(
    stage: str,
    report: object,
    own: object,
    requests_sent: int,
) -> bool:
    if getattr(own, "hurt_animation_ticks", None) != 0:
        return False
    if stage == "pursuing":
        return requests_sent == 0 and getattr(report, "state", None) == "pursuing"
    if stage == "aim_or_cooldown":
        return bool(
            requests_sent == 0
            and getattr(report, "state", None) == "striking"
            and getattr(report, "attack_submissions", 0) == 0
        )
    if stage == "attack_submitted":
        return requests_sent == 0 and getattr(report, "attack_submissions", 0) >= 1
    if stage == "post_recovery_rehit":
        if requests_sent == 0:
            return getattr(report, "state", None) == "pursuing"
        return bool(
            requests_sent == 1
            and getattr(report, "external_recoveries_completed", 0)
                + getattr(report, "continuous_recoveries_completed", 0) >= 1
            and getattr(report, "state", None) != "recovering_external_motion"
            and getattr(own, "is_on_ground", False)
        )
    raise ValueError("unknown controlled attack stage")


def _movement_application(result: object):
    if result is None:
        return None
    decision = getattr(result, "decision", None)
    backend_result = getattr(result, "backend_result", None)
    if decision is None or backend_result is None:
        return None
    request_sequence = decision.action.request_sequence_id
    applications = getattr(backend_result.receipt, "input_applications", ())
    return next((item for item in applications
                 if item.request_sequence_id == request_sequence), None)


def recovery_application_latency_ms(event_client_ns: int, result: object) -> float | None:
    """Measure application latency entirely on the client JVM monotonic clock."""
    if type(event_client_ns) is not int or event_client_ns < 0:
        return None
    application = _movement_application(result)
    if application is None or application.sampled_at_jvm_ns < event_client_ns:
        return None
    return (application.sampled_at_jvm_ns - event_client_ns) / 1_000_000


def _fixture_events_for_trial(path: Path, trial_id: str) -> tuple[dict, ...]:
    if not path.is_file():
        return ()
    rows = []
    for line in path.read_text("utf-8").splitlines():
        row = json.loads(line)
        if row.get("scenario_id") == trial_id:
            rows.append(row)
    return tuple(rows)


def _await_controlled_attack(
    path: Path,
    trial_id: str,
    expected_count: int,
    deadline_ns: int,
) -> dict | None:
    """Wait for the server to apply an injected attack before advancing combat.

    The console command is asynchronous.  Advancing the melee driver
    immediately after writing it can submit the player's own attack first and
    make the recorded damage stage depend on scheduler timing.
    """
    if expected_count <= 0:
        raise ValueError("expected controlled attack count must be positive")
    local_deadline = min(deadline_ns, time.perf_counter_ns() + 2_000_000_000)
    while time.perf_counter_ns() < local_deadline:
        attacks = tuple(
            row for row in _fixture_events_for_trial(path, trial_id)
            if row.get("event") == "controlled_attack"
        )
        if len(attacks) >= expected_count:
            return attacks[expected_count - 1]
        time.sleep(.005)
    return None


def _append_motion_observation(observations: list[dict], snapshot: object) -> None:
    """Keep the compact causal samples ordered even when a child tick advances twice."""
    own = snapshot.self_state.value
    fact = {
        "sequence_id": snapshot.sequence_id,
        "movement_tick_id": own.movement_tick_id,
        "hurt": own.hurt_animation_ticks,
        "health": own.health_points,
    }
    if any(row["sequence_id"] == fact["sequence_id"] for row in observations):
        return
    observations.append(fact)
    observations.sort(key=lambda row: row["sequence_id"])


def _cleanup_trial(
    driver: MovingMeleeDriver,
    profile: BehaviorProfileV0,
    trial: dict,
    fixture_writer: Callable[[tuple[str, ...], dict], None],
) -> str | None:
    """Release the movement owner and retire the server fixture for every trial."""
    try:
        return release_melee_trial(driver, profile, "c1c_trial_end")
    finally:
        fixture_writer((f"mc2p_c1_remove {trial['trial_id']}",), trial)


def _input_timing_window(trial_id: str, start, end, report) -> dict:
    """Use the held observations, including any final cancellation input."""
    start_own, end_own = start.self_state.value, end.self_state.value
    start_tick = None if start_own is None else start_own.movement_tick_id
    end_tick = None if end_own is None else end_own.movement_tick_id
    complete = (
        report.terminal is True
        and start.episode_id == end.episode_id
        and type(start_tick) is int and type(end_tick) is int
        and 0 <= start_tick <= end_tick
    )
    return {
        "trial_id": trial_id,
        "episode_id": start.episode_id,
        "start_observation_sequence_id": start.sequence_id,
        "start_movement_tick": start_tick,
        "end_observation_sequence_id": end.sequence_id,
        "end_movement_tick": end_tick,
        "terminal_state": report.state,
        "terminal": report.terminal,
        "status": "complete" if complete else "incomplete_evidence",
    }


def _late_old_plan_negative(
    runtime: PlayerRuntimeV1,
    driver: MovingMeleeDriver,
    trial: dict,
    profile: BehaviorProfileV0,
    deadline_ns: int,
    fixture_writer: Callable[[tuple[str, ...], dict], None],
) -> tuple[bool, str]:
    try:
        if not _tick_until(driver, profile, deadline_ns,
                           lambda: _has_active_route(driver), limit=12):
            return False, "late_old_plan_approach_not_active"
        old_session, old_approach = driver.navigation_session, driver.approach_driver
        old_source = old_approach.source
        old_goal_id = old_session.report.goal_id
        old_goal_revision = old_session.report.goal_revision
        old_goal = old_approach.goal
        old_scope = old_session.current_computation_scope
        frame = old_session.ingest(runtime.observation)
        coordinator = old_session._ensure_planning_coordinator()
        request = coordinator.request
        if request is not None and request.goal_revision == old_goal_revision:
            request_id, sequence = request.request_id, request.sequence
            start, goal = request.start, request.goal
            identity = request.work_identity
        else:
            # A ground shortcut can own movement before graph work is queued.
            # Model a worker receipt from this goal and the still-live old scope.
            request_id = f"{old_session.session_id}/{old_goal_id}/{old_goal_revision}"
            sequence = old_goal_revision
            x, y, z = frame.body.position
            start = SurfaceNodeId(math.floor(x), math.floor(z), math.floor(y), 0)
            region = old_goal.region
            goal = SurfaceNodeId(math.floor((region.min_x + region.max_x) / 2),
                                 math.floor((region.min_z + region.max_z) / 2),
                                 math.floor((region.min_y + region.max_y) / 2), 0)
            identity = None
        if identity is None:
            identity = AsyncWorkIdentity(
                old_scope, coordinator.async_diagnostics.owner_instance_id,
                AsyncWorkKind.PLANNING, request_id, old_goal_revision,
            )
        late_result = SurfaceRouteCandidate(
            sequence, request_id, old_goal_id, old_goal_revision, frame.session.value,
            frame.world.geometry_revision, start, goal, SurfacePlanningStatus.TIMEOUT,
            (), (), None, (), 0, goal_state=old_goal, work_identity=identity,
        )

        fixture_writer((f"mc2p_c1_strike {trial['trial_id']} negative_setup",), trial)
        if not _tick_until(driver, profile, deadline_ns,
                           lambda: driver.recovery_driver is not None):
            return False, "late_old_plan_recovery_not_reached"
        recovery_source = driver.recovery_driver.source
        if (not old_session.body_transfer_pending or old_approach.source is not None
                or runtime.has_ordered_source(old_source)):
            return False, "late_old_plan_old_owner_not_retired"
        if old_session.current_computation_scope == old_scope:
            return False, "late_old_plan_old_computation_scope_not_retired"

        planner = coordinator._planner
        poll_available = planner.poll_available
        poll_override = vars(planner).get("poll_available")
        planner.poll_available = lambda: (*poll_available(), late_result)
        try:
            coordinator._poll_results()
        finally:
            if poll_override is None:
                del planner.poll_available
            else:
                planner.poll_available = poll_override
        admission = coordinator.last_admission
        if (admission is None or admission.identity != identity
                or admission.disposition is not AsyncAdmissionDisposition.DISCARDED_LATE):
            return False, "late_old_plan_async_result_not_discarded"
        if old_session._supervisor.route is not None or old_session.report.state.value != "stopping":
            return False, "late_old_plan_reactivated_retired_route"
        if (old_session.update_goal(old_goal_id, old_goal_revision + 1, old_goal,
                                    task_id=driver._target.task_id)
                or old_session.report.goal_revision != old_goal_revision):
            return False, "late_old_plan_revision_accepted"
        step_deadline = min(deadline_ns, time.perf_counter_ns() + 3_000_000_000)
        try:
            old_session.propose(old_session.ingest(runtime.observation), None, step_deadline,
                                input_ledger=runtime.input_ledger)
        except ContractViolation as error:
            if "body is transferred to successor" not in str(error):
                return False, f"late_old_plan_unexpected_proposal_error/{error}"
        else:
            return False, "late_old_plan_proposal_accepted"

        completed_before = driver.report.external_recoveries_completed
        result = driver.tick(profile, step_deadline)
        if result is None or result.decision is None:
            return False, "late_old_plan_recovery_frame_missing"
        movement = dict(result.decision.selected_intents).get("movement")
        if (selected_retired_route(movement, {old_source.source_id})
                or old_approach.source is not None or old_session._supervisor.route is not None
                or runtime.has_ordered_source(old_source)):
            return False, "late_old_plan_retired_owner_reselected"
        if driver.recovery_driver is not None:
            if (runtime.ordered_source_stats["active_sources"] != 1
                    or not runtime.has_ordered_source(recovery_source)
                    or movement is None or not movement.startswith(recovery_source.source_id + "/")):
                return False, "late_old_plan_recovery_not_sole_movement_owner"
        elif (driver.report.external_recoveries_completed != completed_before + 1
              or driver.navigation_session is old_session):
            return False, "late_old_plan_recovery_did_not_complete"
        return True, "late_old_plan_rejected"
    finally:
        if not driver.report.terminal:
            driver.cancel(profile, "negative_late_old_plan_complete")


def _run_negative(
    runtime: PlayerRuntimeV1,
    driver: MovingMeleeDriver,
    trial: dict,
    profile: BehaviorProfileV0,
    deadline_ns: int,
    fixture_writer: Callable[[tuple[str, ...], dict], None],
) -> tuple[bool, str]:
    injection = trial["injection"]
    if injection == "late_old_plan":
        return _late_old_plan_negative(runtime, driver, trial, profile, deadline_ns, fixture_writer)
    if injection == "route_deviation_without_damage":
        detector = DamageKnockbackDetector()
        detector.observe(runtime.observation)
        driver.tick(profile, min(deadline_ns, time.perf_counter_ns() + 3_000_000_000))
        found = detector.observe(runtime.observation)
        passed = found.event is None and driver.report.external_motion_events == 0
        driver.cancel(profile, "negative_route_deviation_complete")
        return passed, found.reason
    if injection == "missing_or_regressed_hurt_evidence":
        own = runtime.observation.self_state.value
        missing = replace(
            runtime.observation,
            self_state=replace(
                runtime.observation.self_state,
                value=replace(own, hurt_animation_ticks=None, movement_tick_id=None),
            ),
        )
        result = DamageKnockbackDetector().observe(missing)
        passed = result.event is None and result.reason == "motion_evidence_unavailable"
        driver.cancel(profile, "negative_missing_evidence_complete")
        return passed, result.reason

    if not _tick_until(driver, profile, deadline_ns, lambda: _has_active_route(driver), limit=12):
        return False, "negative_approach_not_active"
    fixture_writer((
        f"mc2p_c1_strike {trial['trial_id']} negative_setup",
    ), trial)
    reached = _tick_until(
        driver, profile, deadline_ns,
        lambda: driver.recovery_driver is not None,
    )
    if not reached or driver.recovery_driver is None:
        return False, "recovery_not_reached"
    recovery = driver.recovery_driver
    if injection == "cancel_during_recovery":
        driver.cancel(profile, "negative_cancel_during_recovery")
        failure = release_melee_trial(driver, profile, "negative_cancel_during_recovery")
        if failure:
            return False, failure
        return driver.report.state == "cancelled", driver.report.reason
    if injection == "target_revision_during_recovery":
        revised = replace(driver._target, revision=driver.report.target_revision + 1)
        driver.replace_target(revised, time.perf_counter_ns())
        passed = driver.recovery_driver is recovery \
            and driver.report.target_revision == revised.revision
        driver.cancel(profile, "negative_revision_complete")
        return passed, driver.report.reason
    if injection == "world_change_during_recovery":
        changed = replace(runtime.observation, episode_id=runtime.observation.episode_id + "-other")
        rejected = False
        try:
            recovery.controller.decide(changed)
        except ContractViolation:
            rejected = True
        driver.cancel(profile, "negative_world_change_complete")
        return rejected, "world_session_changed" if rejected else "world_change_accepted"
    if injection == "target_death_during_recovery":
        fixture_writer((
            f"kill @e[tag=mc2p-c1-fixture-{trial['trial_id']}]",
        ), trial)
        passed = _tick_until(
            driver, profile, deadline_ns,
            lambda: driver.report.terminal,
        ) and driver.report.reason == "target_dead"
        return passed, driver.report.reason
    if injection == "recovery_tick_budget_exhausted":
        own = runtime.observation.self_state.value
        # Keep synthetic future ticks out of the live recovery controller.
        injected_controller = ExternalMotionRecoveryController()
        injected_controller.start(recovery._event)
        first_tick = recovery._event.movement_tick_id
        forced = replace(
            runtime.observation,
            self_state=replace(
                runtime.observation.self_state,
                value=replace(own, movement_tick_id=first_tick + 41),
            ),
        )
        decision = injected_controller.decide(forced)
        passed = decision.directive is RecoveryDirective.EXHAUSTED \
            and decision.reason == "recovery_tick_budget_exhausted"
        driver.cancel(profile, "negative_tick_budget_complete")
        return passed, decision.reason
    if injection == "fifth_damage_event":
        event = recovery._event
        # This is a bounded component-injection negative, not a claim that
        # four additional server damage events were observed. Keep synthetic
        # generations out of the formal recovery driver's event trace.
        injected_controller = ExternalMotionRecoveryController()
        injected_controller.start(event)
        for generation in range(event.generation + 1, event.generation + 5):
            event = replace(
                event,
                event_id=f"{event.episode_id}/damage-knockback/{generation}",
                generation=generation,
                observation_sequence_id=event.observation_sequence_id + 1,
                movement_tick_id=event.movement_tick_id + 1,
            )
            injected_controller.observe_event(event)
        own = runtime.observation.self_state.value
        forced = replace(
            runtime.observation,
            sequence_id=max(runtime.observation.sequence_id, event.observation_sequence_id),
            self_state=replace(
                runtime.observation.self_state,
                value=replace(own, movement_tick_id=event.movement_tick_id),
            ),
        )
        decision = injected_controller.decide(forced)
        passed = decision.directive is RecoveryDirective.NEUTRAL_AIR \
            and injected_controller.task_limit_reason == "event_budget_exhausted"
        driver.cancel(profile, "negative_event_budget_complete")
        return passed, injected_controller.task_limit_reason or decision.reason
    if injection == "duplicate_attack_after_damage":
        before = driver.report.attack_submissions
        driver.tick(profile, min(deadline_ns, time.perf_counter_ns() + 3_000_000_000))
        passed = driver.report.attack_submissions == before
        driver.cancel(profile, "negative_duplicate_attack_complete")
        return passed, "submitted_attack_not_repeated" if passed else "attack_repeated"
    driver.cancel(profile, "unsupported_negative")
    return False, "unsupported_negative"


def run_c1_external_motion_runtime(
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
    """Run the frozen real-damage batch."""
    with GcFreezePolicy(enabled=os.environ.get("MC2P_C1C_GC_FREEZE", "1") != "0") as gc_policy:
        return _run_c1_external_motion_runtime(
            runtime, backend, episode, directory, deadline_ns, world_seed=world_seed,
            code_hashes=code_hashes, fixture_writer=fixture_writer,
            fixture_events=fixture_events, gc_policy=gc_policy,
        )


def _finish_gc_trial(gc_policy: GcFreezePolicy) -> None:
    gc_policy.after_control_frame()
    gc_policy.finish_control()
    if gc_policy.enabled:
        gc.collect()


def _run_c1_external_motion_runtime(
    runtime, backend, episode, directory, deadline_ns, *,
    world_seed, code_hashes, fixture_writer, fixture_events, gc_policy: GcFreezePolicy,
) -> tuple[dict, list[dict], list[dict]]:
    if type(runtime) is not PlayerRuntimeV1 or runtime.state is not RuntimeStateV1.READY:
        raise ValueError("C1-C runtime requires ready PlayerRuntimeV1")
    directory.mkdir(parents=True, exist_ok=True)
    trials = c1c_trial_plan(world_seed)
    manifest = directory / "c1-external-motion-manifest.json"
    write_json_atomic(manifest, {
        "schema_version": "mc2p.c1-external-motion-manifest.v1",
        "world_seed": world_seed,
        "code_hashes": dict(sorted(code_hashes.items())),
        "trials": list(trials),
    })
    rows: list[dict] = []
    profiles = NavigationSessionProfiles.load(CONFIG)
    for trial in trials:
        commands = _fixture_commands(trial)
        if trial["classification"] == "positive" or _uses_ledge_fixture(trial):
            fixture_writer(commands[:-1], trial)
            _observe_flat_fixture(runtime, trial, deadline_ns)
            fixture_writer(commands[-1:], trial)
        else:
            fixture_writer(commands, trial)
        receipt = _await_seed_receipt(fixture_events, trial, deadline_ns)
        fixture_valid = validate_c1c_seed_receipt(trial, receipt)
        if not fixture_valid:
            row = {
                "schema_version": "mc2p.c1-external-motion-trial.v1",
                "trial_id": trial["trial_id"],
                "classification": trial["classification"],
                "fixture_valid": False,
                "passed": False,
                "terminal_state": "fixture_invalid",
                "seed_receipt": receipt,
            }
            rows.append(row)
            append_jsonl(directory / "c1-external-motion-trials.jsonl", row)
            continue
        entity = _refresh_target(runtime, trial, deadline_ns)
        _await_target_motion(runtime, trial, entity.track_id, deadline_ns)
        target = CombatTargetV1(
            "c1c-task-" + trial["trial_id"],
            "c1c-goal-" + trial["trial_id"],
            1, episode, entity.track_id,
        )
        selection = select_interaction(
            InteractionRequest(
                task=InteractionTask.ATTACK, target_track_id=target.track_id,
                target_entity_type=entity.entity_type,
                task_id=target.task_id, goal_id=target.goal_id,
            ),
            InteractionDependencies(runtime=runtime, navigation_session=NavigationSession(
                "c1c-" + trial["trial_id"], profiles,
                observation_adapter=runtime.navigation_observation_adapter,
            )),
        )
        if isinstance(selection, CapabilityUnavailable):
            raise RuntimeError(f"C1-C interaction unavailable: {selection.reason}")
        driver = selection.skill
        window_start = runtime.observation
        driver.start(target, time.perf_counter_ns())
        profile = BehaviorProfileV0()
        gc_policy.begin_control()
        if trial["classification"] == "negative":
            try:
                passed, reason = _run_negative(
                    runtime, driver, trial, profile, deadline_ns, fixture_writer,
                )
                row = {
                    "schema_version": "mc2p.c1-external-motion-trial.v1",
                    "trial_id": trial["trial_id"],
                    "classification": "negative",
                    "injection": trial["injection"],
                    "fixture_valid": True,
                    "seed_receipt": receipt,
                    "terminal_state": "complete" if passed else "failed",
                    "report": asdict(driver.report),
                    "failures": [] if passed else [reason],
                    "passed": passed,
                }
            finally:
                cleanup_failure = _cleanup_trial(driver, profile, trial, fixture_writer)
                _finish_gc_trial(gc_policy)
                window = _input_timing_window(
                    trial["trial_id"], window_start, runtime.observation, driver.report,
                )
                driver.navigation_session.close()
            row["input_timing_window"] = window
            row["report"] = asdict(driver.report)
            if reason.startswith("negative_needs_redesign/"):
                row["status"] = "负例待重设计"
            if cleanup_failure:
                row["failures"].append(cleanup_failure)
                row["passed"] = False
                row["terminal_state"] = "failed"
            rows.append(row)
            append_jsonl(directory / "c1-external-motion-trials.jsonl", row)
            if cleanup_failure:
                break
            continue
        initial_health = runtime.observation.self_state.value.health_points
        observed_stage = None
        first_attack_count = 0
        damage_transitions = 0
        previous_hurt = runtime.observation.self_state.value.hurt_animation_ticks or 0
        max_recovery_ticks = 0
        max_recovery_stable_ticks = 0
        maximum_parallel_owners = 0
        stale_route_takeovers = 0
        retired_movement_sources: set[str] = set()
        observed_reanchors = 0
        external_events_before = 0
        controlled_attack_requests = 0
        attacks_at_recovery_start = None
        duplicate_attacks = 0
        control_decision_ms: list[float] = []
        backend_local_ms: list[float] = []
        driver_outside_backend_ms: list[float] = []
        recovery_response_ms: list[float] = []
        pending_recovery_client_ns = None
        observations = []
        external_events = []
        flat_admissions = external_fallbacks = 0
        pending_landing_tick = None
        landing_to_effective_move_ticks: list[int] = []
        hit_frame_ms: list[float] = []
        landing_frame_ms: list[float] = []
        _append_motion_observation(observations, runtime.observation)
        for _ in range(1200):
            if driver.report.terminal or time.perf_counter_ns() >= deadline_ns:
                break
            own_before = runtime.observation.self_state.value
            report_before = driver.report
            if controlled_attack_due(
                trial["damage_stage"], report_before, own_before,
                controlled_attack_requests,
            ) and _has_active_route(driver):
                controlled_attack_requests += 1
                fixture_writer((
                    f"mc2p_c1_strike {trial['trial_id']} "
                    f"{trial['damage_stage']}_{controlled_attack_requests}",
                ), trial)
                record_fixture_wait(
                    directory / "c1-external-motion-fixture-waits.jsonl",
                    runtime.observation, trial["trial_id"],
                    "controlled_attack_receipt",
                )
                applied_attack = _await_controlled_attack(
                    fixture_events, trial["trial_id"],
                    controlled_attack_requests, deadline_ns,
                )
                if applied_attack is not None and applied_attack.get("success") is True:
                    if (trial["damage_stage"] == "post_recovery_rehit"
                            and controlled_attack_requests >= 2):
                        observed_stage = "post_recovery_rehit"
                    elif observed_stage is None:
                        # No driver frame ran between the stage predicate and
                        # the confirmed server-side hit, so this is the actual
                        # controller stage in which damage was injected.
                        observed_stage = trial["damage_stage"]
            phase_before = driver.report.state
            attacks_before = driver.report.attack_submissions
            recoveries_before = driver.report.external_recoveries_completed
            continuous_before = driver.report.continuous_recoveries_completed
            was_continuous = driver.reach.continuous_recovery_active
            recovering_before = driver.recovery_driver is not None
            approach_source_before = (
                None if driver.approach_driver is None
                else driver.approach_driver.source.source_id
            )
            started = time.perf_counter_ns()
            blocking_started = runtime.backend_blocking_io_ns_total
            backend_started = runtime.backend_elapsed_ns_total
            result = driver.tick(profile, min(deadline_ns, started + 3_000_000_000))
            wall_elapsed_ns = time.perf_counter_ns() - started
            backend_elapsed_ns = runtime.backend_elapsed_ns_total - backend_started
            blocking_elapsed_ns = (
                runtime.backend_blocking_io_ns_total - blocking_started
            )
            frame_ms = max(0, wall_elapsed_ns - blocking_elapsed_ns) / 1_000_000
            control_decision_ms.append(frame_ms)
            gc_policy.after_control_frame()
            backend_local_ms.append(
                max(0, backend_elapsed_ns - blocking_elapsed_ns) / 1_000_000
            )
            driver_outside_backend_ms.append(
                max(0, wall_elapsed_ns - backend_elapsed_ns) / 1_000_000
            )
            selected_movement = (
                None if result is None or result.decision is None
                else dict(result.decision.selected_intents).get("movement")
            )
            selected_route_was_retired = selected_retired_route(
                selected_movement, retired_movement_sources,
            )
            if selected_route_was_retired:
                stale_route_takeovers += 1
            # The returned decision was selected before its observation could
            # reveal damage. Retire that source only for later frames.
            if (approach_source_before is not None
                    and driver.report.state == "recovering_external_motion"):
                retired_movement_sources.add(approach_source_before)
            own = runtime.observation.self_state.value
            continuous_after = driver.reach.continuous_recovery_active
            if not recovering_before and driver.recovery_driver is not None:
                external_fallbacks += 1
            if driver.report.continuous_recoveries_completed > continuous_before:
                observed_reanchors += 1
                landing_frame_ms.append(frame_ms)
                pending_landing_tick = driver.reach.last_continuous_recovery_outcome.movement_tick_id
            if pending_landing_tick is not None and selected_movement is not None:
                application = _movement_application(result)
                if (application is not None and (application.forward or application.strafe)
                        and application.movement_tick_id > pending_landing_tick):
                    landing_to_effective_move_ticks.append(
                        application.movement_tick_id - pending_landing_tick - 1)
                    pending_landing_tick = None
            _append_motion_observation(observations, runtime.observation)
            hurt = own.hurt_animation_ticks or 0
            if previous_hurt == 0 and hurt > 0:
                damage_transitions += 1
                if (observed_stage is None
                        and trial["damage_stage"] == "post_recovery_rehit"
                        and damage_transitions >= 2
                        and (driver.report.external_recoveries_completed
                             + driver.report.continuous_recoveries_completed) >= 1):
                    observed_stage = "post_recovery_rehit"
                elif observed_stage is None:
                    if phase_before == "pursuing":
                        observed_stage = "pursuing"
                    elif attacks_before > 0:
                        observed_stage = "attack_submitted"
                    else:
                        observed_stage = "aim_or_cooldown"
            previous_hurt = hurt
            first_attack_count = max(first_attack_count, driver.report.attack_submissions)
            if driver.report.external_motion_events > external_events_before:
                hit_frame_ms.append(frame_ms)
                flat_admissions += int(continuous_after)
                event_observation = driver.last_external_motion_observation
                pending_recovery_client_ns = (
                    None if event_observation is None
                    else event_observation.client_sample.completed_at_monotonic_ns
                )
                event = driver.reach.last_external_motion_event
                if event_observation is not None:
                    _append_motion_observation(observations, event_observation)
                if event is not None:
                    external_events.append({
                        "event_id": event.event_id,
                        "generation": event.generation,
                        "observation_sequence_id": event.observation_sequence_id,
                        "movement_tick_id": event.movement_tick_id,
                        "target_track_id": target.track_id,
                        "target_revision": target.revision,
                    })
                attacks_at_recovery_start = driver.report.attack_submissions
                external_events_before = driver.report.external_motion_events
                # Releasing the disrupted route submits a neutral movement
                # snapshot before the dedicated recovery source takes over.
                # It is already the first recovery-safe input, so measure its
                # real client application instead of waiting one more tick for
                # a source-id change.
                if (
                    pending_recovery_client_ns is not None
                    and result is not None
                    and result.decision is not None
                    and result.decision.action.movement == MovementV1()
                    and not selected_route_was_retired
                ):
                    latency_ms = recovery_application_latency_ms(
                        pending_recovery_client_ns, result,
                    )
                    if latency_ms is not None:
                        recovery_response_ms.append(latency_ms)
                        pending_recovery_client_ns = None
            if driver.report.external_recoveries_completed > recoveries_before:
                observed_reanchors += (
                    driver.report.external_recoveries_completed - recoveries_before
                )
            if pending_recovery_client_ns is not None and selected_movement is not None:
                recovery = driver.recovery_driver
                recovery_sources = set()
                if recovery is not None:
                    if recovery.source is not None:
                        recovery_sources.add(recovery.source.source_id)
                if (any(selected_movement.startswith(source_id + "/")
                        for source_id in recovery_sources)
                        or (was_continuous and result.decision.action.movement == MovementV1())):
                    latency_ms = recovery_application_latency_ms(
                        pending_recovery_client_ns, result,
                    )
                    if latency_ms is not None:
                        recovery_response_ms.append(latency_ms)
                        pending_recovery_client_ns = None
            movement_owners = int(driver.approach_driver is not None) \
                + int(driver.recovery_driver is not None)
            maximum_parallel_owners = max(maximum_parallel_owners, movement_owners)
            if driver.recovery_driver is not None or was_continuous or continuous_after:
                if (attacks_at_recovery_start is not None
                        and driver.report.attack_submissions > attacks_at_recovery_start):
                    duplicate_attacks += (
                        driver.report.attack_submissions - attacks_at_recovery_start
                    )
                    attacks_at_recovery_start = driver.report.attack_submissions
                if driver.recovery_driver is not None:
                    max_recovery_ticks = max(max_recovery_ticks, driver.recovery_driver.report.elapsed_ticks)
                    max_recovery_stable_ticks = max(
                        max_recovery_stable_ticks, driver.recovery_driver.report.stable_ticks)
            # A fast poll is not a control attempt and must not burn the
            # bounded cycle allowance before the next eligible frame.
            wait_after_fast_poll(result)
        report = driver.report
        cleanup_failure = _cleanup_trial(driver, profile, trial, fixture_writer)
        _finish_gc_trial(gc_policy)
        window = _input_timing_window(
            trial["trial_id"], window_start, runtime.observation, driver.report,
        )
        driver.navigation_session.close()
        fixture_rows = _fixture_events_for_trial(fixture_events, trial["trial_id"])
        attack_rows = tuple(
            row for row in fixture_rows if row.get("event") == "controlled_attack"
        )
        damage_rows = tuple(
            row for row in fixture_rows if row.get("event") == "damage_allowed"
        )
        evidence = {
            "fixture_valid": True,
            "controlled_attack_requests": controlled_attack_requests,
            "controlled_attack_successes": sum(
                row.get("success") is True for row in attack_rows
            ),
            "real_damage_events": len(damage_rows),
            "observed_damage_stage": observed_stage,
            "damage_transitions": damage_transitions,
            "external_motion_events": report.external_motion_events,
            "external_recoveries_completed": report.external_recoveries_completed,
            "continuous_recoveries_completed": report.continuous_recoveries_completed,
            "external_recovery_fallbacks": external_fallbacks,
            "flat_knockback_admissions": flat_admissions,
            "flat_knockback_admission_rate": (
                flat_admissions / report.external_motion_events if report.external_motion_events else None),
            "landing_to_effective_move_ticks": landing_to_effective_move_ticks,
            "hit_frame_ms": hit_frame_ms,
            "landing_frame_ms": landing_frame_ms,
            "maximum_recovery_elapsed_ticks": max_recovery_ticks,
            "parallel_recovery_owners": max(0, maximum_parallel_owners - 1),
            "stale_route_takeovers": stale_route_takeovers,
            "duplicate_attacks": duplicate_attacks,
            "reanchors": observed_reanchors,
            "explicit_death": report.reason == "target_dead",
            "terminal_state": report.state,
        }
        failures = evaluate_c1c_positive(trial, evidence)
        if cleanup_failure:
            failures += (cleanup_failure,)
        row = {
            "schema_version": "mc2p.c1-external-motion-trial.v1",
            "trial_id": trial["trial_id"],
            "classification": trial["classification"],
            "injection": trial["injection"],
            "fixture_valid": True,
            "seed_receipt": receipt,
            "report": asdict(report),
            "navigation_contract_violation": driver.reach.navigation.last_contract_violation,
            "input_timing_window": window,
            "initial_health": initial_health,
            "control_decision_ms": control_decision_ms,
            "backend_local_ms": backend_local_ms,
            "driver_outside_backend_ms": driver_outside_backend_ms,
            "recovery_response_ms": recovery_response_ms,
            **evidence,
            "failures": list(failures),
            "passed": not failures,
        }
        rows.append(row)
        append_jsonl(directory / "c1-external-motion-trials.jsonl", row)
        if cleanup_failure:
            break
    summary = summarize_c1c_trials(rows)
    summary["planned_trials"] = len(trials)
    summary["gc_policy"] = gc_policy.snapshot_stats()
    summary["action_schema"] = getattr(backend, "negotiated_action_schema", None)
    summary["input_application_timing"] = {
        "status": "pending_trace_close", "passed": False,
    }
    write_json_atomic(directory / "c1-external-motion-summary.json", summary)
    checks = [
        {"name": "c1c_20_of_20_positive_tasks",
         "passed": summary["positive_passed"] == summary["positive_total"] == 20},
        {"name": "c1c_ten_bounded_negatives",
         "passed": summary["negative_passed"] == summary["negative_total"] == 10},
        {"name": "c1c_fixture_receipts_valid", "passed": summary["fixture_invalid"] == 0},
        {"name": "c1c_control_frame_tail", "passed":
         control_frame_tail_passed(summary["control_decision_ms"])},
        {"name": "c1c_input_application_timing", "passed": False},
        {"name": "c1c_recovery_input_application_budget", "passed":
         summary["recovery_response_ms"]["p99"] is not None
         and summary["recovery_response_ms"]["p99"] <= 100.0},
    ]
    return {"manifest": manifest.name, "summary": summary, "trials": rows}, rows, checks
