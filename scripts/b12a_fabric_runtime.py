"""Run the B12-A negative cases that require real Minecraft entity facts."""
from __future__ import annotations

from dataclasses import asdict
import time
from pathlib import Path
from typing import Callable, Iterable, Mapping

from mc2p.contracts.behavior import BehaviorProfileV0
from mc2p.contracts.common import FieldStatusV0
from mc2p.contracts.observation_request_v3 import ObservationRequestV3
from mc2p.contracts.task import ComparisonOperatorV0, SuccessCriterionV0, TaskIntentV0
from mc2p.runtime.player_runtime_v1 import PlayerRuntimeV1, RuntimeStateV1
from mc2p.skills.attack_evidence import AttackAttemptKeyV1
from mc2p.skills.attack_evidence_replay import replay_attack_attempt
from mc2p.skills.fixed_melee import CombatTargetV1
from mc2p.skills.melee_strike_driver import MeleeStrikeDriver
from scripts.b12_attack_evidence_runtime import (
    b12a_trial_plan, evaluate_b12a_trial,
)
from scripts.control_probe_core import write_json_atomic


TARGET = {"x": 0.5, "y": 100.0, "z": 0.5}
_FABRIC_ADDITIONS = (
    "confirmation_timeout",
    "health_decline_only",
    "unattributed_death",
    "target_revision_after_submit",
)


def _fixture_commands(trial: dict) -> tuple[str, ...]:
    start, target = trial["start_position"], trial["target_position"]
    invulnerable = ",Invulnerable:1b" if trial["injection"] == "confirmation_timeout" else ""
    commands = [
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
        (f"tp MC2PProbe {start['x']:.1f} {start['y']:.1f} {start['z']:.1f} "
         f"{trial['yaw_degrees']:.1f} {trial['pitch_degrees']:.1f}"),
        (f"summon minecraft:zombie {target['x']:.1f} {target['y']:.1f} {target['z']:.1f} "
         "{NoAI:1b,PersistenceRequired:1b,Silent:1b,Tags:[\"mc2p_c1\"]"
         + invulnerable + "}"),
    ]
    if trial["injection"] == "wrong_crosshair":
        commands.append("summon minecraft:armor_stand 0.5 100 -1.0 {NoGravity:1b,Tags:[\"mc2p_c1_decoy\"]}")
    return tuple(commands)


def _observation_task(trial_id: str, deadline_ns: int) -> TaskIntentV0:
    return TaskIntentV0(
        "c1-observe-" + trial_id,
        "c1_fixture_observation",
        "{}",
        (SuccessCriterionV0(
            "formal_observation_received", ComparisonOperatorV0.GREATER_THAN, 0, "frames",
        ),),
        100, deadline_ns, True, 0.0,
    )


def _zombies(runtime: PlayerRuntimeV1):
    observation = runtime.observation
    if (observation is None or observation.perception.status is not FieldStatusV0.VALID
            or observation.perception.value is None):
        return ()
    return tuple(entity for entity in observation.perception.value.visible_entities
                 if entity.entity_type == "minecraft:zombie")


def _refresh_navigation(runtime: PlayerRuntimeV1, trial: dict,
                        deadline_ns: int) -> object:
    task = _observation_task(trial["trial_id"], deadline_ns)
    profile = BehaviorProfileV0()
    for _ in range(40):
        now = time.perf_counter_ns()
        result = runtime.step(
            task, profile, min(deadline_ns, now + 500_000_000),
            observation_request=ObservationRequestV3("navigation_v1"),
        )
        if result.report.failure is not None:
            raise RuntimeError("C1 fixture observation failed: " + result.report.failure.message)
        zombies = _zombies(runtime)
        observation = runtime.observation
        own = (None if observation is None
               or observation.self_state.status is not FieldStatusV0.VALID
               else observation.self_state.value)
        if (own is not None and own.is_on_ground
                and len(zombies) == 1 and zombies[0].hurt_animation_ticks == 0):
            candidate = zombies[0]
            # Entity removal and spawn packets can cross at a trial boundary.
            # Bind the visible identity to a fresh loaded/living fact before
            # allowing it to become the formal combat target.
            check_now = time.perf_counter_ns()
            checked = runtime.step(
                task, profile, min(deadline_ns, check_now + 500_000_000),
                observation_request=ObservationRequestV3(
                    "navigation_v1", entity_track_id=candidate.track_id,
                ),
            )
            if checked.report.failure is not None:
                raise RuntimeError(
                    "C1 fixture identity check failed: " + checked.report.failure.message
                )
            tracked = runtime.observation.tracked_entity.value
            refreshed = _zombies(runtime)
            if (tracked is not None and tracked.track_id == candidate.track_id
                    and not tracked.is_dead and tracked.health_points is not None
                    and tracked.health_points > 0
                    and any(entity.track_id == candidate.track_id for entity in refreshed)):
                return next(entity for entity in refreshed
                            if entity.track_id == candidate.track_id)
    raise RuntimeError("C1 fixture did not yield one clean visible zombie")


def unattributed_death_fixture_commands() -> tuple[str, ...]:
    """Create a death fact without adding Minecraft's damage animation."""
    return (
        "data merge entity @e[type=minecraft:zombie,tag=mc2p_c1,limit=1] {Health:0.0f}",
    )


def b12a_fabric_trial_plan(world_seed: int) -> tuple[dict, ...]:
    """Select the game-dependent additions not already proved by C1 gates."""
    return tuple(
        row for row in b12a_trial_plan(world_seed)
        if row.get("classification") == "negative"
        and row.get("injection") in _FABRIC_ADDITIONS
    )


def _fixture_trial(trial: Mapping) -> dict:
    injection = trial["injection"]
    return {
        **dict(trial),
        "start_position": {"x": 0.5, "y": 100.0, "z": -2.5},
        "target_position": dict(TARGET),
        "yaw_degrees": 0.0,
        "pitch_degrees": 0.0,
        "equipment": "minecraft:stone_sword",
        "confirmation_timeout_ns": 1_000_000_000,
        # Prevent the player's attack from creating the fact that the trial
        # intends to inject independently.
        "injection": (
            "confirmation_timeout"
            if injection in {
                "confirmation_timeout", "health_decline_only",
                "unattributed_death",
            }
            else None
        ),
    }


def _attempt_key_json(key: AttackAttemptKeyV1) -> dict:
    return {
        "episode_id": key.episode_id,
        "task_id": key.task_id,
        "goal_id": key.goal_id,
        "target_revision": key.target_revision,
        "track_id": key.track_id,
        "attempt_sequence": key.attempt_sequence,
    }


def evaluate_damage_source_diagnostics(value: Mapping) -> tuple[dict, ...]:
    """Check the two Fabric-only source semantics without inferring policy."""
    player = value.get("player_attack")
    environment = value.get("environment_damage")
    return (
        {
            "name": "b12a_player_attack_has_self_source",
            "passed": bool(
                isinstance(player, Mapping)
                and player.get("outcome") == "source_confirmed_hit"
                and player.get("evidence_grade") == "source_confirmed"
                and isinstance(player.get("event_sequence_id"), int)
                and isinstance(player.get("damage_type"), str)
            ),
        },
        {
            "name": "b12a_environment_damage_has_no_self_source",
            "passed": bool(
                isinstance(environment, Mapping)
                and environment.get("target_matched") is True
                and environment.get("source_is_self") is False
                and environment.get("direct_source_is_self") is False
                and environment.get("source_entity_present") is False
                and environment.get("direct_entity_present") is False
                and environment.get("damage_type") == "minecraft:on_fire"
            ),
        },
    )


def _run_damage_source_diagnostics(
    runtime: PlayerRuntimeV1,
    episode: str,
    deadline_ns: int,
    fixture_writer: Callable[[tuple[str, ...], dict], None],
) -> dict:
    player_trial = {
        "trial_id": "damage-source-player-attack",
        "start_position": {"x": 0.5, "y": 100.0, "z": -2.5},
        "target_position": dict(TARGET),
        "yaw_degrees": 0.0,
        "pitch_degrees": 0.0,
        "equipment": "minecraft:stone_sword",
        "injection": None,
    }
    fixture_writer(_fixture_commands(player_trial), player_trial)
    entity = _refresh_navigation(runtime, player_trial, deadline_ns)
    target = CombatTargetV1(
        "b12a-source-task", "b12a-source-goal", 1, episode,
        entity.track_id,
    )
    driver = MeleeStrikeDriver(runtime, clock_ns=time.perf_counter_ns)
    driver.start(target, time.perf_counter_ns())
    profile = BehaviorProfileV0()
    for _ in range(80):
        if time.perf_counter_ns() >= deadline_ns:
            raise TimeoutError("B12-A damage-source attack deadline expired")
        if driver.report.terminal:
            break
        now = time.perf_counter_ns()
        driver.tick(profile, min(deadline_ns, now + 3_000_000_000))
        if not driver.report.terminal:
            time.sleep(0.01)
    if not driver.report.terminal:
        raise TimeoutError("B12-A damage-source attack did not terminate")
    attempt = driver.attempt_report

    environment_trial = {
        **player_trial,
        "trial_id": "damage-source-environment",
    }
    fixture_writer(_fixture_commands(environment_trial), environment_trial)
    environment_target = _refresh_navigation(
        runtime, environment_trial, deadline_ns,
    )
    fixture_writer((
        "damage @e[type=minecraft:zombie,tag=mc2p_c1,limit=1] 1 minecraft:on_fire",
    ), environment_trial)
    task = _observation_task(environment_trial["trial_id"], deadline_ns)
    environment_event = None
    for _ in range(40):
        now = time.perf_counter_ns()
        if now >= deadline_ns:
            raise TimeoutError("B12-A environment damage deadline expired")
        result = runtime.step(
            task, profile, min(deadline_ns, now + 500_000_000),
            observation_request=ObservationRequestV3(
                "navigation_v1", entity_track_id=environment_target.track_id,
            ),
        )
        if result.report.failure is not None:
            raise RuntimeError(
                "B12-A environment damage observation failed: "
                + result.report.failure.message
            )
        environment_event = next((
            event for event in runtime.observation.damage_events
            if not event.target_is_self
            and event.target_entity_ref == environment_target.track_id
        ), None)
        if environment_event is not None:
            break
        time.sleep(0.01)

    return {
        "schema_version": "mc2p.b12a-damage-source-diagnostics.v1",
        "player_attack": {
            "outcome": None if attempt.outcome is None else attempt.outcome.value,
            "evidence_grade": attempt.evidence_grade.value,
            "event_sequence_id": attempt.source_damage_event_sequence_id,
            "damage_type": attempt.source_damage_type,
        },
        "environment_damage": (
            {"target_matched": False}
            if environment_event is None else {
                "target_matched": True,
                "event_sequence_id": environment_event.event_sequence_id,
                "damage_type": environment_event.damage_type,
                "source_entity_present": environment_event.source_entity_present,
                "source_is_self": environment_event.source_is_self,
                "direct_entity_present": environment_event.direct_entity_present,
                "direct_source_is_self": environment_event.direct_source_is_self,
            }
        ),
    }


def _run_trial(
    runtime: PlayerRuntimeV1,
    episode: str,
    trial: dict,
    deadline_ns: int,
    fixture_writer: Callable[[tuple[str, ...], dict], None],
) -> dict:
    fixture = _fixture_trial(trial)
    fixture_writer(_fixture_commands(fixture), trial)
    entity = _refresh_navigation(runtime, fixture, deadline_ns)
    target = CombatTargetV1(
        "b12a-task-" + trial["trial_id"],
        "b12a-goal-" + trial["trial_id"],
        1,
        episode,
        entity.track_id,
    )
    driver = MeleeStrikeDriver(runtime, clock_ns=time.perf_counter_ns)
    driver.start(target, time.perf_counter_ns())
    profile = BehaviorProfileV0()
    injected = False
    for _ in range(160):
        if time.perf_counter_ns() >= deadline_ns:
            raise TimeoutError("B12-A Fabric batch deadline expired")
        if driver.report.terminal:
            break
        now = time.perf_counter_ns()
        driver.tick(profile, min(deadline_ns, now + 3_000_000_000))
        if driver.report.attack_submitted and not injected:
            injection = trial["injection"]
            if injection == "health_decline_only":
                fixture_writer((
                    "data merge entity @e[type=minecraft:zombie,tag=mc2p_c1,limit=1] {Health:18.0f}",
                ), trial)
            elif injection == "unattributed_death":
                fixture_writer(unattributed_death_fixture_commands(), trial)
            elif injection == "target_revision_after_submit":
                driver.replace_target(CombatTargetV1(
                    target.task_id, target.goal_id, 2,
                    target.episode_id, target.track_id,
                ), time.perf_counter_ns())
            injected = True
        if not driver.report.terminal:
            time.sleep(0.01)
    if not driver.report.terminal:
        raise TimeoutError("B12-A Fabric trial exceeded bounded control cycles")
    attempt = driver.attempt_report
    return {
        "schema_version": "mc2p.b12a-fabric-trial.v1",
        **dict(trial),
        "target_track_id": entity.track_id,
        "attempt_key": _attempt_key_json(attempt.key),
        "attempt_outcome": None if attempt.outcome is None else attempt.outcome.value,
        "evidence_grade": attempt.evidence_grade.value,
        "target_damaged_unattributed": attempt.target_damaged_unattributed,
        "target_dead": attempt.target_dead,
        "driver_report": asdict(driver.report),
        "runtime_state": runtime.state.value,
        "injection_applied": injected or trial["injection"] == "confirmation_timeout",
    }


def evaluate_b12a_fabric_records(
    rows: Iterable[Mapping],
    records: Iterable[Mapping],
) -> tuple[list[dict], list[dict]]:
    records = tuple(records)
    evaluated: list[dict] = []
    checks: list[dict] = []
    for source in rows:
        row = dict(source)
        key = AttackAttemptKeyV1(**row["attempt_key"])
        replayed = replay_attack_attempt(records, key)
        evidence = {
            "fixture_valid": row.get("injection_applied") is True,
            "online_outcomes": [row.get("attempt_outcome")],
            "replayed_outcomes": [
                None if replayed.outcome is None else replayed.outcome.value
            ],
            "task_outcome": None,
            "terminal_state": "complete",
            "attempt_count": 1,
            "runtime_state": row.get("runtime_state"),
            "engagement_grants": 0,
            "unattributed_damage_facts": (
                1 if row.get("target_damaged_unattributed") is True else 0
            ),
        }
        failures = evaluate_b12a_trial(row, evidence)
        row["replayed_outcome"] = evidence["replayed_outcomes"][0]
        row["failures"] = list(failures)
        row["passed"] = not failures
        evaluated.append(row)
        checks.append({
            "name": "b12a_fabric_" + row["trial_id"],
            "passed": not failures,
            "failures": list(failures),
        })
    return evaluated, checks


def run_b12a_fabric_runtime(
    runtime: PlayerRuntimeV1,
    episode: str,
    directory: Path,
    deadline_ns: int,
    *,
    world_seed: int,
    code_hashes: dict[str, str],
    fixture_writer: Callable[[tuple[str, ...], dict], None],
) -> tuple[dict, list[dict], list[dict]]:
    if type(runtime) is not PlayerRuntimeV1 or runtime.state is not RuntimeStateV1.READY:
        raise ValueError("B12-A Fabric runtime requires ready PlayerRuntimeV1")
    trials = b12a_fabric_trial_plan(world_seed)
    manifest = directory / "b12a-fabric-manifest.json"
    write_json_atomic(manifest, {
        "schema_version": "mc2p.b12a-fabric-manifest.v1",
        "world_seed": world_seed,
        "code_hashes": dict(sorted(code_hashes.items())),
        "trials": list(trials),
    })
    rows = [
        _run_trial(runtime, episode, dict(trial), deadline_ns, fixture_writer)
        for trial in trials
    ]
    damage_sources = _run_damage_source_diagnostics(
        runtime, episode, deadline_ns, fixture_writer,
    )
    stages = {
        "schema_version": "mc2p.b12a-fabric-evidence.v1",
        "world_seed": world_seed,
        "manifest": manifest.name,
        "trial_count": len(rows),
        "trials": rows,
        "damage_source_diagnostics": damage_sources,
    }
    checks = [{
        "name": "b12a_fabric_plan_complete",
        "passed": len(rows) == 8,
    }, *evaluate_damage_source_diagnostics(damage_sources)]
    write_json_atomic(directory / "b12a-fabric-online.json", stages)
    return stages, rows, checks
