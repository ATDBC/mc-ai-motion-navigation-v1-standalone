"""D177 mixed-encounter simulator and independent truth gauge."""
from __future__ import annotations

import argparse
from concurrent.futures import ProcessPoolExecutor
from itertools import product
import json
import math
from pathlib import Path
import time
from unittest.mock import patch
from uuid import UUID

from mc2p.contracts.behavior import BehaviorProfileV0
from mc2p.contracts.common import ContractViolation
from mc2p.contracts.reset import ResetRequestV0
from mc2p.motion_nav.navigation_session import NavigationSession, NavigationSessionProfiles
from mc2p.runtime.player_runtime_v1 import PlayerRuntimeV1
from mc2p.skills.combat_tactics import species_profile_for
from mc2p.skills.fixed_melee import MeleeEncounterV1
from mc2p.skills.moving_melee_driver import MovingMeleeDriver
from scripts.entity_follow_scripted import (
    CREEPER, MIXED_AUTHORIZATION, MIXED_NO_RETALIATION, MIXED_SPAWNS,
    RETREAT_FLOOR, RETREAT_SCENARIOS,
)
from scripts.entity_live_demo import SCENE_LAYOUTS, SKELETON, ZOMBIE
from scripts.entity_task_recorder import STRATEGY_LOG_FILENAME
from scripts.mixed_metrics import GROUPS, evaluate_frames
from tests.sim.backend import Scene
from tests.sim.exploration_search_worker import DeterministicExplorationSearchWorker
from tests.sim.hostile_mobs import CreeperSpawn, HostileMobBackend, RangedMobSpawn, ZombieSpawn
from tests.sim.runner import CONFIG, InlineMotionWorker, InlinePlannerWorker, seed_memory
from tests.sim.server_aggro import ServerAggroMessageQueue
from tests.sim.two_zombie_gauge import DEFAULT_SEEDS, STONE_SWORD_DAMAGE, STONE_SWORD_SPEED, STONE_SWORD_STACK
from tests.test_player_runtime import _RecordingTrace


MEASURE_SPAWNS = {2: MIXED_SPAWNS["mix_open"], 3: MIXED_SPAWNS["mix_2z1s"],
                  5: (*MIXED_SPAWNS["mix_2z1s"], (ZOMBIE, -3., 6.), (ZOMBIE, 3.5, 5.))}


SIM_STRATEGY_SCENARIOS = RETREAT_SCENARIOS
LOW_HEALTH_MIX = "mix_zsc_8hp"


class MixedBackend(HostileMobBackend):
    def _add_damage_event(self, *, target, source, damage_type=None):
        if self.hunger is not None and target is None:
            # The fixture emits self damage only after a damaging mob hit, arrow or blast.
            self.hunger.add_exhaustion(.1)
        super()._add_damage_event(target=target, source=source, damage_type=damage_type)

    def _apply_player_hit(self, mob, damage, cooldown, attacker_pos, request_sequence_id, tick):
        health = mob.health
        super()._apply_player_hit(mob, damage, cooldown, attacker_pos, request_sequence_id, tick)
        if self.hunger is not None and mob.health < health:
            self.hunger.add_exhaustion(.1)


class RetreatBackend(MixedBackend):
    """Use the nominal vanilla distance for losing an active attack target."""

    def sample_server_aggro(self, **kwargs):
        for mob in self._mobs:
            profile = species_profile_for(mob.entity_type)
            if (mob.current_target_uuid == self.observer_uuid
                    and math.dist(self.state.position, mob.position) > profile.aggro_range_blocks):
                mob.current_target_uuid = None
        return super().sample_server_aggro(**kwargs)


def run_trial(name, seed, *, replay=False, measure_count=None, strategy_log=None,
              natural_regeneration=None):
    layout = SCENE_LAYOUTS["skeleton_open"]
    start = (layout.robot.x, layout.robot.y, layout.robot.z)
    strategy_fixture = SIM_STRATEGY_SCENARIOS.get(name)
    mix_name = "mix_zsc" if name == LOW_HEALTH_MIX else name
    health = 8. if name == LOW_HEALTH_MIX else 20.
    if strategy_fixture is not None:
        health, spawns, expected = strategy_fixture
        authorized = frozenset(kind for kind, _, _ in spawns) if expected != "idle" else frozenset()
    else:
        spawns = MEASURE_SPAWNS[measure_count] if measure_count else MIXED_SPAWNS[mix_name]
        authorized = frozenset(kind for kind, _, _ in spawns) if measure_count else MIXED_AUTHORIZATION[mix_name]
    if natural_regeneration is None:
        natural_regeneration = strategy_fixture is not None or mix_name in MIXED_SPAWNS
    bounds = RETREAT_FLOOR if strategy_fixture is not None else ((-24, 24), (99, 104), (-12, 36))
    xs, _, zs = bounds
    solids = {(x, 99, z): "minecraft:grass_block"
              for x in range(xs[0], xs[1]+1) for z in range(zs[0], zs[1]+1)}
    scene = Scene(solids, bounds)
    mobs = []
    kinds = {}
    for index, (kind, dx, dz) in enumerate(spawns):
        track = f"{kind.split(':')[1]}-{index}"
        pos = (start[0] + dx, start[1], start[2] + dz)
        if kind == SKELETON:
            mob = RangedMobSpawn(track, pos, profile_id=kind)
        else:
            mob = (CreeperSpawn if kind == CREEPER else ZombieSpawn)(track, pos)
        mobs.append(mob)
        kinds[track] = kind
    clock = [100_000_000]
    aggro = ServerAggroMessageQueue()
    backend_type = RetreatBackend if strategy_fixture is not None else MixedBackend
    backend = backend_type(
        clock, scene, start, layout.robot.yaw, mobs=mobs, seed=seed,
        server_aggro_queue=aggro, player_attack_speed=STONE_SWORD_SPEED,
        player_attack_damage=STONE_SWORD_DAMAGE, hotbar=(STONE_SWORD_STACK,),
        death_animation_ticks=20, fabric_use_timing=True,
        arrow_retaliation="none" if mix_name in MIXED_NO_RETALIATION else "retaliate",
        natural_regeneration=natural_regeneration,
    )
    backend.health = health
    identities = {m.track_id: m.entity_uuid for m in backend._mobs}
    with patch("mc2p.runtime.intent_sources.uuid4", return_value=UUID(int=17700 + seed)):
        runtime = PlayerRuntimeV1(backend, _RecordingTrace(), lambda: clock[0])
        assert runtime.reset(ResetRequestV0(
            f"reset-d177-{name}-{seed}", backend.episode, "test", 1, 10_000_000_000,
        )).succeeded
    seed_memory(runtime, scene)
    profiles = NavigationSessionProfiles.load(CONFIG)
    session = NavigationSession(
        f"d177-{name}-{seed}", profiles, planner_worker=InlinePlannerWorker(),
        motion_worker=InlineMotionWorker(), observation_adapter=runtime.navigation_observation_adapter,
        clock_ns=lambda: clock[0],
    )
    inbox = session._motion_result_inbox
    drain_once = inbox.drain_once

    def drain(worker, sequence):
        inbox.attach_worker(worker)
        assert inbox.wait_for_receiver(timeout=10.0)
        return drain_once(worker, sequence)

    inbox.drain_once = drain
    decisions = []
    # Regeneration off reproduces the historical gauge payload format.
    measure_reengagement = natural_regeneration
    damage_at_decision = {}

    def record_strategy(row):
        decisions.append(row)
        if measure_reengagement and row["event"] == "decision":
            damage_at_decision[row["generation"]] = backend.damage_taken

    driver = MovingMeleeDriver(
        runtime, session, profiles=profiles, clock_ns=lambda: clock[0],
        search_worker=DeterministicExplorationSearchWorker(),
        strategy_record=(record_strategy if measure_reengagement or strategy_fixture is not None
                         or strategy_log is not None else None),
        strategy_context={"run": f"d177-{name}-{seed}", "seed": seed, "scene": name},
    )
    profile = BehaviorProfileV0()
    runtime_cost = depth = 0
    scoring_ms = []
    scored_with = None
    if measure_count:
        for method in ("step", "control_frame"):
            original = getattr(runtime, method)

            def wrapped(*args, _original=original, **kwargs):
                nonlocal runtime_cost, depth
                started = time.perf_counter_ns()
                depth += 1
                try:
                    return _original(*args, **kwargs)
                finally:
                    depth -= 1
                    if depth == 0:
                        runtime_cost += time.perf_counter_ns() - started

            setattr(runtime, method, wrapped)

    frames, truth, shots = [], {}, {}
    event_index = switch_index = 0

    def record():
        nonlocal event_index, switch_index
        tick = backend.movement_tick
        row = dict(world_tick=tick, robot_alive=backend.health > 0, arrows=[], explosions=[], robot_damage=[])
        row.update({group: [] for group in GROUPS.values()})
        for mob in backend._mobs:
            row[GROUPS[mob.entity_type]].append(dict(uuid=mob.entity_uuid, alive=mob.health > 0 and not mob.removed))
        events = [e for e in backend.events[event_index:] if e["kind"] != "body_contact"]
        event_index = len(backend.events)
        for event in events:
            kind, track = event["kind"], event.get("track_id")
            if kind == "arrow_spawn":
                shots[track] = dict(uuid=track, owner_uuid=identities[event["shooter"]],
                                    spawn_tick=tick, hit_robot=False, blocked_by_shield=False,
                                    victim_uuid=None, victim_type=None)
                row["arrows"].append(shots[track].copy())
            elif kind in ("arrow_impact", "arrow_mob_impact"):
                victim = event.get("victim")
                if victim is None:
                    row["arrows"].append(dict(shots[track], hit_robot=True, victim_uuid=backend.observer_uuid,
                                              victim_type="minecraft:player", blocked_by_shield=event["blocked"]))
                else:
                    row["arrows"].append(dict(shots[track], victim_uuid=identities[victim],
                                              victim_type=kinds[victim]))
            if kind in ("arrow_impact", "explosion", "zombie_hit"):
                damage_type = {"arrow_impact": "arrow", "explosion": "explosion", "zombie_hit": "mob_attack"}[kind]
                row["robot_damage"].append(dict(health_lost=event["damage"], damage_type=f"minecraft:{damage_type}"))
                if kind == "explosion":
                    row["explosions"].append(dict(source_uuid=identities[track]))
        truth[tick] = row
        focus = driver.current_target_track_id
        own = backend.state.position
        mob = next((m for m in backend._mobs if m.track_id == focus), None)
        target_rel = None if mob is None else [b - a for a, b in zip(own, mob.position)]
        switches = driver.target_switches
        movement = backend.applied[-1] if backend.applied else None
        task = dict(current_target=focus, target_rel=target_rel, target_switches=switches[switch_index:],
                    killed=driver.killed_track_ids)
        switch_index = len(switches)
        frame = dict(seq=len(frames), tick=tick, world_tick=tick, task_kind="melee", task=task,
                     robot=own, vel=backend.state.velocity_blocks_per_tick, health=backend.health,
                     ground=backend.state.on_ground, sprinting=bool(movement and movement.sprint))
        if strategy_fixture is not None or strategy_log is not None:
            observation = runtime.observation
            frame["observation_seq"] = observation.sequence_id
            frame["observation_episode"] = observation.episode_id
            frame["movement"] = (None if movement is None else
                                 [movement.forward, movement.strafe])
        if replay:
            dest = None if driver.reach is None else driver.reach.destination
            rec = driver._current_record()
            frame.update(
                yaw=math.degrees(backend.state.yaw_radians), reason=driver.report.reason,
                tactics=None if rec is None or rec.last_tactics is None else rec.last_tactics.reason,
                stand=None if dest is None else [dest.kind, dest.reason, dest.goal.region.as_tuple()],
                contact=driver._last_contact_by_id, events=events,
                mobs={m.track_id: [m.position, m.velocity, m.health, getattr(m, "draw_started", None),
                                   m.current_target_uuid, getattr(m, "fuse", None)] for m in backend._mobs},
            )
        frames.append(frame)

    try:
        driver.start_encounter(MeleeEncounterV1(authorized, start, 35.), clock[0])
        if measure_count:
            original_score = driver.stand.score_threat_stands

            def score(*args, **kwargs):
                nonlocal scored_with
                before = driver.stand.footwork_score_count
                decision = original_score(*args, **kwargs)
                if driver.stand.footwork_score_count > before:
                    scored_with = len(kwargs["threat_positions"])
                return decision

            driver.stand.score_threat_stands = score
        record()
        for probe in range(1, 601):
            if driver.report.terminal or backend.health <= 0:
                break
            aggro.send_probe(probe, 8000 + backend.sequence * 100)
            tick = backend.movement_tick
            runtime_cost = 0
            scored_with = None
            started = time.perf_counter_ns() if measure_count else 0
            try:
                driver.tick(profile, clock[0] + 3_000_000_000)
            except ContractViolation:
                if backend.health > 0:
                    raise
                # The runtime ends on the fatal step, before a pending strike
                # can finish writing its task event.
            if measure_count and scored_with == measure_count:
                scoring_ms.append(max(0, time.perf_counter_ns() - started - runtime_cost) / 1e6)
            if backend.movement_tick == tick and not driver.report.terminal:
                backend.free_tick()
            if backend.movement_tick != tick:
                record()
            if not authorized and any(row.get("outcome") == "disengaged" for row in decisions):
                break
    finally:
        driver.close_resources_only()
        session.close()
        runtime.close()
    result = evaluate_frames(frames, truth_rows=truth.values(), scene=name, authorized=authorized,
                             expected_kills=sum(kind in authorized for kind in kinds.values()))
    result.update(seed=seed, reason=driver.report.reason, end_health=backend.health)
    if strategy_fixture is not None:
        result.update(strategy_metrics(driver, frames, decisions, health))
    if measure_reengagement:
        result["reengage_then_retreat_without_new_damage"] = reengage_then_retreat_without_new_damage(
            decisions, damage_at_decision, identities,
        )
    if strategy_log is not None:
        strategy_log(decisions)
    if measure_count:
        result["threat_count"] = measure_count
        result["scoring_ms"] = scoring_ms
    return result, frames if replay else None


def strategy_metrics(driver, frames, decisions, initial_health):
    decision = next((row for row in decisions if row.get("selected") == (
        row.get("generation"), "retreat",
    )), None)
    committed = None if decision is None else decision["observation"]["tick"]
    first_input = None
    retreat_distance = 0.0
    if decision is not None:
        option = next(option for option in decision["options"] if option["kind"] == "retreat")
        lo_x, _, lo_z, hi_x, _, hi_z = option["params"]["destination"]
        target = (lo_x + hi_x) / 2, (lo_z + hi_z) / 2
        for previous, frame in zip(frames, frames[1:]):
            if frame["tick"] <= committed:
                continue
            x, _, z = frame["robot"]
            px, _, pz = previous["robot"]
            retreat_distance += math.hypot(x - px, z - pz)
            if (first_input is None and frame["movement"] and any(frame["movement"])
                    and math.hypot(x - px, z - pz) > .015
                    and (x - px) * (target[0] - px) + (z - pz) * (target[1] - pz) > 0):
                first_input = frame["tick"] - committed
    outcome = driver.encounter_outcome
    if frames[-1]["health"] <= 0:
        outcome = "died"
    if not driver._auth.encounter.entity_types and driver.report.reason == "idle" and committed is not None:
        outcome = "idle"
    return dict(outcome=outcome, initial_health=initial_health,
                retreat_commit_tick=committed, retreat_input_ticks=first_input,
                retreat_reason=None if decision is None else decision["reason"],
                retreat_distance=retreat_distance, swings=driver.report.attack_submissions,
                time_ticks=frames[-1]["tick"]-frames[0]["tick"])


def reengage_then_retreat_without_new_damage(decisions, damage_at_decision, identities):
    """Count new retreats in the forty ticks after re-engaging on the same facts."""
    def canonical(identity):
        if identity.startswith("visual:"):
            return identities.get(identity.removeprefix("visual:"), identity)
        if identity.startswith("server:"):
            return identity.rsplit("/", 1)[-1]
        return identity

    count = 0
    opened = None
    for row in decisions:
        if row["event"] != "decision":
            continue
        tick = row["observation"]["tick"]
        damage = damage_at_decision[row["generation"]]
        threats = {canonical(identity) for identity in row["state"]["threat_identities"]}
        if row["reason"].startswith("reengage_"):
            opened = tick, damage, threats
        elif opened is not None:
            start, prior_damage, prior_threats = opened
            if tick - start > 40 or damage > prior_damage or threats - prior_threats:
                opened = None
            elif row["executed"] == (row["generation"], "retreat"):
                count += 1
                opened = None
    return count


def _run(case):
    name, seed, replay, measure_count, record_strategy, regeneration = case
    decisions = []
    row, frames = run_trial(name, seed, replay=replay, measure_count=measure_count,
                            strategy_log=decisions.extend if record_strategy else None,
                            natural_regeneration=regeneration)
    return row, frames, decisions


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scene", action="append",
                        choices=MIXED_SPAWNS.keys() | SIM_STRATEGY_SCENARIOS.keys() | {LOW_HEALTH_MIX})
    parser.add_argument("--seed", action="append", type=int)
    parser.add_argument("--jobs", type=int, choices=range(1, 12), default=1)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--replay", type=Path)
    parser.add_argument("--decision-dir", type=Path, help="Write the Jev decision JSONL and run.log here")
    parser.add_argument("--measure", action="store_true")
    parser.add_argument("--natural-regeneration", action=argparse.BooleanOptionalAction, default=None)
    args = parser.parse_args(argv)
    if args.measure and (args.jobs != 1 or args.replay or args.decision_dir):
        parser.error("measure serially without recording replays")
    decision_dir = args.decision_dir or args.replay
    switches = ((args.natural_regeneration,),)
    cases = (product(("timing",), args.seed or DEFAULT_SEEDS, (False,), (2, 3, 5), (False,), *switches)
             if args.measure else product(args.scene or MIXED_SPAWNS, args.seed or DEFAULT_SEEDS,
                                          (bool(args.replay),), (None,), (bool(decision_dir),), *switches))
    if args.jobs > 1:
        with ProcessPoolExecutor(max_workers=args.jobs) as pool:
            trials = list(pool.map(_run, cases))
    else:
        trials = list(map(_run, cases))
    results = []
    if args.replay:
        args.replay.mkdir(parents=True, exist_ok=True)
    strategy_rows = []
    for row, frames, decisions in trials:
        results.append(row)
        strategy_rows.extend(decisions)
        if frames is not None:
            path = args.replay / f"{row['scene']}-{row['seed']}.jsonl"
            path.write_text("".join(json.dumps(frame) + "\n" for frame in frames), encoding="utf-8", newline="\n")
    if decision_dir is not None:
        decision_dir.mkdir(parents=True, exist_ok=True)
        path = decision_dir / STRATEGY_LOG_FILENAME
        with path.open("w", encoding="utf-8", newline="\n") as stream:
            for decision in strategy_rows:
                stream.write(json.dumps(decision, ensure_ascii=False, allow_nan=False) + "\n")
        with (decision_dir / "run.log").open("a", encoding="utf-8", newline="\n") as stream:
            stream.write(f"strategy_decisions={path.name}\n")
    args.output.write_text(json.dumps(results, indent=2) + "\n", encoding="utf-8", newline="\n")


if __name__ == "__main__":
    main()
