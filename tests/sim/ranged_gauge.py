"""D175 stage 2 encounters using T407 positions and ranged metrics."""
from __future__ import annotations

import argparse
from dataclasses import replace
from concurrent.futures import ProcessPoolExecutor
from itertools import product
import json
from pathlib import Path
import time
from unittest.mock import patch
from uuid import UUID

from mc2p.contracts.behavior import BehaviorProfileV0
from mc2p.contracts.observation_v2 import ItemStackV2
from mc2p.contracts.reset import ResetRequestV0
from mc2p.motion_nav.hand import shield_probe_equipment
from mc2p.motion_nav import planner_worker
from mc2p.motion_nav.navigation_session import NavigationSession, NavigationSessionProfiles
from mc2p.runtime.player_runtime_v1 import PlayerRuntimeV1
from mc2p.skills.fixed_melee import MeleeEncounterV1
from mc2p.skills.moving_melee_driver import MovingMeleeDriver
from scripts.entity_live_demo import SCENE_LAYOUTS, SKELETON_COVER_WALLS
from scripts.ranged_metrics import cover_progress, evaluate_frames
from tests.sim.backend import Scene
from tests.sim.exploration_search_worker import DeterministicExplorationSearchWorker
from tests.sim.hostile_mobs import NOMINAL, CreeperSpawn, HostileMobBackend, RangedMobSpawn, ZombieSpawn
from tests.sim.runner import CONFIG, InlineMotionWorker, InlinePlannerWorker, seed_memory
from tests.sim.server_aggro import ServerAggroMessageQueue
from tests.sim.two_zombie_gauge import (
    DEFAULT_SEEDS, STONE_SWORD_DAMAGE, STONE_SWORD_SPEED, STONE_SWORD_STACK,
)
from tests.test_player_runtime import _RecordingTrace


SCENARIOS = ("skeleton_open", "skeleton_cover", "skeleton_shield", "creeper_shield_late", "zombie_shield")
TRACK = "duel-target"


class _PartOneMeleeDriver(MovingMeleeDriver):
    def _early_cover(self, samples, own):
        return None


class _DirectMeleeDriver(_PartOneMeleeDriver):
    def _prepare_approach_comparison(self, samples, own, tick, *, at_cover=False):
        return False


def _setup(name, with_blocking_item):
    layout = SCENE_LAYOUTS[name]
    start = (layout.robot.x, layout.robot.y, layout.robot.z)
    solids = {(x, 99, z): "minecraft:grass_block" for x in range(-24, 25) for z in range(-12, 37)}
    if name == "skeleton_cover":
        solids.update({(3, y, z): "minecraft:stone" for y in range(100, 103) for z in range(12, 15)})
    if name in SKELETON_COVER_WALLS:
        left, right, z = SKELETON_COVER_WALLS[name]
        solids.update({(x, y, z): "minecraft:stone"
                       for y in range(100, 103) for x in range(left, right + 1)})
    if name.startswith("skeleton_"):
        group = "skeletons"
        natural = name == "skeleton_cover_natural"
        spawn = RangedMobSpawn(TRACK, layout.zombie, profile_id=layout.target_type,
                               aggro=not natural, acquire_by_sight=natural,
                               stationary=layout.stationary_shooter)
    elif name.startswith("creeper_"):
        group = "creepers"
        # T407 forces ignition. Start mid-fuse so the rear sighting leaves
        # enough time to raise the offhand item and too little to clear the blast.
        spawn = CreeperSpawn(TRACK, layout.zombie, fuse=15, forced_ignition=True)
    else:
        group = "zombies"
        spawn = ZombieSpawn(TRACK, layout.zombie)
    item = (ItemStackV2(False, shield_probe_equipment()[1], 1, 0, 336, True, None)
            if with_blocking_item and layout.melee_offhand else None)
    return Scene(solids, ((-24, 24), (99, 104), (-12, 36))), start, spawn, group, layout, item


def run_trial(name, seed, *, with_blocking_item=True, measure=False, use_timing="instant",
              cover_approach=True, part_one=False, cover_metrics=False):
    scene, start, spawn, group, layout, item = _setup(name, with_blocking_item)
    clock = [100_000_000]
    aggro = ServerAggroMessageQueue()
    backend = HostileMobBackend(
        clock, scene, start, layout.robot.yaw, mobs=(spawn,), seed=seed, offhand=item,
        parameters=replace(NOMINAL, navigation_mode="path") if name in SKELETON_COVER_WALLS else NOMINAL,
        server_aggro_queue=aggro, player_attack_speed=STONE_SWORD_SPEED,
        player_attack_damage=STONE_SWORD_DAMAGE, hotbar=(STONE_SWORD_STACK,), death_animation_ticks=20,
        fabric_use_timing=use_timing != "instant", old_use_lease=use_timing == "fabric-old-lease",
    )
    mob = backend._mobs[0]
    if cover_metrics and layout.provoke_target:
        # Match the opening retaliation hit; preserve historical gauge fixtures.
        mob.health -= 1.
    with patch("mc2p.runtime.intent_sources.uuid4", return_value=UUID(int=17500 + seed)):
        runtime = PlayerRuntimeV1(backend, _RecordingTrace(), lambda: clock[0])
        assert runtime.reset(ResetRequestV0(
            f"reset-d175-ranged-{name}-{seed}", backend.episode, "test", 1, 10_000_000_000,
        )).succeeded
    seed_memory(runtime, scene)
    profiles = NavigationSessionProfiles.load(CONFIG)
    session = NavigationSession(
        f"d175-ranged-{name}-{seed}", profiles, planner_worker=InlinePlannerWorker(),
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
    cover_scene = name in SKELETON_COVER_WALLS
    driver_type = (_DirectMeleeDriver if not cover_approach else
                   _PartOneMeleeDriver if part_one else MovingMeleeDriver)
    driver = driver_type(runtime, session, profiles=profiles, clock_ns=lambda: clock[0],
                         search_worker=DeterministicExplorationSearchWorker(),
                         strategy_record=decisions.append if cover_scene else None,
                         strategy_context={"run": f"t420-{name}-{seed}", "scene": name, "seed": seed}
                         if cover_scene else None)
    profile = BehaviorProfileV0()
    runtime_cost = depth = 0
    frame_ms = []
    frame_cover_worker_ms = []
    cover_worker_cost = 0
    if measure:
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
    execute_job = planner_worker._execute_job

    def measure_job(job, *args, **kwargs):
        nonlocal cover_worker_cost
        if job.request.cost_recipe is None:
            return execute_job(job, *args, **kwargs)
        started = time.perf_counter_ns()
        try:
            return execute_job(job, *args, **kwargs)
        finally:
            cover_worker_cost += time.perf_counter_ns() - started
    truth, frames, events_by_tick = {}, [], {}
    event_index = 0
    shot_ticks = {}
    last_health = 20.

    def record():
        nonlocal event_index, last_health
        tick = backend.movement_tick
        for event in backend.events[event_index:]:
            events_by_tick.setdefault(event["movement_tick"], []).append(event)
        event_index = len(backend.events)
        raised = backend.server_shield_raised
        previous_raised = truth.get(tick - 1, {}).get("robot_shield_raised", False)
        target = dict(uuid=mob.entity_uuid, pos=mob.position, alive=mob.health > 0 and not mob.removed,
                      health=mob.health, fuse=getattr(mob, "fuse", 0),
                      fuse_speed=getattr(mob, "swell_direction", None))
        if mob.health <= 0:
            target["death_damage_type"] = "minecraft:player_attack"
        damage = [] if backend.health == last_health else [
            dict(health_lost=last_health - backend.health, blocked_amount=0., damage_type=None)]
        last_health = backend.health
        sampled = backend.applied_commands[-1] if backend.applied_commands else None
        swings = int(sampled is not None and sampled[0] == tick and (
            backend._attack_outcomes.get((backend.episode, sampled[1]), (None,))[0] == "pending_confirmation"))
        truth[tick] = dict(world_tick=tick, robot=backend.state.position, robot_alive=backend.health > 0,
                           robot_on_ground=backend.state.on_ground,
                           robot_shield_raised=raised, **{group: [target]}, robot_swings=swings,
                           robot_damage=damage, arrows=[], explosions=[], robot_impacts=[])
        for event in events_by_tick.pop(tick, []):
            kind = event["kind"]
            if kind == "arrow_spawn":
                shot_ticks[event["track_id"]] = tick
            if kind in ("arrow_spawn", "arrow_impact"):
                truth[tick]["arrows"].append(dict(
                    uuid=event["track_id"], owner_uuid=mob.entity_uuid,
                    spawn_tick=shot_ticks[event["track_id"]], hit_robot=kind == "arrow_impact",
                    blocked_by_shield=event.get("blocked", False)))
            if kind in ("explosion", "arrow_impact", "zombie_hit"):
                blocked = event.get("blocked", False)
                truth[tick]["robot_impacts"].append(dict(
                    shield_blockable=True, shield_effective=blocked,
                    shield_raised=event.get("raised", raised or previous_raised),
                    use_ticks=event.get("use_ticks")))
                if kind == "explosion":
                    truth[tick]["explosions"].append(dict(
                        source_uuid=mob.entity_uuid, source_type=layout.target_type, robot_knockback=event["impulse"]))
                impact_type = {"explosion": "minecraft:explosion", "arrow_impact": "minecraft:arrow",
                               "zombie_hit": "minecraft:mob_attack"}[kind]
                if event["damage"] or blocked:
                    truth[tick]["robot_damage"] = [dict(
                        damage_type=impact_type, source_uuid=mob.entity_uuid, amount=event["damage"],
                        health_lost=event["damage"], blocked_amount=event.get("raw_damage", 0.) if blocked else 0.)]
        rec = driver._current_record()
        tactics = None if rec is None else rec.last_tactics
        defense = getattr(driver, "_timed_defense", None)
        destination = None if driver.reach is None else driver.reach.destination
        movement = None if not backend.applied else backend.applied[-1]
        cover_truth = {}
        if cover_scene:
            eye = (mob.position[0], mob.position[1] + 1.74, mob.position[2])
            feet = backend.state.position
            torso = (feet[0], feet[1] + backend.state.body_height * .5, feet[2])
            cover_truth = dict(exposed=mob.health > 0 and backend._unobstructed(eye, torso),
                               bow_cooldown=mob.cooldown)
            if cover_metrics:
                cover_truth.update(aggro=mob.current_target_uuid == backend.observer_uuid,
                                   mutual_sight=mob.health > 0 and backend._unobstructed(eye, backend._eye()),
                                   skeleton_sight_ticks=mob.sight_ticks, skeleton_strafe_ticks=mob.strafe_ticks)
        frames.append(dict(seq=len(frames), world_tick=tick, own=backend.state.position,
                           target=mob.position, yaw=backend.state.yaw_radians,
                           movement=None if movement is None else [movement.forward, movement.strafe, movement.sprint],
                           tactics=None if tactics is None else tactics.reason, reason=driver.report.reason,
                           danger=None if tactics is None or tactics.t_danger == float("inf") else tactics.t_danger,
                           defense=None if defense is None else [defense.release_tick, defense.end_tick, defense.block],
                           destination=None if destination is None else [destination.kind, destination.goal.region.as_tuple()],
                           raised=raised, draw_started=getattr(mob, "draw_started", None),
                           client_use_ticks=backend._item_use_ticks, server_use_ticks=backend.server_use_ticks,
                           draw_observed=(None if group != "skeletons" else
                                          backend._ranged_use_fields(mob)["using_item"]),
                           block_facing_yields=getattr(driver._hand_switch, "block_facing_yields", 0),
                           player_health=backend.health, target_health=mob.health, **cover_truth))

    worker_probe = patch.object(planner_worker, "_execute_job", measure_job) if measure and cover_metrics else None
    if worker_probe is not None:
        worker_probe.start()
    try:
        driver.start_encounter(MeleeEncounterV1(frozenset({layout.target_type}), start, 35.0), clock[0])
        record()
        for probe in range(1, 630):
            if driver.report.terminal or backend.health <= 0:
                break
            aggro.send_probe(probe, 8000 + backend.sequence * 100)
            tick = backend.movement_tick
            runtime_cost = 0
            cover_worker_cost = 0
            started = time.perf_counter_ns() if measure else 0
            driver.tick(profile, clock[0] + 3_000_000_000)
            if measure:
                frame_ms.append(max(0, time.perf_counter_ns() - started - runtime_cost) / 1e6)
                frame_cover_worker_ms.append(cover_worker_cost / 1e6)
            if backend.movement_tick == tick and not driver.report.terminal:
                backend.free_tick()
            if backend.movement_tick != tick:
                record()
    finally:
        if worker_probe is not None:
            worker_probe.stop()
        driver.close_resources_only()
        session.close()
    metrics = evaluate_frames(frames, truth_rows=truth.values(), scene=name)
    result = dict(scene=name, seed=seed, with_blocking_item=item is not None, **metrics,
                  target_dead=mob.health <= 0, end_tick=backend.movement_tick,
                  reason=driver.report.reason, events=[e for e in backend.events if e["kind"] != "body_contact"])
    if cover_scene:
        exposed = [frame for frame in frames if frame["exposed"]]
        result.update(exposed_ticks=len(exposed), exposed_cooldown_ticks=sum(
            frame["bow_cooldown"] > 0 for frame in exposed), decisions=decisions)
        if cover_metrics:
            first_hit = next((event["movement_tick"] for event in result["events"]
                              if event["kind"] == "player_hit" and event["damage"] > 0), None)
            result.update(cover_progress(frames, decisions, SKELETON_COVER_WALLS[name],
                                         first_hit_tick=first_hit))
    if measure:
        result["frame_ms"] = frame_ms
        if cover_metrics:
            result["frame_cover_worker_ms"] = frame_cover_worker_ms
    return result, frames


def _trial(case):
    name, seed, offhand, use_timing, cover_approach, part_one = case
    return run_trial(name, seed, with_blocking_item=offhand, use_timing=use_timing,
                     cover_approach=cover_approach, part_one=part_one, cover_metrics=name in SKELETON_COVER_WALLS)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scene", action="append", choices=(*SCENARIOS, *SKELETON_COVER_WALLS))
    parser.add_argument("--seed", action="append", type=int)
    parser.add_argument("--jobs", type=int, choices=range(1, 12), default=1)
    parser.add_argument("--without-offhand", action="store_true")
    parser.add_argument("--without-cover-approach", action="store_true")
    parser.add_argument("--part-one", action="store_true", help="Replay the historical T420 approach.")
    parser.add_argument("--use-timing", choices=("instant", "fabric", "fabric-old-lease"), default="instant")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args(argv)
    cases = product(args.scene or SCENARIOS, args.seed or DEFAULT_SEEDS,
                    (not args.without_offhand,), (args.use_timing,), (not args.without_cover_approach,),
                    (args.part_one,))
    if args.jobs == 1:
        results = list(map(_trial, cases))
    else:
        with ProcessPoolExecutor(max_workers=args.jobs) as workers:
            results = list(workers.map(_trial, cases))
    args.output.mkdir(parents=True, exist_ok=True)
    summaries = []
    for result, frames in results:
        summaries.append(result)
        path = args.output / f"{result['scene']}-{result['seed']}.json"
        path.write_text(json.dumps(frames, indent=2) + "\n", encoding="utf-8", newline="\n")
    (args.output / "summary.json").write_text(
        json.dumps(summaries, indent=2) + "\n", encoding="utf-8", newline="\n")
    print(f"{sum(row['target_dead'] for row in summaries)}/{len(summaries)} targets killed")


if __name__ == "__main__":
    main()
