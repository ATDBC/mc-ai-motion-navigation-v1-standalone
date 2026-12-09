"""D175 single-creeper simulations using the production attack task."""
from __future__ import annotations

import argparse
from concurrent.futures import ProcessPoolExecutor
from itertools import product
import json
import math
from pathlib import Path
import random
import time
from unittest.mock import patch
from uuid import UUID

from mc2p.contracts.behavior import BehaviorProfileV0
from mc2p.contracts.reset import ResetRequestV0
from mc2p.motion_nav.navigation_session import NavigationSession, NavigationSessionProfiles
from mc2p.runtime.player_runtime_v1 import PlayerRuntimeV1
from mc2p.skills.fixed_melee import MeleeEncounterV1
from mc2p.skills.moving_melee_driver import MovingMeleeDriver
from tests.sim.backend import Scene
from tests.sim.exploration_search_worker import DeterministicExplorationSearchWorker
from tests.sim.hostile_mobs import CREEPER_TYPE, CreeperSpawn, HostileMobBackend
from tests.sim.runner import CONFIG, InlineMotionWorker, InlinePlannerWorker, seed_memory
from tests.sim.server_aggro import ServerAggroMessageQueue
from tests.sim.two_zombie_gauge import (
    DEFAULT_SEEDS, START, STONE_SWORD_DAMAGE, STONE_SWORD_SPEED, STONE_SWORD_STACK,
)
from tests.test_player_runtime import _RecordingTrace

SCENARIOS = ("creeper_open", "creeper_wall", "creeper_late", "creeper_reentry",
             "creeper_sword", "creeper_fist")
TRACK = "blast-target"


def _setup(name, seed):
    rng = random.Random(seed)
    start = (START[0], START[1], 0.0) if name == "creeper_wall" else START
    bearing = rng.uniform(-.025, .025) + (math.pi if name == "creeper_late" else 0.)
    distance = {"creeper_wall": 3.75, "creeper_late": 2.5, "creeper_reentry": 4.0, "creeper_sword": 5.0,
                "creeper_fist": 5.0}.get(name, 8.0)
    fuse = {"creeper_late": 19, "creeper_reentry": 5}.get(name, 0)
    mob = CreeperSpawn(TRACK, (start[0] + distance * math.sin(bearing), start[1],
                               start[2] + distance * math.cos(bearing)), fuse=fuse)
    solids = {(x, 63, z): "minecraft:stone" for x in range(-24, 25) for z in range(-24, 25)}
    if name == "creeper_wall":
        solids.update({(x, y, -4): "minecraft:stone" for x in range(-4, 5) for y in range(64, 67)})
    return Scene(solids, ((-24, 24), (63, 70), (-24, 24))), start, mob


def run_creeper_trial(name: str, seed: int, *, measure=False, stationary=False, frames=None):
    scene, start, spawn = _setup(name, seed)
    clock = [100_000_000]
    aggro = ServerAggroMessageQueue()
    sword = name != "creeper_fist"
    backend = HostileMobBackend(
        clock, scene, start, mobs=(spawn,), server_aggro_queue=aggro,
        player_attack_speed=STONE_SWORD_SPEED if sword else 4.0,
        player_attack_damage=STONE_SWORD_DAMAGE if sword else 1.0,
        hotbar=(STONE_SWORD_STACK,) if sword else (), death_animation_ticks=20,
    )
    mob = backend._mobs[0]  # TEST_ORACLE, consumed only by the gauge.
    startup = clock[0]
    with patch("mc2p.runtime.intent_sources.uuid4", return_value=UUID(int=1750 + seed)):
        runtime = PlayerRuntimeV1(backend, _RecordingTrace(), lambda: clock[0])
        assert runtime.reset(ResetRequestV0(
            f"reset-d175-{name}-{seed}", backend.episode, "test", 1, 10_000_000_000,
        )).succeeded
    seed_memory(runtime, scene)
    profiles = NavigationSessionProfiles.load(CONFIG)
    session = NavigationSession(
        f"d175-{name}-{seed}", profiles, planner_worker=InlinePlannerWorker(),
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
    driver = MovingMeleeDriver(runtime, session, profiles=profiles, clock_ns=lambda: clock[0],
                               search_worker=DeterministicExplorationSearchWorker())
    runtime_cost = 0
    depth = 0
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

    first_swell = first_retreat = kill_tick = None
    reversal_count = inside_cooldown = searched = 0
    last_input_sign = 0
    last_input_tick = -100
    timed_frames = []
    encounter = MeleeEncounterV1(frozenset({CREEPER_TYPE}), start, 32.0)
    profile = BehaviorProfileV0()
    try:
        if not stationary:
            driver.start_encounter(encounter, clock[0])
        for probe in range(1, 630):
            if (not stationary and driver.report.terminal) or (stationary and mob.removed):
                break
            aggro.send_probe(probe, 8000 + backend.sequence * 100)
            old = runtime.observation
            tick = backend.movement_tick
            own, target = backend.state.position, mob.position
            cooldown = backend.player_attack_cooldown
            fuse_before = mob.fuse
            visible = next((e for e in old.perception.value.visible_entities if e.track_id == TRACK), None)
            if first_swell is None and visible is not None and visible.creeper_swell_direction == 1:
                first_swell = old.self_state.value.movement_tick_id
            count = len(backend.applied)
            if stationary:
                backend.free_tick()
            else:
                runtime_cost = 0
                started = time.perf_counter_ns() if measure else 0
                driver.tick(profile, min(startup + 32_000_000_000, clock[0] + 3_000_000_000))
                if measure:
                    timed_frames.append(max(0, time.perf_counter_ns() - started - runtime_cost) / 1e6)
                if not driver.report.terminal and old.sequence_id == runtime.observation.sequence_id:
                    backend.free_tick()
            if kill_tick is None and mob.health <= 0.0:
                kill_tick = backend.movement_tick
            if backend.movement_tick > tick and fuse_before < 30 and mob.health > 0:
                inside_cooldown += int(math.dist(own, target) < 3.0 and cooldown < 1.0)
            movement = backend.applied[-1] if count < len(backend.applied) else None
            radial_input = 0.0
            if movement is not None:
                yaw = backend.state.yaw_radians
                vx = -math.sin(yaw) * movement.forward + math.cos(yaw) * movement.strafe
                vz = math.cos(yaw) * movement.forward + math.sin(yaw) * movement.strafe
                radial_input = vx * (target[0] - own[0]) + vz * (target[2] - own[2])
                if first_swell is not None and first_retreat is None and radial_input < -1e-6:
                    first_retreat = backend.movement_tick
                if abs(radial_input) > .05:
                    sign = 1 if radial_input > 0 else -1
                    if sign != last_input_sign:
                        # Count short radial sign flips rather than the regular spaced hit/retreat cycles.
                        if tick - last_input_tick <= 3 and last_input_sign != 0:
                            reversal_count += 1
                        last_input_sign = sign
                        last_input_tick = tick
            searched += int(driver.report.reason == "searching_last_seen")
            if frames is not None:
                record = driver._current_record()
                tactics = None if record is None else record.last_tactics
                destination = None if driver.reach is None else driver.reach.destination
                frames.append(dict(
                    tick=tick, next_tick=backend.movement_tick, own=own, target=target,
                    distance=math.dist(own, target), fuse=fuse_before, cooldown=cooldown,
                    target_health=mob.health, seen_swell=None if visible is None else visible.creeper_swell_direction,
                    state=driver.report.state, reason=driver.report.reason,
                    tactics=None if tactics is None else tactics.reason,
                    destination=None if destination is None else [destination.kind, destination.goal.region.as_tuple()],
                    navigation=None if driver.reach is None else driver.reach.wait_reason,
                    movement=None if movement is None else [movement.forward, movement.strafe, movement.sprint],
                    yaw=math.degrees(backend.state.yaw_radians), radial_input=radial_input,
                ))
    finally:
        driver.close_resources_only()
        session.close()
    blasts = [event for event in backend.events if event["kind"] == "explosion"]
    unresolved = kill_tick is None and not blasts
    timed_out = unresolved and (
        not driver.report.terminal or driver.report.reason == "pursuit_deadline_exhausted"
    )
    result = {
        "scene": name, "seed": seed, "killed": kill_tick is not None,
        "exploded": bool(blasts), "timed_out": timed_out,
        "failure": driver.report.reason if unresolved and not timed_out else None,
        "health_lost": 20.0 - backend.health,
        "explosion_damage": sum(event["raw_damage"] for event in blasts),
        "kill_ticks": kill_tick, "first_swell_tick": first_swell,
        "first_retreat_tick": first_retreat,
        "swell_to_retreat_ticks": (
            None if first_retreat is None else first_retreat - first_swell
        ),
        "natural_defuses": sum(event["kind"] == "natural_defuse" for event in backend.events),
        "redundant_reversals": reversal_count, "inside_cooldown_ticks": inside_cooldown,
        "reason": driver.report.reason, "search_ticks": searched,
        "end_tick": backend.movement_tick, "target_health": mob.health,
        "events": [event for event in backend.events if event["kind"] != "body_contact"],
    }
    if measure:
        result["frame_ms"] = timed_frames
    return result


def _trial(case):
    name, seed = case
    frames = []
    row = run_creeper_trial(name, seed, frames=frames)
    if name == "creeper_late":
        row["standing_still_damage"] = run_creeper_trial(name, seed, stationary=True)["explosion_damage"]
    return row, frames


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scene", action="append", choices=SCENARIOS)
    parser.add_argument("--seed", action="append", type=int)
    parser.add_argument("--jobs", type=int, choices=range(1, 12), default=1)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args(argv)
    cases = product(args.scene or SCENARIOS, args.seed or DEFAULT_SEEDS)
    if args.jobs == 1:
        results = list(map(_trial, cases))
    else:
        with ProcessPoolExecutor(max_workers=args.jobs) as workers:
            results = list(workers.map(_trial, cases))
    args.output.mkdir(parents=True, exist_ok=True)
    rows = []
    for row, frames in results:
        rows.append(row)
        path = args.output / f"{row['scene']}-{row['seed']}.json"
        path.write_text(json.dumps(frames, indent=2) + "\n", encoding="utf-8", newline="\n")
    (args.output / "summary.json").write_text(
        json.dumps(rows, indent=2) + "\n", encoding="utf-8", newline="\n",
    )
    print(f"{sum(row['killed'] for row in rows)} kills in {len(rows)} encounters")


if __name__ == "__main__":
    main()
