"""D174 simulated two-zombie melee gauge based on HostileMobBackend.

Robot carries a stone sword (damage 5.0, attack speed 1.6) and receives server
aggro facts. Evaluates scenarios with fixed seeds (5 runs each) and computes D174 §5 metrics
independently from fixture truth geometry.
"""
from __future__ import annotations

import argparse
from dataclasses import asdict
import json
import math
from pathlib import Path
import random
import time
from unittest.mock import patch
from uuid import UUID

from mc2p.contracts.behavior import BehaviorProfileV0
from mc2p.contracts.observation_v2 import ItemStackV2
from mc2p.contracts.reset import ResetRequestV0
from mc2p.motion_nav.navigation_session import NavigationSession, NavigationSessionProfiles
from mc2p.motion_nav.world_model import Aabb
from mc2p.runtime.player_runtime_v1 import PlayerRuntimeV1
from mc2p.skills.fixed_melee import MeleeEncounterV1
from mc2p.skills.melee_strike_driver import TASK_LIMIT_NS
from mc2p.skills.moving_melee_driver import MovingMeleeDriver
from mc2p.skills.threat_assessment import load_species_profiles
from tests.sim.backend import Scene
from tests.sim.exploration_search_worker import DeterministicExplorationSearchWorker
from tests.sim.hostile_mobs import (
    HostileMobBackend, NOMINAL, ZOMBIE_SIZE, ZombieParameters, ZombieSpawn,
)
from tests.sim.runner import CONFIG, InlineMotionWorker, InlinePlannerWorker, seed_memory
from tests.sim.server_aggro import ServerAggroMessageQueue
from tests.test_player_runtime import _RecordingTrace


SCENARIOS = (
    "pair_front",
    "flank",
    "staggered",
    "corner",
    "switch_while_moving",
    "late_receipt",
    "rear_threat",
    "sweep_kill",
    "press_choice",
    "rear_known",
    "confined_mirror_left",
    "confined_mirror_right",
)
DEFAULT_SEEDS = (101, 202, 303, 404, 505)
START = (0.5, 64.0, 0.5)
MAX_TICKS = 600
STONE_SWORD_DAMAGE = 5.0
STONE_SWORD_SPEED = 1.6
STONE_SWORD_STACK = ItemStackV2(False, "minecraft:stone_sword", 1, 0, 0, False, None)


def _zombie_melee_expansion() -> float:
    for profile in load_species_profiles():
        if profile.entity_type == "minecraft:zombie":
            assert profile.melee_box_expansion_blocks is not None
            return profile.melee_box_expansion_blocks
    raise RuntimeError("missing zombie species profile")


ZOMBIE_MELEE_EXPANSION = _zombie_melee_expansion()


def _arena_scene(name: str) -> Scene:
    solids: dict[tuple[int, int, int], str] = {}
    x_lo, x_hi = -16, 16
    z_lo, z_hi = -16, 22
    for x in range(x_lo, x_hi + 1):
        for z in range(z_lo, z_hi + 1):
            solids[(x, 63, z)] = "minecraft:stone"
    if name == "corner":
        # Two 3-high walls forming an L two blocks behind/left of START=(0.5, 64, 0.5).
        for x in range(-2, 11):
            for y in (64, 65, 66):
                solids[(x, y, -2)] = "minecraft:stone"
        for z in range(-2, 11):
            for y in (64, 65, 66):
                solids[(-2, y, z)] = "minecraft:stone"
    elif name.startswith("confined_mirror_"):
        # Symmetric about x=.5, with a rear wall and a closed side of the pocket.
        side = 1 if name.endswith("_right") else -1
        for offset in range(-3, 1):
            for y in (64, 65, 66):
                solids[(side * offset, y, -1)] = "minecraft:stone"
        for z in range(-1, 2):
            for y in (64, 65, 66):
                solids[(-side, y, z)] = "minecraft:stone"
    elif name == "switch_while_moving":
        # A 3-high wall segment at x in [-6..-3], z=5 (world x in [-6, -2], z in [5, 6]).
        for x in range(-6, -2):
            for y in (64, 65, 66):
                solids[(x, y, 5)] = "minecraft:stone"
    return Scene(solids, ((x_lo, x_hi), (63, 70), (z_lo, z_hi)))


def _jitter(rng: random.Random, scale: float = 0.2) -> tuple[float, float]:
    return (rng.uniform(-scale, scale), rng.uniform(-scale, scale))


def _scenario_setup(name: str, seed: int):
    rng = random.Random(seed)
    j1x, j1z = _jitter(rng, 0.18)
    j2x, j2z = _jitter(rng, 0.18)
    start = START
    yaw = rng.uniform(-4.0, 4.0)
    nav_mode = "straight"
    delay_ticks = 0
    delayed_tracks = None
    mob_override = None
    sword_sweep = False
    death_animation_ticks = 0
    state = {"a_dispatched_tick": None}

    if name == "pair_front":
        mobs = (
            ZombieSpawn("zombie-a", (-0.5 + j1x, 64.0, 6.5 + j1z)),
            ZombieSpawn("zombie-b", (1.5 + j2x, 64.0, 6.5 + j2z)),
        )
    elif name == "flank":
        mobs = (
            ZombieSpawn("zombie-a", (-4.5 + j1x, 64.0, 0.5 + j1z)),
            ZombieSpawn("zombie-b", (5.5 + j2x, 64.0, 0.5 + j2z)),
        )
    elif name == "staggered":
        mobs = (
            ZombieSpawn("zombie-a", (0.5 + j1x, 64.0, 6.5 + j1z)),
            ZombieSpawn("zombie-b", (0.5 + j2x, 64.0, 14.5 + j2z)),
        )
    elif name == "corner":
        nav_mode = "path"
        mobs = (
            ZombieSpawn("zombie-a", (3.5 + j1x, 64.0, 6.5 + j1z)),
            ZombieSpawn("zombie-b", (6.5 + j2x, 64.0, 3.5 + j2z)),
        )
    elif name == "switch_while_moving":
        nav_mode = "path"
        mobs = (
            ZombieSpawn("zombie-a", (-1.5 + j1x * 0.25, 64.0, 6.4 + j1z * 0.25)),
            ZombieSpawn("zombie-b", (2.5 + j2x * 0.25, 64.0, 7.6 + j2z * 0.25)),
        )

        def _override(mob, tick):
            if mob.track_id == "zombie-a" and tick <= 55:
                # Walk straight behind the 3-high wall at x in [-6..-3], z=5 so A leaves sight.
                return (-4.8, 64.0, 7.2)
            return None

        mob_override = _override
    elif name == "late_receipt":
        delay_ticks = 3
        delayed_tracks = frozenset({"zombie-a"})
        mobs = (
            ZombieSpawn("zombie-a", (0.5 + j1x * 0.4, 64.0, 2.75 + j1z * 0.4)),
            ZombieSpawn("zombie-b", (1.6 + j2x * 0.4, 64.0, 4.5 + j2z * 0.4)),
        )

        def _override_late(mob, tick):
            t0 = state["a_dispatched_tick"]
            if mob.track_id == "zombie-a" and t0 is not None and tick <= t0 + 8:
                # Step away while A's hit confirmation is delayed so B becomes more urgent.
                return (-1.5, 64.0, 8.5)
            return None

        mob_override = _override_late
    elif name == "rear_threat":
        # Robot starts glancing sideways so both A (ahead-left, ~2.6b) and B (rear-right,
        # ~6.0b) enter initial sight; as soon as the robot turns to fight A, B leaves view
        # ~6 blocks behind the robot's fighting direction and approaches from the rear.
        yaw = -90.0 + rng.uniform(-2.0, 2.0)
        mobs = (
            ZombieSpawn("zombie-a", (2.0 + j1x * 0.25, 64.0, 2.6 + j1z * 0.25)),
            ZombieSpawn("zombie-b", (3.5 + j2x * 0.25, 64.0, -4.7 + j2z * 0.25)),
        )
    elif name == "sweep_kill":
        # A stands slightly closer in front; B is nearby with <= 1.0 HP so the robot's
        # full-charge ground sword hit on A sweeps B to death while A remains alive.
        sword_sweep = True
        death_animation_ticks = 20
        mobs = (
            ZombieSpawn("zombie-a", (0.25 + j1x * 0.2, 64.0, 2.8 + j1z * 0.2), initial_health=15.0),
            ZombieSpawn("zombie-b", (1.05 + j2x * 0.15, 64.0, 3.05 + j2z * 0.15), initial_health=0.32),
        )
    elif name == "press_choice":
        mobs = (
            ZombieSpawn("zombie-a", (0.5, 64.0, 3.0)),
            ZombieSpawn("zombie-b", (3.2 + j2x * 0.25, 64.0, 1.1)),
        )
    elif name == "rear_known":
        mobs = (
            ZombieSpawn("zombie-a", (0.5, 64.0, 3.1)),
            ZombieSpawn("zombie-b", (0.5, 64.0, -1.1)),
        )
    elif name.startswith("confined_mirror_"):
        side = 1 if name.endswith("_right") else -1
        start = (0.5, 64.0, 0.42)
        yaw *= side
        mobs = (
            ZombieSpawn("zombie-a", (0.5 + side * (0.24 + j1x * .25), 64.0, 2.72 + j1z * .25)),
            ZombieSpawn("zombie-b", (0.5 + side * (j2x * .25 - .2), 64.0, 3.39 + j2z * .25)),
        )
    else:
        raise ValueError(f"unknown two-zombie scenario: {name}")

    params = ZombieParameters(navigation_mode=nav_mode)
    return (
        start, yaw, mobs, params, delay_ticks, delayed_tracks,
        mob_override, state, sword_sweep, death_animation_ticks,
    )


def _can_mob_hit_player_independently(
    backend: HostileMobBackend, mob_position: tuple[float, float, float],
) -> bool:
    """Independent fixture-geometry check: vanilla attack AABB overlap + unobstructed eye ray."""
    x, y, z = mob_position
    w, h, d = ZOMBIE_SIZE
    exp = ZOMBIE_MELEE_EXPANSION
    attack_box = Aabb(
        x - w / 2.0 - exp, y, z - d / 2.0 - exp,
        x + w / 2.0 + exp, y + h, z + d / 2.0 + exp,
    )
    player_box = backend.state.body_box
    if not all(
        attack_box.as_tuple()[i] < player_box.as_tuple()[i + 3]
        and attack_box.as_tuple()[i + 3] > player_box.as_tuple()[i]
        for i in range(3)
    ):
        return False
    p = backend.state.position
    return backend._unobstructed(
        (x, y + 1.74, z),
        (p[0], p[1] + 1.62, p[2]),
    )


def _terrain_entries(scene: Scene, position: tuple[float, float, float]) -> tuple[bool, bool]:
    """Truth-only probes within .5 blocks on the four sides of the player."""
    x, y, z = position
    level = math.floor(y + 1e-5)
    sides = [
        (math.floor(x + dx), level, math.floor(z + dz))
        for dx, dz in ((.5, 0), (0, .5), (-.5, 0), (0, -.5))
    ]
    walls = [key in scene.solids for key in sides]
    corner = any(walls[i] and walls[(i + 1) % 4] for i in range(4))
    ledge = any((bx, by - 1, bz) not in scene.solids for bx, by, bz in sides)
    return corner, ledge


def _classify_target_switches(
    switches: tuple[tuple[int, str | None, str, str], ...],
    confirmed_hits: tuple[tuple[int, str], ...] = (),
) -> tuple[int, int, int]:
    """Return (pure_flip_flops, productive_alternations, switches_after_kill).

    An A->B->A non-kill alternation is a pure flip-flop only when there was no
    confirmed hit on B between the A->B switch and the B->A switch; if B took a
    confirmed hit in between, it counts as a productive alternation.
    """
    after_kill = 0
    pure_flip_flops = 0
    productive_alternations = 0
    # Track last non-kill switch (tick, from_id, to_id); reset on death/loss.
    last_non_kill: tuple[int, str, str] | None = None
    for sw_tick, src, dst, reason in switches:
        if reason == "target_dead":
            after_kill += 1
            last_non_kill = None
        elif reason in {"initial", "target_lost"}:
            last_non_kill = None
        else:
            if (last_non_kill is not None
                    and src == last_non_kill[2]
                    and dst == last_non_kill[1]):
                prev_tick = last_non_kill[0]
                hit_b_between = any(
                    htid == src and prev_tick < ht <= sw_tick
                    for ht, htid in confirmed_hits
                )
                if hit_b_between:
                    productive_alternations += 1
                else:
                    pure_flip_flops += 1
            if src is not None:
                last_non_kill = (sw_tick, src, dst)
    return pure_flip_flops, productive_alternations, after_kill


def _percentile(values: list[float], p: float) -> float:
    if not values:
        return 0.0
    s = sorted(values)
    idx = min(len(s) - 1, max(0, int(round((len(s) - 1) * p))))
    return s[idx]


def run_two_zombie_trial(
    name: str, seed: int, *, measure: bool = False, frames: list[dict] | None = None,
) -> dict:
    scene = _arena_scene(name)
    (
        start, yaw, mobs, params, delay_ticks, delayed_tracks,
        mob_override, state, sword_sweep, death_animation_ticks,
    ) = _scenario_setup(name, seed)
    clock = [100_000_000]
    aggro_queue = ServerAggroMessageQueue()
    backend = HostileMobBackend(
        clock, scene, start, yaw,
        mobs=mobs,
        parameters=params,
        server_aggro_queue=aggro_queue,
        player_attack_speed=STONE_SWORD_SPEED,
        player_attack_damage=STONE_SWORD_DAMAGE,
        hotbar=(STONE_SWORD_STACK,),
        selected_hotbar_slot=0,
        attack_confirmation_delay_ticks=delay_ticks,
        delayed_attack_tracks=delayed_tracks,
        mob_target_override=mob_override,
        sword_sweep=sword_sweep,
        death_animation_ticks=death_animation_ticks,
    )
    trace = _RecordingTrace()
    with patch("mc2p.runtime.intent_sources.uuid4", return_value=UUID(int=1740 + seed)):
        runtime = PlayerRuntimeV1(backend, trace, lambda: clock[0])
        if not runtime.reset(ResetRequestV0(
            f"reset-d174-{name}-{seed}", backend.episode, "test", 1, 10_000_000_000,
        )).succeeded:
            raise AssertionError("two-zombie gauge reset failed")
    seed_memory(runtime, scene)
    profiles = NavigationSessionProfiles.load(CONFIG)
    session = NavigationSession(
        f"d174-{name}-{seed}", profiles,
        planner_worker=InlinePlannerWorker(),
        motion_worker=InlineMotionWorker(),
        observation_adapter=runtime.navigation_observation_adapter,
        clock_ns=lambda: clock[0],
    )
    inbox = session._motion_result_inbox
    original_drain = inbox.drain_once

    def _drain(worker, sequence):
        inbox.attach_worker(worker)
        if not inbox.wait_for_receiver(timeout=10.0):
            raise AssertionError("two-zombie gauge motion inbox did not deliver")
        return original_drain(worker, sequence)

    inbox.drain_once = _drain

    driver = MovingMeleeDriver(
        runtime, session,
        profiles=profiles,
        clock_ns=lambda: clock[0],
        search_worker=DeterministicExplorationSearchWorker(),
    )
    encounter = MeleeEncounterV1(
        entity_types=frozenset({"minecraft:zombie"}),
        center=start,
        radius_blocks=32.0,
    )

    runtime_cost = [0]
    depth = [0]
    for method in ("step", "control_frame"):
        original = getattr(runtime, method)

        def _wrapped(*args, _orig=original, **kwargs):
            outermost = depth[0] == 0
            depth[0] += 1
            before = time.perf_counter_ns() if measure else 0
            try:
                return _orig(*args, **kwargs)
            finally:
                depth[0] -= 1
                if outermost and measure:
                    runtime_cost[0] += time.perf_counter_ns() - before

        setattr(runtime, method, _wrapped)

    frame_ms: list[float] = []
    frame_timing_ticks: list[int] = []
    scoring_timing_frames: list[int] = []
    confirmed_hit_events: list[tuple[int, str]] = []
    both_can_hit_ticks = 0
    kill_ticks: dict[str, int] = {}
    revision_stops = 0
    last_revision_tick = -999
    prev_reach_rev = 0
    prev_target_rev = 0
    late_receipt_credit_a = None
    late_receipt_credit_b = None
    late_receipt_checked = False
    vis_by_tick: dict[int, frozenset[str]] = {}
    b_in_view_prev = False
    b_left_view_tick: int | None = None
    b_reacquire_delays: list[int] = []
    search_last_seen_ticks = 0
    target_by_tick: dict[int, str | None] = {}
    ready_since = None
    swing_delays = []
    ready_switch_losses = 0
    reason_changes = 0
    last_destination_reason = None
    corner_backing_ticks = 0
    started = clock[0]
    forward_after_retreat = 0
    corner_entries = ledge_entries = 0
    both_in_front_ticks = both_alive_ticks = 0
    previous_terrain = _terrain_entries(scene, start)
    wasteful_reversals = 0
    direction = 0
    direction_start = start
    direction_swing_count = 0
    first_exit_side = None
    sample_context = None
    opportunistic_swings = 0
    exception = None

    def selected_identity() -> str | None:
        return driver.current_target_track_id or driver._current_identity

    sample_command = backend._sample_command

    def record_target(action):
        nonlocal sample_context, forward_after_retreat, wasteful_reversals
        nonlocal direction, direction_start, direction_swing_count
        nonlocal corner_entries, ledge_entries, previous_terrain, first_exit_side
        nonlocal both_alive_ticks, both_in_front_ticks, both_can_hit_ticks
        tick = backend.movement_tick + 1
        target_by_tick[tick] = selected_identity()
        destination = driver.reach.destination
        reason = None if destination is None else destination.reason
        position = backend.state.position
        start_yaw = backend.state.yaw_radians
        result = sample_command(action)
        sampled_tick, request, movement = backend.applied_commands[-1]
        if tick == sampled_tick:
            if reason == "tactics_retreat" and movement.forward > 0:
                forward_after_retreat += 1
            if movement.forward and movement.forward != direction:
                attacks = len(backend._submitted_attacks)
                if (direction and attacks == direction_swing_count
                        and math.hypot(position[0] - direction_start[0], position[2] - direction_start[2]) <= .25):
                    wasteful_reversals += 1
                direction, direction_start, direction_swing_count = movement.forward, position, attacks
            at = backend.state.position
            terrain = _terrain_entries(scene, at)
            corner_entries += int(terrain[0] and not previous_terrain[0])
            ledge_entries += int(terrain[1] and not previous_terrain[1])
            previous_terrain = terrain
            if all(mob.health > 0.0 for mob in backend._mobs):
                yaw = backend.state.yaw_radians
                fx, fz = -math.sin(yaw), math.cos(yaw)
                both_alive_ticks += 1
                both_in_front_ticks += int(all(
                    (mob.position[0] - at[0]) * fx + (mob.position[2] - at[2]) * fz >= 0
                    for mob in backend._mobs
                ))
                both_can_hit_ticks += int(all(
                    _can_mob_hit_player_independently(backend, mob.position) for mob in backend._mobs
                ))
                if (name.startswith("confined_mirror_") and first_exit_side is None
                        and at[2] < 2.0 and abs(at[0] - start[0]) >= .8):
                    first_exit_side = "right" if at[0] > start[0] else "left"
            if frames is not None:
                sample_context = {
                    "tick": tick, "request": request, "reach_revision": driver.reach.revision,
                    "destination": reason, "forward": movement.forward, "strafe": movement.strafe,
                    "yaw_before": math.degrees(start_yaw),
                }
        return result

    backend._sample_command = record_target

    def _visible_ids() -> frozenset[str]:
        perc = runtime.observation.perception.value
        if perc is None:
            return frozenset()
        return frozenset(e.track_id for e in perc.visible_entities)

    try:
        driver.start_encounter(encounter, clock[0])
        init_vis = _visible_ids()
        vis_by_tick[backend.movement_tick] = init_vis
        b_in_view_prev = "zombie-b" in init_vis
        for probe_sequence in range(1, MAX_TICKS + 1):
            if driver.report.terminal:
                break
            if clock[0] > started + TASK_LIMIT_NS + 2_000_000_000:
                break
            aggro_queue.send_probe(probe_sequence, 8000 + backend.sequence * 100)
            pre_tick = backend.movement_tick
            pre_position = backend.state.position
            pre_target = driver.current_target_track_id
            pre_vis = vis_by_tick.get(pre_tick, frozenset())
            cooldown = backend.player_attack_cooldown
            if cooldown >= 1.0 and ready_since is None:
                ready_since = pre_tick
            swing_count = len(backend._submitted_attacks)
            previous_mob = next((mob for mob in backend._mobs if mob.track_id == pre_target), None)
            can_swing_pre = (
                cooldown >= 1.0 and pre_target in pre_vis and backend.state.on_ground
                and previous_mob is not None and previous_mob.health > 0.0 and previous_mob.immunity == 0
                and math.dist(previous_mob.position, backend.state.position) <= 3.0
            )
            prev_hits_a = _hits_for_track(driver, "zombie-a")
            prev_hits_b = _hits_for_track(driver, "zombie-b")
            before = time.perf_counter_ns() if measure else 0
            runtime_cost[0] = 0
            old_seq = runtime.observation.sequence_id
            scored_before = getattr(driver.stand, "footwork_score_count", 0)
            try:
                driver.tick(
                    BehaviorProfileV0(),
                    min(started + TASK_LIMIT_NS, clock[0] + 3_000_000_000),
                )
            finally:
                if measure:
                    gross = time.perf_counter_ns() - before
                    frame_time = max(0, gross - runtime_cost[0]) / 1_000_000.0
                    frame_ms.append(frame_time)
                    frame_timing_ticks.append(pre_tick)
                    if scored_before != getattr(driver.stand, "footwork_score_count", 0):
                        scoring_timing_frames.append(len(frame_ms) - 1)
            if not driver.report.terminal and runtime.observation.sequence_id == old_seq:
                backend.free_tick()

            if driver.report.reason == "searching_last_seen":
                search_last_seen_ticks += 1
            tick = backend.movement_tick
            target = selected_identity()
            submitted = len(backend._submitted_attacks) > swing_count
            if submitted:
                attack = list(backend._submitted_attacks.values())[-1]
                actual_target = attack.operation.entity_ref
                opportunistic_swings += int(actual_target != target_by_tick.get(pre_tick + 1))
            else:
                actual_target = None
            if submitted and ready_since is not None:
                swing_delays.append(pre_tick - ready_since)
                ready_since = None
            applied_target = target_by_tick.get(pre_tick + 1)
            if (can_swing_pre and applied_target is not None
                    and applied_target != pre_target and not submitted):
                ready_switch_losses += 1
            destination = driver.reach.destination
            destination_reason = None if destination is None else destination.reason
            if last_destination_reason is not None and destination_reason != last_destination_reason:
                reason_changes += 1
            last_destination_reason = destination_reason
            if name == "corner" and destination_reason == "tactics_retreat" and tick > pre_tick:
                x, y, z = backend.state.position
                if (0.0 <= x + 1.0 <= 1.0 and 0.0 <= z + 1.0 <= 1.0
                        and math.floor(y) == 64 and x + z < pre_position[0] + pre_position[2] - 1e-5):
                    corner_backing_ticks += 1
            if frames is not None:
                record = driver._current_record()
                tactics = None if record is None else record.last_tactics
                focus_in_reach = any(
                    mob.track_id == target and mob.health > 0.0
                    and _can_mob_hit_player_independently(backend, mob.position)
                    for mob in backend._mobs
                )
                frames.append({
                    "tick": tick, "pre_tick": pre_tick, "observation_before": old_seq,
                    "observation_after": runtime.observation.sequence_id,
                    "target": target, "visible_before": sorted(pre_vis), "submitted": submitted,
                    "damage_taken": backend.damage_taken,
                    "mob_hits": [e["track_id"] for e in backend.events
                                 if e.get("kind") == "zombie_hit" and pre_tick < e["movement_tick"] <= tick],
                    "destination": destination_reason, "reach_reason": driver.reach.report.reason,
                    "destination_region": None if destination is None else destination.goal.region.as_tuple(),
                    "reason": driver.report.reason, "cooldown_before": cooldown,
                    "cooldown_after": backend.player_attack_cooldown,
                    "focus_in_reach": focus_in_reach,
                    "tactics": None if tactics is None else tactics.reason,
                    "t_strike": None if tactics is None else tactics.t_strike,
                    "contact": driver._last_contact_by_id.copy(),
                    "position": backend.state.position,
                    "velocity": backend.state.velocity_blocks_per_tick,
                    "mobs": [(m.track_id, m.position, m.health) for m in backend._mobs],
                    "forward": backend.applied_commands[-1][2].forward if tick > pre_tick else 0,
                    "sample": sample_context,
                    "yaw": math.degrees(backend.state.yaw_radians),
                    "strike_target": actual_target,
                })
            hits_a_now = _hits_for_track(driver, "zombie-a")
            hits_b_now = _hits_for_track(driver, "zombie-b")
            for _ in range(max(0, hits_a_now - prev_hits_a)):
                confirmed_hit_events.append((tick, "zombie-a"))
            for _ in range(max(0, hits_b_now - prev_hits_b)):
                confirmed_hit_events.append((tick, "zombie-b"))
            if (name == "late_receipt" and state["a_dispatched_tick"] is None
                    and backend._delayed_hits):
                state["a_dispatched_tick"] = tick
            if name == "late_receipt" and not late_receipt_checked and state["a_dispatched_tick"] is not None:
                if hits_a_now > prev_hits_a or hits_b_now > prev_hits_b:
                    late_receipt_credit_a = hits_a_now - prev_hits_a
                    late_receipt_credit_b = hits_b_now - prev_hits_b
                    late_receipt_checked = True

            # Record kill ticks from fixture truth.
            alive_mobs = [m for m in backend._mobs if m.health > 0.0]
            for m in backend._mobs:
                if m.health <= 0.0 and m.track_id not in kill_ticks:
                    kill_ticks[m.track_id] = tick

            vis_now = _visible_ids()
            vis_by_tick[tick] = vis_now
            b_alive = any(m.track_id == "zombie-b" and m.health > 0.0 for m in backend._mobs)
            b_in_view = "zombie-b" in vis_now
            if b_alive:
                if b_in_view_prev and not b_in_view:
                    b_left_view_tick = tick
                elif not b_in_view_prev and b_in_view and b_left_view_tick is not None:
                    b_reacquire_delays.append(tick - b_left_view_tick)
                    b_left_view_tick = None
            else:
                b_left_view_tick = None
            b_in_view_prev = b_in_view

            # Revision-caused stops: speed < 0.05 and not in strike state within 2 ticks of revision.
            reach_rev = 0 if driver.reach is None else driver.reach.revision
            target_rev = driver.report.target_revision
            if reach_rev != prev_reach_rev or target_rev != prev_target_rev:
                last_revision_tick = tick
                prev_reach_rev = reach_rev
                prev_target_rev = target_rev
            speed = math.hypot(
                backend.state.velocity_blocks_per_tick[0],
                backend.state.velocity_blocks_per_tick[2],
            )
            if (tick - last_revision_tick <= 2
                    and speed < 0.05
                    and driver.report.state != "striking"
                    and not driver.report.terminal):
                revision_stops += 1
    except Exception as exc:
        exception = f"{type(exc).__name__}: {exc}"
    finally:
        driver.close_resources_only()
        session.close()
        runtime.close()

    sorted_kills = sorted(kill_ticks.values())
    track_by_identity = {
        record.identity: record.track_id for record in driver._identities.values()
        if record.track_id is not None
    }
    switches = tuple(
        (t, track_by_identity.get(src, src), track_by_identity.get(dst, dst), why)
        for t, src, dst, why in driver.target_switches
    )
    avoidable_switches, productive_alternations, switches_after_kill = _classify_target_switches(
        switches, tuple(confirmed_hit_events),
    )
    rear_hits_taken = 0
    noncurrent_hits_taken = 0
    for ev in backend.events:
        if ev.get("kind") != "zombie_hit":
            continue
        ev_tick = int(ev["movement_tick"])
        ev_id = str(ev["track_id"])
        target = target_by_tick.get(ev_tick)
        if ev_id != track_by_identity.get(target, target):
            noncurrent_hits_taken += 1
        prev_vis = vis_by_tick.get(ev_tick - 1, vis_by_tick.get(ev_tick, frozenset()))
        if ev_id not in prev_vis:
            rear_hits_taken += 1
    both_killed = len(kill_ticks) == 2
    forward_inputs = [m.forward for _, _, m in backend.applied_commands if m.forward]
    sweep_kills = [
        ev["track_id"] for ev in backend.events
        if ev.get("kind") == "player_sweep_hit" and ev.get("health_after", 1.0) <= 0.0
    ]
    return {
        "scenario": name,
        "seed": seed,
        "exception": exception,
        "navigation_continuation_detail": driver.reach.navigation_continuation_detail,
        "forward_after_retreat_ticks": forward_after_retreat,
        "corner_entries": corner_entries,
        "ledge_entries": ledge_entries,
        "wasteful_reversals": wasteful_reversals,
        "both_alive_ticks": both_alive_ticks,
        "both_in_front_ticks": both_in_front_ticks,
        "first_exit_side": first_exit_side,
        "opportunistic_swings": opportunistic_swings,
        "frame_timing_ticks": frame_timing_ticks if measure else None,
        "scoring_timing_frames": scoring_timing_frames if measure else None,
        "state": driver.report.state,
        "reason": driver.report.reason,
        "terminal": driver.report.terminal,
        "both_killed": both_killed,
        "killed_track_ids": list(driver.killed_track_ids),
        "killed_reasons": dict(driver.killed_reasons),
        "lost_track_ids": list(driver.lost_track_ids),
        "sweep_kills": sweep_kills,
        "search_last_seen_ticks": search_last_seen_ticks,
        "post_last_kill_ticks": (
            backend.movement_tick - sorted_kills[-1] if len(sorted_kills) == 2 else None
        ),
        "first_kill_tick": sorted_kills[0] if len(sorted_kills) >= 1 else None,
        "second_kill_tick": sorted_kills[1] if len(sorted_kills) >= 2 else None,
        "elapsed_tick": backend.movement_tick,
        "damage_taken": round(backend.damage_taken, 3),
        "rear_hits_taken": rear_hits_taken,
        "noncurrent_hits_taken": noncurrent_hits_taken,
        "cooldown_ready_to_swing_ticks": swing_delays,
        "ready_swings_wasted_by_switching": ready_switch_losses,
        "forward_backward_reversals": sum(a != b for a, b in zip(forward_inputs, forward_inputs[1:])),
        "destination_reason_changes_per_10_ticks": round(
            10.0 * reason_changes / max(1, backend.movement_tick), 3,
        ),
        "corner_backing_ticks": corner_backing_ticks,
        "b_reacquire_delays": b_reacquire_delays,
        "b_reacquire_delay_mean": (
            round(sum(b_reacquire_delays) / len(b_reacquire_delays), 1)
            if b_reacquire_delays else None
        ),
        "both_can_hit_ticks": both_can_hit_ticks,
        "avoidable_switches": avoidable_switches,
        "productive_alternations": productive_alternations,
        "switches_after_kill": switches_after_kill,
        "target_switches": [list(s) for s in switches],
        "confirmed_hit_events": confirmed_hit_events,
        "revision_stops": revision_stops,
        "confirmed_hits_total": driver.report.confirmed_hits,
        "hits_zombie_a": _hits_for_track(driver, "zombie-a"),
        "hits_zombie_b": _hits_for_track(driver, "zombie-b"),
        "late_receipt_first_credit": (
            {"a": late_receipt_credit_a, "b": late_receipt_credit_b}
            if name == "late_receipt" else None
        ),
        "frame_ms": frame_ms if measure else None,
        "p50_ms": round(_percentile(frame_ms, 0.50), 4) if measure else None,
        "p95_ms": round(_percentile(frame_ms, 0.95), 4) if measure else None,
        "p99_ms": round(_percentile(frame_ms, 0.99), 4) if measure else None,
    }


def _hits_for_track(driver: MovingMeleeDriver, track_id: str) -> int:
    rec = driver._record_by_track_id(track_id)
    return 0 if rec is None else rec.confirmed_hits


def run_two_zombie_suite(
    scenarios: tuple[str, ...] = SCENARIOS,
    seeds: tuple[int, ...] = DEFAULT_SEEDS,
    *,
    measure: bool = False,
) -> dict:
    per_scene = {}
    all_frame_ms: list[float] = []
    for name in scenarios:
        runs = []
        scene_frames: list[float] = []
        for seed in seeds:
            row = run_two_zombie_trial(name, seed, measure=measure)
            if measure and row["frame_ms"]:
                scene_frames.extend(row["frame_ms"])
                all_frame_ms.extend(row["frame_ms"])
            row.pop("frame_ms", None)
            runs.append(row)
        k1 = [r["first_kill_tick"] for r in runs if r["first_kill_tick"] is not None]
        k2 = [r["second_kill_tick"] for r in runs if r["second_kill_tick"] is not None]
        all_delays = [d for r in runs for d in r["b_reacquire_delays"]]
        per_scene[name] = {
            "runs": runs,
            "both_killed_count": sum(1 for r in runs if r["both_killed"]),
            "total_runs": len(runs),
            "crashes": sum(1 for r in runs if r["exception"] is not None),
            "first_kill_mean": round(sum(k1) / len(k1), 1) if k1 else None,
            "second_kill_mean": round(sum(k2) / len(k2), 1) if k2 else None,
            "damage_mean": round(sum(r["damage_taken"] for r in runs) / len(runs), 2),
            "rear_hits_total": sum(r["rear_hits_taken"] for r in runs),
            "rear_hits_mean": round(sum(r["rear_hits_taken"] for r in runs) / len(runs), 2),
            "b_reacquire_delay_mean": (
                round(sum(all_delays) / len(all_delays), 1) if all_delays else None
            ),
            "b_reacquire_delay_max": max(all_delays) if all_delays else None,
            "both_can_hit_mean": round(sum(r["both_can_hit_ticks"] for r in runs) / len(runs), 2),
            "avoidable_switches_total": sum(r["avoidable_switches"] for r in runs),
            "productive_alternations_total": sum(r["productive_alternations"] for r in runs),
            "switches_after_kill_total": sum(r["switches_after_kill"] for r in runs),
            "revision_stops_mean": round(sum(r["revision_stops"] for r in runs) / len(runs), 2),
            "p50_ms": round(_percentile(scene_frames, 0.50), 4) if measure else None,
            "p95_ms": round(_percentile(scene_frames, 0.95), 4) if measure else None,
            "p99_ms": round(_percentile(scene_frames, 0.99), 4) if measure else None,
        }
    return {
        "scenarios": per_scene,
        "overall_timing": {
            "total_frames": len(all_frame_ms),
            "p50_ms": round(_percentile(all_frame_ms, 0.50), 4),
            "p95_ms": round(_percentile(all_frame_ms, 0.95), 4),
            "p99_ms": round(_percentile(all_frame_ms, 0.99), 4),
        } if measure else None,
    }


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scenario", action="append", choices=SCENARIOS)
    parser.add_argument("--measure", action="store_true")
    parser.add_argument("--output", type=Path)
    args = parser.parse_args(argv)
    selected = tuple(args.scenario) if args.scenario else SCENARIOS
    report = run_two_zombie_suite(selected, measure=args.measure)
    if args.output is not None:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(
            json.dumps(report, indent=2, ensure_ascii=False) + "\n",
            encoding="utf-8",
            newline="\n",
        )
    for name, s in report["scenarios"].items():
        print(
            f"{name:20s} killed={s['both_killed_count']}/{s['total_runs']} "
            f"k1={s['first_kill_mean']} k2={s['second_kill_mean']} "
            f"dmg={s['damage_mean']} rear={s['rear_hits_total']} "
            f"reacq={s['b_reacquire_delay_mean']} "
            f"both_hit={s['both_can_hit_mean']} "
            f"flip={s['avoidable_switches_total']} alt={s['productive_alternations_total']} "
            f"kill_sw={s['switches_after_kill_total']} "
            f"rev_stop={s['revision_stops_mean']} "
            f"p50/p95/p99={s['p50_ms']}/{s['p95_ms']}/{s['p99_ms']}"
        )
    if report["overall_timing"] is not None:
        print("OVERALL:", report["overall_timing"])
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
