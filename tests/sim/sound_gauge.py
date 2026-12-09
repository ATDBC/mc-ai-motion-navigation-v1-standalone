"""Opt-in D176 sound/vision comparison on the production entity drivers."""
from __future__ import annotations

import argparse
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict, replace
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
from scripts.creeper_metrics import _movement_away
from tests.sim import known_world_following as follow
from tests.sim.creeper_gauge import _setup
from tests.sim.exploration_search_worker import DeterministicExplorationSearchWorker
from tests.sim.hostile_mobs import CREEPER_TYPE, CreeperSpawn, HostileMobBackend, ZombieSpawn, _Creeper
from tests.sim.runner import CONFIG, InlineMotionWorker, InlinePlannerWorker, seed_memory
from tests.sim.server_aggro import ServerAggroMessageQueue
from tests.sim.two_zombie_gauge import (
    DEFAULT_SEEDS, STONE_SWORD_DAMAGE, STONE_SWORD_SPEED, STONE_SWORD_STACK,
)
from tests.test_player_runtime import _RecordingTrace

ROOT = Path(__file__).resolve().parents[2]
SCENES = ("creeper_pair_behind", "creeper_silent_arrival", "creeper_two_sources",
          "duel_noise", "follow_unseen", "creeper_behind_approach")
ZOMBIE = "minecraft:zombie"


def _offset(position, yaw, distance):
    x, y, z = position
    return x - math.sin(yaw) * distance, y, z + math.cos(yaw) * distance


def _fixture_sounds(profile_path, vanilla_path):
    profile = json.loads(profile_path.read_text(encoding="utf-8"))["sounds"]
    vanilla = json.loads(vanilla_path.read_text(encoding="utf-8"))
    sounds = {entry["meaning"]: (key, entry["nominal_volume"], entry["attenuation_radius"])
              for key, entry in profile.items() if entry["meaning"] in ("lava", "water", "explosion")}
    zombie = next((key, entry) for key, entry in profile.items()
                  if entry.get("species") == ZOMBIE and entry["source"]["trigger"] == "ambient")
    sounds["zombie"] = zombie[0], zombie[1]["nominal_volume"], zombie[1]["attenuation_radius"]
    cow_event = next(entry for event, entry in vanilla.items()
                     if event.split(".") == ["entity", "cow", "ambient"])
    cow_key = cow_event["subtitle"].removeprefix("subtitles.")
    assert cow_key not in profile
    sounds["cow"] = cow_key, 0.4, 16
    return sounds


class _CombatBackend(HostileMobBackend):
    def __init__(self, *args, name, sounds, **kwargs):
        super().__init__(*args, **kwargs)
        self.name = name
        self.scripted_sounds = sounds
        self.truth_ignitions = {}
        self.spawns = {}
        self.swings = 0
        self._primary_hit = None

    def _dispatch_player_attack(self, action):
        self.swings += 1
        return super()._dispatch_player_attack(action)

    def _spawn(self, track, yaw_offset, distance, fuse=0):
        position = _offset(self.state.position, self.state.yaw_radians + yaw_offset, distance)
        mob = _Creeper(track, position, fuse=fuse, swell_direction=1 if fuse else -1,
                       entity_uuid=str(UUID(int=402 + len(self._mobs))),
                       network_entity_id=len(self._mobs) + 1,
                       current_target_uuid=self.observer_uuid)
        self._mobs.append(mob)
        self.spawns[track] = self.movement_tick + 1, fuse
        if fuse:
            # B has already been swelling for ten ticks at its first sample.
            self.truth_ignitions[track] = self.movement_tick - fuse + 1

    def _advance_fuse(self, mob, position, tick, pursuing):
        previous = mob.fuse
        was_removed = mob.removed
        # In the two-source fixture A is a known potential source that stays quiet.
        quiet_source = self.name == "creeper_two_sources" and mob.track_id == "A"
        super()._advance_fuse(mob, position, tick, pursuing and not quiet_source)
        if previous == 0 and mob.fuse == 1:
            self.truth_ignitions.setdefault(mob.track_id, tick)
        if not was_removed and mob.removed:
            key, volume, radius = self.scripted_sounds["explosion"]
            self.schedule_sound(tick, key, mob.position, volume, radius)

    def advance(self, movement, look_yaw=0.0, look_pitch=0.0):
        tick = self.movement_tick + 1
        if self.name == "duel_noise" and tick % 13 == 5:
            x, y, z = self.state.position
            sources = {
                "cow": (x + 4, y, z + 1),
                "lava": (x - 5, y, z - 1),
                "water": (x + 1, y, z + 5),
                "zombie": _offset(self.state.position, self.state.yaw_radians + math.pi, 10),
            }
            for kind, source in sources.items():
                key, volume, radius = self.scripted_sounds[kind]
                self.schedule_sound(tick, key, source, volume, radius)
        if self.name in ("creeper_pair_behind", "creeper_silent_arrival") and "B" not in self.spawns:
            if self._primary_hit is None:
                self._primary_hit = next((event["movement_tick"] for event in self.events
                                          if event["kind"] == "player_hit" and event["track_id"] == "A"), None)
            # Let A's hit and any hiss reach the client before introducing B.
            if self._primary_hit is not None and tick >= self._primary_hit + 3:
                self._spawn("B", math.pi, 2.5,
                            fuse=10 if self.name == "creeper_silent_arrival" else 0)
        if self.name == "creeper_behind_approach" and "B" not in self.spawns:
            primary = self._mobs[0]
            if (primary.health == 20.0
                    and math.dist(primary.position, self.state.position) <= 5.0):
                self._spawn("B", math.pi, 2.5)
        super().advance(movement, look_yaw, look_pitch)


def _combat_trial(name, seed, sounds, measure=False, *, evidence=False):
    scene, start, primary = _setup("creeper_open", seed)
    duel = name == "duel_noise"
    if name == "creeper_two_sources":
        jitter = random.Random(seed).uniform(-.025, .025)
        spawns = (CreeperSpawn("A", _offset(start, 2 * math.pi / 3 + jitter, 5.5)),
                  CreeperSpawn("B", _offset(start, -2 * math.pi / 3 + jitter, 2.5)))
    else:
        spawns = (ZombieSpawn("A", primary.position) if duel else CreeperSpawn("A", primary.position),)
    clock = [100_000_000]
    aggro = ServerAggroMessageQueue()
    backend = _CombatBackend(
        clock, scene, start, mobs=spawns, name=name, sounds=sounds,
        server_aggro_queue=aggro, player_attack_speed=STONE_SWORD_SPEED,
        player_attack_damage=STONE_SWORD_DAMAGE, hotbar=(STONE_SWORD_STACK,),
        death_animation_ticks=20,
    )
    with patch("mc2p.runtime.intent_sources.uuid4", return_value=UUID(int=4020 + seed)):
        runtime = PlayerRuntimeV1(backend, _RecordingTrace(), lambda: clock[0])
        assert runtime.reset(ResetRequestV0(
            f"reset-d176-{name}-{seed}", backend.episode, "test", 1, 10_000_000_000,
        )).succeeded
    seed_memory(runtime, scene)
    profiles = NavigationSessionProfiles.load(CONFIG)
    session = NavigationSession(
        f"d176-{name}-{seed}", profiles, planner_worker=InlinePlannerWorker(),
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
    controller = BehaviorProfileV0()
    encounter = MeleeEncounterV1(frozenset({ZOMBIE if duel else CREEPER_TYPE}), start, 32.0)
    frames, costs = [], []
    evidence = evidence or name == "creeper_behind_approach"
    observation_ticks = {}
    retreat = kill_tick = None
    first_b_association = first_b_visual = None
    mismatches = set()
    turns_away = prior_error = 0
    deadline = clock[0] + 32_000_000_000
    try:
        driver.start_encounter(encounter, clock[0])
        for probe in range(1, 630):
            if driver.report.terminal:
                break
            aggro.send_probe(probe, 8000 + backend.sequence * 100)
            before = runtime.observation
            position = backend.state.position
            prior_yaw = backend.state.yaw_radians
            old_tick = backend.movement_tick
            old_cost = runtime.backend_elapsed_ns_total
            started = time.perf_counter_ns() if measure else 0
            driver.tick(controller, min(deadline, clock[0] + 3_000_000_000))
            if measure:
                costs.append(max(0, time.perf_counter_ns() - started
                                 - (runtime.backend_elapsed_ns_total - old_cost)) / 1e6)
            if not driver.report.terminal and before.sequence_id == runtime.observation.sequence_id:
                backend.free_tick()
            tick = backend.movement_tick
            yaw = backend.state.yaw_radians
            by_track = {mob.track_id: mob for mob in backend._mobs}
            back = by_track.get("B")
            primary = by_track["A"]
            sampled = None if tick == old_tick else backend.sampled_inputs[-1]
            if (sampled is not None and back is not None and not back.removed and back.health > 0
                    and retreat is None and backend.truth_ignitions.get("B", tick) < tick
                    and _movement_away(sampled.forward, sampled.strafe, math.degrees(yaw),
                                       tuple(a - b for a, b in zip(back.position, position)))):
                retreat = tick
            if primary.health <= 0 and kill_tick is None:
                kill_tick = tick
            if duel and primary.health > 0:
                bearing = math.atan2(position[0] - primary.position[0], primary.position[2] - position[2])
                error = abs(math.remainder(yaw - bearing, math.tau))
                old_yaw_error = abs(math.remainder(prior_yaw - bearing, math.tau))
                turns_away += prior_error <= math.pi / 6 < error and old_yaw_error <= math.pi / 6
                prior_error = error
            seen_swell = {e.track_id: e.creeper_swell_direction
                          for e in before.perception.value.visible_entities
                          if e.creeper_swell_direction is not None}
            if seen_swell.get("B") == 1 and first_b_visual is None:
                first_b_visual = before.self_state.value.movement_tick_id
            for observation in (before, runtime.observation):
                observation_ticks[observation.sequence_id] = observation.self_state.value.movement_tick_id
            observed = {}
            for fact in (() if driver._threat_snapshot is None else driver._threat_snapshot.entries):
                heard = getattr(fact, "ignition_heard_tick", None)
                if heard is None:
                    continue
                mob = next((mob for mob in by_track.values()
                            if fact.identity.endswith(mob.entity_uuid)
                            or mob.track_id in fact.visual_track_ids), None)
                if mob is not None:
                    fuse = fact.ignition_fuse_ticks
                    observed[mob.track_id] = {"heard_tick": heard, "fuse_bound": fuse}
                    if mob.track_id == "B" and fuse is not None and first_b_association is None:
                        sample_sequence = max(s.sampling_basis[0] for s in fact.sources if s.validity == "valid")
                        first_b_association = {"decision_tick": observation_ticks.get(sample_sequence),
                                               "heard_tick": heard, "fuse_bound": fuse}
                    if name == "creeper_two_sources" and mob.track_id == "A":
                        mismatches.add((mob.track_id, heard))
            frames.append(dict(
                tick=old_tick, applied_tick=tick,
                input=None if sampled is None else asdict(backend.applied[-1]),
                yaw=math.degrees(yaw), position=backend.state.position,
                creep_fuse={track: mob.fuse for track, mob in by_track.items() if not duel},
                seen_swell=seen_swell,
                heard_sounds=[asdict(sound) for sound in before.heard_sounds],
                associations=observed, target=driver.current_target_track_id,
                reason=driver.report.reason, gaze=None if driver.gaze.last_kind is None else driver.gaze.last_kind.name,
            ))
            if evidence:
                task = driver._current_record()
                destination = driver.reach.destination if driver.reach is not None else None
                frames[-1].update(
                    destination=None if destination is None else destination.kind,
                    stand=None if destination is None else destination.goal.region.as_tuple(),
                    tactic=None if task is None or task.last_tactics is None else task.last_tactics.reason,
                    blast_threat=None if task is None else getattr(task.last_tactics, "blast_threat_identity", None),
                    creeper_positions={track: mob.position for track, mob in by_track.items()},
                    cooldown=before.self_state.value.attack_cooldown,
                )
    finally:
        driver.close_resources_only()
        session.close()
    explosions = [event for event in backend.events if event["kind"] == "explosion"]
    if duel:
        summary = dict(turns_away=turns_away, swings=backend.swings,
                       hits=sum(event["kind"] == "player_hit" for event in backend.events),
                       kill_tick=kill_tick, damage_taken=backend.damage_taken)
    else:
        summary = dict(
            spawns=backend.spawns, ignition_tick=backend.truth_ignitions.get("B"),
            retreat_tick=retreat, first_visual_tick=first_b_visual,
            first_b_sound_bound=first_b_association,
            ignition_to_retreat=None if retreat is None else retreat - backend.truth_ignitions["B"],
            explosion_damage=sum(event["damage"] for event in explosions),
            outcomes={mob.track_id: "killed" if mob.health <= 0 else
                      "exploded" if mob.removed else "alive" for mob in backend._mobs},
            mismatches=sorted(mismatches),
        )
    summary.update(end_tick=backend.movement_tick, reason=driver.report.reason)
    if evidence:
        summary.update(events=backend.events, target_switches=driver.target_switches)
    if measure:
        summary["frame_ms"] = costs
    return summary, frames


def _follow_trial(seed, sounds, measure=False):
    scenario = follow.FollowScenario("follow_unseen", 2.0, move_ticks=320, final_hold_ticks=40)
    frames, looks, measurements = [], {}, []
    selection = follow.select_interaction
    side = random.Random(seed).choice((-1, 1))
    glance = None
    runtime = None

    class SoundFollowing(follow.FollowingBackend):
        schedule_sound = HostileMobBackend.schedule_sound
        _emit_sound = HostileMobBackend._emit_sound

        def __init__(self, *args, **kwargs):
            self._scheduled_sounds = {}
            self._pending_sounds = {}
            self._sounds_dropped = 0
            self._heard_at_tick = ()
            super().__init__(*args, **kwargs)

        def advance(self, movement, look_yaw=0., look_pitch=0.):
            tick = self.movement_tick + 1
            if tick % 80 == 30:
                key, volume, radius = sounds["zombie"]
                source = _offset(self.state.position, self.state.yaw_radians + side * math.pi / 2, 7)
                self.schedule_sound(tick, key, source, volume, radius)
            super().advance(movement, look_yaw, look_pitch)
            self._pending_sounds.clear()
            for sound in self._scheduled_sounds.pop(tick, ()):
                self._emit_sound(tick, *sound)
            self._heard_at_tick = tuple(self._pending_sounds.values())
            if glance is not None:
                start_tick, direction = glance
                looks.setdefault(start_tick, dict(direction=direction, first_applied=tick))["last_applied"] = tick
            frames.append(dict(tick=tick, position=self.state.position,
                               yaw=math.degrees(self.state.yaw_radians), look_yaw=look_yaw,
                               applied=asdict(movement), heard=[asdict(s) for s in self._heard_at_tick]))

        def observation(self, **kwargs):
            obs = super().observation(**kwargs)
            return replace(obs, heard_sounds=self._heard_at_tick)

    def select(*args, **kwargs):
        nonlocal runtime
        result = selection(*args, **kwargs)
        arbiter = result.skill.gaze
        runtime = result.skill.reach.runtime
        original = getattr(arbiter, "accept_sound", None)
        if original is not None:
            def accept(choice, observation):
                nonlocal glance
                original(choice, observation)
                if choice.sound_cue is not None:
                    glance = arbiter._sound_look.started_tick, choice.sound_cue.direction
            arbiter.accept_sound = accept
        return result

    def after_tick(_tick):
        nonlocal glance
        glance = None

    def start(tick):
        measurements.append([time.perf_counter_ns(), runtime.backend_elapsed_ns_total])

    def finish(tick, deadline, now):
        started, prior_backend_ns = measurements[-1]
        backend_ns = runtime.backend_elapsed_ns_total - prior_backend_ns
        measurements[-1] = max(0, time.perf_counter_ns() - started - backend_ns) / 1e6

    with patch.object(follow, "FollowingBackend", SoundFollowing), patch.object(follow, "select_interaction", select):
        result = follow.run_scenario_with_trace(
            scenario, _RecordingTrace(), after_tick=after_tick,
            control_path_started=start if measure else None,
            control_path_finished=finish if measure else None,
        )
    stops = 0
    was_moving = False
    for frame in frames:
        movement = frame["applied"]
        moving = bool(movement["forward"] or movement["strafe"])
        stops += was_moving and not moving
        was_moving = moving
    summary = dict(looks=[dict(look, duration=look["last_applied"] - look["first_applied"] + 1)
                          for look in looks.values()],
                   end_tick=frames[-1]["tick"], stops=stops, passed=result["passed"])
    if measure:
        summary["frame_ms"] = measurements
    return summary, frames


def _trial(case):
    name, seed, profile, vanilla, measure, evidence = case
    sounds = _fixture_sounds(profile, vanilla)
    summary, frames = (_follow_trial(seed, sounds, measure) if name == "follow_unseen"
                       else _combat_trial(name, seed, sounds, measure, evidence=evidence and name != "duel_noise"))
    return dict(scene=name, seed=seed, **summary), frames


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scene", action="append", choices=SCENES)
    parser.add_argument("--seed", action="append", type=int)
    parser.add_argument("--jobs", type=int, choices=range(1, 12), default=1)
    parser.add_argument("--profile", type=Path, default=ROOT / "config/perception/sounds-v1.json")
    parser.add_argument("--vanilla-sounds", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--measure", action="store_true")
    parser.add_argument("--evidence", action="store_true", help="include creeper truth events and stand decisions")
    args = parser.parse_args(argv)
    if args.measure and args.jobs != 1:
        parser.error("timing requires a single process")
    cases = product(args.scene or SCENES, args.seed or DEFAULT_SEEDS,
                    [args.profile], [args.vanilla_sounds], [args.measure], [args.evidence])
    if args.jobs == 1:
        results = list(map(_trial, cases))
    else:
        with ProcessPoolExecutor(max_workers=args.jobs) as workers:
            results = list(workers.map(_trial, cases))
    args.output.mkdir(parents=True, exist_ok=True)
    summaries = []
    for summary, frames in results:
        summaries.append(summary)
        path = args.output / f"{summary['scene']}-{summary['seed']}.json"
        path.write_text(json.dumps(frames, separators=(",", ":")) + "\n", encoding="utf-8", newline="\n")
    (args.output / "summary.json").write_text(
        json.dumps(summaries, indent=2) + "\n", encoding="utf-8", newline="\n",
    )


if __name__ == "__main__":
    main()
