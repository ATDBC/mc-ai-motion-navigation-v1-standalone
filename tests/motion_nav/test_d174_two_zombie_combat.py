"""D174 stage-1 tests: encounter contract, per-identity threat/facts, tactics, switch boundary, completion, and per-target cap."""
from __future__ import annotations

from dataclasses import replace
import math
from pathlib import Path
import unittest
from unittest.mock import patch
from uuid import UUID

from mc2p.contracts.behavior import BehaviorProfileV0
from mc2p.contracts.common import ContractViolation
from mc2p.contracts.observation import Vec3V0
from mc2p.contracts.observation_v2 import ItemStackV2, ObservationGroupV2
from mc2p.contracts.reset import ResetRequestV0
from mc2p.motion_nav import hand
from mc2p.motion_nav.navigation_session import NavigationSession, NavigationSessionProfiles
from mc2p.runtime.player_runtime_v1 import PlayerRuntimeV1
from mc2p.skills import combat_tactics
from mc2p.skills.combat_tactics import (
    INTENT_RETREAT,
    SWITCH_MARGIN_TICKS,
    TargetChoiceCandidate,
    choose_target,
    decide_tactics,
    is_finishable_in_one_hit,
    species_profile_for,
)
from mc2p.skills.fixed_melee import CombatTargetV1, MeleeEncounterV1
from mc2p.skills.moving_melee_driver import (
    LOST_TARGET_SEARCH_NS,
    MAX_CONFIRMED_STRIKES,
    MovingMeleeDriver,
)
from mc2p.skills.target_track import GroundStatus, TargetEstimate
from mc2p.skills.threat_facts import ThreatFacts
from mc2p.skills.threat_reaction import (
    REACTION_HORIZON_TICKS,
    ReactionBody,
    evaluate_earliest_attack,
    evaluate_earliest_attacks_by_identity,
    prepare_attack_evaluation,
)
from tests.follow_v3_fixtures import follow_snapshot
from tests.server_aggro_fixtures import entity_fact, with_aggro
from tests.sim import two_zombie_gauge as tzg
from tests.sim.backend import Scene
from tests.sim.exploration_search_worker import DeterministicExplorationSearchWorker
from tests.sim.hostile_mobs import HostileMobBackend, ZombieParameters, ZombieSpawn
from tests.sim.runner import CONFIG, InlineMotionWorker, InlinePlannerWorker, seed_memory
from tests.sim.server_aggro import ServerAggroMessageQueue
from tests.test_player_runtime import _RecordingTrace
from tests.test_threat_assessment import zombie


def _stone_sword() -> hand.WeaponProfile:
    return hand.default_weapon_profiles().profile_for("minecraft:stone_sword")


def _zombie_species():
    profile = species_profile_for("minecraft:zombie")
    assert profile is not None
    return profile


def _build_encounter_harness(
    mobs: tuple[ZombieSpawn, ...],
    *,
    damage: float = 5.0,
    speed: float = 1.6,
    delay_ticks: int = 0,
    delayed_tracks: frozenset[str] | None = None,
    server_aggro_queue=None,
    hotbar=(ItemStackV2(False, "minecraft:stone_sword", 1, 0, 0, False, None),),
    yaw: float = 0.0,
    pitch: float = 0.0,
    seed: int = 1,
):
    solids = {(x, 63, z): "minecraft:stone" for x in range(-14, 15) for z in range(-14, 18)}
    scene = Scene(solids, ((-14, 14), (63, 70), (-14, 17)))
    start = (0.5, 64.0, 0.5)
    clock = [100_000_000]
    backend = HostileMobBackend(
        clock, scene, start, yaw,
        mobs=mobs,
        parameters=ZombieParameters(),
        player_attack_speed=speed,
        player_attack_damage=damage,
        hotbar=hotbar,
        selected_hotbar_slot=0,
        attack_confirmation_delay_ticks=delay_ticks,
        delayed_attack_tracks=delayed_tracks,
        server_aggro_queue=server_aggro_queue,
    )
    backend.state = replace(backend.state, pitch_radians=math.radians(pitch))
    trace = _RecordingTrace()
    with patch("mc2p.runtime.intent_sources.uuid4", return_value=UUID(int=2000 + seed)):
        runtime = PlayerRuntimeV1(backend, trace, lambda: clock[0])
        assert runtime.reset(ResetRequestV0(
            f"reset-d174-unit-{seed}", backend.episode, "test", 1, 10_000_000_000,
        )).succeeded
    seed_memory(runtime, scene)
    profiles = NavigationSessionProfiles.load(CONFIG)
    session = NavigationSession(
        f"d174-unit-{seed}", profiles,
        planner_worker=InlinePlannerWorker(),
        motion_worker=InlineMotionWorker(),
        observation_adapter=runtime.navigation_observation_adapter,
        clock_ns=lambda: clock[0],
    )
    driver = MovingMeleeDriver(
        runtime, session,
        profiles=profiles,
        clock_ns=lambda: clock[0],
        search_worker=DeterministicExplorationSearchWorker(),
    )
    return clock, backend, runtime, session, driver, start


class EncounterContractTests(unittest.TestCase):
    def test_melee_encounter_validation(self):
        enc = MeleeEncounterV1(frozenset({"minecraft:zombie"}), (0.5, 64.0, 0.5), 16.0)
        self.assertTrue(enc.contains_position((5.5, 64.0, 0.5)))
        self.assertFalse(enc.contains_position((25.0, 64.0, 0.5)))
        evade = MeleeEncounterV1(frozenset(), (0.0, 64.0, 0.0), 10.0)
        self.assertEqual(frozenset(), evade.entity_types)
        self.assertIsNone(evade.threat_entity_types)
        self.assertEqual(6.0, evade.reserve_health)
        with self.assertRaises(ContractViolation):
            MeleeEncounterV1({"minecraft:zombie"}, (0.0, 64.0, 0.0), 10.0)  # type: ignore[arg-type]
        with self.assertRaises(ContractViolation):
            MeleeEncounterV1(frozenset({"minecraft:zombie"}), (0.0, 64.0), 10.0)  # type: ignore[arg-type]
        with self.assertRaises(ContractViolation):
            MeleeEncounterV1(frozenset({"minecraft:zombie"}), (0.0, 64.0, 0.0), 0.0)


class PerIdentityThreatReactionTests(unittest.TestCase):
    def test_evaluate_earliest_attacks_by_identity_separates_both_zombies(self):
        obs = follow_snapshot(
            sequence=0,
            position=(0.5, 64.0, 0.5),
            entities=[
                zombie(ref="za", relative=(0.0, 0.0, 2.5)),
                zombie(ref="zb", relative=(0.0, 0.0, 5.0)),
                zombie(ref="zc", relative=(0.0, 0.0, 14.0)),
            ],
            self_changes={"velocity": dict(x=0.0, y=0.0, z=0.0)},
        )
        facts = ThreatFacts()
        facts.update(obs, now_ns=obs.received_at_monotonic_ns)
        snap = facts.snapshot(obs.received_at_monotonic_ns)
        body = ReactionBody(position=(0.5, 64.0, 0.5), velocity=(0.0, 0.0, 0.0), candidate_speed_upper=None, on_ground=True)
        prepared = prepare_attack_evaluation(snap, body)
        traj = ((0, (0.5, 64.0, 0.5)), (REACTION_HORIZON_TICKS, (0.5, 64.0, 0.5)))
        by_id = evaluate_earliest_attacks_by_identity(prepared, trajectory=traj)
        self.assertIsInstance(by_id["visual:za"], int)
        self.assertIsInstance(by_id["visual:zb"], int)
        self.assertLess(by_id["visual:za"], by_id["visual:zb"])
        self.assertIsNone(by_id["visual:zc"])
        self.assertEqual(evaluate_earliest_attack(prepared, trajectory=traj), by_id["visual:za"])


class TargetChoiceRuleTests(unittest.TestCase):
    def test_initial_picks_smallest_urgency_and_tiebreaks_by_distance(self):
        sword = _stone_sword()
        sp = _zombie_species()
        c_far = TargetChoiceCandidate("id-far", "zf", 20.0, 6.0, False, 0, sp)
        c_near = TargetChoiceCandidate("id-near", "zn", 8.0, 2.5, True, 0, sp)
        d = choose_target(candidates=(c_far, c_near), current_identity=None, weapon=sword)
        self.assertEqual((d.identity, d.track_id, d.switched, d.reason), ("id-near", "zn", True, "initial"))

        # Tie on urgency (including inf): pick nearer.
        t1 = TargetChoiceCandidate("id-1", "z1", math.inf, 9.0, False, 0, sp)
        t2 = TargetChoiceCandidate("id-2", "z2", math.inf, 7.0, False, 0, sp)
        d2 = choose_target(
            candidates=(t1, t2), current_identity=None, weapon=sword, no_current_reason="target_dead",
        )
        self.assertEqual((d2.identity, d2.reason), ("id-2", "target_dead"))

    def test_keep_default_and_more_urgent_margin_boundary(self):
        sword = _stone_sword()
        sp = _zombie_species()
        cur = TargetChoiceCandidate("a", "za", 20.0, 3.8, False, 0, sp)
        # Exactly at margin (10 + 10 == 20): must KEEP.
        at_margin = TargetChoiceCandidate(
            "b", "zb", 20.0 - SWITCH_MARGIN_TICKS, 2.5, True, 0, sp, earliest_strike_ticks=0,
        )
        d_keep = choose_target(candidates=(cur, at_margin), current_identity="a", weapon=sword)
        self.assertEqual((d_keep.identity, d_keep.switched, d_keep.reason), ("a", False, "keep"))

        # Strictly better than margin (9 + 10 < 20) and current not hittable: SWITCH more_urgent.
        better = replace(at_margin, contact_ticks=20.0 - SWITCH_MARGIN_TICKS - 1.0, distance_blocks=2.4)
        d_sw = choose_target(candidates=(cur, better), current_identity="a", weapon=sword)
        self.assertEqual((d_sw.identity, d_sw.switched, d_sw.reason), ("b", True, "more_urgent"))

        # If current IS hittable right now: NEVER switch even if other is much more urgent.
        cur_hit = replace(cur, hittable_now=True, distance_blocks=2.8)
        d_stay = choose_target(candidates=(cur_hit, better), current_identity="a", weapon=sword)
        self.assertEqual((d_stay.identity, d_stay.switched, d_stay.reason), ("a", False, "keep"))

    def test_finishable_rule_and_hit_estimate(self):
        sword = _stone_sword()  # 5.0 damage vs zombie 20.0 max HP
        sp = _zombie_species()
        self.assertFalse(is_finishable_in_one_hit(2, sp, sword))
        self.assertTrue(is_finishable_in_one_hit(3, sp, sword))

        cur = TargetChoiceCandidate("a", "za", 12.0, 3.5, False, 0, sp)
        other_2hits = TargetChoiceCandidate("b", "zb", 10.0, 2.5, True, 2, sp)
        self.assertEqual(
            choose_target(candidates=(cur, other_2hits), current_identity="a", weapon=sword).reason,
            "keep",
        )
        other_3hits = TargetChoiceCandidate("b", "zb", 10.0, 2.5, True, 3, sp)
        d_fin = choose_target(candidates=(cur, other_3hits), current_identity="a", weapon=sword)
        self.assertEqual((d_fin.identity, d_fin.switched, d_fin.reason), ("b", True, "finishable"))

        # Current hittable blocks finishable switch.
        cur_hit = replace(cur, hittable_now=True)
        d_stay = choose_target(candidates=(cur_hit, other_3hits), current_identity="a", weapon=sword)
        self.assertEqual((d_stay.identity, d_stay.reason), ("a", "keep"))

    def test_symmetric_zombies_keep_either_focus(self):
        # Both approach from opposite sides at the same distance and contact time.
        left = TargetChoiceCandidate(
            "left", "zl", 12.0, 3.5, False, 0, _zombie_species(), earliest_strike_ticks=3,
        )
        right = replace(left, identity="right", track_id="zr")
        for focus in (left, right):
            choice = choose_target(
                candidates=(left, right), current_identity=focus.identity, weapon=_stone_sword(),
            )
            self.assertEqual((choice.identity, choice.switched, choice.reason),
                             (focus.identity, False, "keep"))

    def test_ranged_urgency_requires_striking_before_contact_and_is_stable_after_switch(self):
        weapon = _stone_sword()
        current = TargetChoiceCandidate(
            "a", "za", 25.0, 4., False, 0, _zombie_species(), earliest_strike_ticks=5,
        )
        incoming = replace(
            current, identity="b", track_id="zb", contact_ticks=5.,
            species=species_profile_for("minecraft:skeleton"),
        )
        for strike_ticks in (5, 6, math.inf):
            choice = choose_target(
                candidates=(current, replace(incoming, earliest_strike_ticks=strike_ticks)),
                current_identity=current.identity, weapon=weapon,
            )
            self.assertEqual((choice.identity, choice.reason), ("a", "keep"))
        candidates = (current, replace(incoming, earliest_strike_ticks=4))
        choice = choose_target(candidates=candidates, current_identity=current.identity, weapon=weapon)
        self.assertEqual((choice.identity, choice.reason), ("b", "more_urgent"))
        repeated = choose_target(candidates=candidates, current_identity=choice.identity, weapon=weapon)
        self.assertEqual((repeated.identity, repeated.reason), ("b", "keep"))

    def test_urgency_can_switch_before_own_strike_is_ready_for_other_engagements(self):
        weapon = _stone_sword()
        current = TargetChoiceCandidate("a", "za", 16.0, 3.5, False, 0, _zombie_species())
        melee = TargetChoiceCandidate(
            "b", "zb", 4.0, 1.9, True, 0, _zombie_species(), earliest_strike_ticks=9,
        )
        explosive_profile = species_profile_for("minecraft:creeper")
        assert explosive_profile is not None
        self.assertEqual(explosive_profile.engagement, "hit_and_retreat")
        hit_and_retreat = replace(
            melee, contact_ticks=5.0, distance_blocks=3.6, hittable_now=False, earliest_strike_ticks=12,
            species=explosive_profile,
        )
        for incoming in (melee, hit_and_retreat, replace(melee, species=None)):
            with self.subTest(engagement=None if incoming.species is None else incoming.species.engagement):
                candidates = (current, incoming)
                choice = choose_target(candidates=candidates, current_identity=current.identity, weapon=weapon)
                self.assertEqual((choice.identity, choice.switched, choice.reason), ("b", True, "more_urgent"))
                repeated = choose_target(candidates=candidates, current_identity=choice.identity, weapon=weapon)
                self.assertEqual((repeated.identity, repeated.switched, repeated.reason), ("b", False, "keep"))

    def test_switch_classification_separates_flip_flop_from_productive_alternation(self):
        switches = (
            (1, None, "zombie-a", "initial"),
            (18, "zombie-a", "zombie-b", "more_urgent"),
            (44, "zombie-b", "zombie-a", "more_urgent"),
            (50, "zombie-a", "zombie-b", "more_urgent"),
            (96, "zombie-b", "zombie-a", "target_dead"),
        )
        # Hit on zombie-b at t=30 makes 18->44 a productive alternation;
        # no hit on zombie-a between 44 and 50 makes 44->50 a pure flip-flop;
        # target_dead at t=96 is counted separately.
        flip_flops, productive, after_kill = tzg._classify_target_switches(
            switches,
            confirmed_hits=((12, "zombie-a"), (30, "zombie-b")),
        )
        self.assertEqual((flip_flops, productive, after_kill), (1, 1, 1))

    def test_multi_threat_danger_triggers_retreat_without_forward_extrapolation(self):
        sword = _stone_sword()
        sp = _zombie_species()
        # Current target knocked back (moving away +Z), second zombie 3 ticks from hitting us.
        est = TargetEstimate(
            position=Vec3V0(0.5, 64.0, 4.0),
            source="vision",
            visible=True,
            ground_y=64.0,
            ground_status=GroundStatus.AIRBORNE,
            still=False,
            velocity_blocks_per_tick=(0.0, 0.25),
            sample_movement_tick=15,
            observation_sequence_id=15,
            height_blocks=1.95,
            last_seen_position=Vec3V0(0.5, 64.0, 4.0),
            last_seen_ground_y=64.0,
            last_seen_direction=(0.0, 1.0),
            last_seen_at_ns=100,
            ground_fallbacks=0,
        )
        dec = decide_tactics(
            estimate=est,
            own_position=Vec3V0(0.5, 64.0, 0.5),
            species=sp,
            weapon=sword,
            attack_cooldown=0.2,
            target_hurt_ticks=6,
            ticks_since_last_hit=4,
            hit_caused_airborne=True,
            other_danger_ticks=(3.0,),
        )
        self.assertEqual(dec.intent, INTENT_RETREAT)
        self.assertEqual(dec.t_danger, 3.0)
        self.assertLessEqual(dec.retreat_anchor_offset[1], 0.0)
        for variant in (
            replace(est, visible=False),
            replace(est, ground_status=GroundStatus.STANDING),
        ):
            with self.subTest(visible=variant.visible):
                result = decide_tactics(
                    estimate=variant,
                    own_position=Vec3V0(0.5, 64.0, 0.5),
                    species=sp, weapon=sword, attack_cooldown=0.2, target_hurt_ticks=6,
                    other_danger_ticks=(3.0,),
                )
                self.assertEqual(result.reason, "retreat_danger_before_strike")


class DriverEncounterIntegrationTests(unittest.TestCase):
    def test_opportunistic_swing_keeps_the_focus_and_credits_the_other_target(self):
        clock, backend, runtime, session, driver, start = _build_encounter_harness(
            (ZombieSpawn("zombie-a", (1.95, 64.0, 2.15)),
             ZombieSpawn("zombie-b", (0.5, 64.0, 3.02))),
            delay_ticks=2, delayed_tracks=frozenset({"zombie-b"}), pitch=12.0,
        )
        self.addCleanup(runtime.close)
        self.addCleanup(session.close)
        self.addCleanup(driver.close_resources_only)
        driver.start_encounter(MeleeEncounterV1(frozenset({"minecraft:zombie"}), start, 24.0), clock[0])
        self.assertEqual(driver.current_target_track_id, "zombie-a")
        other = driver._record_by_track_id("zombie-b")
        with patch.object(driver, "_compute_contact_estimates", return_value={other.identity: 100}) as contact:
            self.assertIsNone(driver._opportunistic_target(runtime.observation))
            contact.assert_called_once()
        for _ in range(12):
            sequence = runtime.observation.sequence_id
            driver.tick(BehaviorProfileV0(), clock[0] + 3_000_000_000)
            self.assertEqual(driver.current_target_track_id, "zombie-a")
            if driver._record_by_track_id("zombie-b").confirmed_hits:
                break
            if runtime.observation.sequence_id == sequence:
                backend.free_tick()
        first = next(iter(backend._submitted_attacks.values()))
        self.assertEqual(first.operation.entity_ref, "zombie-b")
        self.assertEqual(driver._record_by_track_id("zombie-b").confirmed_hits, 1)
        self.assertEqual(driver._record_by_track_id("zombie-a").confirmed_hits, 0)

    def test_per_identity_engagement_and_aggro_only_forbids_swing(self):
        queue = ServerAggroMessageQueue()
        clock, backend, runtime, session, driver, start = _build_encounter_harness(
            (
                ZombieSpawn("zombie-a", (0.5, 64.0, 2.7), aggro=True),
                # B behind robot (out of FOV), only visible via server_aggro initially.
                ZombieSpawn("zombie-b", (0.5, 64.0, -5.0), aggro=True),
                # C visible in front, further away (not struck).
                ZombieSpawn("zombie-c", (2.5, 64.0, 6.5), aggro=False),
            ),
            server_aggro_queue=queue,
            seed=11,
        )
        try:
            queue.send_probe(1, 8000)
            backend.sample_server_aggro()
            driver.start_encounter(
                MeleeEncounterV1(frozenset({"minecraft:zombie"}), start, 24.0), clock[0],
            )
            # Tick until A has at least 1 confirmed hit while B stays behind robot (out of sight).
            for _ in range(30):
                if driver.report.terminal:
                    break
                seq = runtime.observation.sequence_id
                driver.tick(BehaviorProfileV0(), clock[0] + 3_000_000_000)
                if not driver.report.terminal and runtime.observation.sequence_id == seq:
                    backend.free_tick()
                rec_a = driver._record_by_track_id("zombie-a")
                if rec_a is not None and rec_a.confirmed_hits >= 1:
                    break
            rec_a = driver._record_by_track_id("zombie-a")
            rec_c = driver._record_by_track_id("zombie-c")
            self.assertIsNotNone(rec_a)
            self.assertIsNotNone(rec_c)
            self.assertGreaterEqual(rec_a.confirmed_hits, 1)
            self.assertTrue(rec_a.engagement is not None and rec_a.engagement.engagement_granted)
            # Hitting A grants nothing for C (visible) or B (aggro-only).
            self.assertTrue(rec_c.engagement is not None and not rec_c.engagement.engagement_granted)
            self.assertEqual(len(driver._identities), 3)
            aggro_only = [
                rec for rec in driver._identities.values()
                if rec is not rec_a and rec is not rec_c
            ]
            self.assertEqual(len(aggro_only), 1)
            self.assertIsNone(aggro_only[0].fact)
            if aggro_only[0].engagement is not None:
                self.assertFalse(aggro_only[0].engagement.engagement_granted)
        finally:
            driver.close_resources_only()
            session.close()
            runtime.close()

    def test_visual_to_server_identity_linking_preserves_single_zombie(self):
        queue = ServerAggroMessageQueue()
        clock, backend, runtime, session, driver, start = _build_encounter_harness(
            (ZombieSpawn("zombie-a", (0.5, 64.0, 2.7), aggro=True),),
            server_aggro_queue=queue,
            seed=12,
        )
        try:
            # Start visually first (no probe yet -> server_aggro unavailable -> visual:zombie-a).
            driver.start_encounter(
                MeleeEncounterV1(frozenset({"minecraft:zombie"}), start, 24.0), clock[0],
            )
            self.assertEqual(driver.current_target_track_id, "zombie-a")
            self.assertEqual(list(driver._identities), ["visual:zombie-a"])
            switches_before = driver.target_switches
            # Now enable server_aggro linking visual:zombie-a -> server:...
            queue.send_probe(1, 8000)
            backend.sample_server_aggro()
            for _ in range(15):
                if driver.report.terminal:
                    break
                seq = runtime.observation.sequence_id
                driver.tick(BehaviorProfileV0(), clock[0] + 3_000_000_000)
                if not driver.report.terminal and runtime.observation.sequence_id == seq:
                    backend.free_tick()
                if any(k.startswith("server:") for k in driver._identities):
                    break
            self.assertEqual(len(driver._identities), 1)
            self.assertTrue(next(iter(driver._identities)).startswith("server:"))
            # Identity promotion must NOT record a target switch.
            self.assertEqual(driver.target_switches, switches_before)
        finally:
            driver.close_resources_only()
            session.close()
            runtime.close()

    def test_replace_target_allows_different_track_id_without_resetting_state(self):
        clock, backend, runtime, session, driver, start = _build_encounter_harness(
            (
                ZombieSpawn("zombie-a", (0.5, 64.0, 4.5), aggro=False),
                ZombieSpawn("zombie-b", (1.5, 64.0, 4.5), aggro=False),
            ),
            seed=13,
        )
        try:
            t1 = CombatTargetV1("task-1", "goal-1", 1, backend.episode, "zombie-a")
            driver.start(t1, clock[0])
            self.assertEqual(driver.current_target_track_id, "zombie-a")
            t2 = CombatTargetV1("task-1", "goal-1", 2, backend.episode, "zombie-b")
            driver.replace_target(t2, clock[0])
            self.assertEqual(driver.current_target_track_id, "zombie-b")
            self.assertEqual(driver.report.target_revision, 2)
        finally:
            driver.close_resources_only()
            session.close()
            runtime.close()

    def test_per_target_max_confirmed_strikes_cap(self):
        # Unarmed (1.0 damage): 20 HP zombie exceeds MAX_CONFIRMED_STRIKES=16 -> strike_limit_exhausted.
        clock, backend, runtime, session, driver, start = _build_encounter_harness(
            (ZombieSpawn("zombie-a", (0.5, 64.0, 2.7), aggro=True),),
            damage=1.0,
            speed=4.0,
            hotbar=(ItemStackV2(True, None, 0, 0, 0, False, None),),
            seed=14,
        )
        try:
            driver.start_encounter(
                MeleeEncounterV1(frozenset({"minecraft:zombie"}), start, 24.0), clock[0],
            )
            for _ in range(400):
                if driver.report.terminal:
                    break
                seq = runtime.observation.sequence_id
                driver.tick(BehaviorProfileV0(), clock[0] + 3_000_000_000)
                if not driver.report.terminal and runtime.observation.sequence_id == seq:
                    backend.free_tick()
            self.assertTrue(driver.report.terminal)
            self.assertEqual(driver.report.state, "failed")
            self.assertEqual(driver.report.reason, "strike_limit_exhausted")
            rec = driver._record_by_track_id("zombie-a")
            self.assertIsNotNone(rec)
            self.assertEqual(rec.confirmed_hits, MAX_CONFIRMED_STRIKES + 1)
        finally:
            driver.close_resources_only()
            session.close()
            runtime.close()

        # Two zombies needing 10 hits each (2.0 damage each -> 20 total > 16, but 10 <= 16 per target):
        # MUST succeed!
        clock2, backend2, runtime2, session2, driver2, start2 = _build_encounter_harness(
            (
                ZombieSpawn("zombie-a", (0.5, 64.0, 2.7), aggro=True),
                ZombieSpawn("zombie-b", (0.5, 64.0, 12.5), aggro=True),
            ),
            damage=2.0,
            speed=4.0,
            hotbar=(ItemStackV2(True, None, 0, 0, 0, False, None),),
            seed=15,
        )
        try:
            driver2.start_encounter(
                MeleeEncounterV1(frozenset({"minecraft:zombie"}), start2, 24.0), clock2[0],
            )
            for _ in range(550):
                if driver2.report.terminal:
                    break
                seq = runtime2.observation.sequence_id
                driver2.tick(BehaviorProfileV0(), clock2[0] + 3_000_000_000)
                if not driver2.report.terminal and runtime2.observation.sequence_id == seq:
                    backend2.free_tick()
            self.assertTrue(driver2.report.terminal)
            self.assertEqual(driver2.report.state, "complete")
            self.assertEqual(driver2.report.reason, "encounter_complete")
            self.assertEqual(set(driver2.killed_track_ids), {"zombie-a", "zombie-b"})
            self.assertGreater(driver2.report.confirmed_hits, MAX_CONFIRMED_STRIKES)
        finally:
            driver2.close_resources_only()
            session2.close()
            runtime2.close()

    def test_completion_when_all_lost_and_when_one_killed_one_lost(self):
        # Case 1: Only target disappears -> runs search, then fails with encounter_targets_lost.
        clock, backend, runtime, session, driver, start = _build_encounter_harness(
            (ZombieSpawn("zombie-a", (0.5, 64.0, 5.5), aggro=False),),
            seed=16,
        )
        try:
            driver.start_encounter(
                MeleeEncounterV1(frozenset({"minecraft:zombie"}), start, 24.0), clock[0],
            )
            # Tick twice so zombie-a is seen and tracked, then unload zombie-a.
            for _ in range(2):
                driver.tick(BehaviorProfileV0(), clock[0] + 3_000_000_000)
            backend.client_unloaded_mobs.add("zombie-a")
            for _ in range(300):
                if driver.report.terminal:
                    break
                seq = runtime.observation.sequence_id
                driver.tick(BehaviorProfileV0(), clock[0] + 3_000_000_000)
                if not driver.report.terminal and runtime.observation.sequence_id == seq:
                    backend.free_tick()
            self.assertTrue(driver.report.terminal)
            self.assertEqual(driver.report.state, "failed")
            self.assertEqual(driver.report.reason, "encounter_targets_lost")
            self.assertEqual(driver.lost_target_count, 1)
            self.assertEqual(driver.killed_track_ids, ())
        finally:
            driver.close_resources_only()
            session.close()
            runtime.close()

        # Case 2: One killed, second vanishes -> runs search on second, then COMPLETE encounter_complete with lost=1.
        clock2, backend2, runtime2, session2, driver2, start2 = _build_encounter_harness(
            (
                ZombieSpawn("zombie-a", (0.5, 64.0, 2.7), aggro=False),
                ZombieSpawn("zombie-b", (0.5, 64.0, 8.5), aggro=False),
            ),
            seed=17,
        )
        try:
            driver2.start_encounter(
                MeleeEncounterV1(frozenset({"minecraft:zombie"}), start2, 24.0), clock2[0],
            )
            # Let both be seen on initial frames, then unload zombie-b while fighting zombie-a.
            for _ in range(2):
                driver2.tick(BehaviorProfileV0(), clock2[0] + 3_000_000_000)
            backend2.client_unloaded_mobs.add("zombie-b")
            for _ in range(350):
                if driver2.report.terminal:
                    break
                seq = runtime2.observation.sequence_id
                driver2.tick(BehaviorProfileV0(), clock2[0] + 3_000_000_000)
                if not driver2.report.terminal and runtime2.observation.sequence_id == seq:
                    backend2.free_tick()
            self.assertTrue(driver2.report.terminal)
            self.assertEqual(driver2.report.state, "complete")
            self.assertEqual(driver2.report.reason, "encounter_complete")
            self.assertEqual(driver2.killed_track_ids, ("zombie-a",))
            self.assertEqual(driver2.lost_target_count, 1)
        finally:
            driver2.close_resources_only()
            session2.close()
            runtime2.close()

    def test_late_receipt_credits_a_not_b(self):
        row = tzg.run_two_zombie_trial("late_receipt", 101)
        self.assertIsNone(row["exception"])
        self.assertTrue(row["both_killed"])
        self.assertEqual(row["late_receipt_first_credit"], {"a": 1, "b": 0})


class SpeciesIsolationTests(unittest.TestCase):
    def test_species_names_absent_from_stand_reach_and_navigation(self):
        root = Path(__file__).resolve().parents[2]
        forbidden = ("minecraft:zombie", "minecraft:cow", "minecraft:skeleton", "minecraft:creeper")
        targets = [
            root / "mc2p/skills/stand_policy.py",
            root / "mc2p/skills/reach.py",
            *sorted((root / "mc2p/motion_nav").rglob("*.py")),
        ]
        for path in targets:
            text = path.read_text(encoding="utf-8")
            for species in forbidden:
                self.assertNotIn(species, text, f"{species} leaked into {path}")


if __name__ == "__main__":
    unittest.main()
