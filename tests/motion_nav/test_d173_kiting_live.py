"""D173 live Fabric melee expectations and C1-C simultaneous hit/damage regression tests (T374/T375).

Inputs are taken directly from read-only Fabric artifacts recorded on 2026-12-02:
- Sword live run (r1):
    artifacts/entity-follow-scripted/d173-tactics-trace/20261202T144738Z-b76768/melee_duel_sword-r1/entity-frames.jsonl
- Axe live run (r1):
    artifacts/entity-follow-scripted/d173-tactics-trace/20261202T144738Z-b76768/melee_duel_axe-r1/entity-frames.jsonl
- C1-C round 1 & round 2 landing/hit traces:
    artifacts/fabric-deployment/20261202T142041712784Z-c279dcd2/client-0/runtime-trace/trace
    artifacts/fabric-deployment/20261202T154947886907Z-25387a32/client-0/runtime-trace/trace
"""
from __future__ import annotations

from dataclasses import replace
import math
from types import SimpleNamespace
import unittest
from unittest.mock import patch
from uuid import UUID

from mc2p.contracts.behavior import BehaviorProfileV0
from mc2p.contracts.common import FieldStatusV0
from mc2p.contracts.observation import Vec3V0
from mc2p.contracts.observation_v3 import DamageEventV3, TargetingStateV3
from mc2p.contracts.reset import ResetRequestV0
from mc2p.motion_nav import hand
from mc2p.motion_nav.navigation_session import NavigationSession, NavigationSessionProfiles
from mc2p.runtime.player_runtime_v1 import PlayerRuntimeV1
from mc2p.skills import combat_tactics
from mc2p.skills.combat_tactics import (
    APPROACH_HOLD_HYSTERESIS_BLOCKS,
    INTENT_APPROACH,
    INTENT_HOLD,
    INTENT_RETREAT,
    RETREAT_EXIT_HYSTERESIS_TICKS,
    species_profile_for,
)
from mc2p.skills.fixed_melee import COMBAT_STAND_DISTANCE_BLOCKS, CombatTargetV1
from mc2p.skills.interaction_selection import (
    InteractionDependencies,
    InteractionRequest,
    InteractionTask,
    select_interaction,
)
from mc2p.skills.melee_strike_driver import TASK_LIMIT_NS
from mc2p.skills.moving_melee_driver import COMBAT_DISTANCE_SPEC
from mc2p.skills.stand_policy import Body, DistanceSpec, StandPolicy, StandStatus
from mc2p.skills.target_track import GroundStatus, TargetEstimate, TargetSample, TargetTrack
from scripts.entity_task_recorder import _strike_fields
from tests.sim.backend import Perturbations
from tests.sim.exploration_search_worker import DeterministicExplorationSearchWorker
from tests.sim.melee_gauge import MeleeGaugeBackend, START, gauge_scene
from tests.sim.runner import CONFIG, InlineMotionWorker, InlinePlannerWorker, seed_memory
from tests.sim.runtime_faults import TRACK
from tests.test_player_runtime import _RecordingTrace


def _feed_track(
    frames: tuple[tuple[int, int, tuple[float, float, float], tuple[float, float, float], bool], ...],
) -> tuple[TargetTrack, TargetEstimate]:
    """Feed real live frames (seq, tick, robot_pos, target_rel, target_on_ground) into TargetTrack."""
    track = TargetTrack(still_displacement_blocks=1.0)
    for seq, tick, rpos, trel, tgnd in frames:
        tpos = Vec3V0(rpos[0] + trel[0], rpos[1] + trel[1], rpos[2] + trel[2])
        sample = TargetSample(
            position=tpos,
            source="vision",
            observation_sequence_id=seq,
            movement_tick=tick,
            on_ground=tgnd,
            height_blocks=1.95,
        )
        track.observe(sample, None, seq * 50_000_000)
    return track, track.estimate


class LiveFabricKitingMisdecisionTests(unittest.TestCase):
    def setUp(self) -> None:
        self.zombie = species_profile_for("minecraft:zombie")
        assert self.zombie is not None
        weapons = hand.default_weapon_profiles()
        self.stone_sword = weapons.profile_for("minecraft:stone_sword")
        self.stone_axe = weapons.profile_for("minecraft:stone_axe")
        self.diamond_sword = weapons.profile_for("minecraft:diamond_sword")

    def test_sword_t55_to_t61_knockback_outside_band_approaches_current_position(self) -> None:
        """Sword r1 t55..t61: target knocked airborne outside band -> approach current position (no extrapolation).

        Also checks StandPolicy with allow_moving_extrapolation=False selects a static stand
        relative to the target's current horizontal position rather than keeping a stale pre-hit stand.
        """
        live_rows = (
            (36, 52, (0.500, 100.0, 3.801), (0.0, 0.000, 2.699), True,  (0.0, 0.0106), 0.24, 9),
            (37, 53, (0.500, 100.0, 3.812), (0.0, 0.120, 2.822), False, (0.0, 0.0058), 0.32, 8),
            (38, 54, (0.500, 100.0, 3.817), (0.0, 0.240, 2.949), False, (0.0, 0.0032), 0.40, 7),
            (39, 55, (0.500, 100.0, 3.820), (0.0, 0.472, 3.190), False, (0.0, 0.0017), 0.48, 6),
            (40, 58, (0.500, 100.0, 3.820), (0.0, 0.936, 3.678), False, (0.0, 0.0000), 0.72, 3),
            (41, 59, (0.500, 100.0, 3.820), (0.0, 0.886, 3.828), False, (0.0, 0.0000), 0.80, 2),
            (42, 60, (0.500, 100.0, 3.820), (0.0, 0.836, 3.978), False, (0.0, 0.0000), 0.88, 1),
            (43, 61, (0.500, 100.0, 3.820), (0.0, 0.786, 4.128), False, (0.0, 0.0000), 0.96, 0),
        )
        hit_tick = 52
        stand_policy = StandPolicy(COMBAT_DISTANCE_SPEC)
        # Seed a stale pre-knockback stand at t52 (z_target = 6.50, stand around z = 4.30).
        pre_track, pre_est = _feed_track((live_rows[0][:5],))
        pre_body = Body(Vec3V0(*live_rows[0][2]), 0.0, True)
        stale_dec = stand_policy.decide(
            pre_est, pre_track, pre_body, None, satisfied=False, direct=True,
            surface_status=lambda _g: "available", sight=lambda _a, _b, _h: True,
            allow_moving_extrapolation=False,
        )
        assert stale_dec.destination is not None
        for end_idx in range(3, len(live_rows)):
            prefix = tuple(r[:5] for r in live_rows[: end_idx + 1])
            track, estimate = _feed_track(prefix)
            seq, tick, rpos, trel, _tgnd, rvel, cd, hurt = live_rows[end_idx]
            own = Vec3V0(*rpos)
            with self.subTest(tick=tick, seq=seq):
                decision = combat_tactics.decide_tactics(
                    estimate=estimate,
                    own_position=own,
                    species=self.zombie,
                    weapon=self.stone_sword,
                    attack_cooldown=cd,
                    target_hurt_ticks=hurt,
                    own_velocity=rvel,
                    ticks_since_last_hit=tick - hit_tick,
                    sight_clear=True,
                    enable_retreat=True,
                )
                self.assertEqual(
                    decision.intent,
                    INTENT_APPROACH,
                    f"sword r1 t{tick} (seq={seq}) expected approach, got {decision.intent}/{decision.reason}",
                )
                self.assertFalse(decision.use_motion_extrapolation)
                self.assertTrue(decision.target_airborne)

                stand_dec = stand_policy.decide(
                    estimate, track, Body(own, 0.0, True), stale_dec.destination,
                    satisfied=True, direct=True,
                    surface_status=lambda _g: "available", sight=lambda _a, _b, _h: True,
                    allow_moving_extrapolation=decision.use_motion_extrapolation,
                )
                self.assertEqual(stand_dec.status, StandStatus.NEW)
                assert stand_dec.destination is not None
                self.assertIsNone(stand_dec.destination.motion)
                region = stand_dec.destination.goal.region
                cx = (region.min_x + region.max_x) / 2.0
                cz = (region.min_z + region.max_z) / 2.0
                tx = rpos[0] + trel[0]
                tz = rpos[2] + trel[2]
                # Stand center lies on the line to current target position at COMBAT_STAND_DISTANCE_BLOCKS.
                self.assertAlmostEqual(cx, tx, places=2)
                self.assertAlmostEqual(tz - cz, COMBAT_STAND_DISTANCE_BLOCKS, places=2)

    def test_sword_t95_t113_t165_dispatched_unconfirmed_should_not_retreat(self) -> None:
        """Sword r1 t95, t113, t165: attack already dispatched, awaiting hit confirmation."""
        cases = (
            (
                "sword_r1_t95",
                (
                    (70, 90, (0.500, 100.0, 6.386), (0.222, 0.0, 3.605), True),
                    (71, 91, (0.500, 100.0, 6.592), (0.219, 0.0, 3.329), True),
                    (72, 92, (0.500, 100.0, 6.802), (0.214, 0.0, 3.013), True),
                    (73, 93, (0.500, 100.0, 7.015), (0.209, 0.0, 2.693), True),
                    (74, 94, (0.500, 100.0, 7.131), (0.204, 0.0, 2.470), True),
                    (75, 95, (0.500, 100.0, 7.194), (0.194, 0.0, 2.295), True),
                ),
                (0.0, 0.0346),
                0.08,
                22,
            ),
            (
                "sword_r1_t113",
                (
                    (86, 108, (0.489, 100.0, 7.266), (0.188, 0.194, 3.108), False),
                    (87, 109, (0.497, 100.0, 7.364), (0.178, 0.000, 3.049), True),
                    (88, 110, (0.510, 100.0, 7.515), (0.161, 0.000, 2.822), True),
                    (89, 111, (0.517, 100.0, 7.597), (0.149, 0.000, 2.664), True),
                    (90, 112, (0.520, 100.0, 7.642), (0.139, 0.000, 2.486), True),
                    (91, 113, (0.520, 100.0, 7.667), (0.132, 0.000, 2.329), True),
                ),
                (0.0, 0.0134),
                0.16,
                15,
            ),
            (
                "sword_r1_t165",
                (
                    (132, 160, (0.561, 100.0, 9.225), (0.112, 0.0, 3.311), True),
                    (133, 161, (0.565, 100.0, 9.405), (0.105, 0.0, 3.055), True),
                    (134, 162, (0.569, 100.0, 9.602), (0.098, 0.0, 2.783), True),
                    (135, 163, (0.569, 100.0, 9.709), (0.095, 0.0, 2.600), True),
                    (136, 164, (0.569, 100.0, 9.768), (0.092, 0.0, 2.433), True),
                    (137, 165, (0.569, 100.0, 9.800), (0.089, 0.0, 2.292), True),
                ),
                (0.0, 0.0175),
                0.16,
                25,
            ),
        )
        for label, frames, rvel, cd, hit_age in cases:
            _track, estimate = _feed_track(frames)
            rpos = frames[-1][2]
            with self.subTest(case=label):
                decision = combat_tactics.decide_tactics(
                    estimate=estimate,
                    own_position=Vec3V0(*rpos),
                    species=self.zombie,
                    weapon=self.stone_sword,
                    attack_cooldown=cd,
                    target_hurt_ticks=0,
                    own_velocity=rvel,
                    ticks_since_last_hit=hit_age,
                    sight_clear=True,
                    enable_retreat=True,
                    strike_pending_confirmation=True,
                )
                self.assertNotEqual(
                    decision.intent,
                    INTENT_RETREAT,
                    f"{label} expected non-retreat while strike unconfirmed, got {decision.intent}/{decision.reason} "
                    f"(td={decision.t_danger:.2f}, ts={decision.t_strike:.2f})",
                )

    def test_axe_t94_grounded_zombie_closing_should_retreat(self) -> None:
        """Axe r1 t94: zombie landed at t91 and is chasing on clear flat ground -> retreat."""
        frames = (
            (69, 89, (0.500, 100.0, 5.975), (0.129, 0.389, 3.599), False),
            (70, 90, (0.501, 100.0, 6.073), (0.127, 0.194, 3.541), False),
            (71, 91, (0.501, 100.0, 6.225), (0.125, 0.000, 3.429), True),
            (72, 92, (0.502, 100.0, 6.405), (0.122, 0.000, 3.172), True),
            (73, 93, (0.503, 100.0, 6.602), (0.118, 0.000, 2.900), True),
            (74, 94, (0.503, 100.0, 6.808), (0.114, 0.000, 2.619), True),
        )
        _track, estimate = _feed_track(frames)
        decision = combat_tactics.decide_tactics(
            estimate=estimate,
            own_position=Vec3V0(*frames[-1][2]),
            species=self.zombie,
            weapon=self.stone_axe,
            attack_cooldown=0.72,
            target_hurt_ticks=0,
            own_velocity=(0.0004, 0.1121),
            ticks_since_last_hit=19,
            sight_clear=True,
            enable_retreat=True,
        )
        self.assertEqual(
            decision.intent,
            INTENT_RETREAT,
            f"axe r1 t94 expected retreat, got {decision.intent}/{decision.reason} "
            f"(td={decision.t_danger:.2f}, ts={decision.t_strike:.2f})",
        )

    def test_c1c_landing_frame_consistent_with_next_frame(self) -> None:
        """C1-C 03 landing frame (round 2 east-03 seq 783, d=4.79 airborne, no history) & round 1 traces.

        In round 2 trace 20261202T154947886907Z-25387a32 east-03 seq 783 (tick 791), the robot
        lands while the zombie is still airborne at distance 4.789 blocks and no recent distance
        samples were recorded while the robot was airborne. Tactics must immediately return
        approach (consistent with seq 784) without needing airborne distance history.
        """
        # Round 2 east-03 landing frame (seq 783, single-frame estimate — no airborne history).
        east03_land = (
            (783, 791, (0.5979, 100.0, 0.5), (-4.7893, 0.7864, 0.0), False),
        )
        east03_next = (
            (783, 791, (0.5979, 100.0, 0.5), (-4.7893, 0.7864, 0.0), False),
            (784, 792, (0.6914, 100.0, 0.5), (-4.9460, 0.5243, 0.0), True),
        )
        _, est_783 = _feed_track(east03_land)
        dec_783 = combat_tactics.decide_tactics(
            estimate=est_783,
            own_position=Vec3V0(*east03_land[0][2]),
            species=self.zombie,
            weapon=self.diamond_sword,
            attack_cooldown=0.88,
            target_hurt_ticks=0,
            own_velocity=(0.0935, 0.0),
            ticks_since_last_hit=9,
            sight_clear=True,
            enable_retreat=True,
        )
        _, est_784 = _feed_track(east03_next)
        dec_784 = combat_tactics.decide_tactics(
            estimate=est_784,
            own_position=Vec3V0(*east03_next[1][2]),
            species=self.zombie,
            weapon=self.diamond_sword,
            attack_cooldown=0.96,
            target_hurt_ticks=0,
            own_velocity=(0.0510, 0.0),
            ticks_since_last_hit=10,
            sight_clear=True,
            enable_retreat=True,
            previous_intent=dec_783.intent,
        )
        with self.subTest(trial="round2-positive-aim-or-cooldown-east-03-seq783"):
            self.assertEqual(dec_783.intent, INTENT_APPROACH)
            self.assertEqual(dec_783.intent, dec_784.intent)
            self.assertFalse(dec_783.use_motion_extrapolation)
            self.assertTrue(dec_783.target_airborne)

        # Round 1 positive-aim-or-cooldown-north-03: landing seq 280, next seq 281.
        north_frames = (
            (276, 281, (0.5024, 100.9140,  0.5570), (0.0100, -0.1700, 4.1900), False),
            (277, 282, (0.5024, 100.7861,  0.3870), (0.0100,  0.1500, 4.5090), False),
            (278, 283, (0.5024, 100.5823,  0.2330), (0.0100,  0.3040, 4.7640), False),
            (279, 284, (0.5024, 100.3042,  0.0924), (0.0097,  0.5321, 5.0043), False),
            (280, 285, (0.5024, 100.0000, -0.0355), (0.0096,  0.7864, 5.2325), False),
            (281, 286, (0.5024, 100.0000, -0.1518), (0.0096,  0.5243, 5.4121), True),
        )
        _, est_land = _feed_track(north_frames[:-1])
        dec_land = combat_tactics.decide_tactics(
            estimate=est_land,
            own_position=Vec3V0(*north_frames[-2][2]),
            species=self.zombie,
            weapon=self.diamond_sword,
            attack_cooldown=0.88,
            target_hurt_ticks=0,
            own_velocity=(0.0, -0.1163),
            ticks_since_last_hit=285 - 276,
            sight_clear=True,
            enable_retreat=True,
        )
        _, est_next = _feed_track(north_frames)
        dec_next = combat_tactics.decide_tactics(
            estimate=est_next,
            own_position=Vec3V0(*north_frames[-1][2]),
            species=self.zombie,
            weapon=self.diamond_sword,
            attack_cooldown=0.96,
            target_hurt_ticks=0,
            own_velocity=(0.0, -0.0635),
            ticks_since_last_hit=286 - 276,
            sight_clear=True,
            enable_retreat=True,
            previous_intent=dec_land.intent,
        )
        with self.subTest(trial="round1-positive-aim-or-cooldown-north-03"):
            self.assertEqual(dec_land.intent, dec_next.intent)
            self.assertEqual(dec_land.intent, INTENT_APPROACH)

        # Round 1 positive-attack-submitted-east-04: landing seq 915, seq 917 tgnd=True.
        east_frames = (
            (912, 926, (0.3201, 100.7861, 0.5000), (-4.3101, 0.0992, 0.0), False),
            (913, 927, (0.4441, 100.5823, 0.5000), (-4.5494, 0.3320, 0.0), False),
            (914, 928, (0.5570, 100.3042, 0.5000), (-4.7366, 0.4069, 0.0), False),
            (915, 929, (0.6597, 100.0000, 0.5000), (-4.9137, 0.5079, 0.0), False),
            (916, 930, (0.7532, 100.0000, 0.5000), (-5.0815, 0.3047, 0.0), False),
            (917, 931, (0.8042, 100.0000, 0.5000), (-5.1316, 0.2031, 0.0), True),
        )
        _, est_915 = _feed_track(east_frames[:4])
        dec_915 = combat_tactics.decide_tactics(
            estimate=est_915,
            own_position=Vec3V0(*east_frames[3][2]),
            species=self.zombie,
            weapon=self.diamond_sword,
            attack_cooldown=0.96,
            target_hurt_ticks=0,
            own_velocity=(0.0935, 0.0),
            ticks_since_last_hit=929 - 919,
            sight_clear=True,
            enable_retreat=True,
        )
        _, est_917 = _feed_track(east_frames)
        dec_917 = combat_tactics.decide_tactics(
            estimate=est_917,
            own_position=Vec3V0(*east_frames[5][2]),
            species=self.zombie,
            weapon=self.diamond_sword,
            attack_cooldown=1.0,
            target_hurt_ticks=0,
            own_velocity=(0.0279, 0.0),
            ticks_since_last_hit=931 - 919,
            sight_clear=True,
            enable_retreat=True,
            previous_intent=dec_915.intent,
        )
        with self.subTest(trial="round1-positive-attack-submitted-east-04"):
            self.assertEqual(dec_915.intent, dec_917.intent)
            self.assertEqual(dec_915.intent, INTENT_APPROACH)

    def test_species_speed_danger_only_on_clear_flat_ground(self) -> None:
        """Species-speed danger estimate applies only on flat ground with no known obstacle."""
        frames = (
            (69, 89, (0.500, 100.0, 5.975), (0.129, 0.389, 3.599), False),
            (70, 90, (0.501, 100.0, 6.073), (0.127, 0.194, 3.541), False),
            (71, 91, (0.501, 100.0, 6.225), (0.125, 0.000, 3.429), True),
            (72, 92, (0.502, 100.0, 6.405), (0.122, 0.000, 3.172), True),
            (73, 93, (0.503, 100.0, 6.602), (0.118, 0.000, 2.900), True),
            (74, 94, (0.503, 100.0, 6.808), (0.114, 0.000, 2.619), True),
        )
        _, estimate = _feed_track(frames)
        own = Vec3V0(*frames[-1][2])
        blocked = combat_tactics.decide_tactics(
            estimate=estimate,
            own_position=own,
            species=self.zombie,
            weapon=self.stone_axe,
            attack_cooldown=0.72,
            target_hurt_ticks=0,
            own_velocity=(0.0004, 0.1121),
            ticks_since_last_hit=19,
            sight_clear=True,
            enable_retreat=True,
            flat_direct_path_clear=False,
        )
        self.assertEqual(blocked.intent, INTENT_HOLD)
        self.assertGreater(blocked.t_danger, 20.0)

        elevated = TargetEstimate(
            position=Vec3V0(own.x + 0.114, own.y + 1.0, own.z + 2.619),
            source="vision", visible=True, ground_y=own.y + 1.0,
            ground_status=GroundStatus.STANDING, still=False,
            velocity_blocks_per_tick=estimate.velocity_blocks_per_tick,
            sample_movement_tick=94, observation_sequence_id=74,
            height_blocks=1.95, last_seen_position=estimate.position,
            last_seen_ground_y=own.y + 1.0, last_seen_direction=None,
            last_seen_at_ns=1_000_000_000, ground_fallbacks=0,
        )
        elev_dec = combat_tactics.decide_tactics(
            estimate=elevated,
            own_position=own,
            species=self.zombie,
            weapon=self.stone_axe,
            attack_cooldown=0.72,
            target_hurt_ticks=0,
            own_velocity=(0.0004, 0.1121),
            ticks_since_last_hit=19,
            sight_clear=True,
            enable_retreat=True,
            flat_direct_path_clear=True,
        )
        self.assertEqual(elev_dec.intent, INTENT_HOLD)
        self.assertGreater(elev_dec.t_danger, 20.0)

    def test_unconfirmed_strike_still_retreats_when_imminent(self) -> None:
        """Axe r1 t103: attack just dispatched, but zombie is at d=1.725 (t_danger <= 2) -> retreat."""
        own = Vec3V0(0.350, 100.0, 6.715)
        est = TargetEstimate(
            position=Vec3V0(0.585, 100.0, 8.423),
            source="vision", visible=True, ground_y=100.0,
            ground_status=GroundStatus.STANDING, still=False,
            velocity_blocks_per_tick=(0.0, -0.115),
            sample_movement_tick=103, observation_sequence_id=83,
            height_blocks=1.95, last_seen_position=Vec3V0(0.585, 100.0, 8.423),
            last_seen_ground_y=100.0, last_seen_direction=None,
            last_seen_at_ns=1_000_000_000, ground_fallbacks=0,
        )
        dec = combat_tactics.decide_tactics(
            estimate=est,
            own_position=own,
            species=self.zombie,
            weapon=self.stone_axe,
            attack_cooldown=0.04,
            target_hurt_ticks=0,
            own_velocity=(0.0, -0.0159),
            ticks_since_last_hit=28,
            sight_clear=True,
            enable_retreat=True,
            strike_pending_confirmation=True,
        )
        self.assertLessEqual(dec.t_danger, 2.0)
        self.assertEqual(dec.intent, INTENT_RETREAT)

    def test_hysteresis_and_in_band_airborne_hold(self) -> None:
        """Verify 0.15-block approach<->hold hysteresis, +2-tick retreat exit, and in-band airborne hold."""
        own = Vec3V0(0.5, 100.0, 0.5)
        est_edge = TargetEstimate(
            position=Vec3V0(0.5, 100.0, 0.5 + 2.82),
            source="vision", visible=True, ground_y=100.0,
            ground_status=GroundStatus.STANDING, still=False,
            velocity_blocks_per_tick=(0.0, 0.0),
            sample_movement_tick=20, observation_sequence_id=20,
            height_blocks=1.95, last_seen_position=Vec3V0(0.5, 100.0, 0.5 + 2.82),
            last_seen_ground_y=100.0, last_seen_direction=None,
            last_seen_at_ns=1_000_000_000, ground_fallbacks=0,
        )
        stay_approach = combat_tactics.decide_tactics(
            estimate=est_edge, own_position=own, species=self.zombie,
            weapon=self.stone_sword, attack_cooldown=0.8, target_hurt_ticks=0,
            enable_retreat=False, previous_intent=INTENT_APPROACH,
        )
        self.assertEqual(stay_approach.intent, INTENT_APPROACH)
        stay_hold = combat_tactics.decide_tactics(
            estimate=est_edge, own_position=own, species=self.zombie,
            weapon=self.stone_sword, attack_cooldown=0.8, target_hurt_ticks=0,
            enable_retreat=False, previous_intent=INTENT_HOLD,
        )
        self.assertEqual(stay_hold.intent, INTENT_HOLD)
        self.assertAlmostEqual(APPROACH_HOLD_HYSTERESIS_BLOCKS, 0.15, places=6)

        est_hyst = TargetEstimate(
            position=Vec3V0(0.5, 100.0, 0.5 + 2.5783),
            source="vision", visible=True, ground_y=100.0,
            ground_status=GroundStatus.STANDING, still=False,
            velocity_blocks_per_tick=(0.0, -0.115),
            sample_movement_tick=30, observation_sequence_id=30,
            height_blocks=1.95, last_seen_position=Vec3V0(0.5, 100.0, 0.5 + 2.5783),
            last_seen_ground_y=100.0, last_seen_direction=None,
            last_seen_at_ns=1_000_000_000, ground_fallbacks=0,
        )
        from_hold = combat_tactics.decide_tactics(
            estimate=est_hyst, own_position=own, species=self.zombie,
            weapon=self.stone_axe, attack_cooldown=0.80, target_hurt_ticks=0,
            enable_retreat=True, previous_intent=INTENT_HOLD,
        )
        from_retreat = combat_tactics.decide_tactics(
            estimate=est_hyst, own_position=own, species=self.zombie,
            weapon=self.stone_axe, attack_cooldown=0.80, target_hurt_ticks=0,
            enable_retreat=True, previous_intent=INTENT_RETREAT,
        )
        self.assertEqual(from_hold.intent, INTENT_HOLD)
        self.assertEqual(from_retreat.intent, INTENT_RETREAT)
        self.assertAlmostEqual(RETREAT_EXIT_HYSTERESIS_TICKS, 2.0, places=6)
        exit_retreat = combat_tactics.decide_tactics(
            estimate=est_hyst, own_position=own, species=self.zombie,
            weapon=self.stone_axe, attack_cooldown=0.88, target_hurt_ticks=0,
            enable_retreat=True, previous_intent=INTENT_RETREAT,
        )
        self.assertEqual(exit_retreat.intent, INTENT_HOLD)

        # In-band airborne target stays hold (does not surge forward inside band).
        band = combat_tactics.compute_distance_band(0.0, 1.9, self.zombie)
        close_d = band.lo + 0.15
        est_close_air = TargetEstimate(
            position=Vec3V0(0.5, 100.3, 0.5 + close_d),
            source="vision", visible=True, ground_y=100.0,
            ground_status=GroundStatus.AIRBORNE, still=False,
            velocity_blocks_per_tick=(0.0, 0.25),
            sample_movement_tick=54, observation_sequence_id=38,
            height_blocks=1.95, last_seen_position=Vec3V0(0.5, 100.3, 0.5 + close_d),
            last_seen_ground_y=100.0, last_seen_direction=None,
            last_seen_at_ns=1_000_000_000, ground_fallbacks=0,
        )
        close_dec = combat_tactics.decide_tactics(
            estimate=est_close_air, own_position=own, species=self.zombie,
            weapon=self.stone_sword, attack_cooldown=0.4, target_hurt_ticks=6,
            ticks_since_last_hit=2,
        )
        self.assertEqual(close_dec.intent, INTENT_HOLD)
        self.assertFalse(close_dec.use_motion_extrapolation)

    def test_recorder_strike_fields_capture_rejection_and_crosshair(self) -> None:
        """T374 Part C: entity_task_recorder records strike state, reason, req_seq, receipt_reason, crosshair."""
        targeting = TargetingStateV3(
            hit_kind="entity",
            block_position=None,
            entity_ref="mob-zombie-1",
            face=None,
            hit_position=Vec3V0(0.5, 101.0, 3.1),
            distance_blocks=2.81234,
        )
        obs = SimpleNamespace(
            targeting=SimpleNamespace(status=FieldStatusV0.VALID, value=targeting),
        )
        active_driver = SimpleNamespace(
            strike_driver=SimpleNamespace(
                report=SimpleNamespace(state="confirming_hit", reason="attack_dispatched"),
                attempt_report=SimpleNamespace(action_request_sequence_id=172),
            ),
            _last_strike_snapshot=None,
        )
        active = _strike_fields(active_driver, obs)
        self.assertEqual(
            active,
            {
                "state": "confirming_hit",
                "reason": "attack_dispatched",
                "request_seq": 172,
                "receipt_reason": None,
                "target_kind": "entity",
                "target_entity": "mob-zombie-1",
                "hit_distance": 2.8123,
            },
        )
        rejected_driver = SimpleNamespace(
            strike_driver=None,
            _last_strike_snapshot={
                "state": "operation_rejected",
                "reason": "client_rejected/crosshair_target_mismatch",
                "request_seq": 173,
                "receipt_reason": "crosshair_target_mismatch",
            },
        )
        rejected = _strike_fields(rejected_driver, obs)
        self.assertEqual(rejected["state"], "operation_rejected")
        self.assertEqual(rejected["reason"], "client_rejected/crosshair_target_mismatch")
        self.assertEqual(rejected["request_seq"], 173)
        self.assertEqual(rejected["receipt_reason"], "crosshair_target_mismatch")
        self.assertEqual(rejected["target_kind"], "entity")
        self.assertEqual(rejected["target_entity"], "mob-zombie-1")
        self.assertEqual(rejected["hit_distance"], 2.8123)

    def test_stand_policy_decide_replaces_stale_retreat_stand(self) -> None:
        """Switching from retreat back to approach must never keep a stale stand_retreat."""
        spec = DistanceSpec(
            stand_distance_blocks=2.2,
            arrival_half_extent_blocks=0.5,
            fallback_arrival_half_extent_blocks=1.0,
            resume_distance_blocks=2.8,
            retreat_distance_blocks=0.0,
            target_still_displacement_blocks=1.0,
            standoff_source="line",
            track_moving_target=True,
            height_policy="span_self_and_stand",
            max_stand_to_target_blocks=2.95,
        )
        policy = StandPolicy(spec)
        track = TargetTrack()
        est = TargetEstimate(
            position=Vec3V0(0.5, 64.0, 7.3),
            source="vision", visible=True, ground_y=64.0,
            ground_status=GroundStatus.STANDING, still=False,
            velocity_blocks_per_tick=(0.0, 0.0),
            sample_movement_tick=40, observation_sequence_id=40,
            height_blocks=1.95, last_seen_position=Vec3V0(0.5, 64.0, 7.3),
            last_seen_ground_y=64.0, last_seen_direction=None,
            last_seen_at_ns=1_000_000_000, ground_fallbacks=0,
        )
        body = Body(Vec3V0(0.5, 64.0, 3.394), 0.0, True)
        band = combat_tactics.compute_distance_band(0.0, 3.9, self.zombie)
        retreat = policy.select_retreat(
            est, track, body, None, satisfied=False,
            surface_status=lambda _g: "available", sight=lambda _a, _b, _h: True,
            band=band, anchor_offset=(0.0, -1.5),
        )
        self.assertEqual(retreat.status, StandStatus.NEW)
        assert retreat.destination is not None and retreat.destination.kind == "stand_retreat"
        approach = policy.decide(
            est, track, body, retreat.destination, satisfied=True, direct=True,
            surface_status=lambda _g: "available", sight=lambda _a, _b, _h: True,
            allow_moving_extrapolation=False,
        )
        self.assertEqual(approach.status, StandStatus.NEW)
        assert approach.destination is not None
        self.assertEqual(approach.destination.kind, "stand_line")


class C1C04SingleObservationDestinationTests(unittest.TestCase):
    """Driver-level tests for C1-C 04 (T375): one destination submission per observation,
    and no destination change on an observation where the robot itself took damage.

    Construction basis (Fabric trace 20261202T154947886907Z-25387a32, east-04 seq 869->870->871):
    - On seq 869 the robot dispatches an attack while holding at close range (~2.1-2.3 blocks).
    - On seq 870, ONE observation delivers BOTH:
        (a) hit confirmation on the zombie (target hurt + player_attack damage event), AND
        (b) robot self-damage with hurt_animation_ticks jumping 0->9 while health_points has
            not dropped yet and knockback velocity arrives on seq 871
            (DamageKnockbackDetector reports reason='damage_amount_pending').
    - Previously, _tick_strike ran _observe() BEFORE _adopt_strike_report() (submitting retreat,
      rev 3->4), and _adopt_strike_report() cleared _distance_sample and called _observe() again
      (submitting hold, rev 4->5), putting FixedRouteController into cancel_braking so seq 871
      rejected flat knockback recovery with flat_knockback_route_not_ordinary_level_ground.
    """

    def _build_driver(self, *, scenario: str = "still", seed: int = 375, inject_self_damage_on_hit: bool = False):
        clock = [100_000_000]
        perturbations = Perturbations()
        perturbations.report_hurt_animation = True
        scene = gauge_scene(scenario)
        backend = MeleeGaugeBackend(
            clock, scene, START, scenario=scenario,
            perturbations=perturbations, action_timing_v3=True,
            target_damage_event_source="self",
        )
        self.addCleanup(backend.close)

        trace = _RecordingTrace()
        with patch("mc2p.runtime.intent_sources.uuid4", return_value=UUID(int=seed)):
            runtime = PlayerRuntimeV1(backend, trace, lambda: clock[0])
            reset = runtime.reset(
                ResetRequestV0(f"reset-t375-{seed}", backend.episode, "test", 1, 10_000_000_000),
            )
            self.assertTrue(reset.succeeded, reset)
        seed_memory(runtime, backend.scene)

        # In real Fabric east-04 seq 870, self-damage arrives on the hit-confirmation tick
        # with hurt_animation_ticks=9 (0->9 transition) before health drops on the next tick.
        injected_hit_seq: dict[str, int | None] = {"seq": None}
        if inject_self_damage_on_hit:
            orig_observation = backend.observation

            def hooked_observation(*args, **kwargs):
                snap = orig_observation(*args, **kwargs)
                if (injected_hit_seq["seq"] is None
                        and any(e.source_is_self and not e.target_is_self for e in snap.damage_events)):
                    injected_hit_seq["seq"] = snap.sequence_id
                if injected_hit_seq["seq"] == snap.sequence_id:
                    own_val = snap.self_state.value
                    next_event_id = max((e.event_sequence_id for e in snap.damage_events), default=0) + 1
                    self_dmg = DamageEventV3(
                        next_event_id,
                        100 + snap.sequence_id,
                        True, None, "minecraft:mob_attack",
                        True, False, TRACK, True, False, TRACK,
                    )
                    snap = replace(
                        snap,
                        self_state=replace(
                            snap.self_state,
                            value=replace(own_val, hurt_animation_ticks=9),
                        ),
                        damage_events=(*snap.damage_events, self_dmg),
                    )
                return snap

            backend.observation = hooked_observation
        profiles = NavigationSessionProfiles.load(CONFIG)
        session = NavigationSession(
            f"t375-c1c04-{seed}", profiles,
            planner_worker=InlinePlannerWorker(), motion_worker=InlineMotionWorker(),
            observation_adapter=runtime.navigation_observation_adapter,
            clock_ns=lambda: clock[0],
        )
        inbox = session._motion_result_inbox
        original_drain = inbox.drain_once

        def drain(worker, sequence):
            inbox.attach_worker(worker)
            if not inbox.wait_for_receiver(timeout=10.0):
                raise AssertionError("motion inbox did not deliver")
            return original_drain(worker, sequence)

        inbox.drain_once = drain
        selection = select_interaction(
            InteractionRequest(
                task=InteractionTask.ATTACK, target_track_id=TRACK,
                target_entity_type="minecraft:zombie",
                task_id=f"t375-task-{seed}", goal_id=f"t375-goal-{seed}",
            ),
            InteractionDependencies(
                runtime=runtime, navigation_session=session,
                profiles=profiles, clock_ns=lambda: clock[0],
                search_worker=DeterministicExplorationSearchWorker(),
            ),
        )
        driver = selection.skill
        started = clock[0]
        driver.start(
            CombatTargetV1(f"t375-task-{seed}", f"t375-goal-{seed}", 1, backend.episode, TRACK),
            started,
        )
        return clock, backend, runtime, trace, driver, started, injected_hit_seq

    def test_c1c_04_simultaneous_hit_confirmed_and_self_damage_keeps_destination(self) -> None:
        """On an observation with BOTH own hit confirmation and pending self-damage (seq 870),
        destination must not change, and no single observation ever submits >1 distinct destination.
        """
        clock, backend, runtime, trace, driver, started, injected_hit_seq = self._build_driver(
            scenario="duel_flat", seed=37504, inject_self_damage_on_hit=True,
        )
        submissions_by_seq: dict[int, list] = {}
        orig_set_dest = driver.reach.set_destination

        def spy_set_destination(dest, now_ns):
            seq = runtime.observation.sequence_id
            submissions_by_seq.setdefault(seq, []).append(dest.key)
            return orig_set_dest(dest, now_ns)

        driver.reach.set_destination = spy_set_destination

        dest_before_hit = None
        rev_before_hit = None
        hit_seq = None
        for _ in range(80):
            if driver.report.terminal:
                break
            prev_hits = driver.report.confirmed_hits
            prev_dest = driver.reach.destination
            prev_rev = driver.reach.revision
            old_seq = runtime.observation.sequence_id
            driver.tick(BehaviorProfileV0(), min(started + TASK_LIMIT_NS, clock[0] + 3_000_000_000))
            if not driver.report.terminal and runtime.observation.sequence_id == old_seq:
                backend.free_tick()
            if prev_hits == 0 and driver.report.confirmed_hits >= 1:
                hit_seq = runtime.observation.sequence_id
                dest_before_hit = prev_dest
                rev_before_hit = prev_rev
                dest_after_hit = driver.reach.destination
                rev_after_hit = driver.reach.revision
                break

        self.assertIsNotNone(hit_seq, f"expected first confirmed hit, report={driver.report}")
        self.assertEqual(hit_seq, injected_hit_seq["seq"], "self-damage must coincide with hit confirmation")
        # External-motion detector must have seen damage_amount_pending on that exact observation.
        det_on_hit = [
            p["detection"]["reason"] if isinstance(p["detection"], dict) else p["detection"].reason
            for k, p in trace.records
            if k == "external_motion_detection" and p.get("observation_sequence_id") == hit_seq
        ]
        self.assertIn("damage_amount_pending", det_on_hit)
        # Destination and revision must be completely unchanged on the self-damaged observation.
        self.assertEqual(rev_after_hit, rev_before_hit)
        self.assertEqual(dest_after_hit, dest_before_hit)
        self.assertEqual(submissions_by_seq.get(hit_seq, []), [])
        # Across every observation, at most one distinct destination key is submitted.
        for seq, keys in submissions_by_seq.items():
            self.assertLessEqual(
                len(set(keys)), 1, f"seq {seq} submitted multiple distinct destinations: {keys}",
            )

    def test_single_observation_submits_at_most_one_distinct_destination_on_normal_hit(self) -> None:
        """Even on a normal (undamaged) hit-confirmation frame, the driver submits at most
        one distinct destination per observation (no double-submit from clearing _distance_sample).
        """
        clock, backend, runtime, _trace, driver, started, _ = self._build_driver(
            scenario="duel_flat", seed=37505, inject_self_damage_on_hit=False,
        )
        submissions_by_seq: dict[int, list] = {}
        orig_set_dest = driver.reach.set_destination

        def spy_set_destination(dest, now_ns):
            seq = runtime.observation.sequence_id
            submissions_by_seq.setdefault(seq, []).append(dest.key)
            return orig_set_dest(dest, now_ns)

        driver.reach.set_destination = spy_set_destination

        for _ in range(160):
            if driver.report.terminal:
                break
            old_seq = runtime.observation.sequence_id
            driver.tick(BehaviorProfileV0(), min(started + TASK_LIMIT_NS, clock[0] + 3_000_000_000))
            if not driver.report.terminal and runtime.observation.sequence_id == old_seq:
                backend.free_tick()

        self.assertGreaterEqual(driver.report.confirmed_hits, 1)
        for seq, keys in submissions_by_seq.items():
            self.assertLessEqual(
                len(set(keys)), 1, f"seq {seq} submitted multiple distinct destinations: {keys}",
            )


if __name__ == "__main__":
    unittest.main()
