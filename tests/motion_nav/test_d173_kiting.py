"""D173 step 3 (T371) tests: C1-C landing rejoin, combat tactics (3a/3b), retreat stand, follow invariance."""
from __future__ import annotations

import math
from pathlib import Path
import unittest
from unittest.mock import patch
from uuid import UUID

from mc2p.contracts.behavior import BehaviorProfileV0
from mc2p.contracts.observation import Vec3V0
from mc2p.contracts.reset import ResetRequestV0
from mc2p.motion_nav import hand
from mc2p.motion_nav.navigation_session import NavigationSession, NavigationSessionProfiles
from mc2p.runtime.player_runtime_v1 import PlayerRuntimeV1
from mc2p.skills import combat_tactics
from mc2p.skills.combat_tactics import (
    BAND_MAX_VERTICAL_DIFF_BLOCKS,
    BRAKE_DISPLACEMENT_FACTOR,
    MELEE_LO_MARGIN_BLOCKS,
    OBSERVATION_LAG_TICKS,
    PLAYER_HALF_WIDTH_BLOCKS,
    INTENT_APPROACH,
    INTENT_HOLD,
    INTENT_RETREAT,
    KNOCKBACK_RESIDUAL_TICKS,
    MOTION_APPROACHING_OR_STILL,
    MOTION_RECEDING,
    classify_target_motion,
    compute_distance_band,
    decide_tactics,
    estimate_danger_ticks,
    estimate_strike_ticks,
    max_stand_center_distance,
    species_profile_for,
)
from mc2p.skills.fixed_melee import CombatTargetV1
from mc2p.skills.interaction_selection import (
    InteractionDependencies,
    InteractionRequest,
    InteractionTask,
    select_interaction,
)
from mc2p.skills.melee_strike_driver import TASK_LIMIT_NS
from mc2p.skills.reach import Destination
from mc2p.skills.stand_policy import (
    Body,
    DistanceSpec,
    RETREAT_HALF_EXTENT_BLOCKS,
    StandPolicy,
    StandStatus,
)
from mc2p.skills.target_track import GroundStatus, TargetEstimate, TargetSample, TargetTrack
from tests.sim.backend import Perturbations, Scene
from tests.sim.exploration_search_worker import DeterministicExplorationSearchWorker
from tests.sim.melee_gauge import MeleeGaugeBackend, START, gauge_scene
from tests.sim.runner import CONFIG, InlineMotionWorker, InlinePlannerWorker, seed_memory
from tests.sim.runtime_faults import TRACK
from tests.test_player_runtime import _RecordingTrace


def _estimate(
    position: tuple[float, float, float] = (0.5, 64.0, 3.0),
    *,
    velocity: tuple[float, float] = (0.0, 0.0),
    visible: bool = True,
    ground_status: GroundStatus = GroundStatus.STANDING,
    still: bool = False,
    height_blocks: float = 1.95,
) -> TargetEstimate:
    pos = Vec3V0(*position)
    return TargetEstimate(
        position=pos,
        source="vision" if visible else "engagement",
        visible=visible,
        ground_y=position[1] if ground_status is GroundStatus.STANDING else 64.0,
        ground_status=ground_status,
        still=still,
        velocity_blocks_per_tick=velocity,
        sample_movement_tick=20,
        observation_sequence_id=20,
        height_blocks=height_blocks,
        last_seen_position=pos,
        last_seen_ground_y=64.0,
        last_seen_direction=None,
        last_seen_at_ns=1_000_000_000,
        ground_fallbacks=0,
    )


class CombatTacticsPureTests(unittest.TestCase):
    def setUp(self) -> None:
        self.zombie = species_profile_for("minecraft:zombie")
        self.cow = species_profile_for("minecraft:cow")
        assert self.zombie is not None and self.cow is not None
        weapons = hand.default_weapon_profiles()
        self.sword = weapons.profile_for("minecraft:stone_sword")
        self.axe = weapons.profile_for("minecraft:stone_axe")

    def test_distance_band_axial_diagonal_and_non_melee(self) -> None:
        touch = PLAYER_HALF_WIDTH_BLOCKS + self.zombie.melee_box_expansion_blocks + 0.3
        straight = compute_distance_band(0.0, 2.5, self.zombie)
        self.assertAlmostEqual(straight.hi, 2.9, places=6)
        self.assertAlmostEqual(straight.lo, touch + MELEE_LO_MARGIN_BLOCKS, places=6)
        self.assertAlmostEqual(straight.chebyshev_lo, touch + MELEE_LO_MARGIN_BLOCKS, places=6)

        diag = compute_distance_band(2.0, 2.0, self.zombie)
        self.assertAlmostEqual(diag.hi, 2.9, places=6)
        self.assertAlmostEqual(diag.lo, touch * math.sqrt(2.0) + MELEE_LO_MARGIN_BLOCKS, places=6)
        self.assertGreater(diag.lo, straight.lo)
        self.assertLess(diag.lo, diag.hi)

        # Non-melee (cow) and unknown species keep lo = 0.
        cow_band = compute_distance_band(0.0, 2.5, self.cow)
        self.assertEqual(cow_band.lo, 0.0)
        self.assertAlmostEqual(cow_band.hi, 2.9, places=6)
        unknown_band = compute_distance_band(0.0, 2.5, None)
        self.assertEqual(unknown_band.lo, 0.0)
        self.assertAlmostEqual(unknown_band.hi, 2.9, places=6)

        # Retreat center distance matches StandPolicy._stand_out_of_reach and stays in band
        # under both Chebyshev and Euclidean metrics at 0, 45, and 90 degrees.
        limit = 2.95
        half = RETREAT_HALF_EXTENT_BLOCKS
        self.assertAlmostEqual(
            max_stand_center_distance(limit, half) + math.sqrt(2.0) * half, limit, places=6,
        )
        for angle in (0.0, math.pi / 4.0, math.pi / 2.0):
            rx, rz = math.cos(angle), math.sin(angle)
            dist = straight.retreat_distance(rx, rz, limit, half)
            self.assertLessEqual(dist + math.sqrt(2.0) * half, limit + 1.0e-9)
            self.assertLessEqual(dist, straight.hi + 1.0e-9)
            self.assertGreaterEqual(
                max(abs(rx * dist), abs(rz * dist)),
                touch + MELEE_LO_MARGIN_BLOCKS - 1.0e-9,
            )

    def test_motion_classification_two_categories(self) -> None:
        # 1. Receding target.
        self.assertEqual(
            classify_target_motion(dx=0.0, dz=3.0, target_velocity=(0.0, 0.10)),
            MOTION_RECEDING,
        )
        # 2. Approaching or still.
        self.assertEqual(
            classify_target_motion(dx=0.0, dz=3.0, target_velocity=(0.0, -0.115)),
            MOTION_APPROACHING_OR_STILL,
        )
        self.assertEqual(
            classify_target_motion(dx=0.0, dz=3.0, target_velocity=(0.0, 0.0)),
            MOTION_APPROACHING_OR_STILL,
        )

    def test_stage_b_intent_rules(self) -> None:
        own = Vec3V0(0.5, 64.0, 0.5)
        # Outside hi, approaching -> approach without extrapolation.
        d = decide_tactics(
            estimate=_estimate((0.5, 64.0, 4.5), velocity=(0.0, -0.115)),
            own_position=own, species=self.zombie, weapon=self.sword,
            attack_cooldown=1.0, target_hurt_ticks=0, enable_retreat=False,
        )
        self.assertEqual(d.intent, INTENT_APPROACH)
        self.assertFalse(d.use_motion_extrapolation)

        # Grounded melee receding outside hi with no recent hit (or > KNOCKBACK_RESIDUAL_TICKS) -> approach WITH extrapolation.
        d = decide_tactics(
            estimate=_estimate((0.5, 64.0, 4.0), velocity=(0.0, 0.215)),
            own_position=own, species=self.zombie, weapon=self.sword,
            attack_cooldown=0.5, target_hurt_ticks=5, enable_retreat=False,
        )
        self.assertEqual(d.intent, INTENT_APPROACH)
        self.assertTrue(d.use_motion_extrapolation)

        # Grounded melee receding after a hit that never lifted the target -> still extrapolates.
        d = decide_tactics(
            estimate=_estimate((0.5, 64.0, 4.0), velocity=(0.0, 0.215)),
            own_position=own, species=self.zombie, weapon=self.sword,
            attack_cooldown=0.5, target_hurt_ticks=5,
            ticks_since_last_hit=5, hit_caused_airborne=False, enable_retreat=False,
        )
        self.assertEqual(d.intent, INTENT_APPROACH)
        self.assertTrue(d.use_motion_extrapolation)

        # After landing from an airborne knockback, > KNOCKBACK_RESIDUAL_TICKS -> resumes extrapolation.
        d = decide_tactics(
            estimate=_estimate((0.5, 64.0, 4.0), velocity=(0.0, 0.215)),
            own_position=own, species=self.zombie, weapon=self.sword,
            attack_cooldown=0.5, target_hurt_ticks=0,
            ticks_since_last_hit=KNOCKBACK_RESIDUAL_TICKS + 1,
            hit_caused_airborne=True, enable_retreat=False,
        )
        self.assertEqual(d.intent, INTENT_APPROACH)
        self.assertTrue(d.use_motion_extrapolation)

        # Grounded melee receding within post-hit knockback residual window (<= 12 ticks, was airborne) -> no extrapolation.
        d = decide_tactics(
            estimate=_estimate((0.5, 64.0, 4.0), velocity=(0.0, 0.215)),
            own_position=own, species=self.zombie, weapon=self.sword,
            attack_cooldown=0.5, target_hurt_ticks=5,
            ticks_since_last_hit=KNOCKBACK_RESIDUAL_TICKS,
            hit_caused_airborne=True, enable_retreat=False,
        )
        self.assertEqual(d.intent, INTENT_APPROACH)
        self.assertFalse(d.use_motion_extrapolation)

        # Melee receding inside band while within knockback residual window (was airborne) -> hold without extrapolation.
        d = decide_tactics(
            estimate=_estimate((0.5, 64.0, 2.8), velocity=(0.0, 0.215)),
            own_position=own, species=self.zombie, weapon=self.sword,
            attack_cooldown=0.5, target_hurt_ticks=5,
            ticks_since_last_hit=KNOCKBACK_RESIDUAL_TICKS,
            hit_caused_airborne=True, enable_retreat=False,
        )
        self.assertEqual(d.intent, INTENT_HOLD)
        self.assertFalse(d.use_motion_extrapolation)

        # Airborne target beyond hi -> approach current position without extrapolation (even if no recent hit).
        for hit_age in (4, None, KNOCKBACK_RESIDUAL_TICKS + 5):
            d = decide_tactics(
                estimate=_estimate((0.5, 64.5, 4.2), velocity=(0.0, 0.15), ground_status=GroundStatus.AIRBORNE),
                own_position=own, species=self.zombie, weapon=self.sword,
                attack_cooldown=0.4, target_hurt_ticks=6, ticks_since_last_hit=hit_age, enable_retreat=False,
            )
            self.assertEqual(d.intent, INTENT_APPROACH)
            self.assertFalse(d.use_motion_extrapolation)
            self.assertTrue(d.target_airborne)

        # Airborne target inside band -> hold.
        d = decide_tactics(
            estimate=_estimate((0.5, 64.5, 2.8), velocity=(0.0, 0.15), ground_status=GroundStatus.AIRBORNE),
            own_position=own, species=self.zombie, weapon=self.sword,
            attack_cooldown=0.4, target_hurt_ticks=6, ticks_since_last_hit=4, enable_retreat=False,
        )
        self.assertEqual(d.intent, INTENT_HOLD)
        self.assertFalse(d.use_motion_extrapolation)
        self.assertTrue(d.target_airborne)

        # In band -> hold.
        d = decide_tactics(
            estimate=_estimate((0.5, 64.0, 2.9), velocity=(0.0, -0.115)),
            own_position=own, species=self.zombie, weapon=self.axe,
            attack_cooldown=0.5, target_hurt_ticks=0, enable_retreat=False,
        )
        self.assertEqual(d.intent, INTENT_HOLD)

        # Inside lo in Stage B -> still hold (no retreat yet).
        d = decide_tactics(
            estimate=_estimate((0.5, 64.0, 2.0), velocity=(0.0, -0.115)),
            own_position=own, species=self.zombie, weapon=self.axe,
            attack_cooldown=0.5, target_hurt_ticks=0, enable_retreat=False,
        )
        self.assertEqual(d.intent, INTENT_HOLD)

        # High ledge (|dy| > limit) -> approach even when horizontal distance <= hi.
        d = decide_tactics(
            estimate=_estimate((0.5, 64.0 + BAND_MAX_VERTICAL_DIFF_BLOCKS + 1.0, 2.5)),
            own_position=own, species=self.zombie, weapon=self.sword,
            attack_cooldown=1.0, target_hurt_ticks=0, enable_retreat=False,
        )
        self.assertEqual(d.intent, INTENT_APPROACH)

    def test_stage_c_danger_timing_and_retreat_rules(self) -> None:
        own = Vec3V0(0.5, 64.0, 0.5)
        touch = PLAYER_HALF_WIDTH_BLOCKS + self.zombie.melee_box_expansion_blocks + 0.3

        # Danger timing counts 3-tick lag once and ground braking only toward target.
        t_still = estimate_danger_ticks(
            dx=0.0, dz=2.5, target_velocity=(0.0, -0.115),
            own_velocity=(0.0, 0.0), species=self.zombie,
        )
        expected_still = (2.5 - OBSERVATION_LAG_TICKS * 0.115 - touch) / 0.115
        self.assertAlmostEqual(t_still, expected_still, places=6)

        t_moving_toward = estimate_danger_ticks(
            dx=0.0, dz=2.5, target_velocity=(0.0, -0.115),
            own_velocity=(0.0, 0.15), species=self.zombie,
        )
        expected_toward = (
            2.5 - OBSERVATION_LAG_TICKS * 0.115 - 0.15 * BRAKE_DISPLACEMENT_FACTOR - touch
        ) / 0.115
        self.assertAlmostEqual(t_moving_toward, expected_toward, places=6)
        self.assertLess(t_moving_toward, t_still)

        # Retreating away from target must not artificially inflate t_danger.
        t_retreating = estimate_danger_ticks(
            dx=0.0, dz=2.5, target_velocity=(0.0, -0.115),
            own_velocity=(0.0, -0.15), species=self.zombie,
        )
        self.assertAlmostEqual(t_retreating, t_still, places=6)

        # Strike ticks = max(cooldown remaining, target hurt ticks).
        self.assertAlmostEqual(
            estimate_strike_ticks(weapon=self.axe, attack_cooldown=0.60, target_hurt_ticks=0),
            10.0, places=6,
        )
        self.assertAlmostEqual(
            estimate_strike_ticks(weapon=self.sword, attack_cooldown=0.92, target_hurt_ticks=5),
            5.0, places=6,
        )

        # t_danger < t_strike with slow axe -> RETREAT.
        d = decide_tactics(
            estimate=_estimate((0.5, 64.0, 2.7), velocity=(0.0, -0.115)),
            own_position=own, species=self.zombie, weapon=self.axe,
            attack_cooldown=0.60, target_hurt_ticks=0, enable_retreat=True,
        )
        self.assertEqual(d.intent, INTENT_RETREAT)
        self.assertLess(d.t_danger, d.t_strike)

        # Full cooldown + in reach -> strike takes priority over retreat.
        d = decide_tactics(
            estimate=_estimate((0.5, 64.0, 2.1), velocity=(0.0, -0.115)),
            own_position=own, species=self.zombie, weapon=self.axe,
            attack_cooldown=1.0, target_hurt_ticks=0, enable_retreat=True,
        )
        self.assertEqual(d.intent, INTENT_HOLD)

        # Cow (flee_when_hurt) and unknown species keep legacy pursuit (approach + extrapolation)
        # even when close, on cooldown, or knocked airborne after a hit.
        for non_melee in (self.cow, None):
            for ground, hit_age in ((GroundStatus.STANDING, None), (GroundStatus.AIRBORNE, 3)):
                for retreat_flag in (False, True):
                    d = decide_tactics(
                        estimate=_estimate(
                            (0.5, 64.0 if ground is GroundStatus.STANDING else 64.4, 1.8),
                            velocity=(0.0, -0.115),
                            ground_status=ground,
                        ),
                        own_position=own, species=non_melee, weapon=self.axe,
                        attack_cooldown=0.4, target_hurt_ticks=0,
                        ticks_since_last_hit=hit_age, enable_retreat=retreat_flag,
                    )
                    self.assertEqual(d.intent, INTENT_APPROACH)
                    self.assertTrue(d.use_motion_extrapolation)


class StandPolicyRetreatAndFollowTests(unittest.TestCase):
    def test_select_retreat_holds_destination_and_handles_wall_and_corner(self) -> None:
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
        zombie = species_profile_for("minecraft:zombie")
        band = compute_distance_band(0.0, 2.0, zombie)
        est = _estimate((0.5, 64.0, 2.5), velocity=(0.0, -0.115))
        body = Body(Vec3V0(0.5, 64.0, 0.5), 0.0, True)

        # Open floor -> picks straight back (0 deg), urgent=True, then holds without re-picking.
        first = policy.select_retreat(
            est, track, body, None, satisfied=False,
            surface_status=lambda _g: "available", sight=lambda _a, _b, _h: True, band=band,
        )
        self.assertIs(first.status, StandStatus.NEW)
        assert first.destination is not None
        self.assertEqual(first.destination.kind, "stand_retreat")
        self.assertTrue(first.destination.urgent)
        second = policy.select_retreat(
            est, track, body, first.destination, satisfied=False,
            surface_status=lambda _g: "available", sight=lambda _a, _b, _h: True, band=band,
        )
        self.assertIs(second.status, StandStatus.KEEP)
        self.assertIs(second.destination, first.destination)

        # Wall blocking z < 0.0 (straight back) -> falls back to +/-45 deg or +/-90 deg.
        def wall_surface(goal):
            r = goal.region
            return "unavailable" if r.min_z < 0.0 else "available"

        wall_dec = policy.select_retreat(
            est, track, body, None, satisfied=False,
            surface_status=wall_surface, sight=lambda _a, _b, _h: True, band=band,
        )
        self.assertIs(wall_dec.status, StandStatus.NEW)
        assert wall_dec.destination is not None
        self.assertGreaterEqual(wall_dec.destination.goal.region.min_z, 0.0)
        cx = (wall_dec.destination.goal.region.min_x + wall_dec.destination.goal.region.max_x) / 2.0
        self.assertGreater(abs(cx - 0.5), 0.5)

        # Corner / pit blocking every candidate -> HOLD_POSITION (no retreat destination).
        corner_dec = policy.select_retreat(
            est, track, body, None, satisfied=False,
            surface_status=lambda _g: "unavailable", sight=lambda _a, _b, _h: True, band=band,
        )
        self.assertIs(corner_dec.status, StandStatus.HOLD_POSITION)
        self.assertIsNone(corner_dec.destination)

    def test_follow_stand_policy_unchanged_and_no_species_leak(self) -> None:
        follow_spec = DistanceSpec(
            stand_distance_blocks=2.5,
            arrival_half_extent_blocks=0.5,
            fallback_arrival_half_extent_blocks=1.0,
            resume_distance_blocks=3.2,
            retreat_distance_blocks=1.2,
            target_still_displacement_blocks=1.0,
            standoff_source="trail",
            track_moving_target=True,
        )
        policy = StandPolicy(follow_spec)
        track = TargetTrack()
        for t in range(1, 35):
            track.observe(
                TargetSample(Vec3V0(0.5, 64.0, 2.0 + 0.1 * t), "vision", t, t, True, 1.8),
                None, t * 50_000_000,
            )
        body = Body(Vec3V0(0.5, 64.0, 0.5), 0.0, True)
        # Default decide() (without allow_moving_extrapolation) still builds a moving trail stand.
        dec = policy.decide(
            track.estimate, track, body, None, satisfied=False, direct=True,
            surface_status=lambda _g: "available", sight=lambda _a, _b, _h: True,
        )
        self.assertIs(dec.status, StandStatus.NEW)
        assert dec.destination is not None
        self.assertEqual(dec.destination.kind, "stand_trail")
        self.assertIsNotNone(dec.destination.motion)

        # Follow still stops extrapolating when a jumping player goes airborne (< 0.5m).
        jump_est = _estimate((0.5, 64.6, 5.6), velocity=(0.0, 0.1), ground_status=GroundStatus.AIRBORNE)
        jump_dec = policy.decide(
            jump_est, track, body, dec.destination, satisfied=False, direct=True,
            surface_status=lambda _g: "available", sight=lambda _a, _b, _h: True,
        )
        self.assertEqual(jump_dec.reason, "target_airborne")
        assert jump_dec.destination is not None
        self.assertIsNone(jump_dec.destination.motion)

        # Species names must not appear in StandPolicy or MovingMeleeDriver.
        root = Path(__file__).resolve().parents[2]
        for rel in ("mc2p/skills/stand_policy.py", "mc2p/skills/moving_melee_driver.py"):
            text = (root / rel).read_text(encoding="utf-8")
            self.assertNotIn("minecraft:zombie", text, rel)
            self.assertNotIn("minecraft:cow", text, rel)


class StageALandingRejoinTests(unittest.TestCase):
    def test_knockback_landing_rejoins_moved_target_on_same_frame(self) -> None:
        """Reproduces C1-C landing stall when target moves during airborne knockback.

        Before Stage A: continuous recovery skipped stand selection on landing,
        leaving the stale pre-knockback destination and aborting with
        flat_knockback_landing_move_unavailable (no movement on landing frame).
        After Stage A: landing selects the fresh destination before propose(),
        completes continuous recovery via direct_rejoin, and moves on frame 0.
        """
        clock = [100_000_000]
        # Knock the robot at tick 12 while walking toward walk_2_0 so it lands inside
        # its stale pre-knockback stand while the target has walked further ahead.
        # Without Stage A this aborts with flat_knockback_landing_move_unavailable (delay=1);
        # with Stage A it completes via direct_rejoin on tick 21 (delay=0).
        perturbations = Perturbations(knockbacks={12: (0.0, 1.0, 0.4)})
        perturbations.report_hurt_animation = True
        scene = gauge_scene("walk_2_0")
        backend = MeleeGaugeBackend(
            clock, scene, START, scenario="walk_2_0",
            perturbations=perturbations, action_timing_v3=True,
            target_damage_event_source="self",
        )
        self.addCleanup(backend.close)
        trace = _RecordingTrace()
        with patch("mc2p.runtime.intent_sources.uuid4", return_value=UUID(int=371)):
            runtime = PlayerRuntimeV1(backend, trace, lambda: clock[0])
            reset = runtime.reset(
                ResetRequestV0("reset-t371-a", backend.episode, "test", 1, 10_000_000_000),
            )
            self.assertTrue(reset.succeeded)
        seed_memory(runtime, backend.scene)
        profiles = NavigationSessionProfiles.load(CONFIG)
        session = NavigationSession(
            "t371-landing", profiles,
            planner_worker=InlinePlannerWorker(), motion_worker=InlineMotionWorker(),
            observation_adapter=runtime.navigation_observation_adapter,
            clock_ns=lambda: clock[0],
        )
        inbox = session._motion_result_inbox
        original = inbox.drain_once

        def drain(worker, sequence):
            inbox.attach_worker(worker)
            if not inbox.wait_for_receiver(timeout=10.0):
                raise AssertionError("motion inbox did not deliver")
            return original(worker, sequence)

        inbox.drain_once = drain
        selection = select_interaction(
            InteractionRequest(
                task=InteractionTask.ATTACK, target_track_id=TRACK,
                target_entity_type="minecraft:zombie",
                task_id="t371-task", goal_id="t371-goal",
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
            CombatTargetV1("t371-task", "t371-goal", 1, backend.episode, TRACK), started,
        )
        airborne_ticks = []
        landing_tick = None
        landing_move_tick = None
        for _ in range(120):
            if driver.report.terminal:
                break
            old_seq = runtime.observation.sequence_id
            driver.tick(BehaviorProfileV0(), min(started + TASK_LIMIT_NS, clock[0] + 3_000_000_000))
            if not driver.report.terminal and runtime.observation.sequence_id == old_seq:
                backend.free_tick()
            if backend.tick_rows:
                row = backend.tick_rows[-1]
                if not row["on_ground"]:
                    airborne_ticks.append(row["elapsed_tick"])
                elif airborne_ticks and landing_tick is None:
                    landing_tick = row["elapsed_tick"]
                elif landing_tick is not None and landing_move_tick is None:
                    mv = row["movement"]
                    if mv["forward"] or mv["strafe"]:
                        landing_move_tick = row["elapsed_tick"]
                        break

        self.assertTrue(airborne_ticks, "expected airborne knockback arc")
        self.assertIsNotNone(landing_tick)
        self.assertIsNotNone(landing_move_tick)
        # First tick after landing observation must immediately submit movement (0 tick delay).
        self.assertEqual(landing_move_tick - (landing_tick + 1), 0)
        # Continuous recovery must complete cleanly without flat_knockback_landing_move_unavailable.
        rec_events = [p for k, p in trace.records if k == "external_motion_recovery"]
        completed = [p for p in rec_events if p.get("stage") == "continuous_recovery_completed"]
        aborted = [p for p in rec_events if p.get("stage") == "continuous_recovery_aborted"]
        self.assertEqual(len(completed), 1, rec_events)
        self.assertEqual(len(aborted), 0, rec_events)
        self.assertEqual(completed[0]["resume_mode"], "direct_rejoin")


if __name__ == "__main__":
    unittest.main()
