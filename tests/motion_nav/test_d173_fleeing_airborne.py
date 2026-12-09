"""Unit tests for D173 T383: fleeing airborne targets keep GoalMotion without stand freeze."""
from __future__ import annotations

from dataclasses import replace
import unittest

from mc2p.contracts.behavior import BehaviorProfileV0
from mc2p.contracts.observation import Vec3V0
from mc2p.motion_nav.goal_motion import GoalMotion
from mc2p.motion_nav.hand import WeaponProfile
from mc2p.skills import combat_tactics
from mc2p.skills.fixed_melee import CombatTargetV1
from mc2p.skills.reach import Destination
from mc2p.skills.stand_policy import Body, DistanceSpec, StandPolicy, StandStatus
from mc2p.skills.standoff import StandoffHeight, standoff_region
from mc2p.skills.target_track import GroundStatus, TargetSample, TargetTrack
from mc2p.skills.threat_assessment import SpeciesProfile
from tests.sim.melee_gauge import build_case
from tests.sim.runtime_faults import TRACK


def _combat_spec(**changes) -> DistanceSpec:
    base = DistanceSpec(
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
    return replace(base, **changes)


def _clear(*_args) -> bool:
    return True


def _moving_track(
    samples: list[tuple[int, tuple[float, float, float], bool]],
) -> TargetTrack:
    track = TargetTrack()
    for seq, (tick, pos, on_ground) in enumerate(samples, 1):
        track.observe(
            TargetSample(Vec3V0(*pos), "vision", seq, tick, on_ground),
            world=None,
            now_ns=tick * 50_000_000,
        )
    return track


class FleeingSignalTests(unittest.TestCase):
    def setUp(self) -> None:
        self.weapon = WeaponProfile(
            item_id=None,
            attack_damage=1.0,
            attack_speed=4.0,
        )
        self.track = _moving_track([
            (1, (0.0, 64.0, 4.0), True),
            (6, (0.0, 64.5, 5.0), False),
        ])

    def test_cow_profile_sets_pursue_fleeing_true(self) -> None:
        cow = combat_tactics.species_profile_for("minecraft:cow")
        self.assertIsNotNone(cow)
        self.assertIsNotNone(cow.panic_window_ticks)
        decision = combat_tactics.decide_tactics(
            estimate=self.track.estimate,
            own_position=Vec3V0(0.0, 64.0, 0.0),
            species=cow,
            weapon=self.weapon,
            attack_cooldown=1.0,
            target_hurt_ticks=8,
        )
        self.assertTrue(decision.pursue_fleeing)
        self.assertTrue(decision.use_motion_extrapolation)
        self.assertEqual(decision.reason, "non_melee_legacy_pursuit")

    def test_zombie_and_unknown_species_leave_pursue_fleeing_false(self) -> None:
        zombie = combat_tactics.species_profile_for("minecraft:zombie")
        self.assertIsNotNone(zombie)
        self.assertIsNone(zombie.panic_window_ticks)
        for species in (zombie, None):
            decision = combat_tactics.decide_tactics(
                estimate=self.track.estimate,
                own_position=Vec3V0(0.0, 64.0, 0.0),
                species=species,
                weapon=self.weapon,
                attack_cooldown=1.0,
                target_hurt_ticks=8,
            )
            self.assertFalse(decision.pursue_fleeing)

    def test_signal_comes_solely_from_panic_window_ticks(self) -> None:
        passive_no_panic = SpeciesProfile(
            entity_type="minecraft:dummy_passive",
            engagement="passive",
            max_health_points=10.0,
            panic_window_ticks=None,
        )
        passive_with_panic = SpeciesProfile(
            entity_type="minecraft:dummy_flee",
            engagement="passive",
            max_health_points=10.0,
            panic_window_ticks=40,
        )
        d_no = combat_tactics.decide_tactics(
            estimate=self.track.estimate,
            own_position=Vec3V0(0.0, 64.0, 0.0),
            species=passive_no_panic,
            weapon=self.weapon,
            attack_cooldown=1.0,
            target_hurt_ticks=8,
        )
        d_yes = combat_tactics.decide_tactics(
            estimate=self.track.estimate,
            own_position=Vec3V0(0.0, 64.0, 0.0),
            species=passive_with_panic,
            weapon=self.weapon,
            attack_cooldown=1.0,
            target_hurt_ticks=8,
        )
        self.assertFalse(d_no.pursue_fleeing)
        self.assertTrue(d_yes.pursue_fleeing)


class FleeingAirborneStandPolicyTests(unittest.TestCase):
    def test_keep_motion_when_airborne_true_preserves_motion_and_foothold_height(self) -> None:
        body = Body(Vec3V0(0.0, 64.0, 0.0), yaw=0.0, on_ground=True)
        # Moving away at 0.2 blocks/tick, knocked airborne on tick 7 (0.2 < STAND_STEADY_BLOCKS).
        track = _moving_track([
            (1, (0.0, 64.0, 4.0), True),
            (2, (0.0, 64.0, 4.2), True),
            (3, (0.0, 64.0, 4.4), True),
            (4, (0.0, 64.0, 4.6), True),
            (5, (0.0, 64.0, 4.8), True),
            (6, (0.0, 64.0, 5.0), True),
            (7, (0.0, 64.7, 5.2), False),
        ])
        self.assertIs(track.estimate.ground_status, GroundStatus.AIRBORNE)
        goal = standoff_region(
            Vec3V0(0.0, 64.0, 2.8), body.position, half_extent_blocks=0.5,
            height=StandoffHeight.SPAN_SELF_AND_STAND,
        )
        motion = GoalMotion((0.0, 64.0, 2.8), (0.0, 0.0, 0.2), 6, 1)
        current = Destination(
            goal, Vec3V0(0.0, 64.0, 5.0), "stand_line", "target_moved",
            motion=motion, target_still=False,
        )
        policy = StandPolicy(_combat_spec())

        # With flag on: does not freeze on target_airborne; extrapolates motion and keeps ground_y=64.0.
        decision = policy.decide(
            track.estimate, track, body, current,
            satisfied=False, direct=True,
            surface_status=lambda _g: "available", sight=_clear,
            allow_moving_extrapolation=True,
            keep_motion_when_airborne=True,
        )
        self.assertIs(decision.status, StandStatus.NEW)
        self.assertIsNotNone(decision.destination)
        self.assertNotEqual(decision.reason, "target_airborne")
        self.assertIsNotNone(decision.destination.motion)
        self.assertGreater(decision.destination.motion.velocity_blocks_per_tick[2], 0.15)
        self.assertAlmostEqual(decision.destination.anchor.y, 64.0)
        self.assertAlmostEqual(
            (decision.destination.goal.region.min_y + decision.destination.goal.region.max_y) / 2,
            64.0,
        )

    def test_keep_motion_when_airborne_false_preserves_original_airborne_freeze(self) -> None:
        body = Body(Vec3V0(0.0, 64.0, 0.0), yaw=0.0, on_ground=True)
        track = _moving_track([
            (1, (0.0, 64.0, 4.0), True),
            (6, (0.0, 64.0, 5.0), True),
            (7, (0.0, 64.7, 5.2), False),
        ])
        goal = standoff_region(
            Vec3V0(0.0, 64.0, 2.8), body.position, half_extent_blocks=0.5,
            height=StandoffHeight.SPAN_SELF_AND_STAND,
        )
        motion = GoalMotion((0.0, 64.0, 2.8), (0.0, 0.0, 0.2), 6, 1)
        current = Destination(
            goal, Vec3V0(0.0, 64.0, 5.0), "stand_line", "target_moved",
            motion=motion, target_still=False,
        )
        policy = StandPolicy(_combat_spec())

        # Default (False — follow / non-fleeing): strips motion urgently and holds floor stand.
        decision = policy.decide(
            track.estimate, track, body, current,
            satisfied=False, direct=True,
            surface_status=lambda _g: "available", sight=_clear,
            allow_moving_extrapolation=True,
        )
        self.assertIs(decision.status, StandStatus.NEW)
        self.assertEqual(decision.reason, "target_airborne")
        self.assertIsNone(decision.destination.motion)
        self.assertTrue(decision.destination.target_still)
        self.assertTrue(decision.destination.urgent)
        self.assertEqual(decision.destination.goal, current.goal)

    def test_anchor_steady_upgrades_motionless_destination_only_when_flag_on(self) -> None:
        body = Body(Vec3V0(0.0, 64.0, 0.0), yaw=0.0, on_ground=True)
        # Moving fleeing target; current stand is motionless (e.g. from initial target_selected or exploring),
        # and anchor moved by 0.2 (< STAND_STEADY_BLOCKS = 0.5).
        track = _moving_track([
            (1, (0.0, 64.0, 4.0), True),
            (2, (0.0, 64.0, 4.2), True),
            (3, (0.0, 64.0, 4.4), True),
            (4, (0.0, 64.0, 4.6), True),
            (5, (0.0, 64.0, 4.8), True),
            (6, (0.0, 64.0, 5.0), True),
            (7, (0.0, 64.6, 5.2), False),
        ])
        static_goal = standoff_region(
            Vec3V0(0.0, 64.0, 2.8), body.position, half_extent_blocks=0.5,
            height=StandoffHeight.SPAN_SELF_AND_STAND,
        )
        static_current = Destination(
            static_goal, Vec3V0(0.0, 64.0, 5.0), "stand_line", "target_selected",
            motion=None, target_still=False,
        )
        policy = StandPolicy(_combat_spec())

        # With flag on: upgrades to a moving stand instead of holding motionless anchor_steady.
        upgraded = policy.decide(
            track.estimate, track, body, static_current,
            satisfied=False, direct=True,
            surface_status=lambda _g: "available", sight=_clear,
            allow_moving_extrapolation=True,
            keep_motion_when_airborne=True,
        )
        self.assertIs(upgraded.status, StandStatus.NEW)
        self.assertIsNotNone(upgraded.destination)
        self.assertIsNotNone(upgraded.destination.motion)
        self.assertNotEqual(upgraded.reason, "anchor_steady")

        # With flag off (follow / zombie): retains exact original anchor_steady KEEP behavior.
        kept = policy.decide(
            track.estimate, track, body, static_current,
            satisfied=False, direct=True,
            surface_status=lambda _g: "available", sight=_clear,
            allow_moving_extrapolation=False,
            keep_motion_when_airborne=False,
        )
        self.assertIs(kept.status, StandStatus.KEEP)
        self.assertIs(kept.destination, static_current)
        self.assertEqual(kept.reason, "anchor_steady")

    def test_anchor_steady_still_keeps_when_fleeing_target_is_stationary(self) -> None:
        body = Body(Vec3V0(0.0, 64.0, 0.0), yaw=0.0, on_ground=True)
        # Target has not moved across 6 ticks -> _moving falls back with reference_still.
        track = _moving_track([
            (1, (0.0, 64.0, 5.0), True),
            (6, (0.0, 64.0, 5.0), True),
            (7, (0.0, 64.0, 5.0), True),
        ])
        static_goal = standoff_region(
            Vec3V0(0.0, 64.0, 2.8), body.position, half_extent_blocks=0.5,
            height=StandoffHeight.SPAN_SELF_AND_STAND,
        )
        static_current = Destination(
            static_goal, Vec3V0(0.0, 64.0, 5.0), "stand_line", "target_selected",
            motion=None, target_still=False,
        )
        policy = StandPolicy(_combat_spec())

        kept = policy.decide(
            track.estimate, track, body, static_current,
            satisfied=False, direct=True,
            surface_status=lambda _g: "available", sight=_clear,
            allow_moving_extrapolation=True,
            keep_motion_when_airborne=True,
        )
        self.assertIs(kept.status, StandStatus.KEEP)
        self.assertIs(kept.destination, static_current)
        self.assertEqual(kept.reason, "anchor_steady")


class MovingMeleeDriverFleeingWiringTests(unittest.TestCase):
    def _record_stand_calls(self, scenario: str, steps: int = 12) -> list[dict]:
        case = build_case(scenario)
        recorded: list[dict] = []
        try:
            case.driver.start(
                CombatTargetV1("t383-task", "t383-goal", 1, case.backend.episode, TRACK),
                case.clock[0],
            )
            orig_decide = case.driver.stand.decide

            def wrapped_decide(*args, **kwargs):
                dec = orig_decide(*args, **kwargs)
                recorded.append({
                    "keep_motion_when_airborne": kwargs.get("keep_motion_when_airborne"),
                    "reason": dec.reason,
                    "has_motion": None if dec.destination is None else (dec.destination.motion is not None),
                })
                return dec

            case.driver.stand.decide = wrapped_decide
            for _ in range(steps):
                if case.driver.report.terminal:
                    break
                old_seq = case.runtime.observation.sequence_id
                case.driver.tick(BehaviorProfileV0(), case.clock[0] + 3_000_000_000)
                if not case.driver.report.terminal and case.runtime.observation.sequence_id == old_seq:
                    case.backend.free_tick()
        finally:
            case.close()
        return recorded

    def test_cow_driver_passes_keep_motion_when_airborne_true_and_never_freezes_airborne(self) -> None:
        calls = self._record_stand_calls("cow_flee", steps=40)
        self.assertTrue(calls)
        self.assertTrue(all(c["keep_motion_when_airborne"] is True for c in calls))
        self.assertFalse(any(c["reason"] == "target_airborne" for c in calls))

    def test_zombie_driver_passes_keep_motion_when_airborne_false(self) -> None:
        calls = self._record_stand_calls("duel_flat", steps=20)
        self.assertTrue(calls)
        self.assertTrue(all(c["keep_motion_when_airborne"] is False for c in calls))


if __name__ == "__main__":
    unittest.main()
