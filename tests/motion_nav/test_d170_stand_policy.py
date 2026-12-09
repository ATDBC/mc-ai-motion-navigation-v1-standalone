"""Unit tests for D170 StandPolicy and near_unreachable."""
from __future__ import annotations

from dataclasses import FrozenInstanceError, replace
import math
import unittest

from mc2p.contracts.observation import Vec3V0
from mc2p.motion_nav.goal_motion import GoalMotion
from mc2p.motion_nav.ground_motion import GroundMotionProfile
from mc2p.motion_nav.movement_transition import GoalState
from mc2p.skills.reach import Destination
from mc2p.skills.stand_policy import (
    Body, DistanceSpec, StandDecision, StandPolicy, StandStatus, near_unreachable,
)
from mc2p.skills.standoff import StandoffHeight, standoff_region
from mc2p.skills.target_track import TargetSample, TargetTrack


def _spec(**changes) -> DistanceSpec:
    base = DistanceSpec(
        stand_distance_blocks=2.5,
        arrival_half_extent_blocks=0.5,
        fallback_arrival_half_extent_blocks=1.0,
        resume_distance_blocks=3.5,
        retreat_distance_blocks=1.5,
        target_still_displacement_blocks=1.0,
        standoff_source="trail",
        track_moving_target=True,
    )
    return replace(base, **changes)


def _center(goal: GoalState) -> tuple[float, float, float]:
    r = goal.region
    return (r.min_x + r.max_x) / 2, (r.min_y + r.max_y) / 2, (r.min_z + r.max_z) / 2


def _clear(*_args) -> bool:
    return True


class StandPolicyTests(unittest.TestCase):
    def test_second_threat_chooses_the_least_exposed_reachable_sidestep(self):
        body = Body(Vec3V0(0.0, 64.0, 0.0), yaw=0.0, on_ground=True)
        policy = StandPolicy(_spec())
        held = Vec3V0(1.5, 64.0, 0.0)
        goal = standoff_region(
            held, body.position, half_extent_blocks=0.25, height=StandoffHeight.AT_STAND,
        )
        nominal = StandDecision(
            StandStatus.KEEP, Destination(goal, held, "stand_retreat", "tactics_retreat"),
            "holding_retreat",
        )

        def contacts(point):
            if point.x >= .5:
                return 2.0, 2.0
            if point.z >= .5:
                return 13.0, 25.0
            if point.z <= -.5:
                return 12.0, 25.0
            return 8.0, 8.0

        inputs = dict(
            current=None,
            threat_positions=((2.0, 64.0, 0.0), (-2.0, 64.0, 0.0)),
            contacts=contacts, swing_ready=lambda *_: False, first_swing=False,
            strike_ticks=5.0, cooldown_ticks=10.0,
            walk=GroundMotionProfile(.05, 30.0, .546, 4.317),
            velocity=(0.0, 0.0), surface_status=lambda _goal: "available", unreachable=(),
            flat_reachable=_clear,
        )
        # The best sidestep still has a negative margin over the 15-tick horizon.
        choice = policy.score_threat_stands(nominal, body, **inputs)
        self.assertIs(choice.status, StandStatus.NEW)
        self.assertAlmostEqual(_center(choice.destination.goal)[2], 1.5)

        nearby = Vec3V0(0.0, 64.0, 1.7)
        current = replace(choice.destination, goal=standoff_region(
            nearby, body.position, half_extent_blocks=0.25, height=StandoffHeight.AT_STAND,
        ))
        inputs["current"] = current
        policy.clear_footwork()
        kept = policy.score_threat_stands(nominal, body, **inputs)
        self.assertIs(kept.status, StandStatus.KEEP)
        self.assertIs(kept.destination, current)

        # A lower but still negative margin cannot displace the active sidestep.
        inputs["contacts"] = lambda p: (3.0, 25.0) if p.z >= .5 else contacts(p)
        committed = policy.score_threat_stands(nominal, body, **inputs)
        self.assertIs(committed.destination, current)

        # Only a candidate that reaches the safety cap can reverse the commitment.
        below_cap = inputs["contacts"]
        inputs["contacts"] = lambda p: (25.0, 25.0) if p.z <= -.5 else below_cap(p)
        opposite = policy.score_threat_stands(nominal, body, **inputs)
        self.assertAlmostEqual(_center(opposite.destination.goal)[2], -1.5)
        policy.clear_footwork()
        inputs["contacts"] = below_cap
        inputs["flat_reachable"] = lambda _start, end: end.z >= 0.0
        blocked = policy.score_threat_stands(nominal, body, **inputs)
        self.assertIs(blocked.status, StandStatus.HOLD_POSITION)

        # There is only a legal swing along the nominal path, before either threat.
        inputs["contacts"] = lambda p: (12.0, 12.0) if p.x <= .5 else (2.0, 2.0)
        inputs["first_swing"] = True
        inputs["swing_ready"] = lambda point, tick, focus_only: focus_only and .3 <= point.x <= .5
        scored = policy.footwork_score_count
        self.assertIs(policy.score_threat_stands(nominal, body, **inputs), nominal)
        self.assertEqual(policy.footwork_score_count, scored)

    def _track_with_trail(self, points: list[tuple[int, tuple[float, float, float]]],
                          *, on_ground: bool | None = True) -> TargetTrack:
        track = TargetTrack()
        for seq, (tick, pos) in enumerate(points, 1):
            track.observe(
                TargetSample(Vec3V0(*pos), "vision", seq, tick, on_ground),
                world=None, now_ns=tick * 50_000_000,
            )
        return track

    def test_candidate_order_trail_line_ring_platform_unavailable(self):
        body = Body(Vec3V0(0.0, 64.0, 0.0), yaw=0.0, on_ground=True)
        # 1. Trail available -> selects stand_trail (connected steps <= 1.0 block)
        track = self._track_with_trail([
            (i + 1, (0.0, 64.0, 4.0 + i * 0.5)) for i in range(9)
        ])
        policy = StandPolicy(_spec(standoff_source="trail", track_moving_target=False))
        d_trail = policy.decide(
            track.estimate, track, body, None, satisfied=False, direct=True,
            surface_status=lambda _goal: "available", sight=_clear,
        )
        self.assertIs(d_trail.status, StandStatus.NEW)
        self.assertEqual(d_trail.destination.kind, "stand_trail")

        # 2. No trail points -> selects stand_line
        single = self._track_with_trail([(1, (0.0, 64.0, 8.0))])
        d_line = policy.decide(
            single.estimate, single, body, None, satisfied=False, direct=True,
            surface_status=lambda _goal: "available", sight=_clear,
        )
        self.assertIs(d_line.status, StandStatus.NEW)
        self.assertEqual(d_line.destination.kind, "stand_line")
        line_center = _center(d_line.destination.goal)
        self.assertAlmostEqual(line_center[0], 0.0)
        self.assertAlmostEqual(line_center[2], 5.5)

        # 3. Line unavailable, two ring points available -> selects ring closest to robot
        ring_body = Body(Vec3V0(-2.0, 64.0, 3.0), yaw=0.0, on_ground=True)
        ring_near = (-2.5, 64.0, 8.0)
        ring_far = (2.5, 64.0, 8.0)

        def only_two_ring(goal: GoalState) -> str:
            cx, _, cz = _center(goal)
            for rx, _, rz in (ring_near, ring_far):
                if math.hypot(cx - rx, cz - rz) < 0.05:
                    return "available"
            return "unavailable"

        d_ring = policy.decide(
            single.estimate, single, ring_body, None, satisfied=False, direct=True,
            surface_status=only_two_ring, sight=_clear,
        )
        self.assertIs(d_ring.status, StandStatus.NEW)
        self.assertEqual(d_ring.destination.kind, "stand_ring")
        rx, _, rz = _center(d_ring.destination.goal)
        self.assertAlmostEqual(rx, ring_near[0], places=4)
        self.assertAlmostEqual(rz, ring_near[2], places=4)

        # 4. Line & ring unavailable, platform at target available -> selects platform
        def only_platform(goal: GoalState) -> str:
            cx, _, cz = _center(goal)
            return "available" if math.hypot(cx - 0.0, cz - 8.0) < 0.05 else "unavailable"

        d_plat = policy.decide(
            single.estimate, single, body, None, satisfied=False, direct=True,
            surface_status=only_platform, sight=_clear,
        )
        self.assertIs(d_plat.status, StandStatus.NEW)
        self.assertEqual(d_plat.destination.kind, "platform")

        # 5. Everything unavailable -> UNAVAILABLE
        d_none = policy.decide(
            single.estimate, single, body, None, satisfied=False, direct=True,
            surface_status=lambda _goal: "unavailable", sight=_clear,
        )
        self.assertIs(d_none.status, StandStatus.UNAVAILABLE)
        self.assertIsNone(d_none.destination)

    def test_anchor_steady_keeps_same_destination_object(self):
        body = Body(Vec3V0(0.0, 64.0, 0.0), yaw=0.0, on_ground=True)
        track = self._track_with_trail([(1, (0.0, 64.0, 8.0))])
        policy = StandPolicy(_spec(standoff_source="line", track_moving_target=False))
        first = policy.decide(
            track.estimate, track, body, None, satisfied=False, direct=True,
            surface_status=lambda _goal: "available", sight=_clear,
        )
        self.assertIs(first.status, StandStatus.NEW)
        current = first.destination

        # Target nudges by 0.2 (< 0.5) while robot has moved closer
        track.observe(TargetSample(Vec3V0(0.2, 64.0, 8.0), "vision", 2, 2, True), None, 100_000_000)
        moved_body = Body(Vec3V0(0.0, 64.0, 3.0), yaw=0.0, on_ground=True)
        second = policy.decide(
            track.estimate, track, moved_body, current, satisfied=False, direct=True,
            surface_status=lambda _goal: "available", sight=_clear,
        )
        self.assertIs(second.status, StandStatus.KEEP)
        self.assertIs(second.destination, current)
        self.assertEqual(second.reason, "anchor_steady")

    def test_stale_motion_not_retained_when_target_becomes_still(self):
        body = Body(Vec3V0(0.0, 64.0, 0.0), yaw=0.0, on_ground=True)
        track = TargetTrack()
        for tick in range(1, 41):
            track.observe(TargetSample(Vec3V0(0.0, 64.0, 8.0), "vision", tick, tick, True), None, tick * 50_000_000)
        self.assertTrue(track.estimate.still)

        goal = standoff_region(Vec3V0(0.0, 64.0, 5.5), body.position, half_extent_blocks=0.5,
                               height=StandoffHeight.AT_STAND)
        stale_motion = GoalMotion((0.0, 64.0, 5.5), (0.0, 0.0, 0.1), 10, 1)
        current = Destination(goal, Vec3V0(0.0, 64.0, 8.0), "stand_line", "target_moved",
                              motion=stale_motion, target_still=False)

        policy = StandPolicy(_spec(standoff_source="line", track_moving_target=True))
        decision = policy.decide(
            track.estimate, track, body, current, satisfied=False, direct=True,
            surface_status=lambda _goal: "available", sight=_clear,
        )
        self.assertIs(decision.status, StandStatus.NEW)
        self.assertIsNotNone(decision.destination)
        self.assertIsNone(decision.destination.motion)
        self.assertTrue(decision.destination.target_still)

    def test_target_airborne_strips_motion_urgently_with_same_region(self):
        body = Body(Vec3V0(0.0, 64.0, 0.0), yaw=0.0, on_ground=True)
        track = self._track_with_trail([(1, (0.0, 64.0, 8.0))], on_ground=True)
        track.observe(TargetSample(Vec3V0(0.0, 65.2, 8.3), "vision", 2, 2, False), None, 100_000_000)

        goal = standoff_region(Vec3V0(0.0, 64.0, 5.5), body.position, half_extent_blocks=0.5,
                               height=StandoffHeight.AT_STAND)
        motion = GoalMotion((0.0, 64.0, 5.5), (0.0, 0.0, 0.15), 1, 1)
        current = Destination(goal, Vec3V0(0.0, 64.0, 8.0), "stand_line", "target_moved",
                              motion=motion, target_still=False)

        policy = StandPolicy(_spec(standoff_source="line", track_moving_target=True))
        decision = policy.decide(
            track.estimate, track, body, current, satisfied=False, direct=True,
            surface_status=lambda _goal: "available", sight=_clear,
        )
        self.assertIs(decision.status, StandStatus.NEW)
        self.assertEqual(decision.destination.goal, current.goal)
        self.assertIsNone(decision.destination.motion)
        self.assertTrue(decision.destination.urgent)
        self.assertEqual(decision.reason, "target_airborne")

    def test_near_unreachable_skips_matching_candidate(self):
        body = Body(Vec3V0(0.0, 64.0, 0.0), yaw=0.0, on_ground=True)
        track = self._track_with_trail([(1, (0.0, 64.0, 8.0))])
        policy = StandPolicy(_spec(standoff_source="line", track_moving_target=False))

        line_goal = standoff_region(Vec3V0(0.0, 64.0, 5.5), body.position, half_extent_blocks=0.5,
                                    height=StandoffHeight.AT_STAND)
        blocked_goal = standoff_region(Vec3V0(0.3, 64.4, 5.5), body.position, half_extent_blocks=0.5,
                                       height=StandoffHeight.AT_STAND)
        unreachable = (("stand_line", blocked_goal.region.as_tuple()),)
        self.assertTrue(near_unreachable(line_goal, unreachable))

        far_goal = standoff_region(Vec3V0(1.2, 64.0, 5.5), body.position, half_extent_blocks=0.5,
                                   height=StandoffHeight.AT_STAND)
        self.assertFalse(near_unreachable(far_goal, unreachable))

        decision = policy.decide(
            track.estimate, track, body, None, satisfied=False, direct=True,
            surface_status=lambda _goal: "available", sight=_clear, unreachable=unreachable,
        )
        self.assertIs(decision.status, StandStatus.NEW)
        self.assertNotEqual(decision.destination.kind, "stand_line")
        self.assertFalse(near_unreachable(decision.destination.goal, unreachable))

    def test_target_changed_level_produces_urgent_destination(self):
        body = Body(Vec3V0(0.0, 64.0, 0.0), yaw=0.0, on_ground=True)
        track = self._track_with_trail([(1, (0.0, 64.0, 8.0))])
        policy = StandPolicy(_spec(standoff_source="line", track_moving_target=False))
        first = policy.decide(
            track.estimate, track, body, None, satisfied=True, direct=True,
            surface_status=lambda _goal: "available", sight=_clear,
        )
        current = first.destination

        # Target climbs 1.0 block (> 0.6)
        track.observe(TargetSample(Vec3V0(0.0, 65.0, 8.0), "vision", 2, 2, True), None, 100_000_000)
        second = policy.decide(
            track.estimate, track, body, current, satisfied=True, direct=True,
            surface_status=lambda _goal: "available", sight=_clear,
        )
        self.assertIs(second.status, StandStatus.NEW)
        self.assertTrue(second.destination.urgent)
        self.assertEqual(second.destination.reason, "target_changed_level")
        self.assertAlmostEqual(_center(second.destination.goal)[1], 65.0)

    def test_distance_spec_immutable_and_set_spec_triggers_urgent_update(self):
        spec = _spec()
        with self.assertRaises(FrozenInstanceError):
            spec.stand_distance_blocks = 4.0

        body = Body(Vec3V0(0.0, 64.0, 0.0), yaw=0.0, on_ground=True)
        track = self._track_with_trail([(1, (0.0, 64.0, 8.0))])
        policy = StandPolicy(_spec(standoff_source="line", track_moving_target=False))
        first = policy.decide(
            track.estimate, track, body, None, satisfied=True, direct=True,
            surface_status=lambda _goal: "available", sight=_clear,
        )
        policy.set_spec(_spec(standoff_source="line", track_moving_target=False, stand_distance_blocks=4.0))
        second = policy.decide(
            track.estimate, track, body, first.destination, satisfied=True, direct=True,
            surface_status=lambda _goal: "available", sight=_clear,
        )
        self.assertIs(second.status, StandStatus.NEW)
        self.assertTrue(second.destination.urgent)
        self.assertEqual(second.destination.reason, "spec_change")
        self.assertAlmostEqual(_center(second.destination.goal)[2], 4.0)

    def test_max_stand_to_target_triggers_urgent_when_static_and_ignored_with_motion(self):
        body = Body(Vec3V0(0.0, 64.0, 0.0), yaw=0.0, on_ground=True)
        track = self._track_with_trail([(1, (3.0, 64.0, 0.0))])
        policy = StandPolicy(_spec(
            stand_distance_blocks=2.2, retreat_distance_blocks=None,
            standoff_source="line", track_moving_target=False,
            max_stand_to_target_blocks=3.0,
        ))
        first = policy.decide(
            track.estimate, track, body, None, satisfied=False, direct=True,
            surface_status=lambda _goal: "available", sight=_clear,
        )
        current = first.destination
        track.observe(TargetSample(Vec3V0(3.6, 64.0, 0.0), "vision", 2, 2, True), None, 100_000_000)
        out = policy.decide(
            track.estimate, track, body, current, satisfied=False, direct=True,
            surface_status=lambda _goal: "available", sight=_clear,
        )
        self.assertIs(out.status, StandStatus.NEW)
        self.assertTrue(out.destination.urgent)
        self.assertEqual(out.destination.reason, "stand_out_of_reach")

        moving_current = replace(
            current,
            motion=GoalMotion((0.8, 64.0, 0.0), (0.1, 0.0, 0.0), 1, 1),
            target_still=False,
        )
        moving_out = policy.decide(
            track.estimate, track, body, moving_current, satisfied=False, direct=True,
            surface_status=lambda _goal: "available", sight=_clear,
        )
        self.assertIs(moving_out.status, StandStatus.NEW)
        self.assertFalse(moving_out.destination.urgent)
        self.assertNotEqual(moving_out.destination.reason, "stand_out_of_reach")

    def test_occluded_line_candidate_skipped_for_ring_and_all_occluded_falls_back_to_platform(self):
        body = Body(Vec3V0(0.0, 64.0, 0.0), yaw=0.0, on_ground=True)
        track = self._track_with_trail([(1, (0.0, 64.0, 8.0))])
        policy = StandPolicy(_spec(standoff_source="line", track_moving_target=False))

        # Block only the line stand at (0, 64, 5.5) -> selects a visible ring stand.
        def line_blocked(stand: Vec3V0, _target: Vec3V0, _height: float) -> bool:
            return math.hypot(stand.x - 0.0, stand.z - 5.5) > 0.1

        d_ring = policy.decide(
            track.estimate, track, body, None, satisfied=False, direct=True,
            surface_status=lambda _goal: "available", sight=line_blocked,
        )
        self.assertIs(d_ring.status, StandStatus.NEW)
        self.assertEqual(d_ring.destination.kind, "stand_ring")

        # Also when line surface is needs_information but occluded, skips line and picks ring.
        d_ring_info = policy.decide(
            track.estimate, track, body, None, satisfied=False, direct=True,
            surface_status=lambda goal: (
                "needs_information" if math.hypot(_center(goal)[0], _center(goal)[2] - 5.5) < 0.1
                else "available"
            ),
            sight=line_blocked,
        )
        self.assertIs(d_ring_info.status, StandStatus.NEW)
        self.assertEqual(d_ring_info.destination.kind, "stand_ring")

        # Block every non-platform stand -> falls back to platform (platform ignores sight).
        d_plat = policy.decide(
            track.estimate, track, body, None, satisfied=False, direct=True,
            surface_status=lambda _goal: "available", sight=lambda *_: False,
        )
        self.assertIs(d_plat.status, StandStatus.NEW)
        self.assertEqual(d_plat.destination.kind, "platform")

    def test_current_stand_losing_sight_does_not_keep(self):
        body = Body(Vec3V0(0.0, 64.0, 5.5), yaw=0.0, on_ground=True)
        track = self._track_with_trail([(1, (0.0, 64.0, 8.0))])
        policy = StandPolicy(_spec(standoff_source="line", track_moving_target=False))
        first = policy.decide(
            track.estimate, track, body, None, satisfied=True, direct=True,
            surface_status=lambda _goal: "available", sight=_clear,
        )
        current = first.destination
        self.assertEqual(current.kind, "stand_line")

        # Current stand loses sight (wall placed in front) -> must not KEEP, even when satisfied/steady.
        def current_blocked(stand: Vec3V0, _target: Vec3V0, _height: float) -> bool:
            return math.hypot(stand.x - 0.0, stand.z - 5.5) > 0.1

        reselected = policy.decide(
            track.estimate, track, body, current, satisfied=True, direct=True,
            surface_status=lambda _goal: "available", sight=current_blocked,
        )
        self.assertIs(reselected.status, StandStatus.NEW)
        self.assertTrue(reselected.destination.urgent)
        self.assertEqual(reselected.destination.reason, "stand_invalid")
        self.assertEqual(reselected.destination.kind, "stand_ring")

    def test_target_airborne_keeps_within_half_block_and_reselects_beyond(self):
        body = Body(Vec3V0(0.0, 64.0, 0.0), yaw=0.0, on_ground=True)
        track = self._track_with_trail([(1, (0.0, 64.0, 8.0))], on_ground=True)
        policy = StandPolicy(_spec(standoff_source="line", track_moving_target=False))
        first = policy.decide(
            track.estimate, track, body, None, satisfied=False, direct=True,
            surface_status=lambda _goal: "available", sight=_clear,
        )
        current = first.destination

        # Airborne with horizontal move < 0.5 blocks -> KEEP current stand.
        track.observe(TargetSample(Vec3V0(0.0, 65.1, 8.3), "vision", 2, 2, False), None, 100_000_000)
        kept = policy.decide(
            track.estimate, track, body, current, satisfied=False, direct=True,
            surface_status=lambda _goal: "available", sight=_clear,
        )
        self.assertIs(kept.status, StandStatus.KEEP)
        self.assertIs(kept.destination, current)
        self.assertEqual(kept.reason, "target_airborne")

        # Airborne with horizontal move >= 0.5 blocks -> reselects on projected ground_y=64.0.
        track.observe(TargetSample(Vec3V0(2.0, 65.1, 8.0), "vision", 3, 3, False), None, 150_000_000)
        moved = policy.decide(
            track.estimate, track, body, current, satisfied=False, direct=True,
            surface_status=lambda _goal: "available", sight=_clear,
        )
        self.assertIs(moved.status, StandStatus.NEW)
        self.assertNotEqual(moved.destination.goal, current.goal)
        self.assertAlmostEqual(moved.destination.anchor.y, 64.0)
        self.assertAlmostEqual(_center(moved.destination.goal)[1], 64.0)


if __name__ == "__main__":
    unittest.main()
