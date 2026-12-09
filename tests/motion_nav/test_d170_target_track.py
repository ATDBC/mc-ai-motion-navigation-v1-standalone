"""Unit tests for D170 TargetTrack and support_under."""
from __future__ import annotations

import math
import unittest

from mc2p.contracts.observation import Vec3V0
from mc2p.motion_nav.world_model import (
    Aabb, BlockGeometry, CellFact, CellKnowledge, ObservationStamp,
    UNKNOWN_CELL, WorldSessionId,
)
from mc2p.skills.target_track import (
    GroundStatus, TargetSample, TargetTrack, support_under,
)

STAMP = ObservationStamp(WorldSessionId("d170-track"), 1, 1, "test-clock", 100_000_000)
SOLID = CellFact(CellKnowledge.BLOCK, STAMP, BlockGeometry.full_cube("minecraft:stone"))
SLAB = CellFact(
    CellKnowledge.BLOCK,
    STAMP,
    BlockGeometry("minecraft:stone_slab", "boxes", (Aabb(0.0, 0.0, 0.0, 1.0, 0.5, 1.0),)),
)
AIR = CellFact(CellKnowledge.AIR, STAMP)


class _FakeWorld:
    def __init__(self, cells: dict[tuple[int, int, int], CellFact] | None = None,
                 default: CellFact = UNKNOWN_CELL) -> None:
        self._cells = {} if cells is None else dict(cells)
        self._default = default

    def cell(self, pos: tuple[int, int, int]) -> CellFact:
        return self._cells.get(pos, self._default)


class TargetTrackTests(unittest.TestCase):
    def test_standing_on_solid_block_and_half_slab(self):
        solid_world = _FakeWorld({(0, 63, 0): SOLID})
        status, ground_y = support_under(solid_world, Vec3V0(0.5, 64.0, 0.5))
        self.assertIs(status, GroundStatus.STANDING)
        self.assertEqual(ground_y, 64.0)

        slab_world = _FakeWorld({(0, 64, 0): SLAB})
        status, ground_y = support_under(slab_world, Vec3V0(0.5, 64.5, 0.5))
        self.assertIs(status, GroundStatus.STANDING)
        self.assertEqual(ground_y, 64.5)

    def test_known_air_is_airborne_and_unknown_is_unknown_support(self):
        air_world = _FakeWorld(default=AIR)
        status, ground_y = support_under(air_world, Vec3V0(0.5, 64.0, 0.5))
        self.assertIs(status, GroundStatus.AIRBORNE)
        self.assertIsNone(ground_y)

        unknown_world = _FakeWorld(default=UNKNOWN_CELL)
        status, ground_y = support_under(unknown_world, Vec3V0(0.5, 64.0, 0.5))
        self.assertIs(status, GroundStatus.UNKNOWN_SUPPORT)
        self.assertIsNone(ground_y)

    def test_unknown_support_vertical_delta_classifies_airborne_vs_unknown(self):
        world = _FakeWorld(default=UNKNOWN_CELL)
        track = TargetTrack()
        first = track.observe(
            TargetSample(Vec3V0(0.5, 64.0, 0.5), "nameplate", 1, 1, None), world, 100_000_000,
        )
        self.assertIs(first.ground_status, GroundStatus.UNKNOWN_SUPPORT)

        steady = track.observe(
            TargetSample(Vec3V0(0.5, 64.0, 0.5), "nameplate", 2, 2, None), world, 150_000_000,
        )
        self.assertIs(steady.ground_status, GroundStatus.UNKNOWN_SUPPORT)

        moving_y = track.observe(
            TargetSample(Vec3V0(0.5, 64.1, 0.5), "nameplate", 3, 3, None), world, 200_000_000,
        )
        self.assertIs(moving_y.ground_status, GroundStatus.AIRBORNE)
        self.assertIsNone(moving_y.ground_y)

    def test_anchor_keeps_platform_floor_while_falling_then_updates_on_landing(self):
        world = _FakeWorld({(0, 103, 0): SOLID, (0, 99, 0): SOLID}, default=AIR)
        track = TargetTrack()
        top = track.observe(
            TargetSample(Vec3V0(0.5, 104.0, 0.5), "vision", 1, 1, True), world, 100_000_000,
        )
        self.assertIs(top.ground_status, GroundStatus.STANDING)
        self.assertEqual(top.anchor.y, 104.0)

        for seq, y in ((2, 103.4), (3, 102.2), (4, 100.8)):
            falling = track.observe(
                TargetSample(Vec3V0(0.5, y, 0.5), "vision", seq, seq, False),
                world, 100_000_000 + seq * 50_000_000,
            )
            self.assertIs(falling.ground_status, GroundStatus.AIRBORNE)
            self.assertEqual(falling.anchor.y, 104.0)

        landed = track.observe(
            TargetSample(Vec3V0(0.5, 100.0, 0.5), "vision", 5, 5, True), world, 350_000_000,
        )
        self.assertIs(landed.ground_status, GroundStatus.STANDING)
        self.assertEqual(landed.anchor.y, 100.0)

    def test_source_switch_nameplate_to_vision_at_same_position_keeps_position_and_anchor(self):
        world = _FakeWorld({(2, 63, 4): SOLID}, default=AIR)
        track = TargetTrack()
        pos = Vec3V0(2.5, 64.0, 4.5)
        from_nameplate = track.observe(
            TargetSample(pos, "nameplate", 1, 1, None), world, 100_000_000,
        )
        from_vision = track.observe(
            TargetSample(pos, "vision", 2, 2, True), world, 150_000_000,
        )
        self.assertEqual(from_nameplate.position, pos)
        self.assertEqual(from_vision.position, from_nameplate.position)
        self.assertEqual(from_vision.anchor, from_nameplate.anchor)
        self.assertEqual(from_vision.ground_y, from_nameplate.ground_y)
        self.assertEqual(from_nameplate.source, "nameplate")
        self.assertEqual(from_vision.source, "vision")

    def test_still_requires_forty_ticks_and_bounded_displacement(self):
        world = _FakeWorld(default=SOLID)
        track = TargetTrack()
        for tick in range(1, 40):
            est = track.observe(
                TargetSample(Vec3V0(0.5 + tick * 0.01, 64.0, 0.5), "vision", tick, tick, True),
                world, tick * 50_000_000,
            )
            self.assertFalse(est.still)
        est = track.observe(
            TargetSample(Vec3V0(0.5 + 40 * 0.01, 64.0, 0.5), "vision", 40, 40, True),
            world, 40 * 50_000_000,
        )
        self.assertTrue(est.still)

        moving = TargetTrack()
        for tick in range(1, 41):
            est = moving.observe(
                TargetSample(Vec3V0(0.5 + tick * 0.05, 64.0, 0.5), "vision", tick, tick, True),
                world, tick * 50_000_000,
            )
        self.assertFalse(est.still)

    def test_multiple_sequences_per_tick_still_require_forty_distinct_ticks(self):
        world = _FakeWorld(default=SOLID)
        track = TargetTrack()
        seq = 0
        for tick in range(1, 41):
            for _ in range(2):
                seq += 1
                track.observe(
                    TargetSample(Vec3V0(10.0, 64.0, 0.0), "vision", seq, tick, True),
                    world, seq * 25_000_000,
                )
            if tick == 20:
                self.assertEqual(len(track.positions), 40)
                self.assertFalse(track.still)
        self.assertEqual(len(track.positions), 80)
        self.assertTrue(track.still)

    def test_duplicate_sequence_ignored_and_skipped_ticks_compute_real_velocity(self):
        world = _FakeWorld(default=SOLID)
        track = TargetTrack()
        track.observe(TargetSample(Vec3V0(0.5, 64.0, 4.6), "vision", 10, 1, True), world, 100_000_000)
        est = track.observe(TargetSample(Vec3V0(0.5, 64.0, 5.2), "vision", 11, 7, True), world, 400_000_000)
        self.assertAlmostEqual(est.velocity_blocks_per_tick[0], 0.0)
        self.assertAlmostEqual(est.velocity_blocks_per_tick[1], 0.1)
        saved_positions = track.positions
        saved_trail = track.trail.points

        dup = track.observe(TargetSample(Vec3V0(0.5, 64.0, 9.9), "vision", 11, 20, True), world, 900_000_000)
        self.assertEqual(track.positions, saved_positions)
        self.assertEqual(track.trail.points, saved_trail)
        self.assertEqual(dup.sample_movement_tick, 7)
        self.assertAlmostEqual(math.hypot(*dup.velocity_blocks_per_tick), 0.1)


if __name__ == "__main__":
    unittest.main()
