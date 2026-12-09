"""Surface air must be re-emitted after an unseen edit or a demo scene reset."""

from dataclasses import replace
from functools import partial
import math
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from mc2p.motion_nav.runtime_adapter import NavigationObservationAdapter
from mc2p.motion_nav.world_model import CellKnowledge
from mc2p.runtime.player_runtime_v1 import PlayerRuntimeV1
from mc2p.skills.gaze_arbiter import GazeKind
from mc2p.skills.known_world_follow_driver import KnownWorldFollowStatus
from tests.motion_nav import test_d157_follow_lost_search as follow_fixture
from tests.motion_nav.test_d157_follow_nameplate import demo_scene
from tests.sim.native_vision import NativeVisionBackend


SCENE_BOUNDS = (-12, 12, -2, 8, -12, 12)
EAST_STAIRS_BOUNDS = (0, 6, 0, 2, 4, 6)


def visible_air(snapshot):
    air = snapshot.perception.value.visible_air_cells
    return {tuple(origin + delta for origin, delta in zip(air.origin, offset))
            for offset in air.offsets}


class SurfaceAirEditTests(unittest.TestCase):
    def test_unseen_place_and_break_resends_air(self):
        spec = demo_scene("flat").scenario
        backend = NativeVisionBackend(
            [follow_fixture.NOW], spec.scene.with_floor(), spec.start, spec.yaw_degrees,
            full_view_air=True,
        )
        self.addCleanup(backend.close)
        adapter = NavigationObservationAdapter()
        cell = (0, 1, 4)

        def observe(yaw):
            backend.state = replace(backend.state, yaw_radians=math.radians(yaw))
            backend.sequence += 1
            backend.clock[0] += 50_000_000
            snapshot = backend.observation()
            return visible_air(snapshot), adapter.ingest(snapshot)

        air, frame = observe(0)
        self.assertIn(cell, air)
        self.assertIs(frame.world.cell(cell).knowledge, CellKnowledge.AIR)
        air, frame = observe(180)
        self.assertNotIn(cell, air)
        self.assertIn(cell, backend._reported_air)

        backend.scene.solids[cell] = "minecraft:stone"
        backend.notify_block_changed(cell)
        backend.scene.solids.pop(cell)
        backend.notify_block_changed(cell)
        adapter.snapshot_world_port.invalidate(frame.body.stamp, (cell,))
        self.assertIs(adapter.snapshot_world_port.view().cell(cell).knowledge, CellKnowledge.UNKNOWN)

        air, frame = observe(0)
        self.assertIn(cell, air)
        self.assertIs(frame.world.cell(cell).knowledge, CellKnowledge.AIR)


class ForgetBoundsTests(unittest.TestCase):
    def test_forget_releases_only_query_cooldowns_within_inclusive_bounds(self):
        adapter = NavigationObservationAdapter()
        adapter.ingest(follow_fixture.observation(1))
        inside, outside = (12, 8, 12), (13, 8, 12)
        positions = (inside, outside)
        for include_known in (False, True):
            request, _ = adapter.air_request(positions, include_known=include_known)
            self.assertEqual(request.air_positions, positions)
            request, _ = adapter.air_request(positions, include_known=include_known)
            self.assertEqual(request.air_positions, ())

        adapter.forget_bounds(SCENE_BOUNDS)

        for include_known in (False, True):
            request, _ = adapter.air_request(positions, include_known=include_known)
            self.assertEqual(request.air_positions, (inside,))


class SurfaceAirSceneResetTests(follow_fixture.FollowVisionCase):
    def test_flat_survey_then_stairs_resends_east_air_and_follows_upstairs(self):
        flat = demo_scene("flat").scenario
        stairs = demo_scene("stairs", target=(-0.5, 4.0, 6.5), yaw=-90.0)
        reset = PlayerRuntimeV1.reset
        spawn_tick = None
        known_east_air = None

        def observe(runtime, deadline_ns, *, look=None):
            if look is not None:
                self.backend.state = replace(
                    self.backend.state, yaw_radians=math.radians(look[0]),
                    pitch_radians=math.radians(look[1]),
                )
            result = runtime.step(follow_fixture._task(deadline_ns), follow_fixture.PROFILE, deadline_ns)
            self.assertIsNone(result.report.failure)
            return result.observation

        def reset_from_flat(runtime, request):
            nonlocal spawn_tick, known_east_air
            backend = self.backend
            stairs_scene, stairs_spawn = backend.scene, backend.state
            stage = (0.5, 100.0, 0.5)
            backend.scene = flat.scene.with_floor()
            backend._build_truth()
            backend.state = backend._initial_state(flat.start, flat.yaw_degrees)
            result = reset(runtime, request)
            self.assertTrue(result.succeeded)
            deadline = self.clock[0] + 2_000_000_000
            for angle in range(45, 361, 45):
                observe(runtime, deadline, look=(angle, 27 if angle < 360 else 0))

            adapter = runtime.navigation_observation_adapter
            prior_east_air = {cell for cell, fact in adapter.latest_frame.world.known_cells(EAST_STAIRS_BOUNDS)
                              if fact.knowledge is CellKnowledge.AIR}
            self.assertTrue(prior_east_air)
            self.assertTrue(prior_east_air <= backend._reported_air)

            backend.scene = replace(backend.scene, volume=((-2, 2), (99, 103), (-2, 2)))
            backend.scene.solids[(0, 99, 0)] = "minecraft:stone"
            backend._build_truth()
            backend.state = backend._initial_state(stage, 0)
            observe(runtime, deadline)
            self.assertEqual(backend.state.position, stage)
            self.assertTrue(prior_east_air.isdisjoint(backend._reported_air))
            adapter.forget_bounds(SCENE_BOUNDS)
            self.assertFalse(adapter.snapshot_world_port.view().known_cells(SCENE_BOUNDS))

            backend.scene = stairs_scene
            backend._build_truth()
            backend.state = stairs_spawn
            first_frame = observe(runtime, deadline)
            spawn_tick = backend.movement_tick
            self.assertFalse(first_frame.perception.value.visible_player_nameplates)
            world = adapter.latest_frame.world
            east_air = {cell for cell, fact in world.known_cells(EAST_STAIRS_BOUNDS)
                        if fact.knowledge is CellKnowledge.AIR}
            known_east_air = len(east_air)
            self.assertGreater(known_east_air, 0)
            self.assertTrue(east_air & prior_east_air)
            self.assertTrue(east_air <= visible_air(first_frame))
            return result

        with patch.object(PlayerRuntimeV1, "reset", reset_from_flat):
            self.start_scene(
                stairs, move_player=False, pitch=0.,
                expected_start_status=KnownWorldFollowStatus.NEEDS_TARGET_OBSERVATION,
            )
        saw_scan = False
        for _ in range(32):
            result = self.step()
            if self.follow.gaze.last_kind is GazeKind.SCAN:
                saw_scan = True
            if self.follow.last_target_source == "nameplate":
                break
        self.assertTrue(saw_scan)
        self.assertEqual(self.follow.last_target_source, "nameplate")

        first_step_tick = None
        settled_ticks = 0

        def settled(result):
            nonlocal first_step_tick, settled_ticks
            state = self.backend.state
            x, y, z = state.position
            if first_step_tick is None and state.on_ground and 4 <= x < 7 and y == 1. and 1 <= z < 2:
                first_step_tick = self.backend.movement_tick - spawn_tick
            settled_ticks = settled_ticks + 1 if self.settled_with_player(result) and state.on_ground else 0
            return settled_ticks >= 3

        self.run_until(settled, 120 - (self.backend.movement_tick - spawn_tick))
        min_x = min(self.backend.state.position[0], *(row[1][0] for row in self.rows))
        arrival_tick = self.backend.movement_tick - spawn_tick
        print(f"\nstairs air resync: known_east_air={known_east_air}, min_x={min_x:.3f}, "
              f"first_step_tick={first_step_tick}, arrival_tick={arrival_tick}")
        # D170 + Amend 1 §1: without a nameplate->platform special case and with 36°/tick
        # opening scan, exploration briefly checks x~-2.06 before taking the east stairs
        # (first_step_tick=62, still arriving upstairs within 120 ticks).
        self.assertGreaterEqual(min_x, -2.5)
        self.assertIsNotNone(first_step_tick)
        self.assertLessEqual(first_step_tick, 65)
        self.assertLessEqual(arrival_tick, 120)
