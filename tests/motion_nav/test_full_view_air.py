"""Full-view native visual air uses the existing effective-exposure rules."""
import math
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from mc2p.motion_nav.runtime_adapter import NavigationObservationAdapter
from mc2p.motion_nav.world_model import (
    CellKnowledge, ObservationStamp, WorldKnowledge, WorldSessionId,
)
from tests.sim.backend import Scene
from tests.sim.native_vision import NativeVisionBackend


class FullViewAirSensorTests(unittest.TestCase):
    def air_positions(self, backend):
        cells = backend.visible_air_cells
        return {tuple(cells.origin[axis] + offset[axis] for axis in range(3))
                for offset in cells.offsets} if cells is not None else set()

    def backend(self, solids=None, *, enabled=True):
        scene = Scene(solids or {(x, 0, z): "minecraft:stone"
            for x in range(-18, 19) for z in range(-18, 19)},
            ((-18, 18), (0, 20), (-18, 18)))
        backend = NativeVisionBackend([100_000_000], scene, (.5, 1., .5),
                                      full_view_air=enabled)
        self.addCleanup(backend.close)
        return backend

    def test_one_frame_observes_feet_and_head_across_visible_ground(self):
        backend = self.backend()
        blocks, results = backend.sense((.5, 1., .5), 1.62, 0., 0.)
        air = self.air_positions(backend)
        for z in range(2, 16):
            for x in range(-14, 15):
                if abs(x) > z or math.hypot(x, z) > 15:
                    continue
                for y in (1, 2):
                    self.assertIn((x, y, z), air)
        self.assertNotIn((0, 1, -3), air)
        self.assertNotIn((0, 1, 18), air)
        self.assertEqual(results, [])
        self.assertFalse(any(block.sources == ("air_query",) for block in blocks))
        self.assertEqual(backend.full_view_air_stats["delta_air_count"], len(air))
        self.assertGreater(backend.full_view_air_stats["candidate_count"], len(air))
        self.assertGreaterEqual(backend.full_view_air_stats['native_total_ns'],
                                backend.full_view_air_stats['native_air_ns'])
        self.assertLessEqual(backend.full_view_air_stats['native_total_ns'],
                             backend.full_view_air_stats['native_ns'])

    def test_identical_frame_only_repeats_explicitly_requested_air(self):
        backend = self.backend()
        backend.sense((.5, 1., .5), 1.62, 0., 0.)
        first = self.air_positions(backend)
        self.assertTrue(first)
        _, second = backend.sense((.5, 1., .5), 1.62, 0., 0., ((0, 2, 3),))
        self.assertEqual([row["position"] for row in second], [[0, 2, 3]])
        self.assertEqual(backend.full_view_air_stats["delta_air_count"], 0)
        backend.episode = "next-world-session"
        backend.sense((.5, 1., .5), 1.62, 0., 0.)
        self.assertEqual(first, self.air_positions(backend))

    def test_reported_air_cache_survives_nearby_turn_away_and_return(self):
        backend = self.backend()
        backend.sense((.5, 1., .5), 1.62, 0., 0.)
        first = self.air_positions(backend)
        backend.sense((.5, 1., .5), 1.62, 180., 0.)
        backend.sense((.5, 1., .5), 1.62, 0., 0.)
        self.assertIn((0, 2, 3), first)
        self.assertNotIn((0, 2, 3), self.air_positions(backend))
        self.assertGreater(backend.full_view_air_stats['cache_hit_count'], 0)

    def test_cache_retention_uses_section_box_distance_to_body(self):
        backend = self.backend()
        target = (0, 2, 3)
        backend.sense((.5, 1., .5), 1.62, 0., 0.)
        backend.sense((47.5, 1., .5), 1.62, 0., 0.)
        backend.sense((.5, 1., .5), 1.62, 0., 0.)
        self.assertNotIn(target, self.air_positions(backend))
        backend.sense((48.5, 1., .5), 1.62, 0., 0.)
        backend.sense((.5, 1., .5), 1.62, 0., 0.)
        self.assertIn(target, self.air_positions(backend))

    def test_chunk_unload_discards_reported_air_before_reload(self):
        backend = self.backend()
        backend.sense((.5, 1., .5), 1.62, 0., 0.)
        self.assertIn((0, 2, 3), self.air_positions(backend))
        backend.set_loaded_chunks(set())
        backend.sense((.5, 1., .5), 1.62, 0., 0.)
        self.assertEqual(self.air_positions(backend), set())
        backend.set_loaded_chunks(None)
        backend.sense((.5, 1., .5), 1.62, 0., 0.)
        self.assertIn((0, 2, 3), self.air_positions(backend))

    def test_body_air_fact_invalidates_reported_air_cache(self):
        backend = self.backend()
        target = (0, 2, 3)
        backend.sense((.5, 1., .5), 1.62, 0., 0.)
        blocks, _ = backend.sense((.5, 1., 3.5), 1.62, 0., 0.)
        self.assertIn(target, {block.position for block in blocks if 'body_contact' in block.sources})
        backend.sense((.5, 1., .5), 1.62, 0., 0.)
        self.assertIn(target, self.air_positions(backend))

    def test_revisit_restores_air_after_world_memory_eviction(self):
        backend = self.backend()
        target = (0, 2, 3)
        backend.sense((.5, 1., .5), 1.62, 0., 0.)
        self.assertIn(target, self.air_positions(backend))
        session = WorldSessionId("episode-test")
        world = WorldKnowledge(session, max_known_cells=1)
        world.confirm_air(ObservationStamp(session, 1, 1, "clock", 1), (target,))
        self.assertIs(world.view().cell(target).knowledge, CellKnowledge.AIR)
        backend.sense((100.5, 1., 100.5), 1.62, 0., 0.)
        result = world.confirm_air(ObservationStamp(session, 2, 2, "clock", 2),
                                   ((100, 2, 103),))
        self.assertIn(target, result.evicted_positions)
        self.assertIs(world.view().cell(target).knowledge, CellKnowledge.UNKNOWN)
        backend.sense((.5, 1., .5), 1.62, 0., 0.)
        positions = self.air_positions(backend)
        self.assertIn(target, positions)
        world.confirm_air(ObservationStamp(session, 3, 3, "clock", 3),
                          tuple(sorted(positions & {target})))
        self.assertIs(world.view().cell(target).knowledge, CellKnowledge.AIR)

    def test_wall_hides_air_and_visible_block_replaces_air(self):
        backend = self.backend()
        backend.sense((.5, 1., .5), 1.62, 0., 0.)
        self.assertIn((0, 2, 3), self.air_positions(backend))

        backend.scene.solids.update({(x, y, 3): "minecraft:stone"
                                    for x in range(-18, 19) for y in range(1, 10)})
        backend._build_truth()
        blocks, results = backend.sense((.5, 1., .5), 1.62, 0., 0.)
        self.assertIn((0, 2, 3), {block.position for block in blocks
                                if "surface_depth" in block.sources})
        self.assertNotIn([0, 2, 3], [row["position"] for row in results])
        # A new session removes old knowledge, exposing any illegal wall leak.
        backend.episode = "wall-session"
        _, fresh = backend.sense((.5, 1., .5), 1.62, 0., 0.)
        self.assertNotIn([0, 2, 4], [row["position"] for row in fresh])
        self.assertNotIn([0, 2, -3], [row["position"] for row in fresh])
        del backend.scene.solids[(0, 2, 3)]
        backend._build_truth()
        backend.sense((.5, 1., .5), 1.62, 0., 0.)
        self.assertIn((0, 2, 3), self.air_positions(backend))

    def test_failed_automatic_visibility_is_retried_after_occluder_disappears(self):
        solids = {(x, 0, z): "minecraft:stone"
                  for x in range(-18, 19) for z in range(-18, 19)}
        wall = {(x, y, 3): "minecraft:stone" for x in range(-18, 19) for y in range(1, 10)}
        solids.update(wall)
        backend = self.backend(solids)
        backend.sense((.5, 1., .5), 1.62, 0., 0.)
        self.assertNotIn((0, 2, 4), self.air_positions(backend))
        for cell in wall:
            del backend.scene.solids[cell]
        backend._build_truth()
        backend.sense((.5, 1., .5), 1.62, 0., 0.)
        self.assertIn((0, 2, 4), self.air_positions(backend))

    def test_reset_restarts_incremental_air_for_same_backend(self):
        backend = self.backend()
        backend.sense((.5, 1., .5), 1.62, 0., 0.)
        first = self.air_positions(backend)
        _, repeated = backend.sense((.5, 1., .5), 1.62, 0., 0.)
        self.assertEqual(repeated, [])
        with patch("mc2p.contracts.observation_v3.SIM_FULL_VIEW_AIR", True):
            result = backend.reset(SimpleNamespace(request_id="reset-next",
                                                   episode_id="next-world"))
        # reset itself samples an observation; that first observation must
        # carry the previously known air into the new world's initial state.
        reported = self.air_positions(backend)
        self.assertEqual(reported, first)

    def test_first_observation_ingests_visible_ground_air_and_preserves_unknown(self):
        for with_wall in (False, True):
            with self.subTest(wall=with_wall), patch(
                    "mc2p.contracts.observation_v3.SIM_FULL_VIEW_AIR", True):
                solids = {(x, 0, z): "minecraft:stone"
                          for x in range(-18, 19) for z in range(-18, 19)}
                if with_wall:
                    solids.update({(x, y, 3): "minecraft:stone"
                                   for x in range(-18, 19) for y in range(1, 10)})
                backend = self.backend(solids, enabled=None)
                frame = NavigationObservationAdapter().ingest(backend.observation())
                if with_wall:
                    for y in (1, 2):
                        self.assertIs(frame.world.cell((0, y, 4)).knowledge,
                                      CellKnowledge.UNKNOWN)
                        self.assertIs(frame.world.cell((0, y, 3)).knowledge,
                                      CellKnowledge.BLOCK)
                        self.assertIs(frame.world.cell((0, y, 2)).knowledge,
                                      CellKnowledge.AIR)
                else:
                    for z in range(2, 16):
                        for x in range(-14, 15):
                            if abs(x) > z or math.hypot(x, z) > 15:
                                continue
                            for y in (1, 2):
                                fact = frame.world.cell((x, y, z))
                                self.assertIs(fact.knowledge, CellKnowledge.AIR)
                                self.assertIsNone(fact.visual_air_evidence)
                for y in (1, 2):
                    self.assertIs(frame.world.cell((0, y, -3)).knowledge,
                                  CellKnowledge.UNKNOWN)
                    self.assertIs(frame.world.cell((0, y, 18)).knowledge,
                                  CellKnowledge.UNKNOWN)

    def test_disabled_sensor_only_processes_requested_air(self):
        backend = self.backend(enabled=False)
        _, results = backend.sense((.5, 1., .5), 1.62, 0., 0.)
        self.assertEqual(results, [])
        _, requested = backend.sense((.5, 1., .5), 1.62, 0., 0., ((0, 2, 3),))
        self.assertEqual([row["position"] for row in requested], [[0, 2, 3]])


if __name__ == "__main__":
    unittest.main()
