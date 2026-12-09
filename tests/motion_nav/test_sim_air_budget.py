"""Automatic-air quotas defer unknown cells and complete a fixed legal view."""
import math
from pathlib import Path
import re
import unittest

from mc2p.motion_nav.runtime_adapter import NavigationObservationAdapter
from tests.sim.backend import Scene
from tests.sim.native_vision import DEFAULT_AUTOMATIC_AIR_BUDGET, NativeVisionBackend


class SimAirBudgetTests(unittest.TestCase):
    def backend(self, budget, *, loaded_chunks=None):
        scene = Scene({(x, 0, z): 'minecraft:stone' for x in range(-18, 19) for z in range(-18, 19)},
                      ((-18, 18), (0, 20), (-18, 18)))
        backend = NativeVisionBackend([100_000_000], scene, (.5, 1., .5),
            full_view_air=True, automatic_air_budget=budget, loaded_chunks=loaded_chunks)
        self.addCleanup(backend.close)
        return backend

    @staticmethod
    def air(backend):
        cells = backend.visible_air_cells
        return {tuple(cells.origin[i]+offset[i] for i in range(3)) for offset in cells.offsets}

    def test_default_quota_matches_the_production_java_source(self):
        root = Path(__file__).resolve().parents[2]
        source = (root/'mc2p/backends/runtime_overlays/mc121_surface/com/mc2p/surface/SurfaceSensor.java').read_text(encoding='utf-8')
        expression = re.search(r'DEFAULT_AUTOMATIC_AIR_BUDGET\s*=\s*([^;]+);', source).group(1).strip()
        expected = 34**3+128 if expression == 'SurfaceAirCandidates.CAPACITY' else int(expression.replace('_', ''))
        self.assertEqual(DEFAULT_AUTOMATIC_AIR_BUDGET, expected)

    def test_horizontal_bucket_prefers_nearer_cube_and_has_no_pitch_key(self):
        eye = (.5, 2.5, .5)
        cells = [(0, 2, 12), (0, 2, 3), (1, 2, 3), (0, 9, 0), (0, -5, 0)]
        ordered = sorted(cells, key=lambda cell: NativeVisionBackend._automatic_priority(cell, eye, 0.))
        self.assertLess(ordered.index((0, 2, 3)), ordered.index((0, 2, 12)))
        self.assertLess(ordered.index((0, 2, 12)), ordered.index((1, 2, 3)))
        self.assertEqual(NativeVisionBackend._automatic_priority((0, 9, 0), eye, 0.)[0], 0)
        self.assertEqual(NativeVisionBackend._automatic_priority((0, -5, 0), eye, 0.)[0], 0)

    def test_unloaded_frame_does_not_consume_first_loaded_exemption(self):
        backend = self.backend(1, loaded_chunks=set())
        backend.sense((.5, 1., .5), 1.62, 0., 0.)
        self.assertEqual(backend.full_view_air_stats['native_calls'], 0)
        self.assertEqual(self.air(backend), set())
        backend.set_loaded_chunks(None)
        backend.sense((.5, 1., .5), 1.62, 0., 0.)
        self.assertTrue(backend.full_view_air_stats['air_first_frame_unlimited'])
        self.assertGreater(len(self.air(backend)), 1)
        self.assertGreater(backend.full_view_air_stats['air_exact_count'], 1)
        self.assertEqual(backend.full_view_air_stats['air_deferred_count'], 0)

    def test_ordinary_and_sharp_turns_keep_the_same_quota(self):
        backend = self.backend(16)
        backend.sense((.5, 1., .5), 1.62, 0., 0.)
        backend.sense((.5, 1., .5), 1.62, 36., 0.)
        self.assertEqual(backend.full_view_air_stats['frame_phase'], 'normal_turn')
        self.assertEqual(backend.full_view_air_stats['air_automatic_budget'], 16)
        self.assertLessEqual(backend.full_view_air_stats['air_exact_count'], 16)
        backend.sense((.5, 1., .5), 1.62, 126., 0.)
        self.assertEqual(backend.full_view_air_stats['frame_phase'], 'sharp_turn')
        self.assertEqual(backend.full_view_air_stats['air_automatic_budget'], 16)

    def test_phase_classification_uses_wrapped_yaw_and_pitch_change(self):
        phase = NativeVisionBackend._turn_phase
        self.assertEqual(phase(None, 0., 0.), 'first')
        self.assertEqual(phase((0., 0.), 1., .5), 'steady')
        self.assertEqual(phase((0., 0.), 0., 36.), 'normal_turn')
        self.assertEqual(phase((179., 0.), -179., 0.), 'normal_turn')
        self.assertEqual(phase((0., 0.), 36.1, 0.), 'sharp_turn')

    def test_pose_change_discards_failed_partial_view_without_caching_deferred(self):
        backend = self.backend(0)
        backend.sense((.5, 1., .5), 1.62, 0., 0.)
        for index in range(3):
            backend.sense((.5+index*.01, 1., .5), 1.62, 36., 0.)
            self.assertFalse(backend.full_view_air_stats['visibility_reused'])
            self.assertEqual(backend.full_view_air_stats['native_calls'], 1)
            self.assertGreater(backend.full_view_air_stats['air_deferred_count'], 0)
            self.assertFalse(self.air(backend).intersection(backend.deferred_air_positions))

    def test_fixed_view_completes_all_deferred_cells_without_starvation(self):
        baseline, backend = self.backend(-1), self.backend(128)
        for sensor in (baseline, backend):
            sensor.sense((.5, 1., .5), 1.62, 0., 0.)
            sensor.sense((.5, 1., .5), 1.62, 36., 0.)
        expected, reported = self.air(baseline), self.air(backend)
        first_deferred = backend.full_view_air_stats['air_deferred_count']
        self.assertGreater(first_deferred, 0)
        self.assertFalse(reported.intersection(backend.deferred_air_positions))
        for _ in range(math.ceil(backend.full_view_air_stats['candidate_count']/128)+1):
            if not backend.full_view_air_stats['air_deferred_count']:
                break
            backend.sense((.5, 1., .5), 1.62, 36., 0.)
            self.assertLessEqual(backend.full_view_air_stats['air_exact_count'], 128)
            reported.update(self.air(backend))
        self.assertFalse(backend.full_view_air_stats['completion_pending'])
        self.assertEqual(reported, expected)
        backend.sense((.5, 1., .5), 1.62, 36., 0.)
        self.assertEqual(backend.full_view_air_stats['native_calls'], 0)

    def test_explicit_cached_air_always_returns_fresh_complete_evidence(self):
        backend = self.backend(0)
        adapter = NavigationObservationAdapter()
        adapter.ingest(backend.observation())
        for sequence in (1, 2):
            backend.sequence = sequence
            frame = adapter.ingest(backend.observation(air_positions=((0, 2, 3),)))
            evidence = frame.world.cell((0, 2, 3)).visual_air_evidence
            self.assertEqual(evidence.stamp.sequence_id, sequence)
            self.assertIsInstance(evidence.lower_region_visible, bool)
            self.assertEqual(backend.full_view_air_stats['native_calls'], 1)
            self.assertEqual(backend.full_view_air_stats['air_exact_count'], 0)

    def test_session_restarts_first_frame_and_unload_invalidates_partial_view(self):
        backend = self.backend(1)
        backend.sense((.5, 1., .5), 1.62, 0., 0.)
        backend.sense((.5, 1., .5), 1.62, 36., 0.)
        self.assertGreater(backend.full_view_air_stats['air_deferred_count'], 0)
        backend.set_loaded_chunks(set())
        backend.sense((.5, 1., .5), 1.62, 36., 0.)
        self.assertEqual(self.air(backend), set())
        backend.set_loaded_chunks(None)
        backend.sense((.5, 1., .5), 1.62, 36., 0.)
        self.assertFalse(backend.full_view_air_stats['air_first_frame_unlimited'])
        self.assertGreater(backend.full_view_air_stats['air_deferred_count'], 0)
        backend.episode = 'new-session'
        backend.sense((.5, 1., .5), 1.62, 36., 0.)
        self.assertTrue(backend.full_view_air_stats['air_first_frame_unlimited'])
        self.assertEqual(backend.full_view_air_stats['air_deferred_count'], 0)


if __name__ == '__main__':
    unittest.main()
