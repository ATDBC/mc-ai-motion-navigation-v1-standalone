"""A1 uses loaded full occluders and preserves every core-visible automatic cell."""
from itertools import product
import json
import math
from pathlib import Path
import unittest

import numpy as np

from mc2p.motion_nav.geometry import Aabb
from mc2p.motion_nav.world_model import BlockGeometry
from tests.sim.backend import SLAB_ID, Scene
from tests.sim.native_vision import NativeVisionBackend


class FenceScene(Scene):
    def geometry(self, block_id):
        if block_id == 'minecraft:oak_fence':
            return BlockGeometry(block_id, 'boxes', (Aabb(.375, 0, .375, .625, 1, .625),))
        return super().geometry(block_id)


class SimAirA1Tests(unittest.TestCase):
    def backend(self, scene, *, loaded_chunks=None):
        backend = NativeVisionBackend([100_000_000], scene, (.5, 1., .5),
            full_view_air=True, automatic_air_budget=-1, loaded_chunks=loaded_chunks)
        self.addCleanup(backend.close)
        return backend

    def shell(self, gate='minecraft:stone', *, loaded_chunks=None, seed_solid=False):
        seed = (0, 2, 0)
        solids = {(x, y+2, z): 'minecraft:stone' for x, y, z in product((-1, 0, 1), repeat=3)
                  if (x, y, z) != (0, 0, 0)}
        if gate is None:
            del solids[1, 2, 0]
        else:
            solids[1, 2, 0] = gate
        if seed_solid:
            solids[seed] = 'minecraft:stone'
        return self.backend(FenceScene(solids, ((-2, 2), (0, 5), (-2, 2))), loaded_chunks=loaded_chunks)

    @staticmethod
    def domain():
        return list(product(range(-2, 3), range(0, 5), range(-2, 3)))

    def test_full_cube_and_current_leaves_seal_but_partial_glass_unknown_pass(self):
        for material, reachable in (('minecraft:stone', False), ('minecraft:oak_leaves', False),
                                    (SLAB_ID, True), ('minecraft:oak_fence', True),
                                    ('minecraft:glass', True), (None, True)):
            with self.subTest(material=material):
                backend = self.shell(material)
                actual = backend._a1_reachable(self.domain(), (.5, 2.5, .5))
                self.assertEqual((2, 2, 0) in actual, reachable)

    def test_unloaded_geometry_is_transparent_and_eye_seed_starts_even_in_solid(self):
        backend = self.shell(loaded_chunks=set())
        self.assertIn((2, 2, 0), backend._a1_reachable(self.domain(), (.5, 2.5, .5)))
        solid_seed = self.backend(Scene({(0, 2, 0): 'minecraft:stone'}, ((-2, 2), (0, 5), (-2, 2))))
        reachable = solid_seed._a1_reachable(self.domain(), (.5, 2.5, .5))
        self.assertIn((0, 2, 0), reachable)
        self.assertIn((1, 2, 0), reachable)

    def test_corner_gate_uses_26_neighbors_and_domain_is_the_only_route(self):
        backend = self.shell()
        scene = backend.scene
        del scene.solids[1, 3, 1]
        backend._build_vision_geometry()
        reachable = backend._a1_reachable(self.domain(), (.5, 2.5, .5))
        self.assertIn((2, 4, 2), reachable)
        empty = self.backend(Scene({}, ((-2, 2), (0, 5), (-2, 2))))
        empty.truth = object()  # Navigation/truth knowledge supplies no A1 permission.
        self.assertNotIn((2, 2, 0), empty._a1_reachable([(0, 2, 0), (2, 2, 0)], (.5, 2.5, .5)))

    def test_explicit_request_behind_closed_wall_still_returns_full_native_answer(self):
        solids = {(x, 0, z): 'minecraft:stone' for x in range(-18, 19) for z in range(-18, 19)}
        solids.update({(x, y, 4): 'minecraft:stone' for x in range(-18, 19) for y in range(1, 21)})
        backend = self.backend(Scene(solids, ((-18, 18), (0, 20), (-18, 18))))
        self.assertNotIn((0, 2, 8), backend._a1_reachable(
            backend._air_candidates((.5, 2.62, .5), 0., 0.), (.5, 2.62, .5)))
        for sequence in (1, 2):
            backend.sequence = sequence
            _, answers = backend.sense((.5, 1., .5), 1.62, 0., 0., ((0, 2, 8),))
            self.assertEqual(answers[0]['position'], [0, 2, 8])
            self.assertEqual(answers[0]['status'], 'occluded')
            self.assertEqual(backend.full_view_air_stats['native_calls'], 1)
            self.assertGreater(backend.full_view_air_stats['a1_removed_count'], 0)

    def test_a1_removed_candidates_have_zero_native_visible_results(self):
        poses = (((.5, 1., .5), 0., 0.), ((.5, 1., .5), 36., 0.),
                 ((.5, 1., .5), 0., 36.), ((.5, 1., .5), 126., -35.),
                 ((.55, 1., .55), -60., 0.), ((.5, 30., .5), 0., 85.))
        for material in ('minecraft:stone', 'minecraft:glass', 'minecraft:oak_fence', 'minecraft:oak_leaves'):
            floor = {(x, 0, z): 'minecraft:stone' for x in range(-18, 19) for z in range(-18, 19)}
            floor.update({(x, y, 4): material for x in range(-18, 19) for y in range(1, 21)})
            backend = self.backend(FenceScene(floor, ((-18, 18), (0, 20), (-18, 18))))
            for position, yaw, pitch in poses:
                eye = (position[0], position[1]+1.62, position[2])
                candidates = backend._air_candidates(eye, yaw, pitch)
                reachable = backend._a1_reachable(candidates, eye)
                removed = set(candidates)-reachable
                nearest = np.maximum(np.maximum(backend._vision_positions-eye,
                    np.asarray(eye)-backend._vision_positions-1), 0)
                query = np.sum(nearest*nearest, axis=1) <= 256
                _, results, _, _ = backend._vision_cache.frame_pose_air(
                    [*eye, -yaw, pitch], candidates, query=query,
                    explicit_count=0, automatic_budget=-1)
                bad = [cell for cell, status in zip(candidates, results) if cell in removed and status in (1, 4)]
                if bad:
                    evidence = dict(scene='full floor plus wall', material=material, position=position,
                        eye=eye, yaw=yaw, pitch=pitch, visible_removed=bad,
                        solids=[[*cell, block] for cell, block in backend.scene.solids.items()])
                    path = Path(__file__).resolve().parents[2]/'.tmp/codex-T214/round6/a1-visible-mismatch.json'
                    path.write_text(json.dumps(evidence, ensure_ascii=False, indent=2)+'\n', encoding='utf-8', newline='\n')
                    self.fail(f'A1 removed core-visible cell {bad[0]}; stopped evidence={path}')
                self.assertIn(tuple(math.floor(v) for v in eye), reachable)


if __name__ == '__main__':
    unittest.main()
