"""Initial observations for the T287 drop fixtures."""
import unittest

from tests.sim.native_vision import NativeVisionBackend
from tests.sim.t287_scenes import load_scene


class DropFixtureTests(unittest.TestCase):
    def _birth_view(self, name):
        scene, start, _, yaw, *_ = load_scene(name)
        backend = NativeVisionBackend([0], scene, start, yaw_degrees=yaw, full_view_air=True)
        self.addCleanup(backend.close)
        blocks, _ = backend.sense(start, 1.62, yaw, 0.)
        return {block.position: block for block in blocks}, backend.visible_air_cells

    def test_visible_drop_landing_support_and_air_are_observed_at_birth(self):
        blocks, air = self._birth_view('t287-drop')
        self.assertIn((0, 61, 6), blocks)
        self.assertIn('surface_depth', blocks[(0, 61, 6)].sources)
        for y in (62, 63):
            offset = tuple(value - origin for value, origin in zip((0, y, 6), air.origin))
            self.assertIn(offset, air.offsets)

    def test_occluded_drop_hides_centre_landing_and_shows_side_approach(self):
        blocks, air = self._birth_view('t287-occluded-drop')
        self.assertNotIn((0, 61, 6), blocks)
        offset = tuple(value - origin for value, origin in zip((0, 62, 6), air.origin))
        self.assertNotIn(offset, air.offsets)
        for cell in ((-2, 63, 5), (-2, 63, 6)):
            self.assertIn('surface_depth', blocks[cell].sources)
