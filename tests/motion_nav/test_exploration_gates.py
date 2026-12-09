"""Fixed gate geometry, preparation, replacement and driver integration."""
from dataclasses import replace
import unittest
from unittest.mock import patch

from mc2p.motion_nav import navigation_checkpoints as route
from mc2p.motion_nav.navigation_checkpoints import NavigationCheckpoint, gate_width
from tests.motion_nav.exploration_fixtures import Fixture, STONE



class GateGeometryTests(unittest.TestCase):
    def test_open_corridor_and_pit_width(self):
        fixture = Fixture((x, z) for x in range(-3, 5) for z in range(-3, 4))
        self.assertEqual(gate_width(fixture.world.view(), (.5, 1., .5), (1., 0.)), (-1.5, 1.5))
        corridor = Fixture((x, z) for x in range(-3, 5) for z in range(-2, 3))
        corridor.blocks({(x, y, z): STONE for x in range(-3, 5)
                         for y in (1, 2) for z in (-1, 1)})
        self.assertEqual(gate_width(corridor.world.view(), (.5, 1., .5), (1., 0.)), (0., 0.))
        fixture.air(*((x, 0, z) for x in range(-3, 5) for z in (1, 2, 3)))
        self.assertEqual(gate_width(fixture.world.view(), (.5, 1., .5), (1., 0.)), (-1.5, 0.))

    def test_unknown_clearance_does_not_reduce_crossing_range(self):
        fixture = Fixture((x, z) for x in range(-2, 3) for z in range(-2, 3))
        fixture.unknown((0, 1, 0))
        self.assertEqual(gate_width(fixture.world.view(), (.5, 1., .5), (1., 0.)), (-1.5, 1.5))

    def test_known_wall_separates_parallel_channels_crossing_ranges(self):
        fixture = Fixture([])
        fixture.blocks({(x, y, 1): STONE for x in range(3, 8) for y in (1, 2)})
        with patch.object(route, 'GATE_HALF_WIDTH_MAX', 3.):
            widths = gate_width(fixture.world.view(), (5.5, 1., .5), (1., 0.))
        self.assertEqual(widths, (-3., 0.))
        gate = NavigationCheckpoint(1, (5.5, 1., .5), (1., 0.), widths, 'channel')
        self.assertTrue(gate.crosses((5., 1., .5), (6., 1., .5)))
        self.assertFalse(gate.crosses((5., 1., 2.5), (6., 1., 2.5)))

    def test_crossing_includes_endpoints_and_whole_tick_segment(self):
        gate = NavigationCheckpoint(1, (5., 1., 0.), (1., 0.), (-1.5, 1.5), 'route')
        self.assertTrue(gate.crosses((4., 1., 0.), (6., 1., 0.)))
        self.assertTrue(gate.crosses((4., 1., 1.5), (5., 1., 1.5)))
        self.assertFalse(gate.crosses((4., 1., 1.6), (6., 1., 1.6)))
        self.assertTrue(gate.crosses((1., 1., 0.), (10., 1., 0.)))
        point = replace(gate, half_width=(0., 0.))
        self.assertTrue(point.crosses((4., 1., .3), (6., 1., .3)))
        self.assertFalse(point.crosses((4., 1., .31), (6., 1., .31)))

    def test_body_crossing_another_floor_does_not_pass_the_gate(self):
        gate = NavigationCheckpoint(1, (5., 1., 0.), (1., 0.), (-1.5, 1.5), 'route')
        self.assertFalse(gate.crosses((4., 2., 0.), (6., 2., 0.)))


if __name__ == '__main__':
    unittest.main()
