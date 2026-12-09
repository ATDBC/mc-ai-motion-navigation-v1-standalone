"""Navigation records checkpoints on accepted legs and their observed passage."""
from dataclasses import replace
from types import SimpleNamespace
import unittest

from mc2p.motion_nav.geometry import QueryStatus
from mc2p.motion_nav.ground_navigation import prove_ground_polyline
from mc2p.motion_nav import navigation_checkpoints as route
from mc2p.motion_nav.runtime_adapter import NavigationFrame
from tests.motion_nav.exploration_fixtures import Fixture, STONE


def frame(fixture, position, tick):
    x, y, z = position
    body = replace(fixture.body(x=x, y=y, z=z), movement_tick_id=tick)
    return NavigationFrame(fixture.session, body, fixture.world.view(), 'test')


def accept(checkpoints, fixture, points, tick=1, route_id='accepted', **kwargs):
    current = frame(fixture, points[0], tick)
    legs, status, missing = prove_ground_polyline(current.world, points)
    if status is not QueryStatus.FEASIBLE or missing or len(legs) != len(points) - 1:
        raise AssertionError((status, missing, points))
    checkpoints.accepted(SimpleNamespace(route_id=route_id), current, legs, **kwargs)


class CheckpointTests(unittest.TestCase):
    def setUp(self):
        self.fixture = Fixture((x, z) for x in range(-3, 38) for z in range(-3, 15))
        self.checkpoints = route.NavigationCheckpoints()

    def test_checkpoint_is_recorded_only_when_a_route_is_accepted(self):
        self.checkpoints.observe(frame(self.fixture, (.5, 1., .5), 1))
        self.assertEqual(self.checkpoints.snapshot.pending, ())
        self.assertEqual(self.checkpoints.snapshot.events, ())
        accept(self.checkpoints, self.fixture, ((.5, 1., .5), (8.5, 1., .5)))
        self.assertEqual(self.checkpoints.snapshot.pending[0].point, (8.5, 1., .5))
        self.assertEqual([e['type'] for e in self.checkpoints.snapshot.events], ['放下'])

    def test_upper_checkpoint_is_not_passed_on_lower_path_at_same_xz(self):
        self.fixture.blocks({(x, 4, z): STONE for x in range(12) for z in range(-2, 3)})
        self.fixture.air(*((x, y, z) for x in range(12) for z in range(-2, 3) for y in (5, 6)))
        accept(self.checkpoints, self.fixture, ((.5, 5., .5), (8.5, 5., .5)))
        upper = self.checkpoints.snapshot.pending[0]
        self.checkpoints.observe(frame(self.fixture, (8.1, 1., .5), 20))
        self.checkpoints.observe(frame(self.fixture, (8.8, 1., .5), 21))
        self.assertIn(upper, self.checkpoints.snapshot.pending)
        self.checkpoints.observe(frame(self.fixture, (8.1, 5., .5), 22))
        self.checkpoints.observe(frame(self.fixture, (8.8, 5., .5), 23))
        self.assertEqual(self.checkpoints.snapshot.pending, ())

    def test_height_change_counts_toward_spacing_without_placing_a_gate_on_it(self):
        self.fixture.blocks({(x, 3, z): STONE for x in range(4, 14) for z in range(-2, 3)})
        self.fixture.air(*((x, 5, z) for x in range(4, 14) for z in range(-2, 3)))
        current = frame(self.fixture, (.5, 1., .5), 1)
        self.checkpoints.accepted(SimpleNamespace(route_id='ascent'), current,
            ((None, (4.5, 4., .5), ()), (None, (12.5, 4., .5), ())))
        self.assertEqual([gate.point for gate in self.checkpoints.snapshot.pending],
                         [(7.5, 4., .5)])

    def test_spacing_is_along_accepted_legs_and_skips_the_corner(self):
        points = ((.5, 1., .5), (5.5, 1., .5), (5.5, 1., 5.5), (25.5, 1., 5.5))
        accept(self.checkpoints, self.fixture, points)
        self.assertEqual([gate.point for gate in self.checkpoints.snapshot.pending],
                         [(5.5, 1., 3.5), (11.5, 1., 5.5), (19.5, 1., 5.5)])

    def test_only_true_known_frontier_shortens_spacing(self):
        points = ((.5, 1., .5), (3.5, 1., .5))
        accept(self.checkpoints, self.fixture, points)
        self.assertEqual(self.checkpoints.snapshot.pending, ())
        accept(self.checkpoints, self.fixture, points, known_end=True)
        self.assertEqual([gate.point for gate in self.checkpoints.snapshot.pending],
                         [(3.5, 1., .5)])

    def test_destination_is_not_a_checkpoint(self):
        accept(self.checkpoints, self.fixture, ((.5, 1., .5), (16.5, 1., .5)),
               destination=True)
        self.assertEqual([gate.point for gate in self.checkpoints.snapshot.pending],
                         [(8.5, 1., .5)])

    def test_accepted_extension_keeps_pending_gate_id_and_coordinates(self):
        accept(self.checkpoints, self.fixture, ((.5, 1., .5), (8.5, 1., .5)))
        original = self.checkpoints.snapshot.pending[0]
        accept(self.checkpoints, self.fixture, ((4.5, 1., .5), (18.5, 1., .5)),
               tick=2, route_id='extension')
        first, second = self.checkpoints.snapshot.pending
        self.assertEqual(first, replace(original, route_id="extension"))
        self.assertEqual(second.point, (16.5, 1., .5))
        self.assertEqual([e['type'] for e in self.checkpoints.snapshot.events], ['放下', '放下'])

    def test_crossing_uses_the_width_after_a_side_obstacle_is_removed(self):
        obstacle = (8, 1, 2)
        self.fixture.blocks({obstacle: STONE})
        accept(self.checkpoints, self.fixture, ((.5, 1., .5), (8.5, 1., .5)))
        gate = self.checkpoints.snapshot.pending[0]
        before = frame(self.fixture, (7.6, 1., 1.75), 20)
        self.checkpoints.observe(before)
        self.assertLess(gate.half_width[1], 1.25)
        self.fixture.air(obstacle)

        after = frame(self.fixture, (8.6, 1., 1.75), 21)
        self.checkpoints.observe(after)

        self.assertEqual(self.checkpoints.snapshot.pending, ())
        last = self.checkpoints.snapshot.events[-1]
        self.assertEqual((last["gate_id"], last["type"]), (gate.gate_id, "穿过"))

    def test_crossing_consumes_gates_in_path_order(self):
        accept(self.checkpoints, self.fixture, ((.5, 1., .5), (24.5, 1., .5)))
        gates = self.checkpoints.snapshot.pending
        self.checkpoints.observe(frame(self.fixture, (7.5, 1., 1.2), 21))
        self.checkpoints.observe(frame(self.fixture, (17.5, 1., 1.2), 31))
        passed = [e['gate_id'] for e in self.checkpoints.snapshot.events if e['type'] == '穿过']
        self.assertEqual(passed, [gates[0].gate_id, gates[1].gate_id])
        self.assertEqual(self.checkpoints.snapshot.pending, (gates[2],))

    def test_unrelated_accepted_route_replaces_unpassed_gate(self):
        accept(self.checkpoints, self.fixture, ((.5, 1., .5), (8.5, 1., .5)))
        original = self.checkpoints.snapshot.pending[0]
        accept(self.checkpoints, self.fixture, ((.5, 1., 3.5), (8.5, 1., 3.5)), tick=2)
        replaced = [e for e in self.checkpoints.snapshot.events if e['type'] == '被取代']
        self.assertEqual([(e['gate_id'], e['reason']) for e in replaced],
                         [(original.gate_id, 'route_replaced')])

    def test_reversal_orders_new_gates_in_travel_direction(self):
        accept(self.checkpoints, self.fixture, ((24.5, 1., .5), (.5, 1., .5)))
        self.assertEqual([gate.point[0] for gate in self.checkpoints.snapshot.pending],
                         [16.5, 8.5, .5])

    def test_replacement_reorders_retained_gates_in_its_accepted_direction(self):
        accept(self.checkpoints, self.fixture, ((.5, 1., .5), (24.5, 1., .5)))
        original = self.checkpoints.snapshot.pending
        accept(self.checkpoints, self.fixture, ((20.5, 1., .5), (4.5, 1., .5)), tick=2)
        self.assertEqual(self.checkpoints.snapshot.pending, (original[1], original[0]))

    def test_short_accepted_windows_carry_spacing_across_observed_motion(self):
        accept(self.checkpoints, self.fixture, ((.5, 1., .5), (6.5, 1., .5)))
        self.checkpoints.observe(frame(self.fixture, (.5, 1., .5), 2))
        self.checkpoints.observe(frame(self.fixture, (4.5, 1., .5), 6))
        accept(self.checkpoints, self.fixture, ((4.5, 1., .5), (10.5, 1., .5)), tick=6)
        self.assertEqual([gate.point for gate in self.checkpoints.snapshot.pending],
                         [(8.5, 1., .5)])
