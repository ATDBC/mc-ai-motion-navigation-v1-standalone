"""Checkpoint placement and invalidation use current navigation geometry."""
from types import SimpleNamespace
import unittest

from mc2p.motion_nav import navigation_checkpoints as route
from mc2p.motion_nav.support_surfaces import query_support_surfaces
from tests.motion_nav.exploration_fixtures import Fixture, STONE
from tests.motion_nav.test_exploration_checkpoints import accept, frame


class CheckpointGeometryTests(unittest.TestCase):
    def setUp(self):
        self.fixture = Fixture((x, z) for x in range(-2, 25) for z in range(-2, 3))
        self.gates = route.NavigationCheckpoints()

    def test_only_accepted_walk_legs_authorize_new_checkpoints(self):
        current = frame(self.fixture, (.5, 1., .5), 1)
        self.gates.accepted(SimpleNamespace(route_id='empty'), current, ())
        self.assertEqual(self.gates.snapshot.pending, ())
        accept(self.gates, self.fixture, ((.5, 1., .5), (8.5, 1., .5)))
        self.assertEqual([gate.point for gate in self.gates.snapshot.pending], [(8.5, 1., .5)])

    def test_own_surface_dependency_change_replaces_the_checkpoint(self):
        accept(self.gates, self.fixture, ((.5, 1., .5), (12.5, 1., .5)))
        gate, = self.gates.snapshot.pending
        self.gates.observe(frame(self.fixture, (1.5, 1., .5), 2))
        self.fixture.unknown((8, 0, 0))
        self.gates.observe(frame(self.fixture, (2.5, 1., .5), 3))
        self.assertEqual(self.gates.snapshot.pending, ())
        self.assertEqual(self.gates.snapshot.events[-1]['gate_id'], gate.gate_id)
        self.assertEqual(self.gates.snapshot.events[-1]['reason'], 'terrain_changed')

    def test_a_new_stamp_for_the_same_support_does_not_replace_checkpoint(self):
        accept(self.gates, self.fixture, ((.5, 1., .5), (8.5, 1., .5)))
        gate, = self.gates.snapshot.pending
        self.fixture.blocks({(8, 0, 0): STONE})
        self.gates.observe(frame(self.fixture, (1.5, 1., .5), 2))
        self.assertEqual(self.gates.snapshot.pending, (gate,))

    def test_height_changing_leg_does_not_contribute_checkpoint_candidates(self):
        # A strict action may land at a known floor, but its air trace
        # carries no standing checkpoint certificate.
        self.fixture.blocks({(10, 1, 0): STONE})
        current = frame(self.fixture, (.5, 1., .5), 1)
        landing, = query_support_surfaces(current.world, 10, 0, 2., 2.).surfaces
        self.gates.accepted(SimpleNamespace(route_id='strict'), current,
                           ((landing, landing.position, landing.dependencies),), known_end=True)
        self.assertEqual(self.gates.snapshot.pending, ())
