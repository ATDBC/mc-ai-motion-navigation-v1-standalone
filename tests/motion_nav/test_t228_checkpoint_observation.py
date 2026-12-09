"""Checkpoint passage and displacement from observed movement ticks."""
import unittest

from mc2p.motion_nav import navigation_checkpoints as route
from tests.motion_nav.exploration_fixtures import Fixture
from tests.motion_nav.test_exploration_checkpoints import accept, frame


class CheckpointObservationTests(unittest.TestCase):
    def setUp(self):
        self.fixture = Fixture((x, z) for x in range(-2, 19) for z in range(-2, 4))
        self.gates = route.NavigationCheckpoints()
        accept(self.gates, self.fixture, ((.5, 1., .5), (16.5, 1., .5)))

    def observe(self, x, tick, z=.5, y=1.):
        return self.gates.observe(frame(self.fixture, (x, y, z), tick))

    def test_skipped_four_ticks_allow_normal_walk(self):
        self.observe(.5, 20)
        self.assertFalse(self.observe(1.6, 24))
        self.assertEqual(len(self.gates.snapshot.pending), 2)

    def test_displacement_uses_elapsed_ticks_with_one_tick_fallback(self):
        for first, last, distance, displaced in (
                (20, 21, 1.1, True), (20, 20, 1.1, True),
                (20, 19, 1.1, True), (None, 24, 1.1, True),
                (20, None, 1.1, True), (None, None, 1.1, True),
                (20, 24, 4., False), (20, 24, 4.1, True)):
            with self.subTest(first=first, last=last, distance=distance):
                self.assertEqual(route.body_displaced((.5, 1., .5),
                                                     (.5+distance, 1., .5), first, last),
                                 displaced)

    def test_navigation_accounts_for_crossing_and_arrival_without_new_advice(self):
        self.observe(7.8, 20, z=1.2)
        self.observe(8.3, 21, z=1.2)
        self.observe(8.7, 22, z=1.2)
        self.observe(16.1, 30)
        self.assertEqual([event['type'] for event in self.gates.snapshot.events],
                         ['放下', '放下', '穿过', '到达'])
        self.assertEqual(self.gates.snapshot.pending, ())

    def test_displaced_body_does_not_report_a_checkpoint_passage(self):
        self.observe(7.5, 20)
        self.assertTrue(self.observe(9.5, 21))
        self.assertEqual(self.gates.snapshot.pending, ())
        self.assertEqual([event['type'] for event in self.gates.snapshot.events],
                         ['放下', '放下', '偏离', '被取代', '被取代'])
