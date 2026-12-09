"""Directions and landing evidence without launching Minecraft."""
import unittest

from mc2p.motion_nav.world_model import (
    BlockGeometry, ObservationStamp, WorldKnowledge, WorldSessionId,
)
from scripts.exploration_push_metrics import (
    classify_landing, push_metrics, relative_push_direction, walking_direction,
)


class PushDirections(unittest.TestCase):
    def test_four_directions_use_recent_body_displacement(self):
        rows = [dict(pre_position=(1., 64., 2.), position=(1., 64., 2.2),
                     displacement=.2, yaw_radians=2.)]
        expected = {'fwd': (0., 1.), 'back': (0., -1.),
                    'left': (1., 0.), 'right': (-1., 0.)}
        for direction, vector in expected.items():
            with self.subTest(direction=direction):
                self.assertEqual(relative_push_direction(direction, rows, (1., 64., 2.2),
                                 ((1., 64., 2.2), (9., 64., 2.2))), vector)

    def test_stationary_body_uses_forward_route_past_old_points(self):
        rows = [dict(pre_position=(2.5, 64., 2.), position=(2.5, 64., 2.),
                     displacement=0., yaw_radians=0.)]
        self.assertEqual(walking_direction(rows, (2.5, 64., 2.),
                         ((1., 64., 2.), (2., 64., 2.), (4., 64., 2.))), (1., 0.))

    def test_stationary_at_corner_uses_next_segment(self):
        self.assertEqual(walking_direction([], (2., 64., 2.),
                         ((1., 64., 2.), (2., 64., 2.), (2., 64., 4.))), (0., 1.))

    def test_direction_can_fall_back_to_last_observed_motion(self):
        rows = [dict(pre_position=(0., 64., 0.), position=(.2, 64., 0.)),
                dict(pre_position=(.2, 64., 0.), position=(.2, 64., 0.))]
        self.assertEqual(walking_direction(rows, (.2, 64., 0.)), (1., 0.))


class LandingKnowledge(unittest.TestCase):
    def setUp(self):
        self.world = WorldKnowledge(WorldSessionId('push-metrics'))
        self.stamp = ObservationStamp(self.world.session, 1, 1, 'fixture', 1)
        self.world.observe_blocks(self.stamp, {(0, 63, 0): BlockGeometry.full_cube('minecraft:stone')})
        self.world.confirm_air(self.stamp, ((0, 64, 0), (0, 65, 0)))

    def test_known_support_feet_and_head(self):
        landing = classify_landing((.5, 64., .5), self.world.view())
        self.assertEqual(landing['category'], 'known')
        self.assertEqual(landing['knowledge'], ['block', 'air', 'air'])

    def test_unknown_in_any_of_three_cells(self):
        landing = classify_landing((1.5, 64., .5), self.world.view())
        self.assertEqual(landing['category'], 'unknown')
        self.world.observe_blocks(self.stamp, {(1, 63, 0): BlockGeometry.full_cube('minecraft:stone')})
        self.world.confirm_air(self.stamp, ((1, 64, 0),))
        self.assertEqual(classify_landing((1.5, 64., .5), self.world.view())['category'], 'unknown')

    def test_wall_contact_keeps_knowledge_without_calling_it_a_landing(self):
        landing = classify_landing((.5, 64., .5), self.world.view(), wall_contact=True)
        self.assertEqual(landing['category'], 'wall_contact')
        self.assertEqual(landing['cell'], (0, 64, 0))


class PushMeasurements(unittest.TestCase):
    def test_displacement_pauses_recovery_and_overlapping_windows(self):
        rows = [dict(movement_tick=tick, displacement=distance,
                     horizontal_collision=tick == 3, session_reason='walking')
                for tick, distance in enumerate((.3, .02, .01, .2, .01, .01, .01, .3), 1)]
        metrics = push_metrics(rows, [dict(tick=1, landing_tick=2), dict(tick=4, landing_tick=5)])
        self.assertEqual(metrics['pause_count'], 2)
        self.assertEqual(metrics['pause_ticks'], 5)
        self.assertEqual([p['recovery_ticks'] for p in metrics['per_push']], [2, 3])
        self.assertAlmostEqual(metrics['distance'], .86)
        self.assertEqual(metrics['collision_frames'], 1)
        self.assertEqual(metrics['session_reasons'], {'walking': 8})

    def test_observation_gaps_do_not_become_pauses_or_recovery_evidence(self):
        rows = [dict(movement_tick=2, displacement=.01),
                dict(movement_tick=4, displacement=.01, tick_delta=2),
                dict(movement_tick=5, displacement=.2, tick_delta=1)]
        metrics = push_metrics(rows, [dict(tick=1, landing_tick=4)])
        self.assertEqual(metrics['pause_ticks'], 0)
        self.assertEqual(metrics['per_push'][0]['recovery_ticks'], 1)
        self.assertEqual(metrics['observation_gap_ticks'], 1)

    def test_recovery_already_reached_on_landing_and_unseen_recovery(self):
        rows = [dict(movement_tick=3, displacement=.2)]
        metrics = push_metrics(rows, [dict(tick=1, landing_tick=3), dict(tick=2, landing_tick=None)])
        self.assertEqual(metrics['per_push'][0]['recovery_ticks'], 0)
        self.assertIsNone(metrics['per_push'][1]['recovery_ticks'])


if __name__ == '__main__':
    unittest.main()
