"""The navigation goal-direction helper preserves its confirmed-prefix contract."""
import math
import unittest
from unittest.mock import patch
from mc2p.motion_nav import ground_navigation
from tests.motion_nav.exploration_fixtures import Fixture, STONE, goal


class GoalDirectionTests(unittest.TestCase):
    def test_open_ground_returns_an_arbitrary_angle_confirmed_prefix(self):
        fixture = Fixture((x, z) for x in range(-1, 12) for z in range(-1, 12))
        body = fixture.body()
        surface, point, missing = ground_navigation.goal_direction_step(
            fixture.world.view(), body, goal(10.5, 1., 6.5))
        self.assertIsNotNone(surface)
        self.assertFalse(missing)
        self.assertAlmostEqual(math.dist(body.position, point), 6.)
        self.assertAlmostEqual((point[0] - body.position[0]) / (point[2] - body.position[2]), 10. / 6.)
        self.assertNotEqual(point[0] % 1., .5)

    def test_known_u_wall_beyond_prefix_leaves_the_choice_to_search(self):
        fixture = Fixture((x, z) for x in range(-2, 3) for z in range(-1, 18))
        fixture.blocks({(0, 1, 12): STONE})
        with patch.object(ground_navigation, 'query_standable_connection') as query:
            surface, point, missing = ground_navigation.goal_direction_step(
                fixture.world.view(), fixture.body(), goal(.5, 1., 16.5))
        self.assertIsNone(surface)
        self.assertIsNone(point)
        query.assert_not_called()

    def test_unknown_corridor_returns_questions_without_movement_permission(self):
        fixture = Fixture([(0, 0)])
        surface, point, missing = ground_navigation.goal_direction_step(
            fixture.world.view(), fixture.body(), goal(10.5, 1., 10.5))
        self.assertIsNone(surface)
        self.assertIsNone(point)
        self.assertTrue(missing)

    def test_short_diagonal_still_checks_body_clearance(self):
        fixture = Fixture((x, z) for x in range(-1, 12) for z in range(-1, 12))
        # Near the segment, away from the cheap center ray.
        fixture.blocks({(2, 1, 3): STONE})
        surface, point, _ = ground_navigation.goal_direction_step(
            fixture.world.view(), fixture.body(), goal(10.5, 1., 10.5))
        self.assertIsNone(surface)
        self.assertIsNone(point)

    def test_distant_goal_checks_only_existing_reach_radius(self):
        fixture = Fixture((x, z) for x in range(-1, 9) for z in range(-1, 9))
        world = fixture.world.view()
        original = world.cell
        requested = []
        with patch.object(type(world), 'cell', lambda self, p: (requested.append(p), original(p))[1]):
            ground_navigation.goal_direction_step(world, fixture.body(), goal(1.e8, 1., 1.e8))
        self.assertLessEqual(max(max(abs(p[0]), abs(p[2])) for p in requested),
                             ground_navigation._GOAL_DIRECTION_RADIUS_COLUMNS + 1)


if __name__ == '__main__':
    unittest.main()
