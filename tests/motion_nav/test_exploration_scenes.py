"""Reusable exploration fixtures preserve the measured obstacle geometry."""
from collections import deque
import math
import unittest

from tests.sim.maze_scenes import long_wall_scene, scatter_scene, u_trap_scene


class ExplorationScenesTests(unittest.TestCase):
    def test_drop_scenes_preserve_terrace_geometry_and_poses(self):
        from tests.sim.drop_scenes import drop_scenario

        for name, lower_y, goal_z in (('a1', 63, 9.5), ('a2', 62, 9.5),
                                      ('a3', 61, 9.5), ('c', 62, 4.5)):
            with self.subTest(name=name):
                case = drop_scenario(name)
                self.assertEqual(case.scene.solids, {
                    (x, y, z): 'minecraft:stone'
                    for x in range(-2, 3)
                    for z in range(-3, int(goal_z) + 5)
                    for y in range(55, 64 if z < 4 else lower_y)
                })
                self.assertEqual(case.scene.volume, ((-5, 5), (54, 71), (-6, int(goal_z) + 8)))
                self.assertEqual((case.start, case.goal, case.yaw_degrees),
                                 ((.5, 64., .5), (.5, lower_y, goal_z), 0.))
                self.assertFalse(case.preload_map)
                self.assertEqual(case.max_ticks, 240)

    def test_scatter_is_repeatable_and_connected_at_each_measured_seed(self):
        for percent, seed in ((5, 1), (5, 2), (5, 3), (15, 1)):
            with self.subTest(percent=percent, seed=seed):
                scene, start, goal = scatter_scene(percent, seed)
                self.assertEqual(scatter_scene(percent, seed), (scene, start, goal))
                walls = {(x, z) for x, y, z in scene.solids if y == 64}
                self.assertEqual(len(walls), round(4096 * percent / 100))
                source = (math.floor(start[0]), math.floor(start[2]))
                target = (math.floor(goal[0]), math.floor(goal[2]))
                seen, pending = {source}, deque([source])
                while pending:
                    x, z = pending.popleft()
                    for point in ((x + 1, z), (x - 1, z), (x, z + 1), (x, z - 1)):
                        if (0 <= point[0] < 64 and 0 <= point[1] < 64
                                and point not in walls and point not in seen):
                            seen.add(point)
                            pending.append(point)
                self.assertIn(target, seen)

    def test_long_wall_closes_the_floor_halo_at_the_near_goal_end(self):
        scene, start, goal = long_wall_scene()
        walls = {(x, z) for x, y, z in scene.solids if y == 64}
        self.assertEqual(walls, {(32, z) for z in range(6, 66)})
        self.assertEqual((start, goal), ((1.5, 64., 1.5), (62.5, 64., 62.5)))

    def test_u_trap_opens_away_from_the_goal(self):
        scene, start, goal = u_trap_scene()
        walls = {(x, z) for x, y, z in scene.solids if y == 64}
        self.assertEqual(walls, ({(x, 38) for x in range(20, 44)}
                                | {(x, z) for x in (20, 43) for z in range(12, 39)}))
        self.assertEqual((start, goal), ((31.5, 64., 25.5), (31.5, 64., 43.5)))


if __name__ == "__main__":
    unittest.main()
