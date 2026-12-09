"""A long dead end must retain an executable exit route."""
import unittest
from tests.sim.explore_runner import run_exploration
from tests.sim.maze_scenes import long_dead_end_scene
from tests.sim.native_vision import NativeVisionBackend


class ReachRangeAndReanchorTests(unittest.TestCase):
    def test_long_dead_end_keeps_the_exit_reachable_and_arrives(self):
        result = run_exploration(*long_dead_end_scene(), max_ticks=2000,
                                 backend_factory=NativeVisionBackend)
        self.assertEqual((result.result, result.reason), ("arrived", "arrived"))

if __name__ == '__main__':
    unittest.main()
