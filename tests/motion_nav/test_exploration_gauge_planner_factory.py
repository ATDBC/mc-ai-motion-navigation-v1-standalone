"""The timing gauge uses the same planner process factory as Fabric."""
import unittest
from unittest.mock import patch

from mc2p.motion_nav.planner_worker import PlannerWorker
from scripts import exploration_gauge


class ExplorationGaugePlannerFactoryTests(unittest.TestCase):
    def capture_factory(self, group):
        from tests.sim import explore_runner

        class Captured(BaseException):
            pass

        captured = {}

        def run(*args, **kwargs):
            captured.update(kwargs)
            raise Captured

        with patch.object(explore_runner, "run_exploration", run):
            with self.assertRaises(Captured):
                exploration_gauge.run_case(group, "maze_01")
        return captured["planner_factory"]

    def test_timing_group_passes_production_spawn_planner(self):
        self.assertIs(self.capture_factory(2), PlannerWorker)

    def test_deterministic_group_keeps_delayed_fixture(self):
        factory = self.capture_factory(1)
        self.assertIsNot(factory, PlannerWorker)
        worker = factory()
        try:
            self.assertEqual(worker.default_delay, 1)
        finally:
            worker.close()


if __name__ == "__main__":
    unittest.main()
