"""The deterministic exploration fixture isolates search from the host clock."""
from types import SimpleNamespace
from unittest.mock import Mock
import unittest

from mc2p.motion_nav import known_map_planner as planner
from tests.motion_nav.test_exploration_search_worker import worker_fixture
from tests.sim.exploration_search_worker import DeterministicExplorationSearchWorker


class DeterministicSearchClockTests(unittest.TestCase):
    def exercise(self, *, raises):
        world, task = worker_fixture(length=2)
        worker = DeterministicExplorationSearchWorker()
        self.addCleanup(worker.close)
        worker.bind(world, task)
        original_clock = planner.time
        observed = []
        answer = object()

        def search(snapshot, submitted):
            self.assertIsNot(planner.time, original_clock)
            observed.extend((planner.time.perf_counter_ns(), planner.time.perf_counter_ns()))
            self.assertIs(submitted, task)
            self.assertEqual(snapshot.session, world.session)
            if raises:
                raise RuntimeError('fixture search failed')
            return answer

        worker.engine = SimpleNamespace(advance_facts=Mock(), search=search)
        if raises:
            with self.assertRaisesRegex(RuntimeError, 'fixture search failed'):
                worker.submit(task, world)
        else:
            self.assertTrue(worker.submit(task, world))
            self.assertIs(worker._result, answer)
        self.assertEqual(observed, [0, 1])
        self.assertIs(planner.time, original_clock)

    def test_job_installs_monotonic_deterministic_clock_and_restores_it(self):
        self.exercise(raises=False)

    def test_failed_job_restores_the_original_planner_clock(self):
        self.exercise(raises=True)


if __name__ == '__main__':
    unittest.main()
