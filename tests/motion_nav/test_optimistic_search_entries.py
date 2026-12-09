"""Supported exploration entries use the same route-search action set."""
from contextlib import ExitStack
import tempfile
import unittest
from unittest.mock import patch

from tests.sim.exploration_search_worker import DeterministicExplorationSearchWorker
from scripts import exploration_gauge
from tests.motion_nav.test_exploration_driver import _corner
from tests.motion_nav import test_exploration_fabric_runtime as fabric_fixture
from tests.sim import explore_runner


class RecordingSearch(DeterministicExplorationSearchWorker):
    instances=[]
    def __init__(self):
        super().__init__()
        self.instances.append(self)

    def start(self):
        # The host starts the worker before a trial binds its world.
        self._ready = True


class SearchEntryTests(unittest.TestCase):
    def configured(self):
        stack=ExitStack()
        self.addCleanup(stack.close)
        RecordingSearch.instances=[]
        return stack

    def assert_requests(self):
        self.assertTrue(RecordingSearch.instances)
        requests=[r for worker in RecordingSearch.instances for r in worker.requests]
        self.assertTrue(requests)
        expected_actions = ('controlled_drop', 'jump_gap', 'jump_up', 'long_jump', 'step', 'walk')
        self.assertEqual({request.identity.enabled_actions for request in requests}, {expected_actions})
        self.assertTrue(all(worker.closed for worker in RecordingSearch.instances))

    def test_simulation_uses_delayed_deterministic_worker(self):
        stack=self.configured()
        stack.enter_context(patch.object(explore_runner,'DeterministicExplorationSearchWorker',RecordingSearch))
        result=explore_runner.run_exploration(*_corner(),max_ticks=600)
        self.assertEqual(result.result,'arrived',result.reason)
        self.assert_requests()
        deliveries=[age for worker in RecordingSearch.instances for age in worker.delivery_ages]
        self.assertTrue(deliveries)
        self.assertGreaterEqual(min(deliveries),2)

    def test_simulation_process_selection_uses_same_search_configuration(self):
        stack=self.configured()
        stack.enter_context(patch('mc2p.motion_nav.exploration_search.ExplorationSearchWorker',RecordingSearch))
        result=explore_runner.run_exploration(*_corner(),max_ticks=600,search_worker_mode='process')
        self.assertEqual(result.result,'arrived',result.reason)
        self.assert_requests()

    def test_budget_gauge_selects_process_and_forwards_configuration(self):
        stack=self.configured()
        stack.enter_context(patch('mc2p.motion_nav.exploration_search.ExplorationSearchWorker',RecordingSearch))
        result=exploration_gauge.run_case(2,'corner')
        self.assertEqual(result['result'],'arrived',result['reason'])
        self.assertEqual(result['search_worker_mode'],'process')
        self.assert_requests()

    def test_fabric_entry_uses_driver_process_worker_and_configuration(self):
        stack=self.configured()
        stack.enter_context(patch.object(fabric_fixture.subject, 'ExplorationSearchWorker', RecordingSearch))
        with tempfile.TemporaryDirectory() as directory:
            (summary,_,_),_,_=fabric_fixture.ExplorationSmoke().run_scene(directory, name='corner')
        trial=summary['trials'][0]
        self.assertEqual(trial['outcome'],'arrived',trial['reason'])
        self.assertTrue(trial['search_diagnostics']['submitted'])
        self.assert_requests()


if __name__=='__main__':unittest.main()
