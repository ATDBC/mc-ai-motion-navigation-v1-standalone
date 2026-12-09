"""The production spawn transport preserves fixed-version snapshots and deltas."""
from dataclasses import replace
import time
import unittest

from mc2p.motion_nav import exploration_search as search
from mc2p.motion_nav.world_model import (
    BlockGeometry, CellFact, CellKnowledge, WorldKnowledge, WorldSessionId, WorldView,
)
from tests.motion_nav.test_exploration_search_worker import worker_fixture


def semantic(result):
    return replace(result, submitted_ns=0, worker_started_ns=0,
                   worker_finished_ns=0, received_ns=0, metrics=())


class ExplorationSearchSpawnTests(unittest.TestCase):
    def wait(self, operation):
        deadline = time.perf_counter() + 20
        while time.perf_counter() < deadline:
            value = operation()
            if value:
                return value
            time.sleep(.005)
        self.fail('spawn worker did not respond within 20 seconds')

    def test_initial_snapshot_and_deltas_match_full_snapshot(self):
        world, task = worker_fixture(length=7)
        worker = search.ExplorationSearchWorker()
        try:
            worker.bind(world, task)
            # A cold process receives its initial snapshot before its first job.
            if not worker.ready:
                self.assertFalse(worker.submit(task, world))
            self.wait(lambda: worker.ready)
            self.assertFalse(any(row['kind'] == 'search' for row in worker.wire_events))
            self.assertTrue(worker.submit(task, world))
            result = self.wait(worker.poll)
            self.assertEqual(semantic(result), semantic(search.ExplorationSearchEngine().search(world, task)))

            facts = dict(world._snapshot_facts)
            # An overwrite introduces a real pit, forgetting removes head air,
            # and a new fact is inside the expanded body-to-goal scope.
            facts[(3, 0, 0)] = CellFact(CellKnowledge.AIR, task.body.stamp)
            facts.pop((4, 2, 0))
            facts[(25, 1, 0)] = CellFact(CellKnowledge.AIR, task.body.stamp)
            updated = WorldView.detached(world.session, 2, 2, facts)
            next_task = replace(task, sequence=2, version=2, goal_position=(10.5, 1., .5),
                identity=replace(task.identity, goal=('new-goal', (10.5, 1., .5))))
            self.assertTrue(worker.submit(next_task, updated))
            result = self.wait(worker.poll)
            full = search.ExplorationSearchEngine().search(updated, next_task)
            self.assertEqual(semantic(result), semantic(full))
            updates = [row for row in worker.wire_events if row['kind'] == 'search']
            self.assertEqual(updates[0]['changed'], 0)
            self.assertGreater(updates[1]['changed'], 0)
            self.assertEqual(updates[1]['forgotten'], 1)
            self.assertTrue(any(row['kind'] == 'initial' for row in worker.wire_events))
        finally:
            worker.close()
        self.assertFalse(worker._process.is_alive())

    def test_client_cold_start_adopts_and_closes_real_worker(self):
        world, task = worker_fixture()
        client = search.ExplorationSearchClient()
        try:
            client.bind(world, task)
            if not client.ready:
                self.assertEqual(client.diagnostics['submitted'], 0)
            def advance():
                view = client.observe(world, task)
                return view if view.all_known else None
            view = self.wait(advance)
            self.assertEqual(view.status, 'complete')
            self.assertEqual(view.prefix_points[-1].position, task.goal_position)
            self.assertEqual(client.diagnostics['adopted'], 1)
            request = client.diagnostics['requests'][0]
            self.assertLessEqual(request['submitted_ns'], request['worker_started_ns'])
            self.assertLessEqual(request['worker_finished_ns'], request['received_ns'])
            self.assertLessEqual(request['received_ns'], request['adopted_ns'])
        finally:
            client.close()
        self.assertEqual(client.view.status, 'closed')
        self.assertFalse(client.worker._process.is_alive())

    def test_release_discards_unread_same_goal_result_before_rebind(self):
        world, task = worker_fixture(length=7)
        worker = search.ExplorationSearchWorker()
        self.addCleanup(worker.close)
        worker.start()
        self.wait(lambda: worker.ready)
        process = worker._process
        original = search.ExplorationSearchClient(worker)
        self.addCleanup(original.close)
        original.bind(world, task)
        self.assertEqual(original.inflight.sequence, 1)
        self.wait(lambda: worker._pipe.poll())
        original.close()
        self.assertTrue(process.is_alive())

        facts = dict(world._snapshot_facts)
        pit = (3, 0, 0)
        facts[pit] = CellFact(CellKnowledge.AIR, task.body.stamp)
        updated = WorldView.detached(world.session, 2, 2, facts)
        replacement = search.ExplorationSearchClient(worker)
        self.addCleanup(replacement.close)
        replacement.bind(updated, task)

        def advance():
            view = replacement.observe(updated, task)
            return view if replacement.diagnostics['adopted'] else None

        view = self.wait(advance)
        expected = search.ExplorationSearchEngine().search(updated, task)
        self.assertEqual(view.sequence, 1)
        self.assertEqual(view.route, expected.route)
        self.assertNotEqual(view.route, search.ExplorationSearchEngine().search(world, task).route)
        self.assertEqual(replacement.diagnostics['completed'], 1)
        self.assertEqual(replacement.diagnostics['rejected'], 0)
        replacement.close()
        self.assertIs(worker._process, process)
        self.assertTrue(process.is_alive())

    def test_rebind_to_new_world_sends_full_snapshot(self):
        world, task = worker_fixture(length=7)
        worker = search.ExplorationSearchWorker()
        self.addCleanup(worker.close)
        worker.bind(world, task)
        self.wait(lambda: worker.ready)
        self.assertTrue(worker.submit(task, world))
        self.wait(worker.poll)
        worker.release()

        session = WorldSessionId('next-exploration-session')
        stamp = replace(task.body.stamp, session=session)
        facts = {p: replace(fact, stamp=stamp) for p, fact in world._snapshot_facts.items()}
        facts.pop((3, 0, 0))
        facts[(3, 1, 0)] = CellFact(CellKnowledge.BLOCK, stamp, BlockGeometry.full_cube('minecraft:stone'))
        next_world = WorldView.detached(session, 1, 1, facts)
        next_task = replace(task, identity=replace(task.identity, world_session=session.value),
            body=replace(task.body, session=session, stamp=stamp),
            request_template=replace(task.request_template, world_session=session.value))
        worker.bind(next_world, next_task)
        self.assertTrue(worker.submit(next_task, next_world))
        actual = self.wait(worker.poll)
        expected = search.ExplorationSearchEngine().search(next_world, next_task)
        self.assertEqual(semantic(actual), semantic(expected))
        self.assertIn('initial', [event['kind'] for event in worker.wire_events])

    def test_live_world_journal_sends_overwrite_forgetting_and_new_facts(self):
        frozen, task = worker_fixture()
        knowledge = WorldKnowledge(frozen.session)
        knowledge.confirm_air(task.body.stamp, tuple(p for p, f in frozen._snapshot_facts.items()
                              if f.knowledge is CellKnowledge.AIR))
        knowledge.observe_blocks(task.body.stamp, {p:f.block for p,f in frozen._snapshot_facts.items()
                                 if f.knowledge is CellKnowledge.BLOCK})
        worker = search.ExplorationSearchWorker()
        try:
            worker.bind(knowledge.view(), task)
            self.wait(lambda: worker.ready)
            self.assertTrue(worker.submit(task, knowledge.view()))
            self.wait(worker.poll)
            stamp = replace(task.body.stamp, sequence_id=2, world_tick=2)
            knowledge.observe_blocks(stamp, {(1, 1, 0): BlockGeometry.full_cube('minecraft:stone')})
            knowledge.invalidate(stamp, ((2, 2, 0),))
            knowledge.confirm_air(stamp, ((9, 2, 0),))
            live = knowledge.view()
            changes = worker.observe_world(live)
            self.assertEqual(set(changes), {(1, 1, 0), (2, 2, 0), (9, 2, 0)})
            task = replace(task, sequence=2, version=2)
            self.assertTrue(worker.submit(task, live))
            result = self.wait(worker.poll)
            full = WorldView.detached(live.session, live.geometry_revision, live.evidence_revision,
                {p:f for section in knowledge._sections.values() for p,f in section.items()})
            self.assertEqual(semantic(result), semantic(search.ExplorationSearchEngine().search(full, task)))
            event = [e for e in worker.wire_events if e['kind'] == 'search'][-1]
            self.assertEqual((event['changed'], event['forgotten']), (2, 1))
        finally:
            worker.close()


if __name__ == '__main__':
    unittest.main()
