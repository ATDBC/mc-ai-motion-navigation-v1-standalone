"""Worker delta ownership preserves route certificates and hypothetical provenance."""
from dataclasses import replace
import unittest

from mc2p.motion_nav import exploration_search as search
from mc2p.motion_nav.world_model import (
    BlockGeometry, CellFact, CellKnowledge, WorldView,
)
from tests.motion_nav.test_exploration_search_worker import worker_fixture


def facts_of(world):
    return dict(world.known_cells((-100, 100, -20, 30, -100, 100)))


def comparable(result):
    return replace(result, submitted_ns=0, worker_started_ns=0,
                   worker_finished_ns=0, received_ns=0, metrics=())


def wall_fixture():
    world, task = worker_fixture(length=6)
    facts = facts_of(world)
    for position in ((2, 1, 0), (2, 2, 0)):
        facts[position] = CellFact(CellKnowledge.BLOCK, task.body.stamp,
                                  BlockGeometry.full_cube('minecraft:stone'))
    return WorldView.detached(world.session, 1, 1, facts), task


class WorkerCacheDeltaTests(unittest.TestCase):
    def test_active_delta_and_full_validation_match_across_overwrite_and_forget(self):
        world, task = wall_fixture()
        active, reference = search.ExplorationSearchEngine(), search.ExplorationSearchEngine()
        previous = {}
        for number, updates in enumerate(({}, {(1, 1, 0): None},
                {(1, 1, 0): CellFact(CellKnowledge.AIR, task.body.stamp)},
                {(3, 1, 1): CellFact(CellKnowledge.BLOCK, task.body.stamp,
                                    BlockGeometry.full_cube('minecraft:stone'))}), 1):
            facts = facts_of(world)
            for position, fact in updates.items():
                if fact is None:
                    facts.pop(position, None)
                else:
                    facts[position] = fact
            world = WorldView.detached(world.session, number, number, facts)
            request = replace(task, sequence=number, version=number)
            delta = {p: f for p, f in facts.items() if previous.get(p) != f}
            forgotten = set(previous) - set(facts)
            active.advance_facts(request, delta, forgotten)
            left, right = active.search(world, request), reference.search(world, request)
            self.assertEqual(comparable(left), comparable(right))
            self.assertGreater(dict(left.metrics).get('astar_calls', 0), 0)
            previous = facts
        self.assertGreater(active.connection_cache.stats['connection_hits'], 0)

    def test_confirmed_boundary_clearance_is_proved_and_cached_as_real(self):
        world, task = wall_fixture()
        facts = facts_of(world)
        position = (1, 2, 0)
        del facts[position]
        before = WorldView.detached(world.session, 2, 2, facts)
        engine = search.ExplorationSearchEngine()
        engine.advance_facts(task, facts)
        first = engine.search(before, task)
        self.assertTrue(first.all_known or first.questions)
        self.assertFalse(any(leg.synthetic_dependencies for leg in first.legs))
        unaffected = {key:entry for key,entry in engine.connection_cache.connections.items()
                      if position not in entry.facts}
        self.assertTrue(unaffected)
        confirmed = CellFact(CellKnowledge.AIR, task.body.stamp)
        facts[position] = confirmed
        request = replace(task, sequence=2, version=2)
        engine.advance_facts(request, {position: confirmed})
        for key, entry in unaffected.items():
            self.assertIs(engine.connection_cache.connections.get(key), entry)
        after = WorldView.detached(world.session, 3, 3, facts)
        self.assertEqual(comparable(engine.search(after, request)),
                         comparable(search.ExplorationSearchEngine().search(after,request)))

    def test_discovered_wall_invalidates_cached_edges_before_reading_dependencies(self):
        world, task = wall_fixture()
        facts = facts_of(world)
        engine = search.ExplorationSearchEngine()
        engine.advance_facts(task, facts)
        engine.search(world,task)
        position = (1,1,0)
        prior = {key:entry for key,entry in engine.connection_cache.connections.items()
                 if position in entry.facts}
        self.assertTrue(prior)
        facts[position] = CellFact(CellKnowledge.BLOCK,task.body.stamp,
                                  BlockGeometry.full_cube('minecraft:stone'))
        request = replace(task,sequence=2,version=2)
        engine.advance_facts(request,{position:facts[position]})
        self.assertTrue(prior.keys().isdisjoint(engine.connection_cache.connections))
        world = WorldView.detached(world.session,2,2,facts)
        updated = engine.search(world,request)
        self.assertEqual(comparable(updated),comparable(search.ExplorationSearchEngine().search(world,request)))
        self.assertTrue(all(not leg.synthetic_dependencies for leg in updated.legs))

    def test_layer_change_preserves_cache_until_facts_or_y_bounds_change(self):
        world, task = wall_fixture()
        engine = search.ExplorationSearchEngine()
        engine.advance_facts(task, facts_of(world))
        engine.search(world, task)
        self.assertTrue(engine.connection_cache.connections)
        self.assertTrue(engine.connection_cache.columns)
        facts = facts_of(world)
        for x in range(-2, 9):
            for z in range(-2, 3):
                facts[x, 1, z] = CellFact(CellKnowledge.BLOCK, task.body.stamp,
                                        BlockGeometry.full_cube('minecraft:stone'))
        raised, next_task = worker_fixture(length=6, facts=facts,
            body_position=(.5, 2., .5), goal=(6.5, 2., .5))
        next_task = replace(next_task, sequence=2, version=2)
        engine.advance_facts(next_task, {})
        self.assertTrue(engine.connection_cache.connections)
        self.assertTrue(engine.connection_cache.columns)
        next_task = replace(next_task, sequence=3, version=3)
        engine.advance_facts(next_task, facts)
        result = engine.search(raised, next_task)
        reference = search.ExplorationSearchEngine().search(raised, next_task)
        self.assertEqual(comparable(result), comparable(reference))
        self.assertEqual(result.status, 'complete')

    def test_delta_outside_the_new_scope_still_invalidates_old_scope_entries(self):
        world, task = wall_fixture()
        engine = search.ExplorationSearchEngine()
        engine.advance_facts(task, facts_of(world))
        engine.search(world, task)
        changed = (1, 0, 0)
        affected = {key for key, entry in engine.connection_cache.connections.items()
                    if changed in entry.facts}
        self.assertTrue(affected)
        moved = replace(task, sequence=2, version=2,
                        body=replace(task.body, position=(100.5, 1., .5)),
                        goal_position=(106.5, 1., .5))
        engine.advance_facts(moved, {changed: CellFact(CellKnowledge.AIR, task.body.stamp)})
        self.assertFalse(affected.intersection(engine.connection_cache.connections))

    def test_unannounced_synchronous_search_does_not_authorize_future_deltas(self):
        world, task = wall_fixture()
        engine = search.ExplorationSearchEngine()
        engine.advance_facts(task, facts_of(world))
        engine.search(world, task)
        request = replace(task, sequence=2, version=2)
        engine.search(world, request)
        self.assertTrue(engine.connection_cache.connections)
        engine.advance_facts(replace(task, sequence=3, version=3), {})
        self.assertFalse(engine.connection_cache.connections)


if __name__ == '__main__':
    unittest.main()
