"""Read-only bounded facts and exact incremental scope synchronization."""
from dataclasses import replace
import itertools
import random
import unittest
from unittest.mock import patch

from mc2p.contracts.common import ContractViolation
from mc2p.motion_nav import exploration_search as search
from mc2p.motion_nav.world_model import (
    BlockGeometry, CellFact, CellKnowledge, ObservationStamp,
    WorldKnowledge, WorldSessionId, WorldView,
)
from tests.motion_nav import exploration_search_reference as reference
from tests.motion_nav.test_exploration_search_worker import worker_fixture


class KnownCellsTests(unittest.TestCase):
    def setUp(self):
        self.session = WorldSessionId('bounded-world-facts')
        self.stamp = ObservationStamp(self.session, 1, 1, 'test', 1)
        self.owner = WorldKnowledge(self.session)
        self.owner.confirm_air(self.stamp, ((-17, 1, 0), (-1, 0, 0), (0, 0, 0),
                                           (15, 1, 1), (16, 1, 1), (160, 1, 1)))

    def test_owner_and_detached_enumerate_only_known_cells_in_inclusive_bounds(self):
        view = self.owner.view()
        expected = {p:view.cell(p) for p in ((-1, 0, 0), (0, 0, 0), (15, 1, 1))}
        bounds = (-1, 15, 0, 1, 0, 1)
        self.assertEqual(dict(view.known_cells(bounds)), expected)
        detached = WorldView.detached(self.session, 1, 1,
            {p:f for section in self.owner._sections.values() for p,f in section.items()})
        self.assertEqual(dict(detached.known_cells(bounds)), expected)
        self.assertIsInstance(view.known_cells(bounds), tuple)

    def test_only_intersecting_sections_are_read_and_validated(self):
        class Sections(dict):
            def values(self):
                raise AssertionError('global section enumeration')
            def items(self):
                raise AssertionError('global section enumeration')
            def __iter__(self):
                raise AssertionError('global section enumeration')
        self.owner._sections = Sections(self.owner._sections)
        old = self.owner.view()
        later = replace(self.stamp, sequence_id=2, world_tick=2)
        self.owner.observe_blocks(later, {(160,1,1):BlockGeometry.full_cube('minecraft:stone')})
        self.assertEqual(set(dict(old.known_cells((0, 15, 0, 15, 0, 15)))),
                         {(0, 0, 0), (15, 1, 1)})
        with self.assertRaises(ContractViolation):
            old.known_cells((160, 160, 1, 1, 1, 1))

    def test_expired_evidence_and_previously_empty_sections_match_cell_reads(self):
        view = self.owner.view()
        later = replace(self.stamp, sequence_id=2, world_tick=2)
        self.owner.confirm_air(later, ((0,0,0),))
        with self.assertRaises(ContractViolation):
            view.known_cells((0, 0, 0, 0, 0, 0))
        view = self.owner.view()
        self.owner.confirm_air(replace(later, sequence_id=3), ((32,0,0),))
        with self.assertRaises(ContractViolation):
            view.known_cells((33, 33, 0, 0, 0, 0))

    def test_invalid_prisms_are_rejected(self):
        for bounds in ((0, 1), [0,1,0,1,0,1], (1,0,0,1,0,1),
                       (0,True,0,1,0,1), (0.,1,0,1,0,1)):
            with self.subTest(bounds=bounds), self.assertRaises(ContractViolation):
                self.owner.view().known_cells(bounds)


class IncrementalWorldSyncTests(unittest.TestCase):
    @staticmethod
    def mirror(module, task):
        worker = module.ExplorationSearchWorker()
        worker._task = task
        return worker

    def test_frozen_reference_proves_a_direct_ground_route(self):
        world, task = worker_fixture()
        task = reference.ExplorationSearchTask(
            reference.SearchIdentity(task.identity.world_session, task.identity.goal),
            task.sequence, task.version, task.body, task.goal_position,
            task.request_template, task.ground_profile, task.action_profiles,
            task.ground_mode_profile,
        )
        result = reference.ExplorationSearchEngine().search(world, task)

        self.assertEqual(result.status, "complete")
        self.assertEqual(tuple(point.position for point in result.prefix_points),
                         (task.body.position, task.goal_position))
        self.assertEqual(dict(result.metrics)["astar_calls"], 0)

    def test_prism_difference_is_disjoint_exact_and_at_most_six_parts(self):
        rng = random.Random(27202)
        def cells(bounds):
            return set(itertools.product(*(range(bounds[i], bounds[i+1]+1)
                                           for i in (0,2,4))))
        for _ in range(60):
            old = tuple(v for _ in range(3) for v in sorted((rng.randint(-2,2),rng.randint(-2,2))))
            new = tuple(v for i in (0,2,4) for v in (old[i]-rng.randint(0,2),old[i+1]+rng.randint(0,2)))
            parts = search._scope_difference(new, old)
            self.assertLessEqual(len(parts),6)
            union = set()
            for part in parts:
                covered = cells(part)
                self.assertTrue(union.isdisjoint(covered))
                union.update(covered)
            self.assertEqual(union, cells(new)-cells(old))

    def test_scope_growth_enumerates_only_new_slabs_and_reads_journal_changes(self):
        frozen,task = worker_fixture(length=3)
        owner = WorldKnowledge(frozen.session)
        owner.confirm_air(task.body.stamp, tuple(frozen._snapshot_facts))
        owner.observe_blocks(task.body.stamp,{p:f.block for p,f in frozen._snapshot_facts.items()
                              if f.knowledge is CellKnowledge.BLOCK})
        worker = self.mirror(search,task)
        worker.observe_world(owner.view())
        old = search._fact_scope(worker._scope)
        stamp = replace(task.body.stamp,sequence_id=2,world_tick=2)
        owner.observe_blocks(stamp,{(1,1,0):BlockGeometry.full_cube('minecraft:stone')})
        owner.invalidate(stamp,((2,2,0),))
        owner.confirm_air(stamp,((20,1,0),))
        worker._task = replace(task,goal_position=(5.5,1.,.5))
        calls=[]
        original=WorldView.known_cells
        def record(world,bounds):
            calls.append(bounds)
            return original(world,bounds)
        with patch.object(WorldView,'known_cells',record):
            changes=worker.observe_world(owner.view())
        self.assertEqual(calls, list(search._scope_difference(search._fact_scope(worker._scope),old)))
        self.assertEqual(set(changes),{(1,1,0),(2,2,0),(20,1,0)})

    def test_random_owner_and_detached_sync_matches_full_reference(self):
        frozen,task=worker_fixture(length=3)
        owner=WorldKnowledge(frozen.session)
        owner.confirm_air(task.body.stamp,tuple(frozen._snapshot_facts))
        owner.observe_blocks(task.body.stamp,{p:f.block for p,f in frozen._snapshot_facts.items()
                             if f.knowledge is CellKnowledge.BLOCK})
        rng=random.Random(27203)
        reference_bounds = reference.planning_bounds
        patcher = patch.object(reference, "planning_bounds", lambda task, _: reference_bounds(task, 16))
        patcher.start()
        self.addCleanup(patcher.stop)
        pairs={kind:(self.mirror(search,task), self.mirror(reference,task))
               for kind in ('owner','detached')}
        for frame in range(35):
            stamp=replace(task.body.stamp,sequence_id=frame+2,world_tick=frame+2)
            position=(rng.randint(-35,38),rng.randint(-2,3),rng.randint(-34,34))
            change=rng.randrange(3)
            if change==0:owner.confirm_air(stamp,(position,))
            elif change==1:owner.observe_blocks(stamp,{position:BlockGeometry.full_cube('minecraft:stone')})
            else:owner.invalidate(stamp,(position,))
            live=owner.view()
            detached=WorldView.detached(live.session,live.geometry_revision,live.evidence_revision,
                {p:f for section in owner._sections.values() for p,f in section.items()})
            for kind,world in (('owner',live),('detached',detached)):
                actual,baseline=pairs[kind]
                new_task=replace(task,goal_position=(3.5+frame/10,1.,.5))
                actual._task=baseline._task=new_task
                self.assertEqual(set(actual.observe_world(world)),set(baseline.observe_world(world)))
                self.assertEqual(actual._facts,baseline._facts)
                self.assertEqual(actual._changed,baseline._changed)
                self.assertEqual(actual._forgotten,baseline._forgotten)
                self.assertEqual(actual._scope,baseline._scope)

    def test_incomplete_journal_falls_back_to_bounded_public_snapshot(self):
        frozen,task=worker_fixture(length=3)
        worker=self.mirror(search,task)
        worker.observe_world(frozen)
        facts=dict(frozen._snapshot_facts)
        facts.pop((1,2,0))
        changed=WorldView.detached(frozen.session,2,2,facts)
        calls=[]
        original=WorldView.known_cells
        def record(world,bounds):
            calls.append(bounds)
            return original(world,bounds)
        with patch.object(WorldView,'known_cells',record):
            result=worker.observe_world(changed)
        self.assertEqual(set(result),{(1,2,0)})
        self.assertEqual(calls,[search._fact_scope(worker._scope)])
        self.assertIn((1,2,0),worker._forgotten)

    def test_live_and_detached_search_reads_preserve_same_facts(self):
        detached,task=worker_fixture(length=3)
        owner=WorldKnowledge(detached.session)
        owner.confirm_air(task.body.stamp,tuple(p for p,f in detached._snapshot_facts.items()
                           if f.knowledge is CellKnowledge.AIR))
        owner.observe_blocks(task.body.stamp,{p:f.block for p,f in detached._snapshot_facts.items()
                             if f.knowledge is CellKnowledge.BLOCK})
        engine=search.ExplorationSearchEngine()
        first=engine.search(detached,task)
        second=engine.search(owner.view(),task)
        self.assertEqual(first.status, second.status)
        self.assertEqual(first.prefix_points, second.prefix_points)
        self.assertEqual(first.questions, second.questions)
        self.assertEqual(first.legs, second.legs)
        bounds=search._fact_scope(search.planning_bounds(task))
        self.assertEqual({p:search.fact_value(f) for p,f in detached.known_cells(bounds)},
                         {p:search.fact_value(f) for p,f in owner.view().known_cells(bounds)})


if __name__=='__main__':
    unittest.main()
