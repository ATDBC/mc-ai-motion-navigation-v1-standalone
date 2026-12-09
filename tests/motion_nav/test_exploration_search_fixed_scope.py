"""Fixed-range oracle for the lazy fact source and outer-edge shortcut."""
from dataclasses import replace
import unittest
from unittest.mock import patch

from mc2p.motion_nav import exploration_search as search
from mc2p.motion_nav.world_model import BlockGeometry, CellFact, CellKnowledge, WorldView
from tests.motion_nav.test_exploration_search_worker import worker_fixture


def semantic(result):
    return replace(result, worker_started_ns=0, worker_finished_ns=0, metrics=())


class LazyFactsTests(unittest.TestCase):
    def test_scoped_incremental_and_fresh_route_certificates_match(self):
        real, task = worker_fixture(length=8)
        task = replace(task, scope_bounds=search._grow_scope(search.planning_bounds(task)))
        point = 3, 2, 0
        actual = dict(real.known_cells(search._fact_scope(task.scope_bounds)))
        incremental = search.ExplorationSearchEngine()
        prior = {}
        for sequence, value in enumerate((None, CellKnowledge.AIR, CellKnowledge.BLOCK, None), 1):
            if value is None:
                actual.pop(point, None)
            else:
                actual[point] = CellFact(value, task.body.stamp,
                    BlockGeometry.full_cube('minecraft:stone') if value is CellKnowledge.BLOCK else None)
            world = WorldView.detached(real.session, sequence, sequence, actual)
            request = replace(task, sequence=sequence, version=sequence)
            updates = {k: v for k, v in actual.items() if v != prior.get(k)}
            incremental.advance_facts(request, updates, set(prior) - actual.keys())
            fresh = search.ExplorationSearchEngine().search(world, request)
            self.assertEqual(semantic(incremental.search(world, request)), semantic(fresh))
            prior = dict(actual)

    def test_large_box_does_not_preenumerate_or_export_synthetic_cells(self):
        real, task = worker_fixture(length=3)
        bounds = replace(search.planning_bounds(task), max_x=1_000_000, max_z=1_000_000)
        scope = search._fact_scope(bounds)
        before = dict(real.known_cells(scope))
        task = replace(task, scope_bounds=bounds)
        with patch.object(search, '_ActionFacts', side_effect=AssertionError('unexpected overlay')):
            result = search.ExplorationSearchEngine().search(real, task)
        self.assertTrue(result.all_known)
        self.assertEqual(dict(real.known_cells(scope)), before)
        self.assertIs(real.cell((999_999,0,999_999)).knowledge, CellKnowledge.UNKNOWN)

    def test_unknown_tail_skips_native_proof_but_retains_questions_and_support_identity(self):
        real, task = worker_fixture(length=60)
        actual = {p: f for p, f in real.known_cells(search._fact_scope(search.planning_bounds(task)))
                  if p[0] <= 6}
        real = WorldView.detached(real.session, 2, 2, actual)
        with patch.object(search, '_prove_polyline', wraps=search._prove_polyline) as prove:
            result = search.ExplorationSearchEngine().search(real, task)
        self.assertEqual(result.status, 'complete')
        self.assertGreater(len(dict(result.metrics)['continuation']), 40)
        self.assertEqual(dict(result.metrics)['astar_calls'], 0)
        self.assertEqual(prove.call_count, 1)
        self.assertFalse(result.all_known)
        self.assertTrue(result.questions)
        self.assertEqual(result.route[-1], result.prefix_points[-1])
        self.assertGreaterEqual(result.prefix_points[-1].position[0], 5.)
        self.assertTrue(all(pos[0] >= 7 for pos, _ in result.questions))
        for leg in result.legs:
            self.assertTrue(leg.real_dependencies)
            self.assertFalse(leg.synthetic_dependencies)
            self.assertEqual(leg.end.surface_id[0], int(leg.end.position[0]))


if __name__ == '__main__':
    unittest.main()
