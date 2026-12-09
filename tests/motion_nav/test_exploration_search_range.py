"""Expansion requires two faces connected to the search boundary."""
from dataclasses import replace
import unittest

from tests.motion_nav.test_exploration_search_client import FakeWorker
from tests.sim.exploration_search_worker import DeterministicExplorationSearchWorker

from mc2p.motion_nav import exploration_search as search
from mc2p.motion_nav.world_model import Aabb, BlockGeometry, CellFact, CellKnowledge, WorldView
from tests.motion_nav.test_exploration_search_worker import worker_fixture


def wall_world(world, task, columns):
    facts = dict(world.known_cells((-40, 40, -20, 20, -40, 40)))
    wall = CellFact(CellKnowledge.BLOCK, task.body.stamp, BlockGeometry.full_cube('minecraft:stone'))
    for x, z in columns:
        for y in (1, 2, 3):
            facts[x, y, z] = wall
    return WorldView.detached(world.session, 2, 2, facts)


class ExplorationRangeTests(unittest.TestCase):
    def test_initial_scope_includes_current_body_with_16_column_margin(self):
        _, task = worker_fixture(length=3)
        bounds = search.planning_bounds(replace(task, body=replace(task.body, position=(-25.5, 1., .5))))
        self.assertEqual((bounds.min_x, bounds.max_x, bounds.min_z, bounds.max_z), (-42, 19, -16, 16))

    def test_sealed_body_and_sealed_target_do_not_expand(self):
        world, task = worker_fixture(length=4)
        for center in (0, 4):
            with self.subTest(center=center):
                sealed = wall_world(world, task, ((center+dx, dz) for dx, dz in ((-1,0), (1,0), (0,-1), (0,1))))
                result = search.ExplorationSearchEngine().search(sealed, task)
                self.assertEqual(result.status, 'no_route_within_complete_scope')
                self.assertEqual(dict(result.metrics)['scope_expansions'], 0)

    def test_expansion_budget_exhaustion_is_distinct_from_wall_clock_timeout(self):
        world, task = worker_fixture(length=3)
        blocked = wall_world(world, task, [(1, 0)])
        task = replace(task, request_template=replace(task.request_template, maximum_expansions=1))
        result = search.ExplorationSearchEngine().search(blocked, task)
        self.assertEqual(result.status, 'search_budget_exhausted')
        self.assertIn('expansion_budget', result.reasons)

    def test_expanded_request_sends_real_facts_outside_first_box(self):
        world, task = worker_fixture(length=3)
        # The first box is split in two; a second ring contains more wall
        # before the actual bypass, so an untransmitted cell yields a bad route.
        world = wall_world(world, task, [(1, z) for z in range(-18, 19)])
        worker = DeterministicExplorationSearchWorker()
        client = search.ExplorationSearchClient(worker)
        self.addCleanup(client.close)
        client.bind(world, task)
        worker.begin_frame(3)
        client.observe(world, task)
        self.assertEqual(len(worker.requests), 2)
        second = worker.requests[-1]
        self.assertEqual((second.scope_bounds.min_z, second.scope_bounds.max_z), (-32, 32))
        self.assertGreater(second.spent_expansions, 0)
        client.observe(world, task)
        self.assertEqual(client.view.status, 'complete')
        self.assertTrue(any(abs(z) >= 19 for _, _, z in dict(client._route.metrics)['continuation']))

    def test_range_never_shrinks_until_target_or_session_changes(self):
        world, task = worker_fixture(length=3)
        worker = FakeWorker()
        client = search.ExplorationSearchClient(worker)
        self.addCleanup(client.close)
        wide = replace(task, body=replace(task.body, position=(-26.5, 1., .5)))
        client.bind(world, wide)
        first = worker.submitted[-1]

        def finish(previous):
            worker.deliver(search.SearchResult(previous.identity, previous.sequence,
                previous.version, 'no_route_within_complete_scope'))

        finish(first)
        client.observe(world, replace(task, identity=replace(task.identity, excluded=((0,0,1,0),))))
        still_wide = worker.submitted[-1]
        self.assertEqual(still_wide.scope_bounds, first.scope_bounds)
        finish(still_wide)
        changed_goal = replace(task, identity=replace(task.identity, goal=('new',)), goal_position=(4.5,1.,.5))
        client.observe(world, changed_goal)
        self.assertEqual(worker.submitted[-1].scope_bounds, search.planning_bounds(changed_goal))
        finish(worker.submitted[-1])
        client.observe(world, replace(changed_goal, body=replace(task.body, position=(-26.5, 1., .5)),
            identity=replace(changed_goal.identity, excluded=((0,0,1,0),))))
        wide_layer = worker.submitted[-1]
        self.assertLess(wide_layer.scope_bounds.min_x, -16)
        finish(wide_layer)
        raised = replace(changed_goal, body=replace(task.body, position=(.5,2.,.5)),
                         identity=wide_layer.identity)
        client.observe(world, raised)
        self.assertEqual(worker.submitted[-1].scope_bounds, wide_layer.scope_bounds)
        finish(worker.submitted[-1])
        client.observe(world, replace(raised, body=replace(raised.body, position=(-26.5, 2., .5)), identity=changed_goal.identity))
        self.assertLess(worker.submitted[-1].scope_bounds.min_x, -16)
        finish(worker.submitted[-1])
        next_session = type(world.session)('second-world')
        next_world = WorldView.detached(next_session,1,1,{})
        new_task = replace(raised, identity=replace(raised.identity, world_session=next_session.value))
        client.observe(next_world, new_task)
        self.assertEqual(worker.submitted[-1].scope_bounds, search.planning_bounds(new_task))

    def test_retained_route_tracks_facts_after_body_height_changes(self):
        world, task = worker_fixture(length=3)
        floor = CellFact(CellKnowledge.BLOCK, task.body.stamp, BlockGeometry.full_cube('minecraft:stone'))
        air = CellFact(CellKnowledge.AIR, task.body.stamp)
        facts = {(x, y, z): floor if y == 0 or (x == 1 and abs(z) <= 18) else air
                 for x in range(-2, 6) for z in range(-20, 23) for y in range(4)}
        world = WorldView.detached(world.session, 9, 9, facts)
        worker = DeterministicExplorationSearchWorker()
        client = search.ExplorationSearchClient(worker)
        self.addCleanup(client.close)
        wide_bounds = search.planning_bounds(replace(task, goal_position=(.5, 1., 20.5)))
        client.bind(world, replace(task, scope_bounds=wide_bounds))
        worker.begin_frame(3)
        accepted = client.observe(world, task)
        self.assertTrue(accepted.all_known)
        face = next(face for face in accepted.prefix_faces if face.point.position[2] > 17)
        position = next(dependency.position for dependency in face.dependencies
                        if dependency.position[2] > 16)

        raised = replace(task, body=replace(task.body, position=(.5, 2., .5), movement_tick_id=3))
        client.observe(world, raised)
        self.assertEqual(worker.requests[-1].scope_bounds.max_z, wide_bounds.max_z)
        self.assertIn(position, worker.observed_facts)
        self.assertTrue(client.view.all_known)

        del facts[position]
        forgotten = WorldView.detached(world.session, 10, 10, facts)
        view = client.observe(forgotten, raised, (position,))
        self.assertFalse(view.all_known)
        self.assertEqual(view.sequence, accepted.sequence)
        self.assertLess(view.prefix_boundary, accepted.prefix_boundary)

    def test_target_side_uses_partial_support_faces_at_the_supplied_height(self):
        world, task = worker_fixture(length=3, goal=(3.5,1.5,.5))
        world = wall_world(world, task, [(1,z) for z in range(-16,17)])
        facts = dict(world.known_cells(search._fact_scope(search.planning_bounds(task))))
        facts[3,1,0] = CellFact(CellKnowledge.BLOCK, task.body.stamp,
            BlockGeometry('minecraft:smooth_stone_slab', 'boxes', (Aabb(0.,0.,0.,1.,.5,1.),)))
        world = WorldView.detached(world.session,3,3,facts)
        result = search.ExplorationSearchEngine().search(world,task)
        self.assertEqual(result.status, 'scope_expand')
        self.assertGreater(dict(result.metrics)['target_boundary_expanded'], 1)

    def test_scope_context_change_and_revert_invalidates_inflight_extent(self):
        world, task = worker_fixture()
        worker = FakeWorker()
        client = search.ExplorationSearchClient(worker)
        self.addCleanup(client.close)
        client.bind(world, replace(task, body=replace(task.body, position=(-30.5, 1., .5))))
        first = worker.submitted[-1]
        turned = replace(task, identity=replace(task.identity, goal=('turned',)), goal_position=(6.5,1.,.5))
        client.observe(world, turned)
        client.observe(world, task)
        worker.deliver(search.SearchResult(first.identity, first.sequence, first.version, 'scope_expand',
            metrics=(('expanded_nodes', 12), ('target_boundary_expanded', 5))))
        client.observe(world, task)
        self.assertEqual(len(worker.submitted), 2)
        self.assertEqual(worker.submitted[-1].scope_bounds, search.planning_bounds(task))
        self.assertEqual(worker.submitted[-1].spent_expansions, 0)
        self.assertEqual(client.diagnostics['rejections'][-1]['reason'], 'request_scope_context_changed')

    def test_budget_exhaustion_retries_twice_without_retiring_the_basis(self):
        world, task = worker_fixture()
        worker = FakeWorker()
        client = search.ExplorationSearchClient(worker)
        self.addCleanup(client.close)
        client.bind(world, task)
        for state in ('search_budget_exhausted', 'search_budget_exhausted', 'timeout_exhausted'):
            request = worker.submitted[-1]
            worker.deliver(search.SearchResult(request.identity,request.sequence,request.version,
                'search_budget_exhausted', reasons=('expansion_budget',)))
            self.assertEqual(client.observe(world,task).status,state)
        self.assertEqual(len(worker.submitted),3)
        self.assertEqual(client.view.reasons, ('expansion_budget',))


if __name__ == '__main__':
    unittest.main()
