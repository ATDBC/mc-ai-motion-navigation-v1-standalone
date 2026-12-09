"""Along-route surface certificates and local frontier exclusions."""
from dataclasses import replace
import unittest

from mc2p.motion_nav import exploration_search as search
from mc2p.motion_nav.world_model import Aabb, BlockGeometry, CellFact, CellKnowledge, WorldView
from tests.motion_nav.test_exploration_search_worker import worker_fixture
from tests.motion_nav.test_exploration_search_client import FakeWorker, WorldFixture, task_for, result_for


def facts(world):
    return dict(world.known_cells((-100, 100, -20, 30, -100, 100)))


class AlongRouteFacesTests(unittest.TestCase):
    def test_direct_prefix_certifies_every_crossed_column_and_round_trips(self):
        world, task = worker_fixture(length=20)
        result = search.ExplorationSearchEngine().search(world, task)
        self.assertEqual(result.status, 'complete')
        self.assertEqual({face.surface_id[0] for face in result.prefix_faces}, set(range(21)))
        self.assertTrue(all(leg.faces for leg in result.legs))
        for face in result.prefix_faces:
            self.assertTrue(face.dependencies)
            self.assertFalse(face.synthetic_positions)
            self.assertTrue(all(search.fact_value(world.cell(d.position)) == d.value
                                for d in face.dependencies))
        self.assertEqual(search.decode_search_result(search.encode_search_result(result)), result)

    def test_known_face_at_slab_height_and_upper_surface_are_distinct(self):
        world, task = worker_fixture(length=2, body_position=(.4,.5,.5), goal=(2.5,1.,.5))
        values = facts(world)
        values[0,0,0] = CellFact(CellKnowledge.BLOCK, task.body.stamp,
            BlockGeometry('minecraft:smooth_stone_slab','boxes',(Aabb(0,0,0,1,.5,1),)))
        result = search.ExplorationSearchEngine().search(WorldView.detached(world.session,2,2,values),task)
        self.assertEqual(result.status, 'complete')
        self.assertIn((0,.5), {(face.surface_id[0],face.position[1]) for face in result.prefix_faces})
        self.assertIn((1,1.), {(face.surface_id[0],face.position[1]) for face in result.prefix_faces})
        self.assertTrue(any(d.value[1] is not None and d.value[1][1]=='boxes'
                            for face in result.prefix_faces for d in face.dependencies))

    def test_thin_snow_prefix_survives_equivalent_floor_observations(self):
        world, task = worker_fixture(length=6)
        values = facts(world)
        floors = ((2, 0, 0), (4, 0, 0))
        for x, _, z in floors:
            del values[x, 0, z]
            values[x, 1, z] = CellFact(CellKnowledge.BLOCK, task.body.stamp,
                BlockGeometry.empty("minecraft:snow"))
        initial = WorldView.detached(world.session, 2, 2, dict(values))
        worker = FakeWorker()
        client = search.ExplorationSearchClient(worker)
        client.observe(initial, task)
        result = search.ExplorationSearchEngine().search(initial, worker.submitted[-1])
        self.assertTrue(result.all_known)
        self.assertEqual(result.prefix_boundary, len(result.legs))

        dirt = CellFact(CellKnowledge.BLOCK, task.body.stamp, BlockGeometry.full_cube("minecraft:dirt"))
        values[floors[0]] = dirt
        revealed = WorldView.detached(world.session, 3, 3, dict(values))
        client.observe(revealed, task)
        worker.deliver(search.decode_search_result(search.encode_search_result(result)))
        client.observe(revealed, task)
        self.assertTrue(client.view.all_known)
        original_faces = client.view.prefix_faces

        values[floors[1]] = dirt
        client.observe(WorldView.detached(world.session, 4, 4, dict(values)), task)
        self.assertTrue(client.view.all_known)
        self.assertEqual(client.view.prefix_faces, original_faces)

        values[floors[1]] = CellFact(CellKnowledge.BLOCK, task.body.stamp,
            BlockGeometry.full_cube("minecraft:blue_ice"))
        client.observe(WorldView.detached(world.session, 5, 5, dict(values)), task)
        self.assertLess(client.view.prefix_boundary, result.prefix_boundary)

    def test_worker_reproof_publishes_intermediate_faces_continuously(self):
        known, task = worker_fixture(length=20)
        values = {p:f for p,f in facts(known).items() if p[0] <= 0}
        world = WorldView.detached(known.session,2,2,values)
        worker = FakeWorker()
        client = search.ExplorationSearchClient(worker)
        self.addCleanup(client.close)
        client.observe(world, task)
        engine = search.ExplorationSearchEngine()
        first = engine.search(world, worker.submitted[-1])
        worker.deliver(first)
        client.observe(world,task)
        self.assertEqual(client.view.prefix_boundary,0)
        self.assertTrue(first.questions)
        values.update((p,f) for p,f in facts(known).items() if p[0] >= 10)
        client.observe(WorldView.detached(known.session,3,3,values),task)
        self.assertEqual(client.view.prefix_boundary,0)
        client.observe(known,task)
        self.assertEqual(client.view.prefix_boundary,0)
        worker.deliver(engine.search(known, worker.submitted[-1]))
        client.observe(known,task)
        self.assertEqual({face.surface_id[0] for face in client.view.prefix_faces},set(range(21)))
        self.assertTrue(client.view.direct)
        self.assertTrue(client.view.all_known)

    def test_excluding_unknown_departure_still_allows_another_source(self):
        world, task = worker_fixture(length=6)
        values = {p:f for p,f in facts(world).items() if p[0] <= 1}
        world = WorldView.detached(world.session,2,2,values)
        original = search.ExplorationSearchEngine().search(world,task)
        source = original.questions[0][1]
        excluded = replace(task,identity=replace(task.identity,excluded=(source,)))
        result = search.ExplorationSearchEngine().search(world,excluded)
        self.assertEqual(result.status,'complete')
        self.assertTrue(result.questions)
        self.assertNotEqual(result.questions[0][1],source)
        self.assertFalse(any(leg.start.surface_id == source and leg.synthetic_dependencies
                            for leg in result.legs))

    def test_multiple_surfaces_choose_the_route_height_and_partial_component(self):
        for height in (1., 4.):
            world, task = worker_fixture(length=3,body_position=(.5,height,.5),goal=(3.5,height,.5))
            values = facts(world)
            for x in range(-2,7):
                for z in range(-2,3):
                    values[x,3,z] = CellFact(CellKnowledge.BLOCK,task.body.stamp,
                        BlockGeometry.full_cube('minecraft:stone'))
            result = search.ExplorationSearchEngine().search(WorldView.detached(world.session,2,2,values),task)
            with self.subTest(height=height):
                self.assertEqual(result.status,'complete')
                self.assertTrue(result.prefix_faces)
                self.assertTrue(all(face.position[1] == height for face in result.prefix_faces))
        world, task = worker_fixture(length=2,body_position=(.35,1.,.5))
        values = facts(world)
        values[0,0,0] = CellFact(CellKnowledge.BLOCK,task.body.stamp,
            BlockGeometry('minecraft:stone','boxes',(Aabb(0,0,0,.7,1,1),)))
        result = search.ExplorationSearchEngine().search(WorldView.detached(world.session,2,2,values),task)
        first = result.prefix_faces[0]
        self.assertEqual(first.position,(.35,1.,.5))
        self.assertTrue(any(d.value[1] is not None and d.value[1][1]=='boxes' for d in first.dependencies))

    def test_face_only_change_filters_the_face_and_restoration_restores_it(self):
        world, task = worker_fixture(length=4)
        values = facts(world)
        worker = FakeWorker()
        client = search.ExplorationSearchClient(worker)
        client.observe(world,task)
        flight = worker.submitted[-1]
        result = search.ExplorationSearchEngine().search(world,flight)
        face = result.prefix_faces[2]
        additional = search.SearchDependency((20,2,0),search.fact_value(CellFact(CellKnowledge.AIR,task.body.stamp)))
        values[additional.position] = CellFact(CellKnowledge.AIR,task.body.stamp)
        face = replace(face,dependencies=(*face.dependencies,additional))
        result = replace(result,prefix_faces=tuple(face if f.surface_id==face.surface_id else f for f in result.prefix_faces))
        worker.deliver(result)
        world = WorldView.detached(world.session,2,2,values)
        client.observe(world,task)
        self.assertIn(face,client.view.prefix_faces)
        before = len(worker.submitted)
        values[additional.position] = CellFact(CellKnowledge.BLOCK,task.body.stamp,
            BlockGeometry.full_cube('minecraft:stone'))
        client.observe(WorldView.detached(world.session,3,3,values),task)
        self.assertNotIn(face,client.view.prefix_faces)
        self.assertEqual(len(worker.submitted),before)
        self.assertTrue(client.view.all_known)
        values[additional.position] = CellFact(CellKnowledge.AIR,task.body.stamp)
        client.observe(WorldView.detached(world.session,4,4,values),task)
        self.assertIn(face,client.view.prefix_faces)

    def test_default_and_permissive_edge_filter_have_identical_candidates(self):
        from dataclasses import fields
        world, task = worker_fixture(length=4)
        engine = search.ExplorationSearchEngine()
        bounds = search.planning_bounds(task)
        start, _ = search._surface_at(world,task.body.position)
        goal, _ = search._surface_at(world,task.goal_position)
        request = engine._request(task,world,start,goal)
        snapshot = search.planner.KnownMapSnapshot(world,bounds)
        # Registry descriptors are selected the same way as production worker.
        kwargs = dict(enabled_action_specs=tuple(s for s in search.ACTION_REGISTRY.specs if s.kind_name=='walk'))
        left = search.planner.plan_known_surface_snapshot(snapshot,task.ground_profile,task.action_profiles,request,**kwargs)
        seen = []
        right = search.planner.plan_known_surface_snapshot(snapshot,task.ground_profile,task.action_profiles,request,
            outgoing_filter=lambda edge: seen.append(edge) or True,**kwargs)
        self.assertTrue(seen)
        for field in fields(left):
            if field.name != 'cost_timings':
                self.assertEqual(getattr(left,field.name),getattr(right,field.name),field.name)

    def test_exclusion_changes_reuse_geometry_cache_without_poisoning_it(self):
        world, task = worker_fixture(length=6)
        values = {p:f for p,f in facts(world).items() if p[0] <= 1}
        for y in (1,2):
            values[3,y,0] = CellFact(CellKnowledge.BLOCK,task.body.stamp,
                BlockGeometry.full_cube('minecraft:stone'))
        world = WorldView.detached(world.session,2,2,values)
        engine = search.ExplorationSearchEngine()
        engine.advance_facts(task,values)
        original = engine.search(world,task)
        self.assertEqual(original.status,'complete')
        source = original.questions[0][1]
        excluded = replace(task,sequence=2,version=2,
            identity=replace(task.identity,excluded=(source,source)))
        self.assertEqual(excluded.identity.excluded,(source,))
        engine.advance_facts(excluded,{})
        blocked = engine.search(world,excluded)
        self.assertEqual(blocked.status,'complete')
        self.assertNotEqual(blocked.questions[0][1],source)
        self.assertGreater(dict(blocked.metrics)['cache_hits'],0)
        restored = replace(task,sequence=3,version=3)
        engine.advance_facts(restored,{})
        answer = engine.search(world,restored)
        self.assertEqual(answer.route,original.route)
        self.assertEqual(answer.questions,original.questions)
        self.assertGreater(dict(answer.metrics)['cache_hits'],0)

    def test_answered_failure_basis_is_idle_while_its_replacement_is_pending(self):
        fixture = WorldFixture()
        worker = FakeWorker()
        client = search.ExplorationSearchClient(worker)
        task = task_for(fixture)
        client.observe(fixture.world(),task)
        flight = worker.submitted[-1]
        missing = (9,0,0)
        worker.deliver(result_for(flight,fixture,status='no_known_route',missing=(missing,)))
        client.observe(fixture.world(),task)
        self.assertEqual(client.view.status,'no_known_route')
        client.observe(fixture.world(),task)
        self.assertEqual(client.view.status,'no_known_route')
        self.assertEqual(len(worker.submitted),1)
        fixture.put(missing,'air')
        client.observe(fixture.world(),task)
        self.assertEqual(client.view.status,'idle')
        self.assertEqual(client.view.missing,())
        self.assertEqual(len(worker.submitted),2)
        client.observe(fixture.world(),task)
        self.assertEqual(client.view.status,'idle')

    def test_failure_already_answered_during_flight_does_not_publish_terminal_status(self):
        fixture = WorldFixture()
        worker = FakeWorker()
        client = search.ExplorationSearchClient(worker)
        task = task_for(fixture)
        client.observe(fixture.world(),task)
        flight = worker.submitted[-1]
        missing = (9,0,0)
        fixture.put(missing,'air')
        worker.deliver(result_for(flight,fixture,status='no_known_route',missing=(missing,)))
        client.observe(fixture.world(),task)
        self.assertEqual(client.view.status,'idle')
        self.assertEqual(len(worker.submitted),2)


if __name__=='__main__':unittest.main()
