"""Multi-frame facts, request ownership and advisory prefix behavior."""
from __future__ import annotations

from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from mc2p.contracts.common import ContractViolation
from mc2p.motion_nav import exploration_search as search
from mc2p.motion_nav.navigation_session import NavigationSessionProfiles
from mc2p.motion_nav.world_model import (
    Aabb, BlockGeometry, CellFact, CellKnowledge, ObservationStamp, WorldKnowledge, WorldSessionId,
    WorldView,
)


class WorldFixture:
    def __init__(self, session='search-client'):
        self.session = WorldSessionId(session)
        self.revision = 0
        self.facts = {}
        self.put((0, -1, 0), 'block')
        self.put((2, 0, 0), 'air')

    def fact(self, kind, block=None):
        if kind == 'unknown':
            return CellFact(CellKnowledge.UNKNOWN)
        stamp = ObservationStamp(self.session, self.revision, self.revision, 'clock', self.revision)
        return CellFact(CellKnowledge(kind), stamp,
                        (block or BlockGeometry.full_cube('minecraft:stone')) if kind == 'block' else None)

    def put(self, position, kind, block=None):
        self.revision += 1
        if kind == 'unknown':
            self.facts.pop(position, None)
        else:
            self.facts[position] = self.fact(kind, block)
        return self

    def world(self):
        return WorldView.detached(self.session, self.revision, self.revision, self.facts)


class FakeWorker:
    def __init__(self, ready=True):
        self.ready = ready
        self.submitted = []
        self.responses = []
        self.closed = False
        self.started = False
        self.before = {}
        self.session = None
        self.active = None

    def bind(self, world, task):
        self.started = True
        self.before = {p: search.fact_value(f) for p, f in world._snapshot_facts.items()}
        self.session = world.session

    def observe_world(self, world, changed_cells=None):
        after = {p: search.fact_value(f) for p, f in world._snapshot_facts.items()}
        unknown = search.fact_value(CellFact(CellKnowledge.UNKNOWN))
        changed = tuple(sorted(p for p in set(self.before) | set(after)
                               if self.before.get(p, unknown) != after.get(p, unknown)))
        self.before, self.session = after, world.session
        return changed

    @property
    def observed_facts(self):
        return self.before

    def submit(self, task, world, changed_cells=None):
        if not self.ready or self.active is not None:
            return False
        self.submitted.append(task)
        self.active = task
        return True

    def poll(self):
        if not self.responses:
            return None
        result = self.responses.pop(0)
        if self.active is not None and result.sequence == self.active.sequence:
            self.active = None
        return result

    def deliver(self, result):
        self.responses.append(result)

    def close(self):
        self.closed = True
        self.release()

    def release(self):
        self.active = None
        self.responses.clear()
        self.before.clear()
        self.session = None


def task_for(fixture, **identity_changes):
    identity = search.SearchIdentity(fixture.session.value, ('goal', 0, (60., 0., 0.)),
                                      ('explore', 1))
    identity = replace(identity, **identity_changes)
    return search.ExplorationSearchTask(identity, 0, 0,
        SimpleNamespace(position=(0., 0., 0.)), (60., 0., 0.), None, None,
        SimpleNamespace(all_profiles=lambda: ()))


def result_for(task, fixture, *, positions=(0., 20., 40., 60.), prefix=1,
               groups=(), known=False, origin_synthetic=False, status='complete', missing=(),
               assumed=(), blocked=()):
    points = tuple(search.SearchPoint((x, 0., 0.), (int(x), 0, 0, 0)) for x in positions)
    air = search.fact_value(fixture.fact('air'))
    floor = search.SearchDependency((0, -1, 0), search.fact_value(fixture.fact('block')))
    real = search.SearchDependency((2, 0, 0), air)
    origin = search.SearchDependency((0, 1, 0), air)
    legs = []
    for index, (a, b) in enumerate(zip(points, points[1:])):
        dependency = search.SearchDependency((int(a.position[0]) + 5, 0, 0), air)
        real_deps = (real,) if index == 0 else ((dependency,) if known else ())
        synthetic = () if known or index == 0 else (dependency,)
        legs.append(search.SearchLeg(a, b, (a, b), real_deps, synthetic))
    return search.SearchResult(task.identity, task.sequence, task.version, status,
        route=points, legs=tuple(legs), groups=groups,
        origin_real_dependencies=(floor,),
        origin_synthetic_dependencies=(origin,) if origin_synthetic else (),
        prefix_boundary=prefix, prefix_points=points[:prefix + 1],
        start_missing=((0, 1, 0),) if origin_synthetic else (), missing=missing,
        all_known=known, bounds=(-10, 70, -2, 3, -10, 10, False, 0),
        submitted_ns=task.submitted_ns, worker_started_ns=11, worker_finished_ns=12,
        metrics=(('continuation_facts', assumed), ('blocked_facts', blocked)))


class ExplorationClientTests(unittest.TestCase):
    def setUp(self):
        self.fixture = WorldFixture()
        self.worker = FakeWorker()
        self.task = task_for(self.fixture)
        self.client = search.ExplorationSearchClient(self.worker, clock_ns=lambda: 20)
        self.client.bind(self.fixture.world(), self.task)
        self.addCleanup(self.client.close)

    def observe(self, task=None):
        return self.client.observe(self.fixture.world(), task or self.task)

    def adopt(self, **kwargs):
        result = result_for(self.worker.submitted[-1], self.fixture, **kwargs)
        self.worker.deliver(result)
        return self.observe()

    def test_worker_starts_at_bind_but_submission_waits_until_ready(self):
        fixture = WorldFixture()
        worker = FakeWorker(ready=False)
        client = search.ExplorationSearchClient(worker)
        self.addCleanup(client.close)
        task = task_for(fixture)
        client.bind(fixture.world(), task)
        self.assertTrue(worker.started)
        self.assertEqual(worker.submitted, [])
        for _ in range(3):
            client.observe(fixture.world(), task)
        self.assertEqual(worker.submitted, [])
        worker.ready = True
        client.observe(fixture.world(), task)
        self.assertEqual(len(worker.submitted), 1)
        worker.deliver(result_for(worker.submitted[-1], fixture))
        self.assertEqual(client.observe(fixture.world(), task).prefix_boundary, 1)

    def test_no_route_submits_once_while_pending(self):
        for _ in range(6):
            self.observe()
        self.assertEqual(len(self.worker.submitted), 1)

    def test_outside_route_changes_and_same_fact_refresh_do_not_submit(self):
        self.adopt()
        self.fixture.put((90, 0, 90), 'block')
        self.observe()
        self.fixture.put((2, 0, 0), 'air')
        self.observe()
        self.assertEqual(len(self.worker.submitted), 1)

    def test_real_prefix_change_and_forgetting_retreat_and_submit(self):
        for kind in ('block', 'unknown'):
            with self.subTest(kind=kind):
                fixture = WorldFixture()
                worker = FakeWorker()
                task = task_for(fixture)
                client = search.ExplorationSearchClient(worker)
                client.bind(fixture.world(), task)
                worker.deliver(result_for(worker.submitted[-1], fixture))
                client.observe(fixture.world(), task)
                fixture.put((2, 0, 0), kind)
                view = client.observe(fixture.world(), task)
                self.assertEqual(view.prefix_boundary, 0)
                self.assertFalse(view.all_known)
                self.assertEqual(len(worker.submitted), 2)
                self.assertIn('known_prefix_changed', client.diagnostics['requests'][-1]['triggers'])
                client.close()

    def test_synthetic_change_invalidates_tail_and_submits(self):
        self.adopt()
        self.fixture.put((25, 0, 0), 'block')
        view = self.observe()
        self.assertEqual(view.prefix_boundary, 1)
        self.assertFalse(view.suffix_valid)
        self.assertEqual(view.route, view.prefix_points)
        self.assertEqual(len(self.worker.submitted), 2)
        self.assertIn('synthetic_dependency_changed', self.client.diagnostics['requests'][-1]['triggers'])

    def test_confirmation_advances_without_resubmission(self):
        self.adopt()
        self.fixture.put((25, 0, 0), 'air')
        view = self.observe()
        self.assertEqual(view.prefix_boundary, 2)
        self.assertEqual(view.prefix_points[-1].position, (40., 0., 0.))
        self.assertEqual(view.questions, (((45, 0, 0), (40, 0, 0, 0)),))
        self.assertEqual(len(self.worker.submitted), 1)
        self.fixture.put((45, 0, 0), 'air')
        view = self.observe()
        self.assertEqual(view.prefix_boundary, 3)
        self.assertTrue(view.all_known)
        self.assertEqual(view.questions, ())
        self.assertEqual(len(self.worker.submitted), 1)

    def test_out_of_order_confirmation_stays_contiguous(self):
        self.adopt()
        self.fixture.put((45, 0, 0), 'air')
        self.assertEqual(self.observe().prefix_boundary, 1)
        self.fixture.put((25, 0, 0), 'air')
        self.assertEqual(self.observe().prefix_boundary, 3)
        self.assertEqual(len(self.worker.submitted), 1)

    def support_case(self, *, backing=False, prefix=1, allowed_materials=None):
        fixture = WorldFixture()
        support = (25, -1, 0)
        below = (25, -2, 0)
        if backing:
            fixture.put(below, 'block')
        worker = FakeWorker()
        config = Path(__file__).resolve().parents[2] / 'config/motion-navigation'
        profile = NavigationSessionProfiles.load(config).ground
        if allowed_materials is not None:
            profile = replace(profile, support_materials=frozenset(allowed_materials))
        task = replace(task_for(fixture), ground_profile=profile)
        client = search.ExplorationSearchClient(worker, clock_ns=lambda: 20)
        self.addCleanup(client.close)
        client.bind(fixture.world(), task)
        result = result_for(worker.submitted[-1], fixture, prefix=prefix,
                            assumed=((support,search._HYPOTHETICAL_SUPPORT_VALUE),))
        expected = search.SearchDependency(support, search.fact_value(fixture.fact('block')))
        leg = result.legs[1]
        real = (search.SearchDependency(below, search.fact_value(fixture.facts[below])),) if backing else ()
        face = search.SearchFace(leg.end, (expected, *real), (support,))
        leg = replace(leg, real_dependencies=real, synthetic_dependencies=(expected,), faces=(face,))
        result = replace(result, legs=(result.legs[0], leg, result.legs[2]),
                         prefix_faces=(face,) if prefix > 1 else ())
        worker.deliver(result)
        return fixture, worker, task, client, support, below, face

    def test_equivalent_known_floor_confirms_group_and_face_without_new_search(self):
        for material in ('cobblestone', 'sand', 'gravel'):
            with self.subTest(material=material):
                fixture, worker, task, client, support, _, face = self.support_case()
                client.observe(fixture.world(), task)
                block = BlockGeometry.full_cube(f'minecraft:{material}')
                fixture.put(support, 'block', block)
                world = fixture.world()
                view = client.observe(world, task)
                self.assertEqual(view.prefix_boundary, 2)
                published = next(item for item in view.prefix_faces if item.point == face.point)
                self.assertEqual(published.dependencies[0].value, search.fact_value(world.cell(support)))
                self.assertTrue(view.suffix_valid)
                self.assertEqual(client._hypothetical_version, 0)
                self.assertEqual(len(worker.submitted), 1)
                self.assertEqual(world.cell(support).block.material_key, f'minecraft:{material}')

    def test_equivalent_support_observed_inflight_keeps_returned_prefix(self):
        fixture, worker, task, client, support, _, face = self.support_case(prefix=2)
        fixture.put(support, 'block', BlockGeometry.full_cube('minecraft:sand'))
        view = client.observe(fixture.world(), task)
        self.assertEqual(view.prefix_boundary, 2)
        self.assertIn(face.point, tuple(item.point for item in view.prefix_faces))
        self.assertTrue(view.suffix_valid)
        self.assertEqual(len(worker.submitted), 1)

    def test_different_geometry_effect_or_profile_still_invalidates(self):
        for block, allowed in (
            (BlockGeometry('minecraft:smooth_stone_slab', 'boxes',
                           (Aabb(0., 0., 0., 1., .5, 1.),)), None),
            (BlockGeometry.full_cube('minecraft:magma_block'), None),
            (BlockGeometry.full_cube('minecraft:sand'), ('minecraft:stone',)),
        ):
            with self.subTest(block=block):
                fixture, worker, task, client, support, _, face = self.support_case(allowed_materials=allowed)
                client.observe(fixture.world(), task)
                fixture.put(support, 'block', block)
                view = client.observe(fixture.world(), task)
                self.assertFalse(view.suffix_valid)
                self.assertEqual(view.prefix_boundary, 1)
                self.assertNotIn(face.point, tuple(item.point for item in view.prefix_faces))
                self.assertEqual(client._hypothetical_version, 1)
                self.assertIn('synthetic_dependency_changed', client.diagnostics['requests'][-1]['triggers'])

    def test_real_support_of_confirmed_sand_still_invalidates_when_removed(self):
        for change in ('backing_removed', 'sand_fell', 'sand_replaced'):
            with self.subTest(change=change):
                fixture, _, task, client, support, below, face = self.support_case(backing=True)
                client.observe(fixture.world(), task)
                fixture.put(support, 'block', BlockGeometry.full_cube('minecraft:sand'))
                self.assertEqual(client.observe(fixture.world(), task).prefix_boundary, 2)
                if change == 'sand_replaced':
                    fixture.put(support, 'block', BlockGeometry.full_cube('minecraft:cobblestone'))
                else:
                    fixture.put(below if change == 'backing_removed' else support, 'air')
                view = client.observe(fixture.world(), task)
                self.assertFalse(view.suffix_valid)
                self.assertEqual(view.prefix_boundary, 1)
                self.assertNotIn(face.point, tuple(item.point for item in view.prefix_faces))
                self.assertIn('known_prefix_changed', client.diagnostics['requests'][-1]['triggers'])

    def test_indivisible_group_advances_only_as_a_whole(self):
        self.adopt(groups=(search.ProofGroup(1, 3),))
        self.fixture.put((25, 0, 0), 'air')
        view = self.observe()
        self.assertEqual(view.prefix_boundary, 1)
        self.assertEqual(view.questions, (((45, 0, 0), (40, 0, 0, 0)),))
        self.fixture.put((45, 0, 0), 'air')
        self.assertEqual(self.observe().prefix_boundary, 3)

    def test_confirmed_cell_overwrite_or_forgetting_retreats(self):
        for kind in ('block', 'unknown'):
            with self.subTest(kind=kind):
                fixture = WorldFixture()
                worker = FakeWorker()
                task = task_for(fixture)
                client = search.ExplorationSearchClient(worker)
                client.bind(fixture.world(), task)
                worker.deliver(result_for(worker.submitted[-1], fixture))
                client.observe(fixture.world(), task)
                fixture.put((25, 0, 0), 'air')
                self.assertEqual(client.observe(fixture.world(), task).prefix_boundary, 2)
                fixture.put((25, 0, 0), kind)
                self.assertEqual(client.observe(fixture.world(), task).prefix_boundary, 1)
                self.assertEqual(len(worker.submitted), 2)
                client.close()

    def test_origin_unknown_confirmation_is_separate_from_synthetic_support(self):
        view = self.adopt(origin_synthetic=True)
        self.assertEqual(view.prefix_points, ())
        self.assertEqual(view.questions, (((0, 1, 0), (0, 0, 0, 0)),))
        self.fixture.put((0, 1, 0), 'air')
        view = self.observe()
        self.assertEqual(view.prefix_boundary, 1)
        self.assertEqual(view.start_missing, ())

    def test_same_face_origin_confirmation_promotes_all_known(self):
        result = result_for(self.worker.submitted[-1], self.fixture,
                            positions=(0.,), prefix=0, origin_synthetic=True,
                            status='no_graph_search_needed')
        self.worker.deliver(result)
        self.observe()
        self.fixture.put((0, 1, 0), 'air')
        view = self.observe()
        self.assertTrue(view.all_known)
        self.assertEqual(view.prefix_points, result.route)

    def test_short_prefix_persistent_frames_submit_once(self):
        self.adopt(positions=(0., 5., 25.), prefix=1)
        self.assertEqual(len(self.worker.submitted), 2)
        for _ in range(10):
            self.observe()
        self.assertEqual(len(self.worker.submitted), 2)
        self.worker.deliver(result_for(self.worker.submitted[-1], self.fixture,
                            positions=(0., 5., 25.), prefix=1))
        self.observe()
        self.assertEqual(len(self.worker.submitted), 2)

    def test_prefix_advance_rearms_short_request_without_repeating(self):
        self.adopt(positions=(0., 5., 10., 30.), prefix=1)
        self.fixture.put((10, 0, 0), 'air')
        self.observe()
        for _ in range(3):
            self.observe()
        self.worker.deliver(result_for(self.worker.submitted[-1], self.fixture,
                            positions=(0., 5., 10., 30.), prefix=1))
        self.observe()
        self.assertEqual(len(self.worker.submitted), 3)
        self.assertEqual(self.client.view.prefix_boundary, 2)

    def test_u_shaped_prefix_keeps_the_projected_leg_before_requesting_more(self):
        candidate = result_for(self.worker.submitted[-1], self.fixture,
                               positions=(0., 20., 21., 40., 60.), prefix=3)
        points = tuple(replace(p, position=position) for p, position in zip(
            candidate.route, ((0., 0., 0.), (20., 0., 0.), (20., 0., 2.),
                              (0., 0., 2.), (0., 0., 20.)), strict=True,
        ))
        legs = tuple(replace(leg, start=a, end=b, geometry=(a, b),
                             synthetic_dependencies=() if index < 3 else leg.synthetic_dependencies)
                     for index, (leg, a, b) in enumerate(zip(candidate.legs, points, points[1:])))
        self.worker.deliver(replace(candidate, route=points, legs=legs, prefix_points=points[:4]))
        middle = replace(self.task, body=SimpleNamespace(position=(10., 0., 1.)))

        self.assertEqual(self.observe(middle).remaining_prefix_blocks, 32.)
        self.assertEqual(len(self.worker.submitted), 1)
        on_return_leg = replace(self.task, body=SimpleNamespace(position=(10., 0., 2.)))
        self.assertEqual(self.observe(on_return_leg).remaining_prefix_blocks, 10.)
        self.assertEqual(self.observe(middle).remaining_prefix_blocks, 10.)
        self.assertEqual(self.client.diagnostics["requests"][-1]["triggers"], ("short_prefix",))

    def test_ordinary_body_motion_only_triggers_short_threshold(self):
        self.adopt()
        moved = replace(self.task, body=SimpleNamespace(position=(9., 0., 0.)))
        self.observe(moved)
        self.assertEqual(len(self.worker.submitted), 2)
        self.assertIn('short_prefix', self.client.diagnostics['requests'][-1]['triggers'])

    def test_all_known_route_ignores_motion_without_external_event(self):
        self.adopt(positions=(0., 20.), prefix=1, known=True)
        moved = replace(self.task, body=SimpleNamespace(position=(100., 0., 0.)))
        self.assertTrue(self.observe(moved).all_known)
        self.assertEqual(len(self.worker.submitted), 1)

    def test_external_body_and_attach_events_each_submit_current_body(self):
        self.adopt(positions=(0., 20.), prefix=1, known=True)
        moved = replace(self.task, body=SimpleNamespace(position=(30., 0., 0.)))
        self.client.body_displaced()
        self.observe(moved)
        self.assertEqual(self.worker.submitted[-1].body.position, (30., 0., 0.))
        self.assertIn('body_displaced', self.client.diagnostics['requests'][-1]['triggers'])
        self.worker.deliver(result_for(self.worker.submitted[-1], self.fixture,
                            positions=(0., 20.), prefix=1, known=True))
        self.observe(moved)
        self.client.route_rejected('route_advice_not_attachable')
        self.observe(moved)
        self.assertIn('route_advice_not_attachable', self.client.diagnostics['requests'][-1]['triggers'])

    def test_external_events_rearm_on_body_or_dependency_changes(self):
        for trigger in ('route_advice_not_attachable', 'body_displaced'):
            with self.subTest(trigger=trigger):
                fixture = WorldFixture()
                worker = FakeWorker()
                task = task_for(fixture)
                client = search.ExplorationSearchClient(worker)
                self.addCleanup(client.close)
                client.bind(fixture.world(), task)

                def complete():
                    worker.deliver(result_for(worker.submitted[-1], fixture,
                                              positions=(0., 20.), prefix=1, known=True))
                    return client.observe(fixture.world(), task)

                def event():
                    if trigger == 'body_displaced':
                        client.body_displaced()
                    else:
                        client.route_rejected(trigger)
                    return client.observe(fixture.world(), task)

                self.assertTrue(complete().all_known)
                event()
                self.assertIn(trigger, client.diagnostics['requests'][-1]['triggers'])
                complete()
                fixture.put((8, 0, 0), 'block')
                for _ in range(3):
                    event()
                self.assertEqual(len(worker.submitted), 2)
                task = replace(task, body=SimpleNamespace(position=(3., 0., 0.)))
                event()
                self.assertEqual(len(worker.submitted), 3)
                self.assertEqual(worker.submitted[-1].body.position, task.body.position)
                self.assertTrue(complete().all_known)
                fixture.put((2, 0, 0), 'block')
                event()
                self.assertEqual(len(worker.submitted), 4)
                self.assertIn(trigger, client.diagnostics['requests'][-1]['triggers'])

    def test_identity_changes_reject_old_result_and_coalesce_latest(self):
        for field, value, trigger in (
            ('goal', ('new-goal',), 'goal_changed'),
            ('intent', ('new-intent',), 'intent_changed'),
            ('excluded', ((4, 0, 0, 0),), 'excluded_changed'),
            ('enabled_actions', ('walk', 'step'), 'enabled_actions_changed'),
        ):
            with self.subTest(field=field):
                fixture = WorldFixture()
                worker = FakeWorker()
                task = task_for(fixture)
                client = search.ExplorationSearchClient(worker)
                client.bind(fixture.world(), task)
                old = worker.submitted[-1]
                newer = replace(task, identity=replace(task.identity, **{field: value}),
                                body=SimpleNamespace(position=(7., 0., 0.)))
                client.observe(fixture.world(), newer)
                newest = replace(newer, body=SimpleNamespace(position=(8., 0., 0.)))
                client.body_displaced()
                client.route_rejected('route_advice_not_attachable')
                client.observe(fixture.world(), newest)
                self.assertEqual(len(worker.submitted), 1)
                worker.deliver(result_for(old, fixture))
                client.observe(fixture.world(), newest)
                self.assertEqual(len(worker.submitted), 2)
                self.assertEqual(worker.submitted[-1].body.position, (8., 0., 0.))
                self.assertIn(trigger, client.diagnostics['requests'][-1]['triggers'])
                self.assertEqual(client.diagnostics['rejections'][-1]['reason'], 'request_identity_changed')
                client.close()

    def test_session_change_rejects_old_and_uses_new_session(self):
        old = self.worker.submitted[-1]
        fixture = WorldFixture('new-session')
        task = task_for(fixture)
        self.client.observe(fixture.world(), task)
        self.worker.deliver(result_for(old, self.fixture))
        self.client.observe(fixture.world(), task)
        self.assertEqual(len(self.worker.submitted), 2)
        self.assertEqual(self.worker.submitted[-1].identity.world_session, 'new-session')

    def test_prefix_changed_during_search_rejects_result(self):
        result = result_for(self.worker.submitted[-1], self.fixture)
        self.fixture.put((2, 0, 0), 'block')
        self.observe()
        self.worker.deliver(result)
        self.observe()
        self.assertEqual(self.client.diagnostics['rejections'][-1]['reason'], 'known_prefix_changed')
        self.assertEqual(len(self.worker.submitted), 2)

    def test_only_stale_suffix_adopts_prefix_and_never_promotes_old_suffix(self):
        result = result_for(self.worker.submitted[-1], self.fixture)
        self.fixture.put((25, 0, 0), 'block')
        self.observe()
        self.worker.deliver(result)
        view = self.observe()
        self.assertEqual(view.prefix_boundary, 1)
        self.assertFalse(view.suffix_valid)
        self.assertFalse(view.all_known)
        self.assertEqual(len(self.worker.submitted), 2)
        self.fixture.put((25, 0, 0), 'air').put((45, 0, 0), 'air')
        view = self.observe()
        self.assertEqual(view.prefix_boundary, 1)
        self.assertFalse(view.all_known)
        self.assertEqual(view.route, view.prefix_points)

    def test_hard_no_route_states_wait_for_scoped_facts(self):
        for status in ('no_route_within_complete_scope', 'scope_too_small', 'unsupported'):
            with self.subTest(status=status):
                fixture = WorldFixture()
                worker = FakeWorker()
                task = task_for(fixture)
                client = search.ExplorationSearchClient(worker)
                client.bind(fixture.world(), task)
                worker.deliver(result_for(worker.submitted[-1], fixture, status=status,
                    assumed=(((6,0,0),('air',None)),)))
                client.observe(fixture.world(), task)
                client.observe(fixture.world(), replace(task, body=SimpleNamespace(position=(3., 0., 0.))))
                fixture.put((100, 0, 100), 'air')
                client.observe(fixture.world(), task)
                self.assertEqual(len(worker.submitted), 1)
                fixture.put((6, 0, 0), 'air')
                client.observe(fixture.world(), task)
                self.assertEqual(len(worker.submitted), 1)
                fixture.put((6, 0, 0), 'block')
                client.observe(fixture.world(), task)
                self.assertEqual(len(worker.submitted), 2)
                client.close()

    def test_no_known_route_waits_for_missing_information(self):
        missing = (100, 0, 100)
        result = result_for(self.worker.submitted[-1], self.fixture,
                            status='no_known_route', missing=(missing,))
        self.worker.deliver(result)
        self.observe()
        for _ in range(3):
            self.observe()
        self.assertEqual(len(self.worker.submitted), 1)
        self.fixture.put(missing, 'air')
        self.observe()
        self.assertEqual(len(self.worker.submitted), 2)
        self.assertIn('missing_information_known', self.client.diagnostics['requests'][-1]['triggers'])

    def test_waiting_includes_collision_owner_below_scope(self):
        result = result_for(self.worker.submitted[-1], self.fixture,
                            status='scope_too_small', assumed=(((6,-4,0),('air',None)),))
        self.worker.deliver(result)
        self.observe()
        # min feet -2 needs the owner at -4 for a protruding collision box.
        self.fixture.put((6, -4, 0), 'block')
        self.observe()
        self.assertEqual(len(self.worker.submitted), 2)

    def test_failure_view_keeps_real_start_missing_cells(self):
        missing = (0, 1, 0)
        result = replace(result_for(self.worker.submitted[-1], self.fixture,
                         status='no_known_route'), start_missing=(missing,))
        self.worker.deliver(result)
        self.assertEqual(self.observe().start_missing, (missing,))
        self.fixture.put(missing, 'air')
        self.assertEqual(self.observe().start_missing, ())

    def test_no_known_route_exposes_requested_missing_information(self):
        missing = (9, 3, 0)
        self.worker.deliver(result_for(self.worker.submitted[-1], self.fixture,
                            status='no_known_route', missing=(missing,)))
        self.assertEqual(self.observe().missing, (missing,))

    def test_waiting_reacts_to_changes_while_result_was_inflight(self):
        result = result_for(self.worker.submitted[-1], self.fixture, status='scope_too_small',
                            assumed=(((6,0,0),('air',None)),))
        self.fixture.put((6, 0, 0), 'block')
        self.observe()
        self.worker.deliver(result)
        self.observe()
        self.assertEqual(len(self.worker.submitted), 2)

    def test_timeout_is_initial_attempt_plus_two_retries_then_wait(self):
        for _ in range(3):
            self.worker.deliver(result_for(self.worker.submitted[-1], self.fixture, status='timeout',
                                           assumed=(((6,0,0),('air',None)),)))
            self.observe()
        self.assertEqual(len(self.worker.submitted), 3)
        self.assertEqual(self.client.view.status, 'timeout_exhausted')
        for _ in range(5):
            self.observe()
        self.assertEqual(len(self.worker.submitted), 3)
        self.fixture.put((6, 0, 0), 'air')
        self.observe()
        self.assertEqual(len(self.worker.submitted), 3)
        self.fixture.put((6, 0, 0), 'block')
        self.observe()
        self.assertEqual(len(self.worker.submitted), 4)

    def test_scoped_fact_changes_reset_timeout_basis_without_existing_route(self):
        for index in range(4):
            self.fixture.put((10 + index, 0, 0), 'block')
            self.worker.deliver(result_for(self.worker.submitted[-1], self.fixture,
                                          status='timeout', assumed=(((10+index,0,0),('air',None)),)))
            self.observe()
            self.assertNotEqual(self.client.view.status, 'timeout_exhausted')
        self.assertEqual(len(self.worker.submitted), 5)

    def test_timeout_preserves_current_valid_route(self):
        self.adopt(positions=(0., 20.), prefix=1, known=True)
        original = self.client.view.prefix_points
        self.client.route_rejected('route_advice_not_attachable')
        self.observe()
        self.worker.deliver(result_for(self.worker.submitted[-1], self.fixture, status='timeout'))
        self.assertEqual(self.observe().prefix_points, original)

    def test_new_basis_while_timeout_inflight_gets_its_own_retry_budget(self):
        self.client.body_displaced()
        moved = replace(self.task, body=SimpleNamespace(position=(5., 0., 0.)))
        self.observe(moved)
        self.worker.deliver(result_for(self.worker.submitted[-1], self.fixture, status='timeout'))
        self.observe(moved)
        self.assertEqual(len(self.worker.submitted), 2)
        for _ in range(3):
            self.worker.deliver(result_for(self.worker.submitted[-1], self.fixture, status='timeout'))
            self.observe(moved)
        self.assertEqual(len(self.worker.submitted), 4)
        self.assertEqual(self.client.view.status, 'timeout_exhausted')

    def test_full_and_compact_result_follow_same_new_admission_rules(self):
        fixture = WorldFixture()
        clients, workers = [], []
        task = task_for(fixture)
        for _ in range(2):
            worker = FakeWorker()
            client = search.ExplorationSearchClient(worker, clock_ns=lambda: 20)
            client.bind(fixture.world(), task)
            clients.append(client)
            workers.append(worker)
            self.addCleanup(client.close)
        full = result_for(workers[0].submitted[-1], fixture,
                          groups=(search.ProofGroup(1, 3),))
        workers[0].deliver(full)
        workers[1].deliver(search.decode_search_result(search.encode_search_result(full)))
        for event in (None, ((45, 0, 0), 'air'), ((25, 0, 0), 'air'), ((25, 0, 0), 'unknown')):
            if event:
                fixture.put(*event)
            views = [client.observe(fixture.world(), task) for client in clients]
            self.assertEqual(views[0], views[1])
        for worker in workers:
            stale = result_for(worker.submitted[-1], fixture)
            fixture.put((45, 0, 0), 'block')
            worker.deliver(stale if worker is workers[0] else search.decode_search_result(search.encode_search_result(stale)))
        views = [client.observe(fixture.world(), task) for client in clients]
        self.assertEqual(views[0], views[1])

    def test_same_face_confirmation_retains_whole_original_geometry(self):
        result = result_for(self.worker.submitted[-1], self.fixture,
                            positions=(0.,), prefix=0, origin_synthetic=True,
                            status='no_graph_search_needed')
        other = search.SearchPoint((.4, 0., 0.), result.route[0].surface_id)
        result = replace(result, route=(*result.route, other), prefix_points=())
        self.worker.deliver(result)
        self.observe()
        self.fixture.put((0, 1, 0), 'air')
        self.assertEqual(self.observe().prefix_points, result.route)

    def test_pending_short_is_withdrawn_after_full_confirmation(self):
        self.adopt(positions=(0., 5., 10., 30.), prefix=1)
        self.fixture.put((10, 0, 0), 'air')
        self.observe()
        self.fixture.put((15, 0, 0), 'air')
        self.observe()
        self.worker.deliver(result_for(self.worker.submitted[-1], self.fixture,
                            positions=(0., 5., 10., 30.), prefix=1))
        self.assertTrue(self.observe().all_known)
        self.assertEqual(len(self.worker.submitted), 2)

    def test_real_fact_inside_unknown_suffix_is_invalidated(self):
        result = result_for(self.worker.submitted[-1], self.fixture)
        dependency = search.SearchDependency((45, 0, 0), search.fact_value(self.fixture.fact('air')))
        legs = (*result.legs[:2], replace(result.legs[2], real_dependencies=(dependency,),
                                       synthetic_dependencies=()))
        self.fixture.put((45, 0, 0), 'air')
        self.observe()
        self.worker.deliver(replace(result, legs=legs))
        self.observe()
        self.fixture.put((45, 0, 0), 'block')
        view = self.observe()
        self.assertEqual(view.valid_boundary, 2)
        self.assertIn('known_suffix_changed', self.client.diagnostics['requests'][-1]['triggers'])

    def test_timing_breakdown_contains_transport_and_client_work(self):
        self.worker.take_timings = lambda: {'result_decode_ns': 17}
        self.adopt()
        self.assertEqual(self.client.last_parts_ns['result_decode_ns'], 17)
        self.assertIn('dependency_validation_ns', self.client.last_parts_ns)
        self.assertIn('prefix_advance_ns', self.client.last_parts_ns)
        self.assertIn('admission_ns', self.client.last_parts_ns)

    def test_same_exclusion_and_action_sets_do_not_retrigger_on_reordering(self):
        fixture = WorldFixture()
        worker = FakeWorker()
        task = task_for(fixture, excluded=((4, 0, 0, 0), (2, 0, 0, 0)),
                        enabled_actions=('step', 'walk'))
        client = search.ExplorationSearchClient(worker)
        self.addCleanup(client.close)
        client.bind(fixture.world(), task)
        worker.deliver(result_for(worker.submitted[-1], fixture,
                                 positions=(0., 20.), prefix=1, known=True))
        client.observe(fixture.world(), task)
        reordered = replace(task, identity=replace(task.identity,
            excluded=((2, 0, 0, 0), (4, 0, 0, 0)), enabled_actions=('walk', 'step')))
        client.observe(fixture.world(), reordered)
        self.assertEqual(len(worker.submitted), 1)

    def test_same_face_confirmation_cannot_promote_a_failed_proof(self):
        result = result_for(self.worker.submitted[-1], self.fixture,
                            positions=(0.,), prefix=0, origin_synthetic=True,
                            status='no_graph_search_needed')
        other = search.SearchPoint((.4, 0., 0.), result.route[0].surface_id)
        result = replace(result, route=(*result.route, other),
                         prefix_points=result.route,
                         metrics=(('prefix_proof_ok', False),))
        self.worker.deliver(result)
        self.observe()
        self.fixture.put((0, 1, 0), 'air')
        view = self.observe()
        self.assertFalse(view.all_known)
        self.assertEqual(view.prefix_points, result.prefix_points)

    def test_result_version_matches_submitted_request(self):
        result = result_for(self.worker.submitted[-1], self.fixture)
        self.worker.deliver(replace(result, version=result.version + 1))
        self.observe()
        self.assertEqual(self.client.diagnostics['adopted'], 0)
        self.assertEqual(self.client.diagnostics['rejections'][-1]['reason'],
                         'request_version_changed')
        self.assertEqual(len(self.worker.submitted), 2)

    def test_unrelated_world_version_change_still_adopts_matching_request(self):
        result = result_for(self.worker.submitted[-1], self.fixture)
        self.fixture.put((90, 0, 0), 'air')
        self.observe()
        self.worker.deliver(result)
        self.observe()
        self.assertEqual(self.client.diagnostics['adopted'], 1)
        self.assertEqual(self.client.view.sequence, result.sequence)

    def test_close_is_idempotent_and_releases_injected_worker(self):
        self.client.close()
        self.client.close()
        self.assertFalse(self.worker.closed)
        self.assertIsNone(self.worker.active)
        self.assertEqual(self.client.view.status, 'closed')
        with self.assertRaises(RuntimeError):
            self.observe()

    def test_close_clears_adopted_view_after_world_section_changes(self):
        world = WorldKnowledge(self.fixture.session)
        floor, air = self.fixture.facts[(0, -1, 0)], self.fixture.facts[(2, 0, 0)]
        world.observe_blocks(floor.stamp, {(0, -1, 0): floor.block})
        world.confirm_air(air.stamp, ((2, 0, 0),))
        saved_view = world.view()
        start_missing = (0, 1, 0)
        missing = (9, 3, 0)
        result = result_for(self.worker.submitted[-1], self.fixture, origin_synthetic=True,
                            missing=(missing,))
        self.worker.deliver(result)
        # The transport has already seen these same facts in the detached fixture.
        with patch.object(self.worker, 'observe_world', return_value=()):
            view = self.client.observe(saved_view, self.task, changed_cells=())
        self.assertEqual(view.sequence, result.sequence)
        self.assertEqual(view.start_missing, (start_missing,))
        self.assertEqual(view.missing, (missing,))
        self.assertEqual(tuple(p for p, _ in view.questions), (start_missing,))

        stamp = ObservationStamp(world.session, 3, 3, 'clock', 3)
        world.confirm_air(stamp, (start_missing,))
        with self.assertRaisesRegex(ContractViolation, 'world view expired after section changed'):
            saved_view.cell(start_missing)

        self.client.close()
        self.assertEqual(self.client.view, search.ExplorationSearchView(status='closed'))


if __name__ == '__main__':
    unittest.main()
