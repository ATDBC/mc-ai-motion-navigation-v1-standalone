"""Research requests are reissued only when their planning basis changes."""
from dataclasses import replace
from types import SimpleNamespace
import unittest
from unittest.mock import patch
from mc2p.motion_nav.world_model import BlockGeometry,WorldKnowledge,ObservationStamp,WorldView
from mc2p.motion_nav import exploration_search as search
from tests.motion_nav.test_exploration_search_client import WorldFixture,FakeWorker,task_for,result_for


class ExplorationSearchBasisTests(unittest.TestCase):
    def setUp(self):
        self.fixture=WorldFixture();self.worker=FakeWorker()
        self.task=replace(task_for(self.fixture),action_profiles=SimpleNamespace(all_profiles=lambda:()))
        self.client=search.ExplorationSearchClient(self.worker,clock_ns=lambda:20)
        self.client.bind(self.fixture.world(),self.task);self.addCleanup(self.client.close)

    def observe(self,task=None,changed_cells=None):
        return self.client.observe(self.fixture.world(),task or self.task,changed_cells)

    def deliver(self, *, assumed=(), blocked=(), **kwargs):
        result = result_for(self.worker.submitted[-1], self.fixture, **kwargs)
        self.worker.deliver(replace(result, metrics=(
            ('continuation_facts', tuple(assumed)), ('blocked_facts', tuple(blocked)))))
        return self.observe()

    def test_same_short_route_content_does_not_submit_after_each_result(self):
        self.deliver(positions=(0.,5.,25.),prefix=1)
        self.assertEqual(len(self.worker.submitted),2)
        for _ in range(6):
            if self.client.inflight is not None:self.deliver(positions=(0.,5.,25.),prefix=1)
            else:self.observe()
        self.assertEqual(len(self.worker.submitted),2)

    def test_changed_route_content_rearms_short_prefix(self):
        self.deliver(positions=(0.,5.,25.),prefix=1)
        self.deliver(positions=(0.,6.,25.),prefix=1)
        self.assertEqual(len(self.worker.submitted),3)

    def test_no_route_waits_through_matching_air_confirmation(self):
        self.deliver(status='scope_too_small')
        for position in ((6,0,0),(7,1,0),(8,0,0)):
            self.fixture.put(position,'air');self.observe()
        self.assertEqual(len(self.worker.submitted),1)

    def test_no_route_waits_through_matching_full_support_confirmation(self):
        self.deliver(status='no_route_within_complete_scope')
        self.fixture.put((6,-1,0),'block');self.observe()
        self.assertEqual(len(self.worker.submitted),1)

    def test_new_wall_restarts_waiting_search_once(self):
        self.deliver(status='scope_too_small', assumed=(((6,0,0),('air',None)),))
        self.fixture.put((6,0,0),'block');self.observe()
        for _ in range(4):self.observe()
        self.assertEqual(len(self.worker.submitted),2)
        self.assertIn('scope_facts_changed',self.client.diagnostics['requests'][-1]['triggers'])

    def test_known_pit_restarts_waiting_search(self):
        self.deliver(status='scope_too_small',
                     assumed=(((6,-1,0),search._HYPOTHETICAL_SUPPORT_VALUE),))
        self.fixture.put((6,-1,0),'air');self.observe()
        self.assertEqual(len(self.worker.submitted),2)

    def test_initial_known_wall_removal_restarts_waiting_search(self):
        fixture=WorldFixture();fixture.put((6,0,0),'block');worker=FakeWorker()
        task=replace(task_for(fixture),action_profiles=SimpleNamespace(all_profiles=lambda:()))
        client=search.ExplorationSearchClient(worker);self.addCleanup(client.close)
        client.bind(fixture.world(),task)
        worker.deliver(replace(result_for(worker.submitted[-1],fixture,status='scope_too_small'),
            metrics=(('blocked_facts', (((6,0,0), search.fact_value(fixture.facts[6,0,0])),)),)))
        client.observe(fixture.world(),task)
        fixture.put((6,0,0),'air');client.observe(fixture.world(),task)
        self.assertEqual(len(worker.submitted),2)

    def test_air_confirmation_while_failed_search_inflight_does_not_retry(self):
        self.fixture.put((6,0,0),'air');self.observe()
        self.deliver(status='scope_too_small', assumed=(((6,0,0),('air',None)),))
        self.assertEqual(len(self.worker.submitted),1)

    def test_wall_discovery_while_failed_search_inflight_retries(self):
        self.fixture.put((6,0,0),'block');self.observe()
        self.deliver(status='scope_too_small', assumed=(((6,0,0),('air',None)),))
        self.assertEqual(len(self.worker.submitted),2)

    def test_air_confirmations_do_not_reset_timeout_retry_budget(self):
        for index in range(3):
            self.fixture.put((6+index,0,0),'air');self.deliver(status='timeout')
        self.assertEqual(len(self.worker.submitted),3)
        self.assertEqual(self.client.view.status,'timeout_exhausted')
        self.fixture.put((9,0,0),'air');self.observe()
        self.assertEqual(len(self.worker.submitted),3)

    def test_wall_discovery_resets_timeout_retry_budget(self):
        self.deliver(status='timeout')
        self.fixture.put((6,0,0),'block')
        self.deliver(status='timeout', assumed=(((6,0,0),('air',None)),))
        self.assertNotEqual(self.client.view.status,'timeout_exhausted')
        for _ in range(3):self.deliver(status='timeout')
        self.assertEqual(self.client.view.status,'timeout_exhausted')
        self.assertEqual(len(self.worker.submitted),5)

    def test_missing_information_known_remains_an_explicit_trigger(self):
        self.deliver(status='no_known_route',missing=((6,0,0),))
        self.fixture.put((6,0,0),'air');self.observe()
        self.assertEqual(len(self.worker.submitted),2)
        self.assertIn('missing_information_known',self.client.diagnostics['requests'][-1]['triggers'])
        self.assertEqual(self.client.diagnostics['requests'][-1]['basis']['hypothetical_version'],0)
        self.assertEqual(self.client.diagnostics['requests'][-1]['basis']['information_revision'],1)

    def test_facts_outside_submitted_scope_do_not_rearm_waiting(self):
        self.deliver(status='scope_too_small')
        self.fixture.put((100,0,100),'block');self.observe()
        self.assertEqual(len(self.worker.submitted),1)

    def test_confirmed_prefix_forgetting_retreats_and_submits_once(self):
        self.deliver()
        self.fixture.put((25,0,0),'air');self.observe()
        self.assertEqual(self.client.view.prefix_boundary,2)
        self.fixture.put((25,0,0),'unknown');self.observe()
        self.assertEqual(self.client.view.prefix_boundary,1)
        self.assertEqual(len(self.worker.submitted),2)
        for _ in range(5):self.observe()
        self.assertEqual(len(self.worker.submitted),2)

    def test_new_planning_fact_rearms_same_content_short_prefix_once(self):
        self.deliver(positions=(0.,5.,25.),prefix=1, assumed=(((40,0,5),('air',None)),))
        self.deliver(positions=(0.,5.,25.),prefix=1, assumed=(((40,0,5),('air',None)),))
        first=self.client.diagnostics['requests'][-1]['basis']
        self.fixture.put((40,0,5),'block');self.observe()
        last=self.client.diagnostics['requests'][-1]['basis']
        self.assertEqual(len(self.worker.submitted),3)
        self.assertEqual(last['route_content_id'],first['route_content_id'])
        self.assertGreater(last['hypothetical_version'],first['hypothetical_version'])
        for _ in range(4):self.observe()
        self.assertEqual(len(self.worker.submitted),3)

    def test_matching_confirmation_does_not_rearm_same_content_short_prefix(self):
        self.deliver(positions=(0.,5.,25.),prefix=1, assumed=(((40,0,5),('air',None)),))
        self.deliver(positions=(0.,5.,25.),prefix=1, assumed=(((40,0,5),('air',None)),))
        before=self.client.diagnostics['requests'][-1]['basis']['hypothetical_version']
        self.fixture.put((40,0,5),'air');self.observe()
        self.assertEqual(len(self.worker.submitted),2)
        self.assertEqual(self.client.diagnostics['requests'][-1]['basis']['hypothetical_version'],before)

    def test_air_outside_the_result_certificate_does_not_rearm(self):
        self.deliver(status='scope_too_small')
        self.fixture.put((6,3,0),'air');self.observe()
        self.assertEqual(len(self.worker.submitted),1)

    def test_known_pit_becoming_unknown_changes_the_search_basis(self):
        self.fixture.put((6,-1,0),'air');self.observe()
        self.deliver(status='scope_too_small', blocked=(((6,-1,0),('air',None)),))
        self.fixture.put((6,-1,0),'unknown');self.observe()
        self.assertEqual(len(self.worker.submitted),2)

    def test_body_height_does_not_reinterpret_the_previous_search_policy(self):
        self.deliver(status='scope_too_small')
        moved=replace(self.task,body=SimpleNamespace(position=(0.,5.,0.)))
        self.fixture.put((6,0,0),'air');self.observe(moved)
        self.assertEqual(len(self.worker.submitted),1)
        self.assertEqual(self.client.diagnostics['requests'][-1]['basis']['hypothetical_version'],0)

    def test_unchanged_bad_dependency_does_not_queue_every_frame(self):
        self.deliver()
        native=self.worker.observe_world
        def echoes(world,changed_cells=None):
            changed=native(world,changed_cells)
            return changed if changed_cells is None else changed_cells
        self.worker.observe_world=echoes
        self.fixture.put((2,0,0),'block');self.observe(changed_cells=((2,0,0),))
        for _ in range(5):self.observe(changed_cells=((2,0,0),))
        self.assertEqual(len(self.worker.submitted),2)
        self.assertIsNone(self.client._pending_task)

    def test_duplicate_attach_event_without_changed_basis_is_not_requeued(self):
        self.deliver(known=True,prefix=3)
        self.client.route_rejected('route_advice_not_attachable');self.observe()
        for _ in range(4):self.client.route_rejected('route_advice_not_attachable');self.observe()
        self.assertEqual(len(self.worker.submitted),2)
        self.assertIsNone(self.client._pending_task)


    def test_explicit_event_ignores_observation_counters_but_uses_velocity(self):
        self.deliver(known=True,prefix=3)
        def body(sequence,velocity=(0.,0.,0.)):
            return SimpleNamespace(position=(0.,0.,0.),velocity_blocks_per_second=velocity,
                yaw_radians=0.,pose='standing',is_on_ground=True,sequence_id=sequence,
                movement_tick_id=sequence,stamp=('observation',sequence),food_points=20,status_effects=())
        task=replace(self.task,body=body(1))
        self.client.route_rejected('route_advice_not_attachable');self.observe(task)
        for sequence in range(2,5):
            self.client.route_rejected('route_advice_not_attachable');self.observe(replace(task,body=body(sequence)))
        self.assertIsNone(self.client._pending_task)
        moved=replace(task,body=body(5,(1.,0.,0.)))
        self.client.route_rejected('route_advice_not_attachable');self.observe(moved)
        self.assertIsNotNone(self.client._pending_task)
        self.worker.deliver(result_for(self.worker.submitted[-1],self.fixture,known=True,prefix=3))
        self.observe(moved)
        self.assertEqual(len(self.worker.submitted),3)
        self.assertEqual(self.worker.submitted[-1].body,moved.body)

    def test_same_geometry_changed_certificate_provenance_keeps_content_identity(self):
        self.deliver(positions=(0.,5.,25.),prefix=1)
        old=self.client.diagnostics['requests'][-1]['basis']['route_content_id']
        result=result_for(self.worker.submitted[-1],self.fixture,positions=(0.,5.,25.),prefix=1)
        # A different set of fact ownership records is not different geometry.
        leg=replace(result.legs[1],synthetic_dependencies=result.legs[1].synthetic_dependencies+
            (search.SearchDependency((50,0,0),('air',None)),))
        self.worker.deliver(replace(result,legs=(result.legs[0],leg)));self.observe()
        self.assertEqual(len(self.worker.submitted),2)
        self.assertEqual(self.client._route_content_id,old)


    def test_inflight_unknown_wall_then_air_matches_the_received_certificate(self):
        position=(6,0,0)
        self.fixture.put(position,'block');self.observe()
        self.fixture.put(position,'air');self.observe()
        self.deliver(status='scope_too_small', assumed=((position,('air',None)),))
        self.assertEqual(self.client._hypothetical_version,0)
        self.assertEqual(len(self.worker.submitted),1)

    def test_inflight_distinct_walls_refute_the_received_certificate_once(self):
        position=(6,0,0)
        self.fixture.put(position,'block');self.observe()
        self.fixture.facts[position]=replace(self.fixture.facts[position],
            block=BlockGeometry.full_cube('minecraft:dirt'))
        self.observe()
        self.deliver(status='scope_too_small', assumed=((position,('air',None)),))
        self.assertEqual(self.client._hypothetical_version,1)
        self.assertEqual(len(self.worker.submitted),2)

    def test_inflight_known_wall_air_then_wall_matches_the_received_blocker(self):
        fixture=WorldFixture();fixture.put((6,0,0),'block');worker=FakeWorker()
        task=task_for(fixture);client=search.ExplorationSearchClient(worker)
        self.addCleanup(client.close);client.bind(fixture.world(),task)
        blocked = search.fact_value(fixture.facts[6,0,0])
        fixture.put((6,0,0),'air');client.observe(fixture.world(),task)
        fixture.put((6,0,0),'block');client.observe(fixture.world(),task)
        result = result_for(worker.submitted[-1],fixture,status='scope_too_small')
        worker.deliver(replace(result,metrics=(('blocked_facts',(((6,0,0),blocked),)),)))
        client.observe(fixture.world(),task)
        self.assertEqual(client._hypothetical_version,0)
        self.assertEqual(len(worker.submitted),1)

    def test_dependency_revision_tracks_a_return_to_the_submit_baseline(self):
        self.deliver()
        self.client.route_rejected('route_advice_not_attachable');self.observe()
        before=self.client._dependency_revision
        self.fixture.put((2,0,0),'block');self.observe()
        self.assertEqual(self.client._hypothetical_version,0)
        self.assertEqual(self.client._dependency_revision,before+1)
        self.fixture.put((2,0,0),'air');self.observe()
        self.assertEqual(self.client._hypothetical_version,0)
        self.assertEqual(self.client._dependency_revision,before+2)
        self.assertIsNotNone(self.client._pending_task)


    def test_successful_reply_rebases_the_planning_facts(self):
        position=(6,0,0)
        self.deliver(status='scope_too_small', assumed=((position,('air',None)),))
        self.fixture.put(position,'block');self.observe()
        self.assertEqual(self.client._hypothetical_version,1)
        self.assertEqual(len(self.worker.submitted),2)
        self.deliver(status='scope_too_small',
                     blocked=((position,search.fact_value(self.fixture.facts[position])),))
        self.fixture.put(position,'air');self.observe()
        self.assertEqual(self.client._hypothetical_version,2)
        self.assertEqual(len(self.worker.submitted),3)

    def test_new_session_waits_for_its_own_successful_submission_baseline(self):
        old=self.worker.submitted[-1]
        fixture=WorldFixture('new-world-baseline');task=task_for(fixture)
        self.client.observe(fixture.world(),task)
        fixture.put((6,0,0),'block');self.client.observe(fixture.world(),task)
        self.assertEqual(len(self.worker.submitted),1)
        self.assertEqual(self.client._hypothetical_version,0)
        self.worker.deliver(result_for(old,self.fixture))
        self.client.observe(fixture.world(),task)
        self.assertEqual(len(self.worker.submitted),2)
        self.assertEqual(self.worker.submitted[-1].identity.world_session,fixture.session.value)
        wall = search.fact_value(fixture.facts[6,0,0])
        result = result_for(self.worker.submitted[-1], fixture, status='scope_too_small')
        self.worker.deliver(replace(result, metrics=(('blocked_facts', (((6,0,0),wall),)),)))
        self.client.observe(fixture.world(),task)
        fixture.put((6,0,0),'air');self.client.observe(fixture.world(),task)
        self.assertEqual(self.client._hypothetical_version,1)



class TransportMirror(FakeWorker):
    _inside=staticmethod(search.ExplorationSearchWorker._inside)
    _expand_scope=search.ExplorationSearchWorker._expand_scope
    def _add_time(self,*args):pass
    @property
    def _facts(self):return self.before
    def bind(self,world,task):
        self._task=task;self._scope=None;self._session=None;self._revision=None
        self._changed={};self._forgotten=set();self._reset=False
        self.observe_world(world)
    def observe_world(self,world,changed_cells=None):
        return search.ExplorationSearchWorker.observe_world(self,world,changed_cells)
    def submit(self,task,world,changed_cells=None):
        self._task=task;self.observe_world(world,changed_cells)
        return super().submit(task,world,changed_cells)


class HypotheticalOwnerDeltaTests(unittest.TestCase):
    positions=tuple((5+i//64,0,i%64-32) for i in range(4097))
    def make(self,known_wall=False):
        fixture=WorldFixture();owner=WorldKnowledge(fixture.session)
        stamp=ObservationStamp(fixture.session,10,10,'clock',10)
        owner.observe_blocks(stamp,{(0,-1,0):BlockGeometry.full_cube('minecraft:stone')})
        owner.confirm_air(stamp,((2,0,0),))
        if known_wall:owner.observe_blocks(stamp,{p:BlockGeometry.full_cube('minecraft:stone') for p in self.positions})
        worker=TransportMirror();task=task_for(fixture);client=search.ExplorationSearchClient(worker)
        self.addCleanup(client.close);client.bind(owner.view(),task)
        metrics = (('blocked_facts', tuple((p,search.fact_value(owner.view().cell(p)))
                    for p in self.positions)),) if known_wall else (
                    ('continuation_facts', tuple((p,('air',None)) for p in self.positions)),)
        result=replace(result_for(worker.submitted[-1],fixture,status='scope_too_small'),
            bounds=search._bounds_value(search.planning_bounds(task)), metrics=metrics)
        worker.deliver(result);client.observe(owner.view(),task)
        return owner,worker,task,client,replace(stamp,sequence_id=11,world_tick=11)

    def test_owner_journal_uses_only_changed_cache_coordinates(self):
        owner,worker,task,client,stamp=self.make()
        class DeltaOnly(dict):
            def items(self):raise AssertionError('journal path scanned cached facts')
            def __iter__(self):raise AssertionError('journal path scanned cached facts')
        worker.before=DeltaOnly(worker.before)
        owner.confirm_air(stamp,((6,0,0),))
        client.observe(owner.view(),task)
        self.assertEqual(client.diagnostics['hypothetical_fallbacks'],0)
        self.assertEqual(len(worker.submitted),1)

    def test_overflow_new_air_confirmations_preserve_basis_without_extra_world_scan(self):
        owner,worker,task,client,stamp=self.make()
        owner.confirm_air(stamp,self.positions)
        self.assertIsNone(owner.view().changes_since(client._observed_revision))
        native=WorldView.known_cells;calls=[]
        def record(world,bounds):calls.append(bounds);return native(world,bounds)
        with patch.object(WorldView,'known_cells',record):client.observe(owner.view(),task)
        self.assertEqual(len(calls),1)  # The unchanged transport's full sync.
        self.assertEqual(len(worker.submitted),1)

    def test_overflow_new_walls_change_basis(self):
        owner,worker,task,client,stamp=self.make()
        owner.observe_blocks(stamp,{p:BlockGeometry.full_cube('minecraft:stone') for p in self.positions})
        client.observe(owner.view(),task)
        self.assertEqual(len(worker.submitted),2)
        self.assertEqual(client.diagnostics['requests'][-1]['basis']['hypothetical_version'],1)

    def test_overflow_known_walls_to_air_uses_the_old_cached_fact(self):
        owner,worker,task,client,stamp=self.make(known_wall=True)
        owner.confirm_air(stamp,self.positions)
        client.observe(owner.view(),task)
        self.assertEqual(len(worker.submitted),2)

    def test_overflow_forgotten_walls_change_basis(self):
        owner,worker,task,client,stamp=self.make(known_wall=True)
        owner.invalidate(stamp,self.positions)
        client.observe(owner.view(),task)
        self.assertEqual(len(worker.submitted),2)


if __name__=='__main__':unittest.main(verbosity=2)
