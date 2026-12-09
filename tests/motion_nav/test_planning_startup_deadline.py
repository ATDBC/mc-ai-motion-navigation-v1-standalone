"""Planning retries retain immutable facts while sharing one deadline budget."""
from dataclasses import replace
import unittest
from unittest.mock import patch
from mc2p.motion_nav import planner_worker as worker
from mc2p.motion_nav.known_map_planner import SurfacePlanningStatus
from mc2p.motion_nav.world_model import BlockGeometry, ObservationStamp
from tests.motion_nav import test_planning_coordinator as fixtures
from tests.motion_nav.test_b07_step_route import frame
from tests.motion_nav.test_planner_snapshot_query_cache import setup_case
from tests.sim.planning_clock import deterministic_planning_clock


class WorkerRemainingDeadlineTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        *_,cls.job=setup_case()
        with deterministic_planning_clock():
            cls.candidate=worker._execute_job(cls.job)
        assert cls.candidate.status is SurfacePlanningStatus.COMPLETE

    def test_expired_queued_job_never_starts_search(self):
        job=replace(self.job,submitted_ns=1_000_000_000)
        with patch.object(worker.time,'monotonic_ns',return_value=2_000_000_000), \
                patch.object(worker,'plan_known_surface_snapshot',return_value=self.candidate) as search:
            result=worker._execute_job(job)
        self.assertIs(result.status,SurfacePlanningStatus.TIMEOUT)
        search.assert_not_called()

    def test_queue_age_reduces_search_budget_without_changing_candidate(self):
        job=replace(self.job,submitted_ns=1_000_000_000)
        with patch.object(worker.time,'monotonic_ns',side_effect=[1_250_000_000,1_600_000_000]), \
                patch.object(worker,'plan_known_surface_snapshot',return_value=self.candidate) as search:
            result=worker._execute_job(job)
        self.assertEqual(result,self.candidate)
        self.assertEqual(search.call_args.args[3].maximum_planning_seconds,.75)

    def test_result_after_shared_deadline_is_timeout(self):
        job=replace(self.job,submitted_ns=1_000_000_000)
        with patch.object(worker.time,'monotonic_ns',side_effect=[1_250_000_000,2_000_000_000]), \
                patch.object(worker,'plan_known_surface_snapshot',return_value=self.candidate):
            result=worker._execute_job(job)
        self.assertIs(result.status,SurfacePlanningStatus.TIMEOUT)

    def test_direct_unsubmitted_diagnostic_keeps_existing_clock_semantics(self):
        with patch.object(worker.time,'monotonic_ns',side_effect=AssertionError('direct job deadline')), \
                patch.object(worker,'plan_known_surface_snapshot',return_value=self.candidate):
            self.assertEqual(worker._execute_job(self.job),self.candidate)


class HoldingPlanner(fixtures._NeverResultPlanner):
    def __init__(self):
        super().__init__();self.requests=[];self.snapshots=[]
    def submit_surface_snapshot(self,snapshot,ground,actions,request,**kwargs):
        self.requests.append(request);self.snapshots.append(snapshot)
        return True


class CoordinatorStartupTests(unittest.TestCase):
    def prepared(self):
        clock=[1_000_000_000];world=fixtures._world();request=fixtures._request(world)
        planner=HoldingPlanner()
        owner=fixtures.PlanningCoordinatorTests().coordinator(planner,clock_ns=lambda:clock[0])
        current=frame(world,0,(-.5,1.,.5))
        owner.begin(request,current,permit=fixtures._permit(),state_anchor=None,
                    remaining_damage_budget=request.damage_budget)
        return clock,world,request,planner,owner,current

    def advance(self,owner,current,request):
        return owner.advance(current,state_anchor=None,edge_probe=None,
            remaining_damage_budget=request.damage_budget,
            current_scope=owner._request_ledger.current_computation_scope)

    def test_snapshot_preparation_is_subtracted_from_worker_budget(self):
        clock,world,request,planner,owner,current=self.prepared()
        clock[0]+=200_000_000
        self.advance(owner,current,request)
        self.assertEqual(planner.requests[-1].maximum_planning_seconds,.8)
        self.assertEqual(owner._work_window.deadline_monotonic_ns,2_000_000_000)

    def test_deadline_crossing_inside_submit_uses_typed_timeout(self):
        clock,world,request,planner,owner,current=self.prepared()
        original=owner._submit
        def cross_boundary(*args,**kwargs):
            clock[0]=2_000_000_000
            return original(*args,**kwargs)
        with patch.object(owner,'_submit',side_effect=cross_boundary):
            result=self.advance(owner,current,request)
        self.assertEqual(result.reason,'planning_timeout_retry_started')
        self.assertEqual(planner.requests,[])

    def test_timeout_reuses_only_same_goal_geometry_and_bounds(self):
        for change in ('unchanged','evidence','geometry','bounds','goal'):
            with self.subTest(change=change):
                clock,world,request,planner,owner,current=self.prepared()
                self.advance(owner,current,request)
                snapshot=owner.snapshot;identity=owner._work_identity
                if change in {'evidence','geometry'}:
                    material='minecraft:stone' if change=='evidence' else 'minecraft:glass'
                    world.observe_blocks(ObservationStamp(world.session,2,2,'test-clock',2),
                                         {(0,0,0):BlockGeometry.full_cube(material)})
                if change=='goal':
                    owner.revise_request(replace(request,sequence=2,request_id='revised',goal_revision=2))
                current=frame(world,1,(.5,1.,.5) if change=='bounds' else (-.5,1.,.5))
                clock[0]=2_000_000_000
                owner.expire_at_observation(current,remaining_damage_budget=request.damage_budget)
                if change in {'unchanged','evidence'}:
                    self.assertTrue(owner.snapshot is snapshot)
                    self.assertIsNone(owner._selected.pipeline.builder)
                    self.assertNotEqual(owner._work_identity,identity)
                    self.assertNotEqual(owner.request.request_id,request.request_id)
                    clock[0]+=50_000_000
                    self.advance(owner,frame(world,2,(-.5,1.,.5)),request)
                    self.assertTrue(planner.snapshots[-1] is snapshot)
                    self.assertEqual(planner.requests[-1].work_identity,owner._work_identity)
                    self.assertNotEqual(planner.requests[-1].work_identity,identity)
                else:
                    self.assertIsNot(owner.snapshot,snapshot)
                    self.assertIsNotNone(owner._selected.pipeline.builder)

if __name__=='__main__':
    unittest.main()
