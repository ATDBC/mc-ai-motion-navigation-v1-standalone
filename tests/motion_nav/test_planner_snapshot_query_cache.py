"""Planning snapshot reuse preserves complete candidates and world-view identity."""
from dataclasses import replace
from pathlib import Path
import unittest
from unittest.mock import patch

from mc2p.contracts.common import ContractViolation
from mc2p.motion_nav import known_map_planner as planner
from mc2p.motion_nav.ground_modes import NavigationUrgency
from mc2p.motion_nav.movement_transition import MovementMode, ResourceState
from mc2p.motion_nav.navigation_session import NavigationSessionProfiles
from mc2p.motion_nav.planner_worker import _PlanningJob, _execute_job
from mc2p.motion_nav.support_surfaces import HorizontalRegion, SupportSurface, SurfaceNodeId, query_support_surfaces
from mc2p.motion_nav import route_validation
from mc2p.motion_nav.geometry import QueryStatus, query_support, sweep
from mc2p.motion_nav.world_model import Aabb
from mc2p.motion_nav.world_model import BlockGeometry, ObservationStamp, WorldKnowledge, WorldSessionId, WorldQueryCache
from tests.motion_nav.test_rolling_ground_route import scene_case
from tests.sim.backend import Scene
from tests.sim.runner import _goal, deterministic_planning_clock

ROOT = Path(__file__).resolve().parents[2]


def setup_case():
    case = scene_case('open')
    move = lambda p:(p[0]+384,p[1],p[2]+128)
    scene = Scene({move(p):v for p,v in case.scene.solids.items()},
        ((382,426),(60,69),(126,164)))
    start,goal = move(case.start),move(case.goal)
    profiles = NavigationSessionProfiles.load(ROOT/'config/motion-navigation')
    world = WorldKnowledge(WorldSessionId('snapshot-planner-test'))
    stamp = ObservationStamp(world.session,1,1,'test',1)
    world.observe_blocks(stamp,{p:scene.geometry(v) for p,v in scene.solids.items()})
    world.confirm_air(stamp,scene.air_cells())
    bounds = planner.KnownMapBounds(384,420,64,64,129,161,True,2)
    builder = planner.KnownMapSnapshotBuilder(world.view(),bounds)
    progress = builder.advance(world.view(),100_000)
    assert progress.snapshot is not None
    view = progress.snapshot.world
    node = lambda p:query_support_surfaces(view,int(p[0]),int(p[2]),64.,65.).surfaces[0].node_id
    request = planner.SurfacePlanningRequest(1,'open-request','open-goal',1,view.session.value,
        node(start),node(goal),initial_resources=ResourceState((('food_points',20.),)),
        goal_state=_goal(goal),urgency=NavigationUrgency.UNHURRIED)
    job = _PlanningJob(progress.snapshot,profiles.ground,
        profiles.ground_modes.require(MovementMode.WALK),profiles.action_profiles,request)
    return scene,start,goal,profiles,world,job


class SnapshotQueryCacheTests(unittest.TestCase):
    def test_detached_validation_skips_section_scan_but_keeps_world_identity(self):
        _,_,_,_,_,job = setup_case()
        view = job.snapshot.world
        cache = WorldQueryCache(view)
        cache.cell((385,63,130))
        with patch.object(type(view),'validate_sections',side_effect=AssertionError('detached section scan')):
            cache.validate_for(view)
        with self.assertRaises(ContractViolation):
            cache.validate_for(replace(view))

    def test_live_cache_still_rejects_changed_evidence(self):
        _,_,_,_,world,_ = setup_case()
        view = world.view()
        cache = WorldQueryCache(view)
        cache.cell((385,63,130))
        cache.validate_for(view)
        world.observe_blocks(ObservationStamp(world.session,2,2,'test',2),
                             {(385,63,130):BlockGeometry.full_cube('minecraft:stone')})
        with self.assertRaises(ContractViolation):
            cache.validate_for(view)

    def test_cached_and_uncached_candidates_match_every_field(self):
        _,_,_,_,_,job = setup_case()
        with deterministic_planning_clock():
            cached = _execute_job(job)
        with patch.object(planner,'WorldQueryCache',return_value=None),deterministic_planning_clock():
            uncached = _execute_job(job)
        self.assertEqual(cached.status.value,'complete')
        self.assertEqual(cached,uncached)
        reference=FullCubeWalkSupportTests().reference
        with patch.object(planner,'_surface_walk_query',reference),deterministic_planning_clock():
            sampled=_execute_job(job)
        self.assertEqual(cached,sampled)




class FullCubeWalkSupportTests(unittest.TestCase):
    def surfaces(self, start=(.5,64.,.5), end=(1.5,64.,.5)):
        def surface(position, column):
            return SupportSurface(SurfaceNodeId(column,0,64,0),position,
                HorizontalRegion(column,0,column+1,1),1.,('minecraft:stone',),
                ((column,63,0),))
        return surface(start,0),surface(end,1)

    def world(self, edits=None):
        world=WorldKnowledge(WorldSessionId('walk-support-test'))
        stamp=ObservationStamp(world.session,1,1,'test',1)
        facts={(0,63,0):BlockGeometry.full_cube('minecraft:stone'),
               (1,63,0):BlockGeometry.full_cube('minecraft:stone')}
        facts.update(edits or {})
        world.observe_blocks(stamp,{p:g for p,g in facts.items() if g is not None})
        air={(x,y,z) for x in range(-1,4) for y in (64,65,66) for z in range(-1,2)}
        air.difference_update(facts)
        world.confirm_air(stamp,tuple(air))
        return world.view()

    def reference(self,world,start,end,*,body_height_blocks=1.8,query_cache=None,
                  standing_query=None,track_bitmap_reads=False):
        body=Aabb(start.position[0]-.3,start.position[1],start.position[2]-.3,
                  start.position[0]+.3,start.position[1]+body_height_blocks,start.position[2]+.3)
        dx=end.position[0]-start.position[0];dz=end.position[2]-start.position[2]
        movement=sweep(body,(dx,0.,dz),world,query_cache=query_cache)
        deps=set(start.dependencies)|set(end.dependencies)|set(movement.dependencies)
        if movement.status is not QueryStatus.FEASIBLE:
            return movement.status,tuple(sorted(deps))
        for fraction in (.25,.5,.75,1.):
            support=query_support(body.moved(dx*fraction,0.,dz*fraction),world,query_cache=query_cache)
            deps.update(support.dependencies)
            if support.status is not QueryStatus.FEASIBLE:
                return support.status,tuple(sorted(deps))
            if support.support_fraction<.5:
                return QueryStatus.BLOCKED,tuple(sorted(deps))
        return QueryStatus.FEASIBLE,tuple(sorted(deps))

    def test_full_cube_edge_uses_complete_floor_support_without_resampling(self):
        view=self.world();start,end=self.surfaces()
        expected=self.reference(view,start,end)
        with patch.object(route_validation,'query_support',wraps=query_support) as samples:
            actual=route_validation.query_surface_walk_edge(view,start,end)
        self.assertEqual(actual,expected)
        self.assertEqual(actual[0],QueryStatus.FEASIBLE)
        self.assertEqual(samples.call_count,0)

    def test_special_geometry_preserves_sampled_status_and_dependencies(self):
        stone=BlockGeometry.full_cube('minecraft:stone')
        cases=(
            ('noncenter',{},(.35,64.,.5),(1.65,64.,.5)),
            ('missing',{(1,63,0):None},(.5,64.,.5),(1.5,64.,.5)),
            ('fluid',{(1,63,0):BlockGeometry.full_cube('minecraft:water',fluid=True)},(.5,64.,.5),(1.5,64.,.5)),
            ('partial',{(1,63,0):BlockGeometry('minecraft:stone','boxes',(Aabb(0,0,0,.5,1,1),))},(.5,64.,.5),(1.5,64.,.5)),
            ('slab',{(1,63,0):BlockGeometry('minecraft:stone_slab','boxes',(Aabb(0,0,0,1,.5,1),))},(.5,64.,.5),(1.5,64.,.5)),
            ('envelope',{},(.2,64.,.5),(1.5,64.,.5)),
            ('wrong_column',{},(1.1,64.,.5),(1.5,64.,.5)),
            ('halfheight',{},(.5,64.5,.5),(1.5,64.5,.5)),
            ('obstacle',{(1,64,0):stone},(.5,64.,.5),(1.5,64.,.5)),
        )
        for name,edits,a,b in cases:
            with self.subTest(name=name):
                view=self.world(edits);start,end=self.surfaces(a,b)
                self.assertEqual(route_validation.query_surface_walk_edge(view,start,end),
                                 self.reference(view,start,end))


class CoveredFloorColumnTests(unittest.TestCase):
    def test_full_floor_skips_only_geometrically_shadowed_lower_owners(self):
        _,_,_,profiles,_,_=setup_case()
        helper=FullCubeWalkSupportTests()
        cases=(
            ('unknown',{},1),
            ('full',{(0,62,0):BlockGeometry.full_cube('minecraft:stone')},1),
            ('slab',{(0,63,0):BlockGeometry('minecraft:stone_slab','boxes',(Aabb(0,0,0,1,.5,1),))},2),
            ('lower-shape',{(0,62,0):BlockGeometry('minecraft:stone','boxes',(Aabb(0,0,0,1,1.5,1),))},2),
            # Observed shapes beyond 1.5 blocks enter the map as unsupported.
            ('lower-out-of-range',{(0,62,0):BlockGeometry.unsupported('minecraft:stone')},2),
            ('lower-near-extent',{(0,62,0):BlockGeometry('minecraft:stone','boxes',(Aabb(0,0,0,1,1.5-5.e-10,1),))},2),
            ('lower-fluid',{(0,62,0):BlockGeometry.full_cube('minecraft:water',fluid=True)},2),
            ('lower-unsupported',{(0,62,0):BlockGeometry.unsupported('minecraft:test')},2),
        )
        for name,edits,expected_queries in cases:
            with self.subTest(name=name):
                world=helper.world(edits)
                widened=query_support_surfaces(world,0,0,63.4,65.)
                expander=planner._SurfaceExpander(world,planner.KnownMapBounds(0,1,64,64,0,0,True,2),
                                                 profiles.ground,profiles.action_profiles)
                with patch.object(planner,'query_support_surfaces',wraps=query_support_surfaces) as queries:
                    nodes=expander.column(0,0)
                self.assertEqual(queries.call_count,expected_queries)
                expected_dependencies = widened.dependencies
                if name in {'unknown','full'}:
                    # Full coverage removes this owner from the geometry proof.
                    # The fast column query still records it as cache provenance.
                    lower = (0, 62, 0)
                    self.assertNotIn(lower, widened.dependencies)
                    expected_dependencies = tuple(sorted((*expected_dependencies, lower)))
                self.assertEqual(expander.column_dependencies[(0,0)],expected_dependencies)
                if name in {'unknown','full','lower-out-of-range'}:
                    self.assertEqual(tuple(node.surface for node in nodes),widened.surfaces)
                if name == 'lower-out-of-range':
                    self.assertFalse(expander.has_unsupported)
                if name == 'lower-near-extent':
                    self.assertEqual(nodes[0].surface,widened.surfaces[-1])

if __name__=='__main__':
    unittest.main()
