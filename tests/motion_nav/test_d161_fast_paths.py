"""Native result and exact unique-read audits for D161 geometry fast paths."""
from __future__ import annotations
from contextlib import contextmanager
from dataclasses import replace
from unittest.mock import patch
import unittest
from mc2p.motion_nav import air_motion as air,route_validation as routes,support_surfaces as surfaces
from mc2p.motion_nav.geometry import QueryStatus
from mc2p.motion_nav.world_model import (Aabb,BlockGeometry,CellFact,CellKnowledge,
    ObservationStamp,WorldQueryCache,WorldSessionId,WorldView)


@contextmanager
def reads():
    seen=set();world_cell=WorldView.cell;cache_cell=WorldQueryCache.cell
    def world(view,position):seen.add(position);return world_cell(view,position)
    def cache(view,position):seen.add(position);return cache_cell(view,position)
    with patch.object(WorldView,'cell',world),patch.object(WorldQueryCache,'cell',cache):yield seen


def known_world(blocks=(),missing=()):
    session=WorldSessionId('d161-fast');stamp=ObservationStamp(session,1,1,'test',1)
    facts={(x,y,z):CellFact(CellKnowledge.AIR,stamp)
        for x in range(-8,9) for y in range(-6,10) for z in range(-8,9)}
    for position,block in dict(blocks).items():facts[position]=CellFact(CellKnowledge.BLOCK,stamp,block)
    for position in missing:facts.pop(position,None)
    return WorldView.detached(session,1,1,facts)


def surface(x,z,y=0.,dependencies=()):
    return surfaces.SupportSurface(surfaces.SurfaceNodeId(x,z,int(y),0),(x+.5,y,z+.5),
        surfaces.HorizontalRegion(float(x),float(z),float(x+1),float(z+1)),1.,
        ('minecraft:stone',),dependencies)


class D161FastPathTests(unittest.TestCase):
    def audit(self,query,args,kwargs=None,expensive=None):
        kwargs={} if kwargs is None else dict(kwargs)
        with reads() as actual_reads:
            if expensive is None:actual=query(*args,**kwargs,fast_path=True)
            else:
                with patch.object(*expensive,side_effect=AssertionError('feasible fast path used native sweep')):
                    actual=query(*args,**kwargs,fast_path=True)
        # Each invocation uses a fresh cache so warm reads cannot hide dependencies.
        if kwargs.get('query_cache') is not None:kwargs['query_cache']=WorldQueryCache(args[0])
        with reads() as native_reads:expected=query(*args,**kwargs,fast_path=False)
        self.assertEqual(actual,expected)
        self.assertEqual(actual_reads,native_reads)
        return actual

    def test_ordinary_column_exact_surfaces_and_reads(self):
        for x,z in ((0,0),(-3,2),(2,-3)):
            world=known_world({(x,-1,z):BlockGeometry.full_cube('minecraft:stone')})
            for cached in (False,True):
                with self.subTest(column=(x,z),cached=cached):
                    result=self.audit(surfaces.query_support_surfaces,(world,x,z,-2.,3.),
                        dict(allow_partial_surfaces=True,query_cache=WorldQueryCache(world) if cached else None),
                        (surfaces,'sweep'))
                    self.assertEqual(result.surfaces[0].position,(x+.5,0.,z+.5))

    def test_ordinary_column_fallbacks_preserve_unknown_boxes_and_multiple_floors(self):
        cube=BlockGeometry.full_cube('minecraft:stone')
        slab=BlockGeometry('minecraft:stone_slab','boxes',(Aabb(0.,0.,0.,1.,.5,1.),))
        for blocks,missing in (({(0,-1,0):cube},((0,1,0),)),
                ({(0,-1,0):slab},()),({(0,-1,0):cube,(0,3,0):cube},()),({},()),
                ({(0,-1,0):BlockGeometry.full_cube('minecraft:water',fluid=True)},())):
            with self.subTest(blocks=blocks,missing=missing):
                world=known_world(blocks,missing)
                self.audit(surfaces.query_support_surfaces,(world,0,0,-2.,5.),dict(allow_partial_surfaces=True))

    def test_columns_preserve_partial_faces_multiple_levels_and_nondefault_body(self):
        cube=BlockGeometry.full_cube('minecraft:stone')
        partial=BlockGeometry('minecraft:stone_slab','boxes',(Aabb(0.,0.,0.,.45,1.,1.),))
        worlds=(known_world({(0,-1,0):partial}),known_world({(0,-1,0):cube,(0,3,0):cube}))
        for world in worlds:
            self.audit(surfaces.query_support_surfaces,(world,0,0,-2.,6.),dict(allow_partial_surfaces=True))
        world=known_world({(0,-1,0):cube})
        for kwargs in (dict(body_width=.8),dict(body_height=1.5),dict(minimum_support_fraction=.75),
                       dict(allow_partial_surfaces=False)):
            self.audit(surfaces.query_support_surfaces,(world,0,0,-2.,3.),kwargs)

    def test_offset_surface_edge_still_reads_the_third_column(self):
        cube=BlockGeometry.full_cube('minecraft:stone')
        world=known_world({(0,-1,0):cube,(1,-1,0):cube})
        start=replace(surface(0,0),position=(.5,0.,.8))
        end=replace(surface(1,0),position=(1.5,0.,.8))
        with reads() as native_reads:status,_=routes.query_surface_walk_edge(world,start,end)
        self.assertIs(status,QueryStatus.FEASIBLE)
        self.assertIn((0,0,1),native_reads)

    def test_surface_edge_retains_native_blocking_witness_without_extra_floor_read(self):
        cube=BlockGeometry.full_cube('minecraft:stone')
        world=known_world({(0,-1,0):cube,(0,-1,1):cube,(0,0,1):cube})
        start,end=surface(0,0),surface(0,1)
        with reads() as native_reads:
            status,dependencies=routes.query_surface_walk_edge(world,start,end)
        self.assertIs(status,QueryStatus.BLOCKED)
        self.assertNotIn((0,-1,1),native_reads)
        self.assertNotIn((0,-1,1),dependencies)

    def test_unprepared_air_keeps_native_blocked_query_calls(self):
        from tests.motion_nav.test_air_motion_blocked_witness import fixture
        world,start,end,profile=fixture('blocked')
        profile=replace(profile,profile_id='d161-unprepared-gap')
        with patch.object(air,'sweep',wraps=air.sweep) as actual_sweeps,reads() as actual_reads:
            actual=air.query_air_motion(world,start,end,profile)
        with patch.object(air,'sweep',wraps=air.sweep) as native_sweeps,reads() as native_reads:
            native=air.query_air_motion(world,start,end,profile,fast_path=False)
        self.assertIs(actual.status,QueryStatus.BLOCKED)
        self.assertEqual(actual,native)
        self.assertEqual(actual_reads,native_reads)
        self.assertEqual(actual_sweeps.call_count,native_sweeps.call_count)
        self.assertLess(actual_sweeps.call_count,99)

    def test_recovery_blocked_keeps_native_support_and_remaining_entry_reads(self):
        from tests.motion_nav.test_b09_air_transitions import air_profile
        from mc2p.motion_nav.movement_transition import MovementMode
        from mc2p.motion_nav.geometry import sweep as native_sweep
        profile=air_profile(MovementMode.JUMP_GAP)
        air.prepare_air_motion_templates((profile,))
        cube=BlockGeometry.full_cube('minecraft:grass_block')
        world=known_world({(0,-1,0):cube,(0,-1,2):cube,(0,-1,3):cube,
            (0,0,3):cube,(0,1,3):cube})
        events=[]
        def sweep(body,movement,view):
            result=native_sweep(body,movement,view)
            events.append((movement,result.status))
            return result
        with patch.object(air,'sweep',sweep),patch.object(air,'query_support',wraps=air.query_support) as supports,reads() as touched:
            result=air.query_air_motion(world,surface(0,0),surface(0,2),profile)
        self.assertIs(result.status,QueryStatus.BLOCKED)
        self.assertEqual(len(events),99)
        self.assertEqual(supports.call_count,29)
        blocked=[movement for movement,status in events if status is QueryStatus.BLOCKED]
        self.assertTrue(blocked)
        self.assertTrue(all(movement==(0.,0.,profile.recovery_forward_blocks) for movement in blocked))
        self.assertEqual(result.dependencies,((0, -1, 0), (0, -1, 1), (0, -1, 2), (0, -1, 3), (0, 0, 0), (0, 0, 1), (0, 0, 2), (0, 0, 3), (0, 1, 0), (0, 1, 1), (0, 1, 2), (0, 1, 3), (0, 2, 0), (0, 2, 1), (0, 2, 2)))
        self.assertEqual(touched,{(0, 2, 1), (0, -1, 1), (0, 1, 0), (0, 0, 3), (0, 2, 0), (0, 0, 0), (0, 1, 3), (0, -1, 0), (0, -1, 3), (0, 0, 2), (0, 1, 2), (0, 2, 2), (0, 0, 1), (0, -1, 2), (0, 1, 1)})

if __name__=='__main__':unittest.main()
