"""Standing bitmap rules at worker and exact-geometry boundaries."""
from dataclasses import replace
import unittest

from mc2p.motion_nav import exploration_search as search
from mc2p.motion_nav.geometry import QueryStatus, query_support
from mc2p.motion_nav.known_map_planner import KnownMapBounds
from mc2p.motion_nav.route_straightening import _precise_shortcut_dependencies
from mc2p.motion_nav.route_validation import query_surface_walk_edge
from mc2p.motion_nav.standing_regions import CellKind, LineDecision, StandingRegions, classify_cell
from mc2p.motion_nav.world_model import Aabb, BlockGeometry, CellFact, CellKnowledge, WorldView
from tests.motion_nav.exploration_search_reference import ExplorationSearchEngine as BitmapReference
from tests.motion_nav.test_exploration_search_cache_delta import wall_fixture
from tests.motion_nav.test_exploration_search_worker import worker_fixture


class StandingRegionTests(unittest.TestCase):
    def setUp(self):
        self.real,self.task = worker_fixture(length=20)
        self.profile = replace(self.task.ground_mode_profile.motion,
            support_materials=frozenset({'minecraft:stone','minecraft:oak_door'}),
            motion_catalog=None,ground_model_id=None)
        self.air = CellFact(CellKnowledge.AIR,self.task.body.stamp)
        self.stone = self.block(BlockGeometry.full_cube('minecraft:stone'))
        self.bounds = KnownMapBounds(-8,23,0,3,-8,8,True)
        self.regions = StandingRegions()

    def block(self, geometry):
        return CellFact(CellKnowledge.BLOCK,self.task.body.stamp,geometry)

    def flat(self):
        return {(x,y,z):self.stone if y == 0 else self.air
                for x in range(-4,22) for z in range(-4,8) for y in range(-1,3)}

    def bind(self, facts, bounds=None):
        bounds = bounds or self.bounds
        real = WorldView.detached(self.real.session,1,1,facts)
        self.query = self.regions.bind(real,bounds,1,search._HYPOTHETICAL_SUPPORT)
        self.synthetic,self.provenance,_ = BitmapReference().hypothetical_world(real,self.task,bounds)
        return real

    def line(self,a,b,**kwargs):
        return self.query.line(a,b,.3,.2,self.profile,**kwargs)

    def exact(self,a,b):
        return _precise_shortcut_dependencies(a,b,self.synthetic,self.profile,1.8,.2)

    def test_single_column_wide_corridor_and_tangent_wall(self):
        facts = self.flat()
        facts.update({(x,y,z):self.stone for x in (0,2) for y in (1,2) for z in range(1,6)})
        self.bind(facts)
        a,b = (1.5,1.,1.5),(1.5,1.,5.5)
        self.assertEqual(self.line(a,b,real_only=True),LineDecision.ACCEPT)
        self.assertEqual(self.line(b,a),LineDecision.ACCEPT)
        self.assertEqual(self.query.cell_kind((2,1,3)),(CellKind.FULL,False))
        exact = self.exact(a,b)
        self.assertTrue(exact)
        self.assertEqual(set(self.query.prove(a,b,.3,.2,self.profile)),
                         {(1,y,z) for y in range(3) for z in range(1,6)})
        self.assertNotEqual(self.line((a[0]+.001,*a[1:]),b),LineDecision.ACCEPT)

    def test_diagonal_corner_contact_defers_to_exact_sweep(self):
        facts = self.flat()
        facts[1,1,3] = self.stone
        self.bind(facts)
        a,b = (1.5,1.,1.5),(5.5,1.,5.5)
        self.assertEqual(self.line(a,b),LineDecision.FALLBACK)
        self.assertEqual(self.line(b,a),LineDecision.FALLBACK)
        self.assertIsNone(self.exact(a,b))
        self.assertIsNone(self.query.prove(a,b,.3,.2,self.profile))
    def test_pit_corner_preserves_half_supported_walk(self):
        facts = self.flat()
        facts[(2,0,2)] = self.air
        self.bind(facts)
        a,b = (1.5,1.,1.85),(2.5,1.,1.85)
        start = replace(search._surface_at(self.synthetic,a)[0],position=a)
        end = replace(search._surface_at(self.synthetic,b)[0],position=b)
        self.assertEqual(query_surface_walk_edge(self.synthetic,start,end)[0],QueryStatus.FEASIBLE)
        body = Aabb(b[0]-.3,b[1],b[2]-.3,b[0]+.3,b[1]+1.8,b[2]+.3)
        self.assertAlmostEqual(query_support(body,self.synthetic).support_fraction,.75)
        self.assertEqual(self.line(a,b),LineDecision.REJECT)
        self.assertIsNone(self.exact(a,b))

    def test_off_band_rectangle_fluid_and_unsupported(self):
        facts = self.flat()
        a,b = (1.5,1.,1.5),(5.5,1.,5.5)
        self.bind(facts)
        self.assertEqual(self.line(a,b),LineDecision.ACCEPT)
        for shape in (BlockGeometry.empty('minecraft:water',fluid=True),
                      BlockGeometry.unsupported('minecraft:unknown')):
            pos = 1,1,5
            facts[pos] = self.block(shape)
            self.regions.advance({pos:facts[pos]},())
            self.bind(facts)
            self.assertEqual(self.line(a,b),LineDecision.ACCEPT)
            self.assertNotIn(pos, self.query.prove(a,b,.3,.2,self.profile))
        del facts[pos]
        self.regions.advance({},(pos,))
        self.bind(facts)
        self.assertEqual(self.line(a,b),LineDecision.ACCEPT)

    def test_door_changes_in_built_tile_match_full_rebuild(self):
        facts = self.flat()
        position = 2,1,3
        opened = self.block(BlockGeometry('minecraft:oak_door','boxes',(Aabb(.8125,0,0,1,1,1),)))
        closed = self.block(BlockGeometry('minecraft:oak_door','boxes',(Aabb(0,0,0,1,1,.1875),)))
        a,b = (1.65,1.,1.5),(1.65,1.,5.5)
        for fact,clear in ((opened,True),(closed,False),(opened,True)):
            facts[position] = fact
            self.regions.advance({position:fact},())
            real = self.bind(facts)
            self.assertEqual(self.line(a,b),LineDecision.FALLBACK)
            self.assertEqual(self.exact(a,b) is not None,clear)
            self.assertEqual(self.query.cell_kind(position),(CellKind.PARTIAL,False))
            fresh = StandingRegions()
            fresh.bind(real,self.bounds,1,search._HYPOTHETICAL_SUPPORT)
            self.assertEqual(self.regions.tiles[(0,0)].layers,fresh.build((0,0)).layers)
            self.assertEqual(self.regions.tiles[(0,0)].blocks,fresh.tiles[(0,0)].blocks)

    def test_partial_shapes_and_waterlogged_full_block(self):
        a,b = (1.5,1.,1.5),(5.5,1.,1.5)
        for geometry,kind in (
                (BlockGeometry('minecraft:oak_fence','boxes',(Aabb(.375,0,.375,.625,1.5,.625),)),CellKind.PARTIAL),
                (BlockGeometry('minecraft:stone_slab','boxes',(Aabb(0,0,0,1,.5,1),)),CellKind.PARTIAL),
                (BlockGeometry.full_cube('minecraft:stone',fluid=True),CellKind.FLUID)):
            facts = self.flat()
            fact = facts[3,1,1] = self.block(geometry)
            self.regions = StandingRegions()
            self.bind(facts)
            self.assertEqual(classify_cell(fact),kind)
            self.assertEqual(self.line(a,b),LineDecision.FALLBACK)
            self.assertIsNone(self.exact(a,b))
        self.assertEqual(self.line((1.5,1.5,1.5),(2.5,1.5,1.5)),LineDecision.FALLBACK)

    def test_hypothetical_scope_and_real_prefix(self):
        bounds = KnownMapBounds(-1,16,1,1,-1,2,False)
        facts = self.flat()
        facts.pop((15,2,0))
        self.bind(facts,bounds)
        for x in (-2,-1,15,16,17):
            for y in (-2,-1,0,1,2,3):
                for z in (-2,-1,0,2,3):
                    position = x,y,z
                    expected = classify_cell(self.synthetic.cell(position))
                    self.assertEqual(self.query.cell_kind(position),
                        (expected,position in self.provenance))
        a,b = (14.5,1.,.5),(16.5,1.,.5)
        self.assertEqual(self.line(a,b),LineDecision.ACCEPT)
        self.assertEqual(self.line(a,b,real_only=True),LineDecision.FALLBACK)

    def test_cached_floor_change_invalidates_bitmap_and_walk(self):
        real,task = wall_fixture()
        facts = dict(real._snapshot_facts)
        engine = search.ExplorationSearchEngine()
        for sequence in (1,2):
            task = replace(task,sequence=sequence,version=sequence)
            delta = facts if sequence == 1 else {(1,0,0):self.air}
            if sequence == 2:
                facts.update(delta)
                real = WorldView.detached(real.session,2,2,facts)
            engine.advance_facts(task,delta)
            result = engine.search(real,task)
            self.assertEqual(result.status,'complete')
            work = engine.standing_search
            a,b = (.5,1.,.5),(1.5,1.,.5)
            start,_ = search._surface_at(work.query.regions.world,a)
            end,_ = search._surface_at(work.query.regions.world,b)
            self.assertEqual(work.query.line(a,b,.3,.2,task.ground_profile),
                             LineDecision.ACCEPT if sequence==1 else LineDecision.REJECT)
            if sequence == 1:
                self.assertEqual(query_surface_walk_edge(work.query.regions.world,start,end)[0],
                                 QueryStatus.FEASIBLE)
                self.assertTrue(engine.connection_cache.connections)
            else:
                self.assertIsNone(end)
                self.assertGreater(engine.connection_cache.stats['proactive_invalidations'],0)

    def test_worker_keeps_proved_legs_with_lazy_tiles(self):
        real, task = wall_fixture()
        engine = search.ExplorationSearchEngine()
        engine.advance_facts(task, {})
        self.assertFalse(engine.regions.tiles)
        outcome = engine.search(real, task)
        self.assertEqual(outcome.status, 'complete')
        self.assertEqual(outcome.route[0].position, task.body.position)
        self.assertEqual(outcome.route[-1].position, task.goal_position)
        self.assertGreater(dict(outcome.metrics).get('standing_probes', 0), 0)
        self.assertTrue(engine.regions.tiles)
