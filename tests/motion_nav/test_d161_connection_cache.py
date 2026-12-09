from __future__ import annotations

import unittest
from dataclasses import replace
from pathlib import Path

from mc2p.motion_nav.actions.profiles import ActionProfiles
from mc2p.motion_nav.actions.walk import WALK_SPEC
from mc2p.motion_nav.known_map_planner import (
    KnownMapBounds, KnownMapSnapshot, SurfacePlanningRequest, SurfacePlannerOptions,
    PlanningFrontierKind, _SurfaceExpander, plan_known_surface_snapshot,
)
from mc2p.motion_nav.connection_cache import PlannerConnectionCache
from mc2p.motion_nav.world_model import (
    Aabb, BlockGeometry, CellFact, CellKnowledge, ObservationStamp, WorldKnowledge,
    WorldSessionId, WorldView, UNKNOWN_CELL,
)
from tests.motion_nav.test_fixed_route_walk import profile as base_profile


def profile():
    return replace(base_profile(),support_materials=frozenset({'minecraft:grass_block','minecraft:stone'}))


def fixture(blocks=None, *, maximum_y=7):
    session = WorldSessionId('d161-external-cache')
    world = WorldKnowledge(session)
    stamp = ObservationStamp(session, 1, 1, 'test', 50_000_000)
    world.confirm_air(stamp, tuple((x,y,z) for x in range(-3,7)
        for y in range(-2,maximum_y) for z in range(-3,4)))
    world.observe_blocks(stamp, blocks if blocks is not None else {
        (x,0,z): BlockGeometry.full_cube('minecraft:stone')
        for x in range(-2,6) for z in range(-2,3)})
    facts = {p:f for section in world._sections.values() for p,f in section.items()}
    return world, WorldView.detached(session, world.view().geometry_revision,
        world.view().evidence_revision, facts)


def bind(cache, world, bounds=None, **kwargs):
    return cache.bind(world, bounds=bounds or KnownMapBounds(-1,4,1,1,-1,1,True),
        ground_profile=profile(), action_profiles=ActionProfiles(),
        ground_mode_profile=None, damage_budget=None, allow_partial_surfaces=True,
        enabled_action_specs=(WALK_SPEC,), options=None,
        hypothetical_strategy_id='flat', **kwargs)


def altered(world, updates, *, revision=True):
    facts=dict(world._snapshot_facts)
    stamp=next(f.stamp for f in facts.values() if f.stamp is not None)
    for position,value in updates.items():
        if value is None:facts.pop(position,None)
        else:facts[position]=(CellFact(CellKnowledge.BLOCK,stamp,value)
            if type(value) is BlockGeometry else value)
    return WorldView.detached(world.session,world.geometry_revision+int(revision),
        world.evidence_revision+int(revision),facts)


def expander(world, cache=None, bounds=None, **kwargs):
    return _SurfaceExpander(world,bounds or KnownMapBounds(-1,4,1,1,-1,1,True),
        profile(),ActionProfiles(),allow_partial_surfaces=True,
        enabled_action_specs=(WALK_SPEC,),connection_cache=cache,**kwargs)


def edge_query(world, cache, bounds=None, start=(0,0), end=(1,0), **kwargs):
    value=expander(world,cache,bounds,**kwargs)
    left=next(n for n in value.column(*start) if n.position[1]==1.)
    right=next(n for n in value.column(*end) if n.position[1]==1.)
    edges=value._build_edges(left,right)
    state=(edges,tuple(sorted(value.nodes.items())),dict(value.column_status),
        dict(value.column_dependencies),value.complete,value.has_unsupported,
        value.scope_truncated,tuple(value._planning_blockers))
    return value,state


def route(world, cache, bounds=None):
    scope=bounds or KnownMapBounds(-1,4,1,1,-1,1,True)
    nodes=expander(world,bounds=scope)
    start=next(n.node_id for n in nodes.column(0,0) if n.position[1]==1.)
    goal=next(n.node_id for n in nodes.column(3,0) if n.position[1]==1.)
    request=SurfacePlanningRequest(1,'request','goal',0,world.session.value,start,goal,
        maximum_planning_seconds=60.)
    value=plan_known_surface_snapshot(KnownMapSnapshot(world,scope),profile(),ActionProfiles(),
        request,enabled_action_specs=(WALK_SPEC,),connection_cache=cache)
    return value

class ConnectionCacheTests(unittest.TestCase):
    def test_tracking_world_has_exact_type_and_same_live_expiry(self):
        owner, detached = fixture()
        cached = bind(PlannerConnectionCache(), detached)
        self.assertIs(type(cached.world), WorldView)
        self.assertEqual(cached.world.cell((0,0,0)), detached.cell((0,0,0)))
        live = owner.view()
        tracked = bind(PlannerConnectionCache(), live).world
        self.assertEqual(tracked.known_horizontal_bounds(), live.known_horizontal_bounds())
        stamp = ObservationStamp(owner.session, 2, 2, 'test', 100_000_000)
        owner.confirm_air(stamp, ((0,0,0),))
        with self.assertRaisesRegex(ValueError, 'expired'):
            tracked.cell((0,0,0))

    def test_query_cache_hit_read_is_tracked_without_global_patches(self):
        from mc2p.motion_nav.world_model import WorldQueryCache
        _, world = fixture()
        binding = bind(PlannerConnectionCache(), world)
        query = WorldQueryCache(binding.world)
        binding.track_query_cache(query)
        query.cell((0,1,0))
        binding.read_cells.clear()
        query.cell((0,1,0))
        self.assertEqual(binding.read_cells, {(0,1,0)})
        self.assertEqual(WorldView.cell.__module__, 'mc2p.motion_nav.world_model')


    def test_successful_hit_replays_same_geometry_and_actual_read_set(self):
        _,world=fixture();cache=PlannerConnectionCache()
        cold,expected=edge_query(world,cache)
        self.assertTrue(expected[0])
        warm,actual=edge_query(world,cache)
        self.assertEqual(actual,expected)
        self.assertEqual(warm._binding.read_cells,cold._binding.read_cells)
        self.assertGreater(cache.stats['connection_success_hits'],0)
        self.assertEqual(edge_query(world,None)[1],expected)

    def test_failed_connection_hit_and_single_cell_change(self):
        _,world=fixture()
        wall=BlockGeometry('minecraft:stone','boxes',(Aabb(0,0,0,.1,1,1),))
        world=altered(world,{(1,1,0):wall});cache=PlannerConnectionCache()
        cold,expected=edge_query(world,cache)
        self.assertFalse(expected[0])
        warm,actual=edge_query(world,cache)
        self.assertEqual(actual,expected)
        self.assertEqual(warm._binding.read_cells,cold._binding.read_cells)
        self.assertGreater(cache.stats['connection_failure_hits'],0)
        changed=altered(world,{(1,1,0):world.cell((1,2,0))})
        self.assertEqual(edge_query(changed,cache)[1],edge_query(changed,None)[1])
        self.assertTrue(edge_query(changed,cache)[1][0])
        self.assertGreater(cache.stats['content_invalidations'],0)

    def test_unrelated_global_revision_keeps_content_hit(self):
        _,world=fixture();cache=PlannerConnectionCache()
        expected=edge_query(world,cache)[1]
        changed=altered(world,{(6,6,3):None})
        self.assertEqual(edge_query(changed,cache)[1],expected)
        self.assertGreater(cache.stats['connection_hits'],0)

    def test_multiface_representative_change_invalidates_related_edges(self):
        _,world=fixture();cache=PlannerConnectionCache()
        world=altered(world,{(1,4,0):BlockGeometry.full_cube('minecraft:stone')})
        scope=KnownMapBounds(-1,4,1,5,-1,1,True)
        first,state=edge_query(world,cache,scope)
        self.assertGreater(len(first.column(1,0)),1)
        changed=altered(world,{(1,0,0):BlockGeometry('minecraft:stone','boxes',(Aabb(0,0,0,1,.5,1),))})
        cached=expander(changed,cache,scope);reference=expander(changed,None,scope)
        self.assertEqual(cached.column(1,0),reference.column(1,0))
        self.assertGreater(cache.stats['surface_identity_invalidations'],0)
        self.assertNotEqual(first.column(1,0),cached.column(1,0))

    def test_scope_growth_releases_negative_boundary_but_keeps_interior(self):
        _,world=fixture();cache=PlannerConnectionCache()
        narrow=KnownMapBounds(0,1,1,1,0,0,False)
        large=KnownMapBounds(-1,4,1,1,-1,1,False)
        first=expander(world,cache,narrow)
        first.column(0,0)
        source=next(n for n in first.column(1,0) if n.position[1]==1.)
        # A boundary-dependent failed connection must be reconsidered on growth.
        first._binding.edges(first,source,source,
            lambda: (() if not first._inside_column(2,0) else ('expanded',)))
        second=expander(world,cache,large)
        second.column(0,0)
        source=next(n for n in second.column(1,0) if n.position[1]==1.)
        value=second._binding.edges(second,source,source,
            lambda: (() if not second._inside_column(2,0) else ('expanded',)))
        self.assertEqual(value,('expanded',))
        self.assertGreater(cache.stats['boundary_invalidations'],0)
        self.assertGreater(cache.stats['column_hits'],0)
        self.assertEqual(route(world,cache,large),route(world,None,large))

    def test_complete_plans_match_across_map_changes_and_scope_changes(self):
        _,world=fixture();cache=PlannerConnectionCache()
        cases=[(world,KnownMapBounds(-1,4,1,1,-1,1,True)),
            (altered(world,{(1,1,0):BlockGeometry.full_cube('minecraft:stone')}),KnownMapBounds(-1,4,1,1,-1,1,True)),
            (altered(world,{(2,2,1):None}),KnownMapBounds(-2,5,1,1,-2,2,False))]
        for snapshot,scope in cases:
            with self.subTest(revision=snapshot.geometry_revision,bounds=scope):
                self.assertEqual(route(snapshot,cache,scope),route(snapshot,None,scope))

    def test_context_change_resets_strategy_profile_actions_and_options(self):
        _,world=fixture();cache=PlannerConnectionCache()
        edge_query(world,cache)
        original=cache.stats['context_resets']
        edge_query(world,cache,hypothetical_strategy_id='different')
        self.assertGreater(cache.stats['context_resets'],original)
        original=cache.stats['context_resets']
        edge_query(world,cache,options=SurfacePlannerOptions(ordinary_fast_path=False))
        self.assertGreater(cache.stats['context_resets'],original)

    def test_native_point_memo_hit_is_not_saved_as_an_actual_read_set(self):
        from mc2p.motion_nav.world_model import WorldQueryCache
        from mc2p.motion_nav.support_surfaces import _region_support
        _,world=fixture();body=Aabb(.2,1.,.2,.8,2.8,.8)
        native=WorldQueryCache(world)
        expected=_region_support(body,world,query_cache=native)
        current=expander(world,PlannerConnectionCache())
        # Pre-existing native point results contain dependencies, not every read.
        result=current._binding._compute(current,lambda:_region_support(body,current.world,query_cache=current._query_cache))
        self.assertEqual(result.value,expected)
        self.assertFalse(result.cacheable)
        self.assertGreater(current._binding.cache.stats['untracked_point_memo_hits'],0)

    def test_cached_column_replays_missing_blockers_with_current_frontier(self):
        _,world=fixture();world=altered(world,{(0,1,0):None});cache=PlannerConnectionCache()
        cold=expander(world,cache)
        cold.column(0,0,frontier_kind=PlanningFrontierKind.START,frontier_key='old')
        warm=expander(world,cache);reference=expander(world)
        for current in (warm,reference):
            current.column(0,0,frontier_kind=PlanningFrontierKind.GOAL,frontier_key='current')
        self.assertEqual(warm.columns,reference.columns)
        self.assertEqual(warm.column_status,reference.column_status)
        self.assertEqual(warm.column_dependencies,reference.column_dependencies)
        self.assertEqual(warm._planning_blockers,reference._planning_blockers)
        self.assertEqual(warm.complete,reference.complete)
        self.assertTrue(warm._planning_blockers)
        self.assertGreater(cache.stats['column_hits'],0)

    def test_incomplete_scope_does_not_poison_later_complete_scope(self):
        _,world=fixture();cache=PlannerConnectionCache()
        scope=KnownMapBounds(-1,4,1,1,-1,1,False)
        cold=expander(world,cache,scope);cold.column(0,0)
        self.assertFalse(cold.complete)
        warm=expander(world,cache,replace(scope,complete_scope=True));warm.column(0,0)
        self.assertTrue(warm.complete)
        self.assertGreater(cache.stats['column_hits'],0)

    def test_live_absent_section_records_unknown_without_changing_bounds(self):
        owner,_=fixture();source=owner.view()
        binding=bind(PlannerConnectionCache(),source)
        self.assertEqual(binding.world.cell((300,2,0)),UNKNOWN_CELL)
        self.assertIn((300,2,0),binding.read_cells)
        self.assertEqual(binding.world.known_horizontal_bounds(),source.known_horizontal_bounds())
        self.assertNotIn((18,0,0),owner._sections)

    def test_evidence_refresh_of_identical_air_keeps_geometry_hit(self):
        _,world=fixture();cache=PlannerConnectionCache();edge_query(world,cache)
        stamp=ObservationStamp(world.session,2,2,'test',100_000_000)
        changed=altered(world,{(0,1,0):replace(world.cell((0,1,0)),stamp=stamp)})
        self.assertEqual(edge_query(changed,cache)[1],edge_query(changed,None)[1])
        self.assertGreater(cache.stats['connection_hits'],0)

    def test_long_jump_cached_query_restores_following_column_and_invalidates(self):
        from mc2p.motion_nav.actions.registry import ACTION_REGISTRY
        from mc2p.motion_nav.navigation_session import NavigationSessionProfiles
        from mc2p.motion_nav.ground_modes import MovementMode
        profiles=NavigationSessionProfiles.load(Path(__file__).resolve().parents[2]/'config/motion-navigation')
        long_spec=next(spec for spec in ACTION_REGISTRY.specs if spec.kind_name=='long_jump')
        _,world=fixture()
        world=altered(world,{(x,0,z):world.cell((x,1,z)) for x in (1,2) for z in range(-2,3)})
        scope=KnownMapBounds(-1,5,1,1,-1,1,True,3);cache=PlannerConnectionCache()
        def query(snapshot,cache):
            current=_SurfaceExpander(snapshot,scope,profiles.ground,profiles.action_profiles,
                ground_mode_profile=profiles.ground_modes.require(MovementMode.WALK),
                enabled_action_specs=(WALK_SPEC,long_spec),allow_partial_surfaces=True,connection_cache=cache)
            start=next(n for n in current.column(0,0) if n.position[1]==1.)
            end=next(n for n in current.column(3,0) if n.position[1]==1.)
            edges=current._build_edges(start,end)
            return current,(edges,dict(current.nodes),dict(current.column_status),dict(current.column_dependencies),
                current.complete,current.has_unsupported,current.scope_truncated,tuple(current._planning_blockers))
        cold,expected=query(world,cache)
        self.assertTrue(expected[0])
        self.assertIn((4,0),cold.columns)
        warm,actual=query(world,cache)
        self.assertEqual(actual,expected)
        self.assertEqual(warm._binding.read_cells,cold._binding.read_cells)
        self.assertGreater(cache.stats['connection_success_hits'],0)
        changed=altered(world,{(4,0,z):world.cell((4,1,z)) for z in range(-2,3)})
        current,actual=query(changed,cache)
        self.assertEqual(actual,query(changed,None)[1])
        self.assertFalse(actual[0])
        self.assertEqual(query(changed,cache)[1],actual)
        self.assertGreater(cache.stats['connection_failure_hits'],0)

    def test_consecutive_detached_states_preserve_full_candidate_and_native_read_set(self):
        from unittest.mock import patch
        from mc2p.motion_nav.support_surfaces import SurfaceNodeId
        from mc2p.motion_nav.world_model import WorldQueryCache
        _,world=fixture()
        cache=PlannerConnectionCache()
        scope=KnownMapBounds(-1,4,1,1,-1,1,False)
        states=[world,
            altered(world,{(1,1,0):BlockGeometry.full_cube('minecraft:stone')}),
            altered(world,{(1,1,0):None}),
            altered(world,{(1,1,0):world.cell((1,1,0))}),
            altered(world,{(6,6,3):None})]
        native_cell=WorldView._cell_at_valid_position
        for index,state in enumerate(states):
            if index==3:scope=replace(scope,min_z=-2,max_z=2)
            snapshot=lambda:KnownMapSnapshot(WorldView.detached(state.session,state.geometry_revision,
                state.evidence_revision,state._snapshot_facts),scope)
            request=SurfacePlanningRequest(index,'sequence','goal',0,state.session.value,
                SurfaceNodeId(0,0,1,0),SurfaceNodeId(3,0,1,0),maximum_planning_seconds=60.)
            native_reads=set()
            def cell(view,position):
                native_reads.add(position)
                return native_cell(view,position)
            with patch.object(WorldView,'_cell_at_valid_position',cell):
                expected=plan_known_surface_snapshot(snapshot(),profile(),ActionProfiles(),request,
                    enabled_action_specs=(WALK_SPEC,))
            created=[]
            native_init=_SurfaceExpander.__init__
            def init(value,*args,**kwargs):
                native_init(value,*args,**kwargs)
                created.append(value)
            with patch.object(_SurfaceExpander,'__init__',init):
                actual=plan_known_surface_snapshot(snapshot(),profile(),ActionProfiles(),request,
                    enabled_action_specs=(WALK_SPEC,),connection_cache=cache)
            with self.subTest(state=index):
                self.assertEqual(actual,expected)
                self.assertEqual(created[-1]._binding.read_cells,native_reads)
        self.assertGreater(cache.stats['connection_hits'],0)
        self.assertGreater(cache.stats['content_invalidations'],0)

    def test_column_frontier_replay_preserves_order_dedup_and_cap(self):
        _,world=fixture(maximum_y=12)
        world=altered(world,{(x,y,z):None for x in range(-1,5) for z in range(-1,2)
            for y in range(1,9)})
        scope=KnownMapBounds(-1,4,1,8,-1,1,True,3)
        cache=PlannerConnectionCache()
        first=expander(world,cache,scope)
        for x in range(-1,5):
            for z in range(-1,2):first.column(x,z)
        for frontier in (PlanningFrontierKind.START,PlanningFrontierKind.GOAL):
            current=expander(world,cache,scope);native=expander(world,None,scope)
            for x in range(4,-2,-1):
                for z in range(1,-2,-1):
                    for value in (current,native):
                        value.column(x,z,frontier_kind=frontier,frontier_key=f'new:{x},{z}')
                        value.column(x,z,frontier_kind=PlanningFrontierKind.SEARCH_EDGE,frontier_key='local-hit')
            self.assertEqual(current._planning_blockers,native._planning_blockers)
            self.assertEqual(current._planning_blockers_truncated,native._planning_blockers_truncated)
            self.assertEqual(len(current._planning_blockers),128)
            self.assertTrue(current._planning_blockers_truncated)

    def test_cached_failed_edge_preserves_preloaded_column_frontier(self):
        from mc2p.motion_nav.actions.registry import ACTION_REGISTRY
        from mc2p.motion_nav.navigation_session import NavigationSessionProfiles
        from mc2p.motion_nav.ground_modes import MovementMode
        profiles=NavigationSessionProfiles.load(Path(__file__).resolve().parents[2]/'config/motion-navigation')
        long_spec=next(spec for spec in ACTION_REGISTRY.specs if spec.kind_name=='long_jump')
        _,world=fixture(maximum_y=12)
        world=altered(world,{(1,4,0):BlockGeometry.full_cube('minecraft:stone'),(1,8,0):None})
        scope=KnownMapBounds(-1,4,1,8,-1,1,True,3)
        cache=PlannerConnectionCache()
        common=dict(ground_mode_profile=profiles.ground_modes.require(MovementMode.WALK),
            enabled_action_specs=(WALK_SPEC,long_spec),allow_partial_surfaces=True)
        def create(external):
            value=_SurfaceExpander(world,scope,profiles.ground,profiles.action_profiles,
                connection_cache=external,**common)
            left=next(n for n in value.column(0,0) if n.position[1]==1.)
            right=next(n for n in value.column(3,0) if n.position[1]==1.)
            return value,left,right
        cold,start,end=create(cache)
        self.assertEqual(cold._build_edges(start,end),())
        self.assertTrue(cold._planning_blockers)
        for frontier in (PlanningFrontierKind.START,PlanningFrontierKind.GOAL,PlanningFrontierKind.SEARCH_EDGE):
            with self.subTest(frontier=frontier):
                cached,start,end=create(cache)
                reference,left,right=create(None)
                for value in (cached,reference):
                    self.assertTrue(value.column(1,0,frontier_kind=frontier,frontier_key='preloaded'))
                self.assertEqual(cached._build_edges(start,end),reference._build_edges(left,right))
                self.assertEqual(cached._planning_blockers,reference._planning_blockers)
                self.assertEqual(cached.complete,reference.complete)
                # Cache-hit nested column replay must not be copied into a new
                # parent entry when another connection is being populated.
                cached.edge_cache.pop((start.node_id,end.node_id))
                cache.connections.clear()
                cached._build_edges(start,end)
                again,left,right=create(cache)
                again.column(1,0,frontier_kind=frontier,frontier_key='preloaded')
                again._build_edges(left,right)
                self.assertEqual(again._planning_blockers,reference._planning_blockers)
        self.assertGreater(cache.stats['connection_failure_hits'],0)
        native_start,_,_=create(None)
        goal=next(n.node_id for n in native_start.column(1,0) if n.position[1]==5.)
        request=SurfacePlanningRequest(1,'full-request','goal',0,world.session.value,
            start.node_id,goal,maximum_planning_seconds=60.)
        snapshot=KnownMapSnapshot(world,scope)
        expected=plan_known_surface_snapshot(snapshot,profiles.ground,profiles.action_profiles,request,**{k:v for k,v in common.items() if k!='allow_partial_surfaces'})
        actual=plan_known_surface_snapshot(snapshot,profiles.ground,profiles.action_profiles,request,
            connection_cache=cache,**{k:v for k,v in common.items() if k!='allow_partial_surfaces'})
        self.assertEqual(actual,expected)
        self.assertIsNotNone(expected.information_need)

    def test_context_includes_session_profile_modes_policy_and_enabled_actions(self):
        from mc2p.motion_nav.motion_risk import TaskDamageBudget
        _,world=fixture(maximum_y=12)
        cache=PlannerConnectionCache()
        base=dict(bounds=KnownMapBounds(-1,4,1,1,-1,1,True),ground_profile=profile(),
            action_profiles=ActionProfiles(),ground_mode_profile=None,
            damage_budget=TaskDamageBudget(),allow_partial_surfaces=True,
            enabled_action_specs=(WALK_SPEC,),options=SurfacePlannerOptions(),
            hypothetical_strategy_id='known')
        cache.bind(world,**base)
        changes=[dict(ground_profile=replace(profile(),maximum_speed_blocks_per_second=3.)),
            dict(damage_budget=TaskDamageBudget(maximum_expected_damage_points=1.)),
            dict(enabled_action_specs=()),dict(hypothetical_strategy_id='other'),
            dict(bounds=replace(base['bounds'],min_feet_y=0))]
        for change in changes:
            with self.subTest(change=change):
                cache.bind(world,**base)
                before=cache.stats['context_resets']
                cache.bind(world,**dict(base,**change))
                self.assertEqual(cache.stats['context_resets'],before+1)
        other=WorldView.detached(WorldSessionId('other-session'),world.geometry_revision,
            world.evidence_revision,world._snapshot_facts)
        cache.bind(world,**base)
        before=cache.stats['context_resets']
        cache.bind(other,**base)
        self.assertEqual(cache.stats['context_resets'],before+1)

if __name__ == '__main__':
    unittest.main()