"""Explicit snapshot advancement invalidates exact cached fact readers."""
from dataclasses import replace
from unittest.mock import patch
import unittest

from mc2p.contracts.common import ContractViolation
from mc2p.motion_nav import connection_cache as cache_module
from mc2p.motion_nav.known_map_planner import KnownMapBounds
from mc2p.motion_nav.world_model import Aabb, BlockGeometry, CellKnowledge, UNKNOWN_CELL, WorldView
from tests.motion_nav import test_d161_connection_cache as original


class CacheInvalidationTests(unittest.TestCase):
    def test_default_bind_has_no_reverse_index_and_keeps_content_checks(self):
        _, world = original.fixture()
        cache = cache_module.PlannerConnectionCache()
        original.edge_query(world,cache)
        before = cache.stats['validation_cells']
        original.edge_query(world,cache)
        self.assertGreater(cache.stats['validation_cells'],before)
        self.assertIsNone(cache._fact_entries)

    def test_prepare_is_consumed_by_one_exact_binding_and_releases_snapshot(self):
        _, world = original.fixture()
        cache = cache_module.PlannerConnectionCache()
        cache.prepare_world(world)
        original.edge_query(world,cache)
        cache.prepare_world(world)
        before = cache.stats['validation_cells']
        warm, expected = original.edge_query(world,cache)
        self.assertIsNone(cache._prepared_world)
        self.assertEqual(cache.stats['validation_cells'],before)
        self.assertTrue(warm._binding.read_cells)
        self.assertGreater(cache.stats['prepared_validation_hits'],0)
        _, actual = original.edge_query(world,cache)
        self.assertEqual(expected,actual)
        self.assertGreater(cache.stats['validation_cells'],before)

    def test_other_snapshot_cannot_consume_prepared_authorization(self):
        _, world = original.fixture()
        cache = cache_module.PlannerConnectionCache()
        cache.prepare_world(world)
        original.edge_query(world,cache)
        other = original.altered(world,{(0,1,0):world.cell((0,2,0))})
        cache.prepare_world(world)
        before = cache.stats['validation_cells']
        original.edge_query(other,cache)
        self.assertIsNone(cache._prepared_world)
        self.assertGreater(cache.stats['validation_cells'],before)

    def test_success_failed_and_nested_actual_reads_are_indexed(self):
        _, world = original.fixture()
        cache = cache_module.PlannerConnectionCache()
        cache.prepare_world(world)
        cold, _ = original.edge_query(world,cache)
        self.assertTrue(cache.connections)
        for kind,table in (('column',cache.columns),('connection',cache.connections)):
            for key,entry in table.items():
                for position in entry.facts:
                    self.assertIn((kind,key),cache._fact_entries[position])
        point = next(position for position,readers in cache._fact_entries.items()
                     if any(kind=='connection' for kind,key in readers))
        before = {(kind,key) for kind,key in cache._fact_entries[point]}
        value = world.cell(point)
        changed = UNKNOWN_CELL if value.knowledge is not CellKnowledge.UNKNOWN else world.cell((0,1,0))
        count = cache.invalidate_facts({point:changed})
        self.assertEqual(count,len(before))
        for kind,key in before:
            self.assertNotIn(key,cache.columns if kind=='column' else cache.connections)
        self.assertNotIn(point,cache._fact_entries)
        self.assertTrue(cold._binding.read_cells)

    def test_matching_confirmation_preserves_entries_but_geometry_change_invalidates(self):
        _, world = original.fixture()
        cache = cache_module.PlannerConnectionCache()
        cache.prepare_world(world)
        original.edge_query(world,cache)
        entries = (dict(cache.columns),dict(cache.connections))
        self.assertEqual(cache.invalidate_facts({(0,1,0):world.cell((0,1,0))}),0)
        self.assertEqual((cache.columns,cache.connections),entries)
        cache.prepare_world(world)
        actual = original.edge_query(world,cache)[1]
        self.assertEqual(actual,original.edge_query(world,None)[1])
        self.assertGreater(cache.stats['connection_hits'],0)
        changed = original.altered(world,{(1,0,0):None})
        self.assertGreater(cache.invalidate_facts({(1,0,0):UNKNOWN_CELL}),0)
        cache.prepare_world(changed)
        # Missing support may remove the target; compare the column directly.
        cached = original.expander(changed,cache)
        plain = original.expander(changed)
        self.assertEqual(cached.column(1,0),plain.column(1,0))
        self.assertEqual(cached._planning_blockers,plain._planning_blockers)

    def test_tuple_geometry_delta_and_domain_external_reader_are_invalidated(self):
        _, world = original.fixture()
        cache = cache_module.PlannerConnectionCache()
        scope = KnownMapBounds(-1,4,1,1,-1,1,True)
        cache.prepare_world(world)
        current = original.expander(world,cache,scope)
        point = (300,1,0)
        entry = current._binding._compute(current,lambda:current._binding.world.cell(point))
        cache._store('column',(300,0),entry)
        air = world.cell((0,1,0))
        self.assertEqual(cache.invalidate_facts({point:(air.knowledge,air.block)}),1)
        self.assertNotIn((300,0),cache.columns)
        self.assertNotIn(point,cache._fact_entries)

    def test_range_probes_and_truncation_checks_remain_active(self):
        _, world = original.fixture()
        cache = cache_module.PlannerConnectionCache()
        narrow = KnownMapBounds(0,1,1,1,0,0,False)
        large = KnownMapBounds(-1,4,1,1,-1,1,False)
        cache.prepare_world(world)
        first = original.expander(world,cache,narrow)
        first.column(0,0)
        source = next(n for n in first.column(1,0) if n.position[1]==1.)
        first._binding.edges(first,source,source,
            lambda: (() if not first._inside_column(2,0) else ('expanded',)))
        cache.prepare_world(world)
        second = original.expander(world,cache,large)
        second.column(0,0)
        source = next(n for n in second.column(1,0) if n.position[1]==1.)
        self.assertEqual(second._binding.edges(second,source,source,
            lambda: (() if not second._inside_column(2,0) else ('expanded',))),('expanded',))
        self.assertGreater(cache.stats['boundary_invalidations'],0)

    def test_known_bounds_dependency_remains_active_after_preparation(self):
        _, world = original.fixture()
        cache = cache_module.PlannerConnectionCache()
        cache.prepare_world(world)
        current = original.expander(world,cache)
        entry = current._binding._compute(current,current._binding.world.known_horizontal_bounds)
        self.assertTrue(entry.bounds_read)
        self.assertFalse(entry.facts)
        cache._store('column',(90,90),entry)
        air = world.cell((0,1,0))
        changed = original.altered(world,{(90,1,90):air})
        self.assertEqual(cache.invalidate_facts({(90,1,90):air}),0)
        cache.prepare_world(changed)
        second = original.expander(changed,cache)
        self.assertFalse(second._binding._valid_entry(entry,second))
        self.assertEqual(cache.stats['known_bounds_invalidations'],1)

    def test_context_change_clears_index_and_consumes_prepared_binding(self):
        _, world = original.fixture()
        cache = cache_module.PlannerConnectionCache()
        cache.prepare_world(world)
        original.edge_query(world,cache)
        self.assertTrue(cache._fact_entries)
        before = cache.stats['context_resets']
        cache.prepare_world(world)
        second = original.expander(world,cache,hypothetical_strategy_id='other-policy')
        self.assertTrue(second._binding._content_current)
        self.assertIsNone(cache._prepared_world)
        self.assertEqual(cache.stats['context_resets'],before+1)
        self.assertFalse(cache.columns)
        self.assertFalse(cache.connections)
        self.assertEqual(cache._fact_entries,{})
        self.assertEqual(cache._entry_facts,{})

    def test_clear_replacement_and_column_invalidation_clean_index(self):
        _, world = original.fixture()
        cache = cache_module.PlannerConnectionCache()
        cache.prepare_world(world)
        current, _ = original.edge_query(world,cache)
        key = (0,0)
        previous = cache.columns[key]
        point = (222,1,0)
        changed = replace(previous,facts={point:(CellKnowledge.UNKNOWN,None)})
        cache._store('column',key,changed)
        self.assertIn(('column',key),cache._fact_entries[point])
        self.assertFalse(any(('column',key) in readers for position,readers in cache._fact_entries.items()
                             if position != point))
        cache._discard('column',key)
        self.assertNotIn(point,cache._fact_entries)
        cache._invalidate_column((1,0))
        self.assertFalse(cache.connections)
        self.assertFalse(any(kind=='connection' for readers in cache._fact_entries.values()
                             for kind,key in readers))
        cache.prepare_world(world)
        cache.clear()
        self.assertEqual(cache._fact_entries,{})
        self.assertIsNone(cache._prepared_world)

    def test_uncacheable_recomputation_discards_old_index(self):
        _, world = original.fixture()
        cache = cache_module.PlannerConnectionCache()
        cache.prepare_world(world)
        original.edge_query(world,cache)
        token = ('column',(0,0))
        self.assertIn(token,cache._entry_facts)
        cache.prepare_world(world)
        current = original.expander(world,cache)
        native = current._binding._compute
        def uncacheable(expander,callback):
            return replace(native(expander,callback),cacheable=False)
        with patch.object(current._binding,'_valid',return_value=False), \
                patch.object(current._binding,'_compute',uncacheable):
            current.column(0,0)
        self.assertNotIn((0,0),cache.columns)
        self.assertNotIn(token,cache._entry_facts)
        self.assertFalse(any(token in readers for readers in cache._fact_entries.values()))
        self.assertEqual(cache.stats['column_uncacheable'],1)

    def test_failed_edge_hit_and_geometry_update_use_actual_reader_index(self):
        _, world = original.fixture()
        wall = BlockGeometry('minecraft:stone','boxes',(Aabb(0,0,0,.1,1,1),))
        blocked = original.altered(world,{(1,1,0):wall})
        cache = cache_module.PlannerConnectionCache()
        cache.prepare_world(blocked)
        _, expected = original.edge_query(blocked,cache)
        self.assertFalse(expected[0])
        self.assertTrue(cache.connections)
        self.assertTrue(all(not entry.value for entry in cache.connections.values()))
        cache.prepare_world(blocked)
        self.assertEqual(original.edge_query(blocked,cache)[1],expected)
        self.assertGreater(cache.stats['connection_failure_hits'],0)
        air = world.cell((1,1,0))
        changed = original.altered(blocked,{(1,1,0):air})
        self.assertGreater(cache.invalidate_facts({(1,1,0):air}),0)
        self.assertFalse(cache.connections)
        cache.prepare_world(changed)
        _, actual = original.edge_query(changed,cache)
        self.assertTrue(actual[0])
        self.assertEqual(actual,original.edge_query(changed,None)[1])

    def test_first_prepare_discards_unindexed_entries_and_live_views_are_rejected(self):
        owner, world = original.fixture()
        cache = cache_module.PlannerConnectionCache()
        original.edge_query(world,cache)
        self.assertTrue(cache.columns)
        cache.prepare_world(world)
        self.assertFalse(cache.columns)
        self.assertFalse(cache.connections)
        with self.assertRaises(ContractViolation):
            cache.prepare_world(owner.view())

    def test_prepared_failed_long_query_preserves_all_frontier_blockers(self):
        Cache = cache_module.PlannerConnectionCache
        def prepared_cache():
            cache = Cache()
            native = cache.bind
            def bind(world,**kwargs):
                cache.prepare_world(world)
                return native(world,**kwargs)
            cache.bind = bind
            return cache
        with patch.object(original,'PlannerConnectionCache',prepared_cache):
            case = original.ConnectionCacheTests('test_cached_failed_edge_preserves_preloaded_column_frontier')
            case.test_cached_failed_edge_preserves_preloaded_column_frontier()


if __name__=='__main__':
    unittest.main()
