"""Fixed-scope and detached validation avoid redundant work without new facts."""
from dataclasses import replace
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from mc2p.contracts.common import ContractViolation
from mc2p.motion_nav import connection_cache as cache_module
from mc2p.motion_nav.known_map_planner import KnownMapBounds
from mc2p.motion_nav.world_model import (
    Aabb, BlockGeometry, CellKnowledge, ObservationStamp, WorldView,
)
from tests.motion_nav.test_d161_connection_cache import (
    altered, bind, edge_query, expander, fixture,
)


def original_valid_entry(self, entry, expander):
    """Frozen validation algorithm, retained for result-and-effect comparison."""
    if entry.truncated and entry.bounds != expander.bounds:
        self.cache.stats['boundary_invalidations'] += 1
        return False
    for (x,z), inside in entry.probes:
        now = expander.bounds.min_x <= x <= expander.bounds.max_x and expander.bounds.min_z <= z <= expander.bounds.max_z
        if now != inside:
            self.cache.stats['boundary_invalidations'] += 1
            return False
    for position, geometry in entry.facts.items():
        if cache_module._inside_volume(entry.bounds,position) != cache_module._inside_volume(expander.bounds,position):
            self.cache.stats['boundary_invalidations'] += 1
            return False
        self.validation_read_cells.add(position)
        self.cache.stats['validation_cells'] += 1
        if cache_module._geometry(self.source.cell(position)) != geometry:
            self.cache.stats['content_invalidations'] += 1
            return False
    if entry.bounds_read and self.source.known_horizontal_bounds() != entry.known_bounds:
        self.cache.stats['known_bounds_invalidations'] += 1
        return False
    return True


class CacheValidationDeltaTests(unittest.TestCase):
    def entry(self, source, positions=((0, 1, 0), (1, 1, 0)), *, bounds=None):
        cache = cache_module.PlannerConnectionCache()
        scope = bounds or KnownMapBounds(-1, 4, 1, 1, -1, 1, True)
        binding = bind(cache, source, scope)
        current = SimpleNamespace(bounds=scope, complete=True, has_unsupported=False,
                                  scope_truncated=False)
        def read():
            return tuple(binding.world.cell(position) for position in positions)
        entry = binding._compute(current, read)
        return cache, scope, current, entry

    def test_same_scope_skips_range_membership_work(self):
        _, source = fixture()
        cache, scope, current, entry = self.entry(source)
        binding = bind(cache, source, scope)
        with patch.object(cache_module, '_inside_volume',
                          side_effect=AssertionError('unchanged bounds require no membership probes')):
            self.assertTrue(binding._valid_entry(entry, current))
        self.assertEqual(binding.validation_read_cells, set(entry.facts))
        self.assertEqual(cache.stats['validation_cells'], len(entry.facts))

    def test_changed_scope_still_checks_probes_and_volume(self):
        _, source = fixture()
        cache, scope, current, entry = self.entry(source, positions=((0, 1, 0), (20, 1, 0)))
        bigger = replace(scope, max_x=8)
        current.bounds = bigger
        binding = bind(cache, source, bigger)
        with patch.object(cache_module, '_inside_volume', wraps=cache_module._inside_volume) as inside:
            self.assertTrue(binding._valid_entry(entry, current))
        self.assertEqual(inside.call_count, len(entry.facts) * 2)
        changed_probe = replace(entry, probes=(((6, 0), False),))
        self.assertFalse(binding._valid_entry(changed_probe, current))
        self.assertEqual(cache.stats['boundary_invalidations'], 1)

    def test_changed_scope_releases_truncated_entry(self):
        _, source = fixture()
        cache, scope, current, entry = self.entry(source)
        current.bounds = replace(scope, max_x=8)
        binding = bind(cache, source, current.bounds)
        self.assertFalse(binding._valid_entry(replace(entry, truncated=True), current))
        self.assertEqual(cache.stats['boundary_invalidations'], 1)

    def test_known_bounds_dependency_is_checked_with_unchanged_scope(self):
        _, source = fixture()
        cache, scope, current, entry = self.entry(source)
        changed = altered(source, {(90, 1, 90): BlockGeometry.full_cube('minecraft:stone')})
        binding = bind(cache, changed, scope)
        dependent = replace(entry, bounds_read=True, known_bounds=source.known_horizontal_bounds())
        self.assertFalse(binding._valid_entry(dependent, current))
        self.assertEqual(cache.stats['known_bounds_invalidations'], 1)

    def test_detached_geometry_reads_once_with_logical_statistics_and_merge_preserved(self):
        _, source = fixture()
        cache, scope, current, entry = self.entry(source)
        binding = bind(cache, source, scope)
        reads = []
        native = WorldView.cell
        def record(world, position):
            if world is binding.source:
                reads.append(position)
            return native(world, position)
        with patch.object(WorldView, 'cell', record):
            self.assertTrue(binding._valid_entry(entry, current))
            self.assertTrue(binding._valid_entry(entry, current))
        self.assertEqual(reads, list(entry.facts))
        self.assertEqual(cache.stats['validation_cells'], len(entry.facts)*2)
        self.assertEqual(binding.validation_read_cells, set(entry.facts))
        frame = cache_module._Frame()
        binding.active.append(frame)
        try:
            binding._merge(entry)
        finally:
            binding.active.pop()
        self.assertEqual(frame.facts, entry.facts)
        self.assertEqual(binding.read_cells, set(entry.facts))

    def test_live_geometry_reads_every_time_and_retains_expiry_checks(self):
        owner, _ = fixture()
        source = owner.view()
        cache, scope, current, entry = self.entry(source)
        binding = bind(cache, source, scope)
        reads = []
        native = WorldView.cell
        def record(world, position):
            if world is binding.source:
                reads.append(position)
            return native(world, position)
        with patch.object(WorldView, 'cell', record):
            self.assertTrue(binding._valid_entry(entry, current))
            self.assertTrue(binding._valid_entry(entry, current))
        self.assertEqual(reads, list(entry.facts)*2)
        owner.confirm_air(ObservationStamp(owner.session, 2, 2, 'test', 100_000_000), ((0,1,0),))
        with self.assertRaises(ContractViolation):
            binding._valid_entry(entry, current)

    def test_new_binding_does_not_reuse_prior_snapshot_geometry(self):
        _, source = fixture()
        cache, scope, current, entry = self.entry(source)
        self.assertTrue(bind(cache, source, scope)._valid_entry(entry, current))
        changed = altered(source, {(0,1,0):BlockGeometry.full_cube('minecraft:stone')})
        binding = bind(cache, changed, scope)
        self.assertFalse(binding._valid_entry(entry, current))
        self.assertEqual(cache.stats['content_invalidations'], 1)

    def test_unknown_geometry_is_memoized_and_next_snapshot_still_invalidates(self):
        _, source = fixture()
        position = (120,1,0)
        cache, scope, current, entry = self.entry(source, (position,))
        binding = bind(cache, source, scope)
        reads = []
        native = WorldView.cell
        def record(world, query):
            if world is binding.source:
                reads.append(query)
            return native(world, query)
        with patch.object(WorldView, 'cell', record):
            self.assertTrue(binding._valid_entry(entry, current))
            self.assertTrue(binding._valid_entry(entry, current))
        self.assertEqual(reads, [position])
        changed = altered(source, {position:source.cell((0,1,0))})
        self.assertFalse(bind(cache, changed, scope)._valid_entry(entry, current))

    def test_results_dependencies_blockers_and_validation_stats_match_original(self):
        _, source = fixture()
        original = original_valid_entry
        scope = KnownMapBounds(-1,4,1,1,-1,1,True)
        cases = [(source,scope), (source,scope),
            (altered(source,{(1,1,0):BlockGeometry('minecraft:stone','boxes',
                (Aabb(0,0,0,.1,1,1),))}),scope),
            (altered(source,{(2,2,1):None}),replace(scope,max_x=5)),
            (source,scope)]
        baseline = cache_module.PlannerConnectionCache()
        optimized = cache_module.PlannerConnectionCache()
        for world, bounds in cases:
            with patch.object(cache_module._Binding, '_valid_entry', original):
                before, expected = edge_query(world,baseline,bounds)
            after, actual = edge_query(world,optimized,bounds)
            self.assertEqual(expected,actual)
            self.assertEqual(before._binding.read_cells,after._binding.read_cells)
            self.assertEqual(before._binding.validation_read_cells,after._binding.validation_read_cells)
            self.assertEqual({key:value for key,value in baseline.stats.items() if key not in ('validation_ns', 'fact_bbox_hits', 'fact_bbox_skipped_cells', 'probe_bbox_hits')},
                             {key:value for key,value in optimized.stats.items() if key not in ('validation_ns', 'fact_bbox_hits', 'fact_bbox_skipped_cells', 'probe_bbox_hits')})


if __name__ == '__main__':
    unittest.main()
