"""Bounding-box shortcuts preserve sparse read and column-probe semantics."""
from dataclasses import replace
import random
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from mc2p.motion_nav import connection_cache as cache_module
from mc2p.motion_nav.known_map_planner import KnownMapBounds
from mc2p.motion_nav.world_model import COLLISION_OWNER_BELOW_REACH_CELLS
from tests.motion_nav import test_d161_connection_cache as original


def reference_valid(binding, entry, expander):
    """The pre-shortcut validation order, retained as a semantic oracle."""
    same_bounds = entry.bounds == expander.bounds
    if entry.truncated and not same_bounds:
        return False
    if not same_bounds:
        for (x, z), inside in entry.probes:
            now = (expander.bounds.min_x <= x <= expander.bounds.max_x
                   and expander.bounds.min_z <= z <= expander.bounds.max_z)
            if now != inside:
                return False
    facts = () if same_bounds and binding._content_current else entry.facts.items()
    for position, geometry in facts:
        if (not same_bounds and cache_module._inside_volume(entry.bounds, position)
                != cache_module._inside_volume(expander.bounds, position)):
            return False
        if binding._content_current:
            continue
        if cache_module._geometry(binding.source.cell(position)) != geometry:
            return False
    if entry.bounds_read and binding.source.known_horizontal_bounds() != entry.known_bounds:
        return False
    return True


class CacheBoundsBoxTests(unittest.TestCase):
    def setUp(self):
        _, self.world = original.fixture()

    def binding(self, bounds, *, prepared=True, world=None):
        cache = cache_module.PlannerConnectionCache()
        world = self.world if world is None else world
        if prepared:
            cache.prepare_world(world)
        return original.bind(cache, world, bounds)

    def entry(self, bounds, points=(), probes=(), *, truncated=False):
        binding = self.binding(bounds)
        expander = SimpleNamespace(bounds=bounds, complete=True,
            has_unsupported=False, scope_truncated=False)
        def read():
            for point in points:
                binding.world.cell(point)
            for x, z in probes:
                binding.note_column_probe(x, z,
                    bounds.min_x <= x <= bounds.max_x and bounds.min_z <= z <= bounds.max_z)
            expander.scope_truncated = truncated
            return 'result'
        return binding._compute(expander, read)

    def valid(self, entry, bounds, *, prepared=True, world=None):
        binding = self.binding(bounds, prepared=prepared, world=world)
        return binding, binding._valid_entry(entry, SimpleNamespace(bounds=bounds))

    def test_empty_read_and_probe_sets_need_no_volume_queries(self):
        old = KnownMapBounds(0, 1, 1, 1, 0, 1, False)
        new = replace(old, min_x=30, max_x=31, min_z=30, max_z=31)
        entry = self.entry(old)
        self.assertIsNone(entry.fact_bounds)
        self.assertIsNone(entry.probe_bounds)
        with patch.object(cache_module, '_inside_volume', side_effect=AssertionError('per-cell')):
            _, valid = self.valid(entry, new)
        self.assertTrue(valid)

    def test_effective_vertical_closed_boundaries_are_included(self):
        old = KnownMapBounds(0, 2, 1, 1, 0, 2, False, extra_top_clearance_cells=3)
        low = old.min_feet_y - 1 - COLLISION_OWNER_BELOW_REACH_CELLS
        high = old.max_feet_y + 1 + old.extra_top_clearance_cells
        entry = self.entry(old, ((0, low, 0), (2, high, 2)), ((0, 0), (2, 2)))
        self.assertEqual(entry.fact_bounds, (0, 2, low, high, 0, 2))
        self.assertEqual(entry.probe_bounds, (0, 2, 0, 2))
        new = replace(old, max_x=3, max_z=3)
        with patch.object(cache_module, '_inside_volume', side_effect=AssertionError('per-cell')):
            _, valid = self.valid(entry, new)
        self.assertTrue(valid)
        for point in ((0, low - 1, 0), (2, high + 1, 2)):
            outside = self.entry(old, (point,))
            larger = replace(old, min_feet_y=0, max_feet_y=2)
            self.assertFalse(self.valid(outside, larger)[1])

    def test_shift_and_shrink_fall_back_and_detect_membership_changes(self):
        old = KnownMapBounds(0, 3, 1, 1, 0, 2, False)
        entry = self.entry(old, ((0, 1, 0), (3, 1, 2)))
        for bounds in (replace(old, min_x=1, max_x=4), replace(old, max_x=2)):
            with self.subTest(bounds=bounds), patch.object(cache_module, '_inside_volume',
                    wraps=cache_module._inside_volume) as inside:
                binding, valid = self.valid(entry, bounds)
                self.assertFalse(valid)
                self.assertGreater(inside.call_count, 0)
                self.assertEqual(binding.cache.stats['boundary_invalidations'], 1)

    def test_mixed_inside_outside_probes_keep_original_decision(self):
        old = KnownMapBounds(0, 2, 1, 1, 0, 2, False)
        entry = self.entry(old, (), ((0, 0), (4, 4), (-2, 1)))
        self.assertTrue(self.valid(entry, replace(old, max_x=3))[1])
        self.assertFalse(self.valid(entry, replace(old, max_x=4, max_z=4))[1])
        self.assertFalse(self.valid(entry, replace(old, min_x=1))[1])

    def test_sparse_cross_boundary_box_falls_back_without_invalidating(self):
        old = KnownMapBounds(0, 2, 1, 1, 0, 2, False)
        # Mixed inside/outside reads and two outside reads enclose unread
        # gaps. An uncontained box alone never invalidates either sparse set.
        new = replace(old, max_x=3, max_z=3)
        for points in (((0, 1, 0), (4, 1, 4)), ((-2, 1, 1), (4, 1, 1))):
            entry = self.entry(old, points)
            with self.subTest(points=points), patch.object(cache_module, '_inside_volume',
                    wraps=cache_module._inside_volume) as inside:
                _, valid = self.valid(entry, new)
                self.assertTrue(valid)
                self.assertEqual(inside.call_count, 4)

    def test_nested_merged_reads_and_probes_expand_the_parent_box(self):
        old = KnownMapBounds(-2, 4, 1, 1, -2, 4, False)
        binding = self.binding(old)
        expander = SimpleNamespace(bounds=old, complete=True,
            has_unsupported=False, scope_truncated=False)
        child = self.entry(old, ((4, 2, 3),), ((4, 3),))
        def parent():
            binding.world.cell((-2, 0, -1))
            binding.note_column_probe(-2, -1, True)
            binding._merge(child)
        entry = binding._compute(expander, parent)
        self.assertEqual(entry.fact_bounds, (-2, 4, 0, 2, -1, 3))
        self.assertEqual(entry.probe_bounds, (-2, 4, -1, 3))
        self.assertEqual(set(entry.facts), {(-2, 0, -1), (4, 2, 3)})

    def test_nonprepared_binding_keeps_content_validation(self):
        old = KnownMapBounds(0, 2, 1, 1, 0, 2, False)
        entry = self.entry(old, ((0, 1, 0), (1, 1, 1)))
        new = replace(old, max_x=3)
        binding, valid = self.valid(entry, new, prepared=False)
        self.assertTrue(valid)
        self.assertEqual(binding.validation_read_cells, set(entry.facts))
        self.assertEqual(binding.cache.stats['validation_cells'], 2)
        changed = original.altered(self.world, {(0, 1, 0): self.world.cell((0, 0, 0))})
        self.assertFalse(self.valid(entry, new, prepared=False, world=changed)[1])

    def test_truncated_entry_still_invalidates_on_any_bounds_change(self):
        old = KnownMapBounds(0, 2, 1, 1, 0, 2, False)
        entry = self.entry(old, ((1, 1, 1),), truncated=True)
        self.assertFalse(self.valid(entry, replace(old, max_x=3))[1])
        self.assertTrue(self.valid(entry, old)[1])

    def test_random_sparse_bounds_match_prior_validator(self):
        rng = random.Random(272004)
        for case in range(250):
            old = KnownMapBounds(0, 3, 1, 1, 0, 3, False, extra_top_clearance_cells=2)
            x, z = rng.randrange(-2, 3), rng.randrange(-2, 3)
            new = replace(old, min_x=x, max_x=x + rng.randrange(1, 6),
                          min_z=z, max_z=z + rng.randrange(1, 6))
            points = tuple({(rng.randrange(-3, 7), rng.randrange(-3, 7), rng.randrange(-3, 7))
                            for _ in range(rng.randrange(12))})
            probes = tuple({(rng.randrange(-3, 7), rng.randrange(-3, 7))
                            for _ in range(rng.randrange(8))})
            entry = self.entry(old, points, probes, truncated=case % 11 == 0)
            for prepared in (False, True):
                binding = self.binding(new, prepared=prepared)
                expander = SimpleNamespace(bounds=new)
                expected = reference_valid(binding, entry, expander)
                with self.subTest(case=case, prepared=prepared):
                    self.assertEqual(binding._valid_entry(entry, expander), expected)


if __name__ == '__main__':
    unittest.main()
