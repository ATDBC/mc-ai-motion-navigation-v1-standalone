"""Demand filtering preserves native query order and information provenance."""
from dataclasses import fields
from pathlib import Path
import unittest
from unittest.mock import patch

from mc2p.motion_nav import known_map_planner as planner
from mc2p.motion_nav.navigation_session import NavigationSessionProfiles
from mc2p.motion_nav.world_model import (
    BlockGeometry, ObservationStamp, WorldKnowledge, WorldQueryCache,
    WorldSessionId, WorldView,
)


def fixture(scene):
    world = WorldKnowledge(WorldSessionId('d161-demand-' + scene))
    stamp = ObservationStamp(world.session, 0, 0, 'test', 0)
    unknown = {(-1, 4, 0)} if scene != 'flat-complete' else set()
    world.confirm_air(stamp, tuple(
        (x, y, z) for x in range(-5, 6) for y in range(-2, 10)
        for z in range(-1, 2) if (x, y, z) not in unknown
    ))
    blocks = {(x, 0, 0): BlockGeometry.full_cube('minecraft:stone')
              for x in (-4, -1, 0, 1, 4)}
    if scene == 'multi-face-upper':
        blocks[(-1, 3, 0)] = BlockGeometry.full_cube('minecraft:stone')
    if scene == 'wall-cut':
        blocks.update({(2, y, 0): BlockGeometry.full_cube('minecraft:stone')
                       for y in range(9)})
    if scene == 'flat-complete':
        blocks.update({(x, 0, 0): BlockGeometry.full_cube('minecraft:stone')
                       for x in range(-4, 5)})
    world.observe_blocks(stamp, blocks)
    bounds = planner.KnownMapBounds(-4, 4, 1, 4, 0, 0, True, 3)
    snapshot = planner.KnownMapSnapshotBuilder(world.view(), bounds).advance(
        world.view(), 100000).snapshot
    return snapshot


class DemandActionsTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.profiles = NavigationSessionProfiles.load(
            Path(__file__).resolve().parents[2] / 'config/motion-navigation')

    def plan(self, snapshot, enabled):
        ex = planner._SurfaceExpander(
            snapshot.world, snapshot.bounds, self.profiles.ground,
            self.profiles.action_profiles, allow_partial_surfaces=True)
        start = ex.column(0, 0)[0].node_id
        goal = ex.column(4, 0)[0].node_id
        request = planner.SurfacePlanningRequest(
            1, 'demand', 'goal', 0, snapshot.world.session.value, start, goal,
            maximum_planning_seconds=60.)
        reads = set()
        cell, cached = WorldView.cell, WorldQueryCache.cell

        def read_world(world, position):
            reads.add(position)
            return cell(world, position)

        def read_cache(cache, position):
            reads.add(position)
            return cached(cache, position)

        with patch.object(WorldView, 'cell', read_world), patch.object(
                WorldQueryCache, 'cell', read_cache):
            value = planner.plan_known_surface_snapshot(
                snapshot, self.profiles.ground, self.profiles.action_profiles,
                request, options=planner.SurfacePlannerOptions(demand_actions=enabled))
        return value, reads

    def test_complete_candidates_and_reads_keep_partial_column_frontiers(self):
        for scene in ('partial-upper', 'multi-face-upper', 'wall-cut', 'flat-complete'):
            with self.subTest(scene=scene):
                snapshot = fixture(scene)
                native, native_reads = self.plan(snapshot, False)
                filtered, filtered_reads = self.plan(snapshot, True)
                for field in fields(native):
                    self.assertEqual(getattr(native, field.name),
                                     getattr(filtered, field.name), field.name)
                skipped_columns = {(-3, 0), (-2, 0)} if scene == 'flat-complete' else set()
                self.assertEqual({(x, z) for x, _, z in native_reads - filtered_reads},
                                 skipped_columns)
                retained_reads = {(x, y, z) for x, y, z in native_reads
                                  if (x, z) not in skipped_columns}
                self.assertEqual(filtered_reads, retained_reads)

    def test_native_strict_descriptors_are_empty_without_side_effects_on_flat_ground(self):
        snapshot = fixture('flat-complete')
        ex = planner._SurfaceExpander(
            snapshot.world, snapshot.bounds, self.profiles.ground,
            self.profiles.action_profiles, allow_partial_surfaces=True,
        )
        start = ex.column(0, 0)[0]
        targets = [end for dx, dz in ex.offsets for end in ex.column(dx, dz)
                   if end.node_id != start.node_id]
        self.assertTrue(targets)

        def diagnostics():
            return tuple(ex._planning_blockers), ex.complete, ex.has_unsupported, dict(ex.columns)

        for spec in ex.edge_generation_specs:
            if spec.kind_name == 'walk':
                continue
            for end in targets:
                with self.subTest(action=spec.kind_name, target=end.node_id):
                    before = diagnostics()
                    self.assertEqual(spec.build_edges(ex.edge_context, start, end), ())
                    self.assertEqual(diagnostics(), before)


if __name__ == '__main__':
    unittest.main()
