"""A planning prism retains proved floors and reports real boundary exits."""
import unittest
from unittest.mock import patch

from mc2p.motion_nav.actions.profiles import ActionProfiles
from mc2p.motion_nav.geometry import QueryStatus
from mc2p.motion_nav.known_map_planner import (
    KnownMapBounds, KnownMapSnapshotBuilder, SnapshotBuildStatus,
    SurfacePlanningRequest, SurfacePlanningStatus, _SurfaceExpander,
    plan_known_surface_snapshot,
)
from mc2p.motion_nav.support_surfaces import SurfaceNodeId, query_support_surfaces
from mc2p.motion_nav.world_model import (
    BlockGeometry, CellKnowledge, ObservationStamp, WorldKnowledge, WorldSessionId,
)
from tests.motion_nav.test_b07_surface_planning import ordinary_profile


def floor_world(*, buried_known=False, sealed=False):
    world = WorldKnowledge(WorldSessionId("t266-planning-scope"))
    stamp = ObservationStamp(world.session, 1, 1, "test-clock", 50_000_000)
    low = -4 if buried_known else 1
    air = {(x, y, z) for x in range(-3, 7) for y in range(low, 6)
           for z in range(-3, 4)}
    world.confirm_air(stamp, tuple(sorted(air)))
    blocks = {(x, 0, z): BlockGeometry.full_cube("minecraft:stone")
              for x in range(-3, 7) for z in range(-3, 4)}
    # A wall cuts the narrow planning prism, with a known detour outside it.
    blocks.update({(2, y, z): BlockGeometry.full_cube("minecraft:stone")
                   for y in range(1, 5) for z in range(-1, 2)})
    if sealed:
        blocks.update({(x, y, z): BlockGeometry.full_cube("minecraft:stone")
                       for x in range(-1, 6) for y in range(1, 5)
                       for z in (-1, 1)})
        blocks.update({(x, y, 0): BlockGeometry.full_cube("minecraft:stone")
                       for x in (-1, 5) for y in range(1, 5)})
    world.observe_blocks(stamp, blocks)
    return world


class PartialSurfaceTests(unittest.TestCase):
    def test_wide_height_query_preserves_proved_floor_without_rewriting_unknown(self):
        world = floor_world()
        view = world.view()
        conservative = query_support_surfaces(view, 0, 0, -3., 4.)
        partial = query_support_surfaces(view, 0, 0, -3., 4.,
                                         allow_partial_surfaces=True)
        self.assertIs(conservative.status, QueryStatus.NEEDS_INFORMATION)
        self.assertEqual(conservative.surfaces, ())
        self.assertIs(partial.status, QueryStatus.NEEDS_INFORMATION)
        self.assertEqual(tuple(s.position for s in partial.surfaces), ((.5, 1., .5),))
        self.assertIn((0, -3, 0), partial.missing_cells)
        self.assertNotIn((0, -3, 0), partial.surfaces[0].dependencies)
        self.assertIs(view.cell((0, -3, 0)).knowledge, CellKnowledge.UNKNOWN)

    def test_unknown_in_body_space_removes_only_affected_surface(self):
        world = floor_world()
        stamp = ObservationStamp(world.session, 2, 2, "test-clock", 100_000_000)
        world.observe_blocks(stamp, {(0, 4, 0): BlockGeometry.full_cube("minecraft:stone")})
        world.confirm_air(stamp, ((0, 5, 0), (0, 6, 0)))
        world.invalidate(stamp, ((0, 2, 0),))
        result = query_support_surfaces(world.view(), 0, 0, -3., 5.,
                                        allow_partial_surfaces=True)
        self.assertEqual(tuple(s.position[1] for s in result.surfaces), (5.,))
        self.assertIn((0, 2, 0), result.missing_cells)

    def test_complete_missing_default_still_returns_no_partial_surfaces(self):
        result = query_support_surfaces(floor_world().view(), 0, 0, -3., 4.,
                                        collect_complete_missing=True)
        self.assertIs(result.status, QueryStatus.NEEDS_INFORMATION)
        self.assertEqual(result.surfaces, ())


class ScopeBoundaryTests(unittest.TestCase):
    def plan(self, world, *, bounds=None):
        bounds = bounds or KnownMapBounds(0, 4, 1, 1, 0, 0, True)
        builder = KnownMapSnapshotBuilder(world.view(), bounds)
        progress = builder.advance(world.view(), 100_000)
        self.assertIs(progress.status, SnapshotBuildStatus.COMPLETE)
        request = SurfacePlanningRequest(1, "t266-request", "t266-goal", 1,
            world.session.value, SurfaceNodeId(0, 0, 1, 0), SurfaceNodeId(4, 0, 1, 0))
        candidate = plan_known_surface_snapshot(progress.snapshot, ordinary_profile(),
                                                ActionProfiles(), request)
        return candidate, progress

    def test_known_boundary_exit_reports_scope_without_fake_missing_cells(self):
        result, _ = self.plan(floor_world(buried_known=True))
        self.assertIs(result.status, SurfacePlanningStatus.SCOPE_TOO_SMALL)
        self.assertIsNone(result.information_need)

    def test_outside_wall_does_not_require_a_boundary_query(self):
        result, _ = self.plan(floor_world(buried_known=True, sealed=True))
        self.assertIs(result.status, SurfacePlanningStatus.SCOPE_TOO_SMALL)
        self.assertIsNone(result.information_need)

    def test_known_walls_inside_scope_exhaust_the_reachable_component(self):
        result, _ = self.plan(floor_world(buried_known=True, sealed=True),
                             bounds=KnownMapBounds(-1, 5, 1, 1, -1, 1, True))
        self.assertIs(result.status, SurfacePlanningStatus.NO_ROUTE_WITHIN_COMPLETE_SCOPE)
        self.assertIsNone(result.information_need)

    def test_unknown_external_column_does_not_invent_an_in_scope_information_need(self):
        world = floor_world(buried_known=True, sealed=True)
        stamp = ObservationStamp(world.session, 2, 2, "test-clock", 100_000_000)
        world.invalidate(stamp, ((-1, 1, 0), (-1, 2, 0)))
        result, _ = self.plan(world)
        self.assertIs(result.status, SurfacePlanningStatus.SCOPE_TOO_SMALL)
        self.assertIsNone(result.information_need)

    def test_scope_result_preserves_real_in_scope_information(self):
        world = floor_world(buried_known=True)
        stamp = ObservationStamp(world.session, 2, 2, "test-clock", 100_000_000)
        world.invalidate(stamp, ((1, 2, 0),))
        result, _ = self.plan(world)
        self.assertIs(result.status, SurfacePlanningStatus.SCOPE_TOO_SMALL)
        self.assertIsNotNone(result.information_need)
        self.assertIn((1, 2, 0), {blocker.position
                                 for blocker in result.information_need.blockers})

    def test_outgoing_marks_truncation_without_querying_an_external_column(self):
        world = floor_world(buried_known=True)
        expander = _SurfaceExpander(world.view(), KnownMapBounds(0, 0, 1, 1, 0, 0, True),
            ordinary_profile(), ActionProfiles(), allow_partial_surfaces=True)
        start = expander.column(0, 0)[0]
        with patch("mc2p.motion_nav.known_map_planner.query_support_surfaces",
                   side_effect=AssertionError("an external column was queried")):
            self.assertEqual(expander.outgoing(start.node_id), ())
        self.assertTrue(expander.scope_truncated)

    def test_snapshot_copy_is_budgeted_and_stays_inside_the_search_prism(self):
        world = floor_world(buried_known=True)
        bounds = KnownMapBounds(0, 4, 1, 1, 0, 0, True)
        builder = KnownMapSnapshotBuilder(world.view(), bounds)
        previous = 0
        for _ in range(1000):
            progress = builder.advance(world.view(), 7)
            self.assertLessEqual(progress.scanned_cells - previous, 7)
            previous = progress.scanned_cells
            if progress.status is SnapshotBuildStatus.COMPLETE:
                break
        else:
            self.fail("bounded snapshot did not finish")
        self.assertEqual(progress.total_cells, 5 * 1 * 4)
        self.assertEqual(progress.snapshot.bounds, bounds)
        self.assertIs(progress.snapshot.world.cell((-1, 0, 0)).knowledge,
                      CellKnowledge.UNKNOWN)

    def test_coordinator_copies_only_its_declared_prism(self):
        from tests.motion_nav.test_d138_planning_scope_expansion import (
            D138PlanningScopeExpansionTests,
        )
        owner, current = D138PlanningScopeExpansionTests()._begin_status_case(
            SurfacePlanningStatus.NO_KNOWN_ROUTE)
        bounds = owner.calculation_basis.bounds
        progress = owner._selected.pipeline.builder.advance(current.world, 100_000)
        self.assertIs(progress.status, SnapshotBuildStatus.COMPLETE)
        self.assertEqual(progress.total_cells,
            (bounds.max_x - bounds.min_x + 1)
            * (bounds.max_z - bounds.min_z + 1)
            * (bounds.max_feet_y - bounds.min_feet_y + 4 + bounds.extra_top_clearance_cells))
        external = (bounds.min_x - 1, bounds.min_feet_y - 1, bounds.min_z)
        self.assertIsNot(current.world.cell(external).knowledge, CellKnowledge.UNKNOWN)
        self.assertIs(progress.snapshot.world.cell(external).knowledge, CellKnowledge.UNKNOWN)


if __name__ == "__main__":
    unittest.main()
