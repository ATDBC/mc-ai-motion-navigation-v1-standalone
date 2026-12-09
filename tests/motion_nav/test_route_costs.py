"""D146: generic frozen costs affect selection, never physical duration."""
from dataclasses import FrozenInstanceError, replace
import pickle
import time
import unittest

from mc2p.motion_nav.actions.profiles import ActionProfiles
from mc2p.contracts.common import ContractViolation
from mc2p.motion_nav.known_map_planner import (
    KnownMapBounds, KnownMapSnapshotBuilder, SurfacePlanningRequest,
    SurfacePlanningStatus, astar_surface_plan, build_surface_graph,
    plan_known_surface_snapshot, rescore_surface_candidate,
)
from mc2p.motion_nav.movement_transition import ResourceState
from mc2p.motion_nav.planner_worker import PlannerWorker
from mc2p.motion_nav.route_costs import RouteCostSnapshot, UNCERTAIN_COST_PER_BLOCK
from tests.motion_nav.test_b07_surface_planning import flat_surface_world, ordinary_profile


def costs(value=0.0, *, version=1, coverage=(0, 4, 1, 1, 0, 4), status=0):
    count = (coverage[1]-coverage[0]+1)*(coverage[3]-coverage[2]+1)*(coverage[5]-coverage[4]+1)
    return RouteCostSnapshot('test-costs', version, 15, 3, 4, coverage,
                             (float(value),)*count, bytes([status])*count)


class RouteCostTests(unittest.TestCase):
    def test_unknown_unfinished_and_outside_are_conservative(self):
        for status in (1, 2, 3):
            self.assertEqual(costs(status=status).cell_at((.5, 1., .5))[0], UNCERTAIN_COST_PER_BLOCK)
        self.assertEqual(costs().cell_at((-0.01, 1., .5)),
                         (UNCERTAIN_COST_PER_BLOCK, 'outside_coverage'))
        self.assertGreater(costs().segment_cost((-.5, 1., .5), (.5, 1., .5)), 0)
        self.assertEqual(costs(50, status=1).cell_at((.5, 1., .5))[0], 50)

    def test_pickle_immutability_height_and_line_partition(self):
        snapshot = costs(3)
        self.assertEqual(pickle.loads(pickle.dumps(snapshot)), snapshot)
        with self.assertRaises(FrozenInstanceError):
            snapshot.version = 2
        self.assertEqual(snapshot.cell_at((.5, 2., .5))[1], 'outside_coverage')
        snapshot = replace(snapshot, costs=tuple(float(i) for i in range(25)))
        a, b, c = (.2, 1., .2), (1.1, 1., .8), (2., 1., 1.4)
        self.assertAlmostEqual(snapshot.segment_cost(a, c),
                               snapshot.segment_cost(a, b)+snapshot.segment_cost(b, c))

    def test_segment_samples_interior_cells_and_negative_coordinate_boundaries(self):
        snapshot = replace(costs(coverage=(-2, 2, 1, 1, 0, 0)),
                           costs=(2., 3., 5., 7., 11.))
        start, end = (-1.5, 1., .5), (2.5, 1., .5)
        expected = .5*2 + 3 + 5 + 7 + .5*11
        self.assertEqual(snapshot.segment_cost(start, end), expected)
        self.assertEqual(snapshot.segment_cost(end, start), expected)
        self.assertEqual(snapshot.cell_at((-1., 1., .5)), (3., 'computed'))
        self.assertEqual(snapshot.cell_at((-1.0001, 1., .5)), (2., 'computed'))
        self.assertAlmostEqual(snapshot.segment_cost(start, (-1., 1., .5))
                               + snapshot.segment_cost((-1., 1., .5), end), expected)
        # Zero-valued endpoints must not hide an expensive middle cell.
        middle = replace(costs(coverage=(0, 2, 1, 1, 0, 0)), costs=(0., 10., 0.))
        self.assertEqual(middle.segment_cost((.5, 1., .5), (2.5, 1., .5)), 10.)

    def test_stationary_action_uses_nominal_ticks(self):
        self.assertEqual(costs(3).segment_cost((.5, 1., .5), (.5, 1., .5),
                                             stationary_ticks=7), 21.)

    def test_snapshot_rejects_mutable_invalid_and_missing_cells(self):
        snapshot = costs()
        for changes in ({'costs': list(snapshot.costs)}, {'statuses': bytearray(snapshot.statuses)},
                        {'costs': (-1.,)*25}, {'costs': (float('nan'),)*25},
                        {'statuses': bytes([4])*25}, {'costs': ()}):
            with self.subTest(changes=changes), self.assertRaises(ContractViolation):
                replace(snapshot, **changes)

    @classmethod
    def setUpClass(cls):
        cls.world = flat_surface_world(5)
        cls.bounds = KnownMapBounds(0, 4, 1, 1, 0, 4, True)
        cls.graph = build_surface_graph(cls.world.view(), cls.bounds, ordinary_profile(), ActionProfiles({}))
        nodes = {(n.node_id.column_x, n.node_id.column_z): n for n in cls.graph.nodes}
        cls.request = SurfacePlanningRequest(1, 'cost-plan', 'goal', 1, cls.world.session.value,
                                           nodes[0, 2].node_id, nodes[4, 2].node_id)
        cls.snapshot = KnownMapSnapshotBuilder(cls.world.view(), cls.bounds).advance(cls.world.view(), 100000).snapshot

    def plan(self, request, materialized=False):
        return (astar_surface_plan(self.graph, request) if materialized else
                plan_known_surface_snapshot(self.snapshot, ordinary_profile(), ActionProfiles({}), request))

    def test_positive_cost_detours_in_both_searches(self):
        grid = costs()
        values = list(grid.costs)
        values[2*5+2] = 1000.
        grid = replace(grid, costs=tuple(values))
        for materialized in (False, True):
            for resources in (ResourceState(), ResourceState((('test', 1.),))):
                request = replace(self.request, initial_resources=resources)
                baseline = self.plan(request, materialized)
                candidate = self.plan(replace(request, route_costs=grid), materialized)
                self.assertIs(candidate.status, SurfacePlanningStatus.COMPLETE)
                self.assertNotIn((2, 2), [(n.node_id.column_x, n.node_id.column_z) for n in candidate.path])
                self.assertGreater(candidate.total_cost_ticks, baseline.total_cost_ticks)
                self.assertAlmostEqual(candidate.selection_score, candidate.total_cost_ticks)
                self.assertLess(candidate.selection_score,
                                rescore_surface_candidate(baseline, grid).selection_score)

    def test_zero_cost_preserves_route_time_and_score(self):
        for materialized in (False, True):
            for resources in (ResourceState(), ResourceState((('test', 1.),))):
                with self.subTest(materialized=materialized, resources=resources):
                    request = replace(self.request, initial_resources=resources)
                    baseline = self.plan(request, materialized)
                    candidate = self.plan(replace(request, route_costs=costs()), materialized)
                    self.assertEqual(candidate.path, baseline.path)
                    self.assertEqual(candidate.segments, baseline.segments)
                    self.assertEqual(candidate.total_cost_ticks, baseline.total_cost_ticks)
                    self.assertEqual(candidate.total_cost_seconds, baseline.total_cost_seconds)
                    self.assertEqual(candidate.selection_score, baseline.selection_score)

    def test_uncomputed_cells_make_search_prefer_a_computed_detour(self):
        for status in (1, 2, 3):
            grid = costs()
            statuses = bytearray(grid.statuses)
            statuses[2*5+2] = status
            grid = replace(grid, statuses=bytes(statuses))
            for materialized in (False, True):
                with self.subTest(status=status, materialized=materialized):
                    candidate = self.plan(replace(self.request, route_costs=grid), materialized)
                    self.assertIs(candidate.status, SurfacePlanningStatus.COMPLETE)
                    self.assertNotIn((2, 2), [(n.node_id.column_x, n.node_id.column_z)
                                             for n in candidate.path])

    def test_uniform_cost_does_not_become_time(self):
        baseline = self.plan(self.request)
        candidate = self.plan(replace(self.request, route_costs=costs(100)))
        self.assertEqual(candidate.total_cost_seconds, baseline.total_cost_seconds)
        self.assertEqual(candidate.total_cost_ticks, baseline.total_cost_ticks)
        self.assertGreater(candidate.selection_score, candidate.total_cost_ticks)

    def test_continuous_ground_proof_and_descent_keep_physical_ticks(self):
        from tests.motion_nav.test_continuous_height_planning import (
            ContinuousHeightPlanningTests,
        )
        from tests.motion_nav import test_continuous_height_planning as fixture_module
        from unittest.mock import patch
        # Reuse the existing real planner fixture, observing its request so
        # both baseline and costed runs go through proof and descent promotion.
        original = fixture_module.plan_known_surface_snapshot
        observed = []
        def compare(snapshot, ground, actions, request, **kwargs):
            baseline = original(snapshot, ground, actions, request, **kwargs)
            grid = costs(100, coverage=(-10, 10, -2, 80, -10, 20))
            candidate = original(snapshot, ground, actions, replace(request, route_costs=grid), **kwargs)
            self.assertIs(candidate.status, SurfacePlanningStatus.COMPLETE)
            self.assertEqual(candidate.total_cost_ticks, baseline.total_cost_ticks)
            self.assertEqual(candidate.total_cost_seconds, baseline.total_cost_seconds)
            self.assertEqual(candidate.ground_traversal_plans, baseline.ground_traversal_plans)
            self.assertGreater(candidate.selection_score, candidate.total_cost_ticks)
            observed.append(candidate)
            return baseline
        with patch.object(fixture_module, 'plan_known_surface_snapshot', side_effect=compare):
            ContinuousHeightPlanningTests().test_snapshot_planner_admits_low_height_walk_without_a_traversal_plan()
            ContinuousHeightPlanningTests().test_consecutive_one_block_descents_share_one_ground_traversal_proof()
            ContinuousHeightPlanningTests().test_mixed_rise_and_drop_route_keeps_its_ground_proof()
        self.assertGreaterEqual(len(observed), 2)
        self.assertTrue(any(candidate.ground_traversal_plans for candidate in observed))

    def test_sprint_annotation_reads_duration_not_selection_score(self):
        from tests.motion_nav import test_d147_sprint_annotation as sprint_fixture
        from mc2p.motion_nav.flat_sprint import annotate_sprint_candidate
        sprint_fixture.SprintAnnotationTests.setUpClass()
        fixture = sprint_fixture.SprintAnnotationTests
        grid = costs(100, coverage=(0, 12, 1, 1, 0, 2))
        baseline = annotate_sprint_candidate(fixture.candidate, fixture.request,
                                             fixture.frame, fixture.profiles.ground_modes)
        costed = rescore_surface_candidate(fixture.candidate, grid)
        actual = annotate_sprint_candidate(costed, replace(fixture.request, route_costs=grid),
                                           fixture.frame, fixture.profiles.ground_modes)
        actual = rescore_surface_candidate(actual, grid)
        self.assertEqual(actual.segments, baseline.segments)
        self.assertEqual(actual.total_cost_seconds, baseline.total_cost_seconds)
        self.assertEqual(actual.total_cost_ticks, baseline.total_cost_ticks)
        self.assertLess(actual.total_cost_ticks, fixture.candidate.total_cost_ticks)
        self.assertGreater(actual.selection_score, actual.total_cost_ticks)

    def test_negative_planning_results_keep_snapshot_basis(self):
        from mc2p.motion_nav.support_surfaces import SurfaceNodeId
        for request in (
            replace(self.request, maximum_expansions=1),
            replace(self.request, goal=SurfaceNodeId(100, 100, 1, 0)),
            replace(self.request, world_session='other-world'),
        ):
            candidate = self.plan(replace(request, route_costs=costs(version=6)))
            self.assertIsNot(candidate.status, SurfacePlanningStatus.COMPLETE)
            self.assertEqual((candidate.cost_snapshot_id, candidate.cost_snapshot_version), ('test-costs', 6))
            self.assertIsNone(candidate.selection_score)

    def test_spawn_success_exception_and_death_carry_cost_version(self):
        with PlannerWorker() as worker:
            for fail in (False, True):
                request = replace(self.request, request_id=f'spawn-{fail}', route_costs=costs(version=7))
                # Inject corrupt producer data to exercise the real child exception path.
                ground = ordinary_profile()
                if fail:
                    object.__setattr__(ground, 'maximum_speed_blocks_per_second', 0.)
                worker.submit_surface_snapshot(self.snapshot, ground, ActionProfiles({}), request)
                result = None
                deadline = time.monotonic()+10
                while result is None and time.monotonic() < deadline:
                    result = worker.poll_latest()
                    time.sleep(.002)
                self.assertIsNotNone(result)
                self.assertEqual((result.cost_snapshot_id, result.cost_snapshot_version), ('test-costs', 7))
                self.assertEqual(result.status, SurfacePlanningStatus.INTERNAL_ERROR if fail else SurfacePlanningStatus.COMPLETE)
            worker.submit_surface_snapshot(self.snapshot, ordinary_profile(), ActionProfiles({}), request)
            worker.terminate()
            worker.join(2)
            result = worker.poll_latest()
            self.assertEqual((result.cost_snapshot_id, result.cost_snapshot_version), ('test-costs', 7))


if __name__ == '__main__':
    unittest.main()
