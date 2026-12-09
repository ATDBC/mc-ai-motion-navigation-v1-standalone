"""Recipe preparation and result evidence survive the planner boundary."""
from dataclasses import FrozenInstanceError, dataclass, replace
import math
import pickle
import time
import unittest
from unittest.mock import patch

from mc2p.contracts.common import ContractViolation
from mc2p.motion_nav.actions.profiles import ActionProfiles
from mc2p.motion_nav.known_map_planner import (
    KnownMapBounds, KnownMapSnapshotBuilder, SurfacePlanningStatus,
    rescore_surface_candidate,
)
from mc2p.motion_nav.planner_worker import (
    PlannerWorker, _PlanningJob, _execute_job,
)
from mc2p.motion_nav.planning_coordinator import PlanningUpdateKind
from mc2p.motion_nav.route_costs import (
    RouteCostBasis, RouteCostSnapshot, candidate_costs_match,
)
from tests.motion_nav.test_b07_step_route import frame
from tests.motion_nav.test_b07_surface_planning import ordinary_profile
from tests.motion_nav import test_planning_coordinator as coordinator_fixtures
from tests.motion_nav.test_planning_coordinator import (
    _DeferredPlanner, _permit, _request, _world,
)


@dataclass(frozen=True, slots=True)
class TestRecipe:
    snapshot_id: str = "recipe-table"
    version: int = 1
    value: float = 3.0
    fail: bool = False
    wrong_basis: bool = False
    sampled_at_ns: int = 123
    geometry_coverage: tuple = (-2, 2, 1, 1, -1, 1)

    @property
    def identity(self):
        return self.snapshot_id, self.version

    def build(self, world_view):
        if self.fail:
            raise ValueError("deliberate recipe failure")
        count = math.prod(self.geometry_coverage[i + 1] - self.geometry_coverage[i] + 1
                          for i in (0, 2, 4))
        basis = RouteCostBasis(self.identity, "wrong-world" if self.wrong_basis else world_view.session.value,
            world_view.geometry_revision, 7, self.sampled_at_ns,
            self.geometry_coverage, (("original-sample", 85),), ("test-model",))
        return RouteCostSnapshot(self.snapshot_id, self.version, 0, 7,
            world_view.geometry_revision, self.geometry_coverage,
            (self.value,) * count, bytes(count), basis)


class RecipeDeferredPlanner(_DeferredPlanner):
    """Run production preparation, with one controlled receipt boundary."""

    def __init__(self):
        super().__init__()
        self.requests = []

    def submit_surface_snapshot(self, snapshot, ground, profiles, request, *, ground_mode_profile=None):
        self.requests.append(request)
        candidate = _execute_job(_PlanningJob(snapshot, ground, ground_mode_profile,
            profiles, request, time.monotonic_ns()), {})
        self._candidate = replace(candidate, selection_score=0.0)
        self._defer = True
        return True


class RecipeWorkerTests(unittest.TestCase):
    def setUp(self):
        self.world = _world()
        self.request = replace(_request(self.world), maximum_planning_seconds=2.0)
        self.snapshot = KnownMapSnapshotBuilder(self.world.view(),
            KnownMapBounds(-2, 2, 1, 1, -1, 1, True)).advance(self.world.view(), 10000).snapshot

    def job(self, recipe=None, **changes):
        return _PlanningJob(self.snapshot, ordinary_profile(), None, ActionProfiles({}),
            replace(self.request, cost_recipe=recipe or TestRecipe(), **changes), time.monotonic_ns())

    def receipt(self, worker):
        end = time.monotonic() + 6.0
        while time.monotonic() < end:
            candidate = worker.poll_latest()
            if candidate is not None:
                return candidate
            time.sleep(.005)
        self.fail("spawn worker produced no receipt in six seconds")

    def test_recipe_pickle_and_request_exclusive_inputs(self):
        recipe = TestRecipe()
        self.assertEqual(pickle.loads(pickle.dumps(recipe)), recipe)
        with self.assertRaises(FrozenInstanceError):
            recipe.version = 2
        with self.assertRaises(ContractViolation):
            replace(self.request, cost_recipe=recipe, route_costs=recipe.build(self.world.view()))
        self.assertFalse(self.request.costs_enabled)
        self.assertTrue(replace(self.request, costs_enabled=True).costs_enabled)
        self.assertTrue(replace(self.request, cost_recipe=recipe).costs_enabled)

    def test_spawn_builds_table_returns_basis_and_releases_transport_slot(self):
        job = self.job()
        with PlannerWorker() as worker:
            worker.submit_surface_snapshot(job.snapshot, job.profile, job.action_profiles, job.request)
            candidate = self.receipt(worker)
            self.assertIs(candidate.status, SurfacePlanningStatus.COMPLETE)
            self.assertTrue(candidate_costs_match(candidate, job.request))
            self.assertEqual(candidate.route_costs.basis.sampled_at_ns, 123)
            self.assertEqual(candidate.route_costs.basis.source_basis, (("original-sample", 85),))
            self.assertEqual(candidate.cost_recipe_identity, TestRecipe().identity)
            self.assertEqual(candidate.cost_build_status, "complete")
            self.assertFalse(worker.outstanding_identities)
            times = candidate.cost_timings
            self.assertLessEqual(times.preparation_started_ns, times.build_started_ns)
            self.assertLessEqual(times.build_started_ns, times.build_finished_ns)
            self.assertLessEqual(times.build_finished_ns, times.search_finished_ns)

    def test_build_failure_and_no_route_keep_recipe_identity(self):
        failed_job = self.job(TestRecipe(fail=True))
        failed = _execute_job(failed_job)
        self.assertIs(failed.status, SurfacePlanningStatus.INTERNAL_ERROR)
        self.assertEqual(failed.cost_build_status, "build_failed")
        self.assertIsNone(failed.route_costs)
        self.assertTrue(candidate_costs_match(failed, failed_job.request))
        self.assertEqual(failed.reasons, ("ValueError",))
        missing_goal = replace(self.request.goal, column_x=200)
        no_route_job = self.job(goal=missing_goal)
        candidate = _execute_job(no_route_job)
        self.assertIn(candidate.status, (SurfacePlanningStatus.NO_KNOWN_ROUTE,
            SurfacePlanningStatus.NO_ROUTE_WITHIN_COMPLETE_SCOPE))
        self.assertIsNotNone(candidate.route_costs)
        self.assertTrue(candidate_costs_match(candidate, no_route_job.request))

    def test_spawn_worker_death_reports_recipe_without_inventing_table(self):
        job = self.job()
        with PlannerWorker(debug_delay_seconds=.5) as worker:
            worker.submit_surface_snapshot(job.snapshot, job.profile, job.action_profiles, job.request)
            worker.terminate()
            worker.join(2)
            candidate = self.receipt(worker)
            self.assertEqual(candidate.reasons, ("planner_worker_died",))
            self.assertEqual(candidate.cost_build_status, "worker_died")
            self.assertIsNone(candidate.route_costs)
            self.assertTrue(candidate_costs_match(candidate, job.request))

    def test_same_node_cost_only_build_is_not_skipped(self):
        job = self.job(goal=self.request.start, build_costs_only=True)
        candidate = _execute_job(job)
        self.assertIs(candidate.status, SurfacePlanningStatus.COSTS_READY)
        self.assertEqual(candidate.path, ())
        self.assertIsNone(candidate.total_cost_ticks)
        self.assertTrue(candidate_costs_match(candidate, job.request))

    def test_enabled_but_missing_table_does_not_run_ordinary_search(self):
        job = self.job()
        request = replace(self.request, costs_enabled=True)
        candidate = _execute_job(replace(job, request=request))
        self.assertIs(candidate.status, SurfacePlanningStatus.UNSUPPORTED)
        self.assertEqual(candidate.reasons, ("route_costs_not_ready",))
        self.assertEqual(candidate.path, ())

    def test_invalid_build_basis_returns_a_matchable_build_failure(self):
        job = self.job(TestRecipe(wrong_basis=True))
        result = _execute_job(job)
        self.assertIs(result.status, SurfacePlanningStatus.INTERNAL_ERROR)
        self.assertEqual(result.cost_build_status, "build_failed")
        self.assertIsNone(result.route_costs)
        self.assertTrue(candidate_costs_match(result, job.request))

    def test_reference_search_does_not_ignore_an_unbuilt_recipe(self):
        from mc2p.motion_nav.known_map_planner import astar_surface_plan, build_surface_graph
        graph = build_surface_graph(self.world.view(), self.snapshot.bounds,
                                    ordinary_profile(), ActionProfiles({}))
        with self.assertRaises(ContractViolation):
            astar_surface_plan(graph, self.job().request)

    def test_queue_and_build_time_reduce_the_original_deadline(self):
        job = self.job(preparation_started_ns=100, maximum_planning_seconds=.1)
        with patch("mc2p.motion_nav.planner_worker.time.monotonic_ns", return_value=200_000_100):
            expired = _execute_job(job)
        self.assertIs(expired.status, SurfacePlanningStatus.TIMEOUT)
        self.assertEqual(expired.cost_build_status, "deadline_exceeded")
        self.assertTrue(candidate_costs_match(expired, job.request))
        with patch("mc2p.motion_nav.planner_worker.time.monotonic_ns",
                   side_effect=[100, 200_000_100, 200_000_200]):
            build_expired = _execute_job(job)
        self.assertIs(build_expired.status, SurfacePlanningStatus.TIMEOUT)
        self.assertEqual(build_expired.cost_build_status, "complete")
        self.assertIsNotNone(build_expired.route_costs)
        self.assertTrue(candidate_costs_match(build_expired, job.request))

    def test_search_completion_after_original_deadline_keeps_table_but_times_out(self):
        job = self.job(preparation_started_ns=100, maximum_planning_seconds=.1)
        result = _execute_job(self.job())
        with patch("mc2p.motion_nav.planner_worker.plan_known_surface_snapshot", return_value=result), \
             patch("mc2p.motion_nav.planner_worker.time.monotonic_ns",
                   side_effect=[100, 10_000_100, 110_000_100]):
            expired = _execute_job(job)
        self.assertIs(expired.status, SurfacePlanningStatus.TIMEOUT)
        self.assertEqual(expired.cost_build_status, "complete")
        self.assertIsNotNone(expired.route_costs)
        self.assertTrue(candidate_costs_match(expired, job.request))

    def test_result_rejects_wrong_recipe_or_construction_basis(self):
        job = self.job()
        candidate = _execute_job(job)
        self.assertTrue(candidate_costs_match(candidate, job.request))
        for changes in ({"cost_recipe_identity": ("other", 1)},
                        {"cost_snapshot_version": 4},
                        {"route_costs": replace(candidate.route_costs,
                            basis=replace(candidate.route_costs.basis, world_session="other"))},
                        {"route_costs": replace(candidate.route_costs,
                            basis=replace(candidate.route_costs.basis, geometry_version=999))},
                        {"route_costs": replace(candidate.route_costs, geometry_version=999)},
                        {"route_costs": replace(candidate.route_costs, facts_version=999)}):
            with self.subTest(changes=changes):
                self.assertFalse(candidate_costs_match(replace(candidate, **changes), job.request))


class RecipeCoordinatorTests(unittest.TestCase):
    def setUp(self):
        self.world = _world()
        self.request = replace(_request(self.world), cost_recipe=TestRecipe())
        self.planner = RecipeDeferredPlanner()
        self.owner = coordinator_fixtures.PlanningCoordinatorTests().coordinator(
            self.planner, clock_ns=time.monotonic_ns)
        self.sequence = 0

    def begin(self, request=None):
        request = self.request if request is None else request
        self.owner.begin(request, frame(self.world, 0, (-.5, 1., .5)), permit=_permit(),
            state_anchor=None, remaining_damage_budget=request.damage_budget)

    def step(self):
        self.sequence += 1
        return self.owner.advance(frame(self.world, self.sequence, (-.5, 1., .5)),
            state_anchor=None, edge_probe=None, remaining_damage_budget=self.request.damage_budget,
            current_scope=self.owner._request_ledger.current_computation_scope)

    def ready(self):
        for _ in range(20):
            update = self.step()
            if update.kind is not PlanningUpdateKind.RUNNING:
                return update
        self.fail("coordinator produced no result within 20 observations")

    def test_geometry_prism_merges_recipe_extent_with_route_extent(self):
        recipe = replace(TestRecipe(), geometry_coverage=(-10, 12, 0, 3, -15, 14))
        bounds = self.owner._bounds(replace(self.request, cost_recipe=recipe))
        self.assertEqual((bounds.min_x, bounds.max_x, bounds.min_feet_y,
            bounds.max_feet_y, bounds.min_z, bounds.max_z), recipe.geometry_coverage)

    def test_coordinator_rescores_with_returned_table_after_transform(self):
        self.begin()
        update = self.ready()
        self.assertIs(update.kind, PlanningUpdateKind.ROUTE_READY, update.reason)
        candidate = update.candidate
        self.assertIsNotNone(candidate.route_costs)
        self.assertEqual(candidate.selection_score,
            rescore_surface_candidate(candidate, candidate.route_costs).selection_score)
        self.assertGreater(candidate.selection_score, candidate.total_cost_ticks)
        self.assertTrue(update.cost_snapshot_current)

    def test_cost_only_result_returns_no_executable_route(self):
        self.begin(replace(self.request, goal=self.request.start, build_costs_only=True))
        update = self.ready()
        self.assertIs(update.kind, PlanningUpdateKind.COSTS_READY, update.reason)
        self.assertIsNone(update.route)
        self.assertIsNotNone(update.candidate.route_costs)
        self.assertFalse(self.owner.has_owned_work)
        self.assertFalse(self.owner.request_cost_replan())

    def test_cost_only_build_failure_keeps_identity_and_retires_work(self):
        self.begin(replace(self.request, cost_recipe=TestRecipe(fail=True), build_costs_only=True))
        update = self.ready()
        self.assertIs(update.kind, PlanningUpdateKind.FAILED)
        self.assertEqual(update.candidate.cost_build_status, "build_failed")
        self.assertTrue(candidate_costs_match(update.candidate, update.request))
        self.assertFalse(self.owner.has_owned_work)

    def test_published_recipe_survives_cost_replan_and_goal_revision(self):
        self.begin()
        first = self.ready()
        self.assertIs(first.kind, PlanningUpdateKind.ROUTE_READY, first.reason)
        newer = replace(TestRecipe(), version=2, value=4.)
        self.assertTrue(self.owner.update_cost_recipe(newer))
        self.assertTrue(self.owner.request_cost_replan())
        second = self.ready()
        self.assertIs(second.kind, PlanningUpdateKind.ROUTE_READY, second.reason)
        self.assertEqual(self.planner.requests[-1].cost_recipe, newer)
        self.assertEqual(second.candidate.cost_recipe_identity, newer.identity)
        self.assertEqual(second.goal_revision, first.goal_revision)
        self.assertEqual(self.owner.local_attempt_failures, 0)

    def test_new_recipe_keeps_published_table_readable_and_request_exclusive(self):
        old = TestRecipe().build(self.world.view())
        self.owner.update_route_costs(old)
        newer = replace(TestRecipe(), version=2)
        self.owner.update_cost_recipe(newer)

        self.assertIs(self.owner.latest_route_costs, old)
        self.begin()
        self.assertIsNone(self.owner.request.route_costs)
        self.assertIs(self.owner.request.cost_recipe, newer)
        revised = replace(self.owner.request, request_id="recipe-revision", goal_revision=2)
        self.owner.revise_request(revised)
        self.assertIsNone(self.owner.request.route_costs)
        self.assertIs(self.owner.request.cost_recipe, newer)
        self.assertIs(self.owner.latest_route_costs, old)

    def test_returned_table_replaces_latest_without_becoming_request_input(self):
        self.begin()
        first = self.ready()
        old = first.candidate.route_costs
        self.assertIs(self.owner.latest_route_costs, old)
        newer = replace(TestRecipe(), version=2, sampled_at_ns=456)
        self.owner.update_cost_recipe(newer)
        self.assertIs(self.owner.latest_route_costs, old)
        self.assertTrue(self.owner.request_cost_replan())
        second = self.ready()

        self.assertIs(second.kind, PlanningUpdateKind.ROUTE_READY, second.reason)
        self.assertIs(self.owner.latest_route_costs, second.candidate.route_costs)
        self.assertEqual(self.owner.latest_route_costs.basis.sampled_at_ns, 456)
        self.assertEqual(old.basis.sampled_at_ns, 123)
        self.assertIsNone(self.planner.requests[-1].route_costs)
        self.assertIs(self.planner.requests[-1].cost_recipe, newer)

    def test_expired_table_retains_original_basis_while_new_recipe_is_pending(self):
        now = [time.monotonic_ns()]
        self.owner = coordinator_fixtures.PlanningCoordinatorTests().coordinator(
            self.planner, clock_ns=lambda: now[0])
        self.request = replace(self.request, cost_recipe=TestRecipe(sampled_at_ns=now[0]),
            goal=self.request.start, build_costs_only=True)
        self.begin()
        first = self.ready()
        self.assertIs(first.kind, PlanningUpdateKind.COSTS_READY)
        old = first.candidate.route_costs
        basis = old.basis
        self.assertIs(self.owner.latest_route_costs, old)

        now[0] += 600_000_000
        self.owner.update_cost_recipe(TestRecipe(version=2, sampled_at_ns=now[0]))
        self.assertIs(self.owner.latest_route_costs, old)
        self.assertIs(self.owner.latest_route_costs.basis, basis)
        self.assertGreater(now[0] - basis.sampled_at_ns, 500_000_000)
        self.assertEqual(basis.recipe_identity, TestRecipe().identity)

    def test_foreign_returned_table_does_not_replace_latest(self):
        old = TestRecipe().build(self.world.view())
        self.owner.update_route_costs(old)
        self.owner.update_cost_recipe(TestRecipe(version=2))
        self.begin()
        self.step()
        self.assertIsNotNone(self.planner._candidate)
        self.planner._candidate = replace(self.planner._candidate,
            cost_recipe_identity=("foreign-recipe", 2))
        update = self.step()

        self.assertIs(update.kind, PlanningUpdateKind.RUNNING)
        self.assertIs(self.owner.latest_route_costs, old)

    def test_background_cost_begin_keeps_business_request_and_handles_same_node(self):
        business = replace(self.request, goal=self.request.start)
        self.owner._request_ledger.accept(business)
        self.owner.update_cost_recipe(business.cost_recipe)
        self.assertTrue(self.owner.begin_costs_only(business,
            frame(self.world, 0, (-.5, 1., .5)), state_anchor=None,
            remaining_damage_budget=business.damage_budget))
        self.assertIs(self.owner.request, business)
        self.assertTrue(self.owner.has_cost_work)
        update = self.cost_ready()
        self.assertIs(update.kind, PlanningUpdateKind.COSTS_READY)
        self.assertTrue(update.costs_only)
        self.assertTrue(update.request.build_costs_only)
        self.assertIs(self.owner.request, business)
        self.assertIsNone(update.route)

    def cost_step(self):
        self.sequence += 1
        return self.owner.advance_costs_only(frame(self.world, self.sequence, (-.5, 1., .5)),
            state_anchor=None, edge_probe=None, remaining_damage_budget=self.request.damage_budget,
            current_scope=self.owner._request_ledger.current_computation_scope)

    def cost_ready(self):
        for _ in range(20):
            update = self.cost_step()
            self.assertTrue(update.costs_only)
            if update.kind is not PlanningUpdateKind.RUNNING:
                return update
        self.fail("background costs produced no result within 20 observations")

    def test_inflight_recipe_search_returns_only_old_producer_table_after_goal_change(self):
        self.begin()
        self.step()
        producer = self.planner.requests[-1]
        revised = replace(self.owner.request, request_id="short-replacement", goal_revision=2,
            goal=self.request.start, work_identity=None)
        self.owner._request_ledger.accept(revised)
        scope = self.owner._request_ledger.current_computation_scope
        failures = self.owner.local_attempt_failures
        update = self.cost_ready()

        self.assertIs(update.kind, PlanningUpdateKind.COSTS_READY)
        self.assertIsNone(update.route)
        self.assertEqual(update.request, producer)
        self.assertFalse(update.request.build_costs_only)
        self.assertEqual(update.goal_revision, 1)
        self.assertEqual(update.candidate.work_identity, producer.work_identity)
        self.assertIs(self.owner.request, revised)
        self.assertEqual(self.owner._request_ledger.current_computation_scope, scope)
        self.assertEqual(self.owner.local_attempt_failures, failures)
        self.assertEqual(len(self.planner.requests), 1)

    def test_inflight_recipe_search_timeout_does_not_replan_or_spend_allowance(self):
        now = [time.monotonic_ns()]
        self.owner = coordinator_fixtures.PlanningCoordinatorTests().coordinator(
            self.planner, clock_ns=lambda: now[0])
        self.begin()
        self.step()
        producer = self.planner.requests[-1]
        revised = replace(self.owner.request, request_id="replacement-after-timeout", goal_revision=2,
            work_identity=None)
        self.owner._request_ledger.accept(revised)
        scope = self.owner._request_ledger.current_computation_scope
        retry_before = repr(self.owner._retry_ledger)
        now[0] += 2_000_000_000
        expired = self.owner.expire_at_observation(
            frame(self.world, self.sequence + 1, (-.5, 1., .5)),
            remaining_damage_budget=self.request.damage_budget, table_only=True)

        self.assertIs(expired.kind, PlanningUpdateKind.FAILED)
        self.assertTrue(expired.costs_only)
        self.assertEqual(expired.request, producer)
        self.assertIs(self.owner.request, revised)
        self.assertEqual(self.owner._request_ledger.current_computation_scope, scope)
        self.assertEqual(repr(self.owner._retry_ledger), retry_before)
        self.assertEqual(self.owner.local_attempt_failures, 0)
        self.assertEqual(len(self.planner.requests), 1)

    def test_table_only_geometry_change_reports_failure_without_retry_or_new_basis(self):
        from mc2p.motion_nav.world_model import BlockGeometry, ObservationStamp

        self.begin()
        self.step()
        producer = self.planner.requests[-1]
        revised = replace(self.owner.request, request_id="new-goal-before-geometry-change",
            goal_revision=2, work_identity=None)
        self.owner._request_ledger.accept(revised)
        scope = self.owner._request_ledger.current_computation_scope
        ledger = repr(self.owner._retry_ledger)
        self.world.observe_blocks(ObservationStamp(self.world.session, 2, 2, "test-clock", 2),
            {(0, 0, 0): BlockGeometry.full_cube("minecraft:dirt")})
        update = self.cost_ready()

        self.assertIs(update.kind, PlanningUpdateKind.FAILED)
        self.assertIsNone(self.owner.latest_route_costs)
        self.assertEqual(update.request, producer)
        self.assertIs(self.owner.request, revised)
        self.assertEqual(self.owner._request_ledger.current_computation_scope, scope)
        self.assertEqual(repr(self.owner._retry_ledger), ledger)
        self.assertEqual(self.owner.local_attempt_failures, 0)

    def test_background_build_failure_keeps_business_goal_and_recovery_allowance(self):
        business = self.request
        self.owner._request_ledger.accept(business)
        self.owner.update_cost_recipe(TestRecipe(fail=True))
        self.owner.begin_costs_only(business, frame(self.world, 0, (-.5, 1., .5)),
            state_anchor=None, remaining_damage_budget=business.damage_budget)
        scope = self.owner._request_ledger.current_computation_scope
        ledger = repr(self.owner._retry_ledger)
        update = self.cost_ready()

        self.assertIs(update.kind, PlanningUpdateKind.FAILED)
        self.assertIs(self.owner.request, business)
        self.assertIsNone(self.owner.latest_route_costs)
        self.assertEqual(update.candidate.cost_build_status, "build_failed")
        self.assertEqual(self.owner._request_ledger.current_computation_scope, scope)
        self.assertEqual(repr(self.owner._retry_ledger), ledger)
        self.assertEqual(self.owner.local_attempt_failures, 0)

    def test_plain_cost_only_expiry_is_not_a_route_failure(self):
        now = [time.monotonic_ns()]
        self.owner = coordinator_fixtures.PlanningCoordinatorTests().coordinator(
            self.planner, clock_ns=lambda: now[0])
        self.begin(replace(self.request, build_costs_only=True))
        producer = self.owner.calculation_basis.request
        scope = self.owner._request_ledger.current_computation_scope
        ledger = repr(self.owner._retry_ledger)
        now[0] += 2_000_000_000
        expired = self.owner.expire_at_observation(
            frame(self.world, 1, (-.5, 1., .5)),
            remaining_damage_budget=self.request.damage_budget)

        self.assertIs(expired.kind, PlanningUpdateKind.FAILED)
        self.assertTrue(expired.costs_only)
        self.assertEqual(expired.request, producer)
        self.assertEqual(self.owner._request_ledger.current_computation_scope, scope)
        self.assertEqual(repr(self.owner._retry_ledger), ledger)
        self.assertEqual(self.owner.local_attempt_failures, 0)

    def test_plain_advance_marks_cost_only_build_failure(self):
        self.begin(replace(self.request, build_costs_only=True,
            cost_recipe=TestRecipe(fail=True)))
        producer = self.owner.calculation_basis.request
        update = self.ready()
        self.assertIs(update.kind, PlanningUpdateKind.FAILED)
        self.assertTrue(update.costs_only)
        self.assertEqual(update.request.work_identity, producer.work_identity)


if __name__ == "__main__":
    unittest.main()
