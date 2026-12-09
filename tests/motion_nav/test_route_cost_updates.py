"""Soft cost updates do not impersonate goal changes or recovery failures."""
from dataclasses import replace
import unittest

from mc2p.motion_nav.planning_coordinator import PlanningAttemptPermitKind, PlanningUpdateKind
from mc2p.motion_nav.planner_worker import PlanningSubmissionStatus
from tests.motion_nav.test_b07_step_route import frame
from tests.motion_nav import test_planning_coordinator as fixtures
from tests.motion_nav.test_planning_coordinator import _DeferredPlanner, _permit, _request, _world
from tests.motion_nav.test_route_costs import costs


class RecordingPlanner(_DeferredPlanner):
    def __init__(self):
        super().__init__()
        self.requests = []
        self.busy = False

    def submit_surface_snapshot(self, *args, **kwargs):
        if self.busy:
            return PlanningSubmissionStatus.BUSY
        self.requests.append(args[3])
        return super().submit_surface_snapshot(*args, **kwargs)


class RouteCostUpdateTests(unittest.TestCase):
    def setUp(self):
        self.world = _world()
        self.request = replace(_request(self.world), route_costs=costs(
            coverage=(-2, 2, 1, 1, -1, 1)))
        self.planner = RecordingPlanner()
        self.owner = fixtures.PlanningCoordinatorTests().coordinator(self.planner)
        self.frame = frame(self.world, 0, (-.5, 1., .5))
        self.owner.begin(self.request, self.frame, permit=_permit(), state_anchor=None,
                         remaining_damage_budget=self.request.damage_budget)

    def step(self):
        self.frame = replace(self.frame, body=replace(self.frame.body,
                             sequence_id=self.frame.body.sequence_id+1))
        return self.owner.advance(self.frame, state_anchor=None, edge_probe=None,
            remaining_damage_budget=self.request.damage_budget,
            current_scope=self.owner._request_ledger.current_computation_scope)

    def ready(self):
        for _ in range(12):
            update = self.step()
            if update.kind is not PlanningUpdateKind.RUNNING:
                self.assertIs(update.kind, PlanningUpdateKind.ROUTE_READY, update.reason)
                return update
        self.fail('no result within 12 observations')

    def test_publish_alone_and_same_version_never_search(self):
        current = self.ready()
        request = self.owner.request
        self.assertFalse(self.owner.request_cost_replan())
        updated = replace(self.request.route_costs, version=2)
        self.assertTrue(self.owner.update_route_costs(updated))
        self.assertFalse(self.owner.update_route_costs(updated))
        self.assertIs(self.step(), current)
        self.assertEqual(len(self.planner.requests), 1)
        self.assertIs(self.owner.request, request)

    def test_replan_preserves_goal_scope_recovery_allowance_and_current_route(self):
        first = self.ready()
        scope = self.owner._request_ledger.current_computation_scope
        ledger_before = repr(self.owner._retry_ledger)
        self.owner.update_route_costs(replace(self.request.route_costs, version=2))
        self.assertTrue(self.owner.request_cost_replan())
        self.assertFalse(self.owner.request_cost_replan())
        update = self.step()
        self.assertEqual(self.owner.calculation_basis.permit.kind, PlanningAttemptPermitKind.COST_UPDATE)
        self.assertEqual(self.owner.request.goal_revision, self.request.goal_revision)
        self.assertEqual(self.owner.request.sequence, self.request.sequence+1)
        self.assertEqual(self.owner._request_ledger.current_computation_scope, scope)
        self.assertEqual(self.owner.local_attempt_failures, 0)
        self.assertEqual(repr(self.owner._retry_ledger), ledger_before)
        self.assertIsNotNone(first.route)
        result = self.ready()
        self.assertEqual(result.candidate.cost_snapshot_version, 2)
        self.assertTrue(result.cost_snapshot_current)
        self.assertEqual(len(self.planner.requests), 2)

    def test_pending_updates_coalesce_and_old_result_is_returned_for_review(self):
        self.step()  # Submit v1 but defer its receipt.
        identity = self.owner.work_identity
        for version in (2, 3, 4):
            self.owner.update_route_costs(replace(self.request.route_costs, version=version))
            self.owner.request_cost_replan()
        self.assertEqual(self.owner.work_identity, identity)
        old = self.ready()
        self.assertEqual(old.candidate.cost_snapshot_version, 1)
        self.assertFalse(old.cost_snapshot_current)
        self.assertEqual(len(self.planner.requests), 1)
        self.assertEqual(old.goal_revision, self.request.goal_revision)
        fresh = self.ready()
        self.assertEqual(fresh.candidate.cost_snapshot_version, 4)
        self.assertTrue(fresh.cost_snapshot_current)
        self.assertEqual(len(self.planner.requests), 2)
        self.assertEqual(self.owner.local_attempt_failures, 0)

    def test_busy_transport_waits_without_failure_or_extra_logical_task(self):
        self.ready()
        self.owner.update_route_costs(replace(self.request.route_costs, version=2))
        self.owner.request_cost_replan()
        self.planner.busy = True
        for _ in range(3):
            update = self.step()
            self.assertIs(update.kind, PlanningUpdateKind.RUNNING)
            self.assertEqual(sum(work.active for work in self.owner._works), 1)
            self.assertEqual(self.owner.local_attempt_failures, 0)
        self.assertEqual(len(self.planner.requests), 1)
        self.planner.busy = False
        self.assertEqual(self.ready().candidate.cost_snapshot_version, 2)

    def test_returned_id_must_match_submitted_cost_basis(self):
        self.step()
        self.planner._candidate = replace(self.planner._candidate, cost_snapshot_version=9)
        update = self.step()
        self.assertIs(update.kind, PlanningUpdateKind.RUNNING)
        self.assertEqual(update.reason, 'stale_result_discarded')
        self.assertIsNone(update.route)

    def test_cost_search_failure_returns_candidate_without_recovery(self):
        from mc2p.motion_nav.known_map_planner import SurfacePlanningStatus
        first = self.ready()
        self.owner.update_route_costs(replace(self.request.route_costs, version=2))
        self.owner.request_cost_replan()
        self.step()
        self.planner._candidate = replace(self.planner._candidate,
            status=SurfacePlanningStatus.NO_ROUTE_WITHIN_COMPLETE_SCOPE,
            path=(), segments=(), ground_traversal_plans=(), planner_states=(),
            total_cost_seconds=None, total_cost_ticks=None, final_resources=None,
            selection_score=None)
        ledger_before = repr(self.owner._retry_ledger)
        update = self.step()
        self.assertIs(update.kind, PlanningUpdateKind.FAILED)
        self.assertEqual(update.candidate.cost_snapshot_version, 2)
        self.assertTrue(update.cost_snapshot_current)
        self.assertEqual(self.owner.local_attempt_failures, 0)
        self.assertEqual(repr(self.owner._retry_ledger), ledger_before)
        self.assertEqual(len(self.planner.requests), 2)
        self.assertIsNotNone(first.route)

    def test_goal_revision_search_freezes_latest_published_costs(self):
        self.step()  # The old result remains a candidate for the revised goal.
        self.owner.update_route_costs(replace(self.request.route_costs, version=2))
        revised = replace(self.owner.request, sequence=2, request_id='revised-goal',
                          goal_revision=2)
        self.owner.revise_request(revised)
        self.planner._defer = True  # Keep the older receipt in flight.
        self.assertEqual(self.owner.request.route_costs.version, 2)
        self.step()
        self.assertEqual(self.planner.requests[-1].route_costs.version, 2)

    def test_cost_timeout_does_not_consume_recovery_or_restart_search(self):
        from mc2p.motion_nav.retry_ledger import RetryCause
        self.ready()
        self.owner.update_route_costs(replace(self.request.route_costs, version=2))
        self.owner.request_cost_replan()
        self.step()
        ledger_before = repr(self.owner._retry_ledger)
        update = self.owner._retry_or_fail(self.frame, RetryCause.PLANNING,
            'planning_timeout', self.request.damage_budget)
        self.assertIs(update.kind, PlanningUpdateKind.FAILED)
        self.assertEqual(update.request.route_costs.version, 2)
        self.assertEqual(self.owner.local_attempt_failures, 0)
        self.assertEqual(repr(self.owner._retry_ledger), ledger_before)
        self.assertEqual(len(self.planner.requests), 2)

    def test_ordinary_retry_search_freezes_latest_published_costs(self):
        from mc2p.motion_nav.retry_ledger import RetryCause
        self.owner.update_route_costs(replace(self.request.route_costs, version=2))
        update = self.owner._retry_or_fail(self.frame, RetryCause.PLANNING,
            'test-transient-failure', self.request.damage_budget)
        self.assertIs(update.kind, PlanningUpdateKind.RUNNING)
        self.assertEqual(self.owner.request.route_costs.version, 2)
        self.step()
        self.assertEqual(self.planner.requests[-1].route_costs.version, 2)

    def test_later_begin_does_not_publish_the_request_snapshot(self):
        from mc2p.motion_nav.planning_coordinator import PlanningAttemptPermit
        self.ready()
        self.owner.update_route_costs(replace(self.request.route_costs, version=2))
        request = replace(self.owner.request, sequence=2, request_id='later-begin',
                          route_costs=replace(self.request.route_costs, version=3))
        self.owner.begin(request, self.frame,
            permit=PlanningAttemptPermit('later-permit', self.owner.task_id,
                request.goal_revision, 'later-goal', PlanningAttemptPermitKind.TASK_UPDATE),
            state_anchor=None, remaining_damage_budget=request.damage_budget)
        self.assertEqual(self.owner.request.route_costs.version, 2)
        self.assertEqual(request.route_costs.version, 3)
        self.assertEqual(self.ready().candidate.cost_snapshot_version, 2)

    def test_failed_older_cost_result_is_available_for_current_review(self):
        from mc2p.motion_nav.known_map_planner import SurfacePlanningStatus
        self.ready()
        self.owner.update_route_costs(replace(self.request.route_costs, version=2))
        self.owner.request_cost_replan()
        self.step()
        self.owner.update_route_costs(replace(self.request.route_costs, version=3))
        self.planner._candidate = replace(self.planner._candidate,
            status=SurfacePlanningStatus.INTERNAL_ERROR,
            path=(), segments=(), ground_traversal_plans=(), planner_states=(),
            total_cost_seconds=None, total_cost_ticks=None, final_resources=None,
            selection_score=None)
        update = self.step()
        self.assertIs(update.kind, PlanningUpdateKind.FAILED)
        self.assertEqual(update.candidate.cost_snapshot_version, 2)
        self.assertFalse(update.cost_snapshot_current)
        self.assertEqual(self.owner.local_attempt_failures, 0)

    def test_cost_search_does_not_start_information_work(self):
        from mc2p.motion_nav.known_map_planner import (
            PlanningBlocker, PlanningBlockerKind, PlanningFrontierKind,
            PlanningInformationNeed, SurfacePlanningStatus,
        )
        self.ready()
        self.owner.update_route_costs(replace(self.request.route_costs, version=2))
        self.owner.request_cost_replan()
        self.step()
        request = self.planner.requests[-1]
        need = PlanningInformationNeed(request.world_session, self.owner.snapshot.snapshot_id,
            request.request_id, request.goal_id, request.goal_revision, request.sequence,
            (PlanningBlocker((0, 2, 0), PlanningBlockerKind.CLEARANCE,
                'test-clearance', PlanningFrontierKind.SEARCH_EDGE, 'test-frontier'),), False)
        self.planner._candidate = replace(self.planner._candidate,
            status=SurfacePlanningStatus.NO_KNOWN_ROUTE, information_need=need,
            path=(), segments=(), ground_traversal_plans=(), planner_states=(),
            total_cost_seconds=None, total_cost_ticks=None, final_resources=None,
            selection_score=None)
        ledger_before = repr(self.owner._retry_ledger)
        update = self.step()
        self.assertIs(update.kind, PlanningUpdateKind.FAILED)
        self.assertEqual(update.candidate.information_need, need)
        self.assertIsNone(self.owner.current_information_need)
        self.assertEqual(repr(self.owner._retry_ledger), ledger_before)
        self.assertEqual(self.owner.local_attempt_failures, 0)

    def test_cost_search_does_not_start_bridge_work(self):
        from unittest.mock import patch
        from mc2p.motion_nav.bridge_planner import BridgePlacementPolicy
        from mc2p.motion_nav.known_map_planner import SurfacePlanningStatus
        from mc2p.motion_nav.terrain_change_planner import TerrainLedger
        self.ready()
        self.owner._bridge_policy = BridgePlacementPolicy()
        self.owner._terrain_ledger = TerrainLedger(3, 0)
        self.owner.update_route_costs(replace(self.request.route_costs, version=2))
        self.owner.request_cost_replan()
        self.step()
        self.planner._candidate = replace(self.planner._candidate,
            status=SurfacePlanningStatus.NO_ROUTE_WITHIN_COMPLETE_SCOPE,
            path=(), segments=(), ground_traversal_plans=(), planner_states=(),
            total_cost_seconds=None, total_cost_ticks=None, final_resources=None,
            selection_score=None)
        with patch('mc2p.motion_nav.planning_coordinator.plan_next_bridge_interaction',
                   return_value=None) as bridge:
            update = self.step()
        bridge.assert_not_called()
        self.assertIs(update.kind, PlanningUpdateKind.FAILED)
        self.assertEqual(update.candidate.cost_snapshot_version, 2)

    def test_cost_result_with_new_geometry_returns_candidate_without_progress_retry(self):
        from mc2p.motion_nav.known_map_planner import SurfacePlanningStatus
        from mc2p.motion_nav.world_model import ObservationStamp
        self.world = _world(unknown=frozenset({(0, 2, 1)}))
        self.request = replace(_request(self.world), route_costs=self.request.route_costs)
        self.planner = RecordingPlanner()
        self.owner = fixtures.PlanningCoordinatorTests().coordinator(self.planner)
        self.frame = frame(self.world, 0, (-.5, 1., .5))
        self.owner.begin(self.request, self.frame, permit=_permit(), state_anchor=None,
                         remaining_damage_budget=self.request.damage_budget)
        self.ready()
        self.owner.update_route_costs(replace(self.request.route_costs, version=2))
        self.owner.request_cost_replan()
        self.step()
        self.planner._candidate = replace(self.planner._candidate,
            status=SurfacePlanningStatus.NO_ROUTE_WITHIN_COMPLETE_SCOPE,
            path=(), segments=(), ground_traversal_plans=(), planner_states=(),
            total_cost_seconds=None, total_cost_ticks=None, final_resources=None,
            selection_score=None)
        self.world.confirm_air(ObservationStamp(self.world.session, 2, 2, 'test-clock', 2),
                               ((0, 2, 1),))
        self.frame = frame(self.world, self.frame.body.sequence_id + 1, (-.5, 1., .5))
        ledger_before = repr(self.owner._retry_ledger)
        update = self.step()
        self.assertIs(update.kind, PlanningUpdateKind.FAILED)
        self.assertEqual(update.reason, 'planning_world_progressed')
        self.assertEqual(update.candidate.cost_snapshot_version, 2)
        self.assertEqual(repr(self.owner._retry_ledger), ledger_before)
        self.assertEqual(self.owner.local_attempt_failures, 0)

    def test_cost_candidate_admission_needs_information_does_not_start_probe(self):
        from unittest.mock import patch
        from mc2p.motion_nav.route_admission import AdmissionReason, AdmissionResult, AdmissionStatus
        self.ready()
        self.owner.update_route_costs(replace(self.request.route_costs, version=2))
        self.owner.request_cost_replan()
        self.step()
        ledger_before = repr(self.owner._retry_ledger)
        with patch.object(self.owner._admitter, 'admit_current_request', return_value=AdmissionResult(
                AdmissionStatus.NEEDS_INFORMATION, AdmissionReason.LANDING_VISUAL_EVIDENCE_MISSING,
                missing_cells=((0, 0, 0),))):
            update = self.step()
        self.assertIs(update.kind, PlanningUpdateKind.FAILED)
        self.assertEqual(update.reason, AdmissionReason.LANDING_VISUAL_EVIDENCE_MISSING.value)
        self.assertEqual(update.candidate.cost_snapshot_version, 2)
        self.assertIsNone(self.owner.current_information_need)
        self.assertEqual(repr(self.owner._retry_ledger), ledger_before)
        self.assertEqual(self.owner.local_attempt_failures, 0)


if __name__ == '__main__':
    unittest.main()
