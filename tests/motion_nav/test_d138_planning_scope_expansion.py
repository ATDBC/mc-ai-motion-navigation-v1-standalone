"""D138：小范围失败后只扩大一次，已有可行路线保持不变。"""
import unittest
from dataclasses import replace
from unittest.mock import patch

from mc2p.motion_nav.known_map_planner import (
    PlanningBlocker, PlanningBlockerKind, PlanningFrontierKind, PlanningInformationNeed,
    SurfacePlanningRequest,
    SurfacePlanningStatus, SurfaceRouteCandidate,
)
from mc2p.motion_nav.planning_coordinator import (
    PlanningAttemptPermit, PlanningAttemptPermitKind, PlanningCoordinator,
    PlanningUpdateKind,
)
from mc2p.motion_nav.retry_ledger import RetryCause
from mc2p.motion_nav.world_model import ObservationStamp
from tests.motion_nav.test_b07_step_route import frame
from tests.motion_nav import test_planning_coordinator as coordinator_fixtures
from tests.motion_nav.test_navigation_session import _InlinePlanner
from tests.sim.backend import Scene
from tests.sim.continuity_courses import all_courses, course_scene
from tests.sim.runner import Scenario, run


class _StatusPlanner(_InlinePlanner):
    def __init__(self, status):
        super().__init__()
        self.status = status
        self.candidate = None

    def _submit_result(self, snapshot, request):
        candidate_type = SurfaceRouteCandidate
        self.candidate = candidate_type(
            request.sequence, request.request_id, request.goal_id,
            request.goal_revision, request.world_session, snapshot.world.geometry_revision,
            request.start, request.goal, self.status, (), (), None, (), 0,
            work_identity=request.work_identity)
        return True

    def submit_surface_snapshot(self, snapshot, ground, action_profiles, request, **kwargs):
        return self._submit_result(snapshot, request)


    def poll_latest(self):
        candidate, self.candidate = self.candidate, None
        return candidate


def _course_scenario(name):
    course = next(course for course in all_courses() if course.name == name)
    return Scenario(name, course_scene(course), course.start, course.goal,
                    yaw_degrees=course.yaw_degrees, max_ticks=600)


def _run_with_scopes(scenario):
    scopes = []
    original_bounds = PlanningCoordinator._bounds

    def record_bounds(owner, request):
        bounds = original_bounds(owner, request)
        start_x = (request.start.column_x if type(request) is SurfacePlanningRequest
                   else request.start[0])
        goal_x = (request.goal.column_x if type(request) is SurfacePlanningRequest
                  else request.goal[0])
        scopes.append((min(start_x, goal_x) - bounds.min_x, bounds))
        return bounds

    with patch.object(PlanningCoordinator, "_bounds", record_bounds):
        result = run(scenario)
    print(f"{scenario.name}: outcome={result.outcome}, reason={result.reason}, "
          f"ticks={result.ticks}, margins={[margin for margin, _ in scopes]}", flush=True)
    return result, scopes


class D138PlanningScopeExpansionTests(unittest.TestCase):
    def _begin_status_case(self, status, planner=None):
        world = coordinator_fixtures._world()
        world.confirm_air(ObservationStamp(world.session, 2, 2, "test-clock", 2), tuple(
            (x, y, z) for x in range(-10, 11) for y in range(-8, 11)
            for z in range(-9, 10) if (x, y, z) not in {
                (-1, 0, 0), (0, 0, 0), (1, 0, 0)}))
        request = coordinator_fixtures._request(world)
        owner = coordinator_fixtures.PlanningCoordinatorTests().coordinator(
            planner or _StatusPlanner(status))
        current = frame(world, 0, (-.5, 1., .5))
        owner.begin(request, current, permit=coordinator_fixtures._permit(), state_anchor=None,
                    remaining_damage_budget=self._damage_budget())
        return owner, current

    @staticmethod
    def _damage_budget():
        from mc2p.motion_nav.motion_risk import TaskDamageBudget
        return TaskDamageBudget()

    def _advance(self, owner, current):
        return owner.advance(current, state_anchor=None, edge_probe=None,
                             remaining_damage_budget=self._damage_budget(),
                             current_scope=owner._request_ledger.current_computation_scope)

    def test_both_status_enums_expand_once_then_keep_original_failure_reason(self):
        for enum in (SurfacePlanningStatus,):
            for status in (enum.NO_KNOWN_ROUTE, enum.NO_ROUTE_WITHIN_COMPLETE_SCOPE,
                           enum.UNSUPPORTED):
                with self.subTest(status=status, enum=enum):
                    owner, current = self._begin_status_case(status)
                    update = self._advance(owner, current)
                    self.assertIs(update.kind, PlanningUpdateKind.RUNNING)
                    self.assertEqual(owner.local_attempt_failures, 1)
                    bounds = owner.calculation_basis.bounds
                    self.assertEqual((bounds.min_x, bounds.max_x,
                                      bounds.min_feet_y, bounds.max_feet_y),
                                     (-9, 9, -3, 5))
                    update = self._advance(owner, current)
                    self.assertIs(update.kind, PlanningUpdateKind.FAILED)
                    reason = (status.value if status is enum.NO_ROUTE_WITHIN_COMPLETE_SCOPE
                              else f"planning_{status.value}")
                    self.assertEqual(update.failure.reason, reason)
                    self.assertEqual(owner.local_attempt_failures, 1)

    def test_dependency_retry_keeps_scope_and_new_goal_revision_resets_it(self):
        owner, current = self._begin_status_case(SurfacePlanningStatus.UNSUPPORTED)
        self._advance(owner, current)
        expanded = owner.calculation_basis.bounds
        owner._retry_or_fail(current, RetryCause.DEPENDENCY,
                             "route_dependencies_changed", self._damage_budget())
        self.assertEqual(owner.calculation_basis.bounds, expanded)
        request = replace(owner.request, goal_revision=2, request_id="new-goal-revision")
        owner.revise_request(request)
        owner.begin(request, current,
                    permit=PlanningAttemptPermit("revision-2", owner.task_id, 2,
                                                 "goal-2", PlanningAttemptPermitKind.TASK_UPDATE),
                    state_anchor=None, remaining_damage_budget=self._damage_budget())
        bounds = owner.calculation_basis.bounds
        self.assertEqual((bounds.min_x, bounds.max_x,
                          bounds.min_feet_y, bounds.max_feet_y), (-2, 2, 1, 1))

    def test_expanded_information_need_enters_the_same_wait_as_first_scope(self):
        class InformationPlanner(_StatusPlanner):
            def __init__(self, status, information_on_submit):
                super().__init__(status)
                self.submissions = 0
                self.information_on_submit = information_on_submit

            def _submit_result(self, snapshot, request):
                accepted = super()._submit_result(snapshot, request)
                self.submissions += 1
                if self.submissions == self.information_on_submit:
                    blocker = PlanningBlocker(
                        (5, 1, 0), PlanningBlockerKind.CLEARANCE,
                        "test-unknown", PlanningFrontierKind.SEARCH_EDGE, "test-frontier")
                    need = PlanningInformationNeed(
                        request.world_session, snapshot.snapshot_id, request.request_id,
                        request.goal_id, request.goal_revision, request.sequence,
                        (blocker,), False)
                    self.candidate = replace(self.candidate,
                        status=(SurfacePlanningStatus.SCOPE_TOO_SMALL
                                if self.status is SurfacePlanningStatus.SCOPE_TOO_SMALL else
                                SurfacePlanningStatus.NO_KNOWN_ROUTE), information_need=need)
                return accepted

        for status in (SurfacePlanningStatus.NO_KNOWN_ROUTE,
                       SurfacePlanningStatus.NO_ROUTE_WITHIN_COMPLETE_SCOPE,
                       SurfacePlanningStatus.UNSUPPORTED,
                       SurfacePlanningStatus.SCOPE_TOO_SMALL):
            with self.subTest(status=status):
                planner = InformationPlanner(status, information_on_submit=2)
                owner, current = self._begin_status_case(status, planner)
                with patch.object(owner, "_begin_information_work",
                                  wraps=owner._begin_information_work) as information_work:
                    first = self._advance(owner, current)
                    final = self._advance(owner, current)
                    self.assertIs(first.kind, PlanningUpdateKind.RUNNING)
                    self.assertIs(final.kind, PlanningUpdateKind.NEEDS_INFORMATION)
                    self.assertEqual(final.reason, "no_known_route_requires_information")
                    self.assertEqual(planner.submissions, 2)
                    self.assertEqual(final.missing_cells, ((5, 1, 0),))
                    self.assertIsNotNone(owner.current_information_need)
                    self.assertIs(owner.current_information_update, final)
                    information_work.assert_called_once()

        # The same information result in the small scope still requests information.
        planner = InformationPlanner(SurfacePlanningStatus.NO_KNOWN_ROUTE, information_on_submit=1)
        owner, current = self._begin_status_case(SurfacePlanningStatus.NO_KNOWN_ROUTE, planner)
        update = self._advance(owner, current)
        self.assertIs(update.kind, PlanningUpdateKind.NEEDS_INFORMATION)
        self.assertEqual(planner.submissions, 1)
        self.assertIsNotNone(owner.current_information_need)
        self.assertFalse(owner._planning_scope_expanded)

    def test_scope_too_small_expands_once_and_has_a_distinct_terminal_reason(self):
        owner, current = self._begin_status_case(SurfacePlanningStatus.SCOPE_TOO_SMALL)
        first = self._advance(owner, current)
        final = self._advance(owner, current)
        self.assertIs(first.kind, PlanningUpdateKind.RUNNING)
        self.assertIs(final.kind, PlanningUpdateKind.FAILED)
        self.assertEqual(final.failure.reason, "planning_scope_too_small")
        self.assertEqual(owner.local_attempt_failures, 1)
        self.assertIsNone(final.information_need)
        self.assertEqual(final.missing_cells, ())

    def test_expanded_known_failure_keeps_first_reason_except_proven_scope_result(self):
        class FinalStatusPlanner(_StatusPlanner):
            def __init__(self, first, final):
                super().__init__(first)
                self.final = final

            def _submit_result(self, snapshot, request):
                submitted = super()._submit_result(snapshot, request)
                self.status = self.final
                return submitted

        for first, final, reason in (
                (SurfacePlanningStatus.UNSUPPORTED, SurfacePlanningStatus.NO_KNOWN_ROUTE,
                 "planning_unsupported"),
                (SurfacePlanningStatus.NO_KNOWN_ROUTE, SurfacePlanningStatus.NO_ROUTE_WITHIN_COMPLETE_SCOPE,
                 "planning_no_known_route"),
                (SurfacePlanningStatus.SCOPE_TOO_SMALL, SurfacePlanningStatus.NO_ROUTE_WITHIN_COMPLETE_SCOPE,
                 "no_route_within_complete_scope"),
                (SurfacePlanningStatus.NO_KNOWN_ROUTE, SurfacePlanningStatus.SCOPE_TOO_SMALL,
                 "planning_scope_too_small")):
            with self.subTest(first=first, final=final):
                owner, current = self._begin_status_case(first, FinalStatusPlanner(first, final))
                self.assertIs(self._advance(owner, current).kind, PlanningUpdateKind.RUNNING)
                update = self._advance(owner, current)
                self.assertIs(update.kind, PlanningUpdateKind.FAILED)
                self.assertEqual(update.failure.reason, reason)
                self.assertEqual(owner.local_attempt_failures, 1)

    def test_expanded_admission_information_is_retained(self):
        from mc2p.motion_nav.route_admission import (
            AdmissionResult, AdmissionStatus, AdmissionReason,
        )

        class CompleteAfterRetry(_StatusPlanner):
            def _submit_result(self, snapshot, request):
                submitted = super()._submit_result(snapshot, request)
                self.status = SurfacePlanningStatus.COMPLETE
                return submitted

        for reason, missing, expected in (
                (AdmissionReason.LANDING_VISUAL_EVIDENCE_MISSING, ((0, 1, 0),),
                 "landing_visual_evidence_missing"),
                (AdmissionReason.GOAL_STANDING_POINT_NEEDS_INFORMATION, ((0, 1, 0),),
                 "no_known_route_requires_information"),
                (AdmissionReason.GOAL_STANDING_POINT_NEEDS_INFORMATION, (),
                 "planning_no_known_route")):
            with self.subTest(reason=reason, missing=missing):
                owner, current = self._begin_status_case(
                    SurfacePlanningStatus.NO_KNOWN_ROUTE,
                    CompleteAfterRetry(SurfacePlanningStatus.NO_KNOWN_ROUTE))
                self.assertIs(self._advance(owner, current).kind, PlanningUpdateKind.RUNNING)
                with patch.object(owner, "_candidate_capabilities_current", return_value=True), patch.object(
                        owner._admitter, "admit_current_request", return_value=AdmissionResult(
                            AdmissionStatus.NEEDS_INFORMATION, reason, missing_cells=missing)):
                    final = self._advance(owner, current)
                self.assertEqual(final.reason, expected)
                if missing:
                    self.assertIs(final.kind, PlanningUpdateKind.NEEDS_INFORMATION)
                    self.assertEqual(final.missing_cells, missing)
                    self.assertEqual(final.landing_probe_cell,
                        missing[0] if reason is AdmissionReason.LANDING_VISUAL_EVIDENCE_MISSING else None)
                    self.assertIs(owner.current_information_update, final)
                else:
                    self.assertIs(final.kind, PlanningUpdateKind.FAILED)
                    self.assertIsNone(final.information_need)

    def test_switchback_retries_with_expanded_scope(self):
        result, scopes = _run_with_scopes(_course_scenario("hill-switchback"))
        self.assertNotEqual(result.reason, "planning_no_known_route")
        self.assertEqual(scopes[0][0], 1)
        self.assertEqual(sum(margin == 8 for margin, _ in scopes), 1)

    def test_steps_up_keeps_original_scope_and_result(self):
        result, scopes = _run_with_scopes(_course_scenario("steps-up"))
        self.assertEqual((result.outcome, result.reason),
                         ("success", "goal_state_satisfied"))
        self.assertTrue(scopes)
        self.assertTrue(all(margin == 1 for margin, _ in scopes))

    def test_disconnected_supports_fail_with_same_reason_after_one_expansion(self):
        scene = Scene({(x, 63, 0): "minecraft:stone" for x in (0, 8)},
                      ((-10, 18), (52, 80), (-10, 10)))
        result, scopes = _run_with_scopes(Scenario(
            "disconnected", scene, (.5, 64., .5), (8.5, 64., .5), max_ticks=100))
        self.assertEqual((result.outcome, result.reason),
                         ("failed", "no_route_within_complete_scope"))
        self.assertEqual([margin for margin, _ in scopes], [1, 8])


if __name__ == "__main__":
    unittest.main()
