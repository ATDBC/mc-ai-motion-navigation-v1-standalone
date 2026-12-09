"""Moving references remain request-local across all admitted route sources."""
from dataclasses import fields, replace
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from mc2p.contracts.action_v1 import MovementV1
from mc2p.contracts.common import ContractViolation
from mc2p.motion_nav.action_route_executor import (
    ActionRouteExecutor, GoalMotionActionRouteDecision, ActionRouteState,
)
from mc2p.motion_nav.fixed_route import RoutePoint
from mc2p.motion_nav.goal_motion import GoalMotion, GoalMotionRefreshStatus
from mc2p.motion_nav.goal_planning_policy import GoalPlanningPolicy
from mc2p.motion_nav.goal_reach_policy import GoalReachPolicy
from mc2p.motion_nav.known_map_planner import SurfacePlanningRequest
from mc2p.motion_nav.navigation_session import NavigationSession
from mc2p.motion_nav.online_motion import InputApplicationLedger
from mc2p.motion_nav.retry_ledger import TaskDemandState
from mc2p.motion_nav.support_surfaces import query_support_surfaces
from mc2p.motion_nav.world_model import BlockGeometry
from tests.motion_nav import test_navigation_session as fixtures


class GoalMotionSessionTests(unittest.TestCase):
    @staticmethod
    def motion(revision=1, tick=1, reference_z=2.5):
        return GoalMotion((.5, 1., reference_z), (0., 0., .1), tick, revision)

    def session(self, *, motion=True, policy=GoalPlanningPolicy.PROVED_LOCAL_DIRECT_THEN_BACKGROUND):
        world = fixtures._known_world({
            (x, 0, z): BlockGeometry.full_cube("minecraft:stone")
            for x in range(-1, 2) for z in range(-1, 14)
        })
        frame = fixtures.frame(world, 1, (.5, 1., .5))
        planner = fixtures._InlinePlanner()
        session = NavigationSession("t256-motion", fixtures.NavigationSessionTests().profiles(),
            planner_worker=planner, clock_ns=lambda: 1_000_000_000)
        self.addCleanup(session.close_resources_only)
        session.bind_source(fixtures._source())
        session.start_goal("goal", 1, fixtures._goal((.5, 1., 5.5)), frame,
            reach_policy=GoalReachPolicy.KEEP_ACTIVE_ON_REACH, planning_policy=policy,
            motion=self.motion() if motion else None)
        return session, frame, planner

    def activate(self, session, frame):
        ledger = InputApplicationLedger()
        for _ in range(12):
            session.propose(frame, None, 2_000_000_000, input_ledger=ledger)
            if session._supervisor.route is not None:
                return session._supervisor.route
        self.fail(session.report.reason)

    def test_motion_is_owned_by_ledger_and_not_serialized_to_planner(self):
        session, _, _ = self.session()
        self.assertEqual(session._goal_requests.goal_motion, self.motion())
        self.assertNotIn("goal_motion", {f.name for f in fields(SurfacePlanningRequest)})
        self.assertNotIn("motion", {f.name for f in fields(SurfacePlanningRequest)})
        self.assertFalse(hasattr(session._request.goal_state, "motion"))

    def test_a_ground_direct_executor_and_controller_receive_motion(self):
        session, frame, _ = self.session()
        control = self.activate(session, frame)
        self.assertEqual(control.executor.goal_motion, self.motion())
        self.assertEqual(control.executor._controller.goal_motion, self.motion())
        profile = control.executor._controller.mode_profile
        self.assertTrue(profile is None or not profile.request_sprint)

    def test_coverage_is_the_current_tracking_controller_route(self):
        session, frame, _ = self.session()
        control = self.activate(session, frame)
        fixed = control.route.action_route.actions[-1].fixed_route
        self.assertIs(control.executor.goal_motion_fixed_route, fixed)
        self.assertEqual(session.goal_motion_route_status(), (1, fixed, False))
        control.executor.update_goal_motion(None)
        self.assertIsNone(control.executor.goal_motion_fixed_route)
        self.assertEqual(session.goal_motion_route_status(), (1, None, False))

    def test_coverage_waits_until_the_final_walk_controller_is_active(self):
        session, frame, _ = self.session()
        control = self.activate(session, frame)
        action = control.route.action_route.actions[0]
        midpoint = RoutePoint(.5, 1., 3.)
        first = replace(action, transition=None, fixed_route=replace(action.fixed_route,
            points=(action.fixed_route.points[0], midpoint), execution_contract=None))
        final = replace(action, transition=None, fixed_route=replace(action.fixed_route,
            points=(midpoint, action.fixed_route.points[-1])))
        route = replace(control.route.action_route, actions=(first, final))
        executor = ActionRouteExecutor(control.executor.ground_profile,
            control.executor.action_profiles, control.executor.ground_modes,
            goal_motion=self.motion())
        executor.start(route, frame)
        session._supervisor._route = replace(control, executor=executor, tracker=None, coordinator=None,
            route=replace(control.route, action_route=route, validation_plan=None))
        self.assertIsNone(executor._controller.goal_motion)
        self.assertEqual(session.goal_motion_route_status(), (1, None, False))
        at_boundary = replace(frame, body=replace(frame.body,
            sequence_id=2, movement_tick_id=2, position=(.5, 1., 3.)))
        executor.decide(at_boundary)
        self.assertEqual(executor.action_index, 1)
        self.assertIs(executor.goal_motion_fixed_route, final.fixed_route)
        self.assertEqual(session.goal_motion_route_status(), (1, final.fixed_route, False))

    def test_no_controller_has_no_tracking_coverage(self):
        session, _, _ = self.session()
        self.assertIsNone(session._executor)
        self.assertIsNone(session.goal_motion_route_status()[1])
        executor = ActionRouteExecutor(session.profiles.ground, session.profiles.action_profiles)
        self.assertIsNone(executor.goal_motion_fixed_route)

    def test_c_background_executor_and_final_controller_receive_motion(self):
        session, frame, _ = self.session(policy=GoalPlanningPolicy.BACKGROUND_PLANNER)
        control = self.activate(session, frame)
        self.assertEqual(control.executor.goal_motion, self.motion())
        self.assertEqual(control.executor._controller.goal_motion, self.motion())

    def test_d_final_prefix_executor_receives_motion(self):
        session, frame, _ = self.session()
        session._admitter.rolling_ground = True
        surface = query_support_surfaces(frame.world, 0, 5, 1., 1.).surfaces[0]
        with patch.object(session, "ground_direction_candidate", return_value=(surface, (.5, 1., 5.5), ())), \
                patch.object(session._admitter, "admit_ground_direct",
                    wraps=session._admitter.admit_ground_direct) as admit:
            session._advance_ground_prefix(frame, None, InputApplicationLedger(), required=True)
        control = session._supervisor.route
        self.assertIsNotNone(control)
        self.assertEqual(control.executor.goal_motion, self.motion())
        self.assertEqual(control.executor._controller.goal_motion, self.motion())
        self.assertFalse(admit.call_args.kwargs["allow_sprint"])

    def test_d_intermediate_prefix_executor_has_no_motion(self):
        session, frame, _ = self.session()
        session._admitter.rolling_ground = True
        surface = query_support_surfaces(frame.world, 0, 3, 1., 1.).surfaces[0]
        with patch.object(session, "ground_direction_candidate", return_value=(surface, (.5, 1., 3.5), ())), \
                patch.object(session._admitter, "admit_ground_direct",
                    wraps=session._admitter.admit_ground_direct) as admit:
            session._advance_ground_prefix(frame, None, InputApplicationLedger(), required=True)
        control = session._supervisor.route
        self.assertIsNotNone(control)
        self.assertIsNone(control.executor.goal_motion)
        self.assertIsNone(control.executor._controller.goal_motion)
        self.assertIsNone(session.goal_motion_route_status()[1])
        self.assertNotIn("allow_sprint", admit.call_args.kwargs)

    def test_rolling_refinement_executor_inherits_motion(self):
        session, frame, planner = self.session(policy=GoalPlanningPolicy.BACKGROUND_PLANNER)
        candidates = []
        original = planner.poll_latest
        def poll():
            value = original()
            if value is not None:
                candidates.append(value)
            return value
        with patch.object(planner, "poll_latest", poll):
            incumbent = self.activate(session, frame)
        self.assertTrue(candidates)
        supervisor = session._supervisor
        incumbent = replace(incumbent, refinement=SimpleNamespace(ready=candidates[-1],
            next_cursor=0, can_offer=lambda *_: True, retire=Mock()))
        supervisor._route = incumbent
        supervisor._rolling_guard = None
        supervisor._refinement_admitter = session._admitter
        with patch.object(incumbent.executor, "remaining_ground_length", return_value=100.), \
                patch.object(supervisor, "offer_route", return_value=True) as offer:
            supervisor._offer_rolling_refinement(frame, InputApplicationLedger(), None,
                session.current_computation_scope)
        self.assertTrue(offer.called)
        successor = offer.call_args.args[0]
        self.assertEqual(successor.executor.goal_motion, self.motion())
        self.assertEqual(successor.executor._controller.goal_motion, self.motion())

    def test_refresh_updates_existing_executor_without_replanning_or_route_change(self):
        session, frame, planner = self.session()
        control = self.activate(session, frame)
        request = session._request
        route = control.route
        refreshed = self.motion(tick=2, reference_z=2.6)
        with patch.object(session, "_replace_request", side_effect=AssertionError("replan")):
            self.assertIs(session.update_goal_motion(refreshed), GoalMotionRefreshStatus.APPLIED)
        self.assertIs(session._request, request)
        self.assertIs(control.route, route)
        self.assertEqual(control.executor.goal_motion, refreshed)
        self.assertEqual(control.executor._controller.goal_motion, refreshed)
        self.assertEqual(session._goal_requests.goal_motion_refresh_count, 1)

    def test_stale_revision_refresh_is_ignored_and_counted(self):
        session, frame, _ = self.session()
        control = self.activate(session, frame)
        self.assertIs(session.update_goal_motion(self.motion(2)),
            GoalMotionRefreshStatus.IGNORED_STALE_REVISION)
        self.assertEqual(control.executor.goal_motion, self.motion())
        self.assertEqual(session._goal_requests.goal_motion_ignored_refresh_count, 1)

    def test_expired_refresh_is_latched_even_after_executor_release(self):
        session, frame, _ = self.session()
        self.activate(session, frame)
        expired_frame = replace(frame, body=replace(frame.body, movement_tick_id=12))
        session._frame = expired_frame
        self.assertIs(session.update_goal_motion(self.motion(tick=12)), GoalMotionRefreshStatus.EXPIRED)
        session._supervisor._route = None
        session._supervisor._pending_route = None
        self.assertIs(session.update_goal_motion(self.motion(tick=13)), GoalMotionRefreshStatus.EXPIRED)
        self.assertEqual(session._goal_requests.goal_motion_expired_refresh_count, 2)
        self.assertEqual(session._goal_requests.goal_motion, self.motion())

    def test_new_revision_resets_expired_latch(self):
        session, frame, _ = self.session()
        session._goal_requests.goal_motion_expired = True
        session.update_goal("goal", 2, fixtures._goal((.5, 1., 6.5)), motion=self.motion(2, 2))
        self.assertFalse(session._goal_requests.goal_motion_expired)
        self.assertIs(session.update_goal_motion(self.motion(2, 2)), GoalMotionRefreshStatus.APPLIED)

    def test_new_revision_refreshes_old_tracking_executor_without_changing_route(self):
        session, frame, _ = self.session()
        incumbent = self.activate(session, frame)
        old_route = incumbent.route
        session.update_goal("goal", 2, fixtures._goal((.5, 1., 6.5)), motion=self.motion(2, 2))
        refreshed = self.motion(2, 3, 2.8)
        self.assertIs(session.update_goal_motion(refreshed), GoalMotionRefreshStatus.APPLIED)
        self.assertIs(incumbent.route, old_route)
        self.assertEqual(incumbent.executor.goal_motion, refreshed)
        session.update_goal("goal", 3, fixtures._goal((.5, 1., 6.5)))
        self.assertIsNone(incumbent.executor.goal_motion)

    def test_only_neutral_not_behind_or_waiting_is_stable_progress(self):
        session, frame, _ = self.session()
        control = self.activate(session, frame)
        decision = GoalMotionActionRouteDecision(ActionRouteState.RUNNING, MovementV1(), None, 1, 0,
            "goal_motion_neutral", (), 0, goal_motion_neutral=True,
            goal_motion_error_blocks=.1)
        session._last_decision = decision
        self.assertIs(session._task_demand_state(frame, None, None), TaskDemandState.STABLE_SATISFIED)
        for changed in (replace(decision, goal_motion_error_blocks=.3),
                        replace(decision, goal_motion_endpoint_wait=True),
                        replace(decision, movement=MovementV1(forward=1))):
            session._last_decision = changed
            self.assertIs(session._task_demand_state(frame, None, None), TaskDemandState.UNMET)

    def test_static_goal_preserves_original_executor_and_satisfaction_rules(self):
        session, frame, _ = self.session(motion=False)
        control = self.activate(session, frame)
        self.assertIsNone(control.executor.goal_motion)
        self.assertIsNone(control.executor._controller.goal_motion)
        at_goal = replace(frame, body=replace(frame.body, position=(.5, 1., 5.5)))
        self.assertTrue(session._settle_satisfied_goal(at_goal))

    def test_motion_inside_static_completion_region_has_no_extra_progress_exemption(self):
        session, frame, _ = self.session()
        self.activate(session, frame)
        at_goal = replace(frame, body=replace(frame.body, position=(.5, 1., 5.5)))
        decision = GoalMotionActionRouteDecision(ActionRouteState.RUNNING, MovementV1(), None, 1, 0,
            "goal_motion_neutral", (), 0, goal_motion_neutral=False,
            goal_motion_error_blocks=.8)
        for changed in (decision, replace(decision, goal_motion_endpoint_wait=True)):
            session._last_decision = changed
            self.assertIs(session._task_demand_state(at_goal, None, None), TaskDemandState.UNMET)
        session._supervisor._route = None
        session._supervisor._pending_route = None
        self.assertIs(session._task_demand_state(at_goal, None, None), TaskDemandState.UNMET)

    def test_submission_motion_revision_must_match_goal_revision(self):
        session, _, _ = self.session()
        with self.assertRaises(ContractViolation):
            session.update_goal("goal", 2, fixtures._goal((.5, 1., 6.5)), motion=self.motion(3))


if __name__ == "__main__":
    unittest.main()
