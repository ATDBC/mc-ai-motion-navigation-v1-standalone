from dataclasses import replace
import unittest

from mc2p.contracts.action_v1 import MovementV1
from mc2p.motion_nav.fixed_route import FixedRoute, FixedRouteController, FixedRouteState, RoutePoint
from mc2p.motion_nav.goal_motion import GoalMotion, GoalMotionRefreshStatus
from mc2p.motion_nav.goal_observation import ObservedGoalStatus
from mc2p.motion_nav.goal_reach_policy import GoalReachPolicy
from mc2p.motion_nav.ground_motion import PlanarBodyState
from mc2p.motion_nav.retry_ledger import TaskDemandState
from mc2p.motion_nav.world_model import BlockGeometry, ObservationStamp
from tests.motion_nav.test_fixed_route_walk import FlatFixture, profile
from tests.motion_nav.test_navigation_closed_loop import evidence
from tests.sim.monitor import InvariantMonitor


class GoalMotionTrackingTests(unittest.TestCase):
    def setUp(self):
        self.fixture = FlatFixture()

    def frame(self, tick, z=2.):
        frame = self.fixture.frame(tick, PlanarBodyState(.5, z, 0., 0., 0.))
        return replace(frame, body=replace(frame.body, movement_tick_id=tick))

    def controller(self, reference, *, endpoint=8., sample=0):
        motion = GoalMotion((.5, 1., reference), (0., 0., 0.), sample, 1)
        controller = FixedRouteController(profile(), goal_motion=motion)
        controller.start(FixedRoute('tracking', (RoutePoint(.5, 1., 0.), RoutePoint(.5, 1., endpoint))), self.frame(0))
        return controller

    def test_one_tick_score_selects_forward_and_reverse(self):
        for reference, forward in ((4., 1), (.5, -1)):
            with self.subTest(reference=reference):
                decision = self.controller(reference).decide(self.frame(1))
                self.assertEqual(decision.movement.forward, forward)
                self.assertIsNotNone(decision.goal_motion_error_blocks)

    def test_deadzone_selects_neutral_and_stable_satisfaction(self):
        decision = self.controller(2.2).decide(self.frame(1))
        self.assertEqual(decision.movement, MovementV1())
        self.assertTrue(decision.goal_motion_neutral)

    def test_neutral_when_leading_is_stably_satisfied(self):
        decision = self.controller(1.9).decide(self.frame(1))
        self.assertEqual(decision.movement, MovementV1())
        self.assertLess(decision.goal_motion_error_blocks, 0.)
        self.assertTrue(decision.goal_motion_neutral)

    def test_neutral_while_behind_keeps_stall_accounting(self):
        stamp = ObservationStamp(self.fixture.session, 1, 1, 'test-clock', 50_000_000)
        self.fixture.world.observe_blocks(stamp, {
            (x, y, 3): BlockGeometry.full_cube('minecraft:stone')
            for x in range(-2, 3) for y in (1, 2)
        })
        controller = self.controller(5.)
        saw_neutral = False
        for tick in range(1, 25):
            controller.update_goal_motion(GoalMotion((.5, 1., 5.), (0., 0., 0.), tick, 1))
            decision = controller.decide(self.frame(tick, z=2.5))
            if decision.movement == MovementV1() and decision.goal_motion_error_blocks is not None:
                saw_neutral = True
                self.assertGreater(decision.goal_motion_error_blocks, .25)
                self.assertFalse(decision.goal_motion_neutral)
            if decision.state is FixedRouteState.BLOCKED:
                break
        self.assertTrue(saw_neutral)
        self.assertIs(decision.state, FixedRouteState.BLOCKED)

    def test_endpoint_wait_does_not_succeed_or_count_stable(self):
        decision = self.controller(4., endpoint=2.).decide(self.frame(1))
        self.assertIs(decision.state, FixedRouteState.RUNNING)
        self.assertTrue(decision.goal_motion_endpoint_wait)
        self.assertEqual(decision.goal_motion_endpoint_wait_reason, 'coverage_short')
        self.assertFalse(decision.goal_motion_neutral)
        self.assertNotIn('braking', decision.reason)

    def test_pending_endpoint_wait_reason(self):
        controller = self.controller(4., endpoint=2.)
        controller.set_goal_motion_resubmit_pending(True)
        decision = controller.decide(self.frame(1))
        self.assertEqual(decision.goal_motion_endpoint_wait_reason, 'coverage_resubmit_pending')

    def test_expiry_is_after_ten_ticks_and_returns_to_original_endpoint(self):
        controller = self.controller(2., endpoint=2.)
        self.assertIs(controller.decide(self.frame(10)).state, FixedRouteState.RUNNING)
        decision = controller.decide(self.frame(11))
        self.assertTrue(decision.goal_motion_expired)
        self.assertIs(decision.state, FixedRouteState.SUCCEEDED)
        self.assertIsNone(decision.goal_motion_error_blocks)

    def test_expired_same_revision_refresh_cannot_reactivate(self):
        controller = self.controller(2., endpoint=2.)
        controller.decide(self.frame(11))
        status = controller.update_goal_motion(GoalMotion((.5, 1., 3.), (0., 0., .1), 12, 1))
        self.assertIs(status, GoalMotionRefreshStatus.EXPIRED)
        self.assertIs(controller.decide(self.frame(12)).state, FixedRouteState.SUCCEEDED)

    def test_refresh_before_expiry_updates_reference_without_new_route(self):
        controller = self.controller(2.)
        route = controller._route
        self.assertIs(controller.update_goal_motion(GoalMotion((.5, 1., 4.), (0., 0., .1), 5, 1)), GoalMotionRefreshStatus.APPLIED)
        self.assertIs(controller._route, route)
        self.assertEqual(controller.decide(self.frame(5)).movement.forward, 1)

    def test_diagnostics_distinguish_pruned_and_validated_candidates(self):
        decision = self.controller(4.).decide(self.frame(1))
        self.assertEqual(len(decision.goal_motion_candidate_scores), 9)
        validated = [row for row in decision.goal_motion_candidate_scores if row['validated']]
        self.assertEqual(decision.goal_motion_candidates_validated, len(validated))
        self.assertTrue(validated)
        for row in decision.goal_motion_candidate_scores:
            self.assertIsNotNone(row['e'])
            if not row['validated']:
                self.assertIsNone(row['safety_passed'])
                self.assertIsNone(row['score'])

    def test_tracking_endpoint_hard_boundary_rejects_forward(self):
        controller = self.controller(4., endpoint=2.)
        decision = controller.decide(self.frame(1))
        forward = next(row for row in decision.goal_motion_candidate_scores if row['movement']['forward'] == 1 and row['movement']['strafe'] == 0)
        if forward['validated']:
            self.assertFalse(forward['safety_passed'])
        self.assertLessEqual(decision.movement.forward, 0)

    def test_endpoint_wait_eventually_counts_stall(self):
        controller = self.controller(4., endpoint=2.)
        for tick in range(1, 25):
            controller.update_goal_motion(GoalMotion((.5, 1., 4.), (0., 0., 0.), tick, 1))
            decision = controller.decide(self.frame(tick))
            if decision.state is FixedRouteState.BLOCKED:
                break
        self.assertIs(decision.state, FixedRouteState.BLOCKED)

    def test_static_completion_unchanged(self):
        controller = FixedRouteController(profile())
        controller.start(FixedRoute('static', (RoutePoint(.5, 1., 0.), RoutePoint(.5, 1., 2.))), self.frame(0))
        decision = controller.decide(self.frame(1))
        self.assertIs(decision.state, FixedRouteState.SUCCEEDED)
        self.assertFalse(decision.goal_motion_candidate_scores)

    def test_endpoint_wait_at_static_goal_region_still_triggers_i4(self):
        monitor = InvariantMonitor()
        for tick in range(2, 105):
            monitor.check(evidence(
                tick=tick, reason='goal_motion_neutral',
                reach_policy=GoalReachPolicy.KEEP_ACTIVE_ON_REACH,
                observed_goal_status=ObservedGoalStatus.SATISFIED,
                task_demand_state=TaskDemandState.UNMET,
                goal_motion_active=True))
        self.assertIn('I4', {row[1] for row in monitor.violations})

    def test_verified_tracking_satisfaction_resets_i4_counters(self):
        monitor = InvariantMonitor()
        for tick in range(2, 805):
            monitor.check(evidence(
                tick=tick, reason='goal_motion_neutral',
                reach_policy=GoalReachPolicy.KEEP_ACTIVE_ON_REACH,
                observed_goal_status=ObservedGoalStatus.NOT_SATISFIED,
                task_demand_state=TaskDemandState.STABLE_SATISFIED,
                goal_motion_active=True))
        self.assertNotIn('I4', {row[1] for row in monitor.violations})


if __name__ == '__main__':
    unittest.main()
