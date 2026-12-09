"""Moving-goal speed selection shares one reference and one safety boundary."""
from dataclasses import replace
import math
import unittest
from unittest.mock import patch

from mc2p.contracts.action_v1 import MovementV1
from mc2p.motion_nav.fixed_route import (
    FULL_RISK_TIERED_TRACKING, FixedRoute, FixedRouteConfig, FixedRouteController,
    FixedRouteState, RoutePoint,
)
from mc2p.motion_nav.goal_motion import GoalMotion, GoalMotionSprintState
from mc2p.motion_nav.ground_motion import PlanarBodyState
from mc2p.motion_nav.movement_transition import MovementMode
from tests.motion_nav import test_b08_ground_modes as b08
from tests.motion_nav.test_fixed_route_walk import FlatFixture
from tests.motion_nav import test_t256_goal_motion_session as t256
from tests.motion_nav import test_t229_sprint_lease as lease


class GoalMotionSprintTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        b08.B08GroundModeTests.setUpClass.__func__(cls)

    def setUp(self):
        self.fixture = FlatFixture()
        self.walk = self.profiles.require(MovementMode.WALK)
        self.sprint = self.profiles.require(MovementMode.SPRINT)

    def frame(self, tick=1, *, z=2., speed=0., sprinting=False, food=20, yaw=0.):
        frame = self.fixture.frame(tick, PlanarBodyState(.5, z, 0., speed, yaw))
        return replace(frame, body=replace(frame.body, movement_tick_id=tick,
            is_sprinting=sprinting, food_points=food))

    def controller(self, *, error=2., speed=5., endpoint=12., state=None, yaw=0.):
        state = state if state is not None else GoalMotionSprintState()
        motion = GoalMotion((.5, 1., 2.+error), (0., 0., speed/20), 1, 1)
        controller = FixedRouteController(self.walk.motion, mode_profile=self.walk,
            goal_motion=motion, goal_motion_sprint_state=state,
            tracking_sprint_profile=self.sprint)
        controller.start(FixedRoute('t257', (RoutePoint(.5, 1., 0.),
            RoutePoint(.5, 1., endpoint))), self.frame(0, yaw=yaw))
        return controller, state

    def test_hysteresis_strict_entry_and_exit_thresholds(self):
        state = GoalMotionSprintState()
        state.update(error=1., speed=4.25, food_points=20)
        self.assertFalse(state.available)
        state.update(error=1.01, speed=2., food_points=20)
        self.assertTrue(state.available)
        state.update(error=.5, speed=4.09, food_points=20)
        self.assertTrue(state.available)
        state.update(error=.49, speed=4.1, food_points=20)
        self.assertTrue(state.available)
        state.update(error=.49, speed=4.099999, food_points=20)
        self.assertFalse(state.available)
        state.update(error=0., speed=4.250001, food_points=20)
        self.assertTrue(state.available)

    def test_four_block_speed_noise_preserves_walk_deadzone(self):
        for speed in (3.99999999, 4.00000001, 4.09, 4.25):
            with self.subTest(speed=speed):
                controller, state = self.controller(error=0., speed=speed)
                decision = controller.decide(self.frame())
                self.assertFalse(state.available)
                self.assertEqual(decision.movement, MovementV1())

    def test_fast_deadzone_requires_availability_and_speed_strictly_over_4_1(self):
        for speed, food, forward in ((5., 9, False), (4.1, 20, False), (4.100001, 20, True)):
            with self.subTest(speed=speed, food=food):
                state = GoalMotionSprintState(available=True)
                controller, _ = self.controller(error=0., speed=speed, state=state)
                decision = controller.decide(self.frame(food=food))
                self.assertEqual(decision.movement.forward > 0, forward)

    def test_mixed_deceleration_chooses_first_passing_without_formal_resorting(self):
        _, context, _ = lease.SprintLeaseTests.context(self, speed=3.06)
        frame = context.frame
        motion = GoalMotion((.5, 64., frame.body.position[2] - .03), (0., 0., .25),
            frame.body.movement_tick_id, 1)
        controller = FixedRouteController(self.walk.motion, mode_profile=self.walk,
            entry_mode_profile=self.sprint, tracking_sprint_profile=self.sprint,
            goal_motion_sprint_state=GoalMotionSprintState(available=True), goal_motion=motion)
        controller.start(FixedRoute('first-passing', (RoutePoint(.5, 64., 0.),
            RoutePoint(.5, 64., 10.))), frame)
        calls = []
        original = controller._verify_walking_deceleration

        def rescore(*args, **kwargs):
            checked = original(*args, **kwargs)
            calls.extend(candidate.movement for candidate in checked)
            return [replace(candidate, score=candidate.score+100.) for candidate in checked]

        with patch.object(controller, '_verify_walking_deceleration', rescore):
            decision = controller.decide(frame, physics_state=context.state_anchor.physics_state)
        self.assertEqual(calls, [MovementV1(forward=1)])
        self.assertEqual(decision.movement, MovementV1(forward=1))
        self.assertEqual(decision.goal_motion_formal_rollouts, 1)

    def test_unavailable_sprint_inertia_tail_stops_after_neutral_formal_passes(self):
        for initially_available, actual_sprinting in ((False, True), (True, True), (True, False)):
            with self.subTest(initially_available=initially_available, actual_sprinting=actual_sprinting):
                _, context, _ = lease.SprintLeaseTests.context(self, speed=3.06)
                frame = replace(context.frame, body=replace(context.frame.body,
                    is_sprinting=actual_sprinting))
                physics_state = replace(context.state_anchor.physics_state, sprinting=actual_sprinting)
                state = GoalMotionSprintState(available=initially_available)
                controller = FixedRouteController(self.walk.motion, mode_profile=self.walk,
                    entry_mode_profile=self.sprint, tracking_sprint_profile=self.sprint,
                    goal_motion_sprint_state=state,
                    goal_motion=GoalMotion((.5, 64., frame.body.position[2]+.1),
                        (0., 0., .15), frame.body.movement_tick_id, 1))
                controller.start(FixedRoute('unavailable-sprint-tail', (
                    RoutePoint(.5, 64., 0.), RoutePoint(.5, 64., 10.))), frame)
                decision = controller.decide(frame, physics_state=physics_state)
                self.assertFalse(state.available)
                self.assertEqual(decision.movement, MovementV1())
                self.assertEqual(decision.goal_motion_formal_rollouts, 1)
                self.assertEqual(decision.goal_motion_candidates_validated, 1)
                self.assertEqual({row['mode'] for row in decision.goal_motion_candidate_scores}, {'walk'})
                if initially_available:
                    self.assertTrue(decision.goal_motion_sprint_changed)
                    self.assertEqual(decision.goal_motion_sprint_change_reason,
                        'tracking_error_and_speed_low')

    def test_mixed_traversal_stops_formal_verification_at_first_passing_candidate(self):
        controller, _ = self.controller()
        frame = self.frame()
        controller._prepare_goal_motion_reference(frame)
        checked = []

        def verify(frame, state, movement, *, motion_scores):
            checked.append(movement)
            controller._goal_motion_traversal_rollouts += 1
            motion_scores[movement] = 100.
            return True, (), False

        with patch.object(controller, '_traversal_movement_safety', verify):
            movement, missing, unsupported = controller._goal_motion_traversal_movement(
                frame, object(), (.5, 4.))
        self.assertEqual(checked, [MovementV1(forward=1, sprint=True)])
        self.assertEqual(movement, checked[0])
        self.assertEqual(controller._goal_motion_traversal_rollouts, 1)
        self.assertEqual(missing, ())
        self.assertFalse(unsupported)

    def test_non_deadzone_neutral_precheck_cannot_replace_the_first_passing_input(self):
        _, context, _ = lease.SprintLeaseTests.context(self, speed=3.06)
        frame = context.frame
        controller = FixedRouteController(self.walk.motion, mode_profile=self.walk,
            entry_mode_profile=self.sprint, tracking_sprint_profile=self.sprint,
            goal_motion_sprint_state=GoalMotionSprintState(available=True),
            goal_motion=GoalMotion((.5, 64., frame.body.position[2]+.6),
                (0., 0., 4.1/20), frame.body.movement_tick_id, 1))
        controller.start(FixedRoute('neutral-precheck', (RoutePoint(.5, 64., 0.),
            RoutePoint(.5, 64., 10.))), frame)
        original = controller._verify_walking_deceleration
        checked = []

        def rescore(*args, **kwargs):
            candidates = original(*args, **kwargs)
            checked.extend(candidate.movement for candidate in candidates)
            return [replace(candidate, score=0.) for candidate in candidates]

        with patch.object(controller, '_verify_walking_deceleration', rescore):
            decision = controller.decide(frame, physics_state=context.state_anchor.physics_state)
        self.assertEqual(checked, [MovementV1()])
        self.assertEqual(decision.movement, MovementV1(forward=1, sprint=True))
        self.assertEqual(decision.goal_motion_formal_rollouts, 1)

    def test_mixed_traversal_prechecks_neutral_before_formal_ranking(self):
        controller, _ = self.controller(error=0., speed=4.1,
            state=GoalMotionSprintState(available=True))
        frame = self.frame()
        controller._prepare_goal_motion_reference(frame)
        checked = []

        def verify(frame, state, movement, *, motion_scores):
            checked.append(movement)
            motion_scores[movement] = 100.
            return True, (), False

        with patch.object(controller, '_traversal_movement_safety', verify):
            movement, _, _ = controller._goal_motion_traversal_movement(frame, object(), (.5, 4.))
        self.assertEqual(checked, [MovementV1()])
        self.assertEqual(movement, MovementV1())

    def test_food_threshold_overrides_speed_and_error(self):
        for food, available in ((20, True), (10, True), (9, False)):
            with self.subTest(food=food):
                controller, state = self.controller()
                decision = controller.decide(self.frame(food=food))
                self.assertEqual(state.available, available)
                self.assertEqual(decision.movement.sprint, available)
                if not available:
                    self.assertEqual(decision.goal_motion_sprint_change_reason, 'food_below_10')

    def test_walk_and_sprint_compete_by_the_same_one_tick_error(self):
        controller, _ = self.controller(error=.05, speed=5.)
        decision = controller.decide(self.frame())
        rows = decision.goal_motion_candidate_scores
        self.assertEqual({row['mode'] for row in rows}, {'walk', 'sprint'})
        feasible = [row for row in rows if row['validated'] and row['safety_passed']]
        winner = min(feasible, key=lambda row: row['score'])
        for row in rows:
            self.assertAlmostEqual(row['lower_bound_score'],
                abs(row['e'])*2. + row['lateral_penalty'])
        self.assertAlmostEqual(decision.goal_motion_error_blocks, winner['e'])
        self.assertEqual(decision.movement.sprint, winner['mode'] == 'sprint')
        self.assertEqual(controller.mode_profile.mode.value, winner['mode'])
        self.assertIs(controller.profile, controller.mode_profile.motion)

    def test_fast_reference_does_not_release_inside_deadzone(self):
        controller, _ = self.controller(error=0., speed=5.)
        decision = controller.decide(self.frame())
        self.assertGreater(decision.movement.forward, 0)

    def test_fast_reference_allows_release_only_when_leading_beyond_deadzone(self):
        for error, neutral_allowed in ((-.25, False), (-.26, True)):
            with self.subTest(error=error):
                controller, _ = self.controller(error=error, speed=5.)
                decision = controller.decide(self.frame())
                self.assertEqual(decision.movement == MovementV1(), neutral_allowed)

    def test_walk_reference_preserves_neutral_deadzone(self):
        for speed in (0., 2., 4.):
            with self.subTest(speed=speed):
                controller, _ = self.controller(error=0., speed=speed)
                decision = controller.decide(self.frame())
                self.assertEqual(decision.movement, MovementV1())
                self.assertTrue(decision.goal_motion_neutral)

    def test_endpoint_rejection_uses_walk(self):
        controller, _ = self.controller(error=2., speed=5., endpoint=2.42)
        decision = controller.decide(self.frame())
        self.assertIs(decision.state, FixedRouteState.RUNNING)
        self.assertGreater(decision.movement.forward, 0)
        self.assertFalse(decision.movement.sprint)
        self.assertTrue(decision.goal_motion_sprint_endpoint_veto)

    def test_unaligned_sprint_uses_walk_without_ending_tracking(self):
        controller, _ = self.controller(error=2., speed=5., yaw=math.pi)
        decision = controller.decide(self.frame(yaw=math.pi))
        self.assertIs(decision.state, FixedRouteState.RUNNING)
        self.assertFalse(decision.movement.sprint)
        self.assertLess(decision.movement.forward, 0)
        self.assertNotEqual(decision.reason, 'sprint_requires_forward_alignment')

    def test_shared_availability_survives_a_new_controller(self):
        controller, state = self.controller()
        controller.decide(self.frame())
        self.assertTrue(state.available)
        successor, _ = self.controller(error=.75, speed=3.9, state=state)
        successor.decide(self.frame())
        self.assertTrue(state.available)
        successor.update_goal_motion(None)
        self.assertFalse(state.available)

    def test_nontracking_controller_creation_preserves_request_availability(self):
        state = GoalMotionSprintState()
        state.update(error=2., speed=5., food_points=20)
        FixedRouteController(self.walk.motion, mode_profile=self.walk,
            goal_motion_sprint_state=state)
        self.assertTrue(state.available)

    def test_mixed_candidates_preserve_the_unproven_corner_brake(self):
        controller = FixedRouteController(self.walk.motion,
            FixedRouteConfig(corner_speed_blocks_per_second=1.2), mode_profile=self.walk,
            tracking_sprint_profile=self.sprint, goal_motion_sprint_state=GoalMotionSprintState(),
            goal_motion=GoalMotion((.5, 1., 4.), (0., 0., .25), 1, 1))
        controller.start(FixedRoute('tracking-corner', (
            RoutePoint(.5, 1., .5), RoutePoint(.5, 1., 2.5), RoutePoint(6.5, 1., 2.5)),
            risk_tiered_tracking=FULL_RISK_TIERED_TRACKING), self.frame(0, z=1.6, speed=2.))
        original = controller._evaluate_candidate

        def unproven(*args, **kwargs):
            return replace(original(*args, **kwargs), relaxed_eligible=False)

        with patch.object(controller, '_evaluate_candidate', unproven):
            decision = controller.decide(self.frame(z=1.6, speed=2.))
        self.assertEqual(decision.reason, 'corner_speed_control')
        self.assertEqual(decision.movement, MovementV1())
        self.assertIs(controller.mode_profile.mode, MovementMode.WALK)

    def test_expiry_clears_shared_availability(self):
        controller, state = self.controller()
        controller.decide(self.frame())
        self.assertTrue(state.available)
        decision = controller.decide(self.frame(12))
        self.assertTrue(decision.goal_motion_expired)
        self.assertFalse(state.available)

    def test_downshift_inertia_is_checked_against_the_route_endpoint(self):
        _, context, _ = lease.SprintLeaseTests.context(self, speed=3.06, goal_z=.95)
        frame = context.frame
        controller = FixedRouteController(self.walk.motion, mode_profile=self.walk,
            entry_mode_profile=self.sprint, tracking_sprint_profile=self.sprint,
            goal_motion_sprint_state=GoalMotionSprintState(),
            goal_motion=GoalMotion((.5, 64., .9), (0., 0., .1),
                frame.body.movement_tick_id, 1))
        controller.start(FixedRoute('downshift-endpoint', (
            RoutePoint(.5, 64., .5), RoutePoint(.5, 64., .95))), frame)
        decision = controller.decide(frame, physics_state=context.state_anchor.physics_state)
        self.assertFalse(decision.movement.sprint)
        self.assertLessEqual(decision.movement.forward, 0)
        self.assertGreater(decision.goal_motion_formal_rollouts, 0)
        forward = next(row for row in decision.goal_motion_candidate_scores
            if row['mode'] == 'walk' and row['movement'] == {'forward': 1, 'strafe': 0})
        self.assertTrue(forward['validated'])
        self.assertFalse(forward['safety_passed'])


class GoalMotionSprintSessionTests(unittest.TestCase):
    motion = staticmethod(t256.GoalMotionSessionTests.motion)
    session = t256.GoalMotionSessionTests.session
    activate = t256.GoalMotionSessionTests.activate

    def test_sprint_availability_is_ledger_owned_and_survives_revision(self):
        session, frame, _ = self.session()
        control = self.activate(session, frame)
        state = session._goal_requests.goal_motion_sprint_state
        self.assertIs(control.executor.goal_motion_sprint_state, state)
        self.assertIs(control.executor._controller.goal_motion_sprint_state, state)
        state.update(error=2., speed=5., food_points=20)
        session.update_goal('goal', 2, session._request.goal_state,
            motion=self.motion(revision=2, tick=2))
        self.assertTrue(state.available)
        session.update_goal('goal', 3, session._request.goal_state)
        self.assertFalse(state.available)

    def test_ledger_expiry_clears_sprint_without_an_executor(self):
        session, frame, _ = self.session()
        state = session._goal_requests.goal_motion_sprint_state
        state.update(error=2., speed=5., food_points=20)
        expired = replace(frame, body=replace(frame.body, movement_tick_id=12))
        self.assertFalse(session._goal_motion_is_valid(expired))
        self.assertFalse(state.available)


if __name__ == '__main__':
    unittest.main()
