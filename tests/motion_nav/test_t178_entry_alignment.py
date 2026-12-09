"""Align a completed ground route with the successor's horizontal corridor."""
from dataclasses import replace
import math
import unittest
from unittest.mock import patch

from mc2p.contracts.action_v1 import MovementV1
from mc2p.motion_nav.fixed_route import (
    FixedRoute, FixedRouteConfig, FixedRouteController, FixedRouteState,
    GroundHandoffTarget, RoutePoint,
)
from mc2p.motion_nav.ground_motion import PlanarBodyState
from mc2p.motion_nav.ground_route_execution import (
    GroundCompletionRegion, GroundRouteExecutionContract,
)
from mc2p.motion_nav.movement_transition import MovementMode
from mc2p.motion_nav.segment_entry import SegmentEntryWindow
from mc2p.motion_nav.world_model import Aabb, WorldQueryCache
from tests.motion_nav import test_b08_ground_modes as b08
from tests.motion_nav.test_fixed_route_walk import FlatFixture, profile


def entry_window(**changes):
    window = SegmentEntryWindow(
        reference_point=(.5, 1., 2.5),
        horizontal_approach_direction=(0., 1.),
        minimum_longitudinal_offset_blocks=-.01,
        maximum_longitudinal_offset_blocks=.8,
        maximum_lateral_offset_blocks=.08,
        minimum_feet_y=.95, maximum_feet_y=1.05,
        minimum_speed_blocks_per_second=0., maximum_speed_blocks_per_second=.1,
        maximum_velocity_direction_error_radians=math.pi,
        allowed_poses=frozenset({'standing'}),
        allowed_modes=frozenset({MovementMode.WALK, MovementMode.SPRINT}),
        required_yaw_radians=None, maximum_yaw_error_radians=None,
        profile_id='t178-entry',
    )
    return replace(window, **changes)


class EntryAlignmentTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        b08.B08GroundModeTests.setUpClass.__func__(cls)

    def fixture(self, *, z=2.47, speed=0., window=None, mode=None,
                completion=None, goal_z=2.5):
        fixture = FlatFixture()
        frame = fixture.frame(0, PlanarBodyState(.5, z, 0., speed, 0.))
        frame = replace(frame, body=replace(frame.body, movement_tick_id=0,
            is_sprinting=mode is MovementMode.SPRINT))
        mode_profile = (self.profiles.require(mode or MovementMode.WALK)
                        if mode is not None or completion is not None else None)
        controller = FixedRouteController(
            profile() if mode_profile is None else mode_profile.motion,
            FixedRouteConfig(input_lease_ticks=1,
                handoff_entry_window=window or entry_window()),
            mode_profile=mode_profile,
        )
        contract = None if completion is None else GroundRouteExecutionContract.for_completion(
            completion, (), controller.profile.profile_id)
        controller.start(FixedRoute('side-arrival', (
            RoutePoint(-2.5, 1., goal_z), RoutePoint(.5, 1., goal_z)), contract), frame)
        return controller, frame

    def test_stopped_upstream_body_moves_into_perpendicular_entry(self):
        controller, frame = self.fixture()
        decision = controller.decide(frame)
        self.assertEqual(decision.reason, 'entry_window_alignment')
        self.assertIs(decision.state, FixedRouteState.RUNNING)
        self.assertGreater(decision.movement.forward, 0)
        self.assertEqual(decision.movement.strafe, 0)

    def test_valid_prepared_prefix_keeps_priority(self):
        controller, frame = self.fixture()
        controller.set_handoff_target(GroundHandoffTarget(
            (.5, 1., 2.6), 1, (MovementV1(forward=1),), 3,
            movement_yaws_radians=(0.,), mode=MovementMode.WALK))
        decision = controller.decide(frame)
        self.assertEqual(decision.reason, 'tracking_conditional_motion_entry')
        self.assertEqual(decision.handoff_disposition.value, 'consumed')
        self.assertEqual(decision.movement, MovementV1(forward=1))

    def test_expired_prefix_can_fall_back_to_entry_alignment(self):
        controller, frame = self.fixture()
        controller.set_handoff_target(GroundHandoffTarget(
            (.5, 1., 2.6), 0, (MovementV1(forward=1),), 0))
        decision = controller.decide(frame)
        self.assertEqual(decision.reason, 'entry_window_alignment')
        self.assertGreater(decision.movement.forward, 0)

    def test_valid_position_with_wrong_yaw_keeps_old_tracking(self):
        window = entry_window(required_yaw_radians=math.pi / 2,
                              maximum_yaw_error_radians=.01)
        controller, frame = self.fixture(z=2.5, window=window)
        with patch.object(controller, '_ranked_tracking_candidates',
                          wraps=controller._ranked_tracking_candidates) as tracking:
            decision = controller.decide(frame)
        tracking.assert_called_once()
        self.assertEqual(decision.reason, 'fixed_route_has_no_forward_control')
        self.assertEqual(decision.movement, MovementV1())
        self.assertIs(decision.state, FixedRouteState.BLOCKED)

    def test_downstream_body_corrects_back_toward_window(self):
        controller, frame = self.fixture(z=2.62,
            window=entry_window(maximum_longitudinal_offset_blocks=.1))
        decision = controller.decide(frame)
        self.assertIn(decision.reason, ('entry_window_alignment', 'tracking_fixed_route'))
        self.assertLess(decision.movement.forward, 0)
        self.assertIs(decision.state, FixedRouteState.RUNNING)

    def test_neutral_stop_inside_raw_window_ignores_scoring_inset(self):
        controller, frame = self.fixture(speed=.3,
            window=entry_window(maximum_speed_blocks_per_second=2.))
        stop = controller._prepare_candidate_rollout(
            controller._planar(frame), MovementV1(), (.5, 2.5), braking=True).states[-1]
        self.assertGreater(stop.z, 2.49)
        self.assertLess(stop.z, 2.51)
        decision = controller.decide(frame)
        self.assertEqual(decision.reason, 'entry_window_alignment')
        self.assertEqual(decision.movement, MovementV1())
        self.assertIs(decision.state, FixedRouteState.RUNNING)

    def test_neutral_shortcut_also_requires_completion_membership(self):
        for minimum_z, neutral_expected in ((2.49, True), (2.55, False)):
            with self.subTest(minimum_z=minimum_z):
                completion = GroundCompletionRegion(
                    Aabb(.4, .95, minimum_z, .6, 1.05, 2.7),
                    (.5, 1., 2.6), 1., (0, 0, 1, 0), ())
                controller, frame = self.fixture(speed=.3,
                    window=entry_window(maximum_speed_blocks_per_second=2.),
                    completion=completion, goal_z=2.6)
                decision = controller.decide(frame)
                self.assertEqual(decision.reason, 'entry_window_alignment')
                self.assertEqual(decision.movement == MovementV1(), neutral_expected)

    def test_stopped_neutral_falls_back_to_existing_tracking(self):
        controller, frame = self.fixture()
        body = controller._planar(frame)
        cache = WorldQueryCache(frame.world)
        neutral = controller._evaluate_candidate(
            frame, body, MovementV1(), (.5, 2.5), braking=True, query_cache=cache)
        advancing = controller._evaluate_candidate(
            frame, body, MovementV1(strafe=1), (.5, 2.5),
            braking=False, query_cache=cache)
        self.assertFalse(advancing.blocked)
        with patch.object(controller, '_ranked_braking_candidates', return_value=[neutral]) as braking, \
             patch.object(controller, '_ranked_tracking_candidates', return_value=[advancing]) as tracking:
            decision = controller.decide(frame)
        braking.assert_called_once()
        tracking.assert_called_once()
        self.assertEqual(decision.reason, 'tracking_fixed_route')
        self.assertIs(decision.state, FixedRouteState.RUNNING)
        self.assertNotEqual(decision.movement, MovementV1())

    def test_sprint_keeps_existing_path(self):
        controller, frame = self.fixture(mode=MovementMode.SPRINT)
        with patch.object(controller, '_brake', wraps=controller._brake) as brake:
            decision = controller.decide(frame)
        self.assertNotEqual(decision.reason, 'entry_window_alignment')
        self.assertFalse(any(c.kwargs['reason'] == 'entry_window_alignment'
                             for c in brake.call_args_list))

    def test_inside_window_reaches_goal_without_scoring_inset(self):
        controller, frame = self.fixture(z=2.491)
        decision = controller.decide(frame)
        self.assertEqual(decision.reason, 'goal_reached_for_handoff')
        self.assertIs(decision.state, FixedRouteState.SUCCEEDED)

    def test_entry_scoring_does_not_leak_to_later_braking_rollouts(self):
        controller, frame = self.fixture()
        body = controller._planar(frame)
        before = controller._prepare_candidate_rollout(
            body, MovementV1(), (.5, 2.5), braking=True)
        controller.decide(frame)
        after = controller._prepare_candidate_rollout(
            body, MovementV1(), (.5, 2.5), braking=True)
        self.assertEqual(after.base_score, before.base_score)

    def test_position_fits_and_release_stops_inside_window(self):
        # A reverse tap here overshoots out of the corridor and restarts alignment.
        controller, frame = self.fixture(z=2.6, speed=.6)
        with patch.object(controller, '_ranked_tracking_candidates') as tracking:
            decision = controller.decide(frame)
        tracking.assert_not_called()
        self.assertEqual(decision.reason, 'goal_braking')
        self.assertEqual(decision.movement, MovementV1())
        self.assertIs(decision.state, FixedRouteState.BRAKING)
        self.assertFalse(controller._entry_window_scoring)

    def test_position_fits_but_release_overshoots_window_still_brakes(self):
        controller, frame = self.fixture(z=2.6, speed=2.,
            window=entry_window(maximum_longitudinal_offset_blocks=.12))
        decision = controller.decide(frame)
        self.assertEqual(decision.reason, 'goal_braking')
        self.assertLess(decision.movement.forward, 0)
        self.assertFalse(controller._entry_window_scoring)

    def test_sprint_goal_braking_keeps_existing_scoring(self):
        controller, frame = self.fixture(z=2.6, speed=.6, mode=MovementMode.SPRINT)
        scoring = []
        brake = controller._brake

        def observed(*args, **kwargs):
            scoring.append(controller._entry_window_scoring)
            return brake(*args, **kwargs)

        with patch.object(controller, '_brake', observed):
            decision = controller.decide(frame)
        self.assertEqual(decision.reason, 'goal_braking')
        self.assertEqual(scoring, [False])

    def test_alignment_keeps_existing_twenty_frame_stall_limit(self):
        controller, frame = self.fixture()
        for tick in range(21):
            current = replace(frame, body=replace(frame.body, sequence_id=tick,
                                                  movement_tick_id=tick))
            decision = controller.decide(current)
            if tick < 20:
                self.assertEqual(decision.reason, 'entry_window_alignment')
        self.assertEqual(decision.reason, 'fixed_route_stalled')
        self.assertIs(decision.state, FixedRouteState.BLOCKED)


if __name__ == '__main__':
    unittest.main()
