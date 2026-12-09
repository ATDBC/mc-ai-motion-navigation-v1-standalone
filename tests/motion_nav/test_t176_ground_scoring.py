"""Ground proofs must cover exactly the lease sent by the Walk adapter."""
import math
import unittest
from unittest.mock import patch

from mc2p.motion_nav.action_route import ActionRoute, WalkSegment
from mc2p.motion_nav.actions import walk
from mc2p.motion_nav.fixed_route import FixedRoute, FixedRouteController, RoutePoint
from mc2p.motion_nav.ground_motion import PlanarBodyState, predict_ground
from mc2p.motion_nav.movement_transition import MovementMode
from tests.motion_nav import test_b08_ground_modes as b08
from tests.motion_nav.test_fixed_route_walk import FlatFixture
from tests.motion_nav.test_navigation_session import _ground_anchor


class GroundLeaseTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        b08.B08GroundModeTests.setUpClass.__func__(cls)

    transition = b08.B08GroundModeTests.transition
    executor = b08.B08GroundModeTests.executor

    def check_adapter_lease(self, mode, yaw, expected, entry_look=None):
        fixture = FlatFixture()
        frame = fixture.frame(0, PlanarBodyState(.5, .5, 0., 0., yaw))
        action = WalkSegment(FixedRoute("lease-straight", (
            RoutePoint(.5, 1., .5), RoutePoint(.5, 1., 10.5))),
            ((0, 1, 0), (0, 1, 10)), (), self.transition(mode))
        executor = self.executor()
        executor.start(ActionRoute("lease-route", (action,)), frame)
        proofs = []
        original = FixedRouteController._prepare_candidate_rollout

        def prepare(controller, body, movement, target, *, braking):
            result = original(controller, body, movement, target, braking=braking)
            if movement.forward or movement.strafe:
                from mc2p.motion_nav.ground_motion import GroundControl
                control = GroundControl(movement.forward, -movement.strafe, body.yaw_radians)
                wanted = predict_ground(body, (control,) * controller._frame_lease_ticks, controller.profile)[-1]
                proofs.append((result.tracking_end, wanted))
            return result

        with patch.object(FixedRouteController, "_prepare_candidate_rollout", prepare), \
             patch.object(walk.FixedRouteController, "_upcoming_entry_look", return_value=entry_look):
            decision = executor.decide(frame, state_anchor=_ground_anchor(frame))
        self.assertEqual(decision.input_lease_ticks, expected)
        self.assertTrue(proofs)
        for actual, wanted in proofs:
            self.assertEqual(actual, wanted)
        return decision

    def test_sprint_with_look_proves_and_sends_one_tick(self):
        decision = self.check_adapter_lease(MovementMode.SPRINT, math.pi / 2, 2)
        self.assertIsNotNone(decision.look)
        self.assertTrue(decision.movement.sprint)

    def test_sprint_without_look_keeps_two_ticks(self):
        decision = self.check_adapter_lease(MovementMode.SPRINT, 0., 2)
        self.assertIsNone(decision.look)

    def test_walk_keeps_two_ticks(self):
        self.check_adapter_lease(MovementMode.WALK, 0., 2)

    def test_walk_entry_look_proves_and_sends_one_tick(self):
        from mc2p.contracts.action_v1 import LookV1
        decision = self.check_adapter_lease(MovementMode.WALK, .2, 2,
            entry_look=(0., LookV1(-math.degrees(.2), 0.)))
        self.assertAlmostEqual(decision.look.yaw_delta_degrees, -math.degrees(.2))

    def test_heading_binding_does_not_leak_into_the_next_frame(self):
        fixture = FlatFixture()
        body = PlanarBodyState(.5, .5, 0., 0., 0.)
        profile = self.profiles.require(MovementMode.SPRINT)
        controller = FixedRouteController(profile.motion, mode_profile=profile)
        controller.start(FixedRoute("per-frame", (
            RoutePoint(.5, 1., .5), RoutePoint(.5, 1., 10.5))), fixture.frame(0, body))
        first = controller.decide(fixture.frame(1, body), heading_bound_input=True)
        second = controller.decide(fixture.frame(2, body))
        self.assertEqual((first.input_lease_ticks, second.input_lease_ticks), (1, 2))

    def heading_decision(self, body):
        fixture = FlatFixture()
        frame = fixture.frame(0, body)
        action = WalkSegment(FixedRoute("offset-heading", (
            RoutePoint(.5, 1., .5), RoutePoint(.5, 1., 3.5),
            RoutePoint(.5, 1., 10.5))),
            ((0, 1, 0), (0, 1, 3), (0, 1, 10)), (),
            self.transition(MovementMode.SPRINT))
        executor = self.executor()
        executor.start(ActionRoute("heading-route", (action,)), frame)
        return executor.decide(frame)

    def test_sprint_offset_heading_points_to_tracking_lookahead(self):
        body = PlanarBodyState(.8, 1.5, 0., 0., 0.)
        decision = self.heading_decision(body)
        from mc2p.motion_nav.fixed_route import FixedRouteConfig
        expected = math.degrees(math.atan2(.3, FixedRouteConfig().lookahead_min_blocks))
        self.assertIsNotNone(decision.look)
        self.assertAlmostEqual(decision.look.yaw_delta_degrees, expected)
        self.assertTrue(decision.movement.sprint)

    def test_sprint_near_end_keeps_current_heading(self):
        decision = self.heading_decision(PlanarBodyState(.8, 10., 0., 0., .2))
        self.assertIsNone(decision.look)


if __name__ == "__main__":
    unittest.main()
