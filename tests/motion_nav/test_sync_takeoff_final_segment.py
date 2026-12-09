import unittest
from unittest.mock import patch
from mc2p.contracts.action_v1 import MovementV1
from mc2p.motion_nav.fixed_route import FixedRoute, FixedRouteConfig, FixedRouteController, RoutePoint, _Candidate
from mc2p.motion_nav.ground_motion import PlanarBodyState
from tests.motion_nav.test_fixed_route_walk import FlatFixture, profile
from tests.motion_nav.test_sync_takeoff_round2 import SyncTakeoffRound2Tests
from tests.motion_nav.test_sync_takeoff_prototype import SyncTakeoffTests

class FinalSegmentTests(unittest.TestCase):
    def controller(self, body, *, armed=True, trailing_zero=False):
        fixture = FlatFixture()
        points = (RoutePoint(.5, 1., .5), RoutePoint(3.5, 1., .5), RoutePoint(3.5, 1., 3.5))
        if trailing_zero:
            points += (points[-1],)
        controller = FixedRouteController(profile(), FixedRouteConfig(corner_speed_blocks_per_second=1.20))
        controller.start(FixedRoute('turn', points), fixture.frame(0, body))
        if armed:
            controller.set_sync_takeoff_approach((3.5, 4.5), (0, 1))
        return fixture, controller

    def test_lateral_before_turn_matches_original_walk(self):
        body = PlanarBodyState(1.5, .5, 0., 0., 0.)
        fixture, controller = self.controller(body)
        _, ordinary = self.controller(body, armed=False)
        decision = controller.decide(fixture.frame(1, body))
        expected = ordinary.decide(fixture.frame(1, body))
        self.assertEqual((decision.movement, decision.reason), (expected.movement, expected.reason))
        self.assertGreater(decision.movement.strafe, 0)
        self.assertEqual(controller._geometry.points, ordinary._geometry.points)
        self.assertFalse(controller._sync_takeoff_stopped)

    def test_corner_slowdown_matches_original_walk(self):
        body = PlanarBodyState(2.9, .5, 4., 0., 0.)
        fixture, controller = self.controller(body)
        _, ordinary = self.controller(body, armed=False)
        decision = controller.decide(fixture.frame(1, body))
        expected = ordinary.decide(fixture.frame(1, body))
        self.assertEqual((decision.movement, decision.reason), (expected.movement, expected.reason))
        self.assertEqual(decision.reason, 'corner_speed_control')

    def enter_final(self, controller, fixture):
        for tick, body in enumerate((PlanarBodyState(3.3, .5, 0., 0., 0.),
                                     PlanarBodyState(3.5, .8, 0., 0., 0.)), 1):
            controller.decide(fixture.frame(tick, body))

    def test_final_segment_rejects_lateral_and_keeps_forward(self):
        fixture, controller = self.controller(PlanarBodyState(.5, .5, 0., 0., 0.))
        self.enter_final(controller, fixture)
        body = PlanarBodyState(3.5, 2.5, 0., 0., 0.)
        lateral = _Candidate(MovementV1(strafe=1), -100., (), False, False, .1)
        forward = _Candidate(MovementV1(forward=1), 10., (), False, False, .1)
        with patch.object(controller, '_ranked_tracking_candidates', return_value=[lateral, forward]), patch.object(
                controller, '_replay_rejected_candidates', side_effect=lambda values, *args: values):
            decision = controller.decide(fixture.frame(3, body))
        self.assertEqual(decision.movement, forward.movement)

    def test_old_endpoint_neither_completes_nor_brakes_after_entry(self):
        for speed in (0., 2.):
            for trailing_zero in (False, True):
                with self.subTest(speed=speed, trailing_zero=trailing_zero):
                    fixture, controller = self.controller(PlanarBodyState(.5, .5, 0., 0., 0.),
                                                           trailing_zero=trailing_zero)
                    self.enter_final(controller, fixture)
                    body = PlanarBodyState(3.5, 3.5, 0., speed, 0.)
                    decision = controller.decide(fixture.frame(3, body))
                    self.assertEqual(decision.reason, 'tracking_fixed_route')
                    if speed == 0.:
                        self.assertGreater(decision.movement.forward, 0)

if __name__ == '__main__':
    unittest.main(verbosity=2)
