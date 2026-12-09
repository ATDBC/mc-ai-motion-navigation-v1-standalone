"""冻结 T190b 的未修缺口：保存失败边界，通过不代表产品已经修复。"""
from pathlib import Path
import unittest
from unittest.mock import patch

from mc2p.motion_nav.fixed_route import (
    FixedRoute, FixedRouteController, FixedRouteState, RoutePoint,
)
from mc2p.motion_nav.geometry import QueryStatus, query_support, sweep
from mc2p.motion_nav.ground_motion import PlanarBodyState
from mc2p.motion_nav.movement_transition import MovementMode
from mc2p.motion_nav.navigation_session import NavigationSessionProfiles
from tests.motion_nav.test_fixed_route_walk import FlatFixture


class FrozenOpenGroundFailureTests(unittest.TestCase):
    def test_saved_turn_rejects_nine_controls_despite_open_supported_ground(self):
        # yard-40 d1 r00 输入tick502。平移(-22,-38)，高度64移到夹具的1。
        fixture = FlatFixture("minecraft:stone")
        body = PlanarBodyState(
            1.17071584703474, .278124101318106,
            .659846613703968, .7994862500635644, -1.5541521164219512,
        )
        frame = fixture.frame(502, body)
        profiles = NavigationSessionProfiles.load(Path("config/motion-navigation"))
        sprint = profiles.ground_modes.require(MovementMode.SPRINT)
        walk = profiles.ground_modes.require(MovementMode.WALK)
        controller = FixedRouteController(
            sprint.motion, mode_profile=sprint, fallback_mode_profile=walk,
        )
        route = FixedRoute("saved-open-turn", (
            RoutePoint(.916729958969707, 1., -.416005418489604),
            *(RoutePoint(x + .5, 1., .5) for x in range(15)),
        ))
        controller.start(route, frame)
        # 这里没有墙，脚底完整支撑。失败来自跟踪路线的限制。
        self.assertIs(sweep(frame.body.body_box, (0., 0., 0.), frame.world).status,
                      QueryStatus.FEASIBLE)
        support = query_support(frame.body.body_box, frame.world)
        self.assertIs(support.status, QueryStatus.FEASIBLE)
        self.assertEqual(support.support_fraction, 1.)
        observed = []
        evaluate = controller._evaluate_candidate

        def record(*args, **kwargs):
            candidate = evaluate(*args, **kwargs)
            observed.append(candidate)
            return candidate

        with patch.object(controller, "_evaluate_candidate", record):
            decision = controller.decide(frame, heading_bound_input=True)
        self.assertIs(decision.state, FixedRouteState.BLOCKED)
        self.assertEqual(decision.reason, "no_safe_ground_candidate")
        self.assertGreater(decision.cross_track_error_blocks, .45)
        # 身体到下一条横段的距离小于.45，但当前角点门槛没有放行换段。
        self.assertLess(abs(body.z - .5), .45)
        final = observed[-9:]
        self.assertEqual(len(final), 9)
        self.assertEqual({(c.movement.forward, c.movement.strafe) for c in final},
                         {(f, s) for f in (-1, 0, 1) for s in (-1, 0, 1)})
        self.assertTrue(all(c.blocked and not c.unsupported and not c.missing
                            and not c.full_replay_eligible for c in final))


if __name__ == "__main__":
    unittest.main()
