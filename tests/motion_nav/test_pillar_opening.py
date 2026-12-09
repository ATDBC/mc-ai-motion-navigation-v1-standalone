"""Known map: traverse a one-block pillar opening after a corner approach."""
from pathlib import Path
import unittest
from mc2p.motion_nav.fixed_route import FixedRoute, FixedRouteConfig, FixedRouteController, FixedRouteState, RoutePoint
from mc2p.motion_nav.ground_motion import PlanarBodyState
from mc2p.motion_nav.movement_transition import MovementMode
from mc2p.motion_nav.navigation_session import NavigationSessionProfiles
from mc2p.motion_nav.world_model import BlockGeometry, ObservationStamp
from tests.motion_nav.test_fixed_route_walk import FlatFixture, apply

class PillarOpeningTests(unittest.TestCase):
    def test_known_one_block_opening_is_traversed(self):
        fixture = FlatFixture("minecraft:stone")
        stamp = ObservationStamp(fixture.session, 1, 1, "test-clock", 0)
        fixture.world.observe_blocks(stamp, {(3,y,z): BlockGeometry.full_cube("minecraft:stone")
            for y in (1,2,3) for z in (-1,1)})
        walk = NavigationSessionProfiles.load(Path("config/motion-navigation")).ground_modes.require(MovementMode.WALK)
        controller = FixedRouteController(walk.motion, mode_profile=walk,
            config=FixedRouteConfig(handoff_speed_blocks_per_second=walk.motion.maximum_speed_blocks_per_second + .1))
        # scatter-5-s3 approach translated by (-14,-57), using the observed Walk profile.
        body = PlanarBodyState(2.189973832767567, .482127188374314, 1.1560507002314842,
            1.1278467184251448, .015372048381769454)
        route = FixedRoute("pillar-opening", (RoutePoint(1.5,1.,.5),
            RoutePoint(2.5,1.,.5),RoutePoint(3.5,1.,.5),RoutePoint(4.5,1.,.5),RoutePoint(4.5,1.,1.5)))
        controller.start(route, fixture.frame(0,body))
        for tick in range(1,121):
            decision = controller.decide(fixture.frame(tick,body))
            if body.x > 4.3:
                return
            self.assertIn(decision.state, (FixedRouteState.RUNNING, FixedRouteState.BRAKING), decision)
            body = apply(body, decision.movement, walk.motion)
        self.fail(f"Did not pass the opening: {body}; {decision}")
