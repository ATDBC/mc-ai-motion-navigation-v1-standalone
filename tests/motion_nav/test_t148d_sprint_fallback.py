"""Sprint is optional while a recovered ground route aligns its forward input."""
from dataclasses import replace
import unittest

from mc2p.motion_nav.fixed_route import (
    FixedRoute, FixedRouteController, FixedRouteState, RoutePoint,
)
from mc2p.motion_nav.ground_motion import PlanarBodyState
from mc2p.motion_nav.movement_transition import MovementMode
from tests.motion_nav.test_fixed_route_walk import FlatFixture
from tests.motion_nav import test_b08_ground_modes as b08


class SprintAlignmentFallbackTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        b08.B08GroundModeTests.setUpClass.__func__(cls)

    def fixture(self, *, fallback=True):
        fixture = FlatFixture()
        # T142 open-side-air-05/A, translated by +3x and -63y.
        route = FixedRoute("t148d-recovered-corner", (
            RoutePoint(.8621587568281677, 1., 4.234497346032202),
            RoutePoint(1.5, 1., 4.5), RoutePoint(1.5, 1., 5.5),
        ))
        sprint = self.profiles.require(MovementMode.SPRINT)
        walk = self.profiles.require(MovementMode.WALK)
        controller = FixedRouteController(sprint.motion, mode_profile=sprint,
            fallback_mode_profile=walk if fallback else None)
        samples = (
            (20, .8621587568281677, 4.234497346032202, -2.039937289770755, 1.2342895528388158, False),
            (21, .76016189233963, 4.296211823674143, -1.1138057602148324, .6739220958499935, False),
            (22, .704471604328888, 4.329907928466643, -.6081379450772985, .3679614643340965, False),
            (23, .77063840955166, 4.435331994521856, .7225415130326678, 1.151230801322924, True),
            (24, .8067654852032935, 4.492893534588002, .39450766611583665, .6285720175223165, False),
            (25, .923064570985722, 4.611348128302626, 1.2699860167441197, 1.2935241633636925, True),
            (26, .986563871822928, 4.67602433647081, .6934123651422894, .7062641931965761, False),
        )
        frames = []
        for tick, x, z, vx, vz, sprinting in samples:
            frame = fixture.frame(tick, PlanarBodyState(x, z, vx, vz, -.05195606094796296))
            frames.append(replace(frame, body=replace(frame.body, is_sprinting=sprinting)))
        controller.start(route, frames[0])
        for frame in frames[:-1]:
            self.assertIs(controller.decide(frame).state, FixedRouteState.RUNNING)
        return fixture, controller, frames[-1]

    def test_no_forward_sprint_candidate_uses_safe_walk_input(self):
        _, controller, frame = self.fixture()
        decision = controller.decide(frame)
        self.assertIs(decision.state, FixedRouteState.RUNNING)
        self.assertFalse(decision.movement.sprint)
        self.assertNotEqual((decision.movement.forward, decision.movement.strafe), (0, 0))
        self.assertIs(controller.mode_profile.mode, MovementMode.SPRINT)
        self.assertIs(controller.profile, self.profiles.require(MovementMode.SPRINT).motion)

    def test_alignment_retries_existing_sprint_activation_on_next_observation(self):
        fixture, controller, frame = self.fixture()
        self.assertIs(controller.decide(frame).state, FixedRouteState.RUNNING)
        aligned = fixture.frame(27, PlanarBodyState(1.5, 4.8, 0., 0., 0.))
        decision = controller.decide(aligned)
        self.assertIs(decision.state, FixedRouteState.RUNNING)
        self.assertGreater(decision.movement.forward, 0)
        self.assertTrue(decision.movement.sprint)

    def test_explicit_sprint_without_walk_fallback_keeps_failure_boundary(self):
        _, controller, frame = self.fixture(fallback=False)
        decision = controller.decide(frame)
        self.assertIs(decision.state, FixedRouteState.UNSUPPORTED)
        self.assertEqual(decision.reason, "sprint_requires_forward_alignment")


if __name__ == "__main__":
    unittest.main()
