"""A stopped neutral winner must yield to proved safe progress."""
from dataclasses import replace
import unittest

from mc2p.contracts.action_v1 import MovementV1
from mc2p.motion_nav.fixed_route import FixedRoute, FixedRouteController, FixedRouteState, RoutePoint
from mc2p.motion_nav.ground_motion import PlanarBodyState
from tests.motion_nav.test_fixed_route_walk import FlatFixture, profile


class RestProgressTests(unittest.TestCase):
    def test_stopped_neutral_winner_uses_safe_backward_progress(self):
        class NeutralPreferred(FixedRouteController):
            evaluated = ()
            def _ranked_tracking_candidates(self, frame, body, target, query_cache):
                neutral = self._evaluate_candidate(
                    frame, body, MovementV1(), target, braking=False, query_cache=query_cache,
                )
                backward = self._evaluate_candidate(
                    frame, body, MovementV1(forward=-1), target, braking=False, query_cache=query_cache,
                )
                self.evaluated = (replace(neutral, score=0.), replace(backward, score=10.))
                return list(self.evaluated)

        fixture = FlatFixture()
        body = PlanarBodyState(.5, .5, 0., 0., 0.)
        controller = NeutralPreferred(profile())
        controller.start(FixedRoute('back-to-center', (
            RoutePoint(.5, 1., .5), RoutePoint(.5, 1., -3.5),
        )), fixture.frame(0, body))
        decision = controller.decide(fixture.frame(1, body))
        neutral, backward = controller.evaluated
        self.assertLess(neutral.score, backward.score)
        self.assertLessEqual(neutral.progress_gain, .005)
        self.assertGreater(backward.progress_gain, .005)
        self.assertFalse(backward.blocked or backward.unsupported or backward.missing)
        self.assertIs(decision.state, FixedRouteState.RUNNING)
        self.assertEqual(decision.movement, MovementV1(forward=-1))


if __name__ == '__main__':
    unittest.main()
