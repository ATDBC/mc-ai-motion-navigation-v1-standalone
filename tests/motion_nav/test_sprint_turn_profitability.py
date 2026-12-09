"""T201-b: executable Sprint profitability uses the travelled polyline."""
from dataclasses import replace
import unittest
from unittest.mock import patch

from mc2p.motion_nav import flat_sprint
from mc2p.motion_nav.action_route import ActionRoute, WalkSegment
from mc2p.motion_nav.action_route_executor import ActionRouteState
from mc2p.motion_nav.fixed_route import FixedRoute, RoutePoint
from mc2p.motion_nav.ground_motion import PlanarBodyState
from mc2p.motion_nav.movement_transition import MovementMode, ResourceState
from tests.motion_nav import test_d147_continuous_handoff as handoff
from tests.motion_nav.test_fixed_route_walk import FlatFixture


class SprintTurnProfitabilityTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.helper = handoff.ContinuousSprintHandoffTests()
        cls.helper.setUpClass()

    def start_shape(self, points, *, across_turns=True, following=(), body=None):
        fixture = FlatFixture()
        initial = fixture.frame(0, body or PlanarBodyState(.5,.5,0.,0.,0.))
        initial = replace(initial,body=replace(initial.body,food_points=20))
        transition = replace(self.helper.transition(MovementMode.SPRINT),
            minimum_entry_resources=ResourceState((("food_points",10.),)))
        actions = [WalkSegment(FixedRoute('turn-sprint',tuple(RoutePoint(x,1.,z)
            for x,z in points)),tuple((int(x),1,int(z)) for x,z in points),(),transition)]
        if following:
            actions.append(WalkSegment(FixedRoute('turn-walk-tail',tuple(RoutePoint(x,1.,z)
                for x,z in following)),tuple((int(x),1,int(z)) for x,z in following),(),
                self.helper.transition(MovementMode.WALK)))
        executor = self.helper.executor()
        with patch.object(flat_sprint,'SPRINT_ACROSS_TURNS',across_turns):
            executor.start(ActionRoute('turn-profitability',tuple(actions)),initial)
            decision = executor.decide(initial)
        self.assertIs(decision.state,ActionRouteState.RUNNING,decision)
        return executor,decision

    def test_u_shape_short_chord_keeps_sprint(self):
        executor,decision = self.start_shape(((.5,.5),(.5,8.5),(1.5,8.5),(1.5,.5)))
        self.assertIs(executor._controller.mode_profile.mode,MovementMode.SPRINT)
        self.assertTrue(decision.movement.sprint,decision)
        self.assertGreater(decision.movement.forward,0.,decision)

    def test_z_shape_short_chord_keeps_sprint(self):
        executor,decision = self.start_shape(((.5,.5),(.5,8.5),(2.5,-6.5),(2.5,1.5)))
        self.assertIs(executor._controller.mode_profile.mode,MovementMode.SPRINT)
        self.assertTrue(decision.movement.sprint,decision)
        self.assertGreater(decision.movement.forward,0.,decision)

    def test_walk_tail_extends_the_final_leg(self):
        executor,decision = self.start_shape(((.5,.5),(.5,2.5),(2.5,2.5)),
            following=((2.5,2.5),(4.5,2.5)))
        self.assertIs(executor._controller.mode_profile.mode,MovementMode.SPRINT)
        self.assertTrue(decision.movement.sprint,decision)

    def test_reentry_deducts_progress_along_the_first_leg(self):
        with patch.object(flat_sprint,'sprint_is_profitable',
                          wraps=flat_sprint.sprint_is_profitable) as profitable:
            executor,decision = self.start_shape(
                ((.5,.5),(.5,8.5),(1.5,8.5),(1.5,.5)),
                body=PlanarBodyState(.5,2.5,0.,0.,0.))
        # Two blocks of the 17-block route have already been traversed.
        self.assertEqual(profitable.call_args.args[0],15.)
        self.assertIs(executor._controller.mode_profile.mode,MovementMode.SPRINT)
        self.assertTrue(decision.movement.sprint,decision)

    def test_walk_tail_profit_stops_at_its_next_corner(self):
        with patch.object(flat_sprint,'sprint_is_profitable',
                          wraps=flat_sprint.sprint_is_profitable) as profitable:
            executor,decision = self.start_shape(((.5,.5),(.5,2.5),(2.5,2.5)),
                following=((2.5,2.5),(4.5,2.5),(4.5,7.5)))
        self.assertEqual(profitable.call_args.args[0],6.)
        self.assertEqual(profitable.call_args.kwargs['walk_tail_blocks'],2.)
        self.assertTrue(decision.movement.sprint,decision)

    def test_disabled_flag_keeps_short_chord_walk_fallback(self):
        executor,decision = self.start_shape(((.5,.5),(.5,8.5),(1.5,8.5),(1.5,.5)),
                                            across_turns=False)
        self.assertIs(executor._controller.mode_profile.mode,MovementMode.WALK)
        self.assertFalse(decision.movement.sprint,decision)


if __name__ == '__main__':
    unittest.main()
