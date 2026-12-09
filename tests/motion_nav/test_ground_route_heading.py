"""Ordinary ground heading follows the route's moving lookahead target."""
from dataclasses import replace
import math
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from mc2p.motion_nav.actions import walk
from mc2p.motion_nav.actions.contracts import ControllerTickContext
from mc2p.motion_nav.action_route import WalkSegment
from mc2p.motion_nav.fixed_route import FixedRoute, FixedRouteState, RoutePoint
from mc2p.motion_nav.ground_motion import PlanarBodyState
from mc2p.motion_nav.movement_transition import MovementMode
from tests.motion_nav import test_b08_ground_modes as b08
from tests.motion_nav.test_fixed_route_walk import FlatFixture
from tests.sim.backend import Scene
from tests.sim.runner import Scenario, run
from tests.sim.transport import production_transport


class GroundRouteHeadingTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        b08.B08GroundModeTests.setUpClass.__func__(cls)

    def context(self, points, body, *, mode=MovementMode.WALK,
                external_yaw=None, next_action=None):
        frame = FlatFixture().frame(0, body)
        profile = self.profiles.require(mode)
        controller = walk.FixedRouteController(profile.motion, mode_profile=profile)
        route = FixedRoute('heading-route', tuple(RoutePoint(x, 1., z) for x, z in points))
        controller.start(route, frame)
        action = WalkSegment(route, ((0, 1, 0), (1, 1, 1)), ())
        context = ControllerTickContext(action, 0, frame, True, None, None, False,
            None, external_yaw, next_action, None, None, None,
            self.profiles.require(MovementMode.WALK).motion)
        return controller, context

    def test_diagonal_walk_aligns_view_and_rollout_with_route(self):
        controller, context = self.context(((.5, .5), (5.5, 8.5)),
            PlanarBodyState(.5, .5, 0., 0., .7))
        original = controller._prepare_candidate_rollout
        sampled_yaws = []
        def capture(body, movement, target, *, braking):
            sampled_yaws.append(body.yaw_radians)
            return original(body, movement, target, braking=braking)
        with patch.object(controller, '_prepare_candidate_rollout', capture):
            decision = controller.decide_tick(context)
        wanted = math.atan2(-5., 8.)
        self.assertIsNotNone(decision.look)
        self.assertAlmostEqual(context.frame.body.yaw_radians
            + math.radians(decision.look.yaw_delta_degrees), wanted)
        self.assertTrue(sampled_yaws)
        self.assertTrue(all(abs(yaw-wanted) < 1.e-9 for yaw in sampled_yaws))
        self.assertGreater(decision.movement.forward, 0.)

    def test_sprint_looks_along_current_leg_instead_of_distant_endpoint(self):
        controller, context = self.context(((.5, .5), (.5, 4.5), (7.5, 4.5)),
            PlanarBodyState(.5, .5, 0., 0., .4), mode=MovementMode.SPRINT)
        decision = controller.decide_tick(context)
        self.assertIsNotNone(decision.look)
        self.assertAlmostEqual(decision.look.yaw_delta_degrees, -math.degrees(.4))
        self.assertTrue(decision.movement.sprint)

    def test_heading_advances_to_outgoing_leg_with_route_progress(self):
        controller, context = self.context(((.5, .5), (.5, 4.5), (7.5, 4.5)),
            PlanarBodyState(.5, 4.3, 0., 0., 0.))
        decision = controller.decide_tick(context)
        self.assertIsNotNone(decision.look)
        self.assertLess(decision.look.yaw_delta_degrees, -30.)

    def test_lateral_velocity_does_not_become_the_view_target(self):
        controller, context = self.context(((.5, .5), (.5, 8.5)),
            PlanarBodyState(.5, 1.5, .5, 0., .3))
        decision = controller.decide_tick(context)
        self.assertIsNotNone(decision.look)
        self.assertAlmostEqual(decision.look.yaw_delta_degrees, -math.degrees(.3))

    def test_external_view_is_preserved_and_used_for_prediction(self):
        controller, context = self.context(((.5, .5), (.5, 7.5)),
            PlanarBodyState(.5, .5, 0., 0., 0.), external_yaw=math.pi/2)
        original = controller._prepare_candidate_rollout
        sampled_yaws = []
        def capture(body, movement, target, *, braking):
            sampled_yaws.append(body.yaw_radians)
            return original(body, movement, target, braking=braking)
        with patch.object(controller, '_prepare_candidate_rollout', capture):
            decision = controller.decide_tick(context)
        self.assertIsNone(decision.look)
        self.assertTrue(sampled_yaws)
        self.assertTrue(all(abs(yaw-math.pi/2) < 1.e-9 for yaw in sampled_yaws))

    def test_already_aligned_strict_entry_keeps_its_yaw(self):
        window = SimpleNamespace(required_yaw_radians=math.pi/2,
            maximum_yaw_error_radians=.01, reference_point=(.5, 1., 5.5))
        controller, context = self.context(((.5, .5), (.5, 5.5)),
            PlanarBodyState(.5, 4.5, 0., 0., math.pi/2),
            next_action=SimpleNamespace(entry_window=window))
        self.assertIsNone(controller.decide_tick(context).look)

    def test_strict_entry_turn_has_priority_over_default_heading(self):
        window = SimpleNamespace(required_yaw_radians=math.pi/2,
            maximum_yaw_error_radians=.01, reference_point=(.5, 1., 5.5))
        controller, context = self.context(((.5, .5), (.5, 5.5)),
            PlanarBodyState(.5, 4.5, 0., 0., 0.),
            next_action=SimpleNamespace(entry_window=window))
        decision = controller.decide_tick(context)
        self.assertIsNotNone(decision.look)
        self.assertAlmostEqual(decision.look.yaw_delta_degrees, 90.)

    def test_braking_keeps_view(self):
        controller, context = self.context(((.5, .5), (.5, 5.5)),
            PlanarBodyState(.5, 5.2, 0., 0., .2))
        controller.state = FixedRouteState.BRAKING
        self.assertIsNone(controller.decide_tick(context).look)

    def test_complete_route_has_no_default_turn(self):
        controller, context = self.context(((.5, .5), (.5, 5.5)),
            PlanarBodyState(.5, 5.5, 0., 0., .2))
        self.assertIsNone(controller.decide_tick(context).look)

    def test_cancel_does_not_start_a_default_turn(self):
        controller, context = self.context(((.5, .5), (.5, 5.5)),
            PlanarBodyState(.5, .5, 0., 0., .2))
        controller.cancel()
        self.assertIsNone(controller.decide_tick(replace(context, cancel_requested=True)).look)

    def test_real_runtime_walk_changes_view_and_reaches_diagonal_goal(self):
        floor = {(x, 63, z): 'minecraft:stone'
            for x in range(-2, 13) for z in range(-2, 13)}
        scenario = Scenario('heading-diagonal', Scene(floor, ((-2, 12), (61, 67), (-2, 12))),
            (.5, 64., .5), (8.5, 64., 10.5), max_ticks=300)
        from mc2p.motion_nav.ground_modes import NavigationUrgency
        result = run(scenario, urgency=NavigationUrgency.UNHURRIED,
                     transport=production_transport)
        self.assertEqual(result.outcome, 'success', result.reason)
        self.assertFalse(result.violations)
        self.assertEqual(result.damage, 0.)
        self.assertTrue(any(abs(row['yaw_radians']) > .1 for row in result.trace))

    def test_own_heading_first_input_is_selected_and_applied(self):
        from mc2p.contracts.behavior import BehaviorProfileV0
        from mc2p.motion_nav.navigation_session import NavigationSession
        from mc2p.motion_nav.ground_modes import NavigationUrgency
        floor = {(x, 63, z): 'minecraft:stone'
            for x in range(-2, 13) for z in range(-2, 13)}
        scenario = Scenario('heading-first-input', Scene(floor, ((-2, 12), (61, 67), (-2, 12))),
            (.5, 64., .5), (8.5, 64., 10.5), max_ticks=300)
        intents, records = [], {}
        original = NavigationSession.propose
        def capture(session, *args, **kwargs):
            proposal = original(session, *args, **kwargs)
            if proposal.control_frame is not None:
                intents.extend(row.intent for row in proposal.control_frame.intents
                    if row.intent.movement is not None and row.intent.look is not None
                    and abs(row.intent.look.yaw_delta_degrees) > 5.)
            return proposal
        def control(context):
            context.driver.tick(BehaviorProfileV0(), context.clock[0]+500_000_000)
            records.update((row.control_sequence, row)
                for row in context.driver.runtime.input_ledger.snapshot())
            return ()
        with patch.object(NavigationSession, 'propose', capture):
            result = run(scenario, urgency=NavigationUrgency.UNHURRIED,
                transport=production_transport, control_step=control)
        self.assertEqual(result.outcome, 'success', result.reason)
        self.assertTrue(intents, 'the formal Walk must propose a substantial own-look turn')
        first = intents[0]
        rows = [row for row in result.trace
            if first.intent_id in row['candidate_intents']]
        self.assertTrue(rows)
        first_row = rows[0]
        print('OWN_HEADING_FIRST_INPUT', first.intent_id,
            first_row['selected_intents'], first_row['suppressed_intents'], flush=True)
        self.assertTrue(first.movement_requires_look)
        self.assertEqual(first.valid_for_ticks, 2)
        self.assertIsNone(first.movement_tick_window)
        self.assertIsNone(first.movement_observed_yaw_limit_degrees)
        self.assertIn(('movement', first.intent_id), first_row['selected_intents'])
        record = records[first_row['action_request_sequence']]
        self.assertTrue(record.applied_ticks)
        self.assertEqual(record.action.valid_for_ticks, 2)
        self.assertEqual(record.action.movement, first.movement)
        self.assertEqual(record.action.look, first.look)


if __name__ == '__main__':
    unittest.main()
