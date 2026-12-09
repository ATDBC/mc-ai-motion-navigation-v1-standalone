"""Ordinary moving boundaries accept observed entry onto the successor's first leg."""
from dataclasses import replace
import math
import unittest

from mc2p.contracts.common import ContractViolation
from mc2p.motion_nav.action_route import ActionRoute, WalkSegment
from mc2p.motion_nav.fixed_route import (
    FixedRoute, FixedRouteConfig, FixedRouteController, FixedRouteState, RoutePoint,
)
from mc2p.motion_nav.ground_motion import PlanarBodyState
from mc2p.motion_nav.ground_route_execution import (
    GroundCompletionRegion, GroundRouteExecutionContract,
)
from mc2p.motion_nav.movement_transition import MovementMode
from mc2p.motion_nav.segment_entry import SegmentEntryWindow
from mc2p.motion_nav.world_model import Aabb
from tests.motion_nav import test_b08_ground_modes as b08
from tests.motion_nav.test_fixed_route_walk import FlatFixture


class SuccessorHandoffTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        b08.B08GroundModeTests.setUpClass.__func__(cls)

    transition = b08.B08GroundModeTests.transition
    executor = b08.B08GroundModeTests.executor

    def setUp(self):
        self.flat = FlatFixture()
        self.current = FixedRoute("t237-current", (
            RoutePoint(.5, 1., .5), RoutePoint(.5, 1., 5.5)))
        self.successor = FixedRoute("t237-successor", (
            RoutePoint(.5, 1., 5.5), RoutePoint(.5, 1., 13.5)))

    def frame(self, sequence, x=.5, z=5.76, *, sprinting=False, speed=3.):
        frame = self.flat.frame(sequence, PlanarBodyState(x, z, 0., speed, 0.))
        return replace(frame, body=replace(frame.body, is_sprinting=sprinting))

    def route_executor(self, first_mode, *, successor=None):
        successor = self.successor if successor is None else successor
        second_mode = (MovementMode.WALK if first_mode is MovementMode.SPRINT
                       else MovementMode.SPRINT)
        route = ActionRoute("t237-mode-boundary", (
            WalkSegment(self.current, ((0, 1, 0), (0, 1, 5)), (),
                        self.transition(first_mode)),
            WalkSegment(successor, ((0, 1, 5), (0, 1, 13)), (),
                        self.transition(second_mode)),
        ))
        executor = self.executor()
        executor.start(route, self.frame(0, z=.5, speed=0.))
        return executor

    def cross_boundary(self, first_mode, *, x=.5, z=5.76, successor=None):
        executor = self.route_executor(first_mode, successor=successor)
        sprinting = first_mode is MovementMode.SPRINT
        before = executor.decide(self.frame(1, z=5.2, sprinting=sprinting))
        self.assertEqual(before.action_index, 0)
        after = executor.decide(self.frame(2, x=x, z=z, sprinting=sprinting))
        return after

    def test_sprint_to_walk_skips_endpoint_circle_and_enters_successor(self):
        after = self.cross_boundary(MovementMode.SPRINT)
        self.assertEqual(after.action_index, 1)
        self.assertGreater(after.movement.forward, 0)
        self.assertFalse(after.movement.sprint)

    def test_walk_to_sprint_skips_endpoint_circle_and_enters_successor(self):
        after = self.cross_boundary(MovementMode.WALK)
        self.assertEqual(after.action_index, 1)
        self.assertGreater(after.movement.forward, 0)
        self.assertTrue(after.movement.sprint)

    def test_lateral_offset_beyond_quarter_block_keeps_current_action(self):
        after = self.cross_boundary(MovementMode.SPRINT, x=.76)
        self.assertEqual(after.action_index, 0)

    def test_overshoot_along_old_direction_does_not_enter_right_angle_leg(self):
        turning = FixedRoute("t237-corner", (
            RoutePoint(.5, 1., 5.5), RoutePoint(8.5, 1., 5.5)))
        after = self.cross_boundary(MovementMode.SPRINT, successor=turning)
        self.assertEqual(after.action_index, 0)

    def test_later_successor_leg_does_not_extend_first_leg_entry(self):
        successor = FixedRoute("t237-two-legs", (
            RoutePoint(.5, 1., 5.5), RoutePoint(.5, 1., 6.5),
            RoutePoint(.5, 1., 13.5)))
        after = self.cross_boundary(MovementMode.SPRINT, z=6.76, successor=successor)
        self.assertEqual(after.action_index, 0)

    def controller_decisions(self, *, config, route=None, successor=True):
        mode = self.profiles.require(MovementMode.WALK)
        options = {"successor_route": self.successor} if successor else {}
        controller = FixedRouteController(mode.motion, config, mode_profile=mode, **options)
        controller.start(self.current if route is None else route,
                         self.frame(0, z=.5, speed=0.))
        return tuple(controller.decide(frame) for frame in (
            self.frame(1, z=5.2), self.frame(2)))

    @staticmethod
    def outcome(decision):
        return (decision.state, decision.movement, decision.reason,
                decision.progress_blocks, decision.handoff_disposition)

    def test_strict_entry_window_keeps_existing_behavior(self):
        mode = self.profiles.require(MovementMode.WALK)
        window = SegmentEntryWindow(
            (.5, 1., 5.5), (0., 1.), -.25, .25, .25, .9, 1.1,
            0., 6., math.pi, frozenset({"standing"}),
            frozenset({MovementMode.WALK}), None, None, mode.motion.profile_id)
        config = FixedRouteConfig(handoff_entry_window=window,
                                  handoff_speed_blocks_per_second=6.)
        before = self.controller_decisions(config=config, successor=False)
        after = self.controller_decisions(config=config)
        self.assertEqual(tuple(map(self.outcome, after)), tuple(map(self.outcome, before)))
        self.assertIsNot(after[-1].state, FixedRouteState.SUCCEEDED)

    def test_completion_region_keeps_existing_behavior(self):
        mode = self.profiles.require(MovementMode.WALK)
        region = GroundCompletionRegion(
            Aabb(.3, .9, 5.3, .7, 1.1, 5.7), (.5, 1., 5.5),
            1., (0, 5, 1, 0), ())
        contract = GroundRouteExecutionContract.for_completion(region, (), mode.motion.profile_id)
        route = replace(self.current, execution_contract=contract)
        config = FixedRouteConfig(handoff_speed_blocks_per_second=6.)
        before = self.controller_decisions(config=config, route=route, successor=False)
        after = self.controller_decisions(config=config, route=route)
        self.assertEqual(tuple(map(self.outcome, after)), tuple(map(self.outcome, before)))
        self.assertIsNot(after[-1].state, FixedRouteState.SUCCEEDED)

    def test_no_successor_keeps_endpoint_radius(self):
        decisions = self.controller_decisions(
            config=FixedRouteConfig(handoff_speed_blocks_per_second=6.), successor=False)
        self.assertIsNot(decisions[-1].state, FixedRouteState.SUCCEEDED)

    def test_successor_without_moving_handoff_keeps_existing_behavior(self):
        before = self.controller_decisions(config=FixedRouteConfig(), successor=False)
        after = self.controller_decisions(config=FixedRouteConfig())
        self.assertEqual(tuple(map(self.outcome, after)), tuple(map(self.outcome, before)))

    def test_successor_route_requires_fixed_route_type(self):
        mode = self.profiles.require(MovementMode.WALK)
        with self.assertRaises(ContractViolation):
            FixedRouteController(mode.motion, mode_profile=mode, successor_route=object())

    def test_successor_route_requires_shared_endpoint(self):
        mode = self.profiles.require(MovementMode.WALK)
        successor = FixedRoute("t237-disconnected", (
            RoutePoint(.5, 1., 5.6), RoutePoint(.5, 1., 13.5)))
        controller = FixedRouteController(mode.motion, mode_profile=mode,
                                          successor_route=successor)
        with self.assertRaises(ContractViolation):
            controller.start(self.current, self.frame(0, z=.5, speed=0.))


if __name__ == "__main__":
    unittest.main()
