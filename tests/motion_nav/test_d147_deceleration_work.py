"""D147c: spend formal-physics work on controls that can actually win."""
from dataclasses import replace
import unittest
from unittest.mock import patch

from mc2p.contracts.action_v1 import MovementV1
from mc2p.motion_nav.fixed_route import FixedRoute, FixedRouteController, FixedRouteState, RoutePoint
from mc2p.motion_nav.ground_motion import PlanarBodyState
from mc2p.motion_nav.movement_transition import MovementMode
from mc2p.motion_nav import fixed_route, safety
from mc2p.motion_nav.physics_1_21 import step
from mc2p.motion_nav.physics_adapter import PhysicsWorldView
from mc2p.motion_nav.physics_types import JAVA_1_21_RULESET, PhysicsEffect
from mc2p.motion_nav.online_motion import project_movement_command
from tests.motion_nav.test_fixed_route_walk import FlatFixture
from tests.motion_nav import test_d147_continuous_handoff as handoff_tests
from tests.motion_nav import test_b08_ground_modes as b08


class WalkingDecelerationWorkTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        b08.B08GroundModeTests.setUpClass.__func__(cls)

    def fixture(self):
        fixture = FlatFixture()
        frame = fixture.frame(0, PlanarBodyState(.5, 5.5, 0., 3.064335, 0.))
        frame = replace(frame, body=replace(frame.body, is_sprinting=True,
            velocity_blocks_per_second=(0., -1.568000030517578, 3.064335)))
        walk = self.profiles.require(MovementMode.WALK)
        controller = FixedRouteController(walk.motion, mode_profile=walk,
            entry_mode_profile=self.profiles.require(MovementMode.SPRINT))
        controller.start(FixedRoute('d147c-walk-tail', (
            RoutePoint(.5, 1., 5.5), RoutePoint(.5, 1., 8.5))), frame)
        return controller, frame, handoff_tests.ContinuousSprintHandoffTests.physics(frame)

    def test_dominated_controls_do_not_consume_the_formal_physics_budget(self):
        controller, frame, state = self.fixture()
        with patch.object(fixed_route, 'evaluate_ground_rollout',
                          wraps=fixed_route.evaluate_ground_rollout) as proof:
            decision = controller.decide(frame, physics_state=state)
        self.assertIs(decision.state, FixedRouteState.RUNNING)
        self.assertEqual(decision.movement, MovementV1(forward=1))
        self.assertEqual(proof.call_count, 1)
        self.assertLessEqual(decision.physics_steps, 12)

    def test_formally_rejected_best_control_is_not_issued(self):
        controller, frame, state = self.fixture()
        original = fixed_route.evaluate_ground_rollout
        examined = []
        def reject_first(*args, **kwargs):
            result = original(*args, **kwargs)
            examined.append((args[2], result))
            return replace(result, completed=False, failure='collision') if len(examined) == 1 else result
        with patch.object(fixed_route, 'evaluate_ground_rollout', side_effect=reject_first):
            decision = controller.decide(frame, physics_state=state)
        self.assertIs(decision.state, FixedRouteState.RUNNING)
        self.assertGreaterEqual(len(examined), 2)
        self.assertNotEqual(decision.movement, examined[0][0])
        selected = [proof for command, proof in examined[1:] if command == decision.movement]
        self.assertEqual(len(selected), 1)
        self.assertTrue(selected[0].completed)
        self.assertEqual(len(selected[0].trajectory),
                         1 + controller.config.input_lease_ticks + controller.config.maximum_recovery_ticks)

    def test_stationary_tail_preserves_every_requested_physics_state(self):
        controller, frame, initial = self.fixture()
        for effects, cooldown in (((), 0), ((PhysicsEffect('minecraft:resistance', 0, 12),), 15)):
            with self.subTest(effects=effects, cooldown=cooldown):
                state = replace(initial, status_effects=effects, jumping_cooldown_ticks=cooldown)
                frame = replace(frame, body=replace(frame.body, status_effects=effects))
                world = PhysicsWorldView(frame.world, JAVA_1_21_RULESET)
                expected = [state]
                for tick in range(32):
                    movement = MovementV1(forward=1) if tick < 2 else MovementV1()
                    state = step(state, project_movement_command(state, movement).tick_input,
                                 world, JAVA_1_21_RULESET).next_state
                    self.assertIsNotNone(state)
                    expected.append(state)
                with patch.object(safety, 'physics_step', wraps=safety.physics_step) as physics:
                    actual = safety.evaluate_ground_rollout(frame, expected[0], MovementV1(forward=1),
                        control_ticks=2, tail_ticks=30, minimum_support=.8)
                self.assertTrue(actual.completed)
                self.assertEqual(actual.trajectory, tuple(expected))
                self.assertEqual(actual.physics_steps, physics.call_count)
                self.assertLess(physics.call_count, 32)
                if cooldown:
                    self.assertGreaterEqual(physics.call_count, effects[0].duration_ticks + 1)

if __name__ == '__main__':
    unittest.main()
