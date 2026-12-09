"""Recovery output reaches the real input boundary on the impulse's first tick."""
from dataclasses import replace
import math
import unittest
from unittest.mock import patch

from mc2p.contracts.action_v1 import MovementV1
from mc2p.motion_nav.body_control import BodyControlPhase
from mc2p.motion_nav.recovery import recovery_tick_input
from tests.sim.backend import CalculatorBackend, Perturbations
from tests.sim.continuity_courses import all_courses, course_scene
from tests.sim.runner import LatencyMotionWorker, Scenario, run


class RecoveryWiringTests(unittest.TestCase):
    def test_grounded_upward_impulse_executes_queried_direction_immediately(self):
        course = next(c for c in all_courses() if c.name == 'flat')
        queries, issued = [], []

        def query(state, world, **kwargs):
            result = recovery_tick_input(state, world, **kwargs)
            queries.append((state, result))
            return result

        class RecordingBackend(CalculatorBackend):
            def step(self, action, deadline, **kwargs):
                issued.append((self.movement_tick + 1, action))
                return super().step(action, deadline, **kwargs)

        scenario = Scenario(
            course.name, course_scene(course), course.start, course.goal,
            yaw_degrees=course.yaw_degrees, max_ticks=600,
            damage_points=course.damage_budget,
            perturbations=Perturbations(impulses={5: (.4, .36, 0.)}),
        )
        with patch('mc2p.motion_nav.recovery.recovery_tick_input', side_effect=query):
            result = run(scenario, motion_factory=LatencyMotionWorker,
                         backend_factory=RecordingBackend)
        state, (movement, yaw, choice) = next(item for item in queries
                                               if item[0].movement_tick_id == 5)
        self.assertTrue(state.on_ground)
        self.assertGreater(state.velocity_blocks_per_tick[1], 0.)
        self.assertTrue(choice.acceptable)
        self.assertNotEqual(movement, MovementV1())
        self.assertIsNotNone(yaw)
        action = next(action for tick, action in issued if tick == 6)
        self.assertEqual(action.movement, movement)
        self.assertAlmostEqual(state.yaw_radians + math.radians(action.look.yaw_delta_degrees), yaw)
        self.assertEqual(result.outcome, 'success', result.reason)
        self.assertEqual(result.damage, 0.)
        self.assertEqual(result.violations, [])

    def test_cancelled_step_uses_query_without_finishing_its_body_early(self):
        from mc2p.motion_nav.actions.contracts import ControllerTickContext
        from mc2p.motion_nav.actions.step import StepController
        from mc2p.motion_nav.step_transition import StepState
        from tests.motion_nav.test_b07_step_transition import frame, profile, step_world, surfaces
        from tests.motion_nav.test_navigation_session import _ground_anchor

        world = step_world()
        start, end = surfaces(world)
        initial = frame(world, 0, start.position)
        controller = StepController(profile())
        controller.start(start, end, initial)
        controller.request_cancel()
        current = frame(world, 1, start.position, velocity=(2., 0., 0.))
        current = replace(current, body=replace(current.body, health_points=20.))
        context = ControllerTickContext(
            None, 0, current, True, _ground_anchor(current), None, True, None,
            None, None, None, None, None, None,
            remaining_damage_points=2., preferred_supports=frozenset({(1, 0, 0)}),
        )
        with patch('mc2p.motion_nav.actions.step.recovery_tick_input',
                   return_value=(MovementV1(forward=1), 0., None)) as query:
            decision = controller.decide_tick(context)
        self.assertEqual(controller.state, StepState.CANCELLING)
        self.assertFalse(decision.advance)
        self.assertEqual(decision.movement, MovementV1(forward=1))
        self.assertEqual(decision.input_lease_ticks, 1)
        self.assertEqual(decision.body_phase, BodyControlPhase.ENTRY_RECOVERY)
        self.assertEqual(query.call_args.args[0], context.state_anchor.physics_state)
        self.assertEqual(query.call_args.kwargs['remaining_damage_points'], 2.)


if __name__ == '__main__':
    unittest.main()
