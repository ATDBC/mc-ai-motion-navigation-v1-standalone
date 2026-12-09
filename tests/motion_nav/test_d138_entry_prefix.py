"""Select the earliest jump entry that leaves enough delivery ticks."""
from mc2p.motion_nav.motion_solver import DEFAULT_AIR_TRANSITION_POLICIES
from dataclasses import replace
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from mc2p.contracts.action_v1 import MovementV1
from mc2p.motion_nav.motion_coordination import MotionRouteCoordinator
from mc2p.motion_nav.online_motion import ProjectionStatus
from mc2p.motion_nav.physics_types import CalculationStatus
from scripts.d138_continuity_baseline import continuity_metrics
from tests.motion_nav.test_b10_gap_solver import fixture
from tests.sim.continuity_courses import all_courses, course_scene
from tests.sim.runner import Scenario, run


class D138EntryPrefixTests(unittest.TestCase):
    def test_steps_up_completes_without_stopping_before_jumps(self):
        course = next(course for course in all_courses() if course.name == "steps-up")
        result = run(Scenario(
            course.name, course_scene(course), course.start, course.goal,
            yaw_degrees=course.yaw_degrees, max_ticks=600,
        ))
        self.assertEqual(result.outcome, "success", result.reason)
        self.assertEqual(result.damage, 0.)
        self.assertEqual(result.violations, [])
        self.assertEqual(continuity_metrics(result.trace)["steps_stopped"], 0)

    def selected_prefix_length(self, delivery_ticks, offsets, kind='jump_gap'):
        anchor, world, _, _ = fixture()
        sx, sy, sz = anchor.physics_state.position
        upcoming = object()
        owner = SimpleNamespace(
            _upcoming_gap_index=lambda: 1,
            route=SimpleNamespace(action_route=SimpleNamespace(actions=(None, upcoming))),
            air_transition_policies={kind: DEFAULT_AIR_TRANSITION_POLICIES['jump_gap']},
            _delivery_ticks=delivery_ticks,
            _submit_action=Mock(),
            _pending_connection=None,
        )
        spec = SimpleNamespace(
            entry_observation=lambda *_: None,
            solve_kind=kind,
            solve_geometry=lambda *_: SimpleNamespace(start=(sx, sy, sz)),
        )
        predicted = [SimpleNamespace(
            status=CalculationStatus.OK,
            next_state=replace(anchor.physics_state, position=(sx + offset, sy, sz),
                               velocity_blocks_per_tick=(0., 0., 0.),
                               on_ground=True, horizontal_collision=False),
        ) for offset in offsets]
        decision = SimpleNamespace(submit_input=True, look=None, movement=MovementV1())
        with patch("mc2p.motion_nav.motion_coordination.action_spec", return_value=spec), patch(
                "mc2p.motion_nav.motion_coordination.project_movement_command",
                return_value=SimpleNamespace(status=ProjectionStatus.READY, tick_input=object())), patch(
                "mc2p.motion_nav.motion_coordination.step", side_effect=predicted):
            MotionRouteCoordinator._prepare_upcoming_from_applied_state(
                owner, decision, anchor, world,
            )
        if not owner._submit_action.called:
            return None
        owner._submit_action.assert_called_once()
        return len(owner._submit_action.call_args.kwargs["entry_prefix"])

    def test_selects_first_eligible_prefix_with_delivery_margin(self):
        # Background kinds retain their declared minimum: JumpGap three, drop four.
        for delivery_ticks, offsets, expected in (
                (1, (.3, .15, .1, .05, .02), 3),
                (3, (.3, .15, .1, .05, .02), 3),
                (3, (.3, .15, .3, .05, .02), 4),
                (5, (.3, .15, .1, .05, .02), 5)):
            with self.subTest(delivery_ticks=delivery_ticks, offsets=offsets):
                self.assertEqual(self.selected_prefix_length(delivery_ticks, offsets), expected)
        self.assertEqual(self.selected_prefix_length(
            1, (.3, .15, .1, .05, .02), 'controlled_drop'), 4)

    def test_falls_back_to_last_eligible_prefix_when_margin_is_unavailable(self):
        for delivery_ticks, offsets, expected in (
                (3, (.3, .15, .3, .3, .3), 2),
                (5, (.3, .15, .1, .05, .3), 4),
                (1, (.3, .3, .3, .3, .3), None)):
            with self.subTest(delivery_ticks=delivery_ticks, offsets=offsets):
                self.assertEqual(self.selected_prefix_length(delivery_ticks, offsets), expected)


if __name__ == "__main__":
    unittest.main()
