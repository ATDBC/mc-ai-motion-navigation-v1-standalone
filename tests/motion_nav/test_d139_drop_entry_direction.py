"""受控下落可沿用停稳机制恢复入口；跨隙仍检查速度方向。"""
from dataclasses import replace
import math
from pathlib import Path
import unittest

from mc2p.motion_nav import motion_solver as solver
from mc2p.motion_nav.online_motion import CandidateExecutionWindow
from mc2p.motion_nav.physics_1_21 import step
from mc2p.motion_nav.physics_types import CalculationStatus, JAVA_1_21_RULESET, TickInput
from tests.motion_nav import test_air_transition_solver as air_cases
from tests.sim.continuity_courses import all_courses, course_scene
from tests.sim.runner import LatencyMotionWorker, Scenario, run


class DropEntryDirectionTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.policies = solver.load_air_transition_solver_policies(Path(
            "config/motion-navigation/verified-height-transitions-v1.json"))

    def entry(self, kind, direction, degrees):
        anchor, world, target = air_cases.fixture(kind, direction, speed=1.5)
        dx, dz = direction
        angle = math.radians(degrees)
        state = anchor.physics_state
        anchor = replace(anchor, physics_state=replace(state, velocity_blocks_per_tick=(
            .075 * (dx * math.cos(angle) - dz * math.sin(angle)),
            state.velocity_blocks_per_tick[1],
            .075 * (dz * math.cos(angle) + dx * math.sin(angle)),
        )))
        request = solver.AirTransitionSolveRequest(
            kind,
            direction,
            solver.LandingRegion(*target),
            CandidateExecutionWindow(11, 12),
            policy=self.policies[kind],
            max_ticks=80,
        )
        return anchor, world, request

    def test_drop_off_direction_entry_can_settle_then_solve_with_complete_starts(self):
        kind = 'controlled_drop'
        self.assertTrue(solver.entry_state_can_settle(kind))
        for direction in ((0, 1), (1, 0), (0, -1), (-1, 0)):
            for degrees in (51., 90.):
                with self.subTest(direction=direction, degrees=degrees):
                    anchor, world, request = self.entry(kind, direction, degrees)
                    rejected = solver.solve_air_transition(anchor, world, request)
                    self.assertIs(rejected.status, solver.SolveStatus.NEEDS_STATE)
                    self.assertEqual(rejected.reasons, ("entry_velocity_direction",))
                    # 真实物理推进停稳过程，不直接把速度改成零。
                    state = anchor.physics_state
                    for _ in range(3):
                        moved = step(state, TickInput(0., 0., False, False, False,
                                                     state.yaw_radians), world, JAVA_1_21_RULESET)
                        self.assertIs(moved.status, CalculationStatus.OK)
                        state = moved.next_state
                        self.assertTrue(state.on_ground)
                    settled = replace(anchor, movement_tick_id=state.movement_tick_id,
                                      physics_state=state)
                    first = state.movement_tick_id + 1
                    request = replace(request, execution_window=CandidateExecutionWindow(first, first + 2))
                    result = solver.solve_air_transition(settled, world, request)
                    self.assertIs(result.status, solver.SolveStatus.SOLVED, result.reasons)
                    self.assertEqual(result.proof.maximum_expected_damage_points, 0.)
                    for tick in range(first, first + 3):
                        variant = result.proof.start_variant(tick)
                        self.assertIsNotNone(variant)
                        self.assertTrue(request.landing.contains(variant.exit_state))
                        self.assertEqual(len(variant.fallback_tails), len(variant.trajectory))

    def test_jump_gap_still_rejects_the_same_off_direction_entry_states(self):
        kind = 'jump_gap'
        self.assertTrue(solver.entry_state_can_settle(kind))
        for direction in ((0, 1), (1, 0), (0, -1), (-1, 0)):
            for degrees in (51., 90.):
                with self.subTest(direction=direction, degrees=degrees):
                    anchor, world, request = self.entry(kind, direction, degrees)
                    drop_anchor, _, _ = self.entry('controlled_drop',
                                                   direction, degrees)
                    self.assertEqual(anchor.physics_state, drop_anchor.physics_state)
                    rejected = solver.check_motion_entry(anchor, world, request)
                    self.assertIsNotNone(rejected)
                    self.assertIs(rejected.status, solver.SolveStatus.NEEDS_STATE)
                    self.assertEqual(rejected.reasons, ("entry_velocity_direction",))

    def test_modeled_irregular_field_recovers_drop_direction_and_reaches_goal(self):
        course = next(c for c in all_courses() if c.name == "irregular-field")
        result = run(Scenario(course.name, course_scene(course), course.start, course.goal,
                              yaw_degrees=course.yaw_degrees, max_ticks=600,
                              damage_points=course.damage_budget), motion_factory=LatencyMotionWorker)
        self.assertEqual(result.outcome, "success", result.reason)
        self.assertEqual(result.damage, 0.)
        self.assertEqual(result.violations, [])
        settling = [row for row in result.trace
                    if row["session_reason"] == "settling_verified_motion_entry"]
        self.assertTrue(settling)
        for row in settling:
            self.assertEqual(row["action_kind"], "ControlledDropSegment")
            self.assertTrue(row["on_ground"])
            self.assertEqual(row["sampled_input"]["forward"], 0.)
            self.assertEqual(row["sampled_input"]["strafe"], 0.)
            self.assertFalse(row["sampled_input"]["jump"])


if __name__ == "__main__":
    unittest.main()
