"""准备前缀允许 JumpUp 在原高度的地面上沿墙滑行。"""
from mc2p.motion_nav.motion_solver import DEFAULT_AIR_TRANSITION_POLICIES
from dataclasses import replace
from pathlib import Path
import math
import unittest
from unittest.mock import patch

from mc2p.contracts.action_v1 import MovementV1
from mc2p.motion_nav.motion_solver import (
    AirTransitionSolveRequest,
    LandingRegion,
    MotionCommandTick,

    SolveStatus,
    load_air_transition_solver_policies,
    solve_prepared_air_transition,
)
from mc2p.motion_nav.online_motion import CandidateExecutionWindow, project_movement_command
from mc2p.motion_nav.physics_1_21 import step
from mc2p.motion_nav.physics_types import CalculationStatus, JAVA_1_21_RULESET
from tests.motion_nav.test_air_transition_solver import fixture


class JumpUpPreparationWallTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.policies = load_air_transition_solver_policies(Path(
            "config/motion-navigation/verified-height-transitions-v1.json"))

    def sliding_fixture(self, movement=MovementV1(), *, lateral_speed=.04):
        anchor, world, target = fixture('jump_up', speed=2.3)
        anchor = replace(anchor, physics_state=replace(
            anchor.physics_state, position=(.5, 64., .65),
            velocity_blocks_per_tick=(lateral_speed, -.0784000015258789, .115)))
        prefix = (MotionCommandTick(movement, anchor.physics_state.yaw_radians),)
        projected = project_movement_command(
            anchor.physics_state, movement, movement_yaw_radians=0.)
        contact = step(anchor.physics_state, projected.tick_input, world, JAVA_1_21_RULESET)
        self.assertIs(contact.status, CalculationStatus.OK)
        self.assertTrue(contact.next_state.horizontal_collision)
        self.assertTrue(contact.next_state.on_ground)
        self.assertEqual(contact.next_state.position[1], anchor.physics_state.position[1])
        self.assertGreater(math.hypot(*contact.next_state.velocity_blocks_per_tick[::2]), 0.)
        return anchor, world, target, prefix, contact

    def request(self, kind, target):
        window = CandidateExecutionWindow(12, 13)
        if kind == 'jump_gap':
            return AirTransitionSolveRequest(
                'jump_gap',
                (0, 1),
                LandingRegion(*target),
                window,
                max_candidates=12,
                max_ticks=20,
                policy=DEFAULT_AIR_TRANSITION_POLICIES['jump_gap'],
            )
        return AirTransitionSolveRequest(
            kind=kind,
            direction=(0, 1),
            landing=LandingRegion(*target),
            execution_window=window,
            policy=self.policies[kind],
            max_candidates=64,
            max_ticks=40,
        )

    def test_jumpup_sliding_prefix_solves_without_damage(self):
        for movement in (MovementV1(), MovementV1(forward=1)):
            with self.subTest(movement=movement):
                anchor, world, target, prefix, contact = self.sliding_fixture(movement)
                result = solve_prepared_air_transition(
                    anchor, world, self.request('jump_up', target), prefix)
                self.assertIs(result.status, SolveStatus.SOLVED, result.reasons)
                self.assertEqual(result.proof.maximum_expected_damage_points, 0.)
                self.assertEqual(result.proof.preparation.trajectory[-1], contact.next_state)
                self.assertTrue(result.proof.landing.contains(result.proof.exit_state))

    def test_jumpup_contact_requires_ground_and_unchanged_height(self):
        anchor, world, target, prefix, contact = self.sliding_fixture()
        for on_ground, height_delta, lateral_speed, status, reason in (
                (False, 0., .04, SolveStatus.NEEDS_STATE, "preparation_left_ground_support"),
                (True, 1.e-6, .04, SolveStatus.HARD_CONFLICT, "preparation_horizontal_collision"),
                (True, 1.e-6, 0., SolveStatus.HARD_CONFLICT, "preparation_horizontal_collision")):
            with self.subTest(on_ground=on_ground, height_delta=height_delta,
                              lateral_speed=lateral_speed):
                state = replace(contact.next_state, on_ground=on_ground,
                                position=(.54, 64. + height_delta, .7),
                                velocity_blocks_per_tick=(lateral_speed, -.0784, 0.))
                with patch("mc2p.motion_nav.motion_solver.step",
                           return_value=replace(contact, next_state=state)):
                    result = solve_prepared_air_transition(
                        anchor, world, self.request('jump_up', target), prefix)
                self.assertIs(result.status, status)
                self.assertEqual(result.reasons, (reason,))
                self.assertIsNone(result.proof)

    def test_gap_and_drop_still_reject_sliding_collision(self):
        # 严格类仍检查入口朝向，横向速度取小值以先通过该检查。
        anchor, world, _, prefix, _ = self.sliding_fixture(lateral_speed=.004)
        for kind in ('jump_gap', 'controlled_drop'):
            with self.subTest(kind=kind):
                _, _, target = fixture(kind, speed=2.3)
                result = solve_prepared_air_transition(
                    anchor, world, self.request(kind, target), prefix)
                self.assertIs(result.status, SolveStatus.HARD_CONFLICT)
                self.assertEqual(result.reasons, ("preparation_horizontal_collision",))
                self.assertIsNone(result.proof)


if __name__ == "__main__":
    unittest.main()
