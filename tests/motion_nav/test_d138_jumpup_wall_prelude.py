"""JumpUp 迟到前奏允许有支撑的贴墙停止；其他动作保留碰撞拒绝。"""
from mc2p.motion_nav.motion_solver import DEFAULT_AIR_TRANSITION_POLICIES
from dataclasses import replace
from pathlib import Path
import unittest

from mc2p.contracts.action_v1 import MovementV1
from mc2p.motion_nav.motion_solver import (
    AirTransitionSolveRequest,
    LandingRegion,

    SolveStatus,
    _prove_delayed_starts,
    load_air_transition_solver_policies,
    solve_air_transition,
)
from mc2p.motion_nav.online_motion import (
    CandidateExecutionWindow, project_movement_command,
)
from mc2p.motion_nav.physics_1_21 import step
from mc2p.motion_nav.physics_types import CalculationStatus, JAVA_1_21_RULESET
from tests.motion_nav.test_air_transition_solver import fixture


class JumpUpWallPreludeTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.policies = load_air_transition_solver_policies(Path(
            "config/motion-navigation/verified-height-transitions-v1.json"
        ))

    def wall_contact_fixture(self):
        anchor, world, target = fixture('jump_up', speed=2.3)
        # 台阶侧面在 z=1，身体前沿在 .95；松键滑行一 tick 就会贴墙。
        anchor = replace(anchor, physics_state=replace(
            anchor.physics_state, position=(.5, 64., .65),
        ))
        projected = project_movement_command(
            anchor.physics_state, MovementV1(), movement_yaw_radians=0.,
        )
        coast = step(anchor.physics_state, projected.tick_input, world, JAVA_1_21_RULESET)
        self.assertIs(coast.status, CalculationStatus.OK)
        self.assertTrue(coast.next_state.horizontal_collision)
        self.assertTrue(coast.next_state.on_ground)
        self.assertEqual(coast.next_state.position[1], anchor.physics_state.position[1])
        return anchor, world, target

    def request(self, kind, target):
        return AirTransitionSolveRequest(
            kind=kind,
            direction=(0, 1),
            landing=LandingRegion(*target),
            execution_window=CandidateExecutionWindow(11, 12),
            policy=self.policies[kind],
            max_candidates=64,
            max_ticks=40,
        )

    def test_jump_up_solves_after_one_tick_neutral_wall_contact_without_damage(self):
        anchor, world, target = self.wall_contact_fixture()
        result = solve_air_transition(
            anchor, world, self.request('jump_up', target),
        )
        self.assertIs(result.status, SolveStatus.SOLVED)
        self.assertEqual(result.proof.maximum_expected_damage_points, 0.)
        delayed = result.proof.start_variant(12)
        self.assertIsNotNone(delayed)
        self.assertTrue(delayed.entry_state.horizontal_collision)
        self.assertTrue(delayed.entry_state.on_ground)
        self.assertTrue(result.proof.landing.contains(delayed.exit_state))

    def test_gap_and_drop_delayed_preludes_still_reject_horizontal_collision(self):
        anchor, world, target = self.wall_contact_fixture()
        solved = solve_air_transition(
            anchor, world, self.request('jump_up', target),
        )
        self.assertIs(solved.status, SolveStatus.SOLVED)
        for kind in ('jump_gap', 'controlled_drop'):
            with self.subTest(kind=kind):
                _, _, landing = fixture(kind, speed=2.3)
                request = (AirTransitionSolveRequest(
                    'jump_gap',
                    (0, 1),
                    LandingRegion(*landing),
                    CandidateExecutionWindow(11, 12),
                    max_candidates=12,
                    max_ticks=20,
                    policy=DEFAULT_AIR_TRANSITION_POLICIES['jump_gap'],
                ) if kind == 'jump_gap' else self.request(kind, landing))
                # 单独验证共用前奏检查：碰撞必须在回放主动作之前被拒绝。
                variants, _, _, failure = _prove_delayed_starts(
                    anchor, solved.proof.commands, world, request,
                )
                self.assertEqual(variants, ())
                self.assertIs(failure.status, SolveStatus.NO_SOLUTION_WITHIN_SEARCH)
                self.assertEqual(failure.reasons, ("start_window_neutral_prelude_not_safe",))


if __name__ == "__main__":
    unittest.main()
