"""D139：受控下落扩大窗口，保留碰撞和伤害边界。"""
from mc2p.motion_nav.motion_risk import TaskDamageBudget
from dataclasses import replace
from pathlib import Path
import unittest
from unittest.mock import patch

from mc2p.contracts.common import ContractViolation
from mc2p.motion_nav import motion_solver as solver
from mc2p.motion_nav.motion_risk import TaskDamageBudget
from mc2p.motion_nav.online_motion import CandidateExecutionWindow
from tests.motion_nav import test_air_transition_solver as air_cases
from tests.motion_nav import test_continuous_descent as descent_cases
from tests.motion_nav import test_d138_entry_prefix as prefix_cases
from tests.motion_nav import test_d138_jumpup_wall_prelude as wall_cases
from tests.motion_nav import test_d139_jumpup_preparation_wall as preparation_cases
from tests.motion_nav import test_d139_jumpup_start_window as window_cases


class DropStartWindowTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.policies = solver.load_air_transition_solver_policies(Path(
            "config/motion-navigation/verified-height-transitions-v1.json"))

    def request(self, target, *, budget=TaskDamageBudget()):
        return solver.AirTransitionSolveRequest(
            'controlled_drop',
            (0, 1),
            solver.LandingRegion(*target),
            CandidateExecutionWindow(11, 13),
            damage_budget=budget,
            policy=self.policies['controlled_drop'],
            max_ticks=80,
        )

    def solve(self):
        anchor, world, target = air_cases.fixture('controlled_drop')
        request = self.request(target)
        return solver.solve_air_transition(anchor, world, request)

    def assert_complete_variants(self, proof, budget):
        for tick in range(proof.execution_window.earliest_start_tick,
                          proof.execution_window.latest_start_tick + 1):
            with self.subTest(start_tick=tick):
                variant = proof.start_variant(tick)
                self.assertIsNotNone(variant)
                self.assertEqual(len(variant.trajectory), len(proof.commands) + 1)
                self.assertEqual(len(variant.tick_inputs), len(proof.commands))
                self.assertEqual(len(variant.fallback_tails), len(variant.trajectory))
                self.assertEqual(variant.release_safe_command_indices, tuple(range(len(proof.commands))))
                self.assertTrue(proof.landing.contains(variant.exit_state))
                self.assertLessEqual(solver._trajectory_damage_points(variant.trajectory), budget)
                self.assertTrue(all(t.expected_damage_points <= budget for t in variant.fallback_tails))

    def test_requested_three_ticks_all_have_complete_proofs(self):
        helper = window_cases.JumpUpStartWindowTests()
        helper.policies = self.policies
        helper.addCleanup = self.addCleanup
        _, job, _, _ = helper.owner('controlled_drop')
        self.assertEqual(job.request.execution_window, CandidateExecutionWindow(11, 13))
        with self.assertRaises(ContractViolation):
            replace(job.request, execution_window=CandidateExecutionWindow(11, 14))
        result = self.solve()
        self.assertIs(result.status, solver.SolveStatus.SOLVED, result.reasons)
        self.assertEqual(result.proof.execution_window, CandidateExecutionWindow(11, 13))
        self.assert_complete_variants(result.proof, 0.)

    def test_third_start_failure_truncates_to_two_complete_starts(self):
        original = solver._replay_verified_commands
        visited = []

        def replay(*args, **kwargs):
            visited.append(kwargs["start_tick"])
            if kwargs["start_tick"] == 13:
                return None, solver.SolveResult(solver.SolveStatus.NO_SOLUTION_WITHIN_SEARCH,
                                               reasons=("injected_late_failure",))
            return original(*args, **kwargs)

        with patch.object(solver, "_replay_verified_commands", side_effect=replay):
            result = self.solve()
        self.assertIs(result.status, solver.SolveStatus.SOLVED, result.reasons)
        self.assertEqual(visited, [12, 13])
        self.assertEqual(result.proof.execution_window, CandidateExecutionWindow(11, 12))
        self.assertIsNone(result.proof.start_variant(13))
        self.assert_complete_variants(result.proof, 0.)

    def test_second_start_failure_does_not_leave_one_start(self):
        with patch.object(solver, "_replay_verified_commands", return_value=(None,
                solver.SolveResult(solver.SolveStatus.NEEDS_WORLD, reasons=("missing",),
                                   missing_cells=((0, 62, 1),)))):
            result = self.solve()
        self.assertIs(result.status, solver.SolveStatus.NEEDS_WORLD)
        self.assertIsNone(result.proof)

    def test_drop_wall_contact_is_rejected_in_delayed_prelude(self):
        helper = wall_cases.JumpUpWallPreludeTests()
        anchor, world, _ = helper.wall_contact_fixture()
        _, _, target = air_cases.fixture('controlled_drop')
        variants, _, _, failure = solver._prove_delayed_starts(
            anchor, (), world, self.request(target))
        self.assertEqual(variants, ())
        self.assertEqual(failure.reasons, ("start_window_neutral_prelude_not_safe",))

    def test_drop_wall_contact_is_rejected_in_preparation(self):
        helper = preparation_cases.JumpUpPreparationWallTests()
        anchor, world, _, prefix, _ = helper.sliding_fixture(lateral_speed=.004)
        _, _, target = air_cases.fixture('controlled_drop')
        request = replace(self.request(target), execution_window=CandidateExecutionWindow(12, 14))
        result = solver.solve_prepared_air_transition(anchor, world, request, prefix)
        self.assertIs(result.status, solver.SolveStatus.HARD_CONFLICT)
        self.assertEqual(result.reasons, ("preparation_horizontal_collision",))
        self.assertIsNone(result.proof)

    def test_four_block_drop_respects_damage_budget_for_every_start(self):
        anchor, world = descent_cases.world_and_anchor(direct_height=4)
        request = self.request((.3, .7, 1.3, 1.7, 60.))
        rejected = solver.solve_air_transition(anchor, world, request)
        self.assertIs(rejected.status, solver.SolveStatus.NO_SOLUTION_WITHIN_SEARCH)
        self.assertEqual(rejected.reasons[0], "damage_budget_exceeded")
        allowed = replace(request, damage_budget=TaskDamageBudget("drop-four", 2.))
        result = solver.solve_air_transition(anchor, world, allowed)
        self.assertIs(result.status, solver.SolveStatus.SOLVED, result.reasons)
        self.assertEqual(result.proof.execution_window, CandidateExecutionWindow(11, 13))
        self.assertEqual(result.proof.maximum_expected_damage_points, 1.)
        self.assert_complete_variants(result.proof, 2.)
        for tick in (11, 12, 13):
            self.assertEqual(solver._trajectory_damage_points(
                result.proof.start_variant(tick).trajectory), 1.)

    def test_moving_prewarm_uses_four_tick_margin_and_keeps_bounded_fallback(self):
        helper = prefix_cases.D138EntryPrefixTests()
        for delivery, offsets, expected in (
                (1, (.3, .15, .1, .05, .02), 4),
                (3, (.3, .15, .1, .05, .02), 4),
                (5, (.3, .15, .1, .05, .02), 5),
                (1, (.3, .15, .3, .3, .3), 2)):
            with self.subTest(delivery=delivery, offsets=offsets):
                self.assertEqual(helper.selected_prefix_length(
                    delivery, offsets, 'controlled_drop'), expected)

    def test_jump_gap_window_remains_two_ticks(self):
        self.assertEqual(solver.maximum_start_ticks('jump_gap'), 2)
        with self.assertRaises(ContractViolation):
            solver.AirTransitionSolveRequest(
                'jump_gap',
                (0, 1),
                solver.LandingRegion(.3, .7, 2.3, 2.7, 64.),
                CandidateExecutionWindow(11, 13),
                policy=self.policies['jump_gap'],
            )


if __name__ == "__main__":
    unittest.main()
