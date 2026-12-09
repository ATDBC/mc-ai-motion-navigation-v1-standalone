"""D121 component proof tests; no worker handoff or production admission."""
from mc2p.motion_nav.motion_solver import (
    DEFAULT_AIR_TRANSITION_POLICIES,

)
from dataclasses import replace
import math
import unittest

from mc2p.contracts.common import ContractViolation
from mc2p.motion_nav.motion_chain import (
    FallbackCandidate, FallbackYawMode,
    preserve_current_neutral_fallback, validate_fallback_candidates,
)
from mc2p.motion_nav.motion_solver import (
    AirTransitionSolveRequest,
    LandingRegion,
    SolveStatus,
)
from mc2p.motion_nav.online_motion import CandidateExecutionWindow
from mc2p.motion_nav.physics_1_21 import step
from mc2p.motion_nav.physics_adapter import PhysicsWorldView
from mc2p.motion_nav.physics_types import CalculationStatus, JAVA_1_21_RULESET, TickInput


class D121CommittedMainSuffixTests(unittest.TestCase):
    @staticmethod
    def _narrow_landing_request():
        from tests.motion_nav.test_b10_gap_solver import fixture
        from mc2p.motion_nav.world_model import (
            BlockGeometry, ObservationStamp, WorldKnowledge,
        )
        anchor, _, target, _ = fixture()
        anchor = replace(anchor, physics_state=replace(
            anchor.physics_state, position=(.5, 64., 1.1),
            velocity_blocks_per_tick=(0., -.0784000015258789, .1)))
        knowledge = WorldKnowledge(anchor.session)
        stamp = ObservationStamp(anchor.session, 0, 0, "d121-default-regression", 0)
        knowledge.confirm_air(stamp, tuple(
            (x, y, z) for x in range(-4, 5) for y in range(40, 71)
            for z in range(-4, 6)))
        blocks = {(x, 63, z): BlockGeometry.full_cube("minecraft:stone")
                  for x in range(-4, 5) for z in range(-4, 1)}
        blocks[(0, 63, 2)] = BlockGeometry.full_cube("minecraft:stone")
        knowledge.observe_blocks(stamp, blocks)
        return anchor, PhysicsWorldView(knowledge.view(), JAVA_1_21_RULESET), AirTransitionSolveRequest(
            'jump_gap',
            (0, 1),
            LandingRegion(*target),
            CandidateExecutionWindow(11, 12),
            max_candidates=12,
            max_ticks=20,
            policy=DEFAULT_AIR_TRANSITION_POLICIES['jump_gap'],
        )

    def test_default_gap_request_rejects_a_required_committed_suffix(self):
        from mc2p.motion_nav.motion_solver import solve_air_transition
        anchor, world, request = self._narrow_landing_request()
        result = solve_air_transition(anchor, world, request)
        self.assertIs(result.status, SolveStatus.NO_SOLUTION_WITHIN_SEARCH,
                      (result.status, result.reasons))
        self.assertIn("release_recovery_not_safe", result.reasons)


    def test_legacy_immediate_tails_stay_immediate(self):
        from tests.motion_nav.test_b10_gap_solver import fixture
        from mc2p.motion_nav.motion_solver import solve_air_transition
        anchor, world, target, _ = fixture()
        proof = solve_air_transition(anchor, world, AirTransitionSolveRequest(
            'jump_gap',
            (0, 1),
            LandingRegion(*target),
            CandidateExecutionWindow(11, 12),
            max_candidates=12,
            max_ticks=20,
            policy=DEFAULT_AIR_TRANSITION_POLICIES['jump_gap'],
        )).proof
        self.assertTrue(all(tail.boundary_index == tail.recovery_boundary_index
                            for tail in proof.fallback_tails))
        self.assertTrue(all(tail.boundary_index == tail.recovery_boundary_index
                            for variant in proof.delayed_start_variants
                            for tail in variant.fallback_tails))


class D121OnlineSolverFallbackTests(unittest.TestCase):


    def test_online_result_binds_primary_delayed_and_revalidated_fallbacks(self):
        from tests.motion_nav.test_b10_gap_solver import fixture
        from mc2p.motion_nav.motion_solver import (
            revalidate_gap_motion,
            solve_air_transition,
        )
        anchor, world, target, _ = fixture()
        request = AirTransitionSolveRequest(
            'jump_gap',
            (0, 1),
            LandingRegion(*target),
            CandidateExecutionWindow(11, 12),
            max_candidates=12,
            max_ticks=20,
            policy=DEFAULT_AIR_TRANSITION_POLICIES['jump_gap'],
        )
        solved = solve_air_transition(anchor, world, request)
        self.assertIs(solved.status, SolveStatus.SOLVED)
        proof = solved.proof
        self.assertEqual(len(proof.fallback_tails), len(proof.trajectory))
        self.assertTrue(all(tail.candidate.candidate_id == "neutral"
                            for tail in proof.fallback_tails))
        self.assertTrue(all(
            len(variant.fallback_tails) == len(variant.trajectory)
            and all(tail.candidate.candidate_id == "neutral"
                    for tail in variant.fallback_tails)
            for variant in proof.delayed_start_variants))

        refreshed = revalidate_gap_motion(
            proof, anchor, world, CandidateExecutionWindow(11, 12))
        self.assertIs(refreshed.status, SolveStatus.SOLVED)
        self.assertEqual(refreshed.proof.fallback_candidates,
                         proof.fallback_candidates)
        self.assertEqual(len(refreshed.proof.fallback_tails),
                         len(refreshed.proof.trajectory))


    def test_online_result_rejects_missing_fallback_dependency_or_extra_damage(self):
        from tests.motion_nav.test_b10_gap_solver import fixture
        from mc2p.motion_nav.motion_solver import solve_air_transition
        anchor, world, target, _ = fixture()
        solved = solve_air_transition(anchor, world, AirTransitionSolveRequest(
            'jump_gap',
            (0, 1),
            LandingRegion(*target),
            CandidateExecutionWindow(11, 12),
            max_candidates=12,
            max_ticks=20,
            policy=DEFAULT_AIR_TRANSITION_POLICIES['jump_gap'],
        ))
        proof = solved.proof
        dependency = proof.fallback_tails[0].dependencies[0]
        with self.assertRaises(ContractViolation):
            replace(proof, world_dependencies=tuple(
                value for value in proof.world_dependencies if value != dependency))
        damaged = replace(
            proof.fallback_tails[0],
            expected_damage_points=proof.maximum_expected_damage_points + 1.0)
        with self.assertRaises(ContractViolation):
            replace(proof, fallback_tails=(damaged,) + proof.fallback_tails[1:])


    def test_primary_and_delayed_fallback_tails_cannot_move_between_boundaries(self):
        from tests.motion_nav.test_b10_gap_solver import fixture
        from mc2p.motion_nav.motion_solver import solve_air_transition
        anchor, world, target, _ = fixture()
        proof = solve_air_transition(anchor, world, AirTransitionSolveRequest(
            'jump_gap',
            (0, 1),
            LandingRegion(*target),
            CandidateExecutionWindow(11, 12),
            max_candidates=12,
            max_ticks=20,
            policy=DEFAULT_AIR_TRANSITION_POLICIES['jump_gap'],
        )).proof
        primary = proof.fallback_tails
        moved = (replace(primary[1], boundary_index=0, recovery_boundary_index=0),
                 replace(primary[0], boundary_index=1, recovery_boundary_index=1), *primary[2:])
        with self.assertRaises(ContractViolation):
            replace(proof, fallback_tails=moved)

        delayed = proof.delayed_start_variants[0]
        tails = delayed.fallback_tails
        moved = (replace(tails[1], boundary_index=0, recovery_boundary_index=0),
                 replace(tails[0], boundary_index=1, recovery_boundary_index=1), *tails[2:])
        with self.assertRaises(ContractViolation):
            replace(delayed, fallback_tails=moved)

    def test_legacy_neutral_preserves_each_turning_exit_state_yaw(self):
        from tests.motion_nav.test_b10_gap_solver import fixture
        from mc2p.motion_nav.motion_solver import solve_air_transition
        anchor, world, target, _ = fixture()
        request = AirTransitionSolveRequest(
            'jump_gap',
            (0, 1),
            LandingRegion(*target),
            CandidateExecutionWindow(11, 12),
            exit_direction=(1, 0),
            exit_motion_ticks=1,
            max_candidates=12,
            max_ticks=20,
            policy=DEFAULT_AIR_TRANSITION_POLICIES['jump_gap'],
        )
        proof = solve_air_transition(anchor, world, request).proof
        tail = proof.fallback_tails[-1]

        current = proof.trajectory[-1]
        maximum_fall = current.fall_distance_blocks
        settled = False
        for recovery_tick in range(2 * request.recovery_horizon_ticks):
            if recovery_tick >= request.recovery_horizon_ticks and not settled:
                break
            command = TickInput(0., 0., False, False, False,
                                current.yaw_radians)
            calculated = step(current, command, world, JAVA_1_21_RULESET)
            self.assertIs(calculated.status, CalculationStatus.OK)
            current = calculated.next_state
            maximum_fall = max(maximum_fall, current.fall_distance_blocks)
            speed = (current.velocity_blocks_per_tick[0] ** 2
                     + current.velocity_blocks_per_tick[2] ** 2) ** .5
            if current.on_ground and speed <= .01 + 1.e-9:
                settled = True
            if current.on_ground and speed <= 1.e-9:
                break

        self.assertEqual(tail.trajectory[-1], current)
        self.assertTrue(all(
            value.movement_yaw_radians == tail.trajectory[index].yaw_radians
            for index, value in enumerate(tail.inputs)))
        self.assertIs(tail.candidate.yaw_mode,
                      FallbackYawMode.PRESERVE_CURRENT)


    def test_preserve_current_yaw_has_one_canonical_placeholder(self):
        for yaw in (.5, -0.0):
            with self.subTest(yaw=yaw), self.assertRaises(ContractViolation):
                FallbackCandidate(
                    "bad-placeholder", TickInput(0., 0., False, False, False, yaw),
                    yaw_mode=FallbackYawMode.PRESERVE_CURRENT)
        canonical = preserve_current_neutral_fallback()
        self.assertEqual(canonical.tick_input.movement_yaw_radians, 0.)
        with self.assertRaises(ContractViolation):
            validate_fallback_candidates((
                canonical, replace(canonical, candidate_id="same-runtime-control"),
            ))

    def test_standard_fallback_tail_requires_grounded_zero_speed_terminal(self):
        from tests.motion_nav.test_b10_gap_solver import fixture
        from mc2p.motion_nav.motion_solver import solve_air_transition
        anchor, world, target, _ = fixture()
        proof = solve_air_transition(anchor, world, AirTransitionSolveRequest(
            'jump_gap',
            (0, 1),
            LandingRegion(*target),
            CandidateExecutionWindow(11, 12),
            max_candidates=12,
            max_ticks=20,
            policy=DEFAULT_AIR_TRANSITION_POLICIES['jump_gap'],
        )).proof
        tail = proof.fallback_tails[-1]
        terminal = tail.trajectory[-1]
        mutations = (
            replace(terminal, on_ground=False),
            replace(terminal, velocity_blocks_per_tick=(
                .01, terminal.velocity_blocks_per_tick[1], 0.)),
        )
        for mutation in mutations:
            with self.subTest(mutation=mutation), self.assertRaises(ContractViolation):
                replace(tail, trajectory=tail.trajectory[:-1] + (mutation,))


if __name__ == "__main__":
    unittest.main()
