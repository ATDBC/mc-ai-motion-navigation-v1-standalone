"""A lateral JumpUp entry can land before walking around the corner."""
from __future__ import annotations

from dataclasses import replace
import pickle
import unittest
from unittest.mock import patch

from mc2p.contracts.action_v1 import MovementV1
from mc2p.contracts.behavior import BehaviorProfileV0
from mc2p.contracts.common import ContractViolation
from mc2p.contracts.reset import ResetRequestV0
from mc2p.motion_nav import motion_solver
from mc2p.motion_nav.action_route import JumpUpSegment, WalkSegment
from mc2p.motion_nav.motion_coordination import (
    GapPreparationStatus, prepare_planned_air_transition,
)
from mc2p.motion_nav.motion_solver import (
    MotionCommandTick, SolveStatus, solve_air_transition, solve_prepared_air_transition,
)
from mc2p.motion_nav.navigation_session import NavigationSession, NavigationSessionProfiles
from mc2p.motion_nav.online_motion import CandidateExecutionWindow
from mc2p.motion_nav.physics_adapter import PhysicsWorldView
from mc2p.motion_nav.physics_types import JAVA_1_21_RULESET
from mc2p.motion_nav.world_model import ObservationStamp, WorldKnowledge
from mc2p.runtime.player_runtime_v1 import PlayerRuntimeV1
from mc2p.skills.navigation_session_driver import (
    RuntimeNavigationDriver, RuntimeNavigationDriverState,
)
from tests.sim.backend import CalculatorBackend, Scene
from tests.sim.runner import (
    CONFIG, TERMINAL_DRIVER, InlineMotionWorker, InlinePlannerWorker, _goal, seed_memory,
)
from tests.test_player_runtime import _RecordingTrace


OFF_CENTER = (4.374700263341402, 3.0, 3.489860003433288)
CENTER = (4.50, 3.0, 3.4899)
TURN_GOAL = (2.5, 4., 4.5)


class JumpUpTurnLandingFallbackTests(unittest.TestCase):
    def navigation(self, start, *, second_jump=False):
        stone = "minecraft:stone"
        blocks = dict.fromkeys(((4, 2, 3), (5, 3, 3), (4, 3, 4)), stone)
        if second_jump:
            blocks[(4, 4, 5)] = stone
            goal = (4.5, 5., 5.5)
        else:
            blocks.update(dict.fromkeys(((3, 3, 4), (2, 3, 4)), stone))
            goal = TURN_GOAL
        scene = Scene(blocks, ((0, 8), (-1, 9), (0, 8)))
        clock = [100_000_000]
        backend = CalculatorBackend(clock, scene, start, action_timing_v3=True)
        runtime = PlayerRuntimeV1(backend, _RecordingTrace(), clock_ns=lambda: clock[0])
        self.addCleanup(runtime.close)
        self.assertTrue(runtime.reset(ResetRequestV0(
            "reset", backend.episode, "jump-up-turn", 1, clock[0] + 5_000_000_000,
        )).succeeded)
        seed_memory(runtime, scene)
        motion_worker = InlineMotionWorker()
        self.addCleanup(motion_worker.close)
        session = NavigationSession(
            "jump-up-turn", NavigationSessionProfiles.load(CONFIG),
            planner_worker=InlinePlannerWorker(), motion_worker=motion_worker,
            clock_ns=lambda: clock[0],
        )
        self.addCleanup(session.close_resources_only)
        driver = RuntimeNavigationDriver(runtime, session, clock_ns=lambda: clock[0])
        driver.start("goal", 1, _goal(goal), clock[0])
        return backend, runtime, session, driver

    def first_sync_check(self, backend, session, driver):
        for _ in range(8):
            driver.tick(BehaviorProfileV0(), backend.clock[0] + 1_000_000_000)
            coordinator = session._coordinator
            if coordinator is not None and coordinator.sync_takeoff_check_count:
                self.assertEqual(coordinator.sync_takeoff_check_count, 1)
                return session.active_route, coordinator._sync_takeoff_last_check
        self.fail(f"No synchronous takeoff check: {session.report}")

    def solver_inputs(self, start=OFF_CENTER, *, second_jump=False):
        backend, runtime, session, driver = self.navigation(start, second_jump=second_jump)
        session.ingest(runtime.observation)
        anchor = session.execution_anchor(runtime.observation, runtime.input_ledger)
        self.assertIsNotNone(anchor)
        route, check = self.first_sync_check(backend, session, driver)
        self.assertEqual(check.movement_tick, anchor.movement_tick_id)
        world = PhysicsWorldView(session.ingest(runtime.observation).world, JAVA_1_21_RULESET)
        return backend, anchor, world, route, check

    def test_off_center_entry_lands_and_walks_left_without_recovery(self):
        backend, _, session, driver = self.navigation(OFF_CENTER)
        initial_tick = backend.movement_tick
        route, check = self.first_sync_check(backend, session, driver)
        self.assertEqual(check.movement_tick, initial_tick)
        self.assertIs(check.preparation.status, GapPreparationStatus.READY, check.preparation)
        self.assertIsInstance(route.action_route.actions[check.action_index], JumpUpSegment)
        self.assertIsInstance(route.action_route.actions[check.action_index + 1], WalkSegment)
        self.assertTrue(check.request.allow_stable_exit_fallback)
        self.assertEqual((check.request.exit_direction, check.request.exit_motion_ticks), ((-1, 0), 1))
        self.assertIsNone(check.request.continuation)
        proof = check.solve_result.proof
        self.assertEqual(proof.entry_state.position, OFF_CENTER)
        self.assertEqual(proof.entry_state.yaw_radians, 0.)
        self.assertEqual((proof.exit_direction, proof.exit_motion_ticks), (None, 0))
        self.assertEqual(check.solve_result.candidates_evaluated, 4)
        self.assertEqual([movement.jump for movement in backend.applied], [True])

        landed_positions = []
        for _ in range(80):
            driver.tick(BehaviorProfileV0(), backend.clock[0] + 1_000_000_000)
            if backend.state.on_ground:
                landed_positions.append(backend.state.position)
            if driver.state in TERMINAL_DRIVER:
                break
        self.assertIs(driver.state, RuntimeNavigationDriverState.SUCCESS, session.report)
        self.assertIsNone(driver.last_contract_violation)
        self.assertEqual(session._retry_ledger.total_recovery_starts, 0)
        self.assertTrue(any(y == 4. and int(x) == int(z) == 4
                            for x, y, z in landed_positions), landed_positions)
        x, y, z = backend.state.position
        self.assertAlmostEqual(x, TURN_GOAL[0], delta=.20)
        self.assertEqual(y, TURN_GOAL[1])
        self.assertAlmostEqual(z, TURN_GOAL[2], delta=.20)

    def test_centered_entry_keeps_the_one_tick_turn(self):
        backend, _, session, driver = self.navigation(CENTER)
        _, check = self.first_sync_check(backend, session, driver)
        self.assertIs(check.preparation.status, GapPreparationStatus.READY, check.preparation)
        self.assertTrue(check.request.allow_stable_exit_fallback)
        self.assertEqual(check.solve_result.candidates_evaluated, 1)
        proof = check.solve_result.proof
        self.assertEqual(proof.entry_state.position, CENTER)
        self.assertEqual((proof.exit_direction, proof.exit_motion_ticks), ((-1, 0), 1))

    def test_following_jump_rejects_a_stable_landing_proof(self):
        _, anchor, world, route, check = self.solver_inputs(CENTER, second_jump=True)
        self.assertIsInstance(route.action_route.actions[check.action_index + 1], JumpUpSegment)
        request = check.request
        self.assertIsNone(request.continuation)
        self.assertEqual((request.exit_direction, request.exit_motion_ticks), ((0, 1), 1))
        self.assertFalse(request.allow_stable_exit_fallback)
        stable = solve_air_transition(anchor, world, replace(
            request, exit_direction=None, exit_motion_ticks=0,
        ))
        self.assertIs(stable.status, SolveStatus.SOLVED, stable.reasons)
        rejected = prepare_planned_air_transition(
            route, check.action_index, anchor, world, candidate_revision=1,
            intended_start_tick=anchor.movement_tick_id + 1, precomputed=stable,
        )
        self.assertIs(rejected.status, GapPreparationStatus.SOLVE_FAILED)
        self.assertEqual(rejected.reason, "precomputed_connection_mismatch")

    def test_turn_route_rejects_other_moving_exit_proofs(self):
        _, anchor, world, route, check = self.solver_inputs(CENTER)
        for exit_direction, exit_ticks in (((1, 0), 1), ((-1, 0), 2)):
            with self.subTest(exit_direction=exit_direction, exit_ticks=exit_ticks):
                mismatched = replace(check.solve_result, proof=replace(
                    check.solve_result.proof, exit_direction=exit_direction, exit_motion_ticks=exit_ticks,
                ))
                rejected = prepare_planned_air_transition(
                    route, check.action_index, anchor, world, candidate_revision=1,
                    intended_start_tick=anchor.movement_tick_id + 1, precomputed=mismatched,
                )
                self.assertIs(rejected.status, GapPreparationStatus.SOLVE_FAILED)
                self.assertEqual(rejected.reason, "precomputed_connection_mismatch")

    def test_unknown_world_and_damage_budget_do_not_retry_the_solve(self):
        backend, anchor, world, _, check = self.solver_inputs(CENTER)
        request = check.request
        self.assertTrue(request.allow_stable_exit_fallback)
        missing = (4, 5, 4)
        knowledge = WorldKnowledge(anchor.session)
        stamp = ObservationStamp(anchor.session, 0, 0, "test", 0)
        knowledge.observe_blocks(stamp, {
            cell: backend.scene.geometry(block) for cell, block in backend.scene.solids.items()
        })
        knowledge.confirm_air(stamp, tuple(
            cell for cell in backend.scene.air_cells() if cell != missing
        ))
        incomplete_world = PhysicsWorldView(knowledge.view(), JAVA_1_21_RULESET)
        solve_once = motion_solver._solve_air_transition_once
        with patch.object(motion_solver, "_solve_air_transition_once", wraps=solve_once) as solve:
            incomplete = solve_air_transition(anchor, incomplete_world, request)
        self.assertIs(incomplete.status, SolveStatus.NEEDS_WORLD, incomplete.reasons)
        self.assertIn(missing, incomplete.missing_cells)
        self.assertEqual(solve.call_count, 1)

        with (
            patch.object(motion_solver, "_trajectory_damage_points", return_value=1.0),
            patch.object(motion_solver, "_solve_air_transition_once", wraps=solve_once) as solve,
        ):
            damage = solve_air_transition(anchor, world, request)
        self.assertIs(damage.status, SolveStatus.NO_SOLUTION_WITHIN_SEARCH, damage.reasons)
        self.assertEqual(damage.reasons[0], "damage_budget_exceeded")
        self.assertEqual(solve.call_count, 1)

    def test_neutral_entry_prefix_preserves_stable_landing_and_recovery_proofs(self):
        _, anchor, world, _, check = self.solver_inputs()
        earliest = anchor.movement_tick_id + 2
        request = replace(check.request, execution_window=CandidateExecutionWindow(earliest, earliest + 1))
        prefix = (MotionCommandTick(MovementV1(), 0.),)
        result = solve_prepared_air_transition(anchor, world, request, prefix)
        self.assertIs(result.status, SolveStatus.SOLVED, result.reasons)
        proof = result.proof
        self.assertEqual((proof.exit_direction, proof.exit_motion_ticks), (None, 0))
        self.assertEqual(proof.preparation.source_anchor, anchor)
        self.assertEqual(proof.preparation.commands, prefix)
        self.assertEqual(proof.preparation.trajectory[-1], proof.entry_state)
        self.assertTrue(set(proof.preparation.world_dependencies) <= set(proof.world_dependencies))
        delayed, = proof.delayed_start_variants
        self.assertEqual(delayed.start_tick, earliest + 1)
        for variant in (proof, delayed):
            self.assertTrue(proof.landing.contains(variant.exit_state))
            self.assertEqual(len(variant.fallback_tails), len(variant.trajectory))
            self.assertEqual(len(variant.release_safe_command_indices), len(variant.tick_inputs))

    def test_fallback_request_is_typed_and_preserves_legacy_slot_state(self):
        _, _, _, _, check = self.solver_inputs(CENTER)
        request = check.request
        with self.assertRaisesRegex(ContractViolation, "stable exit fallback option must be boolean"):
            replace(request, allow_stable_exit_fallback=1)
        with self.assertRaisesRegex(ContractViolation, "stable exit fallback requires an uncontinued exit direction"):
            replace(request, exit_direction=None, exit_motion_ticks=0)

        default = replace(request, allow_stable_exit_fallback=False)
        self.assertEqual(request.__getstate__(), [*default.__getstate__(), True])
        for value in (default, request):
            self.assertEqual(pickle.loads(pickle.dumps(value)), value)
