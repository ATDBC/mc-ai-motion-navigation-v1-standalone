
from mc2p.motion_nav.actions.profiles import ActionProfiles
"""JumpUp 保留公共轨迹证明；后台下落继续覆盖延迟交付窗口。"""
from dataclasses import replace
import json
from pathlib import Path
import unittest
from unittest.mock import patch

from mc2p.backends.client_behavior_payload import encode_behavior_action
from mc2p.contracts.action_v1 import ActionSnapshotV1, MovementV1, MovementTickWindowV1
from mc2p.contracts.action_receipt import ClientInputApplicationV1
from mc2p.contracts.common import ContractViolation
from mc2p.motion_nav.action_route_executor import ActionRouteExecutor, decision_input_window
from mc2p.motion_nav.async_work import AsyncComputationScope
from mc2p.motion_nav.motion_candidate import VerifiedMotionExecutor, VerifiedMotionExecutorState
from mc2p.motion_nav.motion_coordination import MotionRouteCoordinator
from mc2p.motion_nav.motion_worker import _execute_job
from mc2p.motion_nav.movement_transition import MovementMode
from mc2p.motion_nav.online_motion import InputApplicationLedger
from mc2p.motion_nav.physics_1_21 import step
from mc2p.motion_nav.physics_types import JAVA_1_21_RULESET, CalculationStatus
from mc2p.motion_nav.retry_ledger import RetryLedger
from mc2p.motion_nav import motion_solver as solver
from mc2p.motion_nav.online_motion import CandidateExecutionWindow
from tests.motion_nav import test_air_transition_solver as air_cases
from tests.motion_nav import test_b10_motion_candidate as candidate_cases
from tests.motion_nav import test_r27_async_admission as async_cases
from tests.motion_nav.test_air_transition_solver import fixture
from mc2p.motion_nav.actions import registry


def start_tick_limit(width):
    specs = tuple(replace(spec, maximum_start_ticks=width)
                  if spec.maximum_start_ticks == 3 else spec
                  for spec in registry.ACTION_REGISTRY.specs)
    return patch.object(registry, 'ACTION_REGISTRY', registry.ActionRegistry(specs))


class JumpUpStartWindowTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.policies = solver.load_air_transition_solver_policies(Path(
            "config/motion-navigation/verified-height-transitions-v1.json"))

    def solve(self, width=4):
        anchor, world, target = fixture('jump_up')
        request = solver.AirTransitionSolveRequest(
            'jump_up',
            (0, 1),
            solver.LandingRegion(*target),
            CandidateExecutionWindow(11, 10 + width),
            policy=self.policies['jump_up'],
            max_ticks=40,
        )
        return anchor, world, request, solver.solve_air_transition(anchor, world, request)

    def test_every_start_tick_has_complete_replay_and_recovery(self):
        for width in (2, 3, 4):
            with self.subTest(width=width), start_tick_limit(width):
                _, _, request, result = self.solve(width)
                with self.assertRaises(ContractViolation):
                    replace(request, execution_window=CandidateExecutionWindow(11, 11 + width))
                self.assertIs(result.status, solver.SolveStatus.SOLVED, result.reasons)
                proof = result.proof
                self.assertEqual(proof.execution_window, CandidateExecutionWindow(11, 10 + width))
                self.assertEqual(tuple(v.start_tick for v in proof.delayed_start_variants),
                                 tuple(range(12, 11 + width)))
                for tick in range(11, 11 + width):
                    variant = proof.start_variant(tick)
                    self.assertEqual(len(variant.trajectory), len(proof.commands) + 1)
                    self.assertEqual(len(variant.fallback_tails), len(variant.trajectory))
                    self.assertEqual(variant.release_safe_command_indices, tuple(range(len(proof.commands))))
                    self.assertTrue(proof.landing.contains(variant.exit_state))
                    self.assertEqual(solver._trajectory_damage_points(variant.trajectory), 0.)
                    self.assertTrue(all(tail.expected_damage_points == 0. for tail in variant.fallback_tails))

    def test_failed_later_replay_truncates_contiguous_window(self):
        original = solver._replay_verified_commands
        for failed_tick in (13, 14):
            visited = []

            def replay(*args, **kwargs):
                visited.append(kwargs["start_tick"])
                if kwargs["start_tick"] == failed_tick:
                    return None, solver.SolveResult(solver.SolveStatus.NO_SOLUTION_WITHIN_SEARCH,
                                                   reasons=("injected_late_failure",))
                return original(*args, **kwargs)

            with self.subTest(failed_tick=failed_tick), start_tick_limit(4), patch.object(
                    solver, "_replay_verified_commands", side_effect=replay):
                _, _, _, result = self.solve()
                self.assertIs(result.status, solver.SolveStatus.SOLVED, result.reasons)
                self.assertEqual(result.proof.execution_window, CandidateExecutionWindow(11, failed_tick - 1))
                self.assertIsNone(result.proof.start_variant(failed_tick))
                self.assertEqual(visited, list(range(12, failed_tick + 1)))

    def test_first_delayed_failure_keeps_original_failure(self):
        with start_tick_limit(4), patch.object(
                solver, "_replay_verified_commands", return_value=(None, solver.SolveResult(
                    solver.SolveStatus.NEEDS_WORLD, missing_cells=((0, 65, 0),), reasons=("missing",)))):
            _, _, _, result = self.solve()
        self.assertIs(result.status, solver.SolveStatus.NEEDS_WORLD)
        self.assertIsNone(result.proof)

    def owner(self, kind='controlled_drop'):
        worker = async_cases.DeferredMotionWorker()
        if kind == 'jump_gap':
            owner, _, anchor, world, _ = async_cases.gap_owner(worker)
        else:
            anchor, world, _ = fixture(kind)
            route = air_cases.AirTransitionSolverTests().active_route(kind)
            executor = ActionRouteExecutor(candidate_cases.ground_profile(), ActionProfiles({'jump_up': candidate_cases.jump_profile(), 'step': candidate_cases.step_profile(), **{profile.mode.value: profile for profile in (candidate_cases.air_profile(MovementMode.CONTROLLED_DROP),)}}))
            retries = RetryLedger(route.goal_id)
            owner = MotionRouteCoordinator(
                route, executor, worker, retry_ledger=retries,
                computation_scope=AsyncComputationScope(route.world_session, retries.task_id, 1),
                clock_ns=lambda: 100_000_000, air_transition_policies=self.policies)
            frame = candidate_cases.VerifiedMotionRouteIntegrationTests.frame(world._world, anchor.physics_state, 1)
            owner.start(frame)
        self.addCleanup(owner.result_inbox.close)
        self.addCleanup(worker.close)
        owner._submit_action(0, anchor, world, entry_prefix=())
        return owner, worker.jobs[-1], anchor, world

    def test_submitted_windows_follow_kind_limits_and_gap_rejects_three(self):
        with start_tick_limit(4):
            for kind in ('jump_gap', 'controlled_drop'):
                with self.subTest(kind=kind):
                    _, job, _, _ = self.owner(kind)
                    self.assertEqual(job.request.execution_window,
                                     CandidateExecutionWindow(11, 12 if kind == 'jump_gap' else 14))
                    if kind == 'jump_gap':
                        with self.assertRaises(ContractViolation):
                            replace(job.request, execution_window=CandidateExecutionWindow(11, 13))

    def observed_entry(self, anchor, proof, start_tick):
        ledger = InputApplicationLedger(max_records=128)
        for tick in range(anchor.movement_tick_id + 1, start_tick):
            ledger.observe_sample(ClientInputApplicationV1(
                "mc2p.input-application.v1", tick, None, None, tick,
                "expired", 0., 0., False, False, False))
        variant = proof.start_variant(start_tick)
        return replace(anchor, movement_tick_id=start_tick - 1,
                       observation_sequence_id=anchor.observation_sequence_id + start_tick - 11,
                       physics_state=variant.entry_state), ledger

    def execute(self, candidate, anchor, world, ledger):
        executor = VerifiedMotionExecutor()
        executor.start(candidate)
        states = [anchor.physics_state]
        first = executor.decide(anchor, ledger)
        self.assertEqual(first.latest_movement_tick, candidate.proof.execution_window.latest_start_tick)
        self.assertEqual(first.movement, candidate.proof.commands[0].movement)
        for index in range(80):
            decision = executor.decide(anchor, ledger)
            if decision.state is VerifiedMotionExecutorState.COMPLETE:
                self.assertEqual(solver._trajectory_damage_points(tuple(states)), 0.)
                self.assertTrue(candidate.proof.landing.contains(anchor.physics_state))
                return
            self.assertIs(decision.state, VerifiedMotionExecutorState.RUNNING, decision.reason)
            movement = decision.movement or MovementV1()
            tick = anchor.movement_tick_id + 1
            sequence = 100 + index
            if decision.submittable_as_verified_command:
                executor.register_submission(decision.command_index, control_sequence=sequence,
                                             requested_movement_tick=decision.expected_movement_tick,
                                             requested_latest_movement_tick=decision.latest_movement_tick)
            candidate_cases.VerifiedMotionExecutorTests.applied(
                ledger, anchor, sequence, tick, movement,
                requested_tick=decision.expected_movement_tick if decision.submittable_as_verified_command else tick,
                requested_latest_tick=decision.latest_movement_tick if decision.submittable_as_verified_command else tick)
            projected = solver.project_movement_command(anchor.physics_state, movement,
                movement_yaw_radians=(decision.movement_yaw_radians if decision.movement_yaw_radians is not None
                                      else anchor.physics_state.yaw_radians))
            calculated = step(anchor.physics_state, projected.tick_input, world, JAVA_1_21_RULESET)
            self.assertIs(calculated.status, CalculationStatus.OK)
            states.append(calculated.next_state)
            anchor = replace(anchor, movement_tick_id=tick, physics_state=calculated.next_state,
                             observation_sequence_id=anchor.observation_sequence_id + 1)
        self.fail("Background action did not finish within 80 ticks")

    def test_result_before_third_start_is_admitted_and_executes_without_damage(self):
        with start_tick_limit(4):
            owner, job, anchor, world = self.owner()
            result = _execute_job(job)
            self.assertIs(result.solve_result.status, solver.SolveStatus.SOLVED)
            observed, ledger = self.observed_entry(anchor, result.solve_result.proof, 13)
            self.assertTrue(owner._accept_result(result, observed, world, (), ledger,
                                                current_scope=owner.computation_scope))
            candidate = owner.executor._verified_motion[0]
            self.assertEqual(candidate.intended_start_tick, 13)
            self.execute(candidate, observed, world, ledger)

    def test_full_start_window_reaches_input_ledger_and_client_payload(self):
        with start_tick_limit(4):
            owner, job, anchor, world = self.owner()
            result = _execute_job(job)
            ledger = InputApplicationLedger()
            self.assertTrue(owner._accept_result(result, anchor, world, (), ledger,
                                                current_scope=owner.computation_scope))
            frame = candidate_cases.VerifiedMotionRouteIntegrationTests.frame(world._world, anchor.physics_state, 1)
            decision = owner.executor.decide(frame, state_anchor=anchor, input_ledger=ledger)
            window = decision_input_window(decision)
            self.assertEqual(window, MovementTickWindowV1(11, 14))
            action = ActionSnapshotV1("episode", 200, anchor.observation_sequence_id, 1_000_000,
                                      movement=decision.movement, valid_for_ticks=1, first_effect_window=window)
            record = ledger.submit(anchor.session, action, requested_first_tick=11, latest_allowed_first_tick=14)
            self.assertEqual(record.latest_allowed_first_tick, 14)
            payload = json.loads(encode_behavior_action(action, now_ns=0,
                                                        negotiated_action_schema="mc2p.client_action.v2"))
            self.assertEqual(payload["first_effect_window"], {"earliest_tick": 11, "latest_tick": 14})

    def test_truncated_window_controls_admission_slack_and_executor(self):
        original = solver._replay_verified_commands

        def replay(*args, **kwargs):
            if kwargs["start_tick"] == 14:
                return None, solver.SolveResult(solver.SolveStatus.NEEDS_WORLD,
                    missing_cells=((0, 65, 0),), reasons=("injected_late_failure",))
            return original(*args, **kwargs)

        with start_tick_limit(4), patch.object(
                solver, "_replay_verified_commands", side_effect=replay):
            for intended in (12, 13):
                with self.subTest(intended=intended):
                    owner, job, anchor, world = self.owner()
                    result = _execute_job(job)
                    proof = result.solve_result.proof
                    self.assertEqual(proof.execution_window, CandidateExecutionWindow(11, 13))
                    observed, ledger = self.observed_entry(anchor, proof, intended)
                    with patch.object(owner, "_record_admission", wraps=owner._record_admission) as admissions:
                        accepted = owner._accept_result(result, observed, world, (), ledger,
                                                        current_scope=owner.computation_scope)
                    self.assertEqual(accepted, intended == 12)
                    if accepted:
                        self.execute(owner.executor._verified_motion[0], observed, world, ledger)
                    else:
                        self.assertTrue(any(call.kwargs.get("reason") == "new_motion_grant_has_no_start_slack"
                                            for call in admissions.call_args_list))

    def test_revalidation_and_preparation_preserve_truncated_window(self):
        with start_tick_limit(4):
            anchor, world, request, result = self.solve()
            original = solver._replay_verified_commands

            def replay(*args, **kwargs):
                if kwargs["start_tick"] == 14:
                    return None, solver.SolveResult(solver.SolveStatus.NO_SOLUTION_WITHIN_SEARCH,
                                                   reasons=("injected_late_failure",))
                return original(*args, **kwargs)

            prefix = (solver.MotionCommandTick(MovementV1(), anchor.physics_state.yaw_radians),)
            with patch.object(solver, "_replay_verified_commands", side_effect=replay):
                refreshed = solver.revalidate_air_transition(
                    result.proof, anchor, world, request.execution_window)
                prepared = solver.solve_prepared_air_transition(anchor, world,
                    replace(request, execution_window=CandidateExecutionWindow(12, 15)), prefix)
            for solved, expected in ((refreshed, CandidateExecutionWindow(11, 13)),
                                     (prepared, CandidateExecutionWindow(12, 13))):
                self.assertIs(solved.status, solver.SolveStatus.SOLVED, solved.reasons)
                self.assertEqual(solved.proof.execution_window, expected)


if __name__ == "__main__":
    unittest.main()
