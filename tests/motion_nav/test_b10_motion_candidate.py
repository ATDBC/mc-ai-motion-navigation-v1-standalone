
from mc2p.motion_nav.actions.profiles import ActionProfiles
from mc2p.motion_nav.motion_solver import (
    DEFAULT_AIR_TRANSITION_POLICIES,

)
from mc2p.motion_nav.motion_risk import TaskDamageBudget

from mc2p.motion_nav.async_work import (
    AsyncComputationScope, AsyncWorkIdentity, AsyncWorkKind, AsyncWorkWindow,
)
from dataclasses import replace
import math
import threading
import unittest
from dataclasses import replace
from unittest.mock import patch

from mc2p.contracts.action_receipt import ClientInputApplicationV1
from mc2p.contracts.action_v1 import ActionSnapshotV1, MovementV1
from mc2p.contracts.common import ContractViolation
from mc2p.motion_nav.action_route import ActionRoute, JumpGapSegment, WalkSegment
from mc2p.motion_nav.action_route_executor import (
    ActionRouteDecision, ActionRouteExecutor, ActionRouteState,
)
from mc2p.motion_nav.body_control import StopCause
from mc2p.motion_nav.fixed_route import FixedRoute, RoutePoint
from mc2p.motion_nav.jump_gap import JumpGapEdge
from mc2p.motion_nav.online_motion import (
    CandidateExecutionWindow, InputApplicationLedger,
)
from mc2p.motion_nav.motion_candidate import (
    MotionCandidateAdmitter, MotionCandidateContext, MotionCandidateStatus,
    VerifiedMotionCandidate, VerifiedMotionExecutor, VerifiedMotionExecutorState,
    _state_satisfies_verified_exit,
)
from mc2p.motion_nav.motion_risk import TaskDamageBudget
from mc2p.motion_nav.motion_solver import SolveResult, SolveStatus, solve_air_transition
from mc2p.motion_nav.motion_coordination import (
    GapPreparationResult, GapPreparationStatus, MotionRouteCoordinator,
    _planned_air_transition_request, prepare_planned_air_transition,
)
from mc2p.motion_nav.motion_worker import (
    GapMotionSolveResult, MotionSolverWorker, _execute_job,
)
from mc2p.motion_nav.runtime_adapter import BodyState, NavigationFrame
from mc2p.motion_nav.support_surfaces import (
    HorizontalRegion, SupportSurface, SurfaceNodeId,
)
from mc2p.motion_nav.world_model import Aabb, ObservationStamp
from mc2p.motion_nav.route_admission import ActiveRoute, ExecutableCorridor, RouteAdmitter
from mc2p.motion_nav.retry_ledger import LocalAttemptVerdict, RetryLedger
from mc2p.motion_nav.route_body_controller import RouteControl
from tests.motion_nav.test_b10_gap_solver import fixture
from tests.motion_nav.test_b09_air_transitions import air_profile
from tests.motion_nav.test_b07_step_transition import profile as step_profile
from tests.motion_nav.test_fixed_route_walk import profile as ground_profile
from tests.motion_nav.test_jump_up import jump_profile
from mc2p.motion_nav.movement_transition import MovementMode


def solved_candidate():
    anchor, world, target, _ = fixture()
    from mc2p.motion_nav.motion_solver import AirTransitionSolveRequest, LandingRegion
    from mc2p.motion_nav.online_motion import CandidateExecutionWindow
    request = AirTransitionSolveRequest(
        kind='jump_gap',
        direction=(0, 1),
        landing=LandingRegion(*target),
        execution_window=CandidateExecutionWindow(11, 12),
        max_candidates=12,
        max_ticks=20,
        policy=DEFAULT_AIR_TRANSITION_POLICIES['jump_gap'],
    )
    result = solve_air_transition(anchor, world, request)
    assert result.status is SolveStatus.SOLVED
    candidate = VerifiedMotionCandidate(
        proof=result.proof,
        context=MotionCandidateContext(
            planning_request_id="request-1",
            planning_generation=4,
            goal_id="goal-1",
            goal_revision=2,
            route_id="route-1",
            route_revision=3,
            action_index=1,
            candidate_revision=5,
            damage_budget=TaskDamageBudget(),
            accepted_resource_incomplete_reasons=(
                "server_hunger_clock_not_in_physics_state",
            ),
        ),
    )
    return anchor, candidate


def solve_planned_gap(route, action_index, anchor, world, intended_start_tick):
    request, reason = _planned_air_transition_request(
        route, action_index, anchor,
        CandidateExecutionWindow(
            intended_start_tick, intended_start_tick + 1,
        ),
     damage_budget=TaskDamageBudget(), policies=DEFAULT_AIR_TRANSITION_POLICIES)
    assert request is not None, reason
    return solve_air_transition(anchor, world, request)


def pending_domain_result(coordinator, connection, revision, result, anchor):
    """Isolate domain rejection behind the same typed work gate as production."""
    now = coordinator._clock()
    identity = AsyncWorkIdentity(coordinator.computation_scope,
        coordinator._owner_instance_id, AsyncWorkKind.MOTION_SOLVE, connection, revision)
    window = AsyncWorkWindow(anchor.movement_tick_id, now, now + 1_000_000_000)
    coordinator._work.begin(identity, window)
    coordinator._remember_work_window(identity, window)
    coordinator._pending_connection = connection
    coordinator._candidate_revision = revision
    return GapMotionSolveResult(connection, revision, result, 0, identity)


class MotionCandidateAdmissionTests(unittest.TestCase):
    def admit(self, anchor, candidate, **overrides):
        values = dict(
            planning_request_id="request-1",
            planning_generation=4,
            goal_id="goal-1",
            goal_revision=2,
            route_id="route-1",
            route_revision=3,
            action_index=1,
            candidate_revision=5,
            damage_budget=TaskDamageBudget(),
            intended_start_tick=11,
            changed_cells=(),
        )
        values.update(overrides)
        return MotionCandidateAdmitter().admit(candidate, anchor, **values)

    def test_binds_reusable_proof_to_current_task_before_admission(self):
        anchor, candidate = solved_candidate()

        result = self.admit(anchor, candidate)

        self.assertIs(result.status, MotionCandidateStatus.ACCEPTED)
        self.assertIs(result.candidate.candidate, candidate)

    def test_goal_change_alone_invalidates_candidate(self):
        anchor, candidate = solved_candidate()

        result = self.admit(anchor, candidate, goal_revision=3)

        self.assertIs(result.status, MotionCandidateStatus.REJECTED)
        self.assertEqual(result.reason, "goal_replaced")

    def test_damage_budget_change_invalidates_candidate_even_with_same_policy_id(self):
        anchor, candidate = solved_candidate()

        result = self.admit(
            anchor,
            candidate,
            damage_budget=TaskDamageBudget(
                "no_expected_damage", 1.0,
            ),
        )

        self.assertIs(result.status, MotionCandidateStatus.REJECTED)
        self.assertEqual(result.reason, "risk_policy_changed")

    def test_request_route_revision_window_and_world_changes_are_checked(self):
        anchor, candidate = solved_candidate()
        cases = (
            ({"planning_generation": 5}, "planning_request_replaced"),
            ({"route_revision": 4}, "route_replaced"),
            ({"candidate_revision": 6}, "candidate_replaced"),
            ({"intended_start_tick": 13}, "execution_window_expired"),
            ({"changed_cells": (candidate.proof.world_dependencies[0],)},
             "world_dependency_changed"),
        )
        for values, reason in cases:
            with self.subTest(reason=reason):
                result = self.admit(anchor, candidate, **values)
                self.assertIs(result.status, MotionCandidateStatus.REJECTED)
                self.assertEqual(result.reason, reason)

    def test_entry_state_must_still_fit_the_verified_entry(self):
        anchor, candidate = solved_candidate()
        moved = replace(
            anchor,
            physics_state=replace(
                anchor.physics_state,
                position=(anchor.physics_state.position[0] + .2,
                          anchor.physics_state.position[1],
                          anchor.physics_state.position[2]),
            ),
        )

        result = self.admit(moved, candidate)

        self.assertIs(result.status, MotionCandidateStatus.NEEDS_REVALIDATION)
        self.assertEqual(result.reason, "entry_state_changed")

    def test_same_body_values_at_a_later_tick_do_not_revive_old_proof(self):
        anchor, candidate = solved_candidate()
        later = replace(
            anchor,
            observation_sequence_id=anchor.observation_sequence_id + 1,
            movement_tick_id=anchor.movement_tick_id + 1,
            physics_state=replace(
                anchor.physics_state,
                movement_tick_id=anchor.physics_state.movement_tick_id + 1,
            ),
        )

        result = self.admit(later, candidate, intended_start_tick=12)

        self.assertIs(result.status, MotionCandidateStatus.NEEDS_REVALIDATION)
        self.assertEqual(result.reason, "state_anchor_advanced")


class VerifiedMotionExecutorTests(unittest.TestCase):
    def test_verified_exit_accepts_any_safe_point_in_the_proved_landing_region(self):
        _, candidate = solved_candidate()
        proof = candidate.proof
        variant = proof.start_variant(proof.execution_window.earliest_start_tick)
        self.assertIsNotNone(variant)
        expected = variant.exit_state
        inside = replace(
            expected,
            position=(
                proof.landing.min_x + .02,
                proof.landing.surface_y,
                proof.landing.min_z + .02,
            ),
            velocity_blocks_per_tick=(
                0.0, expected.velocity_blocks_per_tick[1], 0.0,
            ),
        )
        outside = replace(
            inside,
            position=(
                proof.landing.min_x - .02,
                proof.landing.surface_y,
                proof.landing.min_z + .02,
            ),
        )
        moving_too_fast = replace(
            inside,
            velocity_blocks_per_tick=(
                .3, expected.velocity_blocks_per_tick[1], 0.0,
            ),
        )

        self.assertTrue(_state_satisfies_verified_exit(
            inside, proof, variant,
        ))
        self.assertFalse(_state_satisfies_verified_exit(
            outside, proof, variant,
        ))
        self.assertFalse(_state_satisfies_verified_exit(
            moving_too_fast, proof, variant,
        ))

    def admitted(self):
        anchor, candidate = solved_candidate()
        admitted = MotionCandidateAdmitter().admit(
            candidate, anchor,
            planning_request_id="request-1", planning_generation=4,
            goal_id="goal-1", goal_revision=2,
            route_id="route-1", route_revision=3,
            action_index=1, candidate_revision=5,
            damage_budget=TaskDamageBudget(), intended_start_tick=11,
            changed_cells=(),
        )
        self.assertIs(admitted.status, MotionCandidateStatus.ACCEPTED)
        return anchor, admitted.candidate

    def test_executor_does_not_accept_an_unadmitted_reusable_proof(self):
        _, candidate = solved_candidate()
        with self.assertRaises(ContractViolation):
            VerifiedMotionExecutor().start(candidate)

    @staticmethod
    def applied(ledger, anchor, sequence, tick, movement, *, requested_tick=None,
                requested_latest_tick=None):
        requested_tick = tick if requested_tick is None else requested_tick
        action = ActionSnapshotV1(
            "episode", sequence, anchor.observation_sequence_id, 1_000_000,
            movement=movement, valid_for_ticks=1,
        )
        ledger.submit(
            anchor.session, action,
            requested_first_tick=requested_tick,
            latest_allowed_first_tick=requested_latest_tick,
        )
        ledger.observe_sample(ClientInputApplicationV1(
            "mc2p.input-application.v1", tick, "episode", sequence, 100 + tick,
            "leased", float(movement.forward), float(movement.strafe),
            movement.jump, movement.sneak, movement.sprint,
        ))

    def test_advances_only_after_exact_application_receipt(self):
        anchor, candidate = self.admitted()
        executor = VerifiedMotionExecutor()
        executor.start(candidate)
        ledger = InputApplicationLedger(max_records=64)

        first = executor.decide(anchor, ledger)
        self.assertIs(first.state, VerifiedMotionExecutorState.RUNNING)
        self.assertEqual(first.command_index, 0)
        self.assertEqual(first.movement, candidate.proof.commands[0].movement)
        self.assertTrue(first.submittable_as_verified_command)
        executor.register_submission(0, control_sequence=20,
                                     requested_movement_tick=11)

        waiting = executor.decide(anchor, ledger)
        self.assertIsNone(waiting.movement)
        self.assertEqual(waiting.reason, "awaiting_application")
        self.assertFalse(waiting.submittable_as_verified_command)

        self.applied(ledger, anchor, 20, 11,
                     candidate.proof.commands[0].movement)
        next_anchor = replace(
            anchor,
            observation_sequence_id=anchor.observation_sequence_id + 1,
            movement_tick_id=11,
            physics_state=candidate.proof.trajectory[1],
        )
        second = executor.decide(next_anchor, ledger)
        self.assertEqual(second.command_index, 1)
        self.assertEqual(second.movement, candidate.proof.commands[1].movement)

    def test_late_application_recovers_until_a_later_stable_ground_frame(self):
        anchor, candidate = self.admitted()
        executor = VerifiedMotionExecutor()
        executor.start(candidate)
        ledger = InputApplicationLedger(max_records=64)
        executor.register_submission(0, control_sequence=20,
                                     requested_movement_tick=11)
        self.applied(ledger, anchor, 20, 13,
                     candidate.proof.commands[0].movement, requested_tick=11)

        decision = executor.decide(anchor, ledger)

        self.assertIs(decision.state, VerifiedMotionExecutorState.RECOVERING)
        self.assertEqual(decision.reason, "retain_landing_after_input_loss")
        moving_ground = replace(
            anchor,
            observation_sequence_id=anchor.observation_sequence_id + 1,
            movement_tick_id=anchor.movement_tick_id + 1,
            physics_state=replace(
                anchor.physics_state,
                movement_tick_id=anchor.movement_tick_id + 1,
                velocity_blocks_per_tick=(.05, 0.0, 0.0),
            ),
        )
        retaining = executor.decide(moving_ground, ledger)
        self.assertIs(
            retaining.state, VerifiedMotionExecutorState.RECOVERING,
        )
        settled = replace(
            moving_ground,
            observation_sequence_id=moving_ground.observation_sequence_id + 1,
            movement_tick_id=moving_ground.movement_tick_id + 1,
            physics_state=replace(
                moving_ground.physics_state,
                movement_tick_id=moving_ground.movement_tick_id + 1,
                velocity_blocks_per_tick=(0.0, 0.0, 0.0),
            ),
        )
        terminal = executor.decide(settled, ledger)
        self.assertIs(
            terminal.state, VerifiedMotionExecutorState.INPUT_LOST,
        )

    def test_cancelled_executor_bounds_missing_application_receipt(self):
        anchor, candidate = self.admitted()
        executor = VerifiedMotionExecutor()
        executor.start(candidate)
        ledger = InputApplicationLedger(max_records=64)
        executor.register_submission(
            0, control_sequence=20, requested_movement_tick=11,
            requested_latest_movement_tick=12,
        )
        executor.cancel(anchor)
        after_transport_grace = replace(
            anchor,
            observation_sequence_id=anchor.observation_sequence_id + 1,
            movement_tick_id=14,
            physics_state=replace(
                anchor.physics_state,
                movement_tick_id=14,
                velocity_blocks_per_tick=(0.0, 0.0, 0.0),
                on_ground=True,
            ),
        )

        bounded = executor.decide(after_transport_grace, ledger)

        self.assertIs(bounded.state, VerifiedMotionExecutorState.RECOVERING)
        self.assertEqual(bounded.reason, "recovery_application_unresolved")
        self.assertEqual(bounded.movement, MovementV1())
        settled = replace(
            after_transport_grace,
            observation_sequence_id=after_transport_grace.observation_sequence_id + 1,
            movement_tick_id=15,
            physics_state=replace(
                after_transport_grace.physics_state,
                movement_tick_id=15,
            ),
        )
        terminal = executor.decide(settled, ledger)
        self.assertIs(terminal.state, VerifiedMotionExecutorState.CANCELLED)

    def test_first_command_rebases_to_actual_tick_within_start_window(self):
        anchor, candidate = self.admitted()
        executor = VerifiedMotionExecutor()
        executor.start(candidate)
        ledger = InputApplicationLedger(max_records=64)

        first = executor.decide(anchor, ledger)
        self.assertEqual(first.expected_movement_tick, 11)
        self.assertEqual(first.latest_movement_tick, 12)
        executor.register_submission(
            0, control_sequence=20, requested_movement_tick=11,
            requested_latest_movement_tick=12,
        )
        self.applied(
            ledger, anchor, 20, 12, candidate.proof.commands[0].movement,
            requested_tick=11, requested_latest_tick=12,
        )
        observed = replace(
            anchor,
            observation_sequence_id=anchor.observation_sequence_id + 1,
            movement_tick_id=12,
            physics_state=replace(
                candidate.proof.trajectory[1], movement_tick_id=12,
            ),
        )

        second = executor.decide(observed, ledger)

        self.assertEqual(second.command_index, 1)
        self.assertEqual(second.expected_movement_tick, 13)
        self.assertEqual(second.latest_movement_tick, 13)

    def test_first_command_is_reissued_when_next_tick_is_still_in_start_window(self):
        anchor, candidate = self.admitted()
        executor = VerifiedMotionExecutor()
        executor.start(candidate)
        ledger = InputApplicationLedger(max_records=64)
        first = executor.decide(anchor, ledger)
        executor.register_submission(
            0, control_sequence=20,
            requested_movement_tick=first.expected_movement_tick,
            requested_latest_movement_tick=first.latest_movement_tick,
        )
        next_observation = replace(
            anchor,
            observation_sequence_id=anchor.observation_sequence_id + 1,
            movement_tick_id=anchor.movement_tick_id + 1,
            physics_state=replace(
                anchor.physics_state,
                movement_tick_id=anchor.movement_tick_id + 1,
            ),
        )

        retry = executor.decide(next_observation, ledger)

        self.assertEqual(retry.movement, first.movement)
        self.assertEqual(retry.command_index, 0)
        self.assertEqual(retry.expected_movement_tick, 12)
        self.assertEqual(retry.latest_movement_tick, 12)
        self.assertTrue(retry.submittable_as_verified_command)
        executor.register_submission(
            0, control_sequence=21,
            requested_movement_tick=12,
            requested_latest_movement_tick=12,
        )
        self.applied(
            ledger, anchor, 21, 12, candidate.proof.commands[0].movement,
            requested_tick=12, requested_latest_tick=12,
        )
        observed = replace(
            next_observation,
            observation_sequence_id=next_observation.observation_sequence_id + 1,
            movement_tick_id=12,
            physics_state=replace(candidate.proof.trajectory[1], movement_tick_id=12),
        )
        second = executor.decide(observed, ledger)
        self.assertEqual(second.command_index, 1)

    def test_missed_airborne_command_window_keeps_landing_responsibility(self):
        anchor, candidate = self.admitted()
        executor = VerifiedMotionExecutor()
        executor.start(candidate)
        ledger = InputApplicationLedger(max_records=64)
        first = executor.decide(anchor, ledger)
        executor.register_submission(
            0,
            control_sequence=20,
            requested_movement_tick=first.expected_movement_tick,
            requested_latest_movement_tick=first.latest_movement_tick,
        )
        self.applied(
            ledger, anchor, 20, 11, candidate.proof.commands[0].movement,
            requested_tick=first.expected_movement_tick,
            requested_latest_tick=first.latest_movement_tick,
        )
        skipped = replace(
            anchor,
            observation_sequence_id=anchor.observation_sequence_id + 1,
            movement_tick_id=12,
            physics_state=replace(
                candidate.proof.trajectory[2],
                movement_tick_id=12,
                on_ground=False,
            ),
        )

        decision = executor.decide(skipped, ledger)

        self.assertIs(decision.state, VerifiedMotionExecutorState.RECOVERING)
        self.assertEqual(decision.movement, MovementV1())
        self.assertEqual(
            decision.reason,
            "verified_command_window_expired_retain_landing",
        )
        self.assertFalse(decision.submittable_as_verified_command)

    def test_delayed_first_command_completes_against_its_verified_start_variant(self):
        anchor, candidate = self.admitted()
        delayed = candidate.proof.start_variant(12)
        self.assertIsNotNone(delayed)
        executor = VerifiedMotionExecutor()
        executor.start(candidate)
        ledger = InputApplicationLedger(max_records=64)

        tail_start = next(
            index for index in range(len(candidate.proof.commands))
            if all(command.movement == MovementV1()
                   for command in candidate.proof.commands[index:])
        )
        for index, command in enumerate(candidate.proof.commands[:tail_start]):
            decision = executor.decide(anchor, ledger)
            self.assertEqual(decision.command_index, index)
            tick = 12 + index
            executor.register_submission(
                index,
                control_sequence=200 + index,
                requested_movement_tick=decision.expected_movement_tick,
                requested_latest_movement_tick=decision.latest_movement_tick,
            )
            self.applied(
                ledger, anchor, 200 + index, tick, command.movement,
                requested_tick=decision.expected_movement_tick,
                requested_latest_tick=decision.latest_movement_tick,
            )
            state = delayed.trajectory[index + 1]
            anchor = replace(
                anchor,
                observation_sequence_id=anchor.observation_sequence_id + 1,
                movement_tick_id=tick,
                physics_state=state,
            )

        coasting = executor.decide(anchor, ledger)
        self.assertEqual(coasting.reason, "coast_to_verified_landing")
        landed_tick = 12 + len(candidate.proof.commands) - 1
        for tick in range(anchor.movement_tick_id + 1, landed_tick + 1):
            self.applied(ledger, anchor, 700 + tick, tick, MovementV1())
        anchor = replace(
            anchor,
            observation_sequence_id=anchor.observation_sequence_id + 1,
            movement_tick_id=landed_tick,
            physics_state=replace(
                delayed.exit_state, movement_tick_id=landed_tick,
            ),
        )
        completed = executor.decide(anchor, ledger)

        self.assertIs(completed.state, VerifiedMotionExecutorState.COMPLETE)
        self.assertEqual(completed.reason, "verified_motion_complete")
        self.assertFalse(completed.submittable_as_verified_command)

    def test_trailing_neutral_commands_coast_until_observed_landing(self):
        anchor, candidate = self.admitted()
        executor = VerifiedMotionExecutor()
        executor.start(candidate)
        ledger = InputApplicationLedger(max_records=64)
        proof = candidate.proof
        neutral = MovementV1()
        tail_start = next(
            index for index in range(len(proof.commands))
            if all(command.movement == neutral
                   for command in proof.commands[index:])
        )

        for index in range(tail_start):
            decision = executor.decide(anchor, ledger)
            self.assertTrue(decision.submittable_as_verified_command)
            tick = 11 + index
            executor.register_submission(
                index,
                control_sequence=300 + index,
                requested_movement_tick=decision.expected_movement_tick,
                requested_latest_movement_tick=decision.latest_movement_tick,
            )
            self.applied(
                ledger, anchor, 300 + index, tick,
                proof.commands[index].movement,
                requested_tick=decision.expected_movement_tick,
                requested_latest_tick=decision.latest_movement_tick,
            )
            anchor = replace(
                anchor,
                observation_sequence_id=anchor.observation_sequence_id + 1,
                movement_tick_id=tick,
                physics_state=proof.trajectory[index + 1],
            )

        coasting = executor.decide(anchor, ledger)
        self.assertIs(coasting.state, VerifiedMotionExecutorState.RUNNING)
        self.assertEqual(coasting.movement, neutral)
        self.assertEqual(coasting.reason, "coast_to_verified_landing")
        self.assertFalse(coasting.submittable_as_verified_command)
        self.assertEqual(coasting.command_index, len(proof.commands))

        landed_tick = 11 + len(proof.commands) - 1
        early_landing = replace(
            anchor,
            observation_sequence_id=anchor.observation_sequence_id + 1,
            movement_tick_id=landed_tick - 1,
            physics_state=replace(
                proof.start_variant(11).exit_state,
                movement_tick_id=landed_tick - 1,
            ),
        )
        for tick in range(anchor.movement_tick_id + 1, landed_tick):
            self.applied(ledger, anchor, 800 + tick, tick, MovementV1())
        still_coasting = executor.decide(early_landing, ledger)
        self.assertIs(
            still_coasting.state, VerifiedMotionExecutorState.RUNNING,
        )
        self.assertEqual(
            still_coasting.reason, "coast_to_verified_landing",
        )
        landed = replace(
            early_landing,
            observation_sequence_id=early_landing.observation_sequence_id + 1,
            movement_tick_id=landed_tick,
            physics_state=replace(
                proof.start_variant(11).exit_state,
                movement_tick_id=landed_tick,
            ),
        )
        self.applied(ledger, early_landing, 900 + landed_tick, landed_tick, MovementV1())
        completed = executor.decide(landed, ledger)
        self.assertIs(completed.state, VerifiedMotionExecutorState.COMPLETE)
        self.assertEqual(completed.reason, "verified_motion_complete")

    def test_observed_neutral_sample_can_confirm_a_missed_neutral_command(self):
        from mc2p.motion_nav.motion_solver import (
            AirTransitionSolveRequest,
            _prove_delayed_starts,
            _replay_verified_commands,
        )
        anchor, candidate = self.admitted()
        commands = list(candidate.proof.commands)
        commands[3] = replace(
            commands[3], movement=MovementV1(forward=1),
        )
        # Changing a fixed command requires replaying its inputs and states;
        # keep this receipt fixture a complete, internally consistent proof.
        _, world, _, _ = fixture()
        request = AirTransitionSolveRequest(
            'jump_gap',
            candidate.proof.direction,
            candidate.proof.landing,
            candidate.proof.execution_window,
            max_candidates=12,
            max_ticks=20,
            policy=DEFAULT_AIR_TRANSITION_POLICIES['jump_gap'],
        )
        primary, failure = _replay_verified_commands(
            anchor.physics_state, tuple(commands), world, request, start_tick=11)
        self.assertIsNone(failure)
        delayed, dependencies, resources, failure = _prove_delayed_starts(
            anchor, tuple(commands), world, request)
        self.assertIsNone(failure)
        proof = replace(candidate.proof, commands=tuple(commands),
            tick_inputs=primary.tick_inputs, trajectory=primary.trajectory,
            step_events=primary.step_events, exit_state=primary.exit_state,
            release_safe_command_indices=primary.release_safe_command_indices,
            fallback_tails=primary.fallback_tails, delayed_start_variants=delayed,
            world_dependencies=tuple(sorted(set(primary.world_dependencies) | set(dependencies))),
            resource_incomplete_reasons=tuple(sorted(
                set(primary.resource_incomplete_reasons) | set(resources))))
        candidate = replace(
            candidate,
            candidate=replace(
                candidate.candidate,
                proof=proof,
            ),
        )
        executor = VerifiedMotionExecutor()
        executor.start(candidate)
        ledger = InputApplicationLedger(max_records=64)

        for index in range(2):
            decision = executor.decide(anchor, ledger)
            tick = 11 + index
            executor.register_submission(
                index,
                control_sequence=600 + index,
                requested_movement_tick=decision.expected_movement_tick,
                requested_latest_movement_tick=decision.latest_movement_tick,
            )
            self.applied(
                ledger, anchor, 600 + index, tick,
                candidate.proof.commands[index].movement,
                requested_tick=decision.expected_movement_tick,
                requested_latest_tick=decision.latest_movement_tick,
            )
            anchor = replace(
                anchor,
                observation_sequence_id=anchor.observation_sequence_id + 1,
                movement_tick_id=tick,
                physics_state=candidate.proof.trajectory[index + 1],
            )

        neutral = executor.decide(anchor, ledger)
        self.assertEqual(neutral.command_index, 2)
        self.assertEqual(neutral.movement, MovementV1())
        executor.register_submission(
            2,
            control_sequence=602,
            requested_movement_tick=neutral.expected_movement_tick,
            requested_latest_movement_tick=neutral.latest_movement_tick,
        )
        ledger.submit(
            anchor.session,
            ActionSnapshotV1(
                "episode", 602, anchor.observation_sequence_id,
                1_000_000, movement=MovementV1(), valid_for_ticks=1,
            ),
            requested_first_tick=neutral.expected_movement_tick,
            latest_allowed_first_tick=neutral.latest_movement_tick,
        )
        ledger.observe_sample(ClientInputApplicationV1(
            "mc2p.input-application.v1", neutral.expected_movement_tick,
            "episode", 601, 100 + neutral.expected_movement_tick,
            "lease_exhausted", 0.0, 0.0, False, False, False,
        ))
        anchor = replace(
            anchor,
            observation_sequence_id=anchor.observation_sequence_id + 1,
            movement_tick_id=neutral.expected_movement_tick,
            physics_state=candidate.proof.trajectory[3],
        )

        continued = executor.decide(anchor, ledger)

        self.assertIs(continued.state, VerifiedMotionExecutorState.RUNNING)
        self.assertEqual(continued.command_index, 3)
        self.assertEqual(continued.movement, MovementV1(forward=1))
        self.assertEqual(
            continued.reason, "submit_verified_command_after_observed_neutral",
        )

    def test_non_neutral_sample_during_coast_enters_local_landing_recovery(self):
        anchor, candidate = self.admitted()
        executor = VerifiedMotionExecutor()
        executor.start(candidate)
        ledger = InputApplicationLedger(max_records=64)
        proof = candidate.proof
        neutral = MovementV1()
        tail_start = next(
            index for index in range(len(proof.commands))
            if all(command.movement == neutral
                   for command in proof.commands[index:])
        )
        for index in range(tail_start):
            decision = executor.decide(anchor, ledger)
            tick = 11 + index
            executor.register_submission(
                index,
                control_sequence=500 + index,
                requested_movement_tick=decision.expected_movement_tick,
                requested_latest_movement_tick=decision.latest_movement_tick,
            )
            self.applied(
                ledger, anchor, 500 + index, tick,
                proof.commands[index].movement,
                requested_tick=decision.expected_movement_tick,
                requested_latest_tick=decision.latest_movement_tick,
            )
            anchor = replace(
                anchor,
                observation_sequence_id=anchor.observation_sequence_id + 1,
                movement_tick_id=tick,
                physics_state=proof.trajectory[index + 1],
            )

        coasting = executor.decide(anchor, ledger)
        self.assertEqual(coasting.reason, "coast_to_verified_landing")
        disturbed_tick = anchor.movement_tick_id + 1
        self.applied(
            ledger, anchor, 900, disturbed_tick, MovementV1(strafe=1),
        )
        disturbed = replace(
            anchor,
            observation_sequence_id=anchor.observation_sequence_id + 1,
            movement_tick_id=disturbed_tick,
            physics_state=replace(
                proof.trajectory[disturbed_tick - 10],
                movement_tick_id=disturbed_tick,
                on_ground=False,
            ),
        )

        recovering = executor.decide(disturbed, ledger)

        self.assertIs(
            recovering.state, VerifiedMotionExecutorState.RECOVERING,
        )
        self.assertEqual(recovering.movement, MovementV1())
        self.assertEqual(
            recovering.reason,
            "coast_input_not_neutral_retain_landing",
        )
        self.assertFalse(recovering.submittable_as_verified_command)

    def test_cancel_in_air_retains_landing_responsibility(self):
        anchor, candidate = self.admitted()
        executor = VerifiedMotionExecutor()
        executor.start(candidate)
        airborne = replace(
            anchor,
            movement_tick_id=11,
            physics_state=replace(candidate.proof.trajectory[1], on_ground=False),
        )

        executor.cancel(airborne)
        recovering = executor.decide(airborne, InputApplicationLedger())
        self.assertIs(recovering.state, VerifiedMotionExecutorState.RECOVERING)
        self.assertEqual(recovering.movement,
                         candidate.proof.commands[0].movement)
        self.assertEqual(recovering.reason,
                         "complete_verified_landing_after_cancel")

        landed = replace(
            airborne,
            movement_tick_id=candidate.proof.exit_state.movement_tick_id,
            physics_state=candidate.proof.exit_state,
        )
        cancelled = executor.decide(landed, InputApplicationLedger())
        self.assertIs(cancelled.state, VerifiedMotionExecutorState.CANCELLED)

    def test_world_dependency_change_stops_ground_execution(self):
        anchor, candidate = self.admitted()
        executor = VerifiedMotionExecutor()
        executor.start(candidate)

        decision = executor.decide(
            anchor, InputApplicationLedger(),
            changed_cells=(candidate.proof.world_dependencies[0],),
        )

        self.assertIs(decision.state, VerifiedMotionExecutorState.INPUT_LOST)
        self.assertEqual(decision.reason, "world_dependency_changed_during_execution")
        self.assertEqual(decision.movement, MovementV1())

    def test_world_dependency_change_in_air_retains_landing_responsibility(self):
        anchor, candidate = self.admitted()
        executor = VerifiedMotionExecutor()
        executor.start(candidate)
        airborne = replace(
            anchor,
            movement_tick_id=12,
            physics_state=replace(candidate.proof.trajectory[2], on_ground=False),
        )

        decision = executor.decide(
            airborne, InputApplicationLedger(),
            changed_cells=(candidate.proof.world_dependencies[0],),
        )

        self.assertIs(decision.state, VerifiedMotionExecutorState.RECOVERING)
        self.assertEqual(decision.reason, "world_dependency_changed_retain_landing")
        self.assertFalse(decision.submittable_as_verified_command)

    def test_world_dependency_change_after_air_cancel_discards_verified_remainder(self):
        anchor, candidate = self.admitted()
        executor = VerifiedMotionExecutor()
        executor.start(candidate)
        ledger = InputApplicationLedger()
        airborne = replace(
            anchor,
            movement_tick_id=12,
            physics_state=replace(candidate.proof.trajectory[2], on_ground=False),
        )
        executor.cancel(airborne)
        changed = candidate.proof.world_dependencies[0]

        decision = executor.decide(airborne, ledger, changed_cells=(changed,))

        self.assertEqual(decision.state, VerifiedMotionExecutorState.RECOVERING)
        self.assertEqual(decision.movement, MovementV1())
        self.assertEqual(decision.reason, "world_dependency_changed_retain_landing")
        landed = replace(
            airborne,
            observation_sequence_id=airborne.observation_sequence_id + 1,
            movement_tick_id=airborne.movement_tick_id + 1,
            physics_state=replace(
                airborne.physics_state,
                movement_tick_id=airborne.movement_tick_id + 1,
                velocity_blocks_per_tick=(0.0, 0.0, 0.0),
                on_ground=True,
            ),
        )
        terminal = executor.decide(landed, ledger)
        self.assertEqual(terminal.state, VerifiedMotionExecutorState.INPUT_LOST)
        self.assertEqual(decision.movement, MovementV1())


class VerifiedMotionRouteIntegrationTests(unittest.TestCase):
    @staticmethod
    def frame(world, state, sequence):
        x, y, z = state.position
        stamp = ObservationStamp(
            state.session, sequence, sequence, "test", sequence * 50_000_000,
        )

        body = BodyState(
            state.session, sequence, stamp, state.position,
            tuple(value * 20.0 for value in state.velocity_blocks_per_tick),
            state.yaw_radians, state.pitch_radians, state.pose,
            Aabb(x - state.body_width / 2.0, y, z - state.body_width / 2.0,
                 x + state.body_width / 2.0, y + state.body_height,
                 z + state.body_width / 2.0),
            state.on_ground, state.horizontal_collision,
            state.vertical_collision, is_sprinting=state.sprinting,
            is_sneaking=state.sneaking, food_points=state.food_points,
            saturation_points=state.saturation_points,
        )
        return NavigationFrame(state.session, body, world, "fabric")

    def coordinator_fixture(self, route_id="coordinator-lifecycle"):
        anchor, physics_world, _, _ = fixture()
        start_id = SurfaceNodeId(0, 0, 64, 0)
        end_id = SurfaceNodeId(0, 2, 64, 0)
        start_surface = SupportSurface(
            start_id, (.5, 64.0, .5), HorizontalRegion(0, 0, 1, 1),
            1.0, ("minecraft:grass_block",), (),
        )
        end_surface = SupportSurface(
            end_id, (.5, 64.0, 2.5), HorizontalRegion(0, 2, 1, 3),
            1.0, ("minecraft:grass_block",), (),
        )
        active = ActiveRoute(
            route_id, 1, "request", "goal", 1,
            anchor.session.value, None, 2.0, 0.0, (),
            ExecutableCorridor((start_id, end_id), (), 2.0, end_id),
            ActionRoute(route_id, (JumpGapSegment(
                JumpGapEdge(start_id, end_id, "test-jump-gap", .9, ()),
                start_surface, end_surface, (),
            ),)),
            planning_generation=2,
        )
        executor = ActionRouteExecutor(ground_profile(), ActionProfiles({'jump_up': jump_profile(), 'step': step_profile(), **{profile.mode.value: profile for profile in (air_profile(MovementMode.JUMP_GAP),)}}))
        return anchor, physics_world, active, executor

    def test_supported_gap_requires_precomputed_result_without_inline_solving(self):
        anchor, physics_world, active, _ = self.coordinator_fixture(
            "precomputed-gap-required",
        )

        with patch(
            "mc2p.motion_nav.motion_coordination.solve_air_transition",
            side_effect=AssertionError("control path must not solve inline"),
            create=True,
        ):
            prepared = prepare_planned_air_transition(
                active, 0, anchor, physics_world,
                candidate_revision=1, intended_start_tick=11,
            )

        self.assertIs(
            prepared.status, GapPreparationStatus.PRECOMPUTED_REQUIRED,
        )
        self.assertEqual(prepared.reason, "precomputed_required")
        self.assertIsNone(prepared.solve_result)
        self.assertIsNone(prepared.candidate)

    def unstarted_verified_gap(self, route_id):
        anchor, physics_world, active, executor = self.coordinator_fixture(route_id)
        solved = solve_planned_gap(active, 0, anchor, physics_world, 11)
        prepared = prepare_planned_air_transition(
            active, 0, anchor, physics_world,
            candidate_revision=1, intended_start_tick=11, precomputed=solved,
        )
        self.assertIs(prepared.status, GapPreparationStatus.READY)
        frame = self.frame(physics_world._world, anchor.physics_state, 1)
        executor.start(active.action_route, frame, verified_motion=(prepared.candidate,))
        self.assertFalse(executor.current_verified_action_started())
        return anchor, executor, frame

    def test_discard_unstarted_input_lost_proof_returns_to_waiting_for_motion(self):
        anchor, executor, frame = self.unstarted_verified_gap("discard-input-lost")
        executor.state = ActionRouteState.INPUT_LOST

        self.assertTrue(executor.discard_unstarted_verified_motion())

        self.assertIs(executor.state, ActionRouteState.RUNNING)
        self.assertFalse(executor.has_verified_motion(0))
        decision = executor.decide(frame, state_anchor=anchor,
            input_ledger=InputApplicationLedger())
        self.assertIs(decision.state, ActionRouteState.RUNNING)
        self.assertEqual(decision.reason_code, "awaiting_verified_motion")
        self.assertFalse(decision.submit_input)

    def test_discard_unstarted_failed_proof_preserves_failed_state(self):
        _, executor, _ = self.unstarted_verified_gap("discard-failed")
        executor.state = ActionRouteState.FAILED

        self.assertTrue(executor.discard_unstarted_verified_motion())

        self.assertIs(executor.state, ActionRouteState.FAILED)
        self.assertFalse(executor.has_verified_motion(0))

    def test_motion_coordinator_requires_explicit_task_ledger(self):
        _, _, active, executor = self.coordinator_fixture("explicit-ledger")
        with MotionSolverWorker(max_pending=1) as worker:
            with self.assertRaises(TypeError):
                MotionRouteCoordinator(active, executor, worker)

    def test_action_index_advancement_starts_a_new_local_attempt_chain(self):
        _, _, active, executor = self.coordinator_fixture("local-chain-reset")
        ledger = RetryLedger("motion-task")
        with MotionSolverWorker(max_pending=1) as worker:
            coordinator = MotionRouteCoordinator(
                active, executor, worker, retry_ledger=ledger,
                computation_scope=AsyncComputationScope((active).world_session, (ledger).task_id, 1),
            )
            coordinator._record_local_failure("candidate-a")
            coordinator._record_local_failure("worker-b")
            self.assertEqual(coordinator._local_attempts.failure_count, 2)

            executor.action_index = 1
            coordinator._record_local_failure("new-action-a")

            self.assertEqual(coordinator._local_attempts.failure_count, 1)
            self.assertEqual(ledger.total_recovery_starts, 0)

    def test_stop_request_does_not_reset_attempts_while_route_owner_remains(self):
        anchor, physics_world, active, executor = self.coordinator_fixture(
            "stop-retains-local-chain",
        )
        ledger = RetryLedger("motion-task")
        frame = self.frame(physics_world._world, anchor.physics_state, 1)
        with MotionSolverWorker(max_pending=1) as worker:
            coordinator = MotionRouteCoordinator(
                active, executor, worker, retry_ledger=ledger,
                computation_scope=AsyncComputationScope((active).world_session, (ledger).task_id, 1),
            )
            coordinator.start(frame)
            coordinator._record_local_failure("candidate-a")
            coordinator._record_local_failure("worker-b")

            RouteControl(active, executor, coordinator).request_stop(
                StopCause.CANCELLED,
            )

            self.assertEqual(coordinator._local_attempts.failure_count, 2)
            third = coordinator._record_local_failure("entry-c")
            self.assertIs(third.verdict, LocalAttemptVerdict.EXHAUSTED)
            self.assertEqual(coordinator._local_attempts.failure_count, 3)
            self.assertEqual(ledger.total_recovery_starts, 0)

    def test_anticipated_entry_failures_share_one_chain_across_candidate_revisions(self):
        anchor, physics_world, active, executor = self.coordinator_fixture(
            "anticipated-entry-chain",
        )
        first = active.action_route.actions[0]
        final_id = SurfaceNodeId(0, 4, 64, 0)
        final_surface = SupportSurface(
            final_id, (.5, 64.0, 4.5), HorizontalRegion(0, 4, 1, 5),
            1.0, ("minecraft:grass_block",), (),
        )
        second = JumpGapSegment(
            JumpGapEdge(
                first.end_surface.node_id, final_id,
                "test-second-jump-gap", .9, (),
            ),
            first.end_surface, final_surface, (),
        )
        active = replace(
            active,
            action_route=ActionRoute(active.route_id, (first, second)),
            corridor=ExecutableCorridor(
                (*active.corridor.node_ids, final_id), (), 4.0, final_id,
            ),
        )
        failure = SolveResult(
            SolveStatus.NO_SOLUTION_WITHIN_SEARCH,
            reasons=("anticipated_entry_changed",),
        )
        rejected = GapPreparationResult(
            GapPreparationStatus.ADMISSION_REJECTED,
            solve_result=failure,
            reason="anticipated_entry_changed",
            retryable=True,
        )
        ledger = RetryLedger("motion-task")
        frame = self.frame(physics_world._world, anchor.physics_state, 1)
        with MotionSolverWorker(max_pending=1) as worker:
            coordinator = MotionRouteCoordinator(
                active, executor, worker, retry_ledger=ledger,
                computation_scope=AsyncComputationScope((active).world_session, (ledger).task_id, 1),
            )
            coordinator.start(frame)
            connection = coordinator._connection_id(1)
            with patch(
                "mc2p.motion_nav.motion_coordination.prepare_planned_air_transition",
                return_value=rejected,
            ):
                for revision in (1, 2, 3):
                    coordinator._pending_connection = connection
                    coordinator._pending_action_index = 1
                    coordinator._accept_result(
                        pending_domain_result(coordinator, connection, revision, failure, anchor),
                        anchor, physics_world, (),
                        current_scope=coordinator.computation_scope,
                    )

            self.assertEqual(coordinator._local_attempts.failure_count, 3)
            self.assertTrue(executor._cancel_requested)
            self.assertEqual(
                coordinator.last_failure_reason,
                "motion_retry_exhausted:anticipated_entry_changed",
            )
            self.assertEqual(ledger.total_recovery_starts, 0)

    def test_delivered_expired_results_share_one_local_chain(self):
        anchor, physics_world, active, executor = self.coordinator_fixture(
            "delivered-expiry-chain",
        )
        clock = [1]
        jobs = []
        ledger = RetryLedger("motion-task")
        frame = self.frame(physics_world._world, anchor.physics_state, 1)
        with MotionSolverWorker(max_pending=1) as worker:
            coordinator = MotionRouteCoordinator(
                active, executor, worker, retry_ledger=ledger,
                clock_ns=lambda: clock[0],
                computation_scope=AsyncComputationScope((active).world_session, (ledger).task_id, 1),
            )
            coordinator.start(frame)
            with patch.object(worker, "is_alive", return_value=True), \
                    patch.object(worker, "poll_available", return_value=()), \
                    patch.object(
                        worker, "submit",
                        side_effect=lambda job: jobs.append(job) or True,
                    ):
                coordinator.decide(
                    frame, anchor, InputApplicationLedger(max_records=64),
                    physics_world, changed_cells=(),
                    current_scope=coordinator.computation_scope,
                )

            for sequence in (2, 3, 4):
                expired = _execute_job(jobs[-1])
                clock[0] += 1_100_000_000
                with patch.object(worker, "is_alive", return_value=True), \
                        patch.object(
                            worker, "poll_available", return_value=(expired,),
                        ), patch.object(
                            worker, "submit",
                            side_effect=lambda job: jobs.append(job) or True,
                        ):
                    coordinator.result_inbox.wake_receiver()
                    self.assertTrue(coordinator.result_inbox.wait_for_receiver(timeout=5))
                    coordinator.decide(
                        self.frame(
                            physics_world._world,
                            anchor.physics_state,
                            sequence,
                        ),
                        anchor, InputApplicationLedger(max_records=64),
                        physics_world, changed_cells=(),
                        current_scope=coordinator.computation_scope,
                    )

            self.assertEqual(coordinator._local_attempts.failure_count, 3)
            self.assertTrue(executor._cancel_requested)
            self.assertEqual(
                coordinator.last_failure_reason,
                "motion_solver_retry_exhausted",
            )
            self.assertEqual(ledger.total_recovery_starts, 0)

    def test_async_missing_cells_require_a_current_result(self):
        missing = ((0, 63, 3),)
        for expired in (False, True):
            with self.subTest(expired=expired):
                anchor, world, active, executor = self.coordinator_fixture()
                clock = [1]
                retry = RetryLedger(active.goal_id)
                frame = self.frame(world._world, anchor.physics_state, 1)
                worker = MotionSolverWorker(max_pending=1)
                self.addCleanup(worker.close)
                coordinator = MotionRouteCoordinator(
                    active, executor, worker, retry_ledger=retry, clock_ns=lambda: clock[0],
                    computation_scope=AsyncComputationScope(active.world_session, retry.task_id, 1),
                )
                coordinator.start(frame)
                result = pending_domain_result(coordinator, coordinator._connection_id(0), 1,
                    SolveResult(SolveStatus.NEEDS_WORLD, missing_cells=missing), anchor)
                if expired:
                    clock[0] += 1_100_000_000
                self.assertFalse(coordinator._accept_result(result, anchor, world, (),
                                 current_scope=coordinator.computation_scope))
                if expired:
                    self.assertIsNone(coordinator.terminal_failure)
                else:
                    decision = coordinator.decide(frame, anchor, InputApplicationLedger(),
                        world, changed_cells=(), current_scope=coordinator.computation_scope)
                    self.assertEqual(decision.missing_cells, missing)

    def test_entry_change_before_submission_shares_one_local_chain(self):
        anchor, physics_world, active, executor = self.coordinator_fixture(
            "submission-entry-chain",
        )
        ledger = RetryLedger("motion-task")
        frame = self.frame(physics_world._world, anchor.physics_state, 1)
        neutral = ActionRouteDecision(
            ActionRouteState.RUNNING,
            MovementV1(),
            None,
            1,
            0,
            "waiting_for_verified_motion",
            (),
            0,
            submit_input=False,
        )
        with MotionSolverWorker(max_pending=1) as worker:
            coordinator = MotionRouteCoordinator(
                active, executor, worker, retry_ledger=ledger,
                computation_scope=AsyncComputationScope((active).world_session, (ledger).task_id, 1),
            )
            coordinator.start(frame)
            with patch.object(
                    executor, "current_verified_motion_can_start",
                    return_value=False,
                ), patch.object(
                    executor, "discard_unstarted_verified_motion",
                ), patch.object(
                    coordinator, "_submit_current",
                ), patch.object(
                    executor, "decide", return_value=neutral,
                ):
                for revision in (1, 2, 3):
                    coordinator._candidate_revision = revision
                    coordinator.decide(
                        self.frame(
                            physics_world._world,
                            anchor.physics_state,
                            revision,
                        ),
                        anchor, InputApplicationLedger(max_records=64),
                        physics_world, changed_cells=(),
                        current_scope=coordinator.computation_scope,
                    )

            self.assertEqual(coordinator._local_attempts.failure_count, 3)
            self.assertTrue(executor._cancel_requested)
            self.assertEqual(
                coordinator.last_failure_reason,
                "verified_entry_changed_before_submission",
            )
            self.assertEqual(ledger.total_recovery_starts, 0)

    def test_two_motion_routes_can_only_use_the_same_explicit_task_ledger(self):
        _, _, first_route, first_executor = self.coordinator_fixture("route-one")
        _, _, second_route, second_executor = self.coordinator_fixture("route-two")
        ledger = RetryLedger("shared-motion-task")
        with MotionSolverWorker(max_pending=2) as worker:
            first = MotionRouteCoordinator(
                first_route, first_executor, worker, retry_ledger=ledger,
                computation_scope=AsyncComputationScope((first_route).world_session, (ledger).task_id, 1),
            )
            second = MotionRouteCoordinator(
                second_route, second_executor, worker, retry_ledger=ledger,
                computation_scope=AsyncComputationScope((second_route).world_session, (ledger).task_id, 1),
            )

            self.assertIs(first.retry_ledger, ledger)
            self.assertIs(second.retry_ledger, ledger)
            self.assertEqual(first.retry_ledger.task_id, "shared-motion-task")

    def test_old_motion_revision_cannot_terminate_new_revision(self):
        from mc2p.motion_nav.async_work import AsyncAdmissionDisposition
        anchor, physics_world, active, executor = self.coordinator_fixture(
            "stale-motion-revision",
        )
        clock = [1]
        worker = MotionSolverWorker(max_pending=1)
        jobs = []
        try:
            coordinator = MotionRouteCoordinator(
                active, executor, worker, retry_ledger=RetryLedger(active.goal_id),
                clock_ns=lambda: clock[0],
                computation_scope=AsyncComputationScope((active).world_session, (RetryLedger(active.goal_id)).task_id, 1),
            )
            current_frame = self.frame(
                physics_world._world, anchor.physics_state, 1,
            )
            coordinator.start(current_frame)
            with patch.object(worker, "is_alive", return_value=True), \
                    patch.object(worker, "poll_available", return_value=()), \
                    patch.object(
                        worker, "submit",
                        side_effect=lambda job: jobs.append(job) or True,
                    ):
                coordinator.decide(
                    current_frame, anchor,
                    InputApplicationLedger(max_records=64),
                    physics_world, changed_cells=(),
                    current_scope=coordinator.computation_scope,
                )
            old_result = _execute_job(jobs[0])
            old_identity = jobs[0].work_identity
            clock[0] += 1_100_000_000
            deliver_late = threading.Event()
            with patch.object(worker, "is_alive", return_value=True), \
                    patch.object(
                        worker, "poll_available",
                        side_effect=lambda: (old_result,) if deliver_late.is_set() else (),
                    ), patch.object(
                        worker, "submit",
                        side_effect=lambda job: jobs.append(job) or True,
                    ):
                # Expire the old computation before the background receiver
                # sees its mocked late result.
                coordinator.decide(
                    self.frame(physics_world._world, anchor.physics_state, 2),
                    anchor, InputApplicationLedger(max_records=64),
                    physics_world, changed_cells=(),
                    current_scope=coordinator.computation_scope,
                )
                deliver_late.set()
                coordinator.result_inbox.wake_receiver()
                self.assertTrue(coordinator.result_inbox.wait_for_receiver(timeout=5))
                decision = coordinator.decide(
                    self.frame(physics_world._world, anchor.physics_state, 2),
                    anchor, InputApplicationLedger(max_records=64),
                    physics_world, changed_cells=(),
                    current_scope=coordinator.computation_scope,
                    result_poll_sequence=3,
                )

            self.assertEqual(len(jobs), 2)
            self.assertNotEqual(jobs[1].work_identity, old_identity)
            self.assertEqual(
                coordinator._work_identity, jobs[1].work_identity,
            )
            self.assertIs(executor.state, ActionRouteState.RUNNING)
            self.assertTrue(decision.submit_input)
            self.assertIsNone(decision.verified_command_index)
            self.assertIs(
                coordinator.last_admission.disposition,
                AsyncAdmissionDisposition.DISCARDED_LATE,
            )
            self.assertEqual(
                coordinator.last_admission.identity, old_identity,
            )
            self.assertNotEqual(
                coordinator.last_admission.identity,
                coordinator._work_identity,
            )
            self.assertGreater(
                coordinator.last_admission.deadline_monotonic_ns, 0,
            )
        finally:
            worker.close()

    def test_motion_backpressure_uses_fixed_deadline_and_shared_retry_limit(self):
        anchor, physics_world, active, executor = self.coordinator_fixture(
            "bounded-motion-backpressure",
        )
        clock = [1]
        worker = MotionSolverWorker(max_pending=1)
        try:
            coordinator = MotionRouteCoordinator(
                active, executor, worker, retry_ledger=RetryLedger(active.goal_id),
                clock_ns=lambda: clock[0],
                computation_scope=AsyncComputationScope((active).world_session, (RetryLedger(active.goal_id)).task_id, 1),
            )
            coordinator.start(self.frame(
                physics_world._world, anchor.physics_state, 1,
            ))
            decision = None
            with patch.object(worker, "is_alive", return_value=True), \
                    patch.object(worker, "poll_available", return_value=()), \
                    patch.object(worker, "submit", return_value=False):
                for sequence in range(1, 5):
                    decision = coordinator.decide(
                        self.frame(
                            physics_world._world, anchor.physics_state,
                            sequence,
                        ),
                        anchor, InputApplicationLedger(max_records=64),
                        physics_world, changed_cells=(),
                        current_scope=coordinator.computation_scope,
                    )
                    clock[0] += 1_100_000_000

            self.assertIs(decision.state, ActionRouteState.UNSUPPORTED)
            self.assertEqual(
                decision.reason_code,
                "motion_unsolvable:motion_solver_retry_exhausted",
            )
            self.assertEqual(coordinator.retry_ledger.total_recovery_starts, 0)
            self.assertEqual(coordinator._local_attempts.failure_count, 3)
        finally:
            worker.close()

    def test_action_route_uses_admitted_proof_and_hands_off_without_extra_frame(self):
        anchor, reusable = solved_candidate()
        reusable = replace(
            reusable, context=replace(reusable.context, action_index=0),
        )
        admitted_result = MotionCandidateAdmitter().admit(
            reusable, anchor,
            planning_request_id="request-1", planning_generation=4,
            goal_id="goal-1", goal_revision=2,
            route_id="route-1", route_revision=3,
            action_index=0, candidate_revision=5,
            damage_budget=TaskDamageBudget(), intended_start_tick=11,
            changed_cells=(),
        )
        self.assertIs(admitted_result.status, MotionCandidateStatus.ACCEPTED)
        admitted = admitted_result.candidate
        start_id = SurfaceNodeId(0, 0, 64, 0)
        end_id = SurfaceNodeId(0, 2, 64, 0)
        start_surface = SupportSurface(
            start_id, (.5, 64.0, .5), HorizontalRegion(0, 0, 1, 1),
            1.0, ("minecraft:grass_block",), (),
        )
        end_surface = SupportSurface(
            end_id, (.5, 64.0, 2.5), HorizontalRegion(0, 2, 1, 3),
            1.0, ("minecraft:grass_block",), (),
        )
        edge = JumpGapEdge(start_id, end_id, "test-jump-gap", .9, ())
        route = ActionRoute(
            "route-1",
            (JumpGapSegment(edge, start_surface, end_surface, ()),),
        )
        _, physics_world, _, _ = fixture()
        world = physics_world._world
        executor = ActionRouteExecutor(ground_profile(), ActionProfiles({'jump_up': jump_profile(), 'step': step_profile(), **{profile.mode.value: profile for profile in (air_profile(MovementMode.JUMP_GAP),)}}))
        executor.start(
            route, self.frame(world, anchor.physics_state, 1),
            verified_motion=(admitted,),
        )
        ledger = InputApplicationLedger(max_records=64)
        current_anchor = anchor
        final = None
        tail_start = next(
            index for index in range(len(admitted.proof.commands))
            if all(command.movement == MovementV1()
                   for command in admitted.proof.commands[index:])
        )
        for index, command in enumerate(admitted.proof.commands[:tail_start]):
            decision = executor.decide(
                self.frame(world, current_anchor.physics_state, index + 2),
                state_anchor=current_anchor, input_ledger=ledger,
            )
            self.assertTrue(decision.submit_input)
            self.assertEqual(decision.movement, command.movement)
            tick = admitted.intended_start_tick + index
            executor.register_verified_submission(
                index, control_sequence=100 + index,
                requested_movement_tick=tick,
            )
            waiting = executor.decide(
                self.frame(world, current_anchor.physics_state, index + 50),
                state_anchor=current_anchor, input_ledger=ledger,
            )
            self.assertFalse(waiting.submit_input)
            self.assertEqual(waiting.reason_code, "awaiting_application")
            VerifiedMotionExecutorTests.applied(
                ledger, anchor, 100 + index, tick, command.movement,
            )
            next_state = admitted.proof.trajectory[index + 1]
            current_anchor = replace(
                anchor,
                observation_sequence_id=anchor.observation_sequence_id + index + 1,
                movement_tick_id=tick,
                physics_state=next_state,
            )
            final = executor.decide(
                self.frame(world, next_state, index + 100),
                state_anchor=current_anchor, input_ledger=ledger,
            )
        self.assertEqual(final.reason_code, "coast_to_verified_landing")
        self.assertIsNone(final.verified_command_index)
        landed_tick = admitted.intended_start_tick + len(admitted.proof.commands) - 1
        exit_state = replace(
            admitted.proof.start_variant(admitted.intended_start_tick).exit_state,
            movement_tick_id=landed_tick,
        )
        current_anchor = replace(
            current_anchor,
            observation_sequence_id=current_anchor.observation_sequence_id + 1,
            movement_tick_id=landed_tick,
            physics_state=exit_state,
        )
        for tick in range(
                admitted.intended_start_tick + tail_start, landed_tick + 1):
            VerifiedMotionExecutorTests.applied(
                ledger, current_anchor, 900 + tick, tick, MovementV1(),
            )
        final = executor.decide(
            self.frame(world, exit_state, 200),
            state_anchor=current_anchor, input_ledger=ledger,
        )
        self.assertIs(final.state, ActionRouteState.COMPLETE)
        self.assertEqual(final.reason_code, "action_route_complete")

    def test_walk_hands_moving_body_to_verified_gap_without_braking_to_rest(self):
        anchor, physics_world, _, _ = fixture()
        anchor = replace(
            anchor,
            physics_state=replace(
                anchor.physics_state,
                velocity_blocks_per_tick=(0.0, -0.0784000015258789, 0.1),
            ),
        )
        start_id = SurfaceNodeId(0, 0, 64, 0)
        end_id = SurfaceNodeId(0, 2, 64, 0)
        start_surface = SupportSurface(
            start_id, (.5, 64.0, .5), HorizontalRegion(0, 0, 1, 1),
            1.0, ("minecraft:grass_block",), (),
        )
        end_surface = SupportSurface(
            end_id, (.5, 64.0, 2.5), HorizontalRegion(0, 2, 1, 3),
            1.0, ("minecraft:grass_block",), (),
        )
        action_route = ActionRoute("moving-gap-handoff", (
            WalkSegment(
                FixedRoute("moving-gap-approach", (RoutePoint(.5, 64.0, .5),)),
                (start_id,), (),
            ),
            JumpGapSegment(
                JumpGapEdge(start_id, end_id, "test-jump-gap", .9, ()),
                start_surface, end_surface, (),
            ),
        ))
        active = ActiveRoute(
            "moving-gap-handoff", 1, "request", "goal", 1,
            anchor.session.value, None, 2.0, 0.0, (),
            ExecutableCorridor((start_id, end_id), (), 2.0, end_id),
            action_route, planning_generation=2,
        )
        solved = solve_planned_gap(active, 1, anchor, physics_world, 11)
        prepared = prepare_planned_air_transition(
            active, 1, anchor, physics_world,
            candidate_revision=1, intended_start_tick=11,
            precomputed=solved,
        )
        self.assertIs(prepared.status, GapPreparationStatus.READY)
        executor = ActionRouteExecutor(ground_profile(), ActionProfiles({'jump_up': jump_profile(), 'step': step_profile(), **{profile.mode.value: profile for profile in (air_profile(MovementMode.JUMP_GAP),)}}))
        current_frame = self.frame(
            physics_world._world, anchor.physics_state, 1,
        )
        executor.start(
            action_route, current_frame,
            verified_motion=(prepared.candidate,),
        )

        ledger = InputApplicationLedger(max_records=64)
        decision = executor.decide(
            current_frame, state_anchor=anchor,
            input_ledger=ledger,
        )

        self.assertIs(decision.state, ActionRouteState.RUNNING)
        self.assertEqual(decision.action_index, 1)
        self.assertTrue(decision.submit_input)
        self.assertTrue(decision.movement.jump)
        self.assertEqual(decision.verified_command_index, 0)
        self.assertNotIn(decision.reason_code, {"goal_braking", "awaiting_verified_motion"})
        self.assertIsNotNone(decision.route_progress_evidence)
        self.assertEqual(decision.route_progress_evidence.action_index, 0)
        self.assertEqual(
            decision.route_progress_evidence.fixed_route_id,
            "moving-gap-approach",
        )
        self.assertEqual(
            decision.route_progress_evidence.observation_sequence_id,
            current_frame.body.sequence_id,
        )
        self.assertEqual(ledger.snapshot(), ())

    def test_action_route_rejects_raw_or_wrong_route_proofs(self):
        anchor, reusable = solved_candidate()
        start_id = SurfaceNodeId(0, 0, 64, 0)
        end_id = SurfaceNodeId(0, 2, 64, 0)
        surface_a = SupportSurface(
            start_id, (.5, 64.0, .5), HorizontalRegion(0, 0, 1, 1),
            1.0, ("minecraft:grass_block",), (),
        )
        surface_b = SupportSurface(
            end_id, (.5, 64.0, 2.5), HorizontalRegion(0, 2, 1, 3),
            1.0, ("minecraft:grass_block",), (),
        )
        route = ActionRoute(
            "another-route",
            (JumpGapSegment(
                JumpGapEdge(start_id, end_id, "test-jump-gap", .9, ()),
                surface_a, surface_b, (),
            ),),
        )
        _, physics_world, _, _ = fixture()
        executor = ActionRouteExecutor(ground_profile(), ActionProfiles({'jump_up': jump_profile(), 'step': step_profile(), **{profile.mode.value: profile for profile in (air_profile(MovementMode.JUMP_GAP),)}}))
        with self.assertRaises(ContractViolation):
            executor.start(
                route, self.frame(physics_world._world, anchor.physics_state, 1),
                verified_motion=(reusable,),
            )

    def test_gap_route_requires_verified_motion_by_default_then_accepts_it(self):
        anchor, physics_world, _, _ = fixture()
        start_id = SurfaceNodeId(0, 0, 64, 0)
        end_id = SurfaceNodeId(0, 2, 64, 0)
        start_surface = SupportSurface(
            start_id, (.5, 64.0, .5), HorizontalRegion(0, 0, 1, 1),
            1.0, ("minecraft:grass_block",), (),
        )
        end_surface = SupportSurface(
            end_id, (.5, 64.0, 2.5), HorizontalRegion(0, 2, 1, 3),
            1.0, ("minecraft:grass_block",), (),
        )
        action_route = ActionRoute(
            "required-gap",
            (JumpGapSegment(
                JumpGapEdge(start_id, end_id, "test-jump-gap", .9, ()),
                start_surface, end_surface, (),
            ),),
        )
        active = ActiveRoute(
            "required-gap", 1, "request", "goal", 1,
            anchor.session.value, None, 2.0, 0.0, (),
            ExecutableCorridor((start_id, end_id), (), 2.0, end_id),
            action_route, planning_generation=2,
        )
        solved = solve_planned_gap(active, 0, anchor, physics_world, 11)
        prepared = prepare_planned_air_transition(
            active, 0, anchor, physics_world,
            candidate_revision=1, intended_start_tick=11,
            precomputed=solved,
        )
        executor = ActionRouteExecutor(ground_profile(), ActionProfiles({'jump_up': jump_profile(), 'step': step_profile(), **{profile.mode.value: profile for profile in (air_profile(MovementMode.JUMP_GAP),)}}))
        frame = self.frame(physics_world._world, anchor.physics_state, 1)
        executor.start(action_route, frame)

        waiting = executor.decide(
            frame, state_anchor=anchor,
            input_ledger=InputApplicationLedger(max_records=64),
        )
        self.assertIs(waiting.state, ActionRouteState.RUNNING)
        self.assertFalse(waiting.submit_input)
        self.assertEqual(waiting.reason_code, "awaiting_verified_motion")

        cancelled_executor = ActionRouteExecutor(ground_profile(), ActionProfiles({'jump_up': jump_profile(), 'step': step_profile(), **{profile.mode.value: profile for profile in (air_profile(MovementMode.JUMP_GAP),)}}))
        cancelled_executor.start(action_route, frame)
        cancelled_executor.cancel()
        for _ in range(3):
            cancelled = cancelled_executor.decide(
                frame, state_anchor=anchor,
                input_ledger=InputApplicationLedger(max_records=64),
            )
            self.assertIs(cancelled.state, ActionRouteState.CANCELLED)
            self.assertFalse(cancelled.submit_input)
            self.assertEqual(cancelled.reason_code, "cancelled")

        executor.install_verified_motion(prepared.candidate)
        started = executor.decide(
            frame, state_anchor=anchor,
            input_ledger=InputApplicationLedger(max_records=64),
        )
        self.assertTrue(started.submit_input)
        self.assertEqual(started.movement,
                         prepared.candidate.proof.commands[0].movement)

    def test_online_coordinator_delivers_background_motion_to_waiting_route(self):
        import time
        anchor, physics_world, _, _ = fixture()
        start_id = SurfaceNodeId(0, 0, 64, 0)
        end_id = SurfaceNodeId(0, 2, 64, 0)
        start_surface = SupportSurface(
            start_id, (.5, 64.0, .5), HorizontalRegion(0, 0, 1, 1),
            1.0, ("minecraft:grass_block",), (),
        )
        end_surface = SupportSurface(
            end_id, (.5, 64.0, 2.5), HorizontalRegion(0, 2, 1, 3),
            1.0, ("minecraft:grass_block",), (),
        )
        action_route = ActionRoute(
            "coordinated-gap",
            (JumpGapSegment(
                JumpGapEdge(start_id, end_id, "test-jump-gap", .9, ()),
                start_surface, end_surface, (),
            ),),
        )
        active = ActiveRoute(
            "coordinated-gap", 1, "request", "goal", 1,
            anchor.session.value, None, 2.0, 0.0, (),
            ExecutableCorridor((start_id, end_id), (), 2.0, end_id),
            action_route, planning_generation=2,
        )
        executor = ActionRouteExecutor(ground_profile(), ActionProfiles({'jump_up': jump_profile(), 'step': step_profile(), **{profile.mode.value: profile for profile in (air_profile(MovementMode.JUMP_GAP),)}}))
        frame = self.frame(physics_world._world, anchor.physics_state, 1)
        ledger = InputApplicationLedger(max_records=64)
        with MotionSolverWorker(max_pending=4) as worker:
            coordinator = MotionRouteCoordinator(
                active, executor, worker, retry_ledger=RetryLedger(active.goal_id),
                computation_scope=AsyncComputationScope((active).world_session, (RetryLedger(active.goal_id)).task_id, 1),
            )
            coordinator.start(frame)
            decision = coordinator.decide(
                frame, anchor, ledger, physics_world, changed_cells=(),
                current_scope=coordinator.computation_scope,
            )
            self.assertTrue(decision.submit_input)
            self.assertIsNone(decision.verified_command_index)
            from tests.motion_nav.preparation_fixture import apply_tick
            anchor = apply_tick(anchor, physics_world, ledger, decision.movement)
            frame = self.frame(physics_world._world, anchor.physics_state, 2)
            deadline = time.perf_counter() + 5.0
            poll_sequence = 1
            while decision.verified_command_index is None and time.perf_counter() < deadline:
                time.sleep(.01)
                poll_sequence += 1
                decision = coordinator.decide(
                    frame, anchor, ledger, physics_world, changed_cells=(),
                    result_poll_sequence=poll_sequence,
                    current_scope=coordinator.computation_scope,
                )

        self.assertTrue(decision.submit_input)
        self.assertTrue(decision.movement.jump)
        self.assertEqual(decision.verified_command_index, 0)
        self.assertEqual(
            decision.expected_movement_tick,
            anchor.movement_tick_id + 1,
        )
        self.assertGreaterEqual(
            decision.latest_movement_tick,
            decision.expected_movement_tick,
        )
        self.assertEqual(executor.action_index, 0)

    def test_coordinator_aligns_a_safe_gap_entry_before_background_solving(self):
        import time
        anchor, physics_world, _, _ = fixture()
        misaligned_state = replace(
            anchor.physics_state,
            yaw_radians=-math.pi / 4,
        )
        anchor = replace(anchor, physics_state=misaligned_state)
        start_id = SurfaceNodeId(0, 0, 64, 0)
        end_id = SurfaceNodeId(0, 2, 64, 0)
        start_surface = SupportSurface(
            start_id, (.5, 64.0, .5), HorizontalRegion(0, 0, 1, 1),
            1.0, ("minecraft:grass_block",), (),
        )
        end_surface = SupportSurface(
            end_id, (.5, 64.0, 2.5), HorizontalRegion(0, 2, 1, 3),
            1.0, ("minecraft:grass_block",), (),
        )
        action_route = ActionRoute(
            "align-before-gap",
            (JumpGapSegment(
                JumpGapEdge(start_id, end_id, "test-jump-gap", .9, ()),
                start_surface, end_surface, (),
            ),),
        )
        active = ActiveRoute(
            "align-before-gap", 1, "request", "goal", 1,
            anchor.session.value, None, 2.0, 0.0, (),
            ExecutableCorridor((start_id, end_id), (), 2.0, end_id),
            action_route, planning_generation=2,
        )
        executor = ActionRouteExecutor(ground_profile(), ActionProfiles({'jump_up': jump_profile(), 'step': step_profile(), **{profile.mode.value: profile for profile in (air_profile(MovementMode.JUMP_GAP),)}}))
        frame = self.frame(physics_world._world, misaligned_state, 1)
        ledger = InputApplicationLedger(max_records=64)
        with MotionSolverWorker(max_pending=4) as worker:
            coordinator = MotionRouteCoordinator(
                active, executor, worker, retry_ledger=RetryLedger(active.goal_id),
                computation_scope=AsyncComputationScope((active).world_session, (RetryLedger(active.goal_id)).task_id, 1),
            )
            coordinator.start(frame)

            aligning = coordinator.decide(
                frame, anchor, ledger, physics_world, changed_cells=(),
                current_scope=coordinator.computation_scope,
            )

            self.assertTrue(aligning.submit_input)
            self.assertEqual(
                aligning.reason_code, "aligning_verified_motion_heading",
            )
            self.assertEqual(aligning.movement, MovementV1())
            self.assertIsNotNone(aligning.look)
            self.assertAlmostEqual(aligning.look.yaw_delta_degrees, 36.0)
            self.assertIsNone(coordinator._pending_connection)

            aligned_state = replace(misaligned_state, yaw_radians=0.0)
            aligned_anchor = replace(anchor, physics_state=aligned_state)
            aligned_frame = self.frame(
                physics_world._world, aligned_state, 2,
            )
            decision = coordinator.decide(
                aligned_frame, aligned_anchor, ledger, physics_world,
                changed_cells=(),
                current_scope=coordinator.computation_scope,
            )
            from tests.motion_nav.preparation_fixture import apply_tick
            aligned_anchor = apply_tick(aligned_anchor, physics_world, ledger, decision.movement)
            aligned_frame = self.frame(physics_world._world, aligned_anchor.physics_state, 3)
            deadline = time.perf_counter() + 5.0
            poll_sequence = 2
            while decision.verified_command_index is None and time.perf_counter() < deadline:
                time.sleep(.01)
                poll_sequence += 1
                decision = coordinator.decide(
                    aligned_frame, aligned_anchor, ledger, physics_world,
                    changed_cells=(), result_poll_sequence=poll_sequence,
                    current_scope=coordinator.computation_scope,
                )

        self.assertTrue(decision.submit_input)
        self.assertTrue(decision.movement.jump)
        self.assertEqual(decision.verified_command_index, 0)

    def test_coordinator_prepares_next_gap_from_the_next_applied_walk_state(self):
        anchor, physics_world, _, _ = fixture()
        anchor = replace(
            anchor,
            physics_state=replace(
                anchor.physics_state,
                position=(.5, 64.0, .2),
                velocity_blocks_per_tick=(0.0, -0.0784000015258789, 0.1),
            ),
        )
        start_id = SurfaceNodeId(0, 0, 64, 0)
        end_id = SurfaceNodeId(0, 2, 64, 0)
        start_surface = SupportSurface(
            start_id, (.5, 64.0, .5), HorizontalRegion(0, 0, 1, 1),
            1.0, ("minecraft:grass_block",), (),
        )
        end_surface = SupportSurface(
            end_id, (.5, 64.0, 2.5), HorizontalRegion(0, 2, 1, 3),
            1.0, ("minecraft:grass_block",), (),
        )
        action_route = ActionRoute("predicted-gap", (
            WalkSegment(
                FixedRoute("predicted-approach", (
                    RoutePoint(.5, 64.0, .2),
                    RoutePoint(.5, 64.0, .5),
                )),
                (start_id,), (),
            ),
            JumpGapSegment(
                JumpGapEdge(start_id, end_id, "test-jump-gap", .9, ()),
                start_surface, end_surface, (),
            ),
        ))
        active = ActiveRoute(
            "predicted-gap", 1, "request", "goal", 1,
            anchor.session.value, None, 2.3, 0.0, (),
            ExecutableCorridor((start_id, end_id), (), 2.3, end_id),
            action_route, planning_generation=2,
        )
        executor = ActionRouteExecutor(ground_profile(), ActionProfiles({'jump_up': jump_profile(), 'step': step_profile(), **{profile.mode.value: profile for profile in (air_profile(MovementMode.JUMP_GAP),)}}))
        current_frame = self.frame(
            physics_world._world, anchor.physics_state, 1,
        )
        jobs = []
        with MotionSolverWorker(max_pending=1) as worker:
            coordinator = MotionRouteCoordinator(
                active, executor, worker, retry_ledger=RetryLedger(active.goal_id),
                computation_scope=AsyncComputationScope((active).world_session, (RetryLedger(active.goal_id)).task_id, 1),
            )
            coordinator.start(current_frame)
            with (
                patch.object(worker, "is_alive", return_value=True),
                patch.object(worker, "poll_available", return_value=()),
                patch.object(
                    worker, "submit",
                    side_effect=lambda job: jobs.append(job) or True,
                ),
            ):
                decision = coordinator.decide(
                    current_frame, anchor,
                    InputApplicationLedger(max_records=64),
                    physics_world, changed_cells=(),
                    current_scope=coordinator.computation_scope,
                )

            self.assertEqual(len(jobs), 1)
            self.assertEqual(jobs[0].anchor, anchor)
            solved = _execute_job(jobs[0])
            self.assertIsNotNone(solved.solve_result.proof)
            preparation = solved.solve_result.proof.preparation
            self.assertIsNotNone(preparation)
            delayed_variant = solved.solve_result.proof.start_variant(
                solved.solve_result.proof.execution_window.earliest_start_tick,
            )
            self.assertIsNotNone(delayed_variant)
            boundary_anchor = replace(
                anchor,
                observation_sequence_id=(
                    anchor.observation_sequence_id + len(preparation.commands) + 1
                ),
                movement_tick_id=delayed_variant.entry_state.movement_tick_id,
                physics_state=delayed_variant.entry_state,
            )
            predicted_frame = self.frame(
                physics_world._world, boundary_anchor.physics_state, 2,
            )
            ledger = InputApplicationLedger(max_records=64)
            for index, command in enumerate(preparation.commands):
                tick = anchor.movement_tick_id + index + 1
                VerifiedMotionExecutorTests.applied(
                    ledger, anchor, 90 + index, tick, command.movement,
                    requested_tick=tick,
                )
            with (
                patch.object(worker, "is_alive", return_value=True),
                patch.object(worker, "poll_available", return_value=(solved,)),
            ):
                coordinator.result_inbox.wake_receiver()
                self.assertTrue(coordinator.result_inbox.wait_for_receiver(timeout=5))
                handoff = coordinator.decide(
                    predicted_frame, boundary_anchor,
                    ledger,
                    physics_world, changed_cells=(),
                    current_scope=coordinator.computation_scope,
                )

        self.assertEqual(decision.action_index, 0)
        self.assertTrue(decision.submit_input)
        self.assertEqual(jobs[0].connection_id, "predicted-gap/action-1")
        self.assertEqual(jobs[0].anchor.movement_tick_id, anchor.movement_tick_id)
        self.assertEqual(jobs[0].anchor.physics_state.position[2], .2)
        self.assertGreater(preparation.trajectory[-1].position[2], .2)
        self.assertEqual(
            jobs[0].request.policy.maximum_entry_speed_blocks_per_second,
            3.0,
        )
        self.assertEqual(handoff.action_index, 1)
        self.assertTrue(handoff.submit_input)
        self.assertTrue(handoff.movement.jump)
        self.assertEqual(
            handoff.expected_movement_tick,
            boundary_anchor.movement_tick_id + 1,
        )
        self.assertNotEqual(handoff.reason_code, "awaiting_verified_motion")

    def test_online_coordinator_stops_waiting_when_solver_worker_dies(self):
        anchor, physics_world, _, _ = fixture()
        start_id = SurfaceNodeId(0, 0, 64, 0)
        end_id = SurfaceNodeId(0, 2, 64, 0)
        start_surface = SupportSurface(
            start_id, (.5, 64.0, .5), HorizontalRegion(0, 0, 1, 1),
            1.0, ("minecraft:grass_block",), (),
        )
        end_surface = SupportSurface(
            end_id, (.5, 64.0, 2.5), HorizontalRegion(0, 2, 1, 3),
            1.0, ("minecraft:grass_block",), (),
        )
        action_route = ActionRoute(
            "dead-worker-gap",
            (JumpGapSegment(
                JumpGapEdge(start_id, end_id, "test-jump-gap", .9, ()),
                start_surface, end_surface, (),
            ),),
        )
        active = ActiveRoute(
            "dead-worker-gap", 1, "request", "goal", 1,
            anchor.session.value, None, 2.0, 0.0, (),
            ExecutableCorridor((start_id, end_id), (), 2.0, end_id),
            action_route, planning_generation=2,
        )
        executor = ActionRouteExecutor(ground_profile(), ActionProfiles({'jump_up': jump_profile(), 'step': step_profile(), **{profile.mode.value: profile for profile in (air_profile(MovementMode.JUMP_GAP),)}}))
        frame = self.frame(physics_world._world, anchor.physics_state, 1)
        ledger = InputApplicationLedger(max_records=64)
        worker = MotionSolverWorker(max_pending=4)
        try:
            coordinator = MotionRouteCoordinator(
                active, executor, worker, retry_ledger=RetryLedger(active.goal_id),
                computation_scope=AsyncComputationScope((active).world_session, (RetryLedger(active.goal_id)).task_id, 1),
            )
            coordinator.start(frame)
            worker._process.terminate()
            worker._process.join(2)

            decision = coordinator.decide(
                frame, anchor, ledger, physics_world, changed_cells=(),
                current_scope=coordinator.computation_scope,
            )

            self.assertFalse(decision.submit_input)
            self.assertEqual(coordinator.last_failure_reason,
                             "motion_solver_worker_died")
        finally:
            worker.close()

    def test_online_coordinator_retries_expired_solver_request_with_shared_budget(self):
        anchor, physics_world, _, _ = fixture()
        start_id = SurfaceNodeId(0, 0, 64, 0)
        end_id = SurfaceNodeId(0, 2, 64, 0)
        start_surface = SupportSurface(
            start_id, (.5, 64.0, .5), HorizontalRegion(0, 0, 1, 1),
            1.0, ("minecraft:grass_block",), (),
        )
        end_surface = SupportSurface(
            end_id, (.5, 64.0, 2.5), HorizontalRegion(0, 2, 1, 3),
            1.0, ("minecraft:grass_block",), (),
        )
        action_route = ActionRoute(
            "expired-worker-gap",
            (JumpGapSegment(
                JumpGapEdge(start_id, end_id, "test-jump-gap", .9, ()),
                start_surface, end_surface, (),
            ),),
        )
        active = ActiveRoute(
            "expired-worker-gap", 1, "request", "goal", 1,
            anchor.session.value, None, 2.0, 0.0, (),
            ExecutableCorridor((start_id, end_id), (), 2.0, end_id),
            action_route, planning_generation=2,
        )
        executor = ActionRouteExecutor(ground_profile(), ActionProfiles({'jump_up': jump_profile(), 'step': step_profile(), **{profile.mode.value: profile for profile in (air_profile(MovementMode.JUMP_GAP),)}}))
        worker = MotionSolverWorker(max_pending=4)
        ledger = InputApplicationLedger(max_records=64)
        try:
            coordinator = MotionRouteCoordinator(
                active, executor, worker, retry_ledger=RetryLedger(active.goal_id),
                computation_scope=AsyncComputationScope((active).world_session, (RetryLedger(active.goal_id)).task_id, 1),
            )
            coordinator.start(self.frame(
                physics_world._world, anchor.physics_state, 1,
            ))
            coordinator._pending_connection = coordinator._connection_id(0)
            coordinator._pending_action_index = 0
            coordinator._pending_submitted_tick = anchor.movement_tick_id
            coordinator._candidate_revision = 1

            with patch.object(worker, "poll_available", return_value=[]), \
                    patch.object(worker, "submit", return_value=True):
                for expected_revision, tick in ((2, 31), (3, 52)):
                    current = replace(anchor, movement_tick_id=tick)
                    decision = coordinator.decide(
                        self.frame(
                            physics_world._world,
                            current.physics_state,
                            current.observation_sequence_id,
                        ),
                        current, ledger, physics_world, changed_cells=(),
                        current_scope=coordinator.computation_scope,
                    )
                    self.assertIs(decision.state, ActionRouteState.RUNNING)
                    self.assertEqual(
                        coordinator._candidate_revision, expected_revision,
                    )
                    self.assertEqual(coordinator._pending_submitted_tick, tick)

                exhausted = replace(anchor, movement_tick_id=73)
                decision = coordinator.decide(
                    self.frame(
                        physics_world._world,
                        exhausted.physics_state,
                        exhausted.observation_sequence_id,
                    ),
                    exhausted, ledger, physics_world, changed_cells=(),
                    current_scope=coordinator.computation_scope,
                )

            self.assertIs(decision.state, ActionRouteState.UNSUPPORTED)
            self.assertEqual(
                decision.reason_code,
                "motion_unsolvable:motion_solver_retry_exhausted",
            )
            self.assertEqual(coordinator.retry_ledger.total_recovery_starts, 0)
            self.assertEqual(coordinator._local_attempts.failure_count, 3)
        finally:
            worker.close()

    def test_coordinator_bounds_identical_revalidation_retries(self):
        anchor, physics_world, _, _ = fixture()
        start_id = SurfaceNodeId(0, 0, 64, 0)
        end_id = SurfaceNodeId(0, 2, 64, 0)
        start_surface = SupportSurface(
            start_id, (.5, 64.0, .5), HorizontalRegion(0, 0, 1, 1),
            1.0, ("minecraft:grass_block",), (),
        )
        end_surface = SupportSurface(
            end_id, (.5, 64.0, 2.5), HorizontalRegion(0, 2, 1, 3),
            1.0, ("minecraft:grass_block",), (),
        )
        action_route = ActionRoute(
            "bounded-retry-gap",
            (JumpGapSegment(
                JumpGapEdge(start_id, end_id, "test-jump-gap", .9, ()),
                start_surface, end_surface, (),
            ),),
        )
        active = ActiveRoute(
            "bounded-retry-gap", 1, "request", "goal", 1,
            anchor.session.value, None, 2.0, 0.0, (),
            ExecutableCorridor((start_id, end_id), (), 2.0, end_id),
            action_route, planning_generation=2,
        )
        executor = ActionRouteExecutor(ground_profile(), ActionProfiles({'jump_up': jump_profile(), 'step': step_profile(), **{profile.mode.value: profile for profile in (air_profile(MovementMode.JUMP_GAP),)}}))
        current_frame = self.frame(
            physics_world._world, anchor.physics_state, 1,
        )
        worker = MotionSolverWorker(max_pending=1)
        failure = SolveResult(
            SolveStatus.NO_SOLUTION_WITHIN_SEARCH,
            reasons=("revalidated_commands_failed",),
        )
        try:
            coordinator = MotionRouteCoordinator(
                active, executor, worker, retry_ledger=RetryLedger(active.goal_id),
                computation_scope=AsyncComputationScope((active).world_session, (RetryLedger(active.goal_id)).task_id, 1),
            )
            coordinator.start(current_frame)
            connection = coordinator._connection_id(0)
            rejected = GapPreparationResult(
                GapPreparationStatus.ADMISSION_REJECTED,
                solve_result=failure,
                reason="candidate_revalidation_failed",
                retryable=True,
            )
            with patch(
                "mc2p.motion_nav.motion_coordination.prepare_planned_air_transition",
                return_value=rejected,
            ):
                for revision in (1, 2):
                    coordinator._pending_connection = connection
                    coordinator._accept_result(
                        pending_domain_result(coordinator, connection, revision, failure, anchor),
                        anchor, physics_world, (),
                        current_scope=coordinator.computation_scope,
                    )
                    self.assertIs(executor.state, ActionRouteState.RUNNING)

                coordinator._pending_connection = connection
                coordinator._accept_result(
                    pending_domain_result(coordinator, connection, 3, failure, anchor),
                    anchor, physics_world, (),
                    current_scope=coordinator.computation_scope,
                )

            self.assertIs(executor.state, ActionRouteState.CANCELLED)
            self.assertEqual(
                coordinator.last_failure_reason,
                "motion_retry_exhausted:candidate_revalidation_failed",
            )
            self.assertEqual(coordinator.retry_ledger.total_recovery_starts, 0)
            self.assertEqual(coordinator._local_attempts.failure_count, 3)
        finally:
            worker.close()

    def test_planned_gap_is_locally_solved_bound_admitted_then_executable(self):
        anchor, _, _, _ = fixture()
        start_id = SurfaceNodeId(0, 0, 64, 0)
        end_id = SurfaceNodeId(0, 2, 64, 0)
        start_surface = SupportSurface(
            start_id, (.5, 64.0, .5), HorizontalRegion(0, 0, 1, 1),
            1.0, ("minecraft:grass_block",), (),
        )
        end_surface = SupportSurface(
            end_id, (.5, 64.0, 2.5), HorizontalRegion(0, 2, 1, 3),
            1.0, ("minecraft:grass_block",), (),
        )
        action_route = ActionRoute(
            "planned-route",
            (JumpGapSegment(
                JumpGapEdge(start_id, end_id, "test-jump-gap", .9, ()),
                start_surface, end_surface, (),
            ),),
        )
        active = ActiveRoute(
            "planned-route", 2, "request", "goal", 3,
            anchor.session.value, None, 2.0, 0.0, (),
            ExecutableCorridor((start_id, end_id), (), 2.0, end_id),
            action_route, planning_generation=7,
        )
        _, physics_world, _, _ = fixture()
        solved = solve_planned_gap(active, 0, anchor, physics_world, 11)

        prepared = prepare_planned_air_transition(
            active, 0, anchor, physics_world,
            candidate_revision=1, intended_start_tick=11,
            precomputed=solved,
        )

        self.assertIs(prepared.status, GapPreparationStatus.READY)
        self.assertEqual(prepared.candidate.context.planning_generation, 7)
        self.assertEqual(prepared.candidate.context.route_revision, 2)
        self.assertEqual(prepared.candidate.context.action_index, 0)
        from mc2p.motion_nav.motion_solver import SOLVER_ID
        self.assertEqual(prepared.candidate.proof.solver_id, SOLVER_ID)

        changed = prepare_planned_air_transition(
            active, 0, anchor, physics_world,
            candidate_revision=2, intended_start_tick=11,
            changed_cells=(prepared.candidate.proof.world_dependencies[0],),
            precomputed=solved,
        )
        self.assertIs(changed.status, GapPreparationStatus.ADMISSION_REJECTED)
        self.assertEqual(changed.reason, "world_dependency_changed")

        wrong_connection = prepare_planned_air_transition(
            active, 0, anchor, physics_world,
            candidate_revision=3, intended_start_tick=11,
            precomputed=SolveResult(
                SolveStatus.SOLVED,
                replace(prepared.solve_result.proof, direction=(1, 0)),
            ),
        )
        self.assertIs(wrong_connection.status, GapPreparationStatus.SOLVE_FAILED)
        self.assertEqual(wrong_connection.reason,
                         "precomputed_connection_mismatch")

    def test_route_admitter_requests_background_revalidation_of_delayed_result(self):
        anchor, physics_world, _, _ = fixture()
        start_id = SurfaceNodeId(0, 0, 64, 0)
        end_id = SurfaceNodeId(0, 2, 64, 0)
        start_surface = SupportSurface(
            start_id, (.5, 64.0, .5), HorizontalRegion(0, 0, 1, 1),
            1.0, ("minecraft:grass_block",), (),
        )
        end_surface = SupportSurface(
            end_id, (.5, 64.0, 2.5), HorizontalRegion(0, 2, 1, 3),
            1.0, ("minecraft:grass_block",), (),
        )
        action_route = ActionRoute(
            "delayed-route",
            (JumpGapSegment(
                JumpGapEdge(start_id, end_id, "test-jump-gap", .9, ()),
                start_surface, end_surface, (),
            ),),
        )
        active = ActiveRoute(
            "delayed-route", 1, "request", "goal", 1,
            anchor.session.value, None, 2.0, 0.0, (),
            ExecutableCorridor((start_id, end_id), (), 2.0, end_id),
            action_route, planning_generation=3,
        )
        solved = solve_planned_gap(active, 0, anchor, physics_world, 11)
        prepared = prepare_planned_air_transition(
            active, 0, anchor, physics_world,
            candidate_revision=1, intended_start_tick=11,
            precomputed=solved,
        )
        reusable = prepared.candidate.candidate
        later = replace(
            anchor,
            observation_sequence_id=anchor.observation_sequence_id + 3,
            movement_tick_id=anchor.movement_tick_id + 3,
            physics_state=replace(
                anchor.physics_state,
                movement_tick_id=anchor.movement_tick_id + 3,
            ),
        )

        admission = RouteAdmitter().admit_verified_motion(
            reusable, active, later,
            candidate_revision=1, intended_start_tick=14,
            changed_cells=(), world=physics_world,
        )

        self.assertIs(admission.status, MotionCandidateStatus.NEEDS_REVALIDATION)
        self.assertIsNone(admission.candidate)
        from mc2p.motion_nav.motion_worker import GapMotionSolveJob, MotionJobOperation
        from mc2p.motion_nav.motion_solver import AirTransitionSolveRequest
        from mc2p.motion_nav.online_motion import CandidateExecutionWindow
        refreshed = _execute_job(GapMotionSolveJob(
            "delayed-route/action-0", 1, later, physics_world,
            AirTransitionSolveRequest(
                'jump_gap',
                (0, 1),
                reusable.proof.landing,
                CandidateExecutionWindow(14, 15),
                max_candidates=12,
                max_ticks=20,
                policy=DEFAULT_AIR_TRANSITION_POLICIES['jump_gap'],
            ),
            operation=MotionJobOperation.REVALIDATE, proof=reusable.proof,
        ))
        rebound = replace(reusable, proof=refreshed.solve_result.proof)
        admission = RouteAdmitter().admit_verified_motion(
            rebound, active, later, candidate_revision=1,
            intended_start_tick=14, changed_cells=(), input_ledger=InputApplicationLedger(),
        )
        self.assertIs(admission.status, MotionCandidateStatus.ACCEPTED)
        self.assertEqual(
            admission.candidate.proof.anchor_observation_sequence_id,
            later.observation_sequence_id,
        )

    def test_following_cardinal_walk_is_part_of_the_gap_exit_proof(self):
        anchor, physics_world, _, _ = fixture()
        start_id = SurfaceNodeId(0, 0, 64, 0)
        end_id = SurfaceNodeId(0, 2, 64, 0)
        start_surface = SupportSurface(
            start_id, (.5, 64.0, .5), HorizontalRegion(0, 0, 1, 1),
            1.0, ("minecraft:grass_block",), (),
        )
        end_surface = SupportSurface(
            end_id, (.5, 64.0, 2.5), HorizontalRegion(0, 2, 1, 3),
            1.0, ("minecraft:grass_block",), (),
        )
        action_route = ActionRoute("turn-after-gap", (
            JumpGapSegment(
                JumpGapEdge(start_id, end_id, "test-jump-gap", .9, ()),
                start_surface, end_surface, (),
            ),
            WalkSegment(
                FixedRoute("turn-right", (
                    RoutePoint(.5, 64.0, 2.5),
                    RoutePoint(1.5, 64.0, 2.5),
                )),
                (end_id,), (),
            ),
        ))
        active = ActiveRoute(
            "turn-after-gap", 1, "request", "goal", 1,
            anchor.session.value, None, 3.0, 0.0, (),
            ExecutableCorridor((start_id, end_id), (), 3.0, end_id),
            action_route, planning_generation=8,
        )

        solved = solve_planned_gap(active, 0, anchor, physics_world, 11)
        prepared = prepare_planned_air_transition(
            active, 0, anchor, physics_world,
            candidate_revision=1, intended_start_tick=11,
            precomputed=solved,
        )

        self.assertIs(prepared.status, GapPreparationStatus.READY)
        self.assertEqual(
            prepared.candidate.proof.commands[-1].required_movement_yaw_radians,
            -math.pi / 2,
        )
        self.assertGreater(
            prepared.candidate.proof.exit_state.velocity_blocks_per_tick[0], 0,
        )

        executor = ActionRouteExecutor(ground_profile(), ActionProfiles({'jump_up': jump_profile(), 'step': step_profile(), **{profile.mode.value: profile for profile in (air_profile(MovementMode.JUMP_GAP),)}}))
        executor.start(
            action_route,
            self.frame(physics_world._world, anchor.physics_state, 1),
            verified_motion=(prepared.candidate,),
        )
        ledger = InputApplicationLedger(max_records=64)
        current_anchor = anchor
        handoff = None
        for index, command in enumerate(prepared.candidate.proof.commands):
            decision = executor.decide(
                self.frame(physics_world._world,
                           current_anchor.physics_state, index + 2),
                state_anchor=current_anchor, input_ledger=ledger,
            )
            if index == len(prepared.candidate.proof.commands) - 1:
                self.assertIsNotNone(decision.look)
                self.assertAlmostEqual(decision.look.yaw_delta_degrees, -90.0)
            tick = prepared.candidate.intended_start_tick + index
            executor.register_verified_submission(
                index, control_sequence=200 + index,
                requested_movement_tick=tick,
            )
            VerifiedMotionExecutorTests.applied(
                ledger, anchor, 200 + index, tick, command.movement,
            )
            next_state = prepared.candidate.proof.trajectory[index + 1]
            current_anchor = replace(
                anchor,
                observation_sequence_id=anchor.observation_sequence_id + index + 1,
                movement_tick_id=tick,
                physics_state=next_state,
            )
            handoff = executor.decide(
                self.frame(physics_world._world, next_state, index + 100),
                state_anchor=current_anchor, input_ledger=ledger,
            )
        self.assertIs(handoff.state, ActionRouteState.RUNNING)
        self.assertEqual(handoff.action_index, 1)
        self.assertNotEqual(handoff.movement, MovementV1())

    def test_planned_gap_rejects_landing_region_narrower_than_the_body(self):
        anchor, physics_world, _, _ = fixture()
        start_id = SurfaceNodeId(0, 0, 64, 0)
        end_id = SurfaceNodeId(0, 2, 64, 0)
        start_surface = SupportSurface(
            start_id, (.5, 64.0, .5), HorizontalRegion(0, 0, 1, 1),
            1.0, ("minecraft:grass_block",), (),
        )
        end_surface = SupportSurface(
            end_id, (.5, 64.0, 2.5), HorizontalRegion(.4, 2.0, .6, 3.0),
            .2, ("minecraft:grass_block",), (),
        )
        action_route = ActionRoute(
            "narrow-landing",
            (JumpGapSegment(
                JumpGapEdge(start_id, end_id, "test-jump-gap", .9, ()),
                start_surface, end_surface, (),
            ),),
        )
        active = ActiveRoute(
            "narrow-landing", 1, "request", "goal", 1,
            anchor.session.value, None, 2.0, 0.0, (),
            ExecutableCorridor((start_id, end_id), (), 2.0, end_id),
            action_route, planning_generation=1,
        )

        prepared = prepare_planned_air_transition(
            active, 0, anchor, physics_world,
            candidate_revision=1, intended_start_tick=11,
        )

        self.assertIs(
            prepared.status, GapPreparationStatus.UNSUPPORTED_ROUTE_ACTION,
        )
        self.assertEqual(prepared.reason, "landing_region_narrower_than_body")


class VerifiedStartConditionTests(unittest.TestCase):
    def setUp(self):
        self.state = fixture()[0].physics_state

    def test_field_policy_covers_each_physics_field_once(self):
        from collections import Counter
        from dataclasses import fields
        from mc2p.motion_nav.motion_candidate import _VERIFIED_START_FIELDS
        from mc2p.motion_nav.physics_types import PhysicsState

        entries = [entry for group in _VERIFIED_START_FIELDS.values() for entry in group]
        self.assertEqual(Counter(name for name, _ in entries),
                         Counter(field.name for field in fields(PhysicsState)))
        self.assertTrue(all(reason.strip() for _, reason in entries))

    def test_nonmovement_changes_and_food_with_same_sprint_eligibility_pass(self):
        from mc2p.motion_nav.motion_candidate import verified_start_state_matches

        for changes in ({"pitch_radians": .5}, {"saturation_points": 4.99},
                        {"food_points": 19}):
            with self.subTest(changes=changes):
                self.assertTrue(verified_start_state_matches(
                    replace(self.state, **changes), self.state))
        self.assertTrue(verified_start_state_matches(
            replace(self.state, food_points=0), replace(self.state, food_points=6)))
        self.assertFalse(verified_start_state_matches(
            replace(self.state, food_points=6), replace(self.state, food_points=7)))

    def test_effect_identity_is_a_multiset_and_ignores_duration(self):
        from mc2p.motion_nav.motion_candidate import verified_start_state_matches
        from mc2p.motion_nav.physics_types import PhysicsEffect

        effect = PhysicsEffect("minecraft:blindness", 0, 10)
        expected = replace(self.state, status_effects=(effect,))
        self.assertTrue(verified_start_state_matches(
            replace(expected, status_effects=(replace(effect, duration_ticks=0),)), expected))
        for effects in ((), (effect, effect), (replace(effect, amplifier=1),),
                        (PhysicsEffect("minecraft:resistance", 0, 10),)):
            with self.subTest(effects=effects):
                self.assertFalse(verified_start_state_matches(
                    replace(expected, status_effects=effects), expected))

    def test_strict_conditions_reject_each_material_change(self):
        from mc2p.motion_nav.motion_candidate import verified_start_state_matches
        from mc2p.motion_nav.world_model import WorldSessionId

        changes = dict(
            ruleset_id="other-rules", state_schema="other-schema",
            session=WorldSessionId("other-session"), pose="crouching",
            body_width=.61, body_height=1.7, on_ground=False,
            supporting_block_pos=(0, 63, 0),
            horizontal_collision=True, vertical_collision=False,
            sprinting=True, sneaking=True, jumping_cooldown_ticks=1,
            fall_distance_blocks=.01, movement_speed_attribute=.11,
            step_height_blocks=.7, gravity_attribute=.09,
            jump_strength_attribute=.43, game_mode="creative", swimming=True,
            submerged_in_water=True, climbing=True, fall_flying=True,
            flying=True, allow_flying=True, is_using_item=True,
        )
        for name, value in changes.items():
            with self.subTest(field=name):
                self.assertNotEqual(value, getattr(self.state, name))
                self.assertFalse(verified_start_state_matches(
                    replace(self.state, **{name: value}), self.state))

    def test_strict_float_conditions_keep_four_ulp_boundary(self):
        from mc2p.motion_nav.motion_candidate import verified_start_state_matches

        value = self.state.body_height
        self.assertTrue(verified_start_state_matches(
            replace(self.state, body_height=value + 4 * math.ulp(value)), self.state))
        self.assertFalse(verified_start_state_matches(
            replace(self.state, body_height=value + 5 * math.ulp(value)), self.state))

    def test_continuous_angle_and_tick_boundaries_remain_unchanged(self):
        from mc2p.motion_nav.motion_candidate import verified_start_state_matches

        for name in ("position", "velocity_blocks_per_tick"):
            values = getattr(self.state, name)
            with self.subTest(field=name):
                self.assertTrue(verified_start_state_matches(replace(
                    self.state, **{name: (values[0] + 5e-8, *values[1:])}), self.state))
                self.assertFalse(verified_start_state_matches(replace(
                    self.state, **{name: (values[0] + 2e-7, *values[1:])}), self.state))
        self.assertTrue(verified_start_state_matches(replace(
            self.state, yaw_radians=2 * math.pi + 5e-8), self.state))
        self.assertFalse(verified_start_state_matches(replace(
            self.state, yaw_radians=2e-7), self.state))
        self.assertFalse(verified_start_state_matches(replace(
            self.state, movement_tick_id=self.state.movement_tick_id + 1), self.state))


if __name__ == "__main__":
    unittest.main()
