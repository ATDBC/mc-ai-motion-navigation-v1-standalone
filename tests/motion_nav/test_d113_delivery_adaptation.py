"""D113: delivery jitter and grounded neutral contact use the formal chain."""
from dataclasses import replace
import random
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from mc2p.contracts.action_v1 import MovementV1
from mc2p.motion_nav.async_work import (
    AsyncComputationScope, AsyncWorkIdentity, AsyncWorkKind,
    AsyncWorkLifecycle, AsyncWorkWindow,
)
from mc2p.motion_nav.motion_coordination import MotionRouteCoordinator
from mc2p.motion_nav import motion_solver
from mc2p.motion_nav.motion_solver import (
    AirTransitionSolveRequest, DEFAULT_AIR_TRANSITION_POLICIES, LandingRegion,
    MotionCommandTick, SolveResult, SolveStatus, revalidate_air_transition,
    solve_prepared_air_transition,
)
from mc2p.motion_nav.motion_worker import GapMotionSolveResult, MotionJobOperation
from mc2p.motion_nav.online_motion import CandidateExecutionWindow
from mc2p.motion_nav.physics_1_21 import step
from mc2p.motion_nav.physics_types import CalculationStatus, JAVA_1_21_RULESET
from tests.motion_nav.test_action_continuity_formal import _DeliveryWorker
from tests.motion_nav.test_air_transition_solver import fixture as air_fixture
from tests.motion_nav import test_d112_worker_degradation as degradation
from tests.motion_nav.test_d112_worker_degradation import (
    _action_cases,
)


class _SequenceWorker(_DeliveryWorker):
    def __init__(self, delays):
        super().__init__()
        self.delays = tuple(delays)

    def submit(self, job):
        self.delivery_polls = self.delays[min(len(self.jobs), len(self.delays) - 1)]
        return super().submit(job)


class DeliveryJitterTests(unittest.TestCase):
    def run_sequence(self, action, delays, *, require_landing_sight=False):
        worker = _SequenceWorker(delays)
        checks = degradation.D112WorkerDegradationTests()
        case = _action_cases()[action]
        if action in {"gap", "gap_rotated"}:
            # Keep the delivery ruler on the gap axis so the default travel
            # view does not introduce a separate heading-alignment solve.
            x, y, z = case.start
            case = replace(case, start=(.5, y, z) if action == "gap" else (x, y, .5))
        result = checks._run(replace(
            case, require_landing_sight=require_landing_sight,
        ), worker)
        checks._assert_bounded_and_safe(result)
        checks._assert_no_blind_strict_start(result, worker)
        self.assertEqual(result.outcome, "success", result.reason)
        self.assertTrue(all(value.solve_result.status is SolveStatus.SOLVED
                            for value in worker.results), worker.results)
        self.assertEqual(worker.jobs[0].operation, MotionJobOperation.SOLVE)
        self.assertTrue(all(job.operation is MotionJobOperation.REVALIDATE
                            for job in worker.jobs[1:]))
        self.assertLessEqual(len(worker.jobs), 3)
        return worker

    def test_frozen_minimal_sequences_complete_without_wasting_a_solve(self):
        for action, delays, prefixes in (
                # D139: the three-tick drop window admits the first result.
                ("drop", (2, 3, 3), (1,)),
                ("gap", (4, 5, 5), (3, 4, 5)),  # D138: JumpGap prewarm keeps >=3 ticks
                ("gap_rotated", (4, 4, 5), (3, 4)),
                # Rotated JumpGap retains the same background delivery and revalidation gates.
                ("gap_rotated", (4, 5, 5), (3, 4, 5))):
            with self.subTest(action=action, delays=delays):
                worker = self.run_sequence(action, delays, require_landing_sight=True)
                self.assertEqual(tuple(len(job.entry_prefix) for job in worker.jobs), prefixes)

    def test_one_hundred_eighty_seeded_jitter_scenarios(self):
        count = 0
        for action in _action_cases():
            for delay in (2, 3, 4):
                for seed in range(20):
                    with self.subTest(action=action, delay=delay, seed=seed):
                        rng = random.Random(seed)
                        delays = tuple(rng.choice((delay, delay + 1)) for _ in range(3))
                        self.run_sequence(action, delays)
                        count += 1
        self.assertEqual(count, 180)


class DeliveryEstimateTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        from tests.motion_nav.test_b10_gap_solver import fixture
        anchor, world, target, _ = fixture()
        cls.solved = motion_solver.solve_air_transition(
            anchor, world, motion_solver.AirTransitionSolveRequest(
                'jump_gap',
                (0, 1),
                LandingRegion(*target),
                CandidateExecutionWindow(11, 12),
                max_candidates=12,
                max_ticks=20,
                policy=DEFAULT_AIR_TRANSITION_POLICIES['jump_gap'],
            ),
        )
        assert cls.solved.status is SolveStatus.SOLVED, cls.solved

    def setUp(self):
        from tests.motion_nav.test_b10_gap_solver import fixture
        self.anchor = fixture()[0]
        self.scope = AsyncComputationScope(self.anchor.session.value, "delivery-task", 1)
        self.identity = AsyncWorkIdentity(
            self.scope, "delivery-owner", AsyncWorkKind.MOTION_SOLVE, "connection", 1,
        )
        lifecycle = AsyncWorkLifecycle()
        lifecycle.begin(self.identity, AsyncWorkWindow(10, 100, 200))
        self.owner = SimpleNamespace(
            _solve_basis_job=SimpleNamespace(operation=MotionJobOperation.REVALIDATE,
                                             anchor=self.anchor),
            _work=lifecycle, _clock=lambda: 150,
            _pending_connection="connection", _candidate_revision=1,
            _delivery_identity=None, _delivery_ticks=4,
        )
        self.result = GapMotionSolveResult(
            "connection", 1, SolveResult(SolveStatus.HARD_CONFLICT), 1, self.identity,
        )

    def sample(self, result=None, delay=5, scope=None):
        MotionRouteCoordinator._sample_solve_delivery(
            self.owner, result or self.result,
            replace(self.anchor, movement_tick_id=self.anchor.movement_tick_id + delay),
            current_scope=scope or self.scope,
        )

    def use_successful_solve(self):
        # Rebuilding an estimate now requires a real successful full solve.
        self.owner._solve_basis_job.operation = MotionJobOperation.SOLVE
        self.result = replace(self.result, solve_result=self.solved)

    def test_valid_hard_conflict_revalidation_raises_delivery_estimate(self):
        self.sample()
        self.assertEqual(self.owner._delivery_ticks, 5)
        self.assertEqual(self.owner._delivery_identity, self.identity)

    def test_faster_revalidation_never_shrinks_complete_solve_estimate(self):
        self.sample(delay=2)
        self.assertEqual(self.owner._delivery_ticks, 4)
        self.assertEqual(self.owner._delivery_identity, self.identity)

    def test_first_visible_sample_is_not_replaced_by_later_take(self):
        self.sample(delay=2)
        self.sample(delay=5)
        self.assertEqual(self.owner._delivery_ticks, 4)

    def test_later_complete_solve_for_the_same_action_cannot_shrink_estimate(self):
        self.use_successful_solve()
        self.sample(delay=2)
        self.assertEqual(self.owner._delivery_ticks, 4)
        self.assertEqual(self.owner._delivery_identity, self.identity)

    def test_solve_rebuild_then_same_action_revalidation_only_raises(self):
        self.owner._delivery_identity = replace(
            self.identity, subject_id="previous-connection",
        )
        self.use_successful_solve()
        self.sample(delay=2)
        self.assertEqual(self.owner._delivery_ticks, 2)

        second = replace(self.identity, revision=2)
        lifecycle = AsyncWorkLifecycle()
        lifecycle.begin(second, AsyncWorkWindow(10, 100, 200))
        self.owner._work = lifecycle
        self.owner._pending_connection = "connection-2"
        self.owner._candidate_revision = 2
        self.owner._solve_basis_job = SimpleNamespace(
            operation=MotionJobOperation.REVALIDATE,
            anchor=self.anchor,
        )
        result = replace(
            self.result,
            connection_id="connection-2",
            candidate_revision=2,
            work_identity=second,
        )
        self.sample(result, delay=4)
        self.assertEqual(self.owner._delivery_ticks, 4)

    def test_duplicate_solve_result_cannot_rebuild_the_estimate_twice(self):
        self.owner._delivery_identity = replace(
            self.identity, subject_id="previous-connection",
        )
        self.use_successful_solve()
        self.sample(delay=2)
        self.assertEqual(self.owner._delivery_ticks, 2)
        self.sample(delay=5)
        self.assertEqual(self.owner._delivery_ticks, 2)

    def test_same_subject_solve_retry_only_raises_the_estimate(self):
        self.use_successful_solve()
        self.sample(delay=4)
        self.assertEqual(self.owner._delivery_ticks, 4)

        retry_identity = replace(self.identity, revision=2)
        lifecycle = AsyncWorkLifecycle()
        lifecycle.begin(retry_identity, AsyncWorkWindow(10, 100, 200))
        self.owner._work = lifecycle
        self.owner._pending_connection = "connection-2"
        self.owner._candidate_revision = 2
        result = replace(
            self.result, connection_id="connection-2", candidate_revision=2,
            work_identity=retry_identity,
        )
        self.sample(result, delay=2)
        self.assertEqual(self.owner._delivery_ticks, 4)

    def test_new_subject_solve_rebuilds_the_estimate(self):
        self.use_successful_solve()
        self.sample(delay=4)
        self.assertEqual(self.owner._delivery_ticks, 4)

        next_identity = replace(
            self.identity, subject_id="next-connection", revision=2,
        )
        lifecycle = AsyncWorkLifecycle()
        lifecycle.begin(next_identity, AsyncWorkWindow(10, 100, 200))
        self.owner._work = lifecycle
        self.owner._pending_connection = "next-connection"
        self.owner._candidate_revision = 2
        result = replace(
            self.result, connection_id="next-connection", candidate_revision=2,
            work_identity=next_identity,
        )
        self.sample(result, delay=2)
        self.assertEqual(self.owner._delivery_ticks, 2)

    def test_invalid_or_expired_delivery_cannot_change_estimate(self):
        for invalid in ("identity", "scope", "connection", "revision", "expired", "missing"):
            with self.subTest(invalid=invalid):
                result, scope = self.result, self.scope
                self.owner._clock = lambda: 150
                if invalid == "identity":
                    result = replace(result, work_identity=replace(self.identity, revision=2))
                elif invalid == "scope":
                    scope = replace(self.scope, generation=2)
                elif invalid == "connection":
                    result = replace(result, connection_id="other-connection")
                elif invalid == "revision":
                    result = replace(result, candidate_revision=2)
                elif invalid == "expired":
                    self.owner._clock = lambda: 200
                else:
                    result = replace(result, work_identity=None)
                self.sample(result, scope=scope)
                self.assertEqual(self.owner._delivery_ticks, 4)
                self.assertIsNone(self.owner._delivery_identity)


class NeutralStepPreparationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        # The step face is at z=1: a .6-wide body at z=.65 coasts into it
        # on the first neutral tick. Keep this contact independent of routing.
        kind = 'jump_up'
        anchor, world, target = air_fixture(kind, speed=2.)
        anchor = replace(anchor, physics_state=replace(
            anchor.physics_state, position=(.5, 64., .65),
        ))
        prefix = (MotionCommandTick(MovementV1(), anchor.physics_state.yaw_radians),) * 4
        request = AirTransitionSolveRequest(
            kind, (0, 1), LandingRegion(*target),
            CandidateExecutionWindow(anchor.movement_tick_id + 5,
                                     anchor.movement_tick_id + 6),
            policy=DEFAULT_AIR_TRANSITION_POLICIES[kind],
        )
        solved = solve_prepared_air_transition(anchor, world, request, prefix)
        assert solved.status is SolveStatus.SOLVED, solved
        cls.job = SimpleNamespace(
            anchor=anchor, world=world, request=request,
            entry_prefix=prefix, proof=solved.proof,
        )

    def replay_prefix(self):
        current = self.job.anchor.physics_state
        trajectory, inputs, dependencies, resource_reasons = [current], [], set(), set()
        for command in self.job.entry_prefix:
            projected = motion_solver.project_movement_command(
                current, command.movement,
                movement_yaw_radians=command.required_movement_yaw_radians,
            )
            calculated = step(current, projected.tick_input, self.job.world, JAVA_1_21_RULESET)
            self.assertIs(calculated.status, CalculationStatus.OK)
            current = calculated.next_state
            trajectory.append(current)
            inputs.append(projected.tick_input)
            dependencies.update(calculated.dependencies)
            resource_reasons.update(calculated.resource_update.incomplete_reasons)
        return tuple(trajectory), tuple(inputs), tuple(sorted(dependencies)), tuple(sorted(resource_reasons))

    def test_neutral_side_contact_replays_all_ticks_then_revalidates_final_state(self):
        job = self.job
        trajectory, inputs, dependencies, resource_reasons = self.replay_prefix()
        self.assertTrue(trajectory[1].horizontal_collision)
        self.assertTrue(all(state.on_ground for state in trajectory))
        self.assertEqual(trajectory[1].velocity_blocks_per_tick[::2], (0., 0.))
        self.assertEqual(len(trajectory), 5)
        replayed = revalidate_air_transition(
            job.proof, job.anchor, job.world, job.request.execution_window,
            entry_prefix=job.entry_prefix,
        )
        self.assertIs(replayed.status, SolveStatus.SOLVED, replayed.reasons)
        self.assertEqual(replayed.candidates_evaluated, 0)
        self.assertEqual(replayed.proof.commands, job.proof.commands)
        preparation = replayed.proof.preparation
        self.assertEqual(preparation.source_anchor, job.anchor)
        self.assertEqual(preparation.commands, job.entry_prefix)
        self.assertEqual(preparation.trajectory, trajectory)
        self.assertEqual(preparation.tick_inputs, inputs)
        self.assertEqual(preparation.world_dependencies, dependencies)
        self.assertEqual(preparation.resource_incomplete_reasons, resource_reasons)
        self.assertEqual(replayed.proof.entry_state, trajectory[-1])
        self.assertEqual(replayed.proof.anchor_observation_sequence_id,
                         job.anchor.observation_sequence_id)
        searched = solve_prepared_air_transition(
            job.anchor, job.world, job.request, job.entry_prefix,
        )
        self.assertIs(searched.status, SolveStatus.SOLVED, searched.reasons)
        self.assertEqual(searched.proof.preparation, preparation)
        self.assertTrue(set(dependencies) <= set(replayed.proof.world_dependencies))
        self.assertTrue(set(resource_reasons) <= set(replayed.proof.resource_incomplete_reasons))

    def test_jumpup_active_or_later_active_wall_prefix_revalidates(self):
        for active_index in (0, 3):
            with self.subTest(active_index=active_index):
                prefix = list(self.job.entry_prefix)
                prefix[active_index] = replace(prefix[active_index], movement=MovementV1(forward=1))
                result = revalidate_air_transition(
                    self.job.proof, self.job.anchor, self.job.world,
                    self.job.request.execution_window, entry_prefix=tuple(prefix),
                )
                self.assertIs(result.status, SolveStatus.SOLVED, result.reasons)
                self.assertEqual(result.proof.commands, self.job.proof.commands)
                self.assertEqual(result.proof.preparation.commands, tuple(prefix))
                self.assertEqual(result.proof.maximum_expected_damage_points, 0.)

    def test_jumpup_sliding_contact_retains_original_proof_revalidation(self):
        original = motion_solver.step
        def sliding(*args):
            calculated = original(*args)
            if calculated.next_state and calculated.next_state.horizontal_collision:
                calculated = replace(calculated, next_state=replace(
                    calculated.next_state, velocity_blocks_per_tick=(.001, -.0784, 0.),
                ))
            return calculated
        with patch.object(motion_solver, "step", sliding):
            result = revalidate_air_transition(
                self.job.proof, self.job.anchor, self.job.world,
                self.job.request.execution_window, entry_prefix=self.job.entry_prefix,
            )
        # D139 permits the contact, but this injected velocity still differs
        # from the original proof. The complete revalidation must reject it.
        self.assertIs(result.status, SolveStatus.NEEDS_STATE)
        self.assertIn("entry_state_outside_revalidation_envelope", result.reasons)
        self.assertNotIn("preparation_horizontal_collision", result.reasons)
        self.assertIsNone(result.proof)

    def test_neutral_preparation_retains_ground_world_support_and_look_gates(self):
        original = motion_solver.step
        for failure, expected in (("ground", SolveStatus.NEEDS_STATE),
                                  ("unknown", SolveStatus.NEEDS_WORLD),
                                  ("unsupported", SolveStatus.UNSUPPORTED),
                                  ("look", SolveStatus.INVALID_INPUT)):
            with self.subTest(failure=failure):
                def rejected_step(*args):
                    calculated = original(*args)
                    if failure == "ground":
                        return replace(calculated, next_state=replace(calculated.next_state, on_ground=False))
                    if failure == "unknown":
                        return type(calculated)(
                            CalculationStatus.NEEDS_WORLD, missing_cells=((0, 64, 2),),
                        )
                    return type(calculated)(CalculationStatus.UNSUPPORTED, unsupported_reasons=("test-unsupported",))
                prefix = self.job.entry_prefix
                if failure == "look":
                    prefix = (replace(prefix[0], required_movement_yaw_radians=.1), *prefix[1:])
                with patch.object(motion_solver, "step", rejected_step if failure != "look" else original):
                    result = revalidate_air_transition(
                        self.job.proof, self.job.anchor, self.job.world,
                        self.job.request.execution_window, entry_prefix=prefix,
                    )
                self.assertIs(result.status, expected, result.reasons)
                self.assertIsNone(result.proof)


if __name__ == "__main__":
    unittest.main()
