"""D139: moving recovery hands off only at an unchanged verified exit."""
from dataclasses import replace
from itertools import pairwise
import math
import unittest
from unittest.mock import patch

from mc2p.motion_nav.motion_candidate import (
    VerifiedMotionExecutor, VerifiedMotionExecutorState, _state_satisfies_verified_exit,
)
from mc2p.motion_nav.online_motion import InputApplicationLedger
from mc2p.motion_nav.movement_transition import MovementMode
from mc2p.motion_nav.segment_entry import MotionContinuationRequirement, SegmentEntryWindow
from mc2p.motion_nav import motion_solver as solver
from tests.motion_nav import test_b10_motion_candidate as candidate_cases
from tests.motion_nav import test_d139_drop_walk_off as drop_cases
from tests.motion_nav import test_motion_baseline_recovery as recovery_cases
from tests.motion_nav.test_action_continuity_formal import observed_walk_view
from tests.sim.runner import run


class RecoveryMovingExitTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        anchor, world, request = drop_cases.DropWalkOffTests().fixture()
        window = SegmentEntryWindow(
            (.5, 63., 1.5), (0., 1.), -.2, 2.6, .2, 62.999, 63.001,
            0., 4.4, math.pi / 3, frozenset({'standing', 'crouching'}),
            frozenset({MovementMode.WALK}), 0., math.radians(2.), 'moving-exit-test')
        request = replace(request, continuation=MotionContinuationRequirement(
            window, MovementMode.WALK, 'following-walk'))
        result = solver.solve_air_transition(anchor, world, request)
        assert result.status is solver.SolveStatus.SOLVED, result.reasons
        _, reusable = candidate_cases.solved_candidate()
        candidate = replace(reusable, proof=result.proof,
                            context=replace(reusable.context, damage_budget=result.proof.damage_budget))
        admission = candidate_cases.MotionCandidateAdmissionTests().admit(
            anchor, candidate, damage_budget=result.proof.damage_budget)
        cls.anchor, cls.candidate = anchor, admission.candidate
        assert cls.candidate is not None, admission.reason

    def anchor_at(self, state, tick):
        return replace(self.anchor, observation_sequence_id=tick, movement_tick_id=tick,
                       physics_state=replace(state, movement_tick_id=tick))

    def moving_exit(self):
        state = self.candidate.proof.start_variant(11).exit_state
        return replace(state, velocity_blocks_per_tick=(0., 0., .12))

    def lost_executor(self):
        executor = VerifiedMotionExecutor()
        executor.start(self.candidate)
        ledger = InputApplicationLedger(max_records=64)
        executor.register_submission(0, control_sequence=20, requested_movement_tick=11,
                                     requested_latest_movement_tick=13)
        candidate_cases.VerifiedMotionExecutorTests.applied(
            ledger, self.anchor, 20, 14, self.candidate.proof.commands[0].movement,
            requested_tick=11, requested_latest_tick=13)
        airborne = replace(self.anchor.physics_state, on_ground=False)
        decision = executor.decide(self.anchor_at(airborne, 14), ledger)
        self.assertIs(decision.state, VerifiedMotionExecutorState.RECOVERING)
        return executor, ledger

    def test_late_input_releases_at_the_first_moving_verified_exit(self):
        executor, ledger = self.lost_executor()
        landed = self.anchor_at(self.moving_exit(), 15)
        self.assertTrue(_state_satisfies_verified_exit(
            landed.physics_state, self.candidate.proof, self.candidate.proof.start_variant(11)))
        self.assertGreater(math.hypot(*landed.physics_state.velocity_blocks_per_tick[::2]), .01)
        decision = executor.decide(landed, ledger)
        self.assertIs(decision.state, VerifiedMotionExecutorState.INPUT_LOST)
        self.assertTrue(executor.confirm_observed_exit_after_input_loss(landed))
        self.assertIs(executor.state, VerifiedMotionExecutorState.COMPLETE)

    def test_exit_outside_next_entry_still_waits_for_a_full_stop(self):
        executor, ledger = self.lost_executor()
        outside = replace(self.moving_exit(), position=(.5, 63., 4.2))
        self.assertTrue(self.candidate.proof.landing.contains(outside))
        self.assertFalse(self.candidate.proof.continuation.accepts(outside))
        moving = self.anchor_at(outside, 15)
        self.assertFalse(_state_satisfies_verified_exit(
            outside, self.candidate.proof, self.candidate.proof.start_variant(11)))
        self.assertIs(executor.decide(moving, ledger).state, VerifiedMotionExecutorState.RECOVERING)
        stopped = self.anchor_at(replace(outside, velocity_blocks_per_tick=(0., 0., 0.)), 16)
        self.assertIs(executor.decide(stopped, ledger).state, VerifiedMotionExecutorState.INPUT_LOST)
        self.assertFalse(executor.confirm_observed_exit_after_input_loss(stopped))

    def test_input_loss_still_requires_a_later_observation(self):
        executor, ledger = self.lost_executor()
        same_tick = self.anchor_at(self.moving_exit(), 14)
        self.assertIs(executor.decide(same_tick, ledger).state, VerifiedMotionExecutorState.RECOVERING)
        self.assertIs(executor.decide(self.anchor_at(self.moving_exit(), 15), ledger).state,
                      VerifiedMotionExecutorState.INPUT_LOST)

    def test_cancel_still_waits_for_a_full_stop_at_a_valid_exit(self):
        executor = VerifiedMotionExecutor()
        executor.start(self.candidate)
        ledger = InputApplicationLedger(max_records=64)
        executor.cancel(self.anchor)
        moving = self.anchor_at(self.moving_exit(), 15)
        self.assertIs(executor.decide(moving, ledger).state, VerifiedMotionExecutorState.RECOVERING)
        stopped = self.anchor_at(replace(moving.physics_state, velocity_blocks_per_tick=(0., 0., 0.)), 16)
        self.assertIs(executor.decide(stopped, ledger).state, VerifiedMotionExecutorState.CANCELLED)

    @observed_walk_view()
    def test_moving_landing_hands_off_on_the_first_valid_exit(self):
        from mc2p.contracts.behavior import BehaviorProfileV0
        from tests.sim.scenarios import drop_ledge

        observations = []
        original = VerifiedMotionExecutor.decide
        first_start, late_at = [], []

        def late_third_command(context):
            driver = context.driver
            deadline = context.clock[0] + 500_000_000
            proposals = driver.prepare_proposals(deadline)
            windows = [envelope.intent.movement_tick_window
                       for proposal in proposals for envelope in proposal.intents
                       if envelope.intent.movement_tick_window is not None]
            if windows:
                tick = windows[0].earliest_tick
                if not first_start:
                    first_start.append(tick)
                elif tick >= first_start[0] + 2 and not late_at:
                    late_at.append(tick)
                    context.backend.perturbations.late_ticks = frozenset(late_at)
            result = driver.runtime.control_frame(
                driver._task(deadline), BehaviorProfileV0(), deadline, proposals=proposals)
            driver.adopt_result(result)
            return ()

        def record(executor, anchor, ledger, **kwargs):
            before = executor.state
            proof = executor._candidate.proof if executor._candidate is not None else None
            variant = executor._start_variant
            valid = (before is VerifiedMotionExecutorState.RECOVERING and variant is not None
                     and _state_satisfies_verified_exit(anchor.physics_state, proof, variant))
            decision = original(executor, anchor, ledger, **kwargs)
            if before is VerifiedMotionExecutorState.RECOVERING:
                observations.append((anchor, valid, decision))
            return decision

        base = recovery_cases.MotionBaselineRecoveryTests().scenario(9)
        case = replace(base, name='moving-one-block-late', scene=drop_ledge(1),
                       goal=(.5, 63., 4.5), damage_points=0.,
                       perturbations=replace(base.perturbations, late_ticks=frozenset()))
        # T197 turned the corner release off by default. With it off the late
        # input lands before the drop and this recovery exit is never reached,
        # so keep the old 1.20 to go on covering it.
        from functools import partial
        from mc2p.motion_nav.fixed_route import FixedRouteConfig
        with patch.object(VerifiedMotionExecutor, 'decide', record), \
                patch('mc2p.motion_nav.actions.controlled_drop.prove_low_descent', return_value=None), \
                patch('mc2p.motion_nav.actions.walk.FixedRouteConfig',
                      partial(FixedRouteConfig, corner_speed_blocks_per_second=1.20)):
            result = run(case, control_step=late_third_command)
        self.assertTrue(late_at)
        self.assertIn(('late_input', late_at[0]), result.applied_perturbations)
        self.assertEqual(result.outcome, 'success', result.reason)
        self.assertEqual(result.damage, 0.)
        self.assertFalse(result.violations)
        self.assertFalse(result.trace[-1]['source_bound'])
        valid = [(anchor, decision) for anchor, accepted, decision in observations if accepted]
        self.assertTrue(valid, 'input-loss recovery must reach its verified exit')
        anchor, decision = valid[0]
        self.assertGreater(math.hypot(*anchor.physics_state.velocity_blocks_per_tick[::2]), .01)
        self.assertIs(decision.state, VerifiedMotionExecutorState.INPUT_LOST)
        first_air = next(i for i, (a, _, _) in enumerate(observations)
                         if not a.physics_state.on_ground)
        first_ground = next(a.movement_tick_id for a, _, _ in observations[first_air + 1:]
                            if a.physics_state.on_ground)
        self.assertEqual(anchor.movement_tick_id, first_ground)
        next_move = next(row for row in result.trace
                         if row.get('action_index') == 2 and row.get('action_kind') == 'WalkSegment'
                         and row['movement_tick'] > anchor.movement_tick_id)
        self.assertEqual(next_move['movement_tick'], anchor.movement_tick_id + 1)
        self.assertGreater(next_move['sampled_input']['forward'], 0.)

    def test_late_five_block_drop_stays_within_two_damage_and_reaches_next_walk(self):
        case = recovery_cases.MotionBaselineRecoveryTests().scenario(9)
        self.assertEqual(case.start[1] - case.goal[1], 5.)
        self.assertEqual(case.damage_points, 2.)
        result = run(case)
        self.assertEqual(result.outcome, 'success', result.reason)
        self.assertEqual(result.damage, 2.)
        self.assertFalse(result.violations)
        self.assertFalse(result.trace[-1]['source_bound'])
        goal_x, landing_y, goal_z = case.goal
        landing = next((
            i for i, (before, after) in enumerate(pairwise(result.trace), 1)
            if before["action_kind"] == "ControlledDropSegment" and not before["on_ground"]
            and after["on_ground"] and after["position"][1] == landing_y
        ), None)
        self.assertIsNotNone(landing, "five-block drop did not land on the lower platform")
        self.assertTrue(any(
            after["action_kind"] == "WalkSegment" and after["sampled_input"]["forward"] > 0
            and before["on_ground"] and after["on_ground"]
            and before["position"][1] == after["position"][1] == landing_y
            and math.dist(after["position"][::2], (goal_x, goal_z))
            < math.dist(before["position"][::2], (goal_x, goal_z))
            for before, after in pairwise(result.trace[landing:])
        ), "did not walk toward the goal after landing")


if __name__ == '__main__':
    unittest.main()

