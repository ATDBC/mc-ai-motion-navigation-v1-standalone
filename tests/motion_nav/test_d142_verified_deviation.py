"""D142：普通已验证动作按实际 tick 对照证明，偏离后复用恢复链。"""
from dataclasses import replace
import math
import unittest
from unittest.mock import patch

from mc2p.contracts.action_v1 import MovementV1
from mc2p.motion_nav.motion_candidate import VerifiedMotionExecutor, VerifiedMotionExecutorState
from mc2p.motion_nav.motion_residual import DEFAULT_MOTION_RESIDUAL_THRESHOLDS
from mc2p.motion_nav.online_motion import InputApplicationLedger
from tests.motion_nav import test_b10_motion_candidate as cases
from tests.sim.event_sequences import GeneratedSequence, GeneratedEvent, EventKind, run_sequence


class VerifiedDeviationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.anchor, cls.candidate = cases.VerifiedMotionExecutorTests().admitted()

    def at(self, state):
        return replace(self.anchor, movement_tick_id=state.movement_tick_id,
                       observation_sequence_id=state.movement_tick_id, physics_state=state)

    def started(self, start_tick=11):
        executor = VerifiedMotionExecutor()
        executor.start(self.candidate)
        ledger = InputApplicationLedger(max_records=64)
        executor.register_submission(0, control_sequence=20, requested_movement_tick=11,
                                     requested_latest_movement_tick=12)
        cases.VerifiedMotionExecutorTests.applied(
            ledger, self.anchor, 20, start_tick, self.candidate.proof.commands[0].movement,
            requested_tick=11, requested_latest_tick=12)
        return executor, ledger, self.candidate.proof.start_variant(start_tick)

    def test_first_applied_tick_uses_selected_start_variant(self):
        for start in (11, 12):
            with self.subTest(start=start):
                executor, ledger, variant = self.started(start)
                decision = executor.decide(self.at(variant.trajectory[1]), ledger)
                self.assertIs(decision.state, VerifiedMotionExecutorState.RUNNING)
                self.assertEqual(decision.expected_movement_tick, start + 1)
                # trajectory[0] is start-1; tick start is trajectory[1].
                self.assertEqual(variant.trajectory[1].movement_tick_id, start)

    def test_position_and_velocity_deviation_stop_proof_inputs(self):
        thresholds = DEFAULT_MOTION_RESIDUAL_THRESHOLDS
        for field, limit in (("position", thresholds.position_blocks),
                             ("velocity_blocks_per_tick", thresholds.velocity_blocks_per_tick)):
            for ground in (False, True):
                with self.subTest(field=field, ground=ground):
                    executor, ledger, variant = self.started()
                    state = variant.trajectory[1]
                    vector = getattr(state, field)
                    state = replace(state, on_ground=ground,
                                    **{field: (vector[0] + limit * 2, *vector[1:])})
                    decision = executor.decide(self.at(state), ledger)
                    self.assertIs(decision.state, VerifiedMotionExecutorState.INPUT_LOST if ground
                                  else VerifiedMotionExecutorState.RECOVERING)
                    self.assertEqual(decision.reason, "verified_trajectory_deviation" if ground else
                                     "verified_trajectory_deviation_retain_landing")
                    self.assertFalse(decision.submittable_as_verified_command)
                    self.assertEqual(decision.movement, MovementV1())

    def test_small_residual_and_non_motion_fields_do_not_interrupt(self):
        executor, ledger, variant = self.started()
        state = variant.trajectory[1]
        state = replace(state, position=(state.position[0] + .01, *state.position[1:]),
                        velocity_blocks_per_tick=(state.velocity_blocks_per_tick[0] + .01,
                                                  *state.velocity_blocks_per_tick[1:]),
                        yaw_radians=state.yaw_radians + .5, food_points=19)
        self.assertIs(executor.decide(self.at(state), ledger).state,
                      VerifiedMotionExecutorState.RUNNING)

    def test_neutral_coast_and_ground_settling_compare_observation_tick(self):
        # Feed exact receipts until the neutral suffix; coasting then advances
        # the command cursor to the end, while the physical tick advances by one.
        for start in (11, 12):
            executor, ledger, variant = self.started(start)
            coast = []
            for index, state in enumerate(variant.trajectory[1:], 1):
                if ledger.sample(state.movement_tick_id) is None:
                    cases.VerifiedMotionExecutorTests.applied(
                        ledger, self.at(state), 500+state.movement_tick_id,
                        state.movement_tick_id, MovementV1())
                decision = executor.decide(self.at(state), ledger)
                self.assertNotIn(decision.state, (VerifiedMotionExecutorState.RECOVERING,
                                                 VerifiedMotionExecutorState.INPUT_LOST))
                if decision.reason == "coast_to_verified_landing":
                    coast.append((index, state))
                if decision.submittable_as_verified_command:
                    tick = decision.expected_movement_tick
                    executor.register_submission(decision.command_index, control_sequence=20+index,
                                                 requested_movement_tick=tick)
                    cases.VerifiedMotionExecutorTests.applied(
                        ledger, self.at(state), 20+index, tick, decision.movement)
            self.assertTrue(coast)
            self.assertIs(decision.state, VerifiedMotionExecutorState.COMPLETE)
            self.assertTrue(any(s.on_ground for _, s in coast))
            for index, state in coast:
                with self.subTest(start=start, index=index, ground=state.on_ground):
                    replay, replay_ledger, _ = self.started(start)
                    for prior in variant.trajectory[1:index]:
                        if replay_ledger.sample(prior.movement_tick_id) is None:
                            cases.VerifiedMotionExecutorTests.applied(
                                replay_ledger, self.at(prior), 500+prior.movement_tick_id,
                                prior.movement_tick_id, MovementV1())
                        d = replay.decide(self.at(prior), replay_ledger)
                        if d.submittable_as_verified_command:
                            tick = d.expected_movement_tick
                            sequence = 100 + tick
                            replay.register_submission(d.command_index, control_sequence=sequence,
                                                       requested_movement_tick=tick)
                            cases.VerifiedMotionExecutorTests.applied(
                                replay_ledger, self.at(prior), sequence, tick, d.movement)
                    shifted = replace(state, position=(state.position[0] + .2, *state.position[1:]))
                    d = replay.decide(self.at(shifted), replay_ledger)
                    self.assertEqual(d.reason, "verified_trajectory_deviation" if state.on_ground
                                     else "verified_trajectory_deviation_retain_landing")

    def test_exit_speed_outside_contract_recovers_even_inside_residual_tolerance(self):
        executor, ledger, variant = self.started()
        # Reach the final observation using exact predicted states and receipts.
        for state in variant.trajectory[1:-1]:
            if ledger.sample(state.movement_tick_id) is None:
                cases.VerifiedMotionExecutorTests.applied(
                    ledger, self.at(state), 500+state.movement_tick_id,
                    state.movement_tick_id, MovementV1())
            d = executor.decide(self.at(state), ledger)
            if d.submittable_as_verified_command:
                tick = d.expected_movement_tick
                executor.register_submission(d.command_index, control_sequence=100+tick,
                                             requested_movement_tick=tick)
                cases.VerifiedMotionExecutorTests.applied(
                    ledger, self.at(state), 100+tick, tick, d.movement)
        # Exit speed can violate the tighter exit contract yet remain within
        # the residual threshold. This exercises the exit check itself.
        state = variant.exit_state
        state = replace(state, velocity_blocks_per_tick=(.03, *state.velocity_blocks_per_tick[1:]))
        self.assertLess(math.dist(state.velocity_blocks_per_tick,
                                  variant.exit_state.velocity_blocks_per_tick),
                        DEFAULT_MOTION_RESIDUAL_THRESHOLDS.velocity_blocks_per_tick)
        cases.VerifiedMotionExecutorTests.applied(
            ledger, self.at(state), 500+state.movement_tick_id,
            state.movement_tick_id, MovementV1())
        d = executor.decide(self.at(state), ledger)
        self.assertIs(d.state, VerifiedMotionExecutorState.INPUT_LOST)
        self.assertEqual(d.reason, "verified_trajectory_deviation")

    def test_air_deviation_lands_elsewhere_and_returns_input_lost(self):
        executor, ledger, variant = self.started()
        state = replace(variant.trajectory[1], position=(2., 65., 2.), on_ground=False)
        self.assertIs(executor.decide(self.at(state), ledger).state,
                      VerifiedMotionExecutorState.RECOVERING)
        landed = replace(state, movement_tick_id=state.movement_tick_id+1, on_ground=True,
                         position=(2., 64., 2.), velocity_blocks_per_tick=(0., 0., 0.))
        self.assertIs(executor.decide(self.at(landed), ledger).state,
                      VerifiedMotionExecutorState.INPUT_LOST)
        self.assertFalse(executor.confirm_observed_exit_after_input_loss(self.at(landed)))

    def test_dependency_changes_return_ground_recovery_after_landing(self):
        for ground in (True, False):
            with self.subTest(ground=ground):
                executor, ledger, variant = self.started()
                state = replace(variant.trajectory[1], on_ground=ground)
                d = executor.decide(self.at(state), ledger,
                                    changed_cells=(self.candidate.proof.world_dependencies[0],))
                self.assertIs(d.state, VerifiedMotionExecutorState.INPUT_LOST if ground
                              else VerifiedMotionExecutorState.RECOVERING)
                self.assertFalse(d.submittable_as_verified_command)
                landed = replace(state, movement_tick_id=state.movement_tick_id+1, on_ground=True,
                                 velocity_blocks_per_tick=(0., 0., 0.))
                self.assertIs(executor.decide(self.at(landed), ledger).state,
                              VerifiedMotionExecutorState.INPUT_LOST)

    def test_ground_entry_push_and_air_push_complete_without_excess_damage(self):
        original = VerifiedMotionExecutor.decide
        for tick, ground in ((14, True), (20, False)):
            records = []
            def record(executor, anchor, ledger, **kwargs):
                d = original(executor, anchor, ledger, **kwargs)
                records.append((anchor, d))
                return d
            with self.subTest(tick=tick), patch.object(VerifiedMotionExecutor, "decide", record):
                outcome = run_sequence(GeneratedSequence(
                    23037, "direct_drop_5_budget_2", 400,
                    (GeneratedEvent(EventKind.EXTERNAL_PUSH_BACKWARD, tick),)),
                    require_landing_sight=False)
                self.assertIsNone(outcome.exception)
                result = outcome.result
                self.assertIsNotNone(result)
                self.assertEqual(result.outcome, "success", result.reason)
                self.assertLessEqual(result.damage, 2.)
                self.assertEqual(result.violations, [])
                expected = "verified_trajectory_deviation" if ground else (
                    "verified_trajectory_deviation_retain_landing")
                deviations = [(a, d) for a, d in records if d.reason == expected]
                self.assertTrue(deviations)
                self.assertEqual(deviations[0][0].movement_tick_id, tick)
                self.assertEqual(deviations[0][0].physics_state.on_ground, ground)

    def test_landing_on_another_platform_replans_without_returning_to_old_entry(self):
        from mc2p.motion_nav.motion_coordination import MotionRouteCoordinator
        from tests.sim.scenarios import SCENARIOS
        from tests.sim.backend import Perturbations
        from tests.sim.runner import run

        base = next(s for s in SCENARIOS if s.name == "direct_drop_5_budget_2")
        reasons = []
        decide = MotionRouteCoordinator.decide
        def record(owner, *args, **kwargs):
            d = decide(owner, *args, **kwargs)
            reasons.append(d.reason_code)
            return d
        with patch.object(MotionRouteCoordinator, "decide", record):
            result = run(replace(base, perturbations=Perturbations(
                impulses={20: (.15, 0., 0.)})))
        self.assertEqual(result.outcome, "success", result.reason)
        self.assertIn("landed_entry_requires_reanchor", reasons)
        self.assertLessEqual(result.damage, base.damage_points)
        self.assertEqual(result.violations, [])

    def test_world_edit_during_ground_entry_completes_without_excess_damage(self):
        from tests.sim.scenarios import SCENARIOS
        from tests.sim.backend import Perturbations
        from tests.sim.runner import run

        base = next(s for s in SCENARIOS if s.name == "direct_drop_5_budget_2")
        # Change a supporting block's material without removing its geometry.
        # The legal world observation invalidates its dependency version.
        result = run(replace(base, perturbations=Perturbations(
            world_edits={14: {(0, 63, 2): "minecraft:dirt"}})))
        self.assertEqual(result.outcome, "success", result.reason)
        self.assertLessEqual(result.damage, base.damage_points)
        self.assertEqual(result.violations, [])


if __name__ == "__main__":
    unittest.main()
