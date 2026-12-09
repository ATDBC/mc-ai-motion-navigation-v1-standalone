"""Synchronous entry failures use the route's bounded failure handling."""
from dataclasses import replace
import unittest
from unittest.mock import patch

from mc2p.contracts.action_v1 import MovementV1
from mc2p.motion_nav.action_route_executor import ActionRouteState
from mc2p.motion_nav.fixed_route import FixedRouteState, SyncTakeoffApproachState
from mc2p.motion_nav.motion_coordination import GapPreparationResult, GapPreparationStatus
from mc2p.motion_nav.motion_candidate import VerifiedMotionExecutorState
from mc2p.motion_nav.motion_solver import SolveResult, SolveStatus
from mc2p.motion_nav.online_motion import InputResponsibilityStatus
from mc2p.motion_nav.retry_ledger import WaitVerdict
from tests.motion_nav import test_b10_motion_candidate as candidates
from tests.motion_nav import test_sync_takeoff_prototype as prototype


class SyncTakeoffFailureExitTests(unittest.TestCase):
    def owner(self, **kwargs):
        return prototype.SyncTakeoffTests.owner(self, **kwargs)

    def decide(self, state):
        return prototype.SyncTakeoffTests.decide(self, state)

    def at_state(self, fixture, physics_state, sequence=2):
        owner, _, anchor, world, ledger, worker = fixture
        frame = candidates.VerifiedMotionRouteIntegrationTests.frame(
            world._world, physics_state, sequence)
        anchor = replace(anchor, physics_state=physics_state,
                         movement_tick_id=physics_state.movement_tick_id,
                         observation_sequence_id=frame.body.sequence_id)
        return owner, frame, anchor, world, ledger, worker

    def test_unstarted_current_action_without_approach_replans(self):
        state = self.owner(speed=0.)
        missing = ((0, 64, 3),)
        with patch('mc2p.motion_nav.motion_coordination.solve_air_transition',
                   return_value=SolveResult(SolveStatus.NEEDS_WORLD, missing_cells=missing,
                                            reasons=('world_missing',))):
            decision = self.decide(state)
        self.assertIs(decision.state, ActionRouteState.NEEDS_REPLAN)
        self.assertEqual(decision.missing_cells, missing)
        self.assertEqual(state[-1].jobs, [])

    def test_initial_stationary_walk_keeps_approach_and_does_not_count_failures(self):
        state = self.owner(speed=0., with_walk=True)
        owner = state[0]
        with patch('mc2p.motion_nav.motion_coordination.solve_air_transition',
                   return_value=SolveResult(SolveStatus.NO_SOLUTION_WITHIN_SEARCH)):
            decision = self.decide(state)
        self.assertIs(decision.state, ActionRouteState.RUNNING)
        self.assertIsNone(owner.last_failure_attempt_id)
        self.assertFalse(owner.executor._cancel_requested)

    def test_entry_wait_survives_repeated_checks_and_candidate_revisions(self):
        state = self.owner(speed=0.)
        owner, frame, anchor, world, ledger, worker = state
        with patch('mc2p.motion_nav.motion_coordination.solve_air_transition',
                   return_value=SolveResult(SolveStatus.NEEDS_STATE)), \
                patch.object(owner, '_can_settle_entry', return_value=True):
            self.decide(state)
            first = owner.retry_ledger.active_waits(f'motion-route/{owner.route.route_id}')
            for tick in range(11, 15):
                owner._candidate_revision += 1
                current = replace(anchor, movement_tick_id=tick,
                                  physics_state=replace(anchor.physics_state, movement_tick_id=tick))
                owner._check_sync_takeoff(frame, current, world, (), ledger)
            current_waits = owner.retry_ledger.active_waits(f'motion-route/{owner.route.route_id}')
        self.assertTrue(first)
        self.assertEqual(current_waits, first)
        self.assertFalse(owner.executor._cancel_requested)

    def test_displaced_entry_needs_translation_and_replans_without_wait(self):
        state = self.owner(speed=0.)
        owner = state[0]
        with patch('mc2p.motion_nav.motion_coordination.solve_air_transition',
                   return_value=SolveResult(SolveStatus.NEEDS_STATE)), \
                patch.object(owner, '_can_settle_entry', return_value=False):
            decision = self.decide(state)
        self.assertIs(decision.state, ActionRouteState.NEEDS_REPLAN)
        self.assertIsNone(owner._entry_state_request)

    def test_nonretryable_admission_rejection_is_classified_for_replan(self):
        state = self.owner(speed=0.)
        rejected = GapPreparationResult(GapPreparationStatus.ADMISSION_REJECTED,
                                        reason='admission_denied')
        with patch('mc2p.motion_nav.motion_coordination.prepare_planned_air_transition',
                   return_value=rejected):
            decision = self.decide(state)
        self.assertIs(decision.state, ActionRouteState.NEEDS_REPLAN)
        self.assertIn('admission_denied', decision.reason_code)

    def test_same_frame_walk_to_air_transition_preserves_one_target_wait(self):
        fixture = self.owner(speed=0., with_walk=True)
        owner, frame, anchor, world, ledger, _ = fixture
        controller = owner.executor._controller
        rejected = SolveResult(SolveStatus.NEEDS_STATE)
        with patch('mc2p.motion_nav.motion_coordination.solve_air_transition',
                   return_value=rejected) as solve, \
                patch.object(owner, '_can_settle_entry', return_value=True):
            owner._check_sync_takeoff(frame, anchor, world, (), ledger)
            self.assertIsNone(owner._entry_state_request)
            controller._sync_takeoff_stopped = True
            owner._check_sync_takeoff(frame, anchor, world, (), ledger)
            first = owner.retry_ledger.active_waits(f'motion-route/{owner.route.route_id}')
            owner.executor.action_index = 1
            owner.executor._controller = None
            owner._sync_local_attempt_chain()
            owner._candidate_revision += 1
            owner._check_sync_takeoff(frame, anchor, world, (), ledger)
        solve.assert_called_once()
        self.assertEqual(len(first), 1)
        self.assertEqual(owner.retry_ledger.active_waits(
            f'motion-route/{owner.route.route_id}'), first)
        self.assertEqual(owner._entry_state_action_index, 1)

    def test_wait_exhaustion_is_attributed_to_air_action_while_walk_is_current(self):
        fixture = self.owner(speed=0., with_walk=True)
        owner, frame, anchor, world, ledger, _ = fixture
        owner.executor._controller._sync_takeoff_stopped = True
        with patch('mc2p.motion_nav.motion_coordination.solve_air_transition',
                   return_value=SolveResult(SolveStatus.NEEDS_STATE)), \
                patch.object(owner, '_can_settle_entry', return_value=True):
            owner._check_sync_takeoff(frame, anchor, world, (), ledger)
        with patch.object(owner.retry_ledger, 'check_wait', return_value=WaitVerdict.EXHAUSTED_TICKS):
            self.decide(fixture)
        self.assertEqual(owner._terminal_failure.action_index, 1)
        self.assertFalse(owner.retry_ledger.active_waits())

    def test_latched_stop_query_ignores_diagnostic_reason_and_speed(self):
        fixture = self.owner(speed=1.5, with_walk=True)
        owner = fixture[0]
        controller = owner.executor._controller
        self.assertIs(owner.executor.sync_takeoff_approach_state(), SyncTakeoffApproachState.NOT_ACTIVE)
        controller.set_sync_takeoff_approach((.5, 3.5), (0, 1))
        self.assertIs(owner.executor.sync_takeoff_approach_state(), SyncTakeoffApproachState.APPROACHING)
        controller._sync_takeoff_stopped = True
        controller.state = FixedRouteState.BRAKING
        self.assertIs(owner.executor.sync_takeoff_approach_state(), SyncTakeoffApproachState.STOPPED)
        with patch('mc2p.motion_nav.motion_coordination.solve_air_transition',
                   return_value=SolveResult(SolveStatus.NO_SOLUTION_WITHIN_SEARCH,
                                            reasons=('opaque_reason',))):
            decision = self.decide(fixture)
        self.assertIs(decision.state, ActionRouteState.CANCELLING)
        self.assertIsNotNone(owner._terminal_failure)

    def test_airborne_needs_state_keeps_body_until_landing_then_reanchors(self):
        fixture = self.owner(speed=0.)
        original = fixture[2].physics_state
        airborne = replace(original, on_ground=False,
                           position=(original.position[0], original.position[1]+.3, original.position[2]))
        state = self.at_state(fixture, airborne)
        owner = state[0]
        with patch('mc2p.motion_nav.motion_coordination.solve_air_transition',
                   return_value=SolveResult(SolveStatus.NEEDS_STATE)):
            decision = self.decide(state)
        self.assertEqual(decision.reason_code, 'airborne_entry_waiting_for_landing')
        self.assertTrue(decision.submit_input)
        self.assertIsNone(owner._terminal_failure)
        self.assertEqual(owner._reanchor_after_landing_action, 0)
        self.assertFalse(owner.admission_records)
        self.assertEqual(owner.unidentified_results, 0)
        landed = self.at_state(state, replace(original, movement_tick_id=11), sequence=3)
        decision = self.decide(landed)
        self.assertIs(decision.state, ActionRouteState.NEEDS_REPLAN)
        self.assertEqual(decision.reason_code, 'landed_entry_requires_reanchor')

    def test_airborne_request_failure_also_retains_landing_responsibility(self):
        fixture = self.owner(speed=0.)
        state = self.at_state(fixture, replace(fixture[2].physics_state, on_ground=False))
        with patch('mc2p.motion_nav.motion_coordination._planned_air_transition_request',
                   return_value=(None, 'entry_not_supported')):
            decision = self.decide(state)
        self.assertEqual(decision.reason_code, 'airborne_entry_waiting_for_landing')
        self.assertTrue(decision.submit_input)
        self.assertEqual(state[0]._sync_takeoff_last_check.preparation.reason, 'entry_not_supported')

    def test_in_flight_input_defers_failure_without_giving_route_back(self):
        fixture = self.owner(speed=0.)
        with patch('mc2p.motion_nav.motion_coordination.solve_air_transition',
                   return_value=SolveResult(SolveStatus.NEEDS_WORLD)), patch(
                'mc2p.motion_nav.motion_coordination.input_responsibility_status',
                return_value=InputResponsibilityStatus.IN_FLIGHT):
            decision = self.decide(fixture)
        self.assertIs(decision.state, ActionRouteState.RUNNING)
        self.assertIsNone(fixture[0]._terminal_failure)

    def test_missing_policy_is_classified_without_fabricating_solve_result(self):
        fixture = self.owner(speed=0.)
        fixture[0].air_transition_policies = {}
        decision = self.decide(fixture)
        check = fixture[0]._sync_takeoff_last_check
        self.assertIsNone(check.request)
        self.assertIsNone(check.solve_result)
        self.assertEqual(check.preparation.reason, 'air_transition_policy_missing')
        self.assertIs(decision.state, ActionRouteState.UNSUPPORTED)

    def test_more_than_three_blocks_without_approach_replans_without_solving(self):
        fixture = self.owner(speed=0.)
        original = fixture[2].physics_state
        state = self.at_state(fixture, replace(original,
            position=(original.position[0], original.position[1], original.position[2]-4.)))
        with patch('mc2p.motion_nav.motion_coordination.solve_air_transition',
                   side_effect=AssertionError('outside the unchanged probe range')):
            decision = self.decide(state)
        self.assertIs(decision.state, ActionRouteState.NEEDS_REPLAN)
        self.assertIsNone(state[0]._entry_state_request)
        self.assertIsNone(state[0]._sync_takeoff_last_check.solve_result)

    def test_sync_installed_proof_uses_common_airborne_input_loss_landing_path(self):
        fixture = self.owner()
        self.decide(fixture)
        owner = fixture[0]
        controller = owner.executor._controller
        proof = owner.executor._verified_motion[0].proof
        airborne = next(s for s in proof.trajectory if not s.on_ground)
        controller.state = VerifiedMotionExecutorState.INPUT_LOST
        owner.executor.state = ActionRouteState.INPUT_LOST
        decision = self.decide(self.at_state(fixture, airborne))
        self.assertEqual(decision.reason_code, 'airborne_entry_waiting_for_landing')
        self.assertIs(controller.state, VerifiedMotionExecutorState.RECOVERING)
        self.assertEqual(owner._reanchor_after_landing_action, 0)

    def test_sync_installed_proof_different_height_replans_on_common_path(self):
        fixture = self.owner()
        self.decide(fixture)
        owner = fixture[0]
        controller = owner.executor._controller
        original = fixture[2].physics_state
        controller.state = VerifiedMotionExecutorState.INPUT_LOST
        controller._command_index = 1
        owner.executor.state = ActionRouteState.INPUT_LOST
        changed_height = replace(original, movement_tick_id=11,
            position=(original.position[0], original.position[1]-1., original.position[2]))
        decision = self.decide(self.at_state(fixture, changed_height))
        self.assertIs(decision.state, ActionRouteState.NEEDS_REPLAN)
        self.assertEqual(decision.reason_code, 'landed_entry_requires_reanchor')

    def test_grounded_reprepare_failure_ends_its_recovery_wait(self):
        fixture = self.owner(speed=0.)
        self.decide(fixture)
        owner = fixture[0]
        owner.executor._controller.state = VerifiedMotionExecutorState.INPUT_LOST
        owner.executor._controller._command_index = 1
        owner.executor.state = ActionRouteState.INPUT_LOST
        state = self.at_state(fixture, replace(fixture[2].physics_state, movement_tick_id=11))
        with patch('mc2p.motion_nav.motion_coordination.solve_air_transition',
                   return_value=SolveResult(SolveStatus.NEEDS_WORLD)):
            decision = self.decide(state)
        self.assertIs(decision.state, ActionRouteState.NEEDS_REPLAN)
        self.assertFalse(owner.retry_ledger.active_waits())
        self.assertFalse(owner.recovering_grounded_entry)

    def test_grounded_reprepare_success_submits_first_command_in_same_frame(self):
        fixture = self.owner(speed=0.)
        self.decide(fixture)
        owner = fixture[0]
        owner.executor._controller.state = VerifiedMotionExecutorState.INPUT_LOST
        owner.executor._controller._command_index = 1
        owner.executor.state = ActionRouteState.INPUT_LOST
        state = self.at_state(fixture, replace(fixture[2].physics_state, movement_tick_id=11))
        decision = self.decide(state)
        self.assertIs(decision.state, ActionRouteState.RUNNING)
        self.assertEqual(decision.verified_command_index, 0)
        self.assertEqual(decision.expected_movement_tick, 12)
        self.assertEqual(decision.latest_movement_tick, 12)
        self.assertTrue(decision.submit_input)
        self.assertFalse(owner.retry_ledger.active_waits())

    def test_lateral_motion_without_progress_uses_existing_ground_stall_exit(self):
        fixture = self.owner(speed=1.5, with_walk=True)
        owner = fixture[0]
        controller = owner.executor._controller
        # The existing detector has already accumulated 19 frames without
        # route progress. A sideways push is still motion, not progress.
        controller._no_progress_frames = 19
        controller._progress_anchor = controller._geometry.total_length
        controller._previous_movement = MovementV1(strafe=1)
        original = fixture[2].physics_state
        pushed = replace(original, velocity_blocks_per_tick=(.15, 0., 0.))
        with patch('mc2p.motion_nav.motion_coordination.solve_air_transition',
                   return_value=SolveResult(SolveStatus.NO_SOLUTION_WITHIN_SEARCH)):
            decision = self.decide(self.at_state(fixture, pushed))
        self.assertTrue(controller._stall_detected)
        self.assertNotEqual(decision.reason_code, 'awaiting_verified_motion')


if __name__ == '__main__':
    unittest.main()
