"""A proved preloaded tail survives multi-tick client application."""
from dataclasses import replace
import unittest

from mc2p.contracts.action_receipt import ClientInputApplicationV1
from mc2p.contracts.action_v1 import ActionSnapshotV1, MovementV1
from mc2p.motion_nav.motion_candidate import (
    AdmittedMotionCandidate, VerifiedMotionCandidate, VerifiedMotionExecutor,
    VerifiedMotionExecutorState,
)
from mc2p.motion_nav.motion_solver import solve_air_transition
from mc2p.motion_nav.online_motion import InputApplicationLedger
from tests.motion_nav.test_b10_motion_candidate import solved_candidate
from tests.motion_nav.test_d143_long_jump_solver import long_jump_fixture


class PreloadedExecutionTests(unittest.TestCase):
    def fixture(self):
        _, anchor, world, request = long_jump_fixture(3)
        proof = solve_air_transition(anchor, world, request).proof
        _, ordinary = solved_candidate()
        candidate = AdmittedMotionCandidate(
            VerifiedMotionCandidate(proof, ordinary.context),
            anchor.observation_sequence_id, anchor.movement_tick_id,
            request.execution_window.earliest_start_tick,
        )
        executor = VerifiedMotionExecutor()
        executor.start(candidate)
        prefix = proof.preloaded_tail.jump_command_index
        executor._command_index = prefix
        state = proof.trajectory[prefix]
        anchor = replace(anchor, physics_state=state, movement_tick_id=state.movement_tick_id)
        return executor, candidate, anchor, InputApplicationLedger(action_timing_v3=True)

    def test_jump_declares_exact_window_and_installs_proved_tail(self):
        executor, candidate, anchor, ledger = self.fixture()
        decision = executor.decide(anchor, ledger)
        self.assertEqual(decision.latest_movement_tick, decision.expected_movement_tick)
        self.assertEqual(decision.safe_default.movement, MovementV1(forward=1, sprint=True))
        self.assertEqual(decision.safe_default.activation_tick, decision.expected_movement_tick + 1)
        self.assertEqual(decision.safe_default.valid_for_ticks, candidate.proof.preloaded_tail.tick_count)

    def test_one_parent_receipt_consumes_every_default_tick_before_renewing(self):
        executor, candidate, anchor, ledger = self.fixture()
        decision = executor.decide(anchor, ledger)
        start = decision.expected_movement_tick
        action = ActionSnapshotV1('episode', 500, anchor.observation_sequence_id,
            10_000_000_000, movement=decision.movement,
            safe_default=decision.safe_default)
        ledger.submit(anchor.session, action, requested_first_tick=start)
        executor.register_submission(decision.command_index, control_sequence=500,
            requested_movement_tick=start, requested_latest_movement_tick=start)
        for offset in range(7):
            movement = decision.movement if offset == 0 else decision.safe_default.movement
            ledger.observe_sample(ClientInputApplicationV1(
                'mc2p.input-application.v1', start + offset, 'episode', 500, 100 + offset,
                'leased' if offset == 0 else 'default_active',
                float(movement.forward), float(movement.strafe), movement.jump, movement.sneak,
                movement.sprint))
        index = candidate.proof.preloaded_tail.jump_command_index + 7
        state = candidate.proof.trajectory[index]
        current = replace(anchor, physics_state=state, movement_tick_id=state.movement_tick_id)
        resumed = executor.decide(current, ledger)
        self.assertEqual(resumed.command_index, index)
        self.assertEqual(resumed.movement, decision.safe_default.movement)
        self.assertIsNone(resumed.movement_yaw_radians)
        self.assertEqual(resumed.input_lease_ticks, decision.safe_default.valid_for_ticks - 6)
        self.assertIs(resumed.state, VerifiedMotionExecutorState.RUNNING)

    def test_partial_plain_lease_advances_each_sample_and_deviation_keeps_air_input(self):
        executor, candidate, anchor, ledger = self.fixture()
        decision = executor.decide(anchor, ledger)
        start = decision.expected_movement_tick
        jump = ActionSnapshotV1('episode', 500, anchor.observation_sequence_id,
            10_000_000_000, movement=decision.movement, safe_default=decision.safe_default)
        ledger.submit(anchor.session, jump, requested_first_tick=start)
        executor.register_submission(decision.command_index, control_sequence=500,
            requested_movement_tick=start, requested_latest_movement_tick=start)
        ledger.observe_sample(ClientInputApplicationV1('mc2p.input-application.v1', start,
            'episode', 500, 100, 'leased', 1., 0., True, False, True))
        state = candidate.proof.trajectory[decision.command_index + 1]
        current = replace(anchor, physics_state=state, movement_tick_id=state.movement_tick_id)
        renewal = executor.decide(current, ledger)
        action = ActionSnapshotV1('episode', 501, anchor.observation_sequence_id,
            10_000_000_000, movement=renewal.movement, valid_for_ticks=renewal.input_lease_ticks)
        ledger.submit(anchor.session, action, requested_first_tick=start + 1)
        executor.register_submission(renewal.command_index, control_sequence=501,
            requested_movement_tick=start + 1, requested_latest_movement_tick=start + 1)
        for offset in range(1, 4):
            ledger.observe_sample(ClientInputApplicationV1('mc2p.input-application.v1', start + offset,
                'episode', 501, 100 + offset, 'leased', 1., 0., False, False, True))
        from mc2p.motion_nav.online_motion import InputApplicationStatus
        self.assertIs(ledger.record(501).status, InputApplicationStatus.PARTIALLY_APPLIED)
        index = decision.command_index + 4
        state = candidate.proof.trajectory[index]
        pushed = replace(state, position=(state.position[0] + .4, *state.position[1:]))
        resumed = executor.decide(replace(current, physics_state=pushed,
            movement_tick_id=pushed.movement_tick_id), ledger)
        self.assertEqual(resumed.command_index, index)
        self.assertEqual(resumed.movement, MovementV1(forward=1, sprint=True))
        self.assertIsNone(resumed.movement_yaw_radians)
        self.assertIs(resumed.state, VerifiedMotionExecutorState.RUNNING)
        self.assertEqual(resumed.reason, 'preloaded_air_trajectory_deviation')
        self.assertEqual(resumed.expected_movement_tick + resumed.input_lease_ticks - 1,
            renewal.expected_movement_tick + renewal.input_lease_ticks - 1)

    def test_cancel_before_jump_receipt_keeps_landing_responsibility(self):
        executor, candidate, anchor, ledger = self.fixture()
        decision = executor.decide(anchor, ledger)
        tick = decision.expected_movement_tick
        action = ActionSnapshotV1('episode', 500, anchor.observation_sequence_id,
            10_000_000_000, movement=decision.movement, safe_default=decision.safe_default)
        ledger.submit(anchor.session, action, requested_first_tick=tick)
        executor.register_submission(decision.command_index, control_sequence=500,
            requested_movement_tick=tick, requested_latest_movement_tick=tick)
        self.assertIsNone(ledger.sample(tick))
        executor.cancel(anchor)
        waiting = executor.decide(anchor, ledger)
        self.assertIs(waiting.state, VerifiedMotionExecutorState.RECOVERING)
        self.assertEqual(waiting.reason, 'awaiting_application')
        self.assertIsNone(waiting.movement)
        ledger.observe_sample(ClientInputApplicationV1('mc2p.input-application.v1', tick,
            'episode', 500, 100, 'leased', 1., 0., True, False, True))
        current = candidate.proof.trajectory[decision.command_index + 1]
        continuation = executor.decide(replace(anchor, physics_state=current,
            movement_tick_id=current.movement_tick_id), ledger)
        self.assertIs(continuation.state, VerifiedMotionExecutorState.RECOVERING)
        self.assertEqual(continuation.movement, MovementV1(forward=1, sprint=True))
        self.assertFalse(continuation.movement.jump)
        self.assertEqual(continuation.input_lease_ticks,
                         candidate.proof.preloaded_tail.tick_count)

    def test_cancel_consumes_partial_plain_lease_before_renewing_tail(self):
        executor, candidate, anchor, ledger = self.fixture()
        jump = executor.decide(anchor, ledger)
        tick = jump.expected_movement_tick
        action = ActionSnapshotV1('episode', 500, anchor.observation_sequence_id,
            10_000_000_000, movement=jump.movement, safe_default=jump.safe_default)
        ledger.submit(anchor.session, action, requested_first_tick=tick)
        executor.register_submission(jump.command_index, control_sequence=500,
            requested_movement_tick=tick, requested_latest_movement_tick=tick)
        ledger.observe_sample(ClientInputApplicationV1('mc2p.input-application.v1', tick,
            'episode', 500, 100, 'leased', 1., 0., True, False, True))
        current = candidate.proof.trajectory[jump.command_index + 1]
        current_anchor = replace(anchor, physics_state=current,
            movement_tick_id=current.movement_tick_id)
        renewal = executor.decide(current_anchor, ledger)
        lease = ActionSnapshotV1('episode', 501, anchor.observation_sequence_id,
            10_000_000_000, movement=renewal.movement, valid_for_ticks=renewal.input_lease_ticks)
        ledger.submit(anchor.session, lease, requested_first_tick=tick + 1)
        executor.register_submission(renewal.command_index, control_sequence=501,
            requested_movement_tick=tick + 1, requested_latest_movement_tick=tick + 1)
        for offset in range(1, 4):
            ledger.observe_sample(ClientInputApplicationV1('mc2p.input-application.v1', tick + offset,
                'episode', 501, 100 + offset, 'leased', 1., 0., False, False, True))
        current = candidate.proof.trajectory[jump.command_index + 4]
        current_anchor = replace(anchor, physics_state=current,
            movement_tick_id=current.movement_tick_id)
        executor.cancel(current_anchor)
        continued = executor.decide(current_anchor, ledger)
        self.assertIs(continued.state, VerifiedMotionExecutorState.RECOVERING)
        self.assertEqual(continued.command_index, jump.command_index + 4)
        self.assertEqual(continued.movement, MovementV1(forward=1, sprint=True))
        self.assertEqual(continued.expected_movement_tick, tick + 4)
        self.assertEqual(continued.expected_movement_tick + continued.input_lease_ticks - 1,
                         renewal.expected_movement_tick + renewal.input_lease_ticks - 1)


class PreloadedRuntimeTests(unittest.TestCase):
    def fixture(self):
        from tests.motion_nav.test_d127_transport_lifecycle import _OrdinaryTransportCase
        from mc2p.runtime.arbiter_v1 import ActionArbiterV1
        from unittest.mock import patch
        from tests.sim.backend import CalculatorBackend
        original_init = CalculatorBackend.__init__
        def v3_init(backend, *args, **kwargs):
            kwargs.pop('action_timing_v2', None)
            kwargs['action_timing_v3'] = True
            original_init(backend, *args, **kwargs)
        with patch.object(CalculatorBackend, '__init__', v3_init):
            case = _OrdinaryTransportCase()
        case.runtime._arbiter.resolve = ActionArbiterV1.resolve.__get__(case.runtime._arbiter)
        self.addCleanup(case.close)
        return case

    def proposal(self, case, *, sequence=1, ticks=8, jump=False, default=None,
                 legacy=False, protected=True):
        from mc2p.contracts.action import ActionPriorityV0
        from mc2p.contracts.action_v1 import ActionIntentV1, MovementTickWindowV1
        from mc2p.contracts.intent_source import ControlFrameProposalV1, OrderedIntentV1, ordered_intent_id
        source = case.driver.source
        identity = ordered_intent_id(source, sequence)
        tick = case.runtime.observation.self_state.value.movement_tick_id + 1
        intent = ActionIntentV1(identity, source.source_id, source.episode_id,
            case.runtime.observation.sequence_id, ActionPriorityV0.TASK,
            case.clock[0], case.clock[0] + 3_000_000_000,
            movement=MovementV1(forward=1, sprint=True, jump=jump), valid_for_ticks=ticks,
            movement_tick_window=MovementTickWindowV1(tick, tick), safe_default=default)
        return ControlFrameProposalV1((OrderedIntentV1(source, sequence, intent),),
            legacy_navigation_window_intent_ids=(identity,) if legacy else (),
            preloaded_motion_intent_ids=(identity,) if protected else ())

    def send(self, case, proposals, *, deadline=None):
        deadline = case.clock[0] + 5_000_000_000 if deadline is None else deadline
        return case.runtime.control_frame(case.driver._task(deadline), case.profile,
            deadline, proposals=tuple(proposals))

    def test_one_tick_look_and_attack_are_recorded_as_actual_lease_conflicts(self):
        from mc2p.contracts.action import ActionPriorityV0
        from mc2p.contracts.action_v1 import ActionIntentV1, AttackEntityV1, LookV1
        from mc2p.contracts.intent_source import ControlFrameProposalV1, OrderedIntentV1, ordered_intent_id
        for operation in (False, True):
            with self.subTest(operation=operation):
                case = self.fixture()
                proposal = self.proposal(case)
                source = case.runtime.register_ordered_source('competing')
                other = ActionIntentV1(ordered_intent_id(source, 1), source.source_id,
                    source.episode_id, case.runtime.observation.sequence_id,
                    ActionPriorityV0.TASK, case.clock[0], case.clock[0] + 1_000_000_000,
                    look=None if operation else LookV1(3., 0.),
                    operation=AttackEntityV1('target') if operation else None)
                result = self.send(case, (proposal, ControlFrameProposalV1((OrderedIntentV1(source, 1, other),))))
                self.assertEqual(result.decision.action.valid_for_ticks, 1)
                conflicts = [payload for kind, payload in case.trace.records if kind == 'preloaded_motion_conflict']
                self.assertEqual(len(conflicts), 1)
                self.assertIn('lease', conflicts[0]['fields'])
                self.assertIn('operation' if operation else 'look', conflicts[0]['fields'])
                self.assertEqual(case.runtime.state.value, 'ready')
                case.backend.free_tick()
                self.assertEqual(case.backend.applied[-1], MovementV1())

    def test_legacy_navigation_strips_only_its_wire_window(self):
        for legacy in (False, True):
            with self.subTest(legacy=legacy):
                case = self.fixture()
                proposal = self.proposal(case, ticks=1, legacy=legacy, protected=False)
                result = self.send(case, (proposal,))
                self.assertIsNotNone(result.decision.action.first_effect_window)
                self.assertEqual(case.backend.actions[-1].first_effect_window is None, legacy)

    def test_local_not_dispatched_recovers_both_default_and_plain_lease(self):
        from mc2p.contracts.action_v1 import SafeDefaultV1
        from mc2p.motion_nav.online_motion import input_application_has_finished
        from mc2p.runtime.transport_lifecycle import TransportLifecycleKind
        for takeover in (False, True):
            with self.subTest(takeover=takeover):
                case = self.fixture()
                tick = case.runtime.observation.self_state.value.movement_tick_id + 1
                tail = SafeDefaultV1(tick + 1, MovementV1(forward=1, sprint=True), 11, 550_000_000)
                first = self.send(case, (self.proposal(case, ticks=1, jump=True, default=tail),))
                if takeover:
                    self.send(case, (self.proposal(case, sequence=2, ticks=11),))
                failed = self.proposal(case, sequence=3, ticks=10)
                original_write = case.trace.write
                def expire(kind, payload):
                    original_write(kind, payload)
                    if kind == 'dispatch':
                        case.clock[0] = payload['decision'].action.deadline_monotonic_ns
                case.trace.write = expire
                result = self.send(case, (failed,), deadline=case.clock[0] + 1_000_000)
                self.assertIs(result.transport_fact.kind, TransportLifecycleKind.LOCAL_NOT_DISPATCHED)
                case.trace.write = original_write
                deadline = case.clock[0] + 5_000_000_000
                case.driver._step_window_ns = 500_000_000
                case.driver._local_not_dispatched = result.transport_fact
                started = case.clock[0]
                exchanged = case.driver.tick(case.profile, deadline)
                self.assertEqual(exchanged.report.phase, 'local_not_dispatched_observation_exchange')
                self.assertGreater(exchanged.decision.action.deadline_monotonic_ns - started, 500_000_000)
                self.assertIsNotNone(case.backend.actions[-1].first_effect_window)
                self.assertTrue(all(input_application_has_finished(record)
                    for record in case.runtime.input_ledger.snapshot()))
                self.assertTrue(case.backend.state.on_ground)
                self.assertEqual(case.backend.damage_taken, 0.)


if __name__ == '__main__':
    unittest.main()
