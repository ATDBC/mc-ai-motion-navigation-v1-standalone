"""Ordinary request rejection evidence and navigation continuation (T231b)."""
from dataclasses import fields, replace
import json
import math
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from mc2p.contracts.action_receipt import (
    ClientBehaviorReceiptV3, ClientBehaviorReceiptV5, ClientInputApplicationV1,
    ClientTimingEventV1, ClientTimingStatusV1, behavior_receipt_from_mapping,
)
from mc2p.contracts.action_v1 import (
    ActionSnapshotV1, AttackEntityV1, LookV1, MovementV1, SafeDefaultV1,
)
from mc2p.contracts.common import ContractViolation
from mc2p.runtime import transport_lifecycle as subject
from mc2p.skills.navigation_session_driver import (
    RuntimeNavigationDriverState, remote_rejection_can_continue,
)
from tests.motion_nav.test_d127_transport_lifecycle import (
    _OrdinaryTransportCase, _action, _receipt,
)
from tests.motion_nav import test_exploration_fabric_runtime as fabric_tests


def rejected_receipt(*, version=5):
    # 5dac8ac9: request 401 missed its deadline; only request 400 was sampled.
    sample = dict(schema_version="mc2p.input-application.v1", movement_tick_id=427,
                  episode_id="ep", request_sequence_id=400, sampled_at_jvm_ns=1,
                  state="expired", forward=0., strafe=0., jump=False,
                  sneak=False, sprint=False)
    receipt = replace(_receipt(events=()),
                   input_applications=(ClientInputApplicationV1.from_mapping(sample),),
                   request_sequence_id=401, reason="deadline_exceeded",
                   input_samples=427, oldest_retained_input_tick=427)
    if version == 4:
        return receipt
    return ClientBehaviorReceiptV5(**{
        field.name: ("mc2p.client_action_receipt.v5" if field.name == "schema_version"
                     else getattr(receipt, field.name)) for field in fields(receipt)})


def ordinary_action():
    return ActionSnapshotV1("ep", 401, 7, 2_000_000_000,
                            movement=MovementV1(forward=1), valid_for_ticks=1)


class UnwindowedProofTests(unittest.TestCase):
    def test_recorded_5dac8ac9_request_401_proves_not_applied(self):
        fixture = json.loads((Path(__file__).parent / "fixtures/t231b-5dac8ac9-rejection.json")
                             .read_text(encoding="utf-8"))
        raw = fixture["action"]
        action = ActionSnapshotV1(raw["episode_id"], raw["request_sequence_id"],
            raw["observation_sequence_id"], raw["deadline_monotonic_ns"],
            movement=MovementV1(**raw["movement"]), look=LookV1(**raw["look"]),
            valid_for_ticks=raw["valid_for_ticks"])
        receipt = behavior_receipt_from_mapping(fixture["receipt"])
        self.assertIsNone(raw["first_effect_window"])
        self.assertIsNone(raw["safe_default"])
        fact = subject.prove_unwindowed_remote_rejected_before_sampling(action, receipt)
        self.assertEqual((fact.request_sequence_id, fact.generation_id), (401, 402))
        self.assertEqual((fact.earliest_effect_tick, fact.latest_effect_tick,
                          fact.causal_movement_tick), (420, 420, 420))

    def test_old_expired_sample_and_empty_timing_batch_prove_rejection(self):
        for version in (4, 5):
            with self.subTest(version=version):
                receipt = rejected_receipt(version=version)
                fact = subject.prove_unwindowed_remote_rejected_before_sampling(
                    ordinary_action(), receipt)
                self.assertIs(fact.kind, subject.TransportLifecycleKind.REMOTE_REJECTED_BEFORE_SAMPLING)
                self.assertEqual((fact.episode_id, fact.request_sequence_id, fact.generation_id),
                                 ("ep", 401, 8))
                self.assertEqual((fact.earliest_effect_tick, fact.latest_effect_tick,
                                  fact.causal_movement_tick), (427, 427, 427))
                self.assertEqual(fact.input_applications, 0)
                self.assertTrue(fact.channel_healthy)

    def test_reason_text_does_not_select_the_proof(self):
        fact = subject.prove_unwindowed_remote_rejected_before_sampling(
            ordinary_action(), replace(rejected_receipt(), reason="screen_conflict"))
        self.assertEqual(fact.reason, "screen_conflict")

    def test_incomplete_or_applied_receipts_do_not_prove_rejection(self):
        receipt = rejected_receipt()
        for bad in (
            replace(receipt, status="operation_rejected"),
            replace(receipt, status="executed"),
            replace(receipt, episode_id="other"),
            replace(receipt, request_sequence_id=402),
            replace(receipt, generation_id=9),
            replace(receipt, input_applications=(replace(
                receipt.input_applications[0], request_sequence_id=401),)),
            ClientBehaviorReceiptV3(**{
                name: ("mc2p.client_action_receipt.v3" if name == "schema_version"
                       else getattr(receipt, name))
                for name in ClientBehaviorReceiptV3.__dataclass_fields__}),
        ):
            with self.subTest(receipt=bad), self.assertRaises(ContractViolation):
                subject.prove_unwindowed_remote_rejected_before_sampling(ordinary_action(), bad)

    def test_applied_timing_evidence_blocks_proof_even_without_samples(self):
        for status in (ClientTimingStatusV1.WINDOW_APPLIED,
                       ClientTimingStatusV1.FALLBACK_ARMED,
                       ClientTimingStatusV1.DEFAULT_ACTIVE,
                       ClientTimingStatusV1.DEFAULT_EXHAUSTED):
            with self.subTest(status=status), self.assertRaises(ContractViolation):
                subject.prove_unwindowed_remote_rejected_before_sampling(
                    ordinary_action(), replace(rejected_receipt(), timing_events=(
                        ClientTimingEventV1(status, 427, "ep", 401),)))

    def test_effects_of_an_old_request_do_not_block_the_proof(self):
        fact = subject.prove_unwindowed_remote_rejected_before_sampling(
            ordinary_action(), replace(rejected_receipt(), timing_events=(
                ClientTimingEventV1(ClientTimingStatusV1.WINDOW_APPLIED, 427, "ep", 400),)))
        self.assertEqual(fact.input_applications, 0)

    def test_unwindowed_proof_rejects_a_windowed_action(self):
        from mc2p.contracts.action_v1 import MovementTickWindowV1
        with self.assertRaises(ContractViolation):
            subject.prove_unwindowed_remote_rejected_before_sampling(
                replace(ordinary_action(), first_effect_window=MovementTickWindowV1(427, 427)),
                rejected_receipt())

    def test_attack_with_look_and_zero_samples_does_not_prove_not_applied(self):
        action = replace(ordinary_action(), look=LookV1(yaw_delta_degrees=30.),
                         operation=AttackEntityV1("target-1"))
        for version in (4, 5):
            with self.subTest(version=version), self.assertRaises(ContractViolation):
                subject.prove_unwindowed_remote_rejected_before_sampling(
                    action, replace(rejected_receipt(version=version), input_applications=()))

    def test_rejected_cancel_does_not_prove_not_applied(self):
        action = replace(ordinary_action(), movement=MovementV1(), cancel_request_sequence_id=400)
        with self.assertRaises(ContractViolation):
            subject.prove_unwindowed_remote_rejected_before_sampling(action, rejected_receipt())

    def test_rejected_movement_with_uninstalled_or_revoked_default_can_be_proven(self):
        action = replace(ordinary_action(), safe_default=SafeDefaultV1(
            428, MovementV1(sneak=True), 2, 100_000_000))
        fact = subject.prove_unwindowed_remote_rejected_before_sampling(action, rejected_receipt())
        self.assertIs(fact.kind, subject.TransportLifecycleKind.REMOTE_REJECTED_BEFORE_SAMPLING)
        self.assertEqual(fact.input_applications, 0)


class UnwindowedNavigationTests(unittest.TestCase):
    def case(self, *, target_sample=False, previous_dropped=0, dropped=0, request_changes=None,
             apply_rejected_look=False):
        case = _OrdinaryTransportCase(successor_jump=False)
        self.addCleanup(case.close)
        resolve = case.runtime._arbiter.resolve

        def ordinary(*args, **kwargs):
            decision = resolve(*args, **kwargs)
            action = replace(decision.action, first_effect_window=None,
                             safe_default=None, valid_for_ticks=1)
            if action.request_sequence_id == 26 and request_changes:
                action = replace(action, **request_changes)
            return replace(decision, action=action)

        case.runtime._arbiter.resolve = ordinary
        step = case.backend.step

        def reject(action, deadline, *, observation_request=None):
            if action.request_sequence_id != 26:
                result = step(action, deadline, observation_request=observation_request)
                return replace(result, receipt=replace(result.receipt,
                               dropped_input_samples=previous_dropped))
            case.backend.actions.append(action)
            case.backend.sequence += 1
            case.backend.clock[0] += 400_000_000
            if apply_rejected_look:
                case.backend.state = replace(case.backend.state, yaw_radians=(
                    case.backend.state.yaw_radians + math.radians(action.look.yaw_delta_degrees)))
            _, _, state = case.backend._sample_timed_command(None)
            result = case.backend._step_response(action, observation_request, state,
                                                 status="rejected", reason="deadline_exceeded")
            samples = tuple(replace(sample, request_sequence_id=26) if target_sample else sample
                            for sample in result.receipt.input_applications)
            case.rejected_receipt = replace(result.receipt, input_applications=samples,
                                            dropped_input_samples=dropped)
            return replace(result, receipt=case.rejected_receipt)

        case.backend.step = reject
        return case

    def rejection(self, case):
        for _ in range(30):
            result = case.tick()
            if result.decision.action.request_sequence_id == 26:
                return result
        self.fail("rejection fixture was not dispatched")

    def test_deadline_rejection_with_only_old_samples_continues_to_original_goal(self):
        case = self.case()
        result = self.rejection(case)
        self.assertIsNone(result.decision.action.first_effect_window)
        self.assertEqual(result.backend_result.receipt.timing_events, ())
        self.assertTrue(result.backend_result.receipt.input_applications)
        self.assertTrue(all(sample.request_sequence_id == 25 and sample.state == "expired"
                            for sample in result.backend_result.receipt.input_applications))
        self.assertTrue(remote_rejection_can_continue(case.runtime, result))
        record = case.runtime.input_ledger.record(26)
        self.assertEqual(record.status.value, "rejected")
        self.assertEqual(record.applied_ticks, ())
        self.assertEqual(record.resolved_at_tick, result.transport_fact.causal_movement_tick)
        for _ in range(150):
            if case.driver.state is not RuntimeNavigationDriverState.RUNNING:
                break
            case.tick()
        self.assertIs(case.driver.state, RuntimeNavigationDriverState.SUCCESS)
        self.assertLess(abs(case.backend.state.position[2] - 8.5), 1.)
        self.assertEqual(sum(a.request_sequence_id == 26 for a in case.backend.actions), 1)

    def test_target_sample_or_newly_dropped_samples_preserve_unresolved_failure(self):
        for options in (dict(target_sample=True), dict(previous_dropped=14, dropped=20)):
            with self.subTest(options=options):
                case = self.case(**options)
                result = self.rejection(case)
                self.assertIs(result.transport_fact.kind, subject.TransportLifecycleKind.DELIVERY_UNKNOWN)
                self.assertEqual(result.report.phase, "BODY_RESPONSIBILITY_UNRESOLVED")
                self.assertEqual(case.runtime.state.value, "failed")
                self.assertIs(case.driver.state, RuntimeNavigationDriverState.UNRESOLVED)
                self.assertEqual(case.runtime.input_ledger.record(26).status.value, "in_flight")

    def test_historical_drops_do_not_stop_navigation_to_original_goal(self):
        case = self.case(previous_dropped=20, dropped=20)
        result = self.rejection(case)
        self.assertEqual(result.backend_result.receipt.dropped_input_samples, 20)
        self.assertTrue(remote_rejection_can_continue(case.runtime, result))
        self.assertEqual(case.runtime.input_ledger.last_dropped_input_samples, 20)
        self.assertEqual(case.runtime.input_ledger.record(26).applied_ticks, ())
        for _ in range(150):
            if case.driver.state is not RuntimeNavigationDriverState.RUNNING:
                break
            case.tick()
        self.assertIs(case.driver.state, RuntimeNavigationDriverState.SUCCESS)
        self.assertLess(abs(case.backend.state.position[2] - 8.5), 1.)

    def test_runtime_proves_against_previous_counter_before_receipt_backfill(self):
        case = self.case(previous_dropped=14, dropped=20)
        ledger = case.runtime.input_ledger
        prove = subject.prove_unwindowed_remote_rejected_before_sampling
        observe = ledger.observe_receipt
        calls = []

        def proof(action, receipt, **kwargs):
            calls.append(("prove", ledger.last_dropped_input_samples,
                          kwargs["previous_dropped_input_samples"], receipt.dropped_input_samples))
            return prove(action, receipt, **kwargs)

        def receipt_update(receipt, **kwargs):
            if receipt.request_sequence_id == 26:
                calls.append(("observe", ledger.last_dropped_input_samples, receipt.dropped_input_samples))
            return observe(receipt, **kwargs)

        with patch("mc2p.runtime.player_runtime_v1.prove_unwindowed_remote_rejected_before_sampling", proof), \
                patch.object(ledger, "observe_receipt", receipt_update):
            result = self.rejection(case)
        self.assertEqual(calls, [("prove", 14, 14, 20), ("observe", 14, 20)])
        self.assertEqual(ledger.last_dropped_input_samples, 20)
        self.assertIs(result.transport_fact.kind, subject.TransportLifecycleKind.DELIVERY_UNKNOWN)
        self.assertIs(case.driver.state, RuntimeNavigationDriverState.UNRESOLVED)

    def test_look_applied_before_attack_rejection_keeps_unresolved_failure(self):
        case = self.case(request_changes=dict(look=LookV1(yaw_delta_degrees=30.),
                         operation=AttackEntityV1("target-1")), apply_rejected_look=True)
        result = self.rejection(case)
        self.assertAlmostEqual(case.backend.state.yaw_radians, math.radians(30.))
        self.assertFalse(any(sample.request_sequence_id == 26
                             for sample in case.rejected_receipt.input_applications))
        self.assertEqual(case.rejected_receipt.timing_events, ())
        self.assertIs(result.transport_fact.kind, subject.TransportLifecycleKind.DELIVERY_UNKNOWN)
        self.assertEqual(result.report.phase, "BODY_RESPONSIBILITY_UNRESOLVED")
        self.assertEqual(case.runtime.state.value, "failed")
        self.assertIs(case.driver.state, RuntimeNavigationDriverState.UNRESOLVED)
        self.assertEqual(case.runtime.input_ledger.record(26).status.value, "in_flight")

    def test_rejected_movement_with_safe_default_can_continue(self):
        case = self.case(request_changes=dict(safe_default=SafeDefaultV1(
            28, MovementV1(sneak=True), 2, 100_000_000)))
        result = self.rejection(case)
        self.assertTrue(remote_rejection_can_continue(case.runtime, result))
        record = case.runtime.input_ledger.record(26)
        self.assertIsNotNone(record.action.safe_default)
        self.assertEqual(record.status.value, "rejected")
        self.assertEqual(record.applied_ticks, ())
        self.assertEqual(record.default_samples, ())


class CumulativeDroppedProofTests(unittest.TestCase):
    def proof_cases(self):
        for version in (4, 5):
            receipt = _receipt()
            if version == 5:
                receipt = ClientBehaviorReceiptV5(**{
                    field.name: ("mc2p.client_action_receipt.v5" if field.name == "schema_version"
                                 else getattr(receipt, field.name)) for field in fields(receipt)})
            yield subject.prove_remote_rejected_before_sampling, _action(), receipt
            yield (subject.prove_unwindowed_remote_rejected_before_sampling,
                   ordinary_action(), rejected_receipt(version=version))

    def test_equal_historical_drop_count_allows_both_proofs(self):
        for prove, action, receipt in self.proof_cases():
            with self.subTest(function=prove.__name__, version=receipt.schema_version):
                fact = prove(action, replace(receipt, dropped_input_samples=20),
                             previous_dropped_input_samples=20)
                self.assertIs(fact.kind, subject.TransportLifecycleKind.REMOTE_REJECTED_BEFORE_SAMPLING)

    def test_newly_dropped_samples_block_both_proofs(self):
        for prove, action, receipt in self.proof_cases():
            for previous, current in ((0, 1), (14, 20)):
                with self.subTest(function=prove.__name__, version=receipt.schema_version,
                                  previous=previous, current=current), self.assertRaises(ContractViolation):
                    prove(action, replace(receipt, dropped_input_samples=current),
                          previous_dropped_input_samples=previous)

    def test_first_receipt_uses_zero_drop_baseline_for_both_proofs(self):
        for prove, action, receipt in self.proof_cases():
            for kwargs in ({}, {"previous_dropped_input_samples": None}):
                with self.subTest(function=prove.__name__, version=receipt.schema_version,
                                  kwargs=kwargs), self.assertRaises(ContractViolation):
                    prove(action, replace(receipt, dropped_input_samples=20), **kwargs)

    def test_ledger_exposes_read_only_last_receipt_cumulative_drop_count(self):
        from mc2p.motion_nav.online_motion import InputApplicationLedger
        ledger = InputApplicationLedger()
        self.assertIsNone(ledger.last_dropped_input_samples)
        receipt = replace(_receipt(events=()), dropped_input_samples=20)
        ledger.observe_receipt(receipt)
        self.assertEqual(ledger.last_dropped_input_samples, 20)
        ledger.observe_receipt(replace(receipt, generation_id=9, dropped_input_samples=26))
        self.assertEqual(ledger.last_dropped_input_samples, 26)
        with self.assertRaises(AttributeError):
            ledger.last_dropped_input_samples = 0

    def test_windowed_runtime_uses_ledger_cumulative_drop_baseline(self):
        case = _OrdinaryTransportCase(reject_second=True, successor_jump=False)
        self.addCleanup(case.close)
        step = case.backend.step

        def historical_drops(action, deadline, **kwargs):
            result = step(action, deadline, **kwargs)
            return replace(result, receipt=replace(result.receipt, dropped_input_samples=20))

        case.backend.step = historical_drops
        for _ in range(40):
            result = case.tick()
            if result.transport_fact is not None:
                break
        self.assertIsNotNone(result.decision.action.first_effect_window)
        self.assertTrue(remote_rejection_can_continue(case.runtime, result))
        self.assertEqual(case.runtime.input_ledger.last_dropped_input_samples, 20)


class FixtureWithoutMovementTickTests(unittest.TestCase):
    def test_initial_tick_and_fixture_observe_allow_unsampled_body(self):
        from tests.sim.native_vision import NativeVisionBackend
        observe = NativeVisionBackend.observation
        observations = []

        def before_sampling(backend, **kwargs):
            snapshot = observe(backend, **kwargs)
            # Reset and two fixture exchanges precede player input sampling.
            if len(observations) < 3:
                snapshot = replace(snapshot, self_state=replace(snapshot.self_state,
                    value=replace(snapshot.self_state.value, movement_tick_id=None,
                                  hurt_animation_ticks=None)))
            observations.append(snapshot.self_state.value.movement_tick_id)
            return snapshot

        with tempfile.TemporaryDirectory() as directory, \
                patch.object(NativeVisionBackend, "observation", before_sampling):
            (summary, _, _), _, _ = fabric_tests.ExplorationSmoke().run_scene(directory, name="corner")
            trial = summary["trials"][0]
            self.assertEqual(trial["outcome"], "arrived", trial.get("exception"))
            self.assertTrue(trial["released"])
            self.assertTrue((Path(directory) / "exploration-summary.json").is_file())
        self.assertEqual(observations[:3], [None, None, None])
        self.assertTrue(any(tick is not None for tick in observations[3:]))


if __name__ == "__main__":
    unittest.main()
