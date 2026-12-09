"""T381: target_miss / target_out_of_reach return to pursuit instead of gate-rejecting."""
from __future__ import annotations

from copy import deepcopy
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from mc2p.contracts.behavior import BehaviorProfileV0
from mc2p.contracts.reset import ResetRequestV0
from mc2p.runtime.player_runtime_v1 import PlayerRuntimeV1
from mc2p.runtime.segmented_trace import SegmentedTraceWriter, iter_segmented_jsonl
from mc2p.skills.attack_evidence import (
    AttackAttemptKeyV1,
    AttackAttemptOutcome,
    AttackAttemptPhase,
    AttackAttemptReportV1,
    AttackEvidenceGrade,
    AttackRetryLedgerV1,
    AttackTaskOutcome,
    advance_attack_retry,
)
from mc2p.skills.attack_evidence_replay import replay_attack_attempt
from mc2p.skills.fixed_melee import CombatTargetV1
from mc2p.skills.melee_strike_driver import MeleeStrikeDriver, MeleeStrikeOutcome
from tests.melee_backend_fixtures import MeleeBackend, TRACK
from tests.moving_melee_session_fixtures import (
    TERMINAL_RELEASE_MAX_FRAMES,
    physical_melee_case,
)
from tests.sim.runtime_faults import TRACK as PHYSICAL_TRACK
from tests.test_player_runtime import _RecordingTrace


def _attempt(
    outcome: AttackAttemptOutcome,
    *,
    sequence: int = 1,
    evidence: AttackEvidenceGrade = AttackEvidenceGrade.NONE,
) -> AttackAttemptReportV1:
    key = AttackAttemptKeyV1(
        "episode-1", "combat-task", "combat-goal", 1, TRACK, sequence,
    )
    not_dispatched = outcome in {
        AttackAttemptOutcome.DEFERRED_BY_ARBITRATION,
        AttackAttemptOutcome.GATE_REJECTED,
        AttackAttemptOutcome.TARGET_LEFT_REACH,
        AttackAttemptOutcome.INPUT_FAILED,
    }
    return AttackAttemptReportV1(
        key,
        AttackAttemptPhase.TERMINAL,
        outcome,
        evidence,
        intent_id="combat/1",
        action_request_sequence_id=(
            None if outcome is AttackAttemptOutcome.DEFERRED_BY_ARBITRATION else 4
        ),
        attack_observation_sequence_id=None if not_dispatched else 3,
        attack_world_tick=None if not_dispatched else 100,
        pre_attack_damage_event_sequence=None if not_dispatched else 0,
        confirmation_deadline_ns=None if not_dispatched else 1_000_000_000,
        receipt_status={
            AttackAttemptOutcome.DEFERRED_BY_ARBITRATION: None,
            AttackAttemptOutcome.GATE_REJECTED: "operation_rejected",
            AttackAttemptOutcome.TARGET_LEFT_REACH: "operation_rejected",
            AttackAttemptOutcome.INPUT_FAILED: "rejected",
        }.get(outcome, "pending_confirmation"),
        latest_observation_sequence_id=5,
        source_damage_event_sequence_id=(
            7 if evidence is AttackEvidenceGrade.SOURCE_CONFIRMED else None
        ),
        source_damage_type=(
            "minecraft:player_attack"
            if evidence is AttackEvidenceGrade.SOURCE_CONFIRMED
            else None
        ),
    )


class TargetLeftReachLedgerTests(unittest.TestCase):
    def test_two_target_left_reach_do_not_trigger_gate_exhaustion(self):
        ledger = AttackRetryLedgerV1()
        for seq in (1, 2):
            ledger, task_outcome = advance_attack_retry(
                ledger, _attempt(AttackAttemptOutcome.TARGET_LEFT_REACH, sequence=seq),
            )
            self.assertIsNone(task_outcome)
        self.assertEqual(ledger.gate_rejections_total, 0)
        self.assertEqual(ledger.consecutive_gate_rejections, 0)
        self.assertEqual(ledger.failures_since_confirmed_hit, 2)

    def test_target_left_reach_neither_increments_nor_clears_gate_streak(self):
        ledger = AttackRetryLedgerV1()
        ledger, first = advance_attack_retry(
            ledger, _attempt(AttackAttemptOutcome.GATE_REJECTED, sequence=1),
        )
        self.assertIsNone(first)
        self.assertEqual(ledger.consecutive_gate_rejections, 1)

        ledger, middle = advance_attack_retry(
            ledger, _attempt(AttackAttemptOutcome.TARGET_LEFT_REACH, sequence=2),
        )
        self.assertIsNone(middle)
        self.assertEqual(ledger.gate_rejections_total, 1)
        self.assertEqual(ledger.consecutive_gate_rejections, 1)
        self.assertEqual(ledger.failures_since_confirmed_hit, 2)

        ledger, third = advance_attack_retry(
            ledger, _attempt(AttackAttemptOutcome.GATE_REJECTED, sequence=3),
        )
        self.assertIs(third, AttackTaskOutcome.GATE_RETRY_EXHAUSTED)
        self.assertEqual(ledger.gate_rejections_total, 2)
        self.assertEqual(ledger.consecutive_gate_rejections, 2)
        self.assertEqual(ledger.failures_since_confirmed_hit, 3)

    def test_six_target_left_reach_trigger_no_progress_exhaustion(self):
        ledger = AttackRetryLedgerV1()
        task_outcome = None
        for seq in range(1, 7):
            ledger, task_outcome = advance_attack_retry(
                ledger, _attempt(AttackAttemptOutcome.TARGET_LEFT_REACH, sequence=seq),
            )
            if seq < 6:
                self.assertIsNone(task_outcome)
        self.assertIs(task_outcome, AttackTaskOutcome.NO_PROGRESS_RETRY_EXHAUSTED)
        self.assertEqual(ledger.failures_since_confirmed_hit, 6)
        self.assertEqual(ledger.gate_rejections_total, 0)
        self.assertEqual(ledger.consecutive_gate_rejections, 0)

    def test_two_wrong_entity_gate_rejections_still_exhaust_gate_budget(self):
        ledger = AttackRetryLedgerV1()
        ledger, first = advance_attack_retry(
            ledger, _attempt(AttackAttemptOutcome.GATE_REJECTED, sequence=1),
        )
        self.assertIsNone(first)
        ledger, second = advance_attack_retry(
            ledger, _attempt(AttackAttemptOutcome.GATE_REJECTED, sequence=2),
        )
        self.assertIs(second, AttackTaskOutcome.GATE_RETRY_EXHAUSTED)
        self.assertEqual(ledger.gate_rejections_total, 2)
        self.assertEqual(ledger.consecutive_gate_rejections, 2)

    def test_confirmed_hit_resets_no_progress_and_gate_streaks(self):
        ledger = AttackRetryLedgerV1()
        for seq in range(1, 5):
            ledger, task_outcome = advance_attack_retry(
                ledger, _attempt(AttackAttemptOutcome.TARGET_LEFT_REACH, sequence=seq),
            )
            self.assertIsNone(task_outcome)
        ledger, task_outcome = advance_attack_retry(
            ledger, _attempt(AttackAttemptOutcome.GATE_REJECTED, sequence=5),
        )
        self.assertIsNone(task_outcome)
        self.assertEqual(ledger.failures_since_confirmed_hit, 5)
        self.assertEqual(ledger.consecutive_gate_rejections, 1)

        ledger, task_outcome = advance_attack_retry(
            ledger,
            _attempt(
                AttackAttemptOutcome.COMMAND_CORRELATED_HIT,
                sequence=6,
                evidence=AttackEvidenceGrade.COMMAND_CORRELATED,
            ),
        )
        self.assertIsNone(task_outcome)
        self.assertEqual(ledger.confirmed_hits_total, 1)
        self.assertEqual(ledger.failures_since_confirmed_hit, 0)
        self.assertEqual(ledger.consecutive_gate_rejections, 0)

        for seq in range(7, 12):
            ledger, task_outcome = advance_attack_retry(
                ledger, _attempt(AttackAttemptOutcome.TARGET_LEFT_REACH, sequence=seq),
            )
            self.assertIsNone(task_outcome)
        self.assertEqual(ledger.failures_since_confirmed_hit, 5)


class TargetLeftReachStrikeDriverTests(unittest.TestCase):
    def _run_rejection(self, reject_reason: str, *, trace_dir: Path | None = None):
        clock = [100_000_000]
        backend = MeleeBackend(clock)
        backend.operation_reject_reason = reject_reason
        trace = (
            _RecordingTrace()
            if trace_dir is None
            else SegmentedTraceWriter(trace_dir)
        )
        runtime = PlayerRuntimeV1(backend, trace, lambda: clock[0])
        self.addCleanup(runtime.close)
        self.assertTrue(
            runtime.reset(
                ResetRequestV0("reset", "episode-1", "test", 1, 2_000_000_000)
            ).succeeded
        )
        driver = MeleeStrikeDriver(runtime, clock_ns=lambda: clock[0])
        target = CombatTargetV1("combat-task", "combat-goal", 1, "episode-1", TRACK)
        driver.start(target, clock[0])
        profile = BehaviorProfileV0()
        for _ in range(12):
            if (
                driver.report.terminal
                or driver.report.outcome is MeleeStrikeOutcome.NEEDS_APPROACH
            ):
                break
            driver.tick(profile, clock[0] + 2_000_000_000)
        return runtime, driver

    def test_target_miss_returns_needs_approach_and_records_target_left_reach(self):
        for reject_reason in ("target_miss", "target_out_of_reach"):
            with self.subTest(reject_reason=reject_reason):
                with TemporaryDirectory() as tmp:
                    trace_dir = Path(tmp) / "trace"
                    runtime, driver = self._run_rejection(
                        reject_reason, trace_dir=trace_dir,
                    )
                    report = driver.report
                    attempt = driver.attempt_report
                    self.assertEqual(report.outcome, MeleeStrikeOutcome.NEEDS_APPROACH)
                    self.assertEqual(report.state, "needs_approach")
                    self.assertEqual(report.reason, "client_rejected/" + reject_reason)
                    self.assertFalse(report.terminal)
                    self.assertEqual(report.attack_submissions, 1)
                    self.assertIs(attempt.phase, AttackAttemptPhase.TERMINAL)
                    self.assertIs(attempt.outcome, AttackAttemptOutcome.TARGET_LEFT_REACH)
                    self.assertEqual(attempt.receipt_status, "operation_rejected")
                    self.assertEqual(runtime.state.value, "ready")
                    self.assertEqual(runtime.ordered_source_stats["active_sources"], 0)
                    runtime.close()

                    rows = list(iter_segmented_jsonl(trace_dir))
                    tampered = deepcopy(rows)
                    event = next(
                        row for row in tampered if row["record_type"] == "attack_attempt"
                    )
                    event["payload"]["attempt"]["outcome"] = "gate_rejected"
                    replayed = replay_attack_attempt(tampered, attempt.key)
                    self.assertIs(replayed.outcome, AttackAttemptOutcome.TARGET_LEFT_REACH)
                    self.assertEqual(replayed.receipt_status, "operation_rejected")

    def test_wrong_entity_target_remains_gate_rejected(self):
        with TemporaryDirectory() as tmp:
            trace_dir = Path(tmp) / "trace"
            runtime, driver = self._run_rejection(
                "wrong_entity_target", trace_dir=trace_dir,
            )
            report = driver.report
            attempt = driver.attempt_report
            self.assertEqual(
                report.outcome, MeleeStrikeOutcome.RETRYABLE_OPERATION_REJECTION,
            )
            self.assertEqual(report.state, "operation_rejected")
            self.assertEqual(report.reason, "client_rejected/wrong_entity_target")
            self.assertTrue(report.terminal)
            self.assertIs(attempt.outcome, AttackAttemptOutcome.GATE_REJECTED)
            self.assertEqual(runtime.state.value, "ready")
            runtime.close()

            rows = list(iter_segmented_jsonl(trace_dir))
            replayed = replay_attack_attempt(rows, attempt.key)
            self.assertIs(replayed.outcome, AttackAttemptOutcome.GATE_REJECTED)


class TargetLeftReachMovingMeleeTests(unittest.TestCase):
    def _build_driver(self, *, distance: float = 2.5):
        case = physical_melee_case(self, distance=distance)
        target = CombatTargetV1(
            "gauge-task", "gauge-goal", 1, case.backend.episode, PHYSICAL_TRACK,
        )
        return case, target, BehaviorProfileV0()

    @staticmethod
    def _tick(case, profile):
        return case.driver.tick(profile, case.clock[0] + 2_000_000_000)

    def test_two_target_miss_return_to_pursuit_then_hit_succeeds(self):
        case, target, profile = self._build_driver()
        case.driver.start(target, case.clock[0])
        case.backend.operation_reject_reason = "target_miss"

        seen_reasons: list[tuple[str, str]] = []
        for _ in range(80):
            self._tick(case, profile)
            seen_reasons.append((case.driver.report.state, case.driver.report.reason))
            if case.driver.report.attack_retry.failures_since_confirmed_hit >= 2:
                break

        self.assertFalse(case.driver.report.terminal, case.driver.report)
        self.assertIsNone(case.driver.report.task_outcome)
        self.assertEqual(case.driver.report.attack_retry.failures_since_confirmed_hit, 2)
        self.assertEqual(case.driver.report.attack_retry.gate_rejections_total, 0)
        self.assertEqual(case.driver.report.attack_retry.consecutive_gate_rejections, 0)
        self.assertIn(("pursuing", "target_left_attack_distance"), seen_reasons)
        self.assertFalse(
            any(reason == "attack_operation_rejected_retryable" for _, reason in seen_reasons),
            seen_reasons,
        )

        # Target stops escaping; subsequent strike confirms hit and resets counter.
        case.backend.operation_reject_reason = None
        for _ in range(80):
            if case.driver.report.confirmed_hits >= 1 or case.driver.report.terminal:
                break
            self._tick(case, profile)

        self.assertGreaterEqual(case.driver.report.confirmed_hits, 1)
        self.assertEqual(case.driver.report.attack_retry.failures_since_confirmed_hit, 0)

    def test_six_target_miss_exhaust_no_progress_limit(self):
        case, target, profile = self._build_driver()
        case.driver.start(target, case.clock[0])
        case.backend.operation_reject_reason = "target_miss"

        for _ in range(200 + TERMINAL_RELEASE_MAX_FRAMES):
            if case.driver.report.terminal:
                break
            self._tick(case, profile)

        self.assertTrue(case.driver.report.terminal, case.driver.report)
        self.assertEqual(
            (case.driver.report.state, case.driver.report.reason),
            ("needs_task_decision", "attack_progress_exhausted"),
        )
        self.assertIs(
            case.driver.report.task_outcome,
            AttackTaskOutcome.NO_PROGRESS_RETRY_EXHAUSTED,
        )
        self.assertEqual(case.driver.report.attack_retry.failures_since_confirmed_hit, 6)
        self.assertEqual(case.driver.report.attack_retry.gate_rejections_total, 0)
        self.assertEqual(case.runtime.ordered_source_stats["active_sources"], 0)

    def test_two_wrong_entity_target_still_fail_with_gate_retry_exhausted(self):
        case, target, profile = self._build_driver()
        case.driver.start(target, case.clock[0])
        case.backend.operation_reject_reason = "wrong_entity_target"

        for _ in range(80 + TERMINAL_RELEASE_MAX_FRAMES):
            if case.driver.report.terminal:
                break
            self._tick(case, profile)

        self.assertTrue(case.driver.report.terminal, case.driver.report)
        self.assertEqual(
            (case.driver.report.state, case.driver.report.reason),
            ("needs_task_decision", "attack_operation_rejected"),
        )
        self.assertIs(
            case.driver.report.task_outcome,
            AttackTaskOutcome.GATE_RETRY_EXHAUSTED,
        )
        self.assertEqual(case.driver.report.attack_retry.gate_rejections_total, 2)


if __name__ == "__main__":
    unittest.main()
