"""C1-B replay uses actual runtime records, not a post-hoc trial summary."""
from copy import deepcopy
import unittest

from mc2p.contracts.behavior import BehaviorProfileV0
from mc2p.runtime.trace import trace_projection
from mc2p.skills.fixed_melee import CombatTargetV1
from mc2p.skills.attack_evidence import AttackAttemptKeyV1, AttackAttemptOutcome
from mc2p.skills.attack_evidence_replay import replay_attack_attempt
from mc2p.skills.melee_strike_driver import MeleeStrikeOutcome
from mc2p.skills.moving_melee import MovingMeleePhase, decide_moving_melee
from scripts.c1_moving_melee_evidence import _replay_rows
from tests.sim.melee_gauge import build_case
from tests.sim.runtime_faults import TRACK


MAX_APPROACH_AND_STRIKE_FRAMES = 120


def actual_rows():
    case = build_case("still", target_damage_event_source=None)
    try:
        case.driver.start(CombatTargetV1(
            "combat-task", "combat-goal", 1, case.backend.episode, TRACK,
        ), case.clock[0])
        for _ in range(MAX_APPROACH_AND_STRIKE_FRAMES):
            if case.driver.report.confirmed_hits:
                break
            case.driver.tick(BehaviorProfileV0(), case.clock[0] + 2_000_000_000)
        assert case.driver.report.confirmed_hits >= 1
        return [{
            "schema_version": "mc2p.trace-record.v0",
            "record_type": kind,
            "payload": trace_projection(payload),
        } for kind, payload in case.trace.records]
    finally:
        case.close()


def cancelled_after_attack_rows():
    case = build_case("still", target_damage_event_source=None)
    try:
        case.driver.start(CombatTargetV1(
            "combat-task-cancel", "combat-goal-cancel", 1, case.backend.episode, TRACK,
        ), case.clock[0])
        profile = BehaviorProfileV0()
        for _ in range(MAX_APPROACH_AND_STRIKE_FRAMES):
            case.driver.tick(profile, case.clock[0] + 2_000_000_000)
            if case.driver.report.attack_submissions >= 1:
                break
        assert case.driver.report.attack_submissions == 1
        case.driver.cancel(profile, "evidence_cancel_after_attack")
        decision = decide_moving_melee(
            MovingMeleePhase.STRIKING,
            position_source=None,
            within_attack_distance=False,
            target_dead=False,
            strike_outcome=MeleeStrikeOutcome.HIT_CONFIRMED,
        )
        case.driver._record_melee_decision(
            decision, MovingMeleePhase.STRIKING, False,
            MeleeStrikeOutcome.HIT_CONFIRMED,
        )
        return [{
            "schema_version": "mc2p.trace-record.v0",
            "record_type": kind,
            "payload": trace_projection(payload),
        } for kind, payload in case.trace.records]
    finally:
        case.close()


class C1MovingMeleeEvidenceTests(unittest.TestCase):
    def test_actual_frame_decisions_replay(self):
        result = _replay_rows(actual_rows())
        self.assertTrue(result["passed"], result)
        self.assertGreaterEqual(result["replayed_decisions"], 3)
        self.assertFalse(result["simulated_entity_ai"])

    def test_cancelled_engagement_can_replay_a_decision_without_a_position_fact(self):
        rows = cancelled_after_attack_rows()
        result = _replay_rows(rows)
        self.assertTrue(result["passed"], result)
        event = next(row["payload"] for row in rows
                     if row["record_type"] == "attack_attempt")
        key = AttackAttemptKeyV1(
            event["episode_id"], event["task_id"], event["goal_id"],
            event["target_revision"], event["track_id"],
            event["attempt_sequence"],
        )
        self.assertIs(
            replay_attack_attempt(rows, key).outcome,
            AttackAttemptOutcome.COMMAND_CORRELATED_HIT,
        )

    def test_tampered_moving_decision_is_attributed(self):
        rows = deepcopy(actual_rows())
        event = next(row for row in rows
                     if row["record_type"] == "moving_melee_decision")
        event["payload"]["decision"]["reason"] = "tampered"
        result = _replay_rows(rows)
        self.assertEqual(result["earliest_failure_layer"], "moving_decision")

    def test_missing_dispatch_step_is_attributed(self):
        rows = deepcopy(actual_rows())
        dispatch = next(row for row in rows if row["record_type"] == "dispatch")
        dispatch["payload"]["decision"]["action"]["request_sequence_id"] = 999
        result = _replay_rows(rows)
        self.assertEqual(result["earliest_failure_layer"], "arbitration_output")

    def test_decision_with_unknown_observation_is_rejected(self):
        rows = deepcopy(actual_rows())
        for row in rows:
            if row["record_type"] == "moving_melee_decision":
                row["payload"]["observation_sequence_id"] = 999999
        result = _replay_rows(rows)
        self.assertIn(result["earliest_failure_layer"], {"moving_decision", "moving_goal"})

    def test_missing_engagement_chain_is_rejected(self):
        rows = [row for row in actual_rows() if row["record_type"] != "moving_engagement"]
        result = _replay_rows(rows)
        self.assertEqual(result["earliest_failure_layer"], "incomplete_evidence")


if __name__ == "__main__":
    unittest.main()
