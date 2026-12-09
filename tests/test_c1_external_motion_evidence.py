"""C1-C replay reruns the recovery state machine over formal observations."""
from copy import deepcopy
import unittest

from mc2p.contracts.behavior import BehaviorProfileV0
from mc2p.contracts.reset import ResetRequestV0
from mc2p.runtime.player_runtime_v1 import PlayerRuntimeV1
from mc2p.runtime.trace import trace_projection
from mc2p.skills.fixed_melee import CombatTargetV1
from mc2p.skills.moving_melee_driver import MovingMeleeDriver
from scripts.c1_external_motion_evidence import _replay_rows
from tests.sim.c1_melee_jump import build_jump_case
from tests.melee_backend_fixtures import MeleeBackend, TRACK
from tests.navigation_session_fixtures import FakeNavigationSession
from tests.test_player_runtime import _RecordingTrace
from mc2p.motion_nav.navigation_session import NavigationSessionState


class EvidenceNavigationSession(FakeNavigationSession):
    """Record-validation fixture; physical transfer behavior is tested separately."""
    body_transfer_pending = False
    body_transfer_reason = None

    def begin_body_transfer(self, successor_id, reason, *, input_floor):
        self.body_transfer_pending = True
        self.body_transfer_reason = reason
        self.state, self.reason = NavigationSessionState.CANCELLING, reason

    def complete_body_transfer(self, observation, ledger):
        self.body_transfer_pending = False
        self.state = NavigationSessionState.CANCELLED
        return True


def actual_rows():
    clock = [100_000_000]
    backend = MeleeBackend(clock, distance=5.0)
    trace = _RecordingTrace()
    runtime = PlayerRuntimeV1(backend, trace, lambda: clock[0])
    assert runtime.reset(ResetRequestV0(
        "reset", "episode-1", "test", 1, 5_000_000_000,
    )).succeeded
    driver = MovingMeleeDriver(
        runtime, EvidenceNavigationSession(),
        clock_ns=lambda: clock[0],
    )
    driver.start(CombatTargetV1(
        "combat-task", "combat-goal", 1, "episode-1", TRACK,
    ), clock[0])
    backend.own_hurt, backend.own_health = 10, 18.0
    backend.own_ground, backend.own_velocity = False, (.10, .20, 0.0)
    driver.tick(BehaviorProfileV0(), clock[0] + 2_000_000_000)
    backend.own_ground, backend.own_velocity = True, (.02, 0.0, 0.0)
    for _ in range(5):
        if driver.report.external_recoveries_completed:
            break
        driver.tick(BehaviorProfileV0(), clock[0] + 2_000_000_000)
    rows = [{
        "schema_version": "mc2p.trace-record.v0",
        "record_type": kind,
        "payload": trace_projection(payload),
    } for kind, payload in trace.records]
    runtime.close()
    return rows


def physical_rows(*, external_after_continuous=False):
    case = build_jump_case(dict(trial_id="continuous-replay",
        start_position=dict(x=.5, y=64., z=.5),
        target_position=dict(x=.5, y=64., z=12.5)), (
            "fill -12 62 -12 12 63 24 minecraft:stone",
            "fill -12 64 -12 12 72 24 minecraft:air",
        ))

    def tick():
        return case.driver.tick(BehaviorProfileV0(), case.clock[0] + 3_000_000_000)

    def hit(direction=(0., -1., .4)):
        case.backend.perturbations.knockbacks[case.backend.movement_tick + 1] = direction
        case.backend.apply_damage(2.)
        tick()

    try:
        for _ in range(3):
            tick()
        hit()
        for _ in range(12):
            if case.driver.report.continuous_recoveries_completed:
                break
            tick()
        assert case.driver.report.continuous_recoveries_completed == 1, case.driver.report
        if external_after_continuous:
            while case.backend.hurt_animation_ticks:
                tick()
            hit((-2.2, -1., .4))
            for _ in range(40):
                if case.driver.report.external_recoveries_completed:
                    break
                tick()
            assert case.driver.report.external_recoveries_completed == 1, case.driver.report
        return [
            {"record_type": kind, "payload": trace_projection(payload)}
            for kind, payload in case.trace.records
        ]
    finally:
        case.close()


class C1ExternalMotionEvidenceTests(unittest.TestCase):
    def test_actual_recovery_trace_replays(self):
        result = _replay_rows(actual_rows())
        self.assertTrue(result["passed"], result)
        self.assertGreaterEqual(result["replayed_records"], 3)
        self.assertFalse(result["simulated_server_physics"])

    def test_continuous_and_mixed_traces_replay(self):
        for external in (False, True):
            with self.subTest(external=external):
                result = _replay_rows(physical_rows(external_after_continuous=external))
                self.assertTrue(result["passed"], result)
                self.assertEqual(result["continuous_recoveries"], 1)
                self.assertEqual(result["handoffs"], int(external))
                self.assertEqual(result["reanchors"], 1 + int(external))

    def test_continuous_completion_requires_matching_event_and_elapsed_ticks(self):
        rows = physical_rows()
        completed = next(row["payload"] for row in rows
                         if row["record_type"] == "external_motion_recovery"
                         and row["payload"].get("stage") == "continuous_recovery_completed")
        for field, value in (("event_id", "other/event/1"), ("elapsed_ticks", 13)):
            with self.subTest(field=field):
                original = completed[field]
                completed[field] = value
                self.assertEqual(_replay_rows(rows)["reason"], "continuous_end_mismatch")
                completed[field] = original

    def test_continuous_replay_rejects_non_neutral_airborne_input(self):
        rows = physical_rows()
        admission = next(row["payload"] for row in rows
                         if row["record_type"] == "external_motion_recovery"
                         and row["payload"].get("mode") == "flat_airborne_continuous")
        decision = next(row["payload"]["decision"] for row in rows
                        if row["record_type"] == "dispatch"
                        and row["payload"]["decision"]["action"]["observation_sequence_id"]
                            == admission["observation_sequence_id"])
        decision["action"]["movement"]["forward"] = 1
        self.assertEqual(_replay_rows(rows)["reason"], "continuous_airborne_input_not_neutral")

    def test_parallel_owner_is_rejected(self):
        rows = deepcopy(actual_rows())
        event = next(row for row in rows
                     if row["record_type"] == "external_motion_recovery"
                     and row["payload"].get("stage") == "decision")
        event["payload"]["movement_owner_source_ids"].append("second-owner")
        result = _replay_rows(rows)
        self.assertEqual(result["earliest_failure_layer"], "movement_ownership")

    def test_tampered_recovery_decision_is_rejected(self):
        rows = deepcopy(actual_rows())
        event = next(row for row in rows
                     if row["record_type"] == "external_motion_recovery"
                     and row["payload"].get("stage") == "decision")
        event["payload"]["decision"]["reason"] = "tampered"
        result = _replay_rows(rows)
        self.assertEqual(result["earliest_failure_layer"], "stability")

    def test_missing_parent_handoff_is_rejected(self):
        rows = [row for row in actual_rows()
                if not (row["record_type"] == "external_motion_recovery"
                        and row["payload"].get("stage") == "parent_handoff")]
        result = _replay_rows(rows)
        self.assertEqual(result["earliest_failure_layer"], "incomplete_evidence")

    def test_tampered_detected_event_is_rejected(self):
        rows = deepcopy(actual_rows())
        event = next(row for row in rows
                     if row["record_type"] == "external_motion_recovery"
                     and row["payload"].get("stage") == "started")
        event["payload"]["event"]["health_delta_points"] = -19.0
        result = _replay_rows(rows)
        self.assertEqual(result["earliest_failure_layer"], "event_identity")

    def test_missing_recovery_decisions_are_rejected(self):
        rows = [row for row in actual_rows()
                if not (row["record_type"] == "external_motion_recovery"
                        and row["payload"].get("stage") == "decision")]
        result = _replay_rows(rows)
        self.assertEqual(result["earliest_failure_layer"], "incomplete_evidence")

    def test_reanchor_requires_completed_controller_decision(self):
        rows = deepcopy(actual_rows())
        for row in rows:
            if (row["record_type"] == "external_motion_recovery"
                    and row["payload"].get("stage") == "decision"
                    and row["payload"].get("decision", {}).get("complete") is True):
                row["payload"]["decision"]["complete"] = False
                break
        result = _replay_rows(rows)
        self.assertEqual(result["earliest_failure_layer"], "stability")

    def test_logged_generation_cannot_override_detector_generation(self):
        rows = deepcopy(actual_rows())
        for row in rows:
            if row["record_type"] != "external_motion_recovery":
                continue
            payload = row["payload"]
            if payload.get("event") is not None:
                payload["event"]["generation"] = 99
                payload["event"]["event_id"] = payload["event"]["event_id"].rsplit("/", 1)[0] + "/99"
            if payload.get("decision") is not None:
                payload["decision"]["generation"] = 99
            if payload.get("completed_generation") is not None:
                payload["completed_generation"] = 99
        result = _replay_rows(rows)
        self.assertEqual(result["earliest_failure_layer"], "event_identity")


if __name__ == "__main__":
    unittest.main()
