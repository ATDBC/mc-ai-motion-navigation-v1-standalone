"""Unit tests for D170 GazeArbiter."""
from __future__ import annotations

import unittest

from mc2p.contracts.action import ActionPriorityV0
from mc2p.contracts.action_v1 import ActionIntentV1, LookV1
from mc2p.contracts.intent_source import IntentSourceV1, OrderedIntentV1, ordered_intent_id
from mc2p.contracts.observation import Vec3V0
from mc2p.runtime.player_runtime_v1 import RuntimeStateV1
from mc2p.skills.gaze_arbiter import FAST_STEP_DEGREES, GazeArbiter, GazeKind, sweep_plan
from tests.follow_v3_fixtures import follow_snapshot

NOW = 100_000_000
DEADLINE = NOW + 500_000_000


SCOPE = "0" * 32


def _make_source(episode_id: str, slot: int, generation: int = 1) -> IntentSourceV1:
    return IntentSourceV1(SCOPE, episode_id, slot, generation, f"ordered/{SCOPE}/{slot}/{generation}")


class _MinimalGazeRuntime:
    """Minimal runtime stub exposing only the methods GazeArbiter uses."""

    def __init__(self, observation) -> None:
        self.state = RuntimeStateV1.READY
        self.observation = observation
        self._next_slot = 0
        self.active_sources: dict[str, IntentSourceV1] = {}
        self.registered_sources: list[IntentSourceV1] = []
        self.cancelled_ids: list[str] = []
        self.unregistered_sources: list[IntentSourceV1] = []

    def register_ordered_source(self, label: str) -> IntentSourceV1:
        slot = self._next_slot
        self._next_slot += 1
        source = _make_source(self.observation.episode_id, slot, 1)
        self.active_sources[source.source_id] = source
        self.registered_sources.append(source)
        return source

    def has_ordered_source(self, source: IntentSourceV1) -> bool:
        return source.source_id in self.active_sources

    def cancel_source(self, source_id: str) -> None:
        self.cancelled_ids.append(source_id)

    def unregister_ordered_source(self, source: IntentSourceV1) -> None:
        self.active_sources.pop(source.source_id, None)
        self.unregistered_sources.append(source)


def _aim_envelope(observation) -> OrderedIntentV1:
    source = _make_source(observation.episode_id, 63, 1)
    return OrderedIntentV1(source, 1, ActionIntentV1(
        ordered_intent_id(source, 1), source.source_id,
        observation.episode_id, observation.sequence_id, ActionPriorityV0.TASK,
        NOW, DEADLINE, look=LookV1(4.0, -2.0), valid_for_ticks=1,
    ))


class GazeArbiterTests(unittest.TestCase):
    def _runtime(self, *, yaw: float = 0.0, pitch: float = 30.0) -> _MinimalGazeRuntime:
        snapshot = follow_snapshot(
            sequence=1, received=NOW, position=(0.0, 64.0, 0.0), yaw=yaw, pitch=pitch,
        )
        return _MinimalGazeRuntime(snapshot)

    def test_priority_order_info_aim_target_scan_idle(self):
        runtime = self._runtime(yaw=0.0, pitch=30.0)
        arbiter = GazeArbiter("test-gaze")
        aim_env = _aim_envelope(runtime.observation)
        plan = sweep_plan(0.0, pitch=0.0, step=90.0, turns=4)

        def populate(*, include_aim=False, include_target=False, include_scan=False, include_idle=False):
            arbiter.clear_requests()
            arbiter.stop_scan()
            if include_aim:
                arbiter.want_aim(aim_env)
            if include_target:
                arbiter.want_target(Vec3V0(5.0, 64.0, 5.0), 1.8)
            if include_scan:
                arbiter.want_scan(plan)
            if include_idle:
                arbiter.want_idle(yaw=90.0)

        # 1. All present -> INFO wins
        populate(include_aim=True, include_target=True, include_scan=True, include_idle=True)
        choice = arbiter.choose(runtime, DEADLINE, NOW, info_aim=(5.0, 64.0, 0.0))
        self.assertIs(choice.kind, GazeKind.INFO)

        # 2. Without info_aim -> AIM wins
        populate(include_aim=True, include_target=True, include_scan=True, include_idle=True)
        choice = arbiter.choose(runtime, DEADLINE, NOW)
        self.assertIs(choice.kind, GazeKind.AIM)

        # 3. Without aim -> TARGET wins
        populate(include_target=True, include_scan=True, include_idle=True)
        choice = arbiter.choose(runtime, DEADLINE, NOW)
        self.assertIs(choice.kind, GazeKind.TARGET)

        # 4. Without target -> SCAN wins
        populate(include_scan=True, include_idle=True)
        choice = arbiter.choose(runtime, DEADLINE, NOW)
        self.assertIs(choice.kind, GazeKind.SCAN)

        # 5. Without scan -> IDLE wins (pitch=30 > 15 and yaw diff 90 > 20)
        populate(include_idle=True)
        choice = arbiter.choose(runtime, DEADLINE, NOW)
        self.assertIs(choice.kind, GazeKind.IDLE)

    def test_aim_returns_unowned_required_and_registers_no_source(self):
        runtime = self._runtime()
        arbiter = GazeArbiter("test-gaze")
        aim_env = _aim_envelope(runtime.observation)
        arbiter.want_aim(aim_env)

        choice = arbiter.choose(runtime, DEADLINE, NOW)
        self.assertIs(choice.kind, GazeKind.AIM)
        self.assertIs(choice.envelope, aim_env)
        self.assertFalse(choice.owned)
        self.assertEqual(choice.priority, "required")
        self.assertEqual(runtime.registered_sources, [])
        self.assertIsNone(arbiter.source)

    def test_at_most_one_registered_source_and_release_unregisters(self):
        runtime = self._runtime(yaw=0.0, pitch=30.0)
        arbiter = GazeArbiter("test-gaze")

        # Emit across INFO, TARGET, SCAN, IDLE — must reuse one source
        arbiter.choose(runtime, DEADLINE, NOW, info_aim=(4.0, 65.0, 0.0))
        self.assertEqual(len(runtime.registered_sources), 1)
        first_source = arbiter.source

        arbiter.clear_requests()
        arbiter.want_target(Vec3V0(4.0, 64.0, 4.0))
        arbiter.choose(runtime, DEADLINE, NOW)
        self.assertEqual(len(runtime.registered_sources), 1)
        self.assertIs(arbiter.source, first_source)

        arbiter.clear_requests()
        arbiter.want_scan(sweep_plan(0.0, step=90.0))
        arbiter.choose(runtime, DEADLINE, NOW)
        self.assertEqual(len(runtime.registered_sources), 1)

        arbiter.clear_requests()
        arbiter.stop_scan()
        arbiter.want_idle(yaw=120.0)
        arbiter.choose(runtime, DEADLINE, NOW)
        self.assertEqual(len(runtime.registered_sources), 1)
        self.assertEqual(len(runtime.active_sources), 1)

        released = arbiter.release(runtime)
        self.assertEqual(released, (first_source.source_id,))
        self.assertIsNone(arbiter.source)
        self.assertEqual(runtime.active_sources, {})
        self.assertEqual(runtime.cancelled_ids, [first_source.source_id])
        self.assertEqual(runtime.unregistered_sources, [first_source])

    def test_info_and_scan_step_capped_at_36_degrees(self):
        runtime = self._runtime(yaw=0.0, pitch=0.0)
        arbiter = GazeArbiter("test-gaze")

        # Aim directly behind and far below (> 100 deg yaw, > 60 deg pitch)
        info_choice = arbiter.choose(runtime, DEADLINE, NOW, info_aim=(0.0, 50.0, -10.0))
        self.assertIs(info_choice.kind, GazeKind.INFO)
        info_look = info_choice.envelope.intent.look
        self.assertLessEqual(abs(info_look.yaw_delta_degrees), FAST_STEP_DEGREES)
        self.assertLessEqual(abs(info_look.pitch_delta_degrees), FAST_STEP_DEGREES)
        self.assertEqual(abs(info_look.yaw_delta_degrees), 36.0)
        self.assertEqual(abs(info_look.pitch_delta_degrees), 36.0)

        # Scan waypoint 180 deg away in yaw and 60 deg away in pitch
        arbiter.clear_requests()
        arbiter.want_scan(sweep_plan(0.0, pitch=60.0, step=180.0, turns=1))
        scan_choice = arbiter.choose(runtime, DEADLINE, NOW)
        self.assertIs(scan_choice.kind, GazeKind.SCAN)
        scan_look = scan_choice.envelope.intent.look
        self.assertLessEqual(abs(scan_look.yaw_delta_degrees), FAST_STEP_DEGREES)
        self.assertLessEqual(abs(scan_look.pitch_delta_degrees), FAST_STEP_DEGREES)
        self.assertEqual(abs(scan_look.yaw_delta_degrees), 36.0)
        self.assertEqual(abs(scan_look.pitch_delta_degrees), 36.0)


if __name__ == "__main__":
    unittest.main()
