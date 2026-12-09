"""Recovery monitor checks use typed state and control ticks."""
from __future__ import annotations

import unittest

from mc2p.motion_nav.motion_candidate import VerifiedMotionExecutorState
from tests.sim.async_monitor import (
    AsyncInvariantMonitor,
    RecoveryActivity,
)


class D117PreparedLivenessMonitorTests(unittest.TestCase):

    def test_recovery_exceeding_tick_limit_is_reported(self) -> None:
        monitor = AsyncInvariantMonitor()
        for tick in range(30, 35):
            monitor.check_recovery_liveness(RecoveryActivity(
                movement_tick=tick,
                controller_state=VerifiedMotionExecutorState.RECOVERING,
            ), recovery_limit_ticks=3)

        self.assertIn(
            ("I23", "prepared recovery exceeded 3 control ticks"),
            monitor.violations,
        )

    def test_clearing_typed_state_resets_each_wait(self) -> None:
        monitor = AsyncInvariantMonitor()
        monitor.check_recovery_liveness(RecoveryActivity(
            movement_tick=20,
            controller_state=None,
        ), recovery_limit_ticks=1)
        monitor.check_recovery_liveness(RecoveryActivity(
            movement_tick=21,
            controller_state=VerifiedMotionExecutorState.RUNNING,
        ), recovery_limit_ticks=1)
        monitor.check_recovery_liveness(RecoveryActivity(
            movement_tick=22,
            controller_state=VerifiedMotionExecutorState.RECOVERING,
        ), recovery_limit_ticks=1)
        monitor.check_recovery_liveness(RecoveryActivity(
            movement_tick=23,
            controller_state=VerifiedMotionExecutorState.RUNNING,
        ), recovery_limit_ticks=1)

        self.assertEqual(monitor.violations, [])

    def test_activity_rejects_reason_strings_and_untyped_controller_state(self) -> None:
        with self.assertRaises(ValueError):
            RecoveryActivity(
                movement_tick=1,
                controller_state="recovering",  # type: ignore[arg-type]
            )


if __name__ == "__main__":
    unittest.main()
