"""Replay and contract tests for D174 recovery clock with delayed second hit (T387)."""
from __future__ import annotations

from dataclasses import replace
import unittest

from mc2p.contracts.behavior import BehaviorProfileV0
from mc2p.contracts.common import ContractViolation, FieldValueV0
from mc2p.contracts.observation import Vec3V0
from mc2p.contracts.reset import ResetRequestV0
from mc2p.motion_nav.external_motion import (
    DamageKnockbackDetector,
    ExternalMotionEventV1,
    ExternalMotionSource,
    MotionResidualResult,
    MotionResidualStatus,
)
from mc2p.motion_nav.external_motion_recovery import (
    ExternalMotionRecoveryConfig,
    ExternalMotionRecoveryController,
    RecoveryDirective,
)
from mc2p.runtime.player_runtime_v1 import PlayerRuntimeV1
from mc2p.skills.external_motion_recovery_driver import ExternalMotionRecoveryDriver
from tests.follow_backend_fixture import FollowBackend
from tests.follow_v3_fixtures import follow_snapshot, observed_block
from tests.motion_nav.test_motion_residual import state as physics_state
from tests.observation_v3_fixtures import valid_snapshot_v3
from tests.test_player_runtime import _RecordingTrace


# Exact t93..t105 kinematics extracted from Fabric crash trace
# 20261203T102815Z-eb1d8d/melee_pair_front-r1 (seq, tick, pos, vel, ground, health).
_CRASH_TRACE_FRAMES = (
    (74, 93, (0.3957, 100.0, 5.0607), (0.06783, -0.0784, 0.08324), True, 20.0),
    (75, 94, (0.5254, 100.0, 5.2200), (0.07083, -0.0784, 0.08693), True, 17.0),
    (76, 95, (0.6455, 100.2751, 5.0376), (0.06559, 0.19122, -0.09958), False, 17.0),
    (77, 96, (0.7111, 100.4663, 4.9380), (0.05969, 0.10900, -0.09061), False, 17.0),
    (78, 97, (0.7708, 100.5753, 4.8474), (0.05431, 0.02842, -0.08246), False, 17.0),
    (79, 98, (0.8251, 100.6037, 4.7649), (0.04943, -0.05055, -0.07504), False, 17.0),
    (80, 99, (0.8745, 100.5532, 4.6899), (0.04498, -0.12794, -0.06828), False, 17.0),
    (81, 100, (0.9195, 100.4252, 4.6216), (0.04093, -0.20378, -0.06214), False, 17.0),
    (82, 101, (0.9604, 100.2214, 4.5595), (0.03725, -0.27810, -0.05655), False, 17.0),
    (83, 102, (0.9977, 100.0, 4.5029), (0.03389, -0.0784, -0.05146), True, 17.0),
    (84, 103, (1.0316, 100.0, 4.4515), (0.01851, -0.0784, -0.02810), True, 17.83),
    (85, 104, (1.0501, 100.0, 4.4234), (0.01010, -0.0784, -0.01534), True, 14.83),
    (86, 105, (1.1765, 100.2751, 4.2342), (0.06900, 0.19122, -0.10326), False, 14.83),
)


def _snap(
    *,
    seq: int,
    tick: int,
    pos: tuple[float, float, float] = (0.5, 100.0, 5.0),
    vel: tuple[float, float, float] = (0.0, -0.0784, 0.0),
    ground: bool = True,
    health: float = 20.0,
    hurt: int = 0,
    episode: str = "crash-replay",
):
    base = valid_snapshot_v3(sequence=seq)
    p = Vec3V0(*pos)
    v = Vec3V0(*vel)
    own = replace(
        base.self_state.value,
        movement_tick_id=tick,
        position=p,
        velocity=v,
        is_on_ground=ground,
        health_points=health,
        hurt_animation_ticks=hurt,
    )
    return replace(
        base,
        episode_id=episode,
        self_state=replace(base.self_state, value=own),
        position=FieldValueV0.valid(p),
        is_on_ground=FieldValueV0.valid(ground),
        health_points=FieldValueV0.valid(health),
    )


def _residual(anchor_tick: int, observed_tick: int, *, deviation: bool) -> MotionResidualResult:
    return MotionResidualResult(
        status=MotionResidualStatus.DEVIATION if deviation else MotionResidualStatus.MATCHED,
        anchor_tick=anchor_tick,
        observed_tick=observed_tick,
        predicted_state=physics_state(),
        position_error_blocks=0.28 if deviation else 0.0,
        velocity_error_blocks_per_tick=0.27 if deviation else 0.0,
        reasons=("velocity_mismatch",) if deviation else ("matched",),
    )


def _event(*, generation: int, tick: int, seq: int, episode: str = "crash-replay") -> ExternalMotionEventV1:
    return ExternalMotionEventV1(
        event_id=f"external/{episode}/{tick}/{generation}",
        generation=generation,
        episode_id=episode,
        observation_sequence_id=seq,
        movement_tick_id=tick,
        source=ExternalMotionSource.DAMAGE_KNOCKBACK,
        health_delta_points=-3.0,
        previous_position=Vec3V0(1.0, 100.0, 4.4),
        position=Vec3V0(1.05, 100.0, 4.42),
        previous_velocity=Vec3V0(0.02, -0.0784, -0.03),
        velocity=Vec3V0(0.01, -0.0784, -0.015),
        was_on_ground=True,
        is_on_ground=True,
    )


class DelayedSecondHitRecoveryClockTests(unittest.TestCase):
    def test_crash_trace_delayed_second_hit_replays_without_crash_or_clock_rewind(self):
        detector = DamageKnockbackDetector()
        controller = ExternalMotionRecoveryController()

        snaps = []
        prev_health = None
        hurt = 0
        for seq, tick, pos, vel, ground, health in _CRASH_TRACE_FRAMES:
            if prev_health is not None and health < prev_health - 1e-6:
                hurt = 9
            elif hurt > 0:
                hurt -= 1
            prev_health = health
            snaps.append(_snap(seq=seq, tick=tick, pos=pos, vel=vel, ground=ground, health=health, hurt=hurt))

        self.assertEqual(detector.observe(snaps[0], None).reason, "baseline_established")
        active = False
        events_seen: list[ExternalMotionEventV1] = []
        last_decision = None

        for idx in range(1, len(snaps)):
            prev_own = snaps[idx - 1].self_state.value
            cur_own = snaps[idx].self_state.value
            deviation = prev_own.is_on_ground and not cur_own.is_on_ground and cur_own.velocity.y > 0.15
            det = detector.observe(
                snaps[idx],
                _residual(prev_own.movement_tick_id, cur_own.movement_tick_id, deviation=deviation),
            )
            if det.event is not None:
                events_seen.append(det.event)
                if not active:
                    controller.start(det.event)
                    active = True
                else:
                    # Generation 2 carries original damage tick 104 while controller body clock is 105.
                    self.assertEqual(det.event.generation, 2)
                    self.assertEqual(det.event.movement_tick_id, 104)
                    self.assertTrue(controller.observe_event(det.event))
                    # Same generation must be processed exactly once.
                    self.assertFalse(controller.observe_event(det.event))
            if active:
                last_decision = controller.decide(snaps[idx])
                if idx + 1 < len(snaps):
                    # Mirrors ExternalMotionRecoveryDriver.tick() calling post = decide(next_obs).
                    controller.decide(snaps[idx + 1])

        self.assertEqual(len(events_seen), 2)
        self.assertEqual(controller.event_count, 2)
        self.assertEqual(controller.active_generation, 2)
        self.assertIsNotNone(last_decision)
        self.assertEqual(last_decision.directive, RecoveryDirective.NEUTRAL_AIR)
        self.assertEqual(last_decision.elapsed_ticks, 11)  # 105 - 94 (budget measured from hit 1)
        self.assertEqual(last_decision.stable_ticks, 0)

        # Body clock must NOT have been rewound to 104.
        with self.assertRaisesRegex(ContractViolation, "movement tick moved backward"):
            controller.decide(_snap(seq=87, tick=104, ground=False))

        # True backward event tick (103 < last event tick 104) must still be rejected.
        with self.assertRaisesRegex(ContractViolation, "event movement tick moved backward"):
            controller.observe_event(_event(generation=3, tick=103, seq=87))

        # Budget must NOT be extended: maximum_recovery_ticks=40 still exhausts at 94 + 41 = 135.
        exhausted = controller.decide(_snap(seq=117, tick=135, ground=False))
        self.assertEqual(exhausted.directive, RecoveryDirective.EXHAUSTED)
        self.assertEqual(exhausted.elapsed_ticks, 41)

    def test_delayed_second_hit_on_ground_restarts_settling_without_extending_budget(self):
        controller = ExternalMotionRecoveryController(
            ExternalMotionRecoveryConfig(maximum_recovery_ticks=40, stable_ticks=2)
        )
        controller.start(_event(generation=1, tick=94, seq=75))
        # Advance body clock to tick 105 with 1 stable tick already accrued.
        d104 = controller.decide(_snap(seq=85, tick=104, vel=(0.05, 0.0, 0.0), ground=True))
        self.assertEqual(d104.stable_ticks, 0)
        d105 = controller.decide(_snap(seq=86, tick=105, vel=(0.01, 0.0, 0.0), ground=True))
        self.assertEqual(d105.stable_ticks, 1)

        # Delayed gen 2 from tick 104 arrives at tick 105: resets settling, keeps clock at 105.
        self.assertTrue(controller.observe_event(_event(generation=2, tick=104, seq=85)))
        same_tick = controller.decide(_snap(seq=86, tick=105, vel=(0.01, 0.0, 0.0), ground=True))
        self.assertEqual(same_tick.stable_ticks, 0)
        self.assertFalse(same_tick.complete)
        self.assertEqual(same_tick.elapsed_ticks, 11)

        # Two fresh stable ticks (106, 107) are required to complete.
        s1 = controller.decide(_snap(seq=87, tick=106, vel=(0.01, 0.0, 0.0), ground=True))
        self.assertEqual(s1.stable_ticks, 1)
        self.assertFalse(s1.complete)
        s2 = controller.decide(_snap(seq=88, tick=107, vel=(0.01, 0.0, 0.0), ground=True))
        self.assertEqual(s2.stable_ticks, 2)
        self.assertTrue(s2.complete)
        self.assertEqual(s2.directive, RecoveryDirective.COMPLETE)
        self.assertEqual(s2.elapsed_ticks, 13)  # 107 - 94

    def test_recovery_driver_survives_delayed_event_and_releases_cleanly(self):
        clock = [100_000_000]

        class _DelayedHitBackend(FollowBackend):
            def __init__(self):
                super().__init__(clock)
                self.frames = (
                    (95, False, 0.07),
                    (104, True, 0.01),
                    (105, False, 0.07),
                    (106, True, 0.01),
                    (107, True, 0.01),
                    (108, True, 0.0),
                )

            def observation(self):
                tick, grounded, speed = self.frames[min(self.sequence, len(self.frames) - 1)]
                blocks = tuple(observed_block((x, 63, z)) for x in range(-2, 3) for z in range(-2, 3))
                return follow_snapshot(
                    sequence=self.sequence,
                    received=self.clock[0],
                    position=(0.5, 64.0, 0.5),
                    entities=[],
                    blocks=blocks,
                    episode="episode-1",
                    self_changes={
                        "movement_tick_id": tick,
                        "hurt_animation_ticks": 0,
                        "is_on_ground": grounded,
                        "velocity": {"x": speed, "y": 0.0, "z": 0.0},
                    },
                )

        backend = _DelayedHitBackend()
        trace = _RecordingTrace()
        runtime = PlayerRuntimeV1(backend, trace, lambda: clock[0])
        try:
            self.assertTrue(runtime.reset(ResetRequestV0("reset", "episode-1", "test", 1, 1_000_000_000)).succeeded)
            driver = ExternalMotionRecoveryDriver(runtime, task_deadline_ns=10_000_000_000, clock_ns=lambda: clock[0])
            profile = BehaviorProfileV0()
            driver.start(_event(generation=1, tick=94, seq=0, episode="episode-1"))
            driver.tick(profile, clock[0] + 3_000_000_000)  # steps 95 -> 104
            clock[0] += 50_000_000
            driver.tick(profile, clock[0] + 3_000_000_000)  # steps 104 -> 105 (body clock now 105)
            # Delayed gen 2 carrying damage tick 104 arrives at body tick 105.
            self.assertTrue(driver.observe_event(_event(generation=2, tick=104, seq=1, episode="episode-1")))
            self.assertFalse(driver.observe_event(_event(generation=2, tick=104, seq=1, episode="episode-1")))
            for _ in range(6):
                clock[0] += 50_000_000
                driver.tick(profile, clock[0] + 3_000_000_000)
                if driver.report.state == "complete":
                    break
            self.assertEqual(driver.report.state, "complete")
            self.assertEqual(driver.report.events, 2)
            self.assertEqual(runtime.ordered_source_stats["active_sources"], 0)
        finally:
            runtime.close()


if __name__ == "__main__":
    unittest.main()
