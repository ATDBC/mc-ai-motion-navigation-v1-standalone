"""Main-process movement reference for the current business goal."""
from dataclasses import dataclass
from enum import StrEnum
import math

from mc2p.contracts.common import ContractViolation


# 主导者 2026-11-12 调整：原版走速约 4.317 格/秒，留出速度采样余量。
TRACKING_SPRINT_ENABLE_SPEED = 4.25
TRACKING_SPRINT_DISABLE_SPEED = 4.1
TRACKING_FORWARD_ONLY_SPEED = 4.1


class GoalMotionRefreshStatus(StrEnum):
    APPLIED = 'applied'
    IGNORED_STALE_REVISION = 'ignored_stale_revision'
    EXPIRED = 'expired'


@dataclass(slots=True)
class GoalMotionSprintState:
    """Request-ledger hysteresis shared by successive final-ground controllers."""

    available: bool = False
    change_reason: str | None = None

    def reset(self, reason: str) -> bool:
        changed = self.available
        self.available = False
        self.change_reason = reason
        return changed

    def update(self, *, error: float, speed: float, food_points: int) -> bool:
        previous = self.available
        if food_points < 10:
            self.reset('food_below_10')
        elif not self.available and (error > 1. or speed > TRACKING_SPRINT_ENABLE_SPEED):
            self.available = True
            self.change_reason = 'tracking_error' if error > 1. else 'reference_speed'
        elif self.available and error < .5 and speed < TRACKING_SPRINT_DISABLE_SPEED:
            self.reset('tracking_error_and_speed_low')
        return previous != self.available


@dataclass(frozen=True, slots=True)
class GoalMotion:
    reference_position: tuple[float, float, float]
    velocity_blocks_per_tick: tuple[float, float, float]
    sample_movement_tick: int
    goal_revision: int
    expires_after_ticks: int = 10

    def __post_init__(self):
        for name in ('reference_position', 'velocity_blocks_per_tick'):
            vector = getattr(self, name)
            if (type(vector) is not tuple or len(vector) != 3
                    or any(type(v) not in (int, float) or not math.isfinite(v) for v in vector)):
                raise ContractViolation(f'goal motion {name} must be a finite 3D vector')
        if self.velocity_blocks_per_tick[1] != 0.:
            raise ContractViolation('goal motion velocity must be horizontal')
        for name in ('sample_movement_tick', 'goal_revision'):
            if type(getattr(self, name)) is not int or getattr(self, name) < 0:
                raise ContractViolation(f'goal motion {name} must be nonnegative')
        if type(self.expires_after_ticks) is not int or self.expires_after_ticks < 1:
            raise ContractViolation('goal motion expiry must be positive')

    def reference_at(self, movement_tick):
        elapsed = max(0, movement_tick-self.sample_movement_tick)
        return tuple(p+v*elapsed for p, v in zip(self.reference_position, self.velocity_blocks_per_tick))

    def is_expired(self, movement_tick):
        return movement_tick-self.sample_movement_tick > self.expires_after_ticks
