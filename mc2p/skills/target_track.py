"""One shared belief about an entity target: where it is and which floor it stands on (D170 §3.1)."""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass
from enum import StrEnum
import math

from mc2p.contracts.observation import Vec3V0
from mc2p.motion_nav.world_model import CellKnowledge
from mc2p.skills.follow_trail import FollowTrail


TRACKING_STILL_WINDOW_TICKS = 40
STATIC_STILL_WINDOW_TICKS = 20
_GROUND_TOLERANCE_BLOCKS = .05
_FOOT_OFFSETS = ((0., 0.), (.299, .299), (.299, -.299), (-.299, .299), (-.299, -.299))
_DIRECTION_MIN_STEP_BLOCKS = .15
_VERTICAL_MOTION_BLOCKS = .05


class GroundStatus(StrEnum):
    STANDING = "standing"
    AIRBORNE = "airborne"
    UNKNOWN_SUPPORT = "unknown_support"
    NONE = "none"


@dataclass(frozen=True, slots=True)
class TargetSample:
    """One legal observation of the target, in world coordinates."""

    position: Vec3V0
    source: str
    observation_sequence_id: int
    movement_tick: int | None
    on_ground: bool | None
    height_blocks: float = 1.8


@dataclass(frozen=True, slots=True)
class TargetEstimate:
    position: Vec3V0 | None
    source: str | None
    visible: bool
    ground_y: float | None
    ground_status: GroundStatus
    still: bool
    velocity_blocks_per_tick: tuple[float, float]
    sample_movement_tick: int | None
    observation_sequence_id: int | None
    height_blocks: float
    last_seen_position: Vec3V0 | None
    last_seen_ground_y: float | None
    last_seen_direction: tuple[float, float] | None
    last_seen_at_ns: int | None
    ground_fallbacks: int

    @property
    def anchor(self) -> Vec3V0 | None:
        """Target position projected onto the floor it stands on.

        A standing (or unknown-support) target is on the floor at its feet; an
        airborne target keeps the last floor it stood on.
        """
        if self.position is None:
            return None
        y = (self.ground_y if self.ground_status is GroundStatus.AIRBORNE and self.ground_y is not None
             else self.position.y)
        return Vec3V0(self.position.x, y, self.position.z)


def support_under(world, position: Vec3V0) -> tuple[GroundStatus, float | None]:
    """Classify the support under a player-sized footprint from known blocks."""
    unknown = False
    best = None
    y = position.y
    cell_y = math.floor(y - 1.0e-6)
    for dx, dz in _FOOT_OFFSETS:
        x, z = position.x + dx, position.z + dz
        cell = math.floor(x), cell_y, math.floor(z)
        fact = world.cell(cell)
        if fact.knowledge is CellKnowledge.UNKNOWN:
            unknown = True
            continue
        block = fact.block
        if fact.knowledge is not CellKnowledge.BLOCK or block is None:
            continue
        if block.collision_kind in {"empty", "unsupported"}:
            continue
        for box in block.world_boxes(cell):
            if (box.min_x - 1e-6 <= x <= box.max_x + 1e-6 and box.min_z - 1e-6 <= z <= box.max_z + 1e-6
                    and abs(box.max_y - y) <= _GROUND_TOLERANCE_BLOCKS):
                best = box.max_y if best is None else max(best, box.max_y)
    if best is not None:
        return GroundStatus.STANDING, best
    return (GroundStatus.UNKNOWN_SUPPORT if unknown else GroundStatus.AIRBORNE), None


class TargetTrack:
    """Accumulate target samples; source changes never move the estimate by themselves."""

    def __init__(self, *, still_window_ticks: int = TRACKING_STILL_WINDOW_TICKS,
                 still_displacement_blocks: float = 1.0, record_trail: bool = True) -> None:
        self._still_window_ticks = still_window_ticks
        self._still_displacement = still_displacement_blocks
        self._record_trail = record_trail
        self.trail = FollowTrail()
        self._positions: deque[tuple[int, float, float]] = deque()
        self._last_sequence: int | None = None
        self._sample: TargetSample | None = None
        self._ground_y: float | None = None
        self._ground_status = GroundStatus.NONE
        self._last_seen: TargetSample | None = None
        self._last_seen_ground_y: float | None = None
        self._last_seen_at_ns: int | None = None
        self._direction: tuple[float, float] | None = None
        self._ground_fallbacks = 0
        self.estimate = self._estimate(visible=False)

    @property
    def positions(self) -> tuple[tuple[int, float, float], ...]:
        return tuple(self._positions)

    def observe(self, sample: TargetSample | None, world, now_ns: int) -> TargetEstimate:
        if sample is None:
            self.estimate = self._estimate(visible=False)
            return self.estimate
        if self._last_sequence is not None and sample.observation_sequence_id <= self._last_sequence:
            self.estimate = self._estimate(visible=True)
            return self.estimate
        self._last_sequence = sample.observation_sequence_id
        status, ground_y = self._ground(sample, world)
        if status is GroundStatus.STANDING:
            self._ground_y = ground_y
        self._ground_status = status
        previous = self._last_seen
        if previous is not None:
            dx = sample.position.x - previous.position.x
            dz = sample.position.z - previous.position.z
            length = math.hypot(dx, dz)
            if length >= _DIRECTION_MIN_STEP_BLOCKS:
                self._direction = dx / length, dz / length
        self._sample = self._last_seen = sample
        self._last_seen_at_ns = now_ns
        self._last_seen_ground_y = self._ground_y
        tick = sample.movement_tick
        if tick is not None:
            if self._record_trail:
                self.trail.observe(tick, sample.position.x, sample.position.y, sample.position.z,
                                   status is GroundStatus.STANDING)
            first = tick - self._still_window_ticks + 1
            while self._positions and self._positions[0][0] < first:
                self._positions.popleft()
            self._positions.append((tick, sample.position.x, sample.position.z))
        self.estimate = self._estimate(visible=True)
        return self.estimate

    def _ground(self, sample: TargetSample, world) -> tuple[GroundStatus, float | None]:
        if sample.on_ground is True:
            return GroundStatus.STANDING, sample.position.y
        if sample.on_ground is False:
            return GroundStatus.AIRBORNE, None
        status, ground_y = ((GroundStatus.UNKNOWN_SUPPORT, None) if world is None
                            else support_under(world, sample.position))
        previous = self._last_seen
        if (status is GroundStatus.UNKNOWN_SUPPORT and previous is not None
                and abs(sample.position.y - previous.position.y) > _VERTICAL_MOTION_BLOCKS):
            # A height that is still changing is a jump or a fall, not a floor.
            return GroundStatus.AIRBORNE, None
        return status, ground_y

    @property
    def still(self) -> bool:
        if len({tick for tick, _, _ in self._positions}) != self._still_window_ticks:
            return False
        _, first_x, first_z = self._positions[0]
        _, last_x, last_z = self._positions[-1]
        return math.hypot(last_x - first_x, last_z - first_z) <= self._still_displacement

    def velocity(self) -> tuple[float, float]:
        if not self._positions:
            return 0., 0.
        tick, x, z = self._positions[-1]
        previous = next((p for p in reversed(self._positions) if p[0] <= tick - 5), None)
        if previous is None or previous[0] >= tick:
            return 0., 0.
        gap = tick - previous[0]
        return (x - previous[1]) / gap, (z - previous[2]) / gap

    def note_ground_fallback(self) -> None:
        self._ground_fallbacks += 1

    def _estimate(self, *, visible: bool) -> TargetEstimate:
        sample, seen = self._sample, self._last_seen
        return TargetEstimate(
            position=None if sample is None else sample.position,
            source=None if sample is None else sample.source,
            visible=visible,
            ground_y=self._ground_y,
            ground_status=self._ground_status,
            still=self.still,
            velocity_blocks_per_tick=self.velocity(),
            sample_movement_tick=None if sample is None else sample.movement_tick,
            observation_sequence_id=None if sample is None else sample.observation_sequence_id,
            height_blocks=1.8 if sample is None else sample.height_blocks,
            last_seen_position=None if seen is None else seen.position,
            last_seen_ground_y=self._last_seen_ground_y,
            last_seen_direction=self._direction,
            last_seen_at_ns=self._last_seen_at_ns,
            ground_fallbacks=self._ground_fallbacks,
        )
