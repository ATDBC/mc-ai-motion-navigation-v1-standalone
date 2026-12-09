"""D178 shared contract for one bow shot (lead-owned; T422-T425 build on it).

Three producers, one record:
- the aim solver (T422) turns an ``AimRequest`` into an ``AimSolution``;
- the hand / evidence code (T423) drives draw, abort and release and fills
  ``ShotAttemptV1`` from the robot's own observations only;
- the simulator and Fabric fixtures (T424) record what really happened in a
  separate truth stream, never inside ``ShotAttemptV1``.

Vanilla 1.21 facts the fields refer to (D178 §8.2):
- pull = min(1, (x*x + 2x) / 3), x = draw ticks / 20; release with pull < 0.1
  (fewer than 3 ticks) launches nothing, release, cancel or lease expiry after
  that launches an arrow at speed 3.0 * pull from eye height - 0.1;
- arrow damage = ceil(speed at impact * 2.0); a full-pull arrow is critical
  and adds a random 0 .. damage/2 + 1.

D178 6b crossbow (survey T412; T428 re-verifies against the jar): holding use
loads for 25 ticks (unenchanted) and the load completes on release after a full
pull; a loaded crossbow stays loaded through slot switches, and a later single
use fires at once at speed 3.15 with a critical arrow. Loading is the hand's
business (observed ``charged_projectile_count``); a ``ShotAttemptV1`` for a
CHARGED weapon starts at the fire request: phase RELEASED, draw_start_tick ==
release_tick, pull_at_release == 1.0.
"""
from __future__ import annotations

from dataclasses import dataclass
from enum import StrEnum


SCHEMA_VERSION = "mc2p.shot-attempt.v1"
BOW_MAX_FLIGHT_TICKS = 64


class FireMode(StrEnum):
    RELEASE = "release"    # bow: hold to draw, the release launches
    CHARGED = "charged"    # crossbow: hold to load, a later use fires at once


@dataclass(frozen=True, slots=True)
class RangedProfile:
    """Weapon facts the solver, the hand and the tactics may read.

    For CHARGED weapons full_draw_ticks is the load time and min_launch_ticks
    equals it (an earlier release loads nothing).
    """
    item_id: str
    full_draw_ticks: int
    min_launch_ticks: int
    full_launch_speed: float
    base_damage: float
    divergence: float
    movement_multiplier: float
    sprint_allowed: bool
    ammo_item_ids: tuple[str, ...]
    fire_mode: FireMode = FireMode.RELEASE

    @property
    def inherits_shooter_velocity(self) -> bool:
        return self.fire_mode is FireMode.RELEASE


@dataclass(frozen=True, slots=True)
class AimRequest:
    """Everything the pure solver needs; positions are absolute feet / eye blocks."""
    shooter_eye: tuple[float, float, float]
    launch_speed: float
    target_box: tuple[float, float, float, float, float, float]
    target_velocity: tuple[float, float, float]
    sample_age_ticks: int
    max_flight_ticks: int
    # Inherited blocks/tick, with vertical velocity zero for a grounded shooter.
    shooter_velocity: tuple[float, float, float] = (0., 0., 0.)


class AimBlock(StrEnum):
    CLEAR = "clear"
    BLOCK = "block"            # a known solid block intersects the arc first
    UNKNOWN_CELL = "unknown"   # the arc crosses unobserved cells
    ENTITY = "entity"          # another known entity box (leader, other mob) is hit first
    OUT_OF_RANGE = "out_of_range"


@dataclass(frozen=True, slots=True)
class AimSolution:
    """Nominal zero-spread trajectory and its first contact.

    flight_ticks rounds the first contact up to a tick. impact_point is where
    that contact occurs. lead_ticks includes sample age and the rounded time
    to the nominal aim point (center, or reachable edge of the target box).
    The target is led horizontally and blockers use their observed boxes.
    """

    yaw_degrees: float
    pitch_degrees: float
    flight_ticks: int
    impact_point: tuple[float, float, float]
    lead_ticks: int
    block: AimBlock
    blocking_entity: str | None = None


class ShotPhase(StrEnum):
    DRAWING = "drawing"
    RELEASED = "released"
    ABORTED = "aborted"
    SETTLED = "settled"


class ShotOutcome(StrEnum):
    HIT_TARGET = "hit_target"           # own arrow damage on the intended target in the flight window
    HIT_OTHER = "hit_other"             # own arrow damage on another entity
    MISSED = "missed"                   # window closed, no own arrow damage observed
    UNATTRIBUTED = "unattributed"       # overlapping windows without arrow identity
    ABORTED_NO_LAUNCH = "aborted_no_launch"
    ABORTED_LAUNCHED = "aborted_launched"


@dataclass(frozen=True, slots=True)
class ShotAttemptV1:
    shot_id: str
    episode_id: str
    target_identity: str
    weapon_item_id: str
    phase: ShotPhase
    draw_start_tick: int
    outcome: ShotOutcome | None = None
    aim: AimSolution | None = None
    release_tick: int | None = None
    release_request_sequence_id: int | None = None
    pull_at_release: float | None = None
    ammo_before: int | None = None
    ammo_after: int | None = None
    confirmation_deadline_tick: int | None = None
    abort_reason: str | None = None
    damage_event_sequence_id: int | None = None
    damage_victim_identity: str | None = None
    damage_points: float | None = None
    schema_version: str = SCHEMA_VERSION

    def __post_init__(self) -> None:
        if type(self.phase) is not ShotPhase:
            raise TypeError("shot phase must be a ShotPhase")
        if self.outcome is not None and type(self.outcome) is not ShotOutcome:
            raise TypeError("shot outcome must be a ShotOutcome")
        if self.phase is ShotPhase.SETTLED and self.outcome is None:
            raise ValueError("a settled shot needs an outcome")
        if self.phase is ShotPhase.ABORTED and self.outcome not in (
                None, ShotOutcome.ABORTED_NO_LAUNCH, ShotOutcome.ABORTED_LAUNCHED):
            raise ValueError("an aborted shot can only end as an abort outcome")
