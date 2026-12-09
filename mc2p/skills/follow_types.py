"""Restricted, image-free internal values; these are not new actor wire contracts."""
from __future__ import annotations

from dataclasses import dataclass

from mc2p.contracts.observation import Vec3V0
from mc2p.contracts.observation_v3 import ObservedBlockV3

TARGET_TTL_NS = 2_000_000_000
MOVEMENT_FRESHNESS_NS = 500_000_000
MAX_SKILL_NS = 120_000_000_000
MAX_DECISIONS = 2400


@dataclass(frozen=True, slots=True)
class FollowSelf:
    position: Vec3V0
    velocity: Vec3V0
    yaw: float
    pitch: float
    on_ground: bool
    dead: bool
    horizontal_collision: bool
    unsupported_motion: bool


@dataclass(frozen=True, slots=True)
class FollowEntity:
    track_id: str
    entity_type: str
    position: Vec3V0
    size: Vec3V0
    display_name: str | None = None
    on_ground: bool | None = None


@dataclass(frozen=True, slots=True)
class FollowNameplateEntity:
    track_id: str
    entity_type: str
    display_name: str
    position: Vec3V0


@dataclass(frozen=True, slots=True)
class FollowView:
    episode_id: str
    sequence_id: int
    controller_clock_id: str
    client_clock_id: str
    client_sample_start_ns: int
    client_sample_end_ns: int
    request_start_ns: int
    received_at_ns: int
    available: bool
    reason: str | None
    own: FollowSelf | None = None
    gui_open: bool = False
    observed_blocks: tuple[ObservedBlockV3, ...] = ()
    entities: tuple[FollowEntity, ...] = ()
    entities_truncated: bool = False
    nameplate_entities: tuple[FollowNameplateEntity, ...] = ()
