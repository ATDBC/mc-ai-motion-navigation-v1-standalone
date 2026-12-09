"""Block-level observation values. A block is knowledge, not a visible surface.

These types validate representation and internal coherence, not the truth of a
client's visibility claim. The shared collector must enforce lawful discovery.
V3 shares the V2 value grammars for self, inventory, GUI and visible entities.
"""
from __future__ import annotations

from dataclasses import dataclass, field
import math
from typing import Literal

from mc2p.contracts.common import (
    ContractViolation, FieldStatusV0, FieldValueV0, require_field_name,
    require_finite, require_identifier, require_nonnegative_int,
)
from mc2p.contracts.observation import Vec3V0
from mc2p.contracts.server_aggro import ServerAggroObservationV1, validate_server_aggro_group
from mc2p.contracts.observation_request_v3 import ObservationRequestV3
from mc2p.contracts.observation_v2 import (
    ClientSampleTimingV2, GuiStateV2, InventoryStateV2, ObservationGroupV2,
    SelfStateV2, VisibleEntityV2, _POSES, _validate_entity_use_and_swell,
)


# A 16-block view fits inside a 34-cell cube, plus explicit air requests.
MAX_FULL_VIEW_AIR_V3 = 34 ** 3 + 128
MAX_BLOCKS_V3 = 25000 + 512 + 512 + 1
MAX_HEARD_SOUNDS_V3 = 32
# Controls only the simulation sensor; formal messages declare full_view_air.
SIM_FULL_VIEW_AIR = False
# ``first_hit_ray`` remains decodable only for sealed historical profile-3
# evidence. Formal backends and navigation evidence reject it before use.
_SOURCES = ("air_query", "body_contact", "current_target", "first_hit_ray", "surface_depth")
_FACES = ("down", "up", "north", "south", "west", "east")
_AIR_QUERY_STATUSES = (
    "visible_air", "outside_view", "out_of_range", "occluded", "unavailable",
)


def _finite(value: float, name: str) -> None:
    try:
        require_finite(value, name)
    except OverflowError as error:
        raise ContractViolation(name + " must be finite") from error


def _grid(value: tuple[int, int, int]) -> None:
    if type(value) is not tuple or len(value) != 3 or any(type(n) is not int for n in value):
        raise ContractViolation("block position must be an integer grid triple")


@dataclass(frozen=True, slots=True)
class AabbV3:
    min_x: float
    min_y: float
    min_z: float
    max_x: float
    max_y: float
    max_z: float

    def __post_init__(self) -> None:
        for n in _box_key(self):
            _finite(n, "collision coordinate")
        if not (self.min_x < self.max_x and self.min_y < self.max_y and self.min_z < self.max_z):
            raise ContractViolation("collision box must have positive volume")


@dataclass(frozen=True, slots=True)
class AirQueryResultV3:
    position: tuple[int, int, int]
    status: str
    observer_distance_blocks: float | None = None
    lower_region_visible: bool | None = None

    def __post_init__(self) -> None:
        _grid(self.position)
        if type(self.status) is not str or self.status not in _AIR_QUERY_STATUSES:
            raise ContractViolation("invalid visual-air query status")
        if self.status == "visible_air":
            _finite(self.observer_distance_blocks, "visual-air observer distance")
            if self.observer_distance_blocks < 0:
                raise ContractViolation("visual-air observer distance must be nonnegative")
            if type(self.lower_region_visible) is not bool:
                raise ContractViolation("visual-air lower-region evidence must be explicit")
        elif (self.observer_distance_blocks is not None
              or self.lower_region_visible is not None):
            raise ContractViolation("failed visual-air query cannot carry success evidence")


def _box_key(box: AabbV3) -> tuple[float, ...]:
    return (box.min_x, box.min_y, box.min_z, box.max_x, box.max_y, box.max_z)


@dataclass(frozen=True, slots=True)
class CollisionShapeV3:
    kind: str
    boxes: tuple[AabbV3, ...] = ()
    reason: str | None = None

    def __post_init__(self) -> None:
        if type(self.kind) is not str or self.kind not in ("empty", "full_cube", "boxes", "unsupported"):
            raise ContractViolation("invalid collision kind")
        if type(self.boxes) is not tuple or any(type(box) is not AabbV3 for box in self.boxes):
            raise ContractViolation("collision boxes must be a typed immutable tuple")
        if self.kind == "boxes":
            keys = tuple(_box_key(box) for box in self.boxes)
            if not keys or keys != tuple(sorted(set(keys))):
                raise ContractViolation("collision boxes must be nonempty, sorted and unique")
        elif self.boxes:
            raise ContractViolation("compact or unsupported shape cannot carry boxes")
        if self.kind == "unsupported":
            require_identifier(self.reason, "collision unavailable reason")
        elif self.reason is not None:
            raise ContractViolation("known collision shape cannot carry an unavailable reason")


@dataclass(frozen=True, slots=True)
class ObservedBlockV3:
    position: tuple[int, int, int]
    block_id: str
    collision: CollisionShapeV3
    fluid_id: str | None
    sources: tuple[str, ...]

    def __post_init__(self) -> None:
        _grid(self.position)
        require_identifier(self.block_id, "block id")
        if self.fluid_id is not None:
            require_identifier(self.fluid_id, "fluid id")
        if type(self.collision) is not CollisionShapeV3:
            raise ContractViolation("block collision must carry a typed shape")
        if (type(self.sources) is not tuple or not self.sources
                or any(type(s) is not str or s not in _SOURCES for s in self.sources)
                or self.sources != tuple(sorted(set(self.sources)))):
            raise ContractViolation("block sources must be lawful, sorted and unique")


@dataclass(frozen=True, slots=True)
class TargetingStateV3:
    hit_kind: str
    block_position: tuple[int, int, int] | None
    entity_ref: str | None
    face: str | None
    hit_position: Vec3V0 | None
    distance_blocks: float | None

    def __post_init__(self) -> None:
        if type(self.hit_kind) is not str or self.hit_kind not in ("block", "entity", "miss"):
            raise ContractViolation("invalid targeting hit kind")
        if self.hit_kind == "miss":
            if any(v is not None for v in (self.block_position, self.entity_ref, self.face,
                                          self.hit_position, self.distance_blocks)):
                raise ContractViolation("targeting miss cannot carry target parameters")
            return
        if type(self.hit_position) is not Vec3V0:
            raise ContractViolation("target hit must carry a typed world position")
        _finite(self.distance_blocks, "target distance")
        if self.distance_blocks < 0:
            raise ContractViolation("target distance cannot be negative")
        if self.hit_kind == "block":
            _grid(self.block_position)
            if self.entity_ref is not None or type(self.face) is not str or self.face not in _FACES:
                raise ContractViolation("block target must carry only block parameters")
        else:
            require_identifier(self.entity_ref, "target entity reference")
            if self.block_position is not None or self.face is not None:
                raise ContractViolation("entity target cannot carry block parameters")


@dataclass(frozen=True, slots=True)
class TrackedEntityStateV3:
    """State of a living entity registered through client vision.

    Creeper swell progress is the renderer's local interpolation at tick delta
    1.0, nominally 0..1. It can lag the server and can exceed 1 near full swell.
    """

    track_id: str
    entity_type: str
    relative_position: Vec3V0
    relative_velocity: Vec3V0
    relative_yaw_degrees: float
    pitch_degrees: float
    bounding_box_size: Vec3V0
    pose: str
    is_on_ground: bool
    is_loaded: bool
    is_dead: bool
    health_points: float
    max_health_points: float
    using_item: bool = field(default=False, metadata={"omit_trace_default": True})
    active_hand: str | None = field(default=None, metadata={"omit_trace_default": True})
    creeper_swell_direction: int | None = field(default=None, metadata={"omit_trace_default": True})
    creeper_swell_progress: float | None = field(default=None, metadata={"omit_trace_default": True})
    creeper_charged: bool | None = field(default=None, metadata={"omit_trace_default": True})

    def __post_init__(self) -> None:
        require_identifier(self.track_id, "entity track id")
        require_identifier(self.entity_type, "entity type")
        _validate_entity_use_and_swell(
            self.entity_type, self.using_item, self.active_hand, self.creeper_swell_direction,
            self.creeper_swell_progress, self.creeper_charged,
        )
        for name in ("relative_position", "relative_velocity", "bounding_box_size"):
            if type(getattr(self, name)) is not Vec3V0:
                raise ContractViolation(f"tracked entity {name} is invalid")
        _finite(self.relative_yaw_degrees, "tracked entity relative yaw")
        _finite(self.pitch_degrees, "tracked entity pitch")
        if type(self.pose) is not str or self.pose not in _POSES:
            raise ContractViolation("tracked entity pose is invalid")
        for name in ("is_on_ground", "is_loaded", "is_dead"):
            if type(getattr(self, name)) is not bool:
                raise ContractViolation(f"tracked entity {name} must be boolean")
        if not self.is_loaded:
            raise ContractViolation("tracked entity must be loaded")
        _finite(self.health_points, "tracked entity health")
        _finite(self.max_health_points, "tracked entity max health")
        if self.max_health_points <= 0 or not 0 <= self.health_points <= self.max_health_points:
            raise ContractViolation("tracked entity health is outside its valid range")


@dataclass(frozen=True, slots=True)
class SelfBlockEventV3:
    """One client shield-block status for self, with the latest movement sample if available."""

    event_sequence_id: int
    movement_tick_id: int | None

    def __post_init__(self) -> None:
        require_nonnegative_int(self.event_sequence_id, "self block event sequence")
        if self.event_sequence_id == 0:
            raise ContractViolation("self block event sequence must be positive")
        if self.movement_tick_id is not None:
            require_nonnegative_int(self.movement_tick_id, "self block event movement tick")


def validate_self_block_events(events: tuple[SelfBlockEventV3, ...]) -> None:
    if (type(events) is not tuple or len(events) > 64
            or any(type(event) is not SelfBlockEventV3 for event in events)):
        raise ContractViolation("self block events must be a bounded typed tuple")
    event_ids = tuple(event.event_sequence_id for event in events)
    if event_ids != tuple(sorted(set(event_ids))):
        raise ContractViolation("self block events must be ordered and unique")


@dataclass(frozen=True, slots=True)
class HeardSoundV3:
    """Subtitle-level sound heard at the given local movement tick."""

    subtitle_key: str
    direction: Literal["front", "left", "right"]
    loudness: Literal["loud", "medium", "faint"]
    heard_movement_tick: int
    listener_yaw: float
    count: int

    def __post_init__(self) -> None:
        if type(self.subtitle_key) is not str or not self.subtitle_key.strip():
            raise ContractViolation("sound subtitle key must be non-empty text")
        if self.subtitle_key.startswith("subtitles."):
            raise ContractViolation("sound subtitle key must omit subtitles. prefix")
        if self.direction not in ("front", "left", "right"):
            raise ContractViolation("invalid sound direction")
        if self.loudness not in ("loud", "medium", "faint"):
            raise ContractViolation("invalid sound loudness")
        require_nonnegative_int(self.heard_movement_tick, "heard movement tick")
        _finite(self.listener_yaw, "sound listener yaw")
        require_nonnegative_int(self.count, "sound count")
        if self.count == 0:
            raise ContractViolation("sound count must be positive")


def validate_heard_sounds(events: tuple[HeardSoundV3, ...], dropped: int) -> None:
    if (type(events) is not tuple or len(events) > MAX_HEARD_SOUNDS_V3
            or any(type(event) is not HeardSoundV3 for event in events)):
        raise ContractViolation("heard sounds must be a bounded typed tuple")
    if len({(event.subtitle_key, event.direction, event.loudness) for event in events}) != len(events):
        raise ContractViolation("heard sounds must be merged within an observation")
    require_nonnegative_int(dropped, "dropped heard sound count")


@dataclass(frozen=True, slots=True)
class DamageEventV3:
    """One bounded client packet fact; policy is deliberately outside this type."""

    event_sequence_id: int
    world_tick: int
    target_is_self: bool
    target_entity_ref: str | None
    damage_type: str
    source_entity_present: bool
    source_is_self: bool
    source_entity_ref: str | None
    direct_entity_present: bool
    direct_source_is_self: bool
    direct_source_entity_ref: str | None

    def __post_init__(self) -> None:
        require_nonnegative_int(self.event_sequence_id, "damage event sequence")
        if self.event_sequence_id == 0:
            raise ContractViolation("damage event sequence must be positive")
        require_nonnegative_int(self.world_tick, "damage event world tick")
        require_identifier(self.damage_type, "damage type")
        for name in (
            "target_is_self", "source_entity_present", "source_is_self",
            "direct_entity_present", "direct_source_is_self",
        ):
            if type(getattr(self, name)) is not bool:
                raise ContractViolation(f"{name.replace('_', ' ')} must be boolean")
        for value, name in (
            (self.target_entity_ref, "damage target entity reference"),
            (self.source_entity_ref, "damage source entity reference"),
            (self.direct_source_entity_ref, "direct damage source entity reference"),
        ):
            if value is not None:
                require_identifier(value, name)
        if self.target_is_self == (self.target_entity_ref is not None):
            raise ContractViolation(
                "damage target must be either self or one registered entity"
            )
        for present, is_self, reference, name in (
            (self.source_entity_present, self.source_is_self,
             self.source_entity_ref, "damage source"),
            (self.direct_entity_present, self.direct_source_is_self,
             self.direct_source_entity_ref, "direct damage source"),
        ):
            if is_self and (not present or reference is not None):
                raise ContractViolation(f"{name} self identity is inconsistent")
            if not present and (is_self or reference is not None):
                raise ContractViolation(f"absent {name} cannot carry identity")


@dataclass(frozen=True, slots=True)
class VisibleAirCellsV3:
    """Automatic surface air, relative to the sampled body's floor position."""

    origin: tuple[int, int, int]
    offsets: tuple[tuple[int, int, int], ...]

    def __post_init__(self) -> None:
        _grid(self.origin)
        if type(self.offsets) is not tuple or len(self.offsets) > MAX_FULL_VIEW_AIR_V3:
            raise ContractViolation("invalid compact visible-air offsets")
        for offset in self.offsets:
            _grid(offset)
        if self.offsets != tuple(sorted(set(self.offsets))):
            raise ContractViolation("compact visible-air offsets must be sorted and unique")


@dataclass(frozen=True, slots=True)
class PlayerNameplateV3:
    track_id: str
    entity_type: str
    display_name: str
    relative_position: Vec3V0

    def __post_init__(self) -> None:
        require_identifier(self.track_id, "nameplate track id")
        if type(self.entity_type) is not str or self.entity_type != "minecraft:player":
            raise ContractViolation("nameplate entity must be a player")
        if type(self.display_name) is not str or not self.display_name:
            raise ContractViolation("nameplate display name must be a non-empty string")
        if type(self.relative_position) is not Vec3V0:
            raise ContractViolation("nameplate relative position is invalid")


@dataclass(frozen=True, slots=True)
class PerceptionStateV3:
    horizontal_fov_degrees: float
    vertical_fov_degrees: float
    ray_columns: int
    ray_rows: int
    max_block_distance: float
    body_expansion_blocks: float
    block_epsilon_blocks: float
    entity_max_distance: float
    entity_occlusion_epsilon_blocks: float
    blocks: tuple[ObservedBlockV3, ...]
    visible_entities: tuple[VisibleEntityV2, ...]
    entities_truncated: bool
    truncated_entity_count: int
    air_query_results: tuple[AirQueryResultV3, ...] = ()
    # New V3 values default to the formal surface-depth profile. Revision 3 is
    # accepted only so frozen historical traces can still be decoded.
    sensor_profile_revision: int = 4
    knowledge_model: str = "block_state_v1"
    visibility_rules_id: str = "surface_visibility_1_21_v1"
    entity_visibility_near_model: str = "surface_bbox_exact_16"
    entity_visibility_far_model: str = "surface_rules_five_point_16_32"
    full_view_air: bool = False
    visible_air_cells: VisibleAirCellsV3 | None = None
    visible_player_nameplates: tuple[PlayerNameplateV3, ...] = ()

    def __post_init__(self) -> None:
        if type(self.sensor_profile_revision) is not int or self.sensor_profile_revision not in (3, 4):
            raise ContractViolation("invalid V3 sensor profile")
        surface = self.sensor_profile_revision == 4
        if type(self.full_view_air) is not bool or (self.full_view_air and not surface):
            raise ContractViolation("full-view air requires a surface profile and boolean capability")
        if self.visible_air_cells is not None and (
                not self.full_view_air or type(self.visible_air_cells) is not VisibleAirCellsV3):
            raise ContractViolation("compact visible air requires the formal full-view capability")
        for name, expected in (("ray_columns", 0 if surface else 159), ("ray_rows", 0 if surface else 9)):
            if type(getattr(self, name)) is not int or getattr(self, name) != expected:
                raise ContractViolation("invalid V3 sensor grid/profile")
        for name, expected in (("horizontal_fov_degrees", 120.), ("vertical_fov_degrees", 120.),
                ("max_block_distance", 16.), ("body_expansion_blocks", .05), ("block_epsilon_blocks", .001),
                ("entity_max_distance", 32.), ("entity_occlusion_epsilon_blocks", .05)):
            value = getattr(self, name)
            _finite(value, name)
            if value != expected:
                raise ContractViolation("invalid V3 sensor geometry")
        if type(self.knowledge_model) is not str or self.knowledge_model != "block_state_v1":
            raise ContractViolation("invalid V3 knowledge model")
        expected_visibility = (
            "surface_visibility_1_21_v1" if surface else "legacy_ray_visibility_v3"
        )
        if self.visibility_rules_id != expected_visibility:
            raise ContractViolation("invalid V3 visibility rules")
        expected_entity_models = (
            ("surface_bbox_exact_16", "surface_rules_five_point_16_32")
            if surface else
            ("legacy_five_point_raycast_0_32", "legacy_five_point_raycast_0_32")
        )
        if (self.entity_visibility_near_model, self.entity_visibility_far_model) != expected_entity_models:
            raise ContractViolation("invalid V3 entity visibility models")
        air_limit = 512
        block_limit = 25000 + air_limit + 512 + 1 if surface else 2456
        if (type(self.blocks) is not tuple or len(self.blocks) > block_limit
                or any(type(b) is not ObservedBlockV3 for b in self.blocks)):
            raise ContractViolation("invalid or excessive V3 blocks")
        positions = tuple(b.position for b in self.blocks)
        if positions != tuple(sorted(set(positions))):
            raise ContractViolation("block positions must be sorted and unique")
        for source, limit in (("first_hit_ray", 0 if surface else 1431), ("surface_depth", 25000 if surface else 0),
                              ("air_query", air_limit), ("body_contact", 512), ("current_target", 1)):
            if sum(source in b.sources for b in self.blocks) > limit:
                raise ContractViolation("block source budget exceeded")
        if (type(self.air_query_results) is not tuple
                or len(self.air_query_results) > air_limit
                or any(type(result) is not AirQueryResultV3
                       for result in self.air_query_results)):
            raise ContractViolation("invalid visual-air query results")
        result_positions = tuple(result.position for result in self.air_query_results)
        if result_positions != tuple(sorted(set(result_positions))):
            raise ContractViolation("visual-air query results must be sorted and unique")
        failed_positions = {
            result.position for result in self.air_query_results
            if result.status != "visible_air"
        }
        if failed_positions & set(positions):
            raise ContractViolation("resolved block cannot also be an air query failure")
        visible_result_positions = {
            result.position for result in self.air_query_results
            if result.status == "visible_air"
        }
        resolved_visual_air = {
            block.position for block in self.blocks
            if "air_query" in block.sources
        }
        if not visible_result_positions.issubset(resolved_visual_air):
            raise ContractViolation("visual-air success evidence must match resolved air")
        if (type(self.visible_entities) is not tuple or len(self.visible_entities) > 64
                or any(type(e) is not VisibleEntityV2 for e in self.visible_entities)):
            raise ContractViolation("invalid or excessive visible entities")
        ids = tuple(e.track_id for e in self.visible_entities)
        if len(set(ids)) != len(ids):
            raise ContractViolation("visible entity references must be unique")
        # Match the shared V2 ordering arithmetic (finite components may be very large).
        ordering = tuple((e.relative_position.x * e.relative_position.x
                          + e.relative_position.y * e.relative_position.y
                          + e.relative_position.z * e.relative_position.z,
                          e.entity_type, e.track_id) for e in self.visible_entities)
        if ordering != tuple(sorted(ordering)):
            raise ContractViolation("visible entities must be sorted by distance, type and reference")
        require_nonnegative_int(self.truncated_entity_count, "truncated entity count")
        if type(self.entities_truncated) is not bool or self.entities_truncated != (self.truncated_entity_count > 0):
            raise ContractViolation("invalid entity truncation metadata")
        plates = self.visible_player_nameplates
        if (type(plates) is not tuple or len(plates) > 64
                or any(type(plate) is not PlayerNameplateV3 for plate in plates)):
            raise ContractViolation("invalid or excessive visible player nameplates")
        if len({plate.track_id for plate in plates}) != len(plates):
            raise ContractViolation("player nameplate references must be unique")


def validate_v3_groups(tick: int, field_profile: str, self_state: ObservationGroupV2[SelfStateV2],
                       inventory: ObservationGroupV2[InventoryStateV2], gui: ObservationGroupV2[GuiStateV2],
                       perception: ObservationGroupV2[PerceptionStateV3],
                       targeting: ObservationGroupV2[TargetingStateV3],
                       tracked_entity: ObservationGroupV2[TrackedEntityStateV3]) -> None:
    """Shared checks for decoded wire values and independently constructed snapshots."""
    require_nonnegative_int(tick, "sample world tick")
    ObservationRequestV3(field_profile)
    for group, source, cls in ((self_state, "client_player", SelfStateV2),
            (inventory, "client_inventory", InventoryStateV2), (gui, "client_screen_handler", GuiStateV2),
            (perception, "client_perception_filtered", PerceptionStateV3),
            (targeting, "client_perception_filtered", TargetingStateV3),
            (tracked_entity, "client_registered_entity", TrackedEntityStateV3)):
        if type(group) is not ObservationGroupV2 or group.source_kind != source or group.sample_world_tick != tick:
            raise ContractViolation("invalid observation group source or sample tick")
        if group.status is FieldStatusV0.VALID and type(group.value) is not cls:
            raise ContractViolation("invalid observation group value type")
    if field_profile == "navigation_v1":
        if targeting.status is not FieldStatusV0.MISSING or targeting.reason_code != "not_requested":
            raise ContractViolation("navigation targeting must be not_requested")
    elif (targeting.status not in (FieldStatusV0.VALID, FieldStatusV0.MISSING, FieldStatusV0.UNSUPPORTED)
          or targeting.reason_code == "not_requested"):
        raise ContractViolation("interaction targeting must report current query availability")
    blocks = () if perception.value is None else perception.value.blocks
    cells = None if perception.value is None else perception.value.visible_air_cells
    if cells is not None and self_state.value is not None:
        position = self_state.value.position
        if cells.origin != tuple(math.floor(value) for value in (position.x, position.y, position.z)):
            raise ContractViolation("compact visible-air origin must match the sampled body")
    target_blocks = tuple(b.position for b in blocks if "current_target" in b.sources)
    target = targeting.value
    if target is not None and target.hit_kind == "block":
        if target_blocks != (target.block_position,):
            raise ContractViolation("target block must match current_target knowledge")
    elif target_blocks:
        raise ContractViolation("current_target block source has no matching target")
    if target is not None and target.hit_kind == "entity":
        entities = () if perception.value is None else perception.value.visible_entities
        if target.entity_ref not in {e.track_id for e in entities}:
            raise ContractViolation("target entity must have a currently visible reference")


@dataclass(frozen=True, slots=True)
class ObservationSnapshotV3:
    episode_id: str
    sequence_id: int
    request_sequence_id: int | None
    request_started_at_monotonic_ns: int
    received_at_monotonic_ns: int
    controller_clock_id: str
    client_sample: ClientSampleTimingV2
    world_time_ticks: FieldValueV0[int]
    position: FieldValueV0[Vec3V0]
    yaw_degrees: FieldValueV0[float]
    pitch_degrees: FieldValueV0[float]
    is_on_ground: FieldValueV0[bool]
    is_dead: FieldValueV0[bool]
    health_points: FieldValueV0[float]
    food_points: FieldValueV0[float]
    self_state: ObservationGroupV2[SelfStateV2]
    inventory: ObservationGroupV2[InventoryStateV2]
    gui: ObservationGroupV2[GuiStateV2]
    perception: ObservationGroupV2[PerceptionStateV3]
    source_backend: str
    field_profile: str
    targeting: ObservationGroupV2[TargetingStateV3]
    tracked_entity: ObservationGroupV2[TrackedEntityStateV3]
    damage_events: tuple[DamageEventV3, ...] = ()
    damage_events_dropped: int = 0
    server_state_age_ns: FieldValueV0[int] = field(default_factory=lambda: FieldValueV0.missing("server_state_age_unknown"))
    privileged_fields_present: tuple[str, ...] = ()
    observation_revision: int = 0
    server_aggro: ServerAggroObservationV1 = field(default_factory=ServerAggroObservationV1.unsupported)
    self_block_events: tuple[SelfBlockEventV3, ...] = field(
        default=(), metadata={"omit_trace_default": True},
    )
    heard_sounds: tuple[HeardSoundV3, ...] = field(
        default=(), metadata={"omit_trace_default": True},
    )
    heard_sounds_dropped: int = field(
        default=0, metadata={"omit_trace_default": True},
    )
    schema_version: str = field(default="mc2p.observation.v3", init=False)

    def __post_init__(self) -> None:
        require_identifier(self.episode_id, "episode id")
        require_identifier(self.source_backend, "source backend")
        require_identifier(self.controller_clock_id, "controller clock id")
        require_nonnegative_int(self.sequence_id, "sequence id")
        if self.request_sequence_id is not None:
            require_nonnegative_int(self.request_sequence_id, "request sequence id")
        require_nonnegative_int(self.request_started_at_monotonic_ns, "request start")
        require_nonnegative_int(self.received_at_monotonic_ns, "received time")
        if self.received_at_monotonic_ns < self.request_started_at_monotonic_ns:
            raise ContractViolation("received time precedes request start")
        if type(self.client_sample) is not ClientSampleTimingV2:
            raise ContractViolation("client sample must carry typed JVM-local timing")
        validate_server_aggro_group(self.observation_revision, self.server_aggro, self.client_sample)
        if self.client_sample.clock_id == self.controller_clock_id:
            raise ContractViolation("controller and JVM clock identities must be independent")
        if self.server_state_age_ns != FieldValueV0.missing("server_state_age_unknown"):
            raise ContractViolation("server state age is unknown")
        if type(self.world_time_ticks) is not FieldValueV0 or self.world_time_ticks.status is not FieldStatusV0.VALID:
            raise ContractViolation("world time must be valid")
        validate_v3_groups(self.world_time_ticks.value, self.field_profile, self.self_state,
                           self.inventory, self.gui, self.perception, self.targeting,
                           self.tracked_entity)
        if (type(self.damage_events) is not tuple
                or len(self.damage_events) > 64
                or any(type(event) is not DamageEventV3
                       for event in self.damage_events)):
            raise ContractViolation("damage events must be a bounded typed tuple")
        event_ids = tuple(event.event_sequence_id for event in self.damage_events)
        if event_ids != tuple(sorted(set(event_ids))):
            raise ContractViolation("damage events must be ordered and unique")
        require_nonnegative_int(
            self.damage_events_dropped, "dropped damage event count",
        )
        validate_self_block_events(self.self_block_events)
        validate_heard_sounds(self.heard_sounds, self.heard_sounds_dropped)
        own = self.self_state.value
        for name, expected_type in (("position", Vec3V0), ("yaw_degrees", (int, float)),
                ("pitch_degrees", (int, float)), ("is_on_ground", bool), ("is_dead", bool),
                ("health_points", (int, float)), ("food_points", (int, float))):
            wrapped = getattr(self, name)
            if type(wrapped) is not FieldValueV0:
                raise ContractViolation("invalid top-level self field wrapper")
            if own is None:
                if wrapped != FieldValueV0(self.self_state.status, None, self.self_state.reason_code):
                    raise ContractViolation("missing self projection must preserve availability")
            elif (wrapped.status is not FieldStatusV0.VALID or wrapped.value != getattr(own, name)
                  or type(wrapped.value) not in (expected_type if isinstance(expected_type, tuple) else (expected_type,))):
                raise ContractViolation("top-level self projection disagrees with self state")
        if type(self.privileged_fields_present) is not tuple:
            raise ContractViolation("privileged fields must be an immutable tuple")
        for name in self.privileged_fields_present:
            require_field_name(name, "privileged field")
        if self.privileged_fields_present != tuple(sorted(set(self.privileged_fields_present))):
            raise ContractViolation("privileged fields must be sorted and unique")
