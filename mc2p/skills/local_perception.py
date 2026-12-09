"""Legal V3 projection and episode/object-scoped target memory. No world queries."""
from __future__ import annotations

from dataclasses import replace

from mc2p.contracts.common import ContractViolation, FieldStatusV0, require_nonnegative_int
from mc2p.contracts.observation_v2 import GuiStateV2, SelfStateV2
from mc2p.contracts.observation_v3 import ObservationSnapshotV3, PerceptionStateV3
from mc2p.skills.follow_types import (
    MOVEMENT_FRESHNESS_NS, FollowEntity, FollowNameplateEntity, FollowSelf, FollowView,
)
from mc2p.skills.entity_facts import world_vector


def project_follow_view(observation: ObservationSnapshotV3, now_ns: int,
                        controller_clock_id: str) -> FollowView:
    if type(observation) is not ObservationSnapshotV3:
        raise ContractViolation("follow projection requires exact ObservationSnapshotV3")
    require_nonnegative_int(now_ns, "follow controller time")
    obs = observation
    view = FollowView(obs.episode_id, obs.sequence_id, obs.controller_clock_id,
                      obs.client_sample.clock_id, obs.client_sample.started_at_monotonic_ns,
                      obs.client_sample.completed_at_monotonic_ns,
                      obs.request_started_at_monotonic_ns, obs.received_at_monotonic_ns,
                      available=False, reason=None)
    reason = None
    if obs.controller_clock_id != controller_clock_id:
        reason = "controller_clock_mismatch"
    elif obs.privileged_fields_present:
        reason = "privileged_observation"
    elif now_ns < view.received_at_ns:
        reason = "future_observation"
    elif now_ns - view.received_at_ns > MOVEMENT_FRESHNESS_NS:
        reason = "stale_observation"
    elif view.received_at_ns - view.request_start_ns > MOVEMENT_FRESHNESS_NS:
        reason = "slow_observation_request"
    if reason:
        return replace(view, reason=reason)
    for name, value_type, source in (("self_state", SelfStateV2, "client_player"),
                                     ("gui", GuiStateV2, "client_screen_handler"),
                                     ("perception", PerceptionStateV3, "client_perception_filtered")):
        group = getattr(obs, name)
        if group.status is not FieldStatusV0.VALID or type(group.value) is not value_type or group.source_kind != source:
            return replace(view, reason=name + "_unavailable")
    own, perception = obs.self_state.value, obs.perception.value
    assert own is not None and perception is not None and obs.gui.value is not None
    restricted_self = FollowSelf(own.position, own.velocity, own.yaw_degrees, own.pitch_degrees,
                                 own.is_on_ground, own.is_dead, own.horizontal_collision,
                                 own.pose != "standing" or own.is_swimming or own.is_submerged_in_water
                                 or own.is_climbing or own.is_fall_flying or own.is_flying
                                 or own.is_burning or own.game_mode == "spectator")
    entities = tuple(FollowEntity(entity.track_id, entity.entity_type,
                                  world_vector(own.position, entity.relative_position),
                                  entity.bounding_box_size, entity.display_name, entity.is_on_ground)
                     for entity in perception.visible_entities)
    if any(min(entity.size.x, entity.size.y, entity.size.z) <= 0 for entity in entities):
        return replace(view, reason="invalid_entity_geometry")
    nameplates = tuple(FollowNameplateEntity(
        plate.track_id, plate.entity_type, plate.display_name,
        world_vector(own.position, plate.relative_position),
    ) for plate in perception.visible_player_nameplates)
    return replace(view, available=True, own=restricted_self, gui_open=obs.gui.value.open,
                   observed_blocks=perception.blocks, entities=entities,
                   entities_truncated=perception.entities_truncated, nameplate_entities=nameplates)
