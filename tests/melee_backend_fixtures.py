from __future__ import annotations

from dataclasses import replace

from mc2p.contracts.action_v1 import ActionSnapshotV1, AttackEntityV1
from mc2p.contracts.action_receipt import ClientBehaviorReceiptV2
from mc2p.contracts.observation import Vec3V0
from mc2p.contracts.observation_v3 import DamageEventV3, TargetingStateV3
from mc2p.contracts.observation_v2 import ObservationGroupV2
from mc2p.contracts.observation_v3 import TrackedEntityStateV3
from mc2p.contracts.reset import ResetResultV0
from mc2p.runtime.backend_v1 import BackendStepResultV1
from tests.follow_fixtures import player_value
from tests.follow_v3_fixtures import follow_snapshot, observed_block
from tests.test_action_receipt import receipt_value


TRACK = "entity-zombie-1"


class MeleeBackend:
    action_schema_version = "mc2p.action-snapshot.v1"
    observation_schema_version = "mc2p.client_observation.v3"

    def __init__(self, clock, *, distance=2.5):
        self.clock = clock
        self.sequence = 0
        self.distance = distance
        self.track = TRACK
        self.profile = "navigation_v1"
        self.hurt = 0
        self.targeted = True
        self.reject_reason = None
        self.operation_reject_reason = None
        self.attack_error = None
        self.query_track = None
        self.query_air = ()
        self.dead = False
        self.health = 20.0
        self.confirm_hit = True
        self.visible = True
        self.own_hurt = 0
        self.own_health = 20.0
        self.own_ground = True
        self.own_velocity = (0.0, 0.0, 0.0)
        self.own_pose = "standing"
        self.own_eye_height = 1.62
        self.damage_event_source = None
        self.actions = []
        self.closed = False

    def observation(self):
        entity = player_value(self.track, (0, 0, self.distance), entity_type="minecraft:zombie")
        entity["hurt_animation_ticks"] = self.hurt
        floors = tuple(observed_block((x, 63, z)) for x in range(-2, 3) for z in range(-2, 8))
        observation = follow_snapshot(
            sequence=self.sequence,
            received=self.clock[0],
            position=(.5, 64, .5),
            entities=[entity] if self.visible else [],
            blocks=floors,
            profile=self.profile,
            self_changes={
                "attack_cooldown": 1.0,
                "hurt_animation_ticks": self.own_hurt,
                "movement_tick_id": self.sequence + 1,
                "health_points": self.own_health,
                "is_on_ground": self.own_ground,
                "velocity": dict(zip(("x", "y", "z"), self.own_velocity)),
                "pose": self.own_pose,
                "eye_height_blocks": self.own_eye_height,
            },
        )
        if self.profile == "interaction_v1":
            target = (TargetingStateV3(
                "entity", None, self.track, None,
                Vec3V0(.5, 65, .5 + self.distance), self.distance,
            ) if self.targeted else TargetingStateV3("miss", None, None, None, None, None))
            observation = replace(observation, targeting=replace(observation.targeting, value=target))
        if self.query_track == self.track:
            tick = observation.world_time_ticks.value
            tracked = TrackedEntityStateV3(
                self.track, "minecraft:zombie", Vec3V0(0, 0, self.distance),
                Vec3V0(0, 0, 0), 0, 0, Vec3V0(.6, 1.95, .6),
                "standing", True, True, self.dead, self.health, 20.0,
            )
            observation = replace(observation, tracked_entity=ObservationGroupV2.valid(
                tick, "client_registered_entity", tracked,
            ))
        if self.hurt > 0 and self.damage_event_source is not None:
            source_present = self.damage_event_source in {"self", "other"}
            source_is_self = self.damage_event_source == "self"
            observation = replace(
                observation,
                damage_events=(DamageEventV3(
                    max(1, self.sequence),
                    observation.world_time_ticks.value,
                    False,
                    self.track,
                    "minecraft:player_attack"
                    if source_present else "minecraft:on_fire",
                    source_present,
                    source_is_self,
                    "entity-other" if self.damage_event_source == "other" else None,
                    source_present,
                    source_is_self,
                    "entity-other" if self.damage_event_source == "other" else None,
                ),),
            )
        return observation

    def reset(self, request):
        return ResetResultV0(request.request_id, request.episode_id, True, self.observation())

    def step(self, action, deadline, *, observation_request=None):
        if type(action) is not ActionSnapshotV1:
            raise AssertionError("wrong action")
        self.actions.append(action)
        self.profile = observation_request.field_profile
        self.query_track = observation_request.entity_track_id
        self.query_air = observation_request.air_positions
        status, reason = "executed", "neutral"
        if type(action.operation) is AttackEntityV1:
            if self.attack_error is not None:
                raise self.attack_error
            if self.operation_reject_reason is not None:
                status, reason = "operation_rejected", self.operation_reject_reason
            elif self.reject_reason is not None:
                status, reason = "rejected", self.reject_reason
            else:
                status, reason = "pending_confirmation", "entity_attack_dispatched"
                if self.confirm_hit:
                    self.hurt = 10
        self.sequence += 1
        self.clock[0] += 50_000_000
        observation = replace(self.observation(), request_sequence_id=action.request_sequence_id)
        receipt = receipt_value(
            episode_id=action.episode_id,
            request_sequence_id=action.request_sequence_id,
            generation_id=self.sequence,
            world_tick=observation.world_time_ticks.value,
            status=status,
            reason=reason,
        )
        return BackendStepResultV1(
            observation, 0, False, False,
            ClientBehaviorReceiptV2.from_mapping(receipt),
        )

    def close(self):
        self.closed = True
