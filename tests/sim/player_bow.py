"""Opt-in Minecraft 1.21 player-bow fixture and separate server truth."""
from __future__ import annotations

from dataclasses import dataclass, replace
from itertools import product
import math
import random
from struct import pack, unpack
from uuid import NAMESPACE_OID, uuid5

from mc2p.contracts.action_v1 import ReleaseUseItemV1, SelectHotbarV1, UseItemV1
from mc2p.contracts.observation import Vec3V0
from mc2p.contracts.observation_v2 import ItemStackV2, VisibleEntityV2
from mc2p.contracts.observation_v3 import DamageEventV3
from mc2p.motion_nav.hand import CROSSBOW_ITEM, CROSSBOW_USE_GRACE_TICKS, crossbow_loaded, pull
from mc2p.skills.ballistics import ranged_profile_for
from mc2p.skills.projectile_motion import ARROW_ENTITY_TYPE, arrow_hit_fraction, arrow_step, segment_box_entry
from tests.sim.cow_mob import COW_MAX_HEALTH, COW_PANIC_DURATION_TICKS, COW_SIZE, CowState, step_cow
from tests.sim.hostile_mobs import EPS, HostileMobBackend, _Arrow, _Zombie, _box, _move, knock_back_zombie
from tests.sim.melee_gauge import armor_reduced_damage

EMPTY = ItemStackV2(True, None, 0, 0, 0, False, None)
BOW = ItemStackV2(False, "minecraft:bow", 1, 0, 384, True, None)
CROSSBOW = ItemStackV2(False, CROSSBOW_ITEM, 1, 0, 465, True, None)
ARROW_ITEM = ItemStackV2(False, ARROW_ENTITY_TYPE, 1, 0, 0, False, None)
ARROW_SLOT = 9
ARROW_DAMAGE = "minecraft:arrow"


def _float32(value):
    return unpack("f", pack("f", value))[0]


def bow_damage(velocity, critical, rng):
    # PersistentProjectileEntity.onEntityHit narrows speed to a Java float.
    damage = math.ceil(2.0 * _float32(math.hypot(*velocity)))
    return damage + rng.randrange(damage // 2 + 2) if critical else damage


def _direction(yaw, pitch):
    return (-math.sin(yaw) * math.cos(pitch), -math.sin(pitch), math.cos(yaw) * math.cos(pitch))


def _first_block(scene, start, end):
    # Include the block below the sweep because a fence extends above its cell.
    ranges = [range(math.floor(min(a, b)) - (axis == 1), math.floor(max(a, b)) + 1)
              for axis, (a, b) in enumerate(zip(start, end))]
    first = None
    for cell in product(*ranges):
        block = scene.solids.get(cell)
        if block is None:
            continue
        for box in scene.geometry(block).world_boxes(cell):
            fraction = segment_box_entry(start, end, box.as_tuple())
            if fraction is not None and (first is None or fraction < first):
                first = fraction
    return first


@dataclass(slots=True)
class _PlayerArrow(_Arrow):
    critical: bool = False
    ground_tick: int | None = None


class _CowMob(_Zombie):
    __slots__ = ()
    size = COW_SIZE


class _Leader(_Zombie):
    __slots__ = ()
    size = (.6, 1.8, .6)


class PlayerBowBackend(HostileMobBackend):
    """Arrow flight shares projectile_motion with skeletons and has its own damage path."""

    def __init__(self, *args, ammo=0, seed=0, divergence=1.0, cow_track=None, leader_crossing=False,
                 target_armor=0., target_knockback_resistance=0., **kwargs):
        super().__init__(*args, seed=seed, **kwargs)
        self.ammo = ammo
        self._bow_rng = random.Random(seed)
        self._divergence = divergence
        self._player_arrows = []
        self._seen_player_arrows = set()
        self._last_damage = {}
        self._armor = target_armor
        self._knockback_resistance = target_knockback_resistance
        self._cow = None
        if cow_track is not None:
            index, original = next((i, m) for i, m in enumerate(self._mobs) if m.track_id == cow_track)
            mob = _CowMob(cow_track, original.position, health=original.health,
                          entity_type="minecraft:cow", entity_uuid=original.entity_uuid,
                          network_entity_id=original.network_entity_id)
            self._mobs[index] = mob
            self._cow = CowState(mob.position, health=mob.health)
        self._authorized_mobs = tuple(self._mobs)
        self._max_mob_health = {
            mob.track_id: COW_MAX_HEALTH if isinstance(mob, _CowMob) else max(20., mob.health) for mob in self._mobs
        }
        self._leader_crossing = leader_crossing
        self._leader = None
        self._shot_truth = {}
        self._outbound_damage = {}
        self._recorded_damage_taken = 0.
        self.truth_frames = []
        self._record_truth()

    def _draw_ticks(self):
        return self._item_use_ticks if self._drawing_bow() else 0

    def _drawing_bow(self):
        return self._use_lease is not None and self._use_lease.operation.hand == "main_hand"

    def _holding_bow(self):
        return (self._hotbar is not None and self._selected_hotbar_slot < len(self._hotbar)
                and self._hotbar[self._selected_hotbar_slot].item_id == BOW.item_id)

    def apply_sampled_operation(self, action, look_yaw, look_pitch):
        operation = None if action is None else action.operation
        if isinstance(operation, SelectHotbarV1):
            if operation.slot != self._selected_hotbar_slot:
                if self._drawing_bow():
                    self._set_use(None)
                self._selected_hotbar_slot = operation.slot
                self._player_attack_elapsed = 0
            self._attack_outcomes[(action.episode_id, action.request_sequence_id)] = (
                "pending_confirmation", "selected_locally")
            return
        if isinstance(operation, UseItemV1) and operation.hand == "main_hand":
            if self._holding_bow() and self.ammo and (self._use_lease is None or self._drawing_bow()):
                self._set_use(action)
                self._attack_outcomes[(action.episode_id, action.request_sequence_id)] = (
                    "pending_confirmation", "item_use_held")
                return
        if isinstance(operation, ReleaseUseItemV1):
            if self._drawing_bow():
                self._release_bow(look_yaw, look_pitch)
            else:
                super().apply_sampled_operation(action, look_yaw, look_pitch)
            self._attack_outcomes[(action.episode_id, action.request_sequence_id)] = (
                "pending_confirmation", "item_use_released")
            return
        if (self._drawing_bow() and action is not None
                and action.cancel_request_sequence_id == self._use_lease.request_sequence_id):
            self._release_bow(look_yaw, look_pitch)
            self._attack_outcomes[(action.episode_id, action.request_sequence_id)] = (
                "cancelled", "cancelled_by_request")
            return
        super().apply_sampled_operation(action, look_yaw, look_pitch)

    def _release_bow(self, look_yaw, look_pitch):
        strength = pull(self._item_use_ticks)
        self._set_use(None)
        if strength < .1 or self.ammo == 0:
            return
        state = self.state
        yaw = state.yaw_radians + math.radians(look_yaw)
        pitch = max(-math.pi / 2, min(math.pi / 2, state.pitch_radians + math.radians(look_pitch)))
        eye_x, eye_y, eye_z = self._eye()
        vx, vy, vz = state.velocity_blocks_per_tick
        movement = vx, 0. if state.on_ground else vy, vz
        speed = 3.0 * strength
        velocity = tuple(
            (component + .0172275 * self._divergence * (self._bow_rng.random() - self._bow_rng.random()))
            * speed + drift for component, drift in zip(_direction(yaw, pitch), movement)
        )
        self.ammo -= 1
        arrow_id = f"player-arrow-{len(self._shot_truth) + 1}"
        tick = self.movement_tick + 1
        arrow = _PlayerArrow(arrow_id, self.observer_uuid, (eye_x, eye_y - .1, eye_z),
                             velocity, 2.0, tick, critical=strength == 1.)
        self._player_arrows.append(arrow)
        self._shot_truth[arrow_id] = dict(
            uuid=arrow_id, owner_uuid=self.observer_uuid, spawn_tick=tick, first_hit_tick=None,
            first_victim_uuid=None, velocity=velocity, critical=arrow.critical,
        )

    def _expire_use(self):
        if self._drawing_bow():
            self._release_bow(0., 0.)
        else:
            super()._expire_use()

    def advance(self, movement, look_yaw=0., look_pitch=0.):
        if self._drawing_bow() and (
                self._use_samples_left == 0 or self.clock[0] >= self._use_lease.deadline_monotonic_ns):
            self._release_bow(look_yaw, look_pitch)
        super().advance(movement, look_yaw, look_pitch)
        self._advance_player_arrows()
        if self._draw_ticks() >= 5 and self._leader_crossing and self._leader is None:
            # The fixture teleports after the launch threshold so an ordinary release would fire.
            eye_x, eye_y, eye_z = self._eye()
            dx, dy, dz = _direction(self.state.yaw_radians, self.state.pitch_radians)
            self._leader = _Leader(
                "leader", (eye_x + dx * 2.5, eye_y + dy * 2.5 - .9, eye_z + dz * 2.5),
                entity_type="minecraft:player", entity_uuid=str(uuid5(NAMESPACE_OID, "leader")),
                on_ground=False,
            )
            self._mobs.append(self._leader)
        self._record_truth()

    def _advance_special_mob(self, mob, tick, player_box):
        if mob is self._leader:
            # The teleported leader holds still under the fixture's slow-falling effect.
            dx, dy, dz = mob.impulse
            desired = dx, dy - (.08 if dy > 0. else .01), dz
            obstacles = self._nearby_mob_collisions(mob, 0.) + [player_box]
            mob.position, mob.velocity = _move(mob.position, mob.size, desired, obstacles)
            mob.on_ground = desired[1] < mob.velocity[1]
            mob.impulse = tuple(v * drag for v, drag in zip(mob.velocity, (.91, .98, .91)))
            mob.hurt, mob.immunity = max(0, mob.hurt - 1), max(0, mob.immunity - 1)
            return True
        if self._cow is None or mob.entity_type != "minecraft:cow":
            return False
        cow = self._cow
        cow.position, cow.impulse = mob.position, mob.impulse
        cow.health, cow.hurt, cow.immunity = mob.health, mob.hurt, mob.immunity
        obstacles = self._nearby_mob_collisions(mob, .36) + [player_box]
        step_cow(cow, tick, obstacles, self.scene, self._bow_rng)
        mob.position, mob.velocity, mob.impulse = cow.position, cow.velocity, cow.impulse
        mob.hurt, mob.immunity = cow.hurt, cow.immunity
        mob.on_ground = abs(cow.impulse[1]) < EPS
        return True

    def _start_cow_panic(self, mob, tick):
        if self._cow is not None and mob.entity_type == "minecraft:cow":
            self._cow.panic_until_tick = tick + COW_PANIC_DURATION_TICKS

    def _mob_max_health(self, mob):
        return self._max_mob_health.get(mob.track_id, 20.)

    def _apply_player_hit(self, mob, damage, cooldown, attacker_pos, request_sequence_id, tick):
        previous_health = mob.health
        super()._apply_player_hit(mob, damage, cooldown, attacker_pos, request_sequence_id, tick)
        if mob.health < previous_health:
            self._last_damage[mob.track_id] = damage
            self._start_cow_panic(mob, tick)
            self._record_damage(mob, previous_health)
            if self.truth_frames[-1]["world_tick"] == tick:
                self._record_truth(replace_frame=True)

    def _damage_mob(self, victim, amount, source_position, source_track, damage_type):
        damage = super()._damage_mob(victim, amount, source_position, source_track, damage_type)
        if damage:
            self._last_damage[victim.track_id] = amount
        return damage

    def _advance_player_arrows(self):
        tick = self.movement_tick
        active = []
        for arrow in self._player_arrows:
            if arrow.ground_tick is not None:
                if tick - arrow.ground_tick < 1200:
                    active.append(arrow)
                continue
            end, velocity = arrow_step(arrow.position, arrow.velocity)
            block = _first_block(self.scene, arrow.position, end)
            hit = None
            for mob in self._mobs:
                if mob.removed or mob.health <= 0:
                    continue
                fraction = arrow_hit_fraction(arrow.position, end, _box(mob.position, mob.size).as_tuple())
                if (fraction is not None and (block is None or fraction <= block)
                        and (hit is None or fraction < hit[0])):
                    hit = fraction, mob
            if hit is not None:
                _, mob = hit
                truth = self._shot_truth[arrow.track_id]
                truth.update(last_hit_tick=tick, victim_uuid=mob.entity_uuid, victim_type=mob.entity_type)
                if truth["first_hit_tick"] is None:
                    truth.update(first_hit_tick=tick, first_victim_uuid=mob.entity_uuid)
                if self._arrow_damage(mob, arrow, tick):
                    continue
                # SIMPLE deflection (-.5), then PersistentProjectileEntity scales by .2.
                bounced = tuple(-.1 * v for v in arrow.velocity)
                if sum(v * v for v in bounced) < 1e-7:
                    continue
                end, velocity = arrow_step(arrow.position, bounced)
            elif block is not None:
                arrow.position = tuple(p + v * block for p, v in zip(arrow.position, arrow.velocity))
                arrow.ground_tick = tick
                active.append(arrow)
                continue
            if end[1] >= -64.:
                arrow.position, arrow.velocity = end, velocity
                active.append(arrow)
        self._player_arrows = active

    def _arrow_damage(self, mob, arrow, tick):
        raw = bow_damage(arrow.velocity, arrow.critical, self._bow_rng)
        fresh = mob.immunity == 0
        last = self._last_damage.get(mob.track_id, 0.)
        damage = raw if fresh else raw - last
        if damage <= 0:
            return False
        self._last_damage[mob.track_id] = raw
        armor = self._armor if mob in self._authorized_mobs else 0.
        previous_health = mob.health
        mob.health = max(0., mob.health - armor_reduced_damage(damage, armor))
        self._record_damage(mob, previous_health)
        self._start_cow_panic(mob, tick)
        if fresh:
            mob.hurt = mob.immunity = 10
            vx, _, vz = arrow.velocity
            if vx * vx + vz * vz < 1e-5:
                angle = self._bow_rng.uniform(0, 2 * math.pi)
                vx, vz = math.cos(angle), math.sin(angle)
            resistance = self._knockback_resistance if mob in self._authorized_mobs else 0.
            x, y, z = mob.position
            knock_back_zombie(mob, (x - vx, y, z - vz), strength=.4000000059604645 * (1 - resistance))
            # Fabric resolves both packet IDs through the visual entity index.
            if mob.track_id in self._seen_mobs and mob.track_id not in self.client_unloaded_mobs:
                direct = arrow.track_id if arrow.track_id in self._seen_player_arrows else None
                self._damage_events.append(DamageEventV3(
                    len(self._damage_events) + 1, 100 + self.sequence,
                    False, mob.track_id, ARROW_DAMAGE, True, True, None, True, False, direct,
                ))
        return True

    def observation(self, **kwargs):
        snapshot = super().observation(**kwargs)
        inventory = snapshot.inventory
        if inventory.value is not None:
            main = list(inventory.value.main)
            main[ARROW_SLOT] = replace(ARROW_ITEM, count=self.ammo) if self.ammo else EMPTY
            snapshot = replace(snapshot, inventory=replace(inventory, value=replace(inventory.value, main=tuple(main))))
        perception = snapshot.perception
        entities = perception.value.visible_entities
        if self._leader is not None:
            entities = tuple(replace(entity, display_name="MC2PLeader")
                             if entity.track_id == self._leader.track_id else entity for entity in entities)
        own = self.state.position
        velocity = self.state.velocity_blocks_per_tick
        arrows = tuple(VisibleEntityV2(
            arrow.track_id, ARROW_ENTITY_TYPE, None,
            Vec3V0(*(p - x for p, x in zip(arrow.position, own))),
            Vec3V0(*(v - x for v, x in zip(arrow.velocity, velocity))),
            0., 0., Vec3V0(*arrow.size), "standing", False, (),
        ) for arrow in self._player_arrows if self._arrow_visible(arrow))
        if arrows or entities is not perception.value.visible_entities:
            self._seen_player_arrows.update(arrow.track_id for arrow in arrows)
            visible = sorted((*entities, *arrows), key=lambda entity: (
                sum(v * v for v in (entity.relative_position.x, entity.relative_position.y, entity.relative_position.z)),
                entity.entity_type, entity.track_id,
            ))
            snapshot = replace(snapshot, perception=replace(
                perception, value=replace(perception.value, visible_entities=tuple(visible))))
        return snapshot

    def _record_damage(self, mob, previous_health):
        total, killed = self._outbound_damage.get(mob.entity_uuid, (0., False))
        self._outbound_damage[mob.entity_uuid] = (total + previous_health - mob.health, killed or mob.health == 0.)

    def _record_truth(self, *, replace_frame=False):
        targets = []
        previous = (self.truth_frames[-1]["ranged_shot"]["targets"] if replace_frame else ())
        previously_recorded = {target["uuid"]: target for target in previous}
        for mob in self._authorized_mobs:
            caused, killed = self._outbound_damage.get(mob.entity_uuid, (0., False))
            prior = previously_recorded.get(mob.entity_uuid)
            if prior is not None:
                caused += prior["damage_from_robot"]
                killed |= prior["killed_by_robot"]
            targets.append(dict(uuid=mob.entity_uuid, health=mob.health,
                                damage_from_robot=caused, killed_by_robot=killed))
        self._outbound_damage.clear()
        robot_damage = self.damage_taken - self._recorded_damage_taken
        self._recorded_damage_taken = self.damage_taken
        if replace_frame:
            robot_damage += sum(hit["health_lost"] for hit in self.truth_frames.pop()["robot_damage"])
        self.truth_frames.append(dict(
            world_tick=self.movement_tick,
            robot=dict(uuid=self.observer_uuid, health=self.health),
            robot_damage=[dict(health_lost=robot_damage)] if robot_damage > 0. else [],
            ranged_shot=dict(
                targets=targets, bow_draw_ticks=self._draw_ticks(),
                selected_slot=self._selected_hotbar_slot, leader_crossed=self._leader is not None,
            ),
            arrows=[row.copy() for row in self._shot_truth.values()
                    if self.movement_tick in (row["spawn_tick"], row.get("last_hit_tick"))],
        ))


class PlayerCrossbowBackend(PlayerBowBackend):
    """Main-hand unenchanted crossbow use, with the existing player arrow flight."""

    def __init__(self, *args, blocking_leader=None, leader_clear_tick=None, **kwargs):
        self._profile = ranged_profile_for(CROSSBOW_ITEM)
        assert self._profile is not None
        self._leader_clear_tick = leader_clear_tick
        super().__init__(*args, **kwargs)
        if blocking_leader is not None:
            self._leader = _Leader(
                "leader", blocking_leader, entity_type="minecraft:player",
                entity_uuid=str(uuid5(NAMESPACE_OID, "leader")),
            )
            self._mobs.append(self._leader)
            self._record_truth(replace_frame=True)

    def _held_crossbow(self):
        if self._selected_hotbar_slot < len(self._hotbar):
            stack = self._hotbar[self._selected_hotbar_slot]
            if stack.item_id == CROSSBOW_ITEM:
                return stack
        return None

    def _drawing_bow(self):
        return self._holding_bow() and super()._drawing_bow()

    def _loading_crossbow(self):
        return self._held_crossbow() is not None and super()._drawing_bow()

    def _set_charge(self, count):
        slots = list(self._hotbar)
        slots[self._selected_hotbar_slot] = replace(self._held_crossbow(), charged_projectile_count=count)
        self._hotbar = tuple(slots)

    def apply_sampled_operation(self, action, look_yaw, look_pitch):
        operation = None if action is None else action.operation
        loading = self._loading_crossbow()
        if isinstance(operation, UseItemV1) and operation.hand == "main_hand":
            crossbow = self._held_crossbow()
            if crossbow is not None and (self._use_lease is None or loading):
                if crossbow_loaded(crossbow):
                    self._fire_crossbow(look_yaw, look_pitch)
                    receipt = "executed", "item_used_instant"
                elif self.ammo:
                    self._set_use(action)
                    receipt = "pending_confirmation", "item_use_held"
                else:
                    receipt = "operation_rejected", "item_use_not_started"
                self._attack_outcomes[(action.episode_id, action.request_sequence_id)] = receipt
                return
        if loading and action is not None:
            if isinstance(operation, SelectHotbarV1) and operation.slot != self._selected_hotbar_slot:
                self._set_use(None)
            elif isinstance(operation, ReleaseUseItemV1):
                self._finish_crossbow_load()
            elif action.cancel_request_sequence_id == self._use_lease.request_sequence_id:
                self._finish_crossbow_load()
                self._attack_outcomes[(action.episode_id, action.request_sequence_id)] = (
                    "cancelled", "cancelled_by_request")
                return
        super().apply_sampled_operation(action, look_yaw, look_pitch)

    def _finish_crossbow_load(self):
        if self._item_use_ticks >= self._profile.full_draw_ticks and self.ammo:
            self._set_charge(1)
            self.ammo -= 1
        self._set_use(None)

    def _fire_crossbow(self, look_yaw, look_pitch):
        yaw = self.state.yaw_radians + math.radians(look_yaw)
        pitch = max(-math.pi / 2, min(math.pi / 2, self.state.pitch_radians + math.radians(look_pitch)))
        eye_x, eye_y, eye_z = self._eye()
        speed = _float32(self._profile.full_launch_speed)
        velocity = tuple(
            (component + .0172275 * self._divergence * (self._bow_rng.random() - self._bow_rng.random())) * speed
            for component in _direction(yaw, pitch)
        )
        self._set_charge(0)
        arrow_id = f"player-arrow-{len(self._shot_truth) + 1}"
        tick = self.movement_tick + 1
        arrow = _PlayerArrow(arrow_id, self.observer_uuid, (eye_x, eye_y - _float32(.1), eye_z),
                             velocity, self._profile.base_damage, tick, critical=True)
        self._player_arrows.append(arrow)
        self._shot_truth[arrow_id] = dict(
            uuid=arrow_id, owner_uuid=self.observer_uuid, spawn_tick=tick, first_hit_tick=None,
            first_victim_uuid=None, velocity=velocity, critical=True, weapon_item_id=CROSSBOW_ITEM,
        )

    def _expire_use(self):
        if self._loading_crossbow():
            self._finish_crossbow_load()
        else:
            super()._expire_use()

    def advance(self, movement, look_yaw=0., look_pitch=0.):
        if self._loading_crossbow() and (
                self._use_samples_left == 0 or self.clock[0] >= self._use_lease.deadline_monotonic_ns):
            self._expire_use()
        if self.movement_tick == self._leader_clear_tick:
            self._leader.removed = True
        super().advance(movement, look_yaw, look_pitch)

    def observation(self, **kwargs):
        snapshot = super().observation(**kwargs)
        if self._loading_crossbow():
            duration = self._profile.full_draw_ticks + CROSSBOW_USE_GRACE_TICKS
            own = replace(snapshot.self_state.value, item_use_ticks_remaining=max(0, duration - self._item_use_ticks))
            snapshot = replace(snapshot, self_state=replace(snapshot.self_state, value=own))
        return snapshot

    def _record_truth(self, *, replace_frame=False):
        super()._record_truth(replace_frame=replace_frame)
        self.truth_frames[-1]["ranged_shot"]["crossbow_charges"] = {
            str(slot): stack.charged_projectile_count for slot, stack in enumerate(self._hotbar)
            if stack.item_id == CROSSBOW_ITEM
        }

