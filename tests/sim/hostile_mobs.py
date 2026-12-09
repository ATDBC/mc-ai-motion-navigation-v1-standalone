"""Opt-in hostile mob fixture; no production controller imports this module.

The default straight-line pursuer has swept box collision, melee, and knockback.
An optional independent land-navigation fixture adds routes, steps, and jumps.
Spawn bonuses, armor, and mob AI target acquisition are absent. Positions and
AI state stay in this simulator. Actors
receive filtered vision and, when injected, the separate server-aggro facts.

Vanilla constants were checked with javap against the locally cached Minecraft
1.21 mapped jar (see .tmp/codex-T136/sim-parameters.txt). In particular, movement
attribute 0.23 is NOT a speed in blocks/tick. The kinematic speed and impulse
decay below are provisional and require Fabric calibration.
"""
from __future__ import annotations

from dataclasses import dataclass, replace
import math
import random
from uuid import NAMESPACE_OID, uuid5

from mc2p.contracts.action_v1 import AttackEntityV1, MovementV1, ReleaseUseItemV1, UseItemV1
from mc2p.contracts.observation import Vec3V0
from mc2p.contracts.observation_v2 import ItemStackV2, ObservationGroupV2, VisibleEntityV2, VisibleItemV2
from mc2p.contracts.observation_v3 import (
    MAX_HEARD_SOUNDS_V3, DamageEventV3, HeardSoundV3, SelfBlockEventV3,
    TargetingStateV3, TrackedEntityStateV3,
)
from mc2p.contracts.server_aggro import SERVER_AGGRO_ENTITY_TYPES
from mc2p.motion_nav.hand import blocking_profile_for, draw_item_id, faces_damage, movement_restriction
from mc2p.motion_nav.world_model import Aabb
from mc2p.skills.combat_tactics import ITEM_USE_SERVER_LAG_TICKS, species_profile_for
from mc2p.skills.projectile_motion import ARROW_ENTITY_TYPE, arrow_hit_fraction, arrow_step
from mc2p.skills.threat_assessment import explosion_damage
from tests.sim.backend import CalculatorBackend
from mc2p.perception.heard_sound import quantize_sound
from mc2p.perception.sound_profile import SOUND_PROFILES

EPS = 1e-9
ZOMBIE_SIZE = (.6, 1.95, .6)
CREEPER_TYPE = "minecraft:creeper"
CREEPER_PROFILE = species_profile_for(CREEPER_TYPE)
CREEPER_SIZE = (.6, 1.7, .6)
# Vanilla Minecraft 1.21 LivingEntity.travel / getOffGroundSpeed / takeKnockback
# constants verified via javap on minecraft-merged 1.21+build.9-v2 yarn jar.
VANILLA_GRAVITY = .08
VANILLA_Y_DRAG = .9800000190734863
VANILLA_AIR_HORIZONTAL_DRAG = .91
VANILLA_GROUND_SLIPPERINESS = .6
VANILLA_GROUND_DRAG = VANILLA_GROUND_SLIPPERINESS * VANILLA_AIR_HORIZONTAL_DRAG
VANILLA_OFF_GROUND_SPEED = .02
VANILLA_GROUND_REST_VY = -VANILLA_GRAVITY * VANILLA_Y_DRAG
# The explicit transparent entries from SurfaceVisibilityRules.java, profile 4.
# Keep collision separate: seeing a zombie through glass does not permit a hit.
_SEE_THROUGH = frozenset({
    "minecraft:glass", "minecraft:glass_pane", "minecraft:tinted_glass", "minecraft:cobweb",
    "minecraft:short_grass", "minecraft:tall_grass", "minecraft:fern", "minecraft:large_fern",
    "minecraft:dead_bush", "minecraft:dandelion", "minecraft:poppy", "minecraft:vine",
    "minecraft:glow_lichen", "minecraft:seagrass", "minecraft:tall_seagrass", "minecraft:kelp",
    "minecraft:kelp_plant", "minecraft:sugar_cane", "minecraft:ice", "minecraft:frosted_ice",
    "minecraft:wheat", "minecraft:carrots", "minecraft:potatoes", "minecraft:beetroots",
    "minecraft:nether_wart", "minecraft:cocoa",
})


_IGNITION_SOUND = next(profile for profile in SOUND_PROFILES.values()
                       if profile.meaning == "creeper_ignition")


def _see_through(block_id):
    block_id = block_id.partition("[")[0]
    plant = (not block_id.startswith("minecraft:potted_") and block_id.endswith(
        ("_sapling", "_tulip", "_mushroom", "_roots", "_fungus", "_flower", "_bush")))
    return block_id in _SEE_THROUGH or block_id.endswith(("_stained_glass", "_stained_glass_pane")) or plant


@dataclass(frozen=True, slots=True)
class ZombieParameters:
    """Normal difficulty, unarmed adult; impulse magnitudes are velocity units."""
    name: str = "nominal_pending_fabric_calibration"
    movement_speed_attribute: float = .23000000417232513
    speed_blocks_per_tick: float = .115
    melee_expansion_blocks: float = math.sqrt(2.0399999618530273) - .6000000238418579
    attack_cooldown_ticks: int = 20
    damage_points: float = 3.
    player_knockback: float = .4
    zombie_knockback: float = .4
    aggro_range_blocks: float = 35.
    knockback_horizontal_retention: float = .6
    navigation_mode: str = "straight"

    def __post_init__(self):
        if self.navigation_mode not in {"straight", "path"}:
            raise ValueError("navigation mode must be straight or path")
        for key in ("movement_speed_attribute", "speed_blocks_per_tick", "melee_expansion_blocks",
                    "damage_points", "player_knockback", "zombie_knockback", "aggro_range_blocks"):
            if not math.isfinite(getattr(self, key)) or getattr(self, key) < 0:
                raise ValueError(f"invalid zombie parameter: {key}")
        if type(self.attack_cooldown_ticks) is not int or self.attack_cooldown_ticks <= 0:
            raise ValueError("attack cooldown must be a positive integer")
        if not 0 <= self.knockback_horizontal_retention < 1:
            raise ValueError("invalid knockback retention")


NOMINAL = ZombieParameters()
ROBUST = replace(NOMINAL, name="robust_faster_weaker_received_knockback",
                 speed_blocks_per_tick=.145, zombie_knockback=.24)


@dataclass(frozen=True, slots=True)
class ZombieSpawn:
    track_id: str
    position: tuple[float, float, float]
    aggro: bool = True
    entity_uuid: str | None = None
    network_entity_id: int | None = None
    initial_health: float = 20.0


@dataclass(frozen=True, slots=True)
class CreeperSpawn(ZombieSpawn):
    fuse: int = 0
    charged: bool = False
    forced_ignition: bool = False


@dataclass(frozen=True, slots=True, kw_only=True)
class RangedMobSpawn(ZombieSpawn):
    profile_id: str
    initial_health: float | None = None
    stationary: bool = False
    acquire_by_sight: bool = False


@dataclass(frozen=True, slots=True)
class ZombieTruth:
    """TEST_ORACLE only: never insert this object in an actor observation."""
    track_id: str
    position: tuple[float, float, float]
    velocity: tuple[float, float, float]
    bounding_box_size: tuple[float, float, float]
    aggro: bool
    health: float
    attack_cooldown_ticks: int
    touching_player: bool


@dataclass(slots=True)
class _Zombie:
    track_id: str
    position: tuple[float, float, float]
    velocity: tuple[float, float, float] = (0., 0., 0.)
    impulse: tuple[float, float, float] = (0., 0., 0.)
    on_ground: bool = True
    health: float = 20.
    cooldown: int = 0
    hurt: int = 0
    immunity: int = 0
    entity_uuid: str = ""
    network_entity_id: int = 0
    current_target_uuid: str | None = None
    entity_type: str = "minecraft:zombie"
    removed: bool = False
    adult: bool = True
    death_ticks: int = 0
    size = ZOMBIE_SIZE


@dataclass(slots=True)
class _Creeper(_Zombie):
    entity_type: str = CREEPER_TYPE
    fuse: int = 0
    swell_direction: int = -1
    charged: bool = False
    forced_ignition: bool = False
    size = CREEPER_SIZE

    def visible_swell(self):
        return dict(
            creeper_swell_direction=self.swell_direction,
            creeper_swell_progress=min(1.0, self.fuse / (CREEPER_PROFILE.explosion.fuse_ticks - 2)),
            creeper_charged=self.charged,
        )


@dataclass(slots=True)
class _RangedMob(_Zombie):
    draw_started: int | None = None
    sight_ticks: int = 0
    strafe_ticks: int = -1
    clockwise: bool = False
    backing: bool = False
    stationary: bool = False
    acquire_by_sight: bool = False
    size = (.6, 1.99, .6)

    def use_fields(self, drawing=None):
        if drawing is None:
            drawing = self.draw_started is not None
        return dict(using_item=drawing, active_hand="main_hand" if drawing else None)


@dataclass(slots=True)
class _Arrow:
    track_id: str
    shooter: str
    position: tuple[float, float, float]
    velocity: tuple[float, float, float]
    damage_coefficient: float
    spawn_tick: int
    size = (.5, .5, .5)


def _spawn_mob(spawn):
    common = dict(health=spawn.initial_health)
    if isinstance(spawn, CreeperSpawn):
        return _Creeper(spawn.track_id, spawn.position, **common, fuse=spawn.fuse,
                        swell_direction=1 if spawn.fuse else -1, charged=spawn.charged,
                        forced_ignition=spawn.forced_ignition)
    if isinstance(spawn, RangedMobSpawn):
        profile = species_profile_for(spawn.profile_id)
        health = profile.max_health_points if spawn.initial_health is None else spawn.initial_health
        return _RangedMob(spawn.track_id, spawn.position, health=health, entity_type=spawn.profile_id,
                          stationary=spawn.stationary, acquire_by_sight=spawn.acquire_by_sight)
    return _Zombie(spawn.track_id, spawn.position, **common)


def _box(position, size):
    x, y, z = position
    w, h, d = size
    return Aabb(x-w/2, y, z-d/2, x+w/2, y+h, z+d/2)


def _touching(a, b):
    return all(a.as_tuple()[i] <= b.as_tuple()[i+3] + EPS
               and b.as_tuple()[i] <= a.as_tuple()[i+3] + EPS for i in range(3))


def _move(position, size, delta, obstacles):
    """Clip a swept box on Y/X/Z; no step-up or navigation around obstacles."""
    point = list(position)
    actual = [0., 0., 0.]
    for axis in (1, 0, 2):
        box = _box(tuple(point), size).as_tuple()
        movement = delta[axis]
        others = [i for i in range(3) if i != axis]
        for obstacle in obstacles:
            other = obstacle.as_tuple()
            if not all(box[i] < other[i+3] - EPS and box[i+3] > other[i] + EPS for i in others):
                continue
            if movement > 0 and box[axis+3] <= other[axis] + EPS:
                movement = min(movement, max(0., other[axis] - box[axis+3]))
            elif movement < 0 and box[axis] >= other[axis+3] - EPS:
                movement = max(movement, min(0., other[axis+3] - box[axis]))
        point[axis] += movement
        actual[axis] = movement
    return tuple(point), tuple(actual)


@dataclass(frozen=True, slots=True)
class ZombieStepResult:
    """Single-tick outcome of stepping one adult zombie."""
    displacement: tuple[float, float, float]
    body_contact: bool
    in_attack_range: bool
    attack_opportunity: bool
    attack_succeeded: bool
    player_impulse: tuple[float, float, float]
    knockback_direction: tuple[float, float]


def knock_back_zombie(
    mob: _Zombie,
    attacker_position: tuple[float, float, float],
    parameters: ZombieParameters = NOMINAL,
    *,
    strength: float | None = None,
) -> tuple[float, float, float]:
    """Apply vanilla LivingEntity.takeKnockback away from attacker_position."""
    kb = parameters.zombie_knockback if strength is None else strength
    if kb <= 0.:
        return mob.impulse
    dx, dz = mob.position[0] - attacker_position[0], mob.position[2] - attacker_position[2]
    length = math.hypot(dx, dz)
    away = (dx / length, dz / length) if length > EPS else (0., 1.)
    has_horiz_impulse = abs(mob.impulse[0]) > EPS or abs(mob.impulse[2]) > EPS
    vx = mob.impulse[0] if has_horiz_impulse else mob.velocity[0]
    vz = mob.impulse[2] if has_horiz_impulse else mob.velocity[2]
    vy = (VANILLA_GROUND_REST_VY
          if mob.on_ground and abs(mob.impulse[1]) < EPS else mob.impulse[1])
    mob.impulse = (
        vx / 2. + away[0] * kb,
        min(.4, vy / 2. + kb) if mob.on_ground else vy,
        vz / 2. + away[1] * kb,
    )
    return mob.impulse


def step_zombie(
    mob: _Zombie,
    player_box_before: Aabb,
    player_position_before: tuple[float, float, float],
    player_on_ground: bool,
    parameters: ZombieParameters,
    obstacles,
    tick: int,
    *,
    pursuing: bool = True,
    player_eye: tuple[float, float, float] | None = None,
    unobstructed=None,
    navigation=None,
    player_alive: bool = True,
    player_immunity: int = 0,
    melee: bool = True,
    strafe_direction: tuple[float, float] | None = None,
) -> ZombieStepResult:
    """Advance one live adult zombie by a single movement tick.

    Grounded walking keeps the existing kinematic chase/navigation model.
    Knockback launch and airborne/falling ticks follow Minecraft 1.21
    LivingEntity.travel bytecode: move before gravity and drag, pre-move
    isOnGround chooses drag (0.546 on launch tick, 0.91 airborne), airborne
    propulsion is 0.02 * movement_speed_attribute (no ground chase), and
    vertical velocity updates as (vy - 0.08) * 0.9800000190734863.
    """
    mob.hurt, mob.immunity = max(0, mob.hurt - 1), max(0, mob.immunity - 1)
    mob.cooldown = max(0, mob.cooldown - 1)
    dx, dz = player_position_before[0] - mob.position[0], player_position_before[2] - mob.position[2]
    distance = math.hypot(dx, dz)
    has_impulse = any(abs(v) > EPS for v in mob.impulse)
    if mob.on_ground and not has_impulse:
        speed = parameters.speed_blocks_per_tick if pursuing and distance > EPS else 0.
        chase = ((dx / distance * speed, dz / distance * speed) if distance > EPS else (0., 0.))
        if strafe_direction is not None:
            chase = tuple(speed * axis for axis in strafe_direction)
        delta = (chase[0], -VANILLA_GRAVITY, chase[1])
        if navigation is None or not pursuing or strafe_direction is not None:
            mob.position, actual = _move(mob.position, mob.size, delta, obstacles)
        else:
            mob.position, actual, delta = navigation.move(
                mob, player_position_before, tick, speed, obstacles, _move, mob.size)
        mob.velocity = actual
        landed = delta[1] <= 0. and abs(actual[1] - delta[1]) >= EPS
        if landed:
            mob.on_ground = True
            mob.impulse = (0., 0., 0.)
        else:
            mob.on_ground = False
            vy_after = actual[1] if abs(actual[1] - delta[1]) < EPS else 0.
            mob.impulse = (
                actual[0] * VANILLA_GROUND_DRAG if abs(actual[0] - delta[0]) < EPS else 0.,
                (vy_after - VANILLA_GRAVITY) * VANILLA_Y_DRAG,
                actual[2] * VANILLA_GROUND_DRAG if abs(actual[2] - delta[2]) < EPS else 0.,
            )
    else:
        was_on_ground = mob.on_ground
        drag = VANILLA_GROUND_DRAG if was_on_ground else VANILLA_AIR_HORIZONTAL_DRAG
        accel = ((parameters.movement_speed_attribute ** 2 if was_on_ground
                  else VANILLA_OFF_GROUND_SPEED * parameters.movement_speed_attribute)
                 if pursuing and distance > EPS else 0.)
        push = ((dx / distance * accel, dz / distance * accel) if distance > EPS else (0., 0.))
        if strafe_direction is not None:
            push = tuple(accel * axis for axis in strafe_direction)
        delta = (mob.impulse[0] + push[0], mob.impulse[1], mob.impulse[2] + push[1])
        mob.position, actual = _move(mob.position, mob.size, delta, obstacles)
        mob.velocity = actual
        landed = delta[1] <= 0. and abs(actual[1] - delta[1]) >= EPS
        if landed:
            mob.on_ground = True
            mob.impulse = (0., 0., 0.)
        else:
            mob.on_ground = False
            vy_after = actual[1] if abs(actual[1] - delta[1]) < EPS else 0.
            mob.impulse = (
                actual[0] * drag if abs(actual[0] - delta[0]) < EPS else 0.,
                (vy_after - VANILLA_GRAVITY) * VANILLA_Y_DRAG,
                actual[2] * drag if abs(actual[2] - delta[2]) < EPS else 0.,
            )
    box = _box(mob.position, mob.size)
    body_contact = _touching(box, player_box_before)
    if not melee:
        return ZombieStepResult(actual, body_contact, False, False, False, (0., 0., 0.), (0., 0.))
    expansion = parameters.melee_expansion_blocks
    attack_box = Aabb(box.min_x - expansion, box.min_y, box.min_z - expansion,
                      box.max_x + expansion, box.max_y, box.max_z + expansion)
    in_range = all(attack_box.as_tuple()[i] < player_box_before.as_tuple()[i + 3]
                   and attack_box.as_tuple()[i + 3] > player_box_before.as_tuple()[i] for i in range(3))
    eye = ((player_position_before[0], player_position_before[1] + 1.62, player_position_before[2])
           if player_eye is None else player_eye)
    los_ok = True if unobstructed is None else unobstructed(
        (mob.position[0], mob.position[1] + 1.74, mob.position[2]), eye)
    opportunity = pursuing and in_range and los_ok
    attack_succeeded = False
    impulse = (0., 0., 0.)
    away = (0., 0.)
    if opportunity and mob.cooldown == 0 and player_alive:
        mob.cooldown = parameters.attack_cooldown_ticks
        if player_immunity == 0:
            attack_succeeded = True
            strength = parameters.player_knockback
            dx = player_position_before[0] - mob.position[0]
            dz = player_position_before[2] - mob.position[2]
            length = math.hypot(dx, dz)
            away = (dx / length, dz / length) if length > EPS else (0., -1.)
            impulse = (away[0] * strength, min(.4, strength) if player_on_ground else 0., away[1] * strength)
    return ZombieStepResult(
        displacement=actual,
        body_contact=body_contact,
        in_attack_range=in_range,
        attack_opportunity=opportunity,
        attack_succeeded=attack_succeeded,
        player_impulse=impulse,
        knockback_direction=away,
    )


class HostileMobBackend(CalculatorBackend):
    def __init__(self, clock, scene, start, yaw_degrees=0., *, mobs=(),
                 parameters=NOMINAL, player_attack_speed=4., player_attack_damage=1.,
                 server_aggro_queue=None, hotbar=None, selected_hotbar_slot=0,
                 attack_confirmation_delay_ticks=0,
                 delayed_attack_tracks=None, mob_target_override=None,
                 sword_sweep=False, death_animation_ticks=0, offhand=None, seed=0,
                 fabric_use_timing=False, old_use_lease=False, arrow_retaliation="none", **kwargs):
        if not math.isfinite(player_attack_speed) or player_attack_speed <= 0:
            raise ValueError("player attack speed must be positive")
        if not math.isfinite(player_attack_damage) or player_attack_damage < 0:
            raise ValueError("player attack damage must be nonnegative")
        if len({m.track_id for m in mobs}) != len(mobs) or len(mobs) > 64:
            raise ValueError("zombie identities must be unique; maximum 64")
        if type(attack_confirmation_delay_ticks) is not int or attack_confirmation_delay_ticks < 0:
            raise ValueError("attack confirmation delay must be a nonnegative int")
        if type(death_animation_ticks) is not int or death_animation_ticks < 0:
            raise ValueError("death animation ticks must be a nonnegative int")
        self.parameters = parameters
        if parameters.navigation_mode == "path":
            from tests.sim.mob_pathfinding import PathNavigation
            self._navigation = PathNavigation(scene)
        else:
            self._navigation = None
        self.player_attack_speed = player_attack_speed
        self.player_attack_damage = player_attack_damage
        self._player_attack_elapsed = math.ceil(20 / player_attack_speed)
        self._mobs = [_spawn_mob(m) for m in mobs]
        self._explosive_parameters = replace(
            parameters, movement_speed_attribute=CREEPER_PROFILE.movement_speed_attribute,
            speed_blocks_per_tick=CREEPER_PROFILE.movement_speed_blocks_per_tick,
        ) if any(isinstance(m, _Creeper) for m in self._mobs) else None
        self._sword_sweep = bool(sword_sweep)
        self._death_animation_ticks = death_animation_ticks
        from tests.sim.server_aggro import SIM_OBSERVER_UUID
        self.server_aggro_queue = server_aggro_queue
        self.observer_uuid = SIM_OBSERVER_UUID if server_aggro_queue is None else server_aggro_queue.observer_uuid
        self._seen_mobs = set()
        self.client_unloaded_mobs = set()
        for index, (spawn, mob) in enumerate(zip(mobs, self._mobs)):
            mob.entity_uuid = str(uuid5(NAMESPACE_OID, spawn.track_id)) if spawn.entity_uuid is None else spawn.entity_uuid
            mob.network_entity_id = index+1 if spawn.network_entity_id is None else spawn.network_entity_id
            mob.current_target_uuid = self.observer_uuid if spawn.aggro else None
        self._player_hurt = 0
        self._player_immunity = 0
        self._damage_events = []
        self._block_events = []
        self._arrows = []
        if arrow_retaliation not in {"none", "retaliate"}:
            raise ValueError("arrow_retaliation must be none or retaliate")
        self._arrow_retaliation = arrow_retaliation
        self._arrow_sequence = 0
        self._rng = random.Random(seed) if any(isinstance(m, _RangedMob) for m in self._mobs) else None
        self._offhand = offhand
        self._use_lease = None
        self._item_use_ticks = 0
        self._fabric_use_timing = fabric_use_timing
        self._use_renewal_grace = 0 if old_use_lease else 1
        self._server_use_changes = []
        self._server_use_hand = None
        self._server_use_ticks = 0
        self._observed_draw = {}
        self._scheduled_sounds = {}
        self._pending_sounds = {}
        self._heard_sounds = ()
        self._sound_observation = None
        self._sounds_dropped = 0
        self._submitted_attacks = {}
        self._dispatched_attacks = set()
        self._attack_outcomes = {}
        self._delayed_hits = []
        self._attack_confirmation_delay_ticks = attack_confirmation_delay_ticks
        self._delayed_attack_tracks = (
            None if delayed_attack_tracks is None else frozenset(delayed_attack_tracks)
        )
        self._mob_target_override = mob_target_override
        self._hotbar = None if hotbar is None else tuple(hotbar)
        self._selected_hotbar_slot = selected_hotbar_slot
        self._requested_entity_track_id = None
        self._field_profile = "navigation_v1"
        self.events = []
        self.attack_opportunities = []  # TEST_ORACLE, independent of attack cooldown.
        self._sampled_paths = {}
        self._mob_collision_scene = None
        self._mob_collision_cells = {}
        super().__init__(clock, scene, start, yaw_degrees, **kwargs)

    @property
    def player_attack_cooldown(self):
        # PlayerEntity.getAttackCooldownProgress(0): no half-tick render offset.
        return min(1., self._player_attack_elapsed / (20. / self.player_attack_speed))

    @property
    def test_truth(self):
        """Return copied test truth. Callers must keep it outside formal actors."""
        own = self.state.body_box
        return tuple(ZombieTruth(m.track_id, m.position, m.velocity, m.size,
                                  m.current_target_uuid == self.observer_uuid,
                                  m.health, m.cooldown, _touching(_box(m.position, m.size), own))
                     for m in self._mobs)

    def _unobstructed(self, origin, target, *, visual=False):
        distance = math.dist(origin, target)
        steps = max(1, math.ceil(distance / .025))
        # Do not skip the target cell: a zombie is not an opaque block surface.
        for i in range(steps+1):
            point = tuple(origin[j] + (target[j]-origin[j])*i/steps for j in range(3))
            block_id = self.scene.solids.get(tuple(math.floor(v) for v in point))
            if visual and block_id is not None and _see_through(block_id):
                continue
            if self._blocked(point):
                return False
        return True

    def _mob_visible(self, mob):
        eye = self._eye()
        x, y, z = mob.position
        box = _box(mob.position, mob.size).as_tuple()
        distance = math.sqrt(sum(max(box[i]-eye[i], eye[i]-box[i+3], 0.)**2
                                 for i in range(3)))
        if distance > 32.:
            return False
        if distance > 16.:
            # Match the collector's far range: center FOV, then five samples.
            if not self._in_view(eye, (x, y+.975, z)):
                return False
            points = ((x, y+.975, z), (x, y+1.95*.85, z), (x, y, z),
                      (x-.299, y+.975, z), (x+.299, y+.975, z))
            return any(self._unobstructed(eye, p, visual=True) for p in points)
        # Conservative near-field sampling of the body, not the Java surface
        # solver: narrow exposed slivers may be missed. Never infer aggro sight.
        heights = (.1, .975, 1.85) if mob.size == ZOMBIE_SIZE else (.1, .85, 1.6)
        points = [(x+dx, y+dy, z+dz) for dx in (-.29, 0., .29)
                  for dy in heights for dz in (-.29, 0., .29)]
        return any(self._in_view(eye, p) and self._unobstructed(eye, p, visual=True) for p in points)

    def _arrow_visible(self, arrow):
        eye = self._eye()
        return (math.dist(eye, arrow.position) <= 32 and self._in_view(eye, arrow.position)
                and self._unobstructed(eye, arrow.position, visual=True))

    def _ray_target(self):
        eye = self._eye()
        yaw, pitch = self.state.yaw_radians, self.state.pitch_radians
        direction = (-math.sin(yaw)*math.cos(pitch), -math.sin(pitch),
                     math.cos(yaw)*math.cos(pitch))
        hits = []
        for mob in self._mobs:
            if mob.removed or mob.track_id in self.client_unloaded_mobs:
                continue
            if mob.health <= 0:
                if self._death_animation_ticks > 0:
                    mob.hurt = max(0, mob.hurt - 1)
                    mob.death_ticks += 1
                    if mob.death_ticks > self._death_animation_ticks:
                        mob.removed = True
                continue
            box = _box(mob.position, mob.size).as_tuple()
            near, far = 0., 3.
            for i in range(3):
                if abs(direction[i]) < 1e-12:
                    if not box[i] <= eye[i] <= box[i+3]:
                        far = -1.
                        break
                else:
                    lo, hi = sorted(((box[i]-eye[i])/direction[i],
                                     (box[i+3]-eye[i])/direction[i]))
                    near, far = max(near, lo), min(far, hi)
            if near <= far:
                point = tuple(eye[i]+direction[i]*near for i in range(3))
                if self._unobstructed(eye, point) and self._mob_visible(mob):
                    hits.append((near, mob.track_id, point, mob))
        return min(hits, key=lambda h: (h[0], h[1])) if hits else None

    def _ranged_use_fields(self, mob):
        return mob.use_fields(self._observed_draw.get(mob.track_id, False)
                              if self._fabric_use_timing else None)

    def _mob_max_health(self, mob):
        return 20.

    def observation(self, **kwargs):
        snapshot = super().observation(**kwargs)
        sound_observation = self.sequence, self.movement_tick
        if sound_observation != self._sound_observation:
            self._sound_observation = sound_observation
            self._heard_sounds = tuple(self._pending_sounds.values())
            self._heard_sounds_dropped = self._sounds_dropped
            self._pending_sounds.clear()
        own = self.state.position
        velocity = self.state.velocity_blocks_per_tick
        visible = tuple(sorted((VisibleEntityV2(m.track_id, m.entity_type, None,
                            Vec3V0(*(m.position[i]-own[i] for i in range(3))),
                            Vec3V0(*(m.velocity[i]-velocity[i] for i in range(3))),
                            0., 0., Vec3V0(*m.size),
                            "dying" if m.health <= 0 else "standing",
                            abs(m.impulse[1]) < EPS,
                            (("main_hand", VisibleItemV2(False, draw_item_id())),)
                            if isinstance(m, _RangedMob) else (), m.hurt,
                            **(m.visible_swell() if isinstance(m, _Creeper) else
                               self._ranged_use_fields(m) if isinstance(m, _RangedMob) else {}))
                        for m in self._mobs
                        if (m.health > 0 or (self._death_animation_ticks > 0
                                             and m.death_ticks <= self._death_animation_ticks))
                        and not m.removed
                        and m.track_id not in self.client_unloaded_mobs and self._mob_visible(m)),
                        key=lambda e: (e.relative_position.x * e.relative_position.x
                                       + e.relative_position.y * e.relative_position.y
                                       + e.relative_position.z * e.relative_position.z,
                                       e.entity_type, e.track_id)))
        if self._arrows:
            arrows = (VisibleEntityV2(a.track_id, ARROW_ENTITY_TYPE, None,
                        Vec3V0(*(p - x for p, x in zip(a.position, own))),
                        Vec3V0(*(v - x for v, x in zip(a.velocity, velocity))),
                        0., 0., Vec3V0(*a.size), "standing", False, ())
                      for a in self._arrows
                      if (not self._fabric_use_timing or a.spawn_tick < self.movement_tick)
                      and self._arrow_visible(a))
            visible = tuple(sorted((*visible, *arrows), key=lambda e: (
                sum(v * v for v in (e.relative_position.x, e.relative_position.y, e.relative_position.z)),
                e.entity_type, e.track_id)))
        self._seen_mobs.difference_update(self.client_unloaded_mobs)
        self._seen_mobs.update(e.track_id for e in visible)
        targeting = snapshot.targeting
        if self._field_profile == "interaction_v1":
            ray = self._ray_target()
            target = (TargetingStateV3("miss", None, None, None, None, None) if ray is None else
                      TargetingStateV3("entity", None, ray[1], None, Vec3V0(*ray[2]), ray[0]))
            targeting = ObservationGroupV2.valid(
                snapshot.world_time_ticks.value, "client_perception_filtered", target)
        snapshot = replace(snapshot, field_profile=self._field_profile,
            targeting=targeting,
            is_dead=replace(snapshot.is_dead, value=self.health <= 0),
            self_state=replace(snapshot.self_state, value=replace(snapshot.self_state.value,
                health_points=max(0., self.health), is_dead=self.health <= 0,
                hurt_animation_ticks=self._player_hurt, attack_cooldown=self.player_attack_cooldown)),
            perception=replace(snapshot.perception,
                value=replace(snapshot.perception.value, visible_entities=visible)),
            damage_events=tuple(self._damage_events[-32:]),
            heard_sounds=self._heard_sounds, heard_sounds_dropped=self._heard_sounds_dropped)
        if self._offhand is not None or self._use_lease is not None:
            in_use = self._use_lease is not None
            snapshot = replace(snapshot, self_state=replace(snapshot.self_state, value=replace(
                snapshot.self_state.value, is_using_item=in_use,
                active_hand=self._use_lease.operation.hand if in_use else None,
                item_use_ticks_remaining=72000 - self._item_use_ticks if in_use else 0)),
                self_block_events=tuple(self._block_events[-32:]))
        if self._offhand is not None and snapshot.inventory.value is not None:
            snapshot = replace(snapshot, inventory=replace(snapshot.inventory, value=replace(
                snapshot.inventory.value, offhand=self._offhand)))
        if self._requested_entity_track_id is not None:
            tracked_mob = next(
                (m for m in self._mobs if m.track_id == self._requested_entity_track_id), None,
            )
            if tracked_mob is not None and not tracked_mob.removed and tracked_mob.track_id not in self.client_unloaded_mobs:
                tracked_state = TrackedEntityStateV3(
                    tracked_mob.track_id, tracked_mob.entity_type,
                    Vec3V0(*(tracked_mob.position[i] - own[i] for i in range(3))),
                    Vec3V0(*(tracked_mob.velocity[i] - velocity[i] for i in range(3))),
                    0., 0., Vec3V0(*tracked_mob.size),
                    "dying" if (self._death_animation_ticks > 0 and tracked_mob.health <= 0.) else "standing",
                    tracked_mob.on_ground,
                    True, tracked_mob.health <= 0., tracked_mob.health, self._mob_max_health(tracked_mob),
                    **(tracked_mob.visible_swell() if isinstance(tracked_mob, _Creeper) else
                       self._ranged_use_fields(tracked_mob) if isinstance(tracked_mob, _RangedMob) else {}),
                )
                snapshot = replace(snapshot, tracked_entity=ObservationGroupV2.valid(
                    snapshot.world_time_ticks.value, "client_registered_entity", tracked_state))
            else:
                snapshot = replace(snapshot, tracked_entity=ObservationGroupV2.missing(
                    snapshot.world_time_ticks.value, "client_registered_entity", "entity_unavailable"))
        if self._hotbar is not None and snapshot.inventory.value is not None:
            empty = ItemStackV2(True, None, 0, 0, 0, False, None)
            hotbar = tuple(self._hotbar) + (empty,) * max(0, 9 - len(self._hotbar))
            held = hotbar[self._selected_hotbar_slot]
            inv = replace(snapshot.inventory.value, main=hotbar[:9] + (empty,) * 27,
                          main_hand=held, selected_hotbar_slot=self._selected_hotbar_slot)
            snapshot = replace(snapshot, inventory=replace(snapshot.inventory, value=inv))
        if self.server_aggro_queue is not None:
            queue = self.server_aggro_queue
            queue.deliver(client_now_ns=snapshot.client_sample.completed_at_monotonic_ns)
            local = {m.network_entity_id: (m.entity_uuid, m.track_id if m.track_id in self._seen_mobs else None)
                     for m in self._mobs if not m.removed and m.track_id not in self.client_unloaded_mobs}
            snapshot = queue.project(replace(snapshot, source_backend="sim-hostile-mobs"), local_entities=local)
        return snapshot

    def reset(self, request):
        self._set_use(None)
        self._block_events.clear()
        self._pending_sounds.clear()
        self._sound_observation = None
        self._sounds_dropped = 0
        if self.server_aggro_queue is not None:
            self.server_aggro_queue.reset(observer_uuid=self.observer_uuid,
                                          dimension=self.server_aggro_queue.dimension)
            self._seen_mobs.clear()
            self._sampled_paths.clear()
        return super().reset(request)

    def schedule_sound(self, movement_tick, subtitle_key, position, volume=1.0, attenuation=16.0):
        """Inject a fixture world sound after player movement on the scheduled tick."""
        if movement_tick <= self.movement_tick:
            raise ValueError("schedule a sound on a future movement tick")
        self._scheduled_sounds.setdefault(movement_tick, []).append(
            (subtitle_key, tuple(position), volume, attenuation))

    def _emit_sound(self, tick, subtitle_key, position, volume=1.0, attenuation=16.0):
        yaw = math.degrees(self.state.yaw_radians)
        bands = quantize_sound(position, self._eye(), yaw, volume, attenuation)
        if bands is None:
            return
        key = (subtitle_key, *bands)
        previous = self._pending_sounds.get(key)
        if previous is not None:
            self._pending_sounds[key] = replace(previous, count=previous.count + 1)
        elif len(self._pending_sounds) < MAX_HEARD_SOUNDS_V3:
            self._pending_sounds[key] = HeardSoundV3(*key, tick, yaw, 1)
        else:
            self._sounds_dropped += 1

    def _add_damage_event(self, *, target, source, damage_type=None):
        source_visible = source is None or any(
            m.track_id == source and (self._mob_visible(m) or (
                damage_type is not None and m.track_id in self._seen_mobs))
            for m in self._mobs)
        self._damage_events.append(DamageEventV3(len(self._damage_events)+1, 100+self.sequence,
            target is None, target, damage_type or (
                "minecraft:mob_attack" if target is None else "minecraft:player_attack"),
            True, source is None, source if source_visible else None,
            True, source is None, source if source_visible else None))

    def _nearby_mob_collisions(self, mob, speed):
        """Keep scene boxes until an edit; query a conservative swept body box.

        Index the actual boxes rather than their owning block so shapes extending
        beyond a cell also remain discoverable. The serial preserves the original
        Scene order, including multiple shapes belonging to one block.
        """
        if self._mob_collision_scene is not self.scene:
            cells = {}
            serial = 0
            for cell, block in self.scene.solids.items():
                for box in self.scene.geometry(block).world_boxes(cell):
                    values = box.as_tuple()
                    for x in range(math.floor(values[0]), math.floor(values[3])+1):
                        for y in range(math.floor(values[1]), math.floor(values[4])+1):
                            for z in range(math.floor(values[2]), math.floor(values[5])+1):
                                cells.setdefault((x, y, z), []).append((serial, box))
                    serial += 1
            self._mob_collision_cells = cells
            self._mob_collision_scene = self.scene
        x, y, z = mob.position
        # Path navigation can choose any horizontal heading, step up .6, or
        # initiate a .42 jump. Two extra blocks cover those trial moves; impulse
        # displacement is included separately and is not assumed to be small.
        dx, dz = speed+abs(mob.impulse[0]), speed+abs(mob.impulse[2])
        dy = mob.impulse[1]-.08
        low = (x-ZOMBIE_SIZE[0]/2-dx-2, y+min(0., dy)-2,
               z-ZOMBIE_SIZE[2]/2-dz-2)
        high = (x+ZOMBIE_SIZE[0]/2+dx+2, y+ZOMBIE_SIZE[1]+max(0., dy)+2,
                z+ZOMBIE_SIZE[2]/2+dz+2)
        found = {}
        for bx in range(math.floor(low[0]), math.floor(high[0])+1):
            for by in range(math.floor(low[1]), math.floor(high[1])+1):
                for bz in range(math.floor(low[2]), math.floor(high[2])+1):
                    found.update(self._mob_collision_cells.get((bx, by, bz), ()))
        return [found[index] for index in sorted(found)]

    def _advance_fuse(self, mob: _Creeper, position, tick, pursuing):
        blast = CREEPER_PROFILE.explosion
        distance = math.dist(mob.position, position)
        previously_swelling = mob.swell_direction == 1
        eye = (mob.position[0], mob.position[1] + 1.445, mob.position[2])
        swelling = mob.forced_ignition or (pursuing
                    and (previously_swelling or distance < blast.ignition_distance)
                    and distance <= blast.defuse_distance
                    and self._unobstructed(eye, self._eye()))
        mob.swell_direction = 1 if swelling else -1
        if previously_swelling and not swelling:
            self.events.append(dict(kind="natural_defuse", movement_tick=tick, track_id=mob.track_id,
                                    distance=distance, fuse=mob.fuse))
        previous_fuse = mob.fuse
        mob.fuse = max(0, mob.fuse + mob.swell_direction)
        if previous_fuse == 0 and mob.fuse == 1:
            self._emit_sound(tick, _IGNITION_SOUND.subtitle_key, mob.position,
                             _IGNITION_SOUND.nominal_volume, _IGNITION_SOUND.attenuation_radius)
        if mob.fuse < blast.fuse_ticks:
            return
        radius = blast.radius(mob.charged)
        raw = explosion_damage(distance, radius)
        blocked = raw > 0 and self._blocks(mob.position, tick)
        damage = min(self.health, raw) if not blocked and self._player_immunity == 0 else 0.0
        impulse = (0., 0., 0.)
        if raw > 0:
            own_eye = self._eye()
            offset = (position[0] - mob.position[0], own_eye[1] - mob.position[1],
                      position[2] - mob.position[2])
            length = math.hypot(*offset)
            if length > EPS:
                impulse = tuple(component / length * (1.0 - distance / radius) for component in offset)
                existing = self.perturbations.impulses.get(tick, (0., 0., 0.))
                self.perturbations.impulses[tick] = tuple(a + b for a, b in zip(existing, impulse))
            if damage > 0:
                self.health -= damage
                self.damage_taken += damage
                self._player_hurt = self._player_immunity = 10
                self._add_damage_event(target=None, source=mob.track_id, damage_type="minecraft:explosion")
        mob.removed = True
        self.events.append(dict(kind="explosion", movement_tick=tick, track_id=mob.track_id,
                                distance=distance, raw_damage=raw, damage=damage, impulse=impulse,
                                **({"blocked": blocked} if self._offhand is not None else {})))

    def _advance_ranged_goal(self, mob, profile, tick, pursuing, dx, dz, distance, target):
        model = profile.ranged_attack
        if not pursuing:
            mob.sight_ticks = mob.cooldown = 0
            mob.strafe_ticks = -1
            mob.draw_started = None
            return None
        origin = (mob.position[0], mob.position[1] + 1.74, mob.position[2])
        feet = self.state.position if target is None else target.position
        height = self.state.body_height if target is None else target.size[1]
        eye = self._eye() if target is None else (feet[0], feet[1] + height * .9, feet[2])
        sees = self._unobstructed(origin, eye)
        # BowAttackGoal.tick tracks signed consecutive sight time and stops its
        # navigation only when in strafe distance with a full sight window.
        if sees != (mob.sight_ticks > 0):
            mob.sight_ticks = 0
        mob.sight_ticks += 1 if sees else -1
        range_to_player = math.hypot(distance, feet[1] - mob.position[1])
        strafing = sees and range_to_player <= model.strafe_distance and mob.sight_ticks >= 20
        mob.strafe_ticks = mob.strafe_ticks + 1 if strafing else -1
        if mob.strafe_ticks >= 20:
            if self._rng.random() < .3:
                mob.clockwise = not mob.clockwise
            if self._rng.random() < .3:
                mob.backing = not mob.backing
            mob.strafe_ticks = 0
        if strafing:
            if range_to_player < model.back_away_distance:
                mob.backing = True
            elif range_to_player > model.stop_backing_distance:
                mob.backing = False
        # BowAttackGoal.tick checks cancellation and release while actively
        # drawing. AbstractSkeletonEntity.updateAttackType supplies cooldown.
        if mob.draw_started is not None:
            if mob.sight_ticks < -model.cancel_after_lost_ticks:
                mob.draw_started = None
            elif sees and tick - mob.draw_started >= model.draw_ticks:
                self._shoot(mob, model, origin, tick, feet, height)
                mob.draw_started = None
                # step_zombie decrements the shared clock later on this tick.
                mob.cooldown = model.cooldown_ticks + 1
        elif mob.cooldown <= 1 and mob.sight_ticks >= -model.cancel_after_lost_ticks:
            mob.draw_started = tick
        if not strafing or distance <= EPS:
            return None
        forward = -.5 if mob.backing else .5
        side = .5 if mob.clockwise else -.5
        return ((dx * forward + dz * side) / distance, (dz * forward - dx * side) / distance)

    def _shoot(self, mob, model, eye, tick, feet, height):
        # AbstractSkeletonEntity.shootAt and PersistentProjectileEntity's
        # shooter constructor: current feet plus one third of target height,
        # horizontal distance compensation, projectile starts below the eye.
        origin = (eye[0], eye[1] - .1, eye[2])
        x, y, z = feet
        dx, dz = x - origin[0], z - origin[2]
        direction = (dx, y + height / 3 - origin[1] + math.hypot(dx, dz) * .2, dz)
        length = math.hypot(*direction)
        # ProjectileEntity.setVelocity and Random.nextTriangular.
        velocity = tuple((v / length + .0172275 * model.spread *
                          (self._rng.random() - self._rng.random())) * model.projectile_speed
                         for v in direction)
        # PersistentProjectileEntity.applyDamageModifier. Full draw, normal difficulty (2).
        coefficient = 2.0 + .11 * 2 + .57425 * (self._rng.random() - self._rng.random())
        self._arrow_sequence += 1
        arrow = _Arrow(f"arrow-{self._arrow_sequence}", mob.track_id, origin, velocity, coefficient, tick)
        self._arrows.append(arrow)
        self.events.append(dict(kind="arrow_spawn", track_id=arrow.track_id, shooter=mob.track_id,
                                movement_tick=tick, position=origin, velocity=velocity))
        sound = SOUND_PROFILES[model.shot_sound]
        self._emit_sound(tick, sound.subtitle_key, mob.position, sound.nominal_volume, sound.attenuation_radius)

    def _advance_arrows(self, tick):
        active = []
        for arrow in self._arrows:
            if tick == arrow.spawn_tick:
                active.append(arrow)
                continue
            end, velocity = arrow_step(arrow.position, arrow.velocity)
            fraction = arrow_hit_fraction(arrow.position, end, self.state.body_box.as_tuple())
            victim = None
            for mob in self._mobs:
                if mob.track_id == arrow.shooter or mob.health <= 0 or mob.removed:
                    continue
                hit = arrow_hit_fraction(arrow.position, end, _box(mob.position, mob.size).as_tuple())
                if hit is not None and (fraction is None or hit < fraction):
                    fraction, victim = hit, mob
            point = end if fraction is None else tuple(
                p + v * fraction for p, v in zip(arrow.position, arrow.velocity))
            if not self._unobstructed(arrow.position, point):
                continue
            if fraction is None:
                if tick - arrow.spawn_tick < 40:
                    arrow.position, arrow.velocity = end, velocity
                    active.append(arrow)
                continue
            # PersistentProjectileEntity.onEntityHit uses speed before drag.
            raw = math.ceil(math.hypot(*arrow.velocity) * arrow.damage_coefficient)
            if victim is not None:
                damage = self._damage_mob(victim, raw, arrow.position, arrow.shooter, "minecraft:arrow")
                if damage and self._arrow_retaliation == "retaliate" and not isinstance(victim, _Creeper):
                    shooter = next(mob for mob in self._mobs if mob.track_id == arrow.shooter)
                    if shooter.health > 0 and not shooter.removed:
                        victim.current_target_uuid = shooter.entity_uuid
                self.events.append(dict(kind="arrow_mob_impact", track_id=arrow.track_id,
                    shooter=arrow.shooter, victim=victim.track_id, movement_tick=tick,
                    damage=damage, raw_damage=raw))
                continue
            blocked = self._blocks(arrow.position, tick, yaw=self.state.yaw_radians)
            damage = min(self.health, raw) if not blocked and self._player_immunity == 0 else 0.0
            if damage > 0:
                self.health -= damage
                self.damage_taken += damage
                self._player_hurt = self._player_immunity = 10
                self._add_damage_event(target=None, source=arrow.shooter, damage_type="minecraft:arrow")
            self.events.append(dict(kind="arrow_impact", track_id=arrow.track_id, shooter=arrow.shooter,
                movement_tick=tick, damage=damage, raw_damage=raw, blocked=blocked,
                use_ticks=self.server_use_ticks, raised=self.server_shield_raised))
        self._arrows = active

    def _damage_mob(self, victim, amount, source_position, source_track, damage_type):
        damage = min(victim.health, amount) if victim.immunity == 0 else 0.
        if damage:
            victim.health -= damage
            victim.hurt = victim.immunity = 10
            knock_back_zombie(victim, source_position, self.parameters)
            self._add_damage_event(target=victim.track_id, source=source_track, damage_type=damage_type)
        return damage

    @property
    def server_use_ticks(self):
        return self._server_use_ticks if self._fabric_use_timing else self._item_use_ticks

    @property
    def server_shield_raised(self):
        if self._fabric_use_timing:
            return self._server_use_hand == "off_hand"
        return self._use_lease is not None and self._use_lease.operation.hand == "off_hand"

    def _blocks(self, source, tick, *, yaw=None):
        if not self.server_shield_raised or self.server_use_ticks < movement_restriction().warmup_ticks:
            return False
        x, _, z = self.state.position
        if not faces_damage(self._sampled_yaw if yaw is None else yaw, source[0] - x, source[2] - z):
            return False
        self._block_events.append(SelfBlockEventV3(len(self._block_events) + 1, tick))
        return True

    def _set_use(self, action):
        if self._use_lease is None and action is None:
            return
        if self._use_lease is None or action is None:
            self._item_use_ticks = 0
            if self._fabric_use_timing:
                # The decision takes effect next client tick. Fabric's server
                # shield starts 0–2 ticks later; use the observed upper bound.
                hand = None if action is None else action.operation.hand
                self._server_use_changes.append((
                    self.movement_tick + 1 + ITEM_USE_SERVER_LAG_TICKS, hand,
                ))
        self._use_lease = action
        self._use_samples_left = (0 if action is None else action.valid_for_ticks
                                  + (self._use_renewal_grace if self._fabric_use_timing else 0))
        self.state = replace(self.state, is_using_item=action is not None,
                             sprinting=False if action is not None else self.state.sprinting)

    def apply_sampled_operation(self, action, look_yaw, look_pitch):
        operation = None if action is None else action.operation
        if isinstance(operation, UseItemV1):
            if action is self._use_lease:
                return
            if self._use_lease is not None and self._use_lease.operation.hand != operation.hand:
                self._attack_outcomes[(action.episode_id, action.request_sequence_id)] = (
                    "operation_rejected", "item_use_in_progress")
            elif (operation.hand == "off_hand" and self._offhand is not None
                  and blocking_profile_for(self._offhand.item_id) is not None):
                self._set_use(action)
            else:
                self._attack_outcomes[(action.episode_id, action.request_sequence_id)] = (
                    "operation_rejected", "item_use_not_started")
        elif (isinstance(operation, ReleaseUseItemV1)
              or (action is not None and self._use_lease is not None
                  and action.cancel_request_sequence_id == self._use_lease.request_sequence_id)):
            self._set_use(None)

    def _advance_special_mob(self, mob, tick, player_box):
        return False

    def _expire_use(self):
        self._set_use(None)

    def advance(self, movement: MovementV1, look_yaw=0., look_pitch=0.):
        self._player_attack_elapsed += 1
        self._player_hurt = max(0, self._player_hurt-1)
        self._player_immunity = max(0, self._player_immunity-1)
        own_before = self.state
        tick = self.movement_tick + 1
        if self._use_lease is not None:
            lease = self._use_lease
            if self.clock[0] >= lease.deadline_monotonic_ns or self._use_samples_left == 0:
                self._set_use(None)
            else:
                self._use_samples_left -= 1
                self._item_use_ticks += 1
        if self._fabric_use_timing:
            if self._server_use_hand is not None:
                self._server_use_ticks += 1
            ready = 0
            for delivery, hand in self._server_use_changes:
                if delivery > tick:
                    break
                self._server_use_hand = hand
                self._server_use_ticks = 0
                ready += 1
            del self._server_use_changes[:ready]
            # Track the preceding tick's entity-use flag, independently of arrows.
            self._observed_draw = {mob.track_id: mob.draw_started is not None
                                   for mob in self._mobs if isinstance(mob, _RangedMob)}
        self._sampled_yaw = own_before.yaw_radians + math.radians(look_yaw)
        if self._delayed_hits:
            remaining_delayed = []
            for item in self._delayed_hits:
                if item[0] <= tick:
                    _, mob, damage, cooldown, attacker_pos, req_seq = item
                    self._apply_player_hit(mob, damage, cooldown, attacker_pos, req_seq, tick)
                else:
                    remaining_delayed.append(item)
            self._delayed_hits = remaining_delayed
        for mob in self._mobs:
            if mob.removed or mob.track_id in self.client_unloaded_mobs:
                continue
            if mob.health <= 0:
                if self._death_animation_ticks > 0:
                    mob.hurt = max(0, mob.hurt - 1)
                    mob.death_ticks += 1
                    if mob.death_ticks > self._death_animation_ticks:
                        mob.removed = True
                continue
            if self._advance_special_mob(mob, tick, own_before.body_box):
                continue
            override_pos = (
                None if self._mob_target_override is None
                else self._mob_target_override(mob, tick)
            )
            target = None
            if mob.current_target_uuid not in (None, self.observer_uuid):
                target = next((other for other in self._mobs if other.entity_uuid == mob.current_target_uuid
                               and other.health > 0 and not other.removed), None)
                if target is None:
                    mob.current_target_uuid = self.observer_uuid
            chase_pos = (target.position if target is not None else
                         own_before.position if override_pos is None else override_pos)
            dx, dz = chase_pos[0]-mob.position[0], chase_pos[2]-mob.position[2]
            distance = math.hypot(dx, dz)
            pursuing = target is not None or override_pos is not None or mob.current_target_uuid == self.observer_uuid
            explosive = isinstance(mob, _Creeper)
            ranged = isinstance(mob, _RangedMob)
            parameters = self.parameters
            strafe = None
            if explosive:
                parameters = self._explosive_parameters
                self._advance_fuse(mob, chase_pos, tick, pursuing and self.health > 0)
                if mob.removed:
                    continue
                pursuing = pursuing and mob.swell_direction != 1
            elif ranged:
                profile = species_profile_for(mob.entity_type)
                if mob.acquire_by_sight and not pursuing and self.health > 0:
                    x, y, z = mob.position
                    pursuing = (distance <= profile.aggro_range_blocks
                                and self._unobstructed((x, y + 1.74, z), self._eye()))
                    if pursuing:
                        mob.current_target_uuid = self.observer_uuid
                parameters = replace(parameters,
                    movement_speed_attribute=0. if mob.stationary else profile.movement_speed_attribute,
                    speed_blocks_per_tick=0. if mob.stationary else profile.movement_speed_blocks_per_tick)
                strafe = self._advance_ranged_goal(mob, profile, tick, pursuing and (
                    target is not None or self.health > 0), dx, dz, distance, target)
            speed = parameters.speed_blocks_per_tick if pursuing and distance > EPS else 0.
            obstacles = self._nearby_mob_collisions(mob, speed) + [own_before.body_box] + [_box(m.position, m.size)
                for m in self._mobs if m is not mob and m.health > 0 and not m.removed]
            step = step_zombie(
                mob, own_before.body_box if target is None else _box(target.position, target.size),
                chase_pos, own_before.on_ground if target is None else target.on_ground,
                parameters, obstacles, tick,
                pursuing=pursuing, player_eye=self._eye() if target is None else None,
                unobstructed=self._unobstructed, navigation=self._navigation,
                player_alive=target is not None or (self.health > 0 and override_pos is None),
                player_immunity=self._player_immunity if target is None else target.immunity,
                melee=not explosive and not ranged, strafe_direction=strafe,
            )
            if target is not None:
                if step.attack_succeeded:
                    damage = self._damage_mob(target, parameters.damage_points, mob.position,
                                              mob.track_id, "minecraft:mob_attack")
                    self.events.append(dict(kind="mob_melee_hit", track_id=mob.track_id,
                                            victim=target.track_id, movement_tick=tick, damage=damage))
                continue
            if step.body_contact:
                self.events.append(dict(kind="body_contact", movement_tick=tick, track_id=mob.track_id))
            if step.attack_opportunity:
                self.attack_opportunities.append(dict(movement_tick=tick, track_id=mob.track_id,
                    mob_position=mob.position, player_position=own_before.position))
            if step.attack_succeeded:
                if self._blocks(mob.position, tick):
                    self.events.append(dict(kind="zombie_hit", movement_tick=tick, track_id=mob.track_id,
                                            damage=0., impulse=(0., 0., 0.), blocked=True))
                    continue
                damage = min(self.health, self.parameters.damage_points)
                self.health -= damage
                self.damage_taken += damage
                if damage > 0:
                    self._player_hurt, self._player_immunity = 10, 10
                    self._add_damage_event(target=None, source=mob.track_id)
                impulse = step.player_impulse
                if any(impulse):
                    existing = self.perturbations.impulses.get(tick, (0., 0., 0.))
                    self.perturbations.impulses[tick] = tuple(existing[i]+impulse[i] for i in range(3))
                self.events.append(dict(kind="zombie_hit", movement_tick=tick, track_id=mob.track_id,
                                        damage=damage, impulse=impulse))
        super().advance(movement, look_yaw, look_pitch)
        if self.perturbations.world_edits.get(tick):
            # CalculatorBackend applies edits after the mobs move this tick.
            self._mob_collision_scene = None
            if self._navigation is not None:
                self._navigation.invalidate()
        # Entity boxes are fixture-only obstacles, added after normal block physics.
        delta = tuple(self.state.position[i]-own_before.position[i] for i in range(3))
        point, actual = _move(own_before.position, (self.state.body_width, self.state.body_height,
                             self.state.body_width), delta,
                             [_box(m.position, m.size) for m in self._mobs if m.health > 0 and not m.removed])
        if point != self.state.position:
            velocity = tuple(v if abs(actual[i]-delta[i]) < EPS else 0.
                             for i, v in enumerate(self.state.velocity_blocks_per_tick))
            self.state = replace(self.state, position=point, velocity_blocks_per_tick=velocity,
                horizontal_collision=self.state.horizontal_collision or actual[0] != delta[0] or actual[2] != delta[2])
        if self._arrows:
            self._advance_arrows(tick)
        for sound in self._scheduled_sounds.pop(tick, ()):
            self._emit_sound(tick, *sound)
        if self.server_aggro_queue is not None:
            self.sample_server_aggro()

    def sample_server_aggro(self, *, server_tick=None, received_at_client_ns=None):
        """Sample after truth advances; tests can independently inject all clocks."""
        queue = self.server_aggro_queue
        if queue is None or not queue.streaming:
            return
        queue.server_tick = queue.server_tick+1 if server_tick is None else server_tick
        queue.server_sequence += 1
        entries = []
        for mob in self._mobs:
            if (mob.health <= 0 or mob.removed or not mob.adult
                    or mob.entity_type not in SERVER_AGGRO_ENTITY_TYPES
                    or mob.current_target_uuid != queue.observer_uuid):
                continue
            path = None
            route = None if self._navigation is None else self._navigation.routes.get(mob.track_id)
            if route is not None and route.result.nodes:
                previous = self._sampled_paths.get(mob.track_id)
                # PathResult is replaced on every solve, including equal routes.
                # This timestamp means first sampled, never computed_tick.
                first_seen = (previous[1] if previous is not None and previous[0] is route.result
                              else queue.server_tick)
                self._sampled_paths[mob.track_id] = (route.result, first_seen)
                path = dict(target_block=list(route.target_cell),
                    end_node=[math.floor(value) for value in route.result.nodes[-1]],
                    reaches_target=route.result.complete, first_seen_server_tick=first_seen)
            entry = dict(entity_uuid=mob.entity_uuid, network_entity_id=mob.network_entity_id,
                entity_type=mob.entity_type, position=list(mob.position),
                velocity_blocks_per_tick=list(mob.velocity), bounding_box=list(_box(mob.position, mob.size).as_tuple()))
            if path is not None:
                entry['path'] = path
            entries.append(entry)
        queue.enqueue(queue.make_message(entries), received_at_client_ns=(
            9000+self.sequence*100 if received_at_client_ns is None else received_at_client_ns))

    def _holding_sword(self) -> bool:
        if self._hotbar is None:
            return True
        if not 0 <= self._selected_hotbar_slot < len(self._hotbar):
            return False
        held = self._hotbar[self._selected_hotbar_slot]
        return not held.empty and held.item_id is not None and held.item_id.endswith("_sword")

    def _apply_player_hit(self, mob, damage, cooldown, attacker_pos, request_sequence_id, tick):
        if mob.health <= 0. or mob.immunity > 0:
            return
        mob.health = max(0., mob.health-damage)
        mob.hurt, mob.immunity = 10, 10
        knock_back_zombie(mob, attacker_pos, self.parameters)
        self._add_damage_event(target=mob.track_id, source=None)
        self.events.append(dict(kind="player_hit", movement_tick=tick,
            request_sequence_id=request_sequence_id, track_id=mob.track_id,
            damage=damage, cooldown=cooldown, impulse=mob.impulse))
        if (self._sword_sweep and self.state.on_ground
                and cooldown > 0.9 and self._holding_sword()):
            tb = _box(mob.position, mob.size)
            sweep_box = Aabb(
                tb.min_x - 1.0, tb.min_y - 0.25, tb.min_z - 1.0,
                tb.max_x + 1.0, tb.max_y + 0.25, tb.max_z + 1.0,
            )
            for other in self._mobs:
                if (other is mob or other.health <= 0. or other.immunity > 0
                        or other.removed or other.track_id in self.client_unloaded_mobs):
                    continue
                ob = _box(other.position, other.size)
                if not all(
                    sweep_box.as_tuple()[i] < ob.as_tuple()[i + 3]
                    and sweep_box.as_tuple()[i + 3] > ob.as_tuple()[i]
                    for i in range(3)
                ):
                    continue
                if sum((other.position[i] - attacker_pos[i]) ** 2 for i in range(3)) >= 9.0:
                    continue
                other.health = max(0., other.health - 1.0)
                other.hurt, other.immunity = 10, 10
                knock_back_zombie(other, attacker_pos, self.parameters, strength=0.4)
                self._add_damage_event(target=other.track_id, source=None)
                self.events.append(dict(
                    kind="player_sweep_hit", movement_tick=tick,
                    request_sequence_id=request_sequence_id,
                    primary_track_id=mob.track_id, track_id=other.track_id,
                    damage=1.0, health_after=other.health,
                ))

    def _dispatch_player_attack(self, action):
        key = (action.episode_id, action.request_sequence_id)
        if key in self._dispatched_attacks:
            return
        self._dispatched_attacks.add(key)
        ray = self._ray_target()
        cooldown = self.player_attack_cooldown
        reason = ("item_use_in_progress" if self._use_lease is not None else
                  "attack_cooldown" if cooldown+EPS < action.operation.minimum_cooldown_progress else
                  "entity_target_mismatch" if ray is None or ray[1] != action.operation.entity_ref else None)
        if reason is not None:
            self._attack_outcomes[key] = ("operation_rejected", reason)
            self.events.append(dict(kind="player_attack_rejected", movement_tick=self.movement_tick,
                                    request_sequence_id=action.request_sequence_id, reason=reason))
            return
        self._player_attack_elapsed = 0
        mob = ray[3]
        self._attack_outcomes[key] = ("pending_confirmation", "entity_attack_dispatched")
        damage = self.player_attack_damage * (.2 + .8*cooldown*cooldown)
        delay = (
            self._attack_confirmation_delay_ticks
            if (self._delayed_attack_tracks is None or mob.track_id in self._delayed_attack_tracks)
            else 0
        )
        if delay > 0:
            self._delayed_hits.append((
                self.movement_tick + delay, mob, damage, cooldown,
                self.state.position, action.request_sequence_id,
            ))
            return
        self._apply_player_hit(
            mob, damage, cooldown, self.state.position, action.request_sequence_id, self.movement_tick,
        )

    def _sample_command(self, action):
        if self._fabric_use_timing and self._use_lease is not None:
            lease = self._use_lease
            if self._use_samples_left == 0 or self.clock[0] >= lease.deadline_monotonic_ns:
                self._expire_use()
        if action is not None and isinstance(action.operation, AttackEntityV1):
            self._submitted_attacks[(action.episode_id, action.request_sequence_id)] = action
        result = super()._sample_command(action)
        event = self.command_events[-1]
        # Operations run once on the tick that actually samples the new command.
        # A held movement lease, delayed response, or repeated request cannot replay it.
        owner = event["applied_request"]
        if owner is not None and event["accepted"] == owner:
            selected = self._submitted_attacks.get((self.episode, owner))
            if selected is not None:
                self._dispatch_player_attack(selected)
        return result

    def step(self, action, deadline, *, observation_request=None):
        if observation_request is not None:
            self._field_profile = observation_request.field_profile
            self._requested_entity_track_id = observation_request.entity_track_id
        return super().step(action, deadline, observation_request=observation_request)

    def _step_response(self, action, observation_request, sample_state, **kwargs):
        outcome = self._attack_outcomes.get((action.episode_id, action.request_sequence_id))
        if outcome is not None:
            kwargs.update(status=outcome[0], reason=outcome[1])
        return super()._step_response(action, observation_request, sample_state, **kwargs)
