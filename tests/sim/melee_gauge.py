"""T260 deterministic moving-melee fixture with real navigation and v3 sampling.

Stone sword: attack speed 1.6, full damage 5; period 20/1.6 ticks,
damage=5*(0.2+0.8*progress**2). References: minecraft.wiki/w/Melee_attack
and minecraft.wiki/w/Stone_Sword. Progress is sampled on whole ticks (no
render half-tick interpolation); starts full, every attack resets it. Per the
gauge specification, all damage is blocked for ten ticks after a hit (the
vanilla stronger-hit exception is omitted). A hit adds 0.4 blocks horizontal
displacement to the scripted trajectory, not a complete entity physics model.
No critical hits, armor, enchantments, sprint knockback, or entity pushing.
Successful sprint hits slow the attacker before movement (horizontal velocity
times 0.6 and sprint cancelled), matching PlayerEntity.attack in Minecraft 1.21.

Only the game/entity observations and synchronous worker scheduling are fixtures.
MovingMeleeDriver, NavigationSession, Runtime, arbiter and v3 input sampler are
real. The map is explicitly preloaded as known test information. Hidden targets
keep the registered tracked observation; only confirmed real fixture hits grant
the production engagement permission. No engagement/driver state is patched.
"""
from __future__ import annotations

from dataclasses import asdict, is_dataclass, replace
from enum import Enum
import gc
import json
import math
import random
import time
import traceback
from unittest.mock import patch
from uuid import UUID

from mc2p.contracts.action_v1 import AttackEntityV1, InteractBlockV1, SelectHotbarV1
from mc2p.contracts.behavior import BehaviorProfileV0
from mc2p.contracts.common import FieldStatusV0
from mc2p.contracts.observation import Vec3V0
from mc2p.contracts.observation_v2 import ItemStackV2, ObservationGroupV2
from mc2p.contracts.observation_v3 import DamageEventV3, TargetingStateV3
from mc2p.contracts.reset import ResetRequestV0
from mc2p.motion_nav.navigation_session import NavigationSession, NavigationSessionProfiles
from mc2p.motion_nav.world_model import Aabb
from tests.follow_v3_fixtures import observed_block
from tests.sim.exploration_search_worker import DeterministicExplorationSearchWorker
from mc2p.runtime.player_runtime_v1 import PlayerRuntimeV1
from mc2p.runtime.trace import trace_dataclass_items
from mc2p.skills.fixed_melee import CombatTargetV1
from mc2p.skills.melee_strike_driver import TASK_LIMIT_NS
from mc2p.skills.interaction_selection import (
    CapabilityUnavailable, InteractionDependencies, InteractionRequest,
    InteractionTask, select_interaction,
)
from tests.sim.backend import Perturbations, Scene
from tests.sim.c1_melee_jump import JumpMeleeBackend
from tests.sim.cow_mob import COW_MAX_HEALTH, COW_SIZE, CowState, hurt_cow, step_cow
from tests.sim.hostile_mobs import (
    EPS as MOB_EPS, NOMINAL as ZOMBIE_NOMINAL, ZOMBIE_SIZE,
    _Zombie, _box, knock_back_zombie, step_zombie,
)
from tests.sim.placement_backend import PlacementCalculatorBackend, _EMPTY_STACK
from tests.sim.runner import CONFIG, InlineMotionWorker, InlinePlannerWorker, seed_memory
from tests.sim.runtime_faults import FaultBackend, TRACK
from tests.test_melee_sync_handoff import MeleeSyncCase
from tests.test_player_runtime import _RecordingTrace


START = (.5, 64., .5)
TARGET = (.5, 64., 6.5)
SCENARIOS = ("still", "walk_1_0", "walk_2_0", "flee_4_3", "circle_3",
             "approach_1_0", "hidden_memory", "start_no_vision",
             "authorization_denied", "lost_for_good", "robot_knockback", "flee_then_stop",
             "unreachable_wait", "lost_search")
TERRAIN_SCENARIOS = ("terrain_ledge",)
DUEL_ZOMBIE_SCENARIOS = ("duel_flat", "duel_axe", "duel_wall_sword", "duel_wall_axe", "duel_corner")
COW_SCENARIOS = ("cow_flee", "cow_pen")
DUEL_SCENARIOS = DUEL_ZOMBIE_SCENARIOS + ("weapon_choice",) + COW_SCENARIOS
AIM_SCENARIOS = ("aim_occluded",)
ALL_SCENARIOS = SCENARIOS + TERRAIN_SCENARIOS + DUEL_SCENARIOS + AIM_SCENARIOS
MAX_TICKS = 600

# Vanilla Minecraft 1.21 weapon stats from D:/My_project/mc_ai/.tmp/d173/vanilla-facts.md
# (Items static init + ToolMaterials; player base damage 1.0, base attack speed 4.0).
# Kept fixture-local: never read config/combat/ or config/interaction/.
WEAPON_STATS: dict[str, tuple[float, float]] = {
    "minecraft:wooden_sword": (4.0, 1.6),
    "minecraft:golden_sword": (4.0, 1.6),
    "minecraft:stone_sword": (5.0, 1.6),
    "minecraft:iron_sword": (6.0, 1.6),
    "minecraft:diamond_sword": (7.0, 1.6),
    "minecraft:netherite_sword": (8.0, 1.6),
    "minecraft:wooden_axe": (7.0, 0.8),
    "minecraft:stone_axe": (9.0, 0.8),
    "minecraft:iron_axe": (9.0, 0.9),
    "minecraft:golden_axe": (7.0, 1.0),
    "minecraft:diamond_axe": (9.0, 1.0),
    "minecraft:netherite_axe": (10.0, 1.0),
}
UNARMED_STATS: tuple[float, float] = (1.0, 4.0)
LEGACY_NO_HOTBAR_ITEM = "minecraft:stone_sword"
LEGACY_NO_HOTBAR_STATS: tuple[float, float] = WEAPON_STATS[LEGACY_NO_HOTBAR_ITEM]
# Zombie natural armor 2 + leather helmet 1 (vanilla-facts.md).
DUEL_ZOMBIE_ARMOR = 3.0
DUEL_ZOMBIE_MAX_HEALTH = 40.0
COW_SCENARIO_SEED = 173


def weapon_stats(item_id: str | None) -> tuple[float, float]:
    """Return (full_damage, attack_speed) for a held item per vanilla-facts.md."""
    if item_id is None:
        return UNARMED_STATS
    return WEAPON_STATS.get(item_id, UNARMED_STATS)


def armor_reduced_damage(damage: float, armor: float, toughness: float = 0.0) -> float:
    """Vanilla 1.21 DamageUtil.getDamageLeft (vanilla-facts.md)."""
    if armor <= 0.0 or damage <= 0.0:
        return damage
    effective = min(20.0, max(armor / 5.0, armor - 4.0 * damage / (toughness + 8.0)))
    return damage * (1.0 - effective / 25.0)


# Vanilla Minecraft 1.21 EntityTrackerEntry + LivingEntity client lerp constants
# verified via javap on minecraft-merged 1.21+build.9-v2 yarn jar:
# - EntityType$Builder.<init>: trackingTickInterval = 3 (both ZOMBIE & COW inherit default 3)
# - EntityTrackerEntry.tick: delta_sq >= 7.62939453125e-6 (2^-17), force pos every 60 ticks,
#   force full teleport after updatesWithoutVehicle > 400 or onGround change or delta > 32767/4096,
#   velocity packet on alwaysUpdateVelocity / velocityDirty if v_sq_diff > 1e-7
# - ClientPlayNetworkHandler.onEntity / onEntityPosition: interpolationSteps = 3
# - LivingEntity.tickMovement / Entity.lerpPosAndRotation: alpha = 1 / bodyTrackingIncrements
CLIENT_TRACKING_INTERVAL_TICKS = 3
CLIENT_LERP_STEPS = 3
TRACKER_MOVE_SQ_THRESHOLD = 7.62939453125e-6
TRACKER_FORCE_POS_INTERVAL = 60
TRACKER_FORCE_TELEPORT_UPDATES = 400
TRACKER_VELOCITY_SQ_THRESHOLD = 1.0e-7


def _quantize_packet_velocity(vel: tuple[float, float, float]) -> tuple[float, float, float]:
    return tuple(math.trunc(max(-3.9, min(3.9, v)) * 8000) / 8000 for v in vel)


class ClientEntityTracker:
    """Vanilla 1.21 server EntityTrackerEntry + client LivingEntity 3-step lerp.

    Affects observations only (visible_entities, tracked_entity, client targeting);
    never alters server truth positions or server-side combat hit detection.
    """

    def __init__(
        self,
        position: tuple[float, float, float],
        *,
        on_ground: bool = True,
        tick_interval: int = CLIENT_TRACKING_INTERVAL_TICKS,
        lerp_steps: int = CLIENT_LERP_STEPS,
    ) -> None:
        self.tick_interval = tick_interval
        self.lerp_steps = lerp_steps
        self.tracking_tick = 0
        self.updates_without_vehicle = 0
        self.synced_pos = position
        self.last_sent_velocity = (0., 0., 0.)
        self.last_on_ground = on_ground
        self.velocity_dirty = False

        self.client_pos = position
        self.client_velocity = (0., 0., 0.)
        self.client_on_ground = on_ground
        self.server_lerp_target = position
        self.body_tracking_increments = 0

        self._pending_pos: tuple[tuple[float, float, float], bool] | None = None
        self._pending_vel: tuple[float, float, float] | None = None
        self.position_packets_sent = 0
        self.velocity_packets_sent = 0

    def mark_velocity_dirty(self) -> None:
        """Mirror LivingEntity.takeKnockback setting entity.velocityDirty = true."""
        self.velocity_dirty = True

    def step_client_tick(self) -> None:
        """Receive previous server tick's packets and advance client LivingEntity.tickMovement."""
        if self._pending_vel is not None:
            self.client_velocity = self._pending_vel
            self._pending_vel = None
        if self._pending_pos is not None:
            pos, on_ground = self._pending_pos
            self._pending_pos = None
            self.server_lerp_target = pos
            self.body_tracking_increments = self.lerp_steps
            self.client_on_ground = on_ground

        if self.body_tracking_increments > 0:
            alpha = 1.0 / self.body_tracking_increments
            self.client_pos = tuple(
                c + alpha * (s - c)
                for c, s in zip(self.client_pos, self.server_lerp_target)
            )
            self.body_tracking_increments -= 1
        else:
            self.client_velocity = tuple(v * 0.98 for v in self.client_velocity)

        self.client_velocity = tuple(
            0.0 if abs(v) < 0.003 else v for v in self.client_velocity
        )

    def step_server_tracker(
        self,
        truth_pos: tuple[float, float, float],
        truth_vel: tuple[float, float, float],
        truth_on_ground: bool,
    ) -> None:
        """Mirror EntityTrackerEntry.tick() after the server entity advances."""
        if self.tracking_tick % self.tick_interval == 0 or self.velocity_dirty:
            self.updates_without_vehicle += 1
            dx = truth_pos[0] - self.synced_pos[0]
            dy = truth_pos[1] - self.synced_pos[1]
            dz = truth_pos[2] - self.synced_pos[2]
            moved = (dx * dx + dy * dy + dz * dz) >= TRACKER_MOVE_SQ_THRESHOLD
            send_pos = moved or (self.tracking_tick % TRACKER_FORCE_POS_INTERVAL == 0)
            max_rel = 32767.0 / 4096.0
            force_full = (
                abs(dx) > max_rel or abs(dy) > max_rel or abs(dz) > max_rel
                or self.updates_without_vehicle > TRACKER_FORCE_TELEPORT_UPDATES
                or self.last_on_ground != truth_on_ground
            )
            if force_full:
                self.last_on_ground = truth_on_ground
                self.updates_without_vehicle = 0
                self.synced_pos = truth_pos
                self._pending_pos = (truth_pos, truth_on_ground)
                self.position_packets_sent += 1
            elif send_pos:
                qpos = (
                    self.synced_pos[0] + round(dx * 4096.0) / 4096.0,
                    self.synced_pos[1] + round(dy * 4096.0) / 4096.0,
                    self.synced_pos[2] + round(dz * 4096.0) / 4096.0,
                )
                self.synced_pos = qpos
                self._pending_pos = (qpos, truth_on_ground)
                self.position_packets_sent += 1

            # EntityType.alwaysUpdateVelocity() is true for both ZOMBIE and COW.
            if self.tracking_tick > 0:
                v_sq_diff = sum((a - b) ** 2 for a, b in zip(truth_vel, self.last_sent_velocity))
                if v_sq_diff > TRACKER_VELOCITY_SQ_THRESHOLD or (
                    v_sq_diff > 0.0 and sum(v * v for v in truth_vel) == 0.0
                ):
                    self.last_sent_velocity = truth_vel
                    self._pending_vel = _quantize_packet_velocity(truth_vel)
                    self.velocity_packets_sent += 1
            self.velocity_dirty = False
        self.tracking_tick += 1


def _scenario_start(name: str) -> tuple[float, float, float]:
    if name == "cow_pen":
        return (1.5, 64., 3.5)
    return START


def _scenario_hotbar(name: str) -> dict[int, tuple[str, int]] | None:
    if name == "terrain_ledge":
        return {0: ("minecraft:stone_sword", 1), 1: ("minecraft:cobblestone", 64)}
    if name in ("duel_flat", "duel_wall_sword", "duel_corner", "cow_flee", "cow_pen", "aim_occluded"):
        return {0: ("minecraft:stone_sword", 1)}
    if name in ("duel_axe", "duel_wall_axe"):
        return {0: ("minecraft:stone_axe", 1)}
    if name == "weapon_choice":
        return {
            0: ("minecraft:cobblestone", 64),
            1: ("minecraft:stone_axe", 1),
            2: ("minecraft:stone_sword", 1),
        }
    return None


def _scenario_target_config(name: str):
    if name in DUEL_ZOMBIE_SCENARIOS:
        return ("minecraft:zombie", ZOMBIE_SIZE, DUEL_ZOMBIE_MAX_HEALTH,
                DUEL_ZOMBIE_ARMOR, "duel_zombie", True)
    if name in COW_SCENARIOS:
        return ("minecraft:cow", COW_SIZE, COW_MAX_HEALTH, 0.0, "cow", False)
    if name == "aim_occluded":
        return ("minecraft:cow", COW_SIZE, COW_MAX_HEALTH, 0.0, "script", False)
    return ("minecraft:zombie", ZOMBIE_SIZE, 20.0, 0.0, "script", False)


def _zombie_attack_box_overlaps(zombie_pos, player_box: Aabb, expansion: float) -> bool:
    box = _box(zombie_pos, ZOMBIE_SIZE)
    attack_box = Aabb(box.min_x - expansion, box.min_y, box.min_z - expansion,
                      box.max_x + expansion, box.max_y, box.max_z + expansion)
    return all(attack_box.as_tuple()[i] < player_box.as_tuple()[i + 3]
               and attack_box.as_tuple()[i + 3] > player_box.as_tuple()[i] for i in range(3))


def entity_in_formal_view(eye, target, yaw_radians, pitch_radians, *, size=ZOMBIE_SIZE):
    """Formal entity range/FOV only; the gauge retains its own wall ray.

    ClientObservationCollector uses nearest-box range, native surface boxes
    through 16 blocks, then center yaw/pitch offsets through 32 blocks. An
    empty native scene applies exactly the near box/FOV rule without changing
    the gauge's original occlusion or map sensor.
    """
    x, y, z = target
    w, h, d = size
    box = (x - w / 2., y, z - d / 2., x + w / 2., y + h, z + d / 2.)
    distance_squared = sum(max(lo - p, p - hi, 0.) ** 2
                           for p, lo, hi in zip(eye, box[:3], box[3:]))
    if distance_squared > 32. ** 2:
        return False
    if distance_squared <= 16. ** 2:
        from scripts.surface_depth_probe.native import Cache

        with Cache() as surface:
            surface.update(dict(boxes=[], owners=[], centers=[], opaque=[]))
            camera = (*eye, -math.degrees(yaw_radians), math.degrees(pitch_radians))
            return bool(surface.visible_boxes(camera, (box,), 16.)[0])
    dx, dy, dz = x - eye[0], y + h / 2. - eye[1], z - eye[2]
    yaw_offset = math.atan2(-dx, dz) - yaw_radians
    yaw_offset = math.atan2(math.sin(yaw_offset), math.cos(yaw_offset))
    pitch_offset = -math.atan2(dy, math.hypot(dx, dz)) - pitch_radians
    return abs(yaw_offset) <= math.pi / 3. and abs(pitch_offset) <= math.pi / 3.


def scenario_definition(name):
    if name not in ALL_SCENARIOS:
        raise ValueError("unknown melee gauge scenario: " + str(name))
    descriptions = {
        "still": "stationary at (.5,64,6.5)",
        "walk_1_0": "+z straight, 1 block/s",
        "walk_2_0": "+z straight, 2 blocks/s",
        "flee_4_3": "+z straight, 4.3 blocks/s",
        "circle_3": "radius 3 around robot start, clockwise viewed from above, 2 blocks/s",
        "approach_1_0": "-z straight, 1 block/s, stops at robot initial position at tick120",
        "hidden_memory": "(.5,64,2.5) until tick20; +x 4.3 blocks/s until tick40, then +z 4.3 blocks/s until tick60; holds behind x=2 wall",
        "start_no_vision": "stationary; visible entity omitted ticks0..4, registered tracked entity retained; vision available tick5",
        "authorization_denied": "stationary behind x=2 wall at (4.5,64,4.5); tracked but never seen or hit; no engagement grant",
        "lost_for_good": "stationary; visible and tracked entity permanently removed at tick30, no death signal",
        "robot_knockback": "stationary target; robot hit tick25: pre-movement vanilla knockback toward -z, strength 0.4, packet-quantized velocity, health -2",
        "flee_then_stop": "+z straight at 4.3 blocks/s for 40 ticks, then stationary",
        "unreachable_wait": "stationary target across a 5-block wide, 4-block deep trench; Reach waits ~5s then reports needs_task_decision",
        "lost_search": "target visible ticks0..4 then moves out of sight permanently without revoking engagement; driver searches last seen then fails target_lost within 10.5s",
        "terrain_ledge": "stationary zombie on a 3-block-high wide platform at (.5,67,6.5); pillar up with place authorization or wait with off",
        "duel_flat": "aggro zombie at (.5,64,6.5), health 40, armor 3 (2 natural + 1 helmet), chases and attacks; hotbar 0=stone_sword",
        "duel_axe": "aggro zombie at (.5,64,6.5), health 40, armor 3 (2 natural + 1 helmet), chases and attacks; hotbar 0=stone_axe",
        "duel_wall_sword": "same as duel_flat with 3-high wall directly behind robot (z=-2, front face z=-1.0 = 1.5 blocks behind start, x=-6..7)",
        "duel_wall_axe": "same as duel_axe with 3-high wall directly behind robot (z=-1, front face z=0.0 = 0.5 blocks behind start, closest integer face to z=-0.5, x=-6..7)",
        "duel_corner": "robot in 3-high corner (x=-1, z=-1..4 and z=-1, x=-1..4), aggro zombie at (3.5,64,3.5), health 40, armor 3; hotbar 0=stone_sword",
        "weapon_choice": "stationary zombie at (.5,64,6.5), health 20; hotbar 0=cobblestone (selected), 1=stone_axe, 2=stone_sword",
        "cow_flee": "cow at (.5,64,6.5), health 10, panics 40 ticks on hit; hotbar 0=stone_sword",
        "cow_pen": "cow at (.5,64,6.5) and robot at (1.5,64,3.5) inside 7x7 2-high pen (interior x=-2..4, z=2..8), health 10; hotbar 0=stone_sword",
        "aim_occluded": "stationary cow at (1.5,64,5.55) behind a 1-block-high step corner (x=1..3, z=2..4, y=64) that occludes box center while exposing the upper body; hotbar 0=stone_sword",
    }
    entity_type = _scenario_target_config(name)[0]
    knockback = ("hostile_mobs.knock_back_zombie + step_zombie (NOMINAL)"
                 if name in DUEL_ZOMBIE_SCENARIOS else
                 "cow knockback 0.4 + 40-tick panic fleeing"
                 if name in COW_SCENARIOS else
                 "cumulative 0.4-block horizontal displacement added on every damaging hit")
    client_tracking = name in DUEL_SCENARIOS
    return {"name": name, "description": descriptions[name], "duration_ticks": MAX_TICKS,
            "task_deadline_ns": TASK_LIMIT_NS, "ticks_per_second": 20,
            "entity_type": entity_type, "knockback": knockback,
            # Enabled only for D173 new scenarios; legacy 14 + terrain_ledge keep direct
            # truth observations so historical baselines remain strictly comparable.
            "client_position_tracking": client_tracking}


def script_position(name, elapsed_tick):
    scenario_definition(name)
    t = min(MAX_TICKS, max(0, elapsed_tick))
    if name == "flee_then_stop":
        return (.5, 64., 6.5 + 4.3 * min(t, 40) / 20.)
    speed = {"walk_1_0": 1., "walk_2_0": 2., "flee_4_3": 4.3}.get(name)
    if speed is not None:
        return (.5, 64., 6.5 + speed*t/20.)
    if name == "circle_3":
        angle = 2.*t/(20.*3.)
        return (.5+3.*math.sin(angle), 64., .5+3.*math.cos(angle))
    if name == "approach_1_0":
        return (.5, 64., max(.5, 6.5-t/20.))
    if name == "hidden_memory":
        return (.5+4.3*min(20, max(0, t-20))/20., 64.,
                2.5+4.3*min(20, max(0, t-40))/20.)
    if name == "authorization_denied":
        return (4.5, 64., 4.5)
    if name == "unreachable_wait":
        return (.5, 64., 8.5)
    if name == "terrain_ledge":
        return (.5, 67., 6.5)
    if name == "duel_corner":
        return (3.5, 64., 3.5)
    if name == "aim_occluded":
        return (1.5, 64., 5.55)
    return TARGET


def gauge_scene(name):
    scenario_definition(name)
    # The long corridor also covers 4.3 blocks/s * 30s without floor exits.
    solids = {(x, 63, z): "minecraft:stone"
              for x in range(-8, 10) for z in range(-8, 142)}
    if name in {"hidden_memory", "authorization_denied"}:
        # Allow the scripted side step plus accumulated hit displacement to
        # pass the wall's front end before moving behind it.
        wall_start = 1 if name == "authorization_denied" else 4
        solids.update({(2, y, z): "minecraft:stone"
                       for y in range(64, 68) for z in range(wall_start, 8)})
    if name in DUEL_ZOMBIE_SCENARIOS:
        # Wide flat arena so sustained backing-up or knockback never walks off an artificial cliff.
        arena = {(x, 63, z): "minecraft:stone"
                 for x in range(-24, 25) for z in range(-24, 25)}
        if name == "duel_wall_sword":
            # 3-high wall directly behind robot (z=-2 occupies [-2,-1], front face at z=-1.0 = 1.5 blocks behind z=0.5).
            arena.update({(x, y, -2): "minecraft:stone"
                          for y in range(64, 67) for x in range(-6, 8)})
        elif name == "duel_wall_axe":
            # 3-high wall directly behind robot (z=-1 occupies [-1,0], front face at z=0.0, closest integer grid face to z=-0.5).
            arena.update({(x, y, -1): "minecraft:stone"
                          for y in range(64, 67) for x in range(-6, 8)})
        elif name == "duel_corner":
            arena.update({(-1, y, z): "minecraft:stone"
                          for y in range(64, 67) for z in range(-1, 5)})
            arena.update({(x, y, -1): "minecraft:stone"
                          for y in range(64, 67) for x in range(-1, 5)})
        return Scene(arena, ((-24, 24), (63, 68), (-24, 24)))
    if name == "cow_flee":
        flat = {(x, 63, z): "minecraft:stone"
                for x in range(-20, 22) for z in range(-16, 42)}
        return Scene(flat, ((-20, 21), (63, 68), (-16, 41)))
    if name == "cow_pen":
        # 7x7 interior (x in -2..4, z in 2..8) surrounded by a 2-high wall.
        pen = {}
        for x in range(-3, 6):
            for z in range(1, 10):
                pen[(x, 63, z)] = "minecraft:stone"
                if x in (-3, 5) or z in (1, 9):
                    for y in (64, 65):
                        pen[(x, y, z)] = "minecraft:stone"
        return Scene(pen, ((-3, 5), (63, 68), (1, 9)))
    if name == "unreachable_wait":
        # Sealed arena (x in [-4, 4], z in [-4, 12]) split by a 5-block wide,
        # 4-block deep trench (z=2..6, pit floor y=59) so no known or unknown
        # detour exists around the gap.
        arena = {}
        for x in range(-4, 5):
            for z in range(-4, 13):
                if 2 <= z <= 6:
                    arena[(x, 59, z)] = "minecraft:stone"
                else:
                    arena[(x, 63, z)] = "minecraft:stone"
                if x in (-4, 4) or z in (-4, 12):
                    for y in range(60, 68):
                        arena[(x, y, z)] = "minecraft:stone"
        return Scene(arena, ((-4, 4), (59, 68), (-4, 12)))
    if name == "aim_occluded":
        # Flat floor with a 1-block-high terrace (x=1..3, z=2..4, y=64); its north-west
        # corner (1, 64, 4) occludes the cow's box center from the western approach lane.
        terrace = {(x, 63, z): "minecraft:stone" for x in range(-6, 8) for z in range(-4, 12)}
        for x in range(1, 4):
            for z in range(2, 5):
                terrace[(x, 64, z)] = "minecraft:stone"
        return Scene(terrace, ((-6, 7), (63, 68), (-4, 11)))
    if name == "terrain_ledge":
        # Sealed room (x in [-3, 3], z in [-2, 10], y in [63, 72]) with a
        # 3-block-high wide platform (z=4..9, y=64..66, top standing y=67).
        room = {}
        for x in range(-3, 4):
            for z in range(-2, 11):
                room[(x, 63, z)] = "minecraft:stone"
                room[(x, 72, z)] = "minecraft:stone"
                if x in (-3, 3) or z in (-2, 10):
                    for y in range(64, 72):
                        room[(x, y, z)] = "minecraft:stone"
                elif 4 <= z <= 9:
                    for y in range(64, 67):
                        room[(x, y, z)] = "minecraft:stone"
        return Scene(room, ((-3, 3), (63, 72), (-2, 10)))
    return Scene(solids, ((-8, 9), (63, 68), (-8, 141)))


class MeleeGaugeBackend(FaultBackend):
    apply_sampled_operation = JumpMeleeBackend.apply_sampled_operation
    slow_after_sprint_hit = JumpMeleeBackend.slow_after_sprint_hit

    def __init__(self, *args, scenario="still", target_damage_event_source="self",
                 hotbar: dict[int, tuple[str, int]] | None = None,
                 selected_hotbar_slot: int = 0,
                 target_health: float | None = None,
                 target_armor: float | None = None,
                 target_entity_type: str | None = None,
                 zombie_parameters=ZOMBIE_NOMINAL,
                 cow_seed: int = COW_SCENARIO_SEED,
                 robot_immortal: bool | None = None,
                 client_position_tracking: bool | None = None, **kwargs):
        if target_damage_event_source not in ("self", None):
            raise ValueError("unsupported target damage event source")
        # Parent tests may retain the legacy scene without target source events.
        self.target_damage_event_source = target_damage_event_source
        self.scenario = scenario
        (default_type, default_size, default_hp, default_armor,
         self.target_mode, default_immortal) = _scenario_target_config(scenario)
        self.client_position_tracking = (
            bool(scenario_definition(scenario)["client_position_tracking"])
            if client_position_tracking is None else bool(client_position_tracking)
        )
        self.target_entity_type = default_type if target_entity_type is None else target_entity_type
        self.target_size = (COW_SIZE if self.target_entity_type == "minecraft:cow"
                            else default_size)
        self.target_max_health = float(default_hp if target_health is None else target_health)
        self.target_health = self.target_max_health
        self.target_armor = float(default_armor if target_armor is None else target_armor)
        self.robot_immortal = default_immortal if robot_immortal is None else bool(robot_immortal)
        self.zombie_parameters = zombie_parameters
        self.profile = "navigation_v1"
        self.cooldown = 1.
        self.target_hurt = 0
        self.target_offset = (0., 0., 0.)
        self.target_velocity = (0., 0., 0.)
        self.target = script_position(scenario, 0)
        self._client_tracker: ClientEntityTracker | None = (
            ClientEntityTracker(self.target) if self.client_position_tracking else None
        )
        self._zombie: _Zombie | None = (
            _Zombie(TRACK, self.target, health=self.target_health)
            if self.target_mode == "duel_zombie" else None
        )
        self._cow: CowState | None = (
            CowState(self.target, health=self.target_health)
            if self.target_mode == "cow" else None
        )
        self._cow_seed = cow_seed
        self._cow_rng = random.Random(cow_seed)
        self.player_immunity = 0
        self.robot_raw_health = 20.0
        self.robot_died = False
        self.robot_hits_taken = 0
        self.zombie_attack_range_ticks = 0
        self.hotbar_switches = 0
        self.hotbar_switch_events: list[dict] = []
        self._mob_collision_scene = None
        self._mob_collision_cells: dict[tuple[int, int, int], list[tuple[int, Aabb]]] = {}
        self.attack_rows, self.hit_rows, self.tick_rows = [], [], []
        self.damage_events = []
        self.operation_replies = {}
        self.sprint_hit_slowdowns = []
        self.placements: list[tuple[int, int, int]] = []
        self.selected_hotbar_slot = selected_hotbar_slot
        self.hotbar: list[ItemStackV2] | None = None
        if hotbar is not None:
            slots = [_EMPTY_STACK] * 9
            for slot, (item_id, count) in hotbar.items():
                slots[slot] = (
                    ItemStackV2(False, item_id, count, 0, 0, False, None)
                    if count > 0 else _EMPTY_STACK
                )
            self.hotbar = slots
        super().__init__(*args, **kwargs)

    @property
    def elapsed_tick(self):
        return self.movement_tick - 1

    def _held_item_id(self) -> str | None:
        if self.hotbar is None:
            return LEGACY_NO_HOTBAR_ITEM
        held = self.hotbar[self.selected_hotbar_slot]
        if held.empty or held.item_id is None:
            return None
        return held.item_id

    def _held_weapon_stats(self) -> tuple[float, float]:
        if self.hotbar is None:
            return LEGACY_NO_HOTBAR_STATS
        return weapon_stats(self._held_item_id())

    def select_hotbar_slot(self, slot: int) -> bool:
        """Select a hotbar slot; reset attack cooldown only when the slot changes."""
        if self.hotbar is None or slot == self.selected_hotbar_slot:
            return False
        previous = self.selected_hotbar_slot
        self.selected_hotbar_slot = slot
        self.cooldown = 0.0
        self.hotbar_switches += 1
        self.hotbar_switch_events.append({
            "elapsed_tick": self.elapsed_tick + 1,
            "from_slot": previous,
            "to_slot": slot,
            "held_item": self._held_item_id(),
        })
        return True

    def _truth_target_on_ground(self) -> bool:
        if self._zombie is not None:
            return self._zombie.on_ground
        if self._cow is not None:
            return (abs(self._cow.impulse[1]) < MOB_EPS
                    and abs(self.target[1] - math.floor(self.target[1] + 1e-6)) < 1e-4)
        return True

    def _observed_target_position(self) -> tuple[float, float, float]:
        if self._client_tracker is not None:
            return self._client_tracker.client_pos
        return self.target

    def _observed_target_velocity(self) -> tuple[float, float, float]:
        if self._client_tracker is not None:
            return self._client_tracker.client_velocity
        return self.target_velocity

    def _observed_target_on_ground(self) -> bool:
        if self._client_tracker is not None:
            return self._client_tracker.client_on_ground
        return self._truth_target_on_ground()

    def _server_box_distance_from_eye(self) -> float:
        eye = self._eye()
        x, y, z = self.target
        w, h, d = self.target_size
        box = (x - w / 2., y, z - d / 2., x + w / 2., y + h, z + d / 2.)
        return math.sqrt(sum(max(lo - p, p - hi, 0.) ** 2
                             for p, lo, hi in zip(eye, box[:3], box[3:])))

    def ray_target(self, *, position=None):
        eye = self._eye()
        yaw, pitch = self.state.yaw_radians, self.state.pitch_radians
        direction = (-math.sin(yaw) * math.cos(pitch), -math.sin(pitch),
                     math.cos(yaw) * math.cos(pitch))
        x, y, z = self.target if position is None else position
        w, h, d = self.target_size
        lower, upper = (x - w / 2., y, z - d / 2.), (x + w / 2., y + h, z + d / 2.)
        near, far = 0., 3.
        for origin, delta, lo, hi in zip(eye, direction, lower, upper):
            if abs(delta) < 1e-12:
                if not lo <= origin <= hi:
                    return None
                continue
            a, b = sorted(((lo - origin) / delta, (hi - origin) / delta))
            near, far = max(near, a), min(far, b)
            if near > far:
                return None
        hit = tuple(origin + near * delta for origin, delta in zip(eye, direction))
        if not self._visible(eye, hit, tuple(math.floor(v) for v in hit)):
            return None
        return hit, near

    def _zombie_unobstructed(self, origin, target) -> bool:
        distance = math.dist(origin, target)
        steps = max(1, math.ceil(distance / .025))
        for i in range(steps + 1):
            point = tuple(origin[j] + (target[j] - origin[j]) * i / steps for j in range(3))
            if self._blocked(point):
                return False
        return True

    def _nearby_mob_collisions(self, position, impulse, speed, size):
        if self._mob_collision_scene is not self.scene:
            cells: dict[tuple[int, int, int], list[tuple[int, Aabb]]] = {}
            serial = 0
            for cell, block in self.scene.solids.items():
                for box in self.scene.geometry(block).world_boxes(cell):
                    values = box.as_tuple()
                    for x in range(math.floor(values[0]), math.floor(values[3]) + 1):
                        for y in range(math.floor(values[1]), math.floor(values[4]) + 1):
                            for z in range(math.floor(values[2]), math.floor(values[5]) + 1):
                                cells.setdefault((x, y, z), []).append((serial, box))
                    serial += 1
            self._mob_collision_cells = cells
            self._mob_collision_scene = self.scene
        x, y, z = position
        dx, dz = speed + abs(impulse[0]), speed + abs(impulse[2])
        dy = impulse[1] - .08
        low = (x - size[0] / 2 - dx - 2, y + min(0., dy) - 2, z - size[2] / 2 - dz - 2)
        high = (x + size[0] / 2 + dx + 2, y + size[1] + max(0., dy) + 2, z + size[2] / 2 + dz + 2)
        found = {}
        for bx in range(math.floor(low[0]), math.floor(high[0]) + 1):
            for by in range(math.floor(low[1]), math.floor(high[1]) + 1):
                for bz in range(math.floor(low[2]), math.floor(high[2]) + 1):
                    found.update(self._mob_collision_cells.get((bx, by, bz), ()))
        return [found[index] for index in sorted(found)]

    def _apply_robot_damage(self, damage: float) -> None:
        self.robot_raw_health -= damage
        self.damage_taken += damage
        if self.robot_raw_health <= 0.0:
            self.robot_died = True
        self.health = max(0.0, self.robot_raw_health) if self.robot_immortal else self.robot_raw_health
        if self.perturbations.report_hurt_animation:
            self.hurt_animation_ticks = 10

    def target_visible(self, *, position=None):
        if self.scenario == "start_no_vision" and self.elapsed_tick < 5:
            return False
        if self.scenario == "lost_for_good" and self.elapsed_tick >= 30:
            return False
        if self.scenario == "lost_search" and self.elapsed_tick >= 5:
            return False
        pos = self._observed_target_position() if position is None else position
        eye = self._eye()
        if not entity_in_formal_view(eye, pos,
                    self.state.yaw_radians, self.state.pitch_radians,
                    size=self.target_size):
            return False
        center_h = 1. if self.target_entity_type == "minecraft:zombie" else self.target_size[1] * .5
        point = (pos[0], pos[1] + center_h, pos[2])
        if self._visible(eye, point, tuple(math.floor(v) for v in point)):
            return True
        if self.scenario == "aim_occluded":
            top = (pos[0], pos[1] + self.target_size[1] * .9, pos[2])
            return self._visible(eye, top, tuple(math.floor(v) for v in top))
        return False

    def observation(self, **kwargs):
        snapshot = super().observation(**kwargs)
        obs_pos = self._observed_target_position()
        obs_vel = self._observed_target_velocity()
        target_on_ground = self._observed_target_on_ground()
        own = self.state.position
        visible = self.target_visible(position=obs_pos)
        rel_pos = Vec3V0(*(obs_pos[i] - own[i] for i in range(3)))
        rel_vel = Vec3V0(*tuple(v - o for v, o in zip(
            obs_vel, self.state.velocity_blocks_per_tick)))
        entity = replace(snapshot.perception.value.visible_entities[0],
            entity_type=self.target_entity_type,
            bounding_box_size=Vec3V0(*self.target_size),
            relative_position=rel_pos,
            relative_velocity=rel_vel,
            is_on_ground=target_on_ground,
            hurt_animation_ticks=self.target_hurt)
        tracked = replace(snapshot.tracked_entity.value,
            entity_type=self.target_entity_type,
            bounding_box_size=Vec3V0(*self.target_size),
            relative_position=rel_pos,
            relative_velocity=rel_vel,
            is_on_ground=target_on_ground,
            health_points=self.target_health,
            max_health_points=self.target_max_health,
            is_dead=self.target_health <= 0.)
        tracked_group = replace(snapshot.tracked_entity, value=tracked)
        if self.scenario == "lost_for_good" and self.elapsed_tick >= 30:
            tracked_group = ObservationGroupV2.missing(snapshot.world_time_ticks.value,
                "client_registered_entity", "entity_unavailable")
        if self.scenario == "lost_search" and self.elapsed_tick >= 5:
            tracked_group = ObservationGroupV2.missing(snapshot.world_time_ticks.value,
                "client_registered_entity", "entity_out_of_range")
        targeting = snapshot.targeting
        blocks = None
        if self.hotbar is not None:
            blocks = {block.position: block for block in snapshot.perception.value.blocks}
            box = self.state.body_box
            for x in range(math.floor(box.min_x), math.ceil(box.max_x)):
                for y in range(math.floor(box.min_y) - 1, math.ceil(box.max_y)):
                    for z in range(math.floor(box.min_z), math.ceil(box.max_z)):
                        cell = (x, y, z)
                        if cell not in self.scene.solids:
                            if cell in blocks:
                                blocks[cell] = replace(
                                    blocks[cell],
                                    sources=tuple(sorted(set(blocks[cell].sources) | {"body_contact"})),
                                )
                            else:
                                blocks[cell] = observed_block(
                                    cell, "minecraft:air", kind="empty", sources=("body_contact",),
                                )
        if self.profile == "interaction_v1":
            ray = self.ray_target(position=obs_pos) if visible else None
            if ray is not None:
                target = TargetingStateV3("entity", None, TRACK, None, Vec3V0(*ray[0]), ray[1])
            elif self.hotbar is not None:
                block_hit = PlacementCalculatorBackend._target(self)
                if block_hit is not None:
                    distance, cell, face, point = block_hit
                    target = TargetingStateV3("block", cell, None, face, Vec3V0(*point), distance)
                    if cell in blocks:
                        blocks[cell] = replace(
                            blocks[cell],
                            sources=tuple(sorted(set(blocks[cell].sources) | {"current_target"})),
                        )
                else:
                    target = TargetingStateV3("miss", None, None, None, None, None)
            else:
                target = TargetingStateV3("miss", None, None, None, None, None)
            targeting = ObservationGroupV2.valid(snapshot.world_time_ticks.value,
                "client_perception_filtered", target)
        perception_value = replace(snapshot.perception.value,
            visible_entities=(entity,) if visible else ())
        inventory_group = snapshot.inventory
        if self.hotbar is not None:
            hotbar = tuple(self.hotbar)
            held = hotbar[self.selected_hotbar_slot]
            inventory = replace(snapshot.inventory.value, main=hotbar + (_EMPTY_STACK,) * 27,
                                main_hand=held, selected_hotbar_slot=self.selected_hotbar_slot)
            inventory_group = replace(snapshot.inventory, value=inventory)
            perception_value = replace(
                perception_value,
                blocks=tuple(blocks[cell] for cell in sorted(blocks)),
                air_query_results=tuple(
                    result for result in perception_value.air_query_results
                    if result.status == "visible_air" or result.position not in blocks
                ),
            )
        return replace(snapshot, field_profile=self.profile, targeting=targeting,
            inventory=inventory_group,
            self_state=replace(snapshot.self_state,
                value=replace(snapshot.self_state.value, attack_cooldown=self.cooldown)),
            perception=replace(snapshot.perception, value=perception_value),
            tracked_entity=tracked_group, damage_events=tuple(self.damage_events))

    def advance(self, movement, look_yaw=0., look_pitch=0.):
        old_target = self.target
        tick = self.movement_tick + 1
        own_before = self.state
        zombie_in_attack_range: bool | None = None

        if self._client_tracker is not None:
            self._client_tracker.step_client_tick()

        if self._zombie is not None:
            self.player_immunity = max(0, self.player_immunity - 1)
            if self._zombie.health > 0:
                obstacles = self._nearby_mob_collisions(
                    self._zombie.position, self._zombie.impulse,
                    self.zombie_parameters.speed_blocks_per_tick, ZOMBIE_SIZE,
                ) + [own_before.body_box]
                step = step_zombie(
                    self._zombie, own_before.body_box, own_before.position,
                    own_before.on_ground, self.zombie_parameters, obstacles, tick,
                    pursuing=True, player_eye=self._eye(),
                    unobstructed=self._zombie_unobstructed,
                    player_alive=True, player_immunity=self.player_immunity,
                )
                self.target = self._zombie.position
                self.target_velocity = self._zombie.velocity
                self.target_hurt = self._zombie.hurt
                zombie_in_attack_range = step.in_attack_range
                if step.in_attack_range:
                    self.zombie_attack_range_ticks += 1
                if step.attack_succeeded:
                    self.robot_hits_taken += 1
                    self._apply_robot_damage(self.zombie_parameters.damage_points)
                    self.player_immunity = 10
                    self.damage_events.append(DamageEventV3(
                        len(self.damage_events) + 1, 100 + self.sequence,
                        True, None, "minecraft:mob_attack",
                        True, False, TRACK, True, False, TRACK,
                    ))
                    away_x, away_z = step.knockback_direction
                    self.perturbations.knockbacks[tick] = (
                        away_x, away_z, self.zombie_parameters.player_knockback,
                    )
            else:
                self.target_velocity = (0., 0., 0.)
                self.target_hurt = max(0, self.target_hurt - 1)
                zombie_in_attack_range = False
            super().advance(movement, look_yaw, look_pitch)
        elif self._cow is not None:
            if self._cow.health > 0:
                obstacles = self._nearby_mob_collisions(
                    self._cow.position, self._cow.impulse, 0.4, COW_SIZE,
                )
                step_cow(self._cow, tick, obstacles, self.scene, self._cow_rng)
                self.target = self._cow.position
                self.target_velocity = self._cow.velocity
                self.target_hurt = self._cow.hurt
            else:
                self.target_velocity = (0., 0., 0.)
                self.target_hurt = max(0, self.target_hurt - 1)
            super().advance(movement, look_yaw, look_pitch)
        else:
            super().advance(movement, look_yaw, look_pitch)
            self.target_hurt = max(0, self.target_hurt - 1)
            if self.target_health > 0:
                self.target = tuple(p + o for p, o in zip(
                    script_position(self.scenario, self.elapsed_tick), self.target_offset))
            self.target_velocity = tuple(n - o for n, o in zip(self.target, old_target))
            if self.scenario == "robot_knockback" and self.elapsed_tick == 25:
                self.apply_damage(2.)
                self.robot_hits_taken += 1
                self.damage_events.append(DamageEventV3(len(self.damage_events) + 1,
                    100 + self.sequence, True, None, "minecraft:mob_attack",
                    True, False, TRACK, True, False, TRACK))
            if self.target_entity_type == "minecraft:zombie":
                zombie_in_attack_range = (
                    self.target_health > 0
                    and _zombie_attack_box_overlaps(
                        self.target, self.state.body_box,
                        self.zombie_parameters.melee_expansion_blocks,
                    )
                )
                if zombie_in_attack_range:
                    self.zombie_attack_range_ticks += 1

        if self._client_tracker is not None:
            self._client_tracker.step_server_tracker(
                self.target, self.target_velocity, self._truth_target_on_ground(),
            )
            client_pos = self._client_tracker.client_pos
            client_lag = math.dist(client_pos, self.target)
        else:
            client_pos = None
            client_lag = None

        _, attack_speed = self._held_weapon_stats()
        self.cooldown = min(1., self.cooldown + attack_speed / 20.)
        self.tick_rows.append({"movement_tick": self.movement_tick,
            "elapsed_tick": self.elapsed_tick, "position": self.state.position,
            "velocity_blocks_per_tick": self.state.velocity_blocks_per_tick,
            "target_position": self.target,
            "target_velocity_blocks_per_tick": self.target_velocity,
            "client_target_position": client_pos,
            "client_position_lag_blocks": client_lag,
            "movement": asdict(movement), "on_ground": self.state.on_ground,
            "sprinting": self.state.sprinting,
            "distance": math.hypot(self.target[0] - self.state.position[0],
                                   self.target[2] - self.state.position[2]),
            "robot_health": self.health, "robot_raw_health": self.robot_raw_health,
            "target_health": self.target_health,
            "cooldown": self.cooldown,
            "zombie_in_attack_range": zombie_in_attack_range})

    def attack_target(self):
        # Hit detection uses server truth (self.target). When client observation tracking
        # is enabled, client aiming may target the lagged client entity box while the server
        # verifies reach (<= 3.0 blocks to server box) and unobstructed line of sight.
        server_ray = self.ray_target(position=self.target)
        ray = server_ray
        if self._client_tracker is not None and server_ray is None:
            client_ray = self.ray_target(position=self._observed_target_position())
            if client_ray is not None:
                center_h = (1. if self.target_entity_type == "minecraft:zombie"
                            else self.target_size[1] * .5)
                server_center = (self.target[0], self.target[1] + center_h, self.target[2])
                if (self._server_box_distance_from_eye() <= 3.0
                        and self._zombie_unobstructed(self._eye(), server_center)):
                    ray = (server_center, self._server_box_distance_from_eye())
        before = self.target
        distance = math.hypot(before[0] - self.state.position[0], before[2] - self.state.position[2])
        held_item = self._held_item_id()
        base_damage, _ = self._held_weapon_stats()
        outcome = "miss"
        damage = 0.
        raw_damage = 0.
        visible_for_hit = (
            self.target_visible(position=self.target)
            if self._client_tracker is None else
            (self.target_visible(position=self.target) or self.target_visible(position=self._observed_target_position()))
        )
        if self.state.on_ground and visible_for_hit and ray is not None and self.target_health > 0:
            outcome = "invulnerable" if self.target_hurt > 0 else "hit"
            if outcome == "hit":
                self.slow_after_sprint_hit()
                raw_damage = base_damage * (.2 + .8 * self.cooldown ** 2)
                mitigated = armor_reduced_damage(raw_damage, self.target_armor)
                damage = min(self.target_health, mitigated)
                self.target_health = max(0., self.target_health - damage)
                self.target_hurt = 10
                if self._zombie is not None:
                    self._zombie.health = self.target_health
                    self._zombie.hurt = 10
                    self._zombie.immunity = 10
                    knock_back_zombie(self._zombie, self.state.position, self.zombie_parameters)
                    if self._client_tracker is not None:
                        self._client_tracker.mark_velocity_dirty()
                elif self._cow is not None:
                    self._cow.health = self.target_health
                    hurt_cow(self._cow, self.state.position, self.movement_tick + 1)
                    if self._client_tracker is not None:
                        self._client_tracker.mark_velocity_dirty()
                else:
                    dx, dz = before[0] - self.state.position[0], before[2] - self.state.position[2]
                    length = math.hypot(dx, dz)
                    if length > 0:
                        offset = (.4 * dx / length, 0., .4 * dz / length)
                        self.target_offset = tuple(o + d for o, d in zip(self.target_offset, offset))
                        self.target = tuple(p + d for p, d in zip(self.target, offset))
                if self.target_damage_event_source == "self":
                    self.damage_events.append(DamageEventV3(len(self.damage_events) + 1,
                        100 + self.sequence, False, TRACK, "minecraft:player_attack",
                        True, True, None, True, True, None))
        row = {"movement_tick": self.movement_tick + 1, "elapsed_tick": self.elapsed_tick + 1,
            "world_tick": 100 + self.sequence, "outcome": outcome,
            "held_item": held_item,
            "cooldown": self.cooldown, "damage": damage, "raw_damage": raw_damage,
            "target_health": self.target_health, "position": self.state.position,
            "target_before": before, "target_after": self.target,
            "distance_before": distance,
            "distance_after": math.hypot(self.target[0] - self.state.position[0], self.target[2] - self.state.position[2]),
            "ray_distance": None if ray is None else ray[1]}
        self.cooldown = 0.
        self.attack_rows.append(row)
        if outcome == "hit":
            self.hit_rows.append(dict(row))
        return row

    def apply_attack(self, action):
        row = self.attack_target()
        row["request_sequence_id"] = action.request_sequence_id
        if row["outcome"] == "miss":
            return dict(status="operation_rejected", reason="entity_target_mismatch")
        return dict(status="pending_confirmation", reason="entity_attack_dispatched")

    def step(self, action, deadline, *, observation_request=None):
        if observation_request is not None:
            self.profile = observation_request.field_profile
        operation = action.operation
        if self.hotbar is not None and type(operation) is SelectHotbarV1:
            self.select_hotbar_slot(operation.slot)
            result = super().step(action, deadline, observation_request=observation_request)
            return replace(result, receipt=replace(
                result.receipt, status="pending_confirmation", reason="selected_locally",
            ))
        if self.hotbar is not None and type(operation) is InteractBlockV1:
            block_hit = PlacementCalculatorBackend._target(self)
            support = (operation.block_x, operation.block_y, operation.block_z)
            placed = False
            if block_hit is not None and block_hit[1:3] == (support, operation.face):
                delta = {"east": (1, 0, 0), "west": (-1, 0, 0), "north": (0, 0, -1),
                         "south": (0, 0, 1), "up": (0, 1, 0), "down": (0, -1, 0)}[operation.face]
                cell = tuple(support[i] + delta[i] for i in range(3))
                held = self.hotbar[self.selected_hotbar_slot]
                box = self.state.body_box
                intersects_body = (
                    box.min_x < cell[0] + 1.0 and box.max_x > cell[0]
                    and box.min_y < cell[1] + 1.0 and box.max_y > cell[1]
                    and box.min_z < cell[2] + 1.0 and box.max_z > cell[2]
                )
                if (not held.empty and held.item_id is not None
                        and cell not in self.scene.solids and not intersects_body):
                    self.scene = Scene({**self.scene.solids, cell: held.item_id}, self.scene.volume)
                    self._build_truth()
                    remaining = held.count - 1
                    self.hotbar[self.selected_hotbar_slot] = (
                        ItemStackV2(False, held.item_id, remaining, 0, 0, False, None)
                        if remaining > 0 else _EMPTY_STACK
                    )
                    self.placements.append(cell)
                    placed = True
            result = super().step(action, deadline, observation_request=observation_request)
            if placed:
                result = replace(result, receipt=replace(
                    result.receipt, status="pending_confirmation", reason="block_use_dispatched",
                ))
            return result
        return super().step(action, deadline, observation_request=observation_request)

    def _step_response(self, action, observation_request, sample_state, **kwargs):
        # ClientBehaviorExecutor rejects an expired request with this protocol
        # identifier. The shared simulator stores its human exception text;
        # translate only this observed deadline case at the fixture boundary.
        rejected = self._timing_rejections.get(action.request_sequence_id)
        if (rejected == "client rejected stale observation or expired request"
                and self.clock[0] >= action.deadline_monotonic_ns):
            self._timing_rejections[action.request_sequence_id] = "deadline_exceeded"
        kwargs.update(self.operation_replies.get(action.request_sequence_id, {}))
        return super()._step_response(action, observation_request, sample_state, **kwargs)


def build_case(name, *, target_damage_event_source="self", terrain_change: str = "off"):
    scenario_definition(name)
    clock = [100_000_000]
    perturbations = Perturbations(knockbacks={26: (0., -1., .4)}) if name == "robot_knockback" else Perturbations()
    perturbations.report_hurt_animation = True
    hotbar = _scenario_hotbar(name)
    start = _scenario_start(name)
    backend = MeleeGaugeBackend(clock, gauge_scene(name), start, scenario=name,
                               perturbations=perturbations, action_timing_v3=True,
                               target_damage_event_source=target_damage_event_source,
                               hotbar=hotbar, selected_hotbar_slot=0)
    trace = _RecordingTrace()
    # One isolated Runtime per scenario: fix the otherwise random namespace,
    # preserving the registry's real generation and ownership checks.
    with patch("mc2p.runtime.intent_sources.uuid4", return_value=UUID(int=260)):
        runtime = PlayerRuntimeV1(backend, trace, lambda: clock[0])
        if not runtime.reset(ResetRequestV0("reset-gauge-"+name, backend.episode,
            "test", 1, 10_000_000_000)).succeeded:
            raise AssertionError("melee gauge reset failed")
    seed_memory(runtime, backend.scene)
    profiles = NavigationSessionProfiles.load(CONFIG)
    session = NavigationSession("melee-gauge-"+name, profiles,
        planner_worker=InlinePlannerWorker(), motion_worker=InlineMotionWorker(),
        observation_adapter=runtime.navigation_observation_adapter, clock_ns=lambda: clock[0])
    inbox = session._motion_result_inbox
    original = inbox.drain_once
    def drain(worker, sequence):
        inbox.attach_worker(worker)
        if not inbox.wait_for_receiver(timeout=10.):
            raise AssertionError("melee gauge motion inbox did not deliver")
        return original(worker, sequence)
    inbox.drain_once = drain
    overrides = {} if terrain_change == "off" else {"terrain_change": terrain_change}
    selection = select_interaction(
        InteractionRequest(
            task=InteractionTask.ATTACK, target_track_id=TRACK,
            target_entity_type=backend.target_entity_type,
            task_id="gauge-task", goal_id="gauge-goal",
            overrides=overrides,
        ),
        InteractionDependencies(runtime=runtime, navigation_session=session,
                                profiles=profiles, clock_ns=lambda: clock[0],
                                search_worker=DeterministicExplorationSearchWorker()),
    )
    if isinstance(selection, CapabilityUnavailable):
        raise RuntimeError("melee gauge interaction unavailable: " + selection.reason)
    driver = selection.skill
    # Start is part of the measured behavior; run_scenario invokes it after
    # installing timing instrumentation and exception capture.
    return MeleeSyncCase(clock, backend, runtime, session, driver, trace)


def _jsonable(value):
    if is_dataclass(value):
        return {name: _jsonable(member) for name, member in trace_dataclass_items(value)}
    if isinstance(value, Enum):
        return value.value
    if isinstance(value, dict):
        return {str(k): _jsonable(v) for k, v in value.items()}
    if isinstance(value, (tuple, list)):
        return [_jsonable(v) for v in value]
    if isinstance(value, (set, frozenset)):
        return [_jsonable(v) for v in sorted(value, key=repr)]
    return value


def _frame(case):
    fact = case.driver._fact
    reach = getattr(case.driver, "reach", None)
    strike = case.driver.strike_driver
    distance_state = None if reach is None else reach.diagnostics()
    return {"elapsed_tick": case.backend.elapsed_tick,
        "clock_ns": case.clock[0], "observation_sequence": case.runtime.observation.sequence_id,
        "position": case.backend.state.position,
        "velocity_blocks_per_tick": case.backend.state.velocity_blocks_per_tick,
        "on_ground": case.backend.state.on_ground,
        "target": case.backend.target,
        "report": asdict(case.driver.report),
        "engagement_source": None if fact is None else fact.source.value,
        "target_fact": None if fact is None else asdict(fact),
        "reach": distance_state,
        "strike": None if strike is None else asdict(strike.report),
        "input": None if not case.backend.tick_rows else case.backend.tick_rows[-1]["movement"],
        "visible": case.backend.target_visible(),
        "runtime_state": case.runtime.state.value,
        "ordered_source_stats": case.runtime.ordered_source_stats,
        "body_owned": case.driver.navigation_session.has_owned_body_control}


def _source_evidence(case):
    gaze = getattr(case.driver, "gaze", None)
    return {"ordered_source_stats": case.runtime.ordered_source_stats,
        "navigation_has_owned_body_control": case.driver.navigation_session.has_owned_body_control,
        "approach_source": None if case.driver.approach_driver is None else
            (None if case.driver.approach_driver.source is None else case.driver.approach_driver.source.source_id),
        "strike_source": None if case.driver.strike_driver is None else case.driver.strike_driver.control_source_id,
        "recovery_source": None if case.driver.recovery_driver is None else
            (None if case.driver.recovery_driver.source is None else case.driver.recovery_driver.source.source_id),
        "gaze_source": None if gaze is None or gaze.source is None else gaze.source.source_id}


def _exception_context(case):
    return {"elapsed_tick": case.backend.elapsed_tick,
        "movement_tick": case.backend.movement_tick,
        "clock_ns": case.clock[0], "runtime_state": case.runtime.state.value,
        "source_evidence": _source_evidence(case)}


def _runtime_exception(case, records):
    for kind, payload in records:
        if kind == "step_failure" and payload.get("report") is not None:
            failure = payload["report"].failure
            if failure is not None:
                return {"type": "RuntimeStepException", "message": failure.message,
                    "traceback": None,
                    "cause_type": json.loads(failure.detail_json).get("exception_type"),
                    "failure": asdict(failure), **_exception_context(case)}
    return None


def run_scenario(name, *, measure=False, terrain_change: str = "off"):
    case = build_case(name, terrain_change=terrain_change)
    frames, timings = [], []
    navigation_submissions = []
    exception = None
    started = case.clock[0]
    runtime_cost = [0]
    depth = [0]
    runtime_exception = [None]
    gc_events = []
    def record_gc(phase, info):
        if info["generation"] == 2:
            gc_events.append({"phase": phase, "perf_counter_ns": time.perf_counter_ns(),
                              **info})
    if measure:
        gc.callbacks.append(record_gc)
    for method in ("step", "control_frame"):
        original = getattr(case.runtime, method)
        def wrapped(*args, _original=original, _method=method, **kwargs):
            outermost = depth[0] == 0
            navigation_sample = None
            if outermost and _method == "control_frame":
                reach = getattr(case.driver, 'reach', None)
                if reach is not None:
                    navigation = reach.navigation
                    active = (navigation.source is not None and navigation.state.value == 'running'
                              and case.driver.recovery_driver is None
                              and case.driver._pending_terminal is None)
                    proposals = kwargs.get('proposals', ())
                    source_id = None if navigation.source is None else navigation.source.source_id
                    submitted = any(intent.source.source_id == source_id
                                    for proposal in proposals for intent in proposal.intents)
                    prepared = reach._prepared
                    if prepared is not None:
                        submitted = submitted or any(expected is actual
                            for expected in prepared.proposals for actual in proposals)
                    navigation_sample = dict(active=active, submitted=submitted,
                        omitted=active and not submitted, source_id=source_id)
            depth[0] += 1
            before = time.perf_counter_ns() if measure else 0
            trace_start = len(case.trace.records)
            try:
                return _original(*args, **kwargs)
            finally:
                if navigation_sample is not None:
                    navigation_submissions.append(dict(elapsed_tick=case.backend.elapsed_tick,
                                                       **navigation_sample))
                depth[0] -= 1
                if outermost:
                    if runtime_exception[0] is None:
                        runtime_exception[0] = _runtime_exception(
                            case, case.trace.records[trace_start:])
                    if measure:
                        runtime_cost[0] += time.perf_counter_ns()-before
        setattr(case.runtime, method, wrapped)
    try:
        case.driver.start(CombatTargetV1("gauge-task", "gauge-goal", 1,
            case.backend.episode, TRACK), case.clock[0])
        frames.append(_frame(case))
        for _ in range(2400):
            if case.driver.report.terminal:
                break
            if case.clock[0] > started + TASK_LIMIT_NS + 2_000_000_000:
                break
            before = time.perf_counter_ns() if measure else 0
            runtime_cost[0] = 0
            old_sequence = case.runtime.observation.sequence_id
            try:
                case.driver.tick(BehaviorProfileV0(), min(
                    started + TASK_LIMIT_NS, case.clock[0] + 3_000_000_000))
            finally:
                if measure:
                    gross = time.perf_counter_ns()-before
                    timings.append({"elapsed_tick": case.backend.elapsed_tick,
                        "started_ns": before, "finished_ns": before + gross,
                        "driver_tick_ns": gross, "runtime_advancement_ns": runtime_cost[0],
                        "driver_preparation_and_bookkeeping_ns": max(0, gross-runtime_cost[0])})
            frames.append(_frame(case))
            if runtime_exception[0] is not None:
                break
            if not case.driver.report.terminal and case.runtime.observation.sequence_id == old_sequence:
                # The real game continues while a parent-only state transition
                # happens. Preserve the current input lease through the sampler.
                case.backend.free_tick()
    except Exception as exc:
        exception = {"type": type(exc).__name__, "message": str(exc),
                     "traceback": traceback.format_exc(), **_exception_context(case)}
        if runtime_exception[0] is not None:
            exception["runtime_failure"] = runtime_exception[0]
        frames.append(_frame(case))
    try:
        report = asdict(case.driver.report)
        if exception is None:
            exception = runtime_exception[0]
        sources = case.runtime.ordered_source_stats
        evidence = _source_evidence(case)
        released = (sources["active_sources"] == 0 and sources["active_intents"] == 0
                    and not evidence["navigation_has_owned_body_control"])
        summary = {"scenario": name, "report": report,
            "target_entity_type": case.backend.target_entity_type,
            "state": "failed" if exception is not None else report["state"],
            "reason": "driver_exception" if exception is not None else report["reason"],
            "terminal": report["terminal"], "within_deadline": case.clock[0] <= started+TASK_LIMIT_NS,
            "sources_released": released, "source_evidence": evidence,
            "robot_damage": case.backend.damage_taken,
            "robot_hits_taken": case.backend.robot_hits_taken,
            "robot_died": case.backend.robot_died,
            "robot_raw_health": case.backend.robot_raw_health,
            "hotbar_switches": case.backend.hotbar_switches,
            "zombie_attack_box_overlap_ticks": (
                case.backend.zombie_attack_range_ticks
                if case.backend.target_entity_type == "minecraft:zombie" else None
            ),
            "target_health": case.backend.target_health,
            "elapsed_tick": case.backend.elapsed_tick,
            "elapsed_ns": case.clock[0]-started,
            "task_deadline_ns": TASK_LIMIT_NS}
        summary["kill_tick"] = next((r["elapsed_tick"] for r in case.backend.hit_rows
                                     if r["target_health"] <= 0), None)
        reach = getattr(case.driver, "reach", None)
        confirmed_placements = 0 if reach is None else reach.confirmed_placements
        confirmed_minings = 0 if reach is None else reach.confirmed_minings
        summary["placements"] = len(case.backend.placements)
        summary["confirmed_placements"] = confirmed_placements
        summary["confirmed_minings"] = confirmed_minings
        summary["terrain_change"] = terrain_change
        summary["passed"] = (exception is None and report["terminal"]
            and report["reason"] == "target_dead" and summary["within_deadline"] and released)
        # Reconstruct proposed attack identities from real registered-envelope
        # events, then count only their explicit arbiter suppressions.
        proposed_attacks = set()
        arbitration_rejections = []
        for kind, payload in case.trace.records:
            if kind == "ordered_intent":
                envelope = payload.get("envelope")
                if envelope is not None and isinstance(envelope.intent.operation, AttackEntityV1):
                    proposed_attacks.add(envelope.intent.intent_id)
            if kind == "step" and payload.get("decision") is not None:
                decision = payload["decision"]
                for identity, reason in decision.suppressed_intents:
                    if identity in proposed_attacks:
                        arbitration_rejections.append({"intent_id": identity,
                            "reason": reason, "request_sequence_id": decision.action.request_sequence_id})
        result = {"definition": scenario_definition(name), "summary": summary,
            "attack_timing": "before_movement",
            "sprint_hit_slowdowns": case.backend.sprint_hit_slowdowns,
            "navigation_submissions": navigation_submissions,
            "frames": frames, "ticks": case.backend.tick_rows,
            "attacks": case.backend.attack_rows, "hits": case.backend.hit_rows,
            "trace_records": case.trace.records, "timings_ns": timings,
            "gc_events": gc_events,
            "attack_arbitration_rejections": arbitration_rejections,
            "exception": exception,
            "timing_definition": "driver.tick wall time minus outermost Runtime.step/control_frame wall time; includes parent decisions, bookkeeping, inline worker work and synchronization; excludes Runtime arbitration and backend advancement; pure proposal-only timing is not available"}
        return _jsonable(result)
    finally:
        if measure:
            gc.callbacks.remove(record_gc)
        case.close()
