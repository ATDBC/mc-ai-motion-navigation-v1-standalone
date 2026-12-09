"""Local two-player Fabric session for interactive follow and moving melee."""
from __future__ import annotations

import argparse
from concurrent.futures import ThreadPoolExecutor
from contextlib import ExitStack, contextmanager
from dataclasses import dataclass, replace
from datetime import datetime, timezone
import json
import math
import os
from pathlib import Path
import secrets
import socket
import subprocess
import sys
from threading import Event
import time
import traceback

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import psutil

from mc2p.backends.deployment_transport import ClientProcessIdentity, DeploymentTransport
from mc2p.backends.fabric_behavior import FabricBehaviorBackendV1
from mc2p.contracts.action import ActionPriorityV0
from mc2p.contracts.action_v1 import ActionIntentV1, LookV1
from mc2p.contracts.behavior import BehaviorProfileV0
from mc2p.contracts.intent_source import ControlFrameProposalV1, OrderedIntentV1, ordered_intent_id
from mc2p.contracts.observation import FieldStatusV0
from mc2p.contracts.observation_request_v3 import ObservationRequestV3
from mc2p.contracts.reset import ResetRequestV0
from mc2p.motion_nav.exploration_search import ExplorationSearchWorker
from mc2p.motion_nav.navigation_session import NavigationSession, NavigationSessionProfiles
from mc2p.motion_nav.terrain_change_planner import ENTITY_TERRAIN_CHANGE_MODES
from mc2p.runtime.gc_policy import GcFreezePolicy
from mc2p.runtime.player_runtime_v1 import PlayerRuntimeV1, RuntimeStateV1
from mc2p.runtime.trace import NullTraceWriterV0
from mc2p.skills.fixed_melee import CombatTargetV1
from mc2p.skills.interaction_selection import (
    CapabilityUnavailable, InteractionDependencies, InteractionRequest, InteractionTask, select_interaction,
)
from mc2p.skills.known_world_follow_driver import (
    FOLLOW_STAND_DISTANCE_BLOCKS, KnownWorldFollowDriver, KnownWorldFollowState,
    KnownWorldFollowStatus,
)
from mc2p.skills.navigation_session_driver import RuntimeNavigationDriver
from scripts.build_fabric_c1_fixture import inspect_server_launch
from scripts.demo_control_launch import prepare_human_launch
from scripts.demo_control_protocol import DemoCommandV1, SCENES
from scripts.demo_control_server import DemoControlServer
from scripts.entity_task_recorder import EntityTaskRecorder
from scripts.fabric_deployment_launch import ROOT, inspect_launch
from scripts.fabric_deployment_sandbox import (
    FIXTURE_ENTITY_TRUTH_FILENAME, JAVA, client_environment, fixture_truth_jvm_args,
    prepare_server, prepare_server_aggro, write_argument_file,
)
from scripts.follow_fixture_world import offline_uuid
from scripts.follow_scenarios import follow_task
from scripts.probe_fabric_deployment_observation import (
    PROXY_ARGS, _connection_proof, _live, _stop, validate_connection_evidence,
)
from scripts.visual_windows import close_owned_windows, owned_windows


LEADER = "MC2PLeader"
FOLLOWER = "MC2PFollower"
ZOMBIE = "minecraft:zombie"
CREEPER = "minecraft:creeper"
SKELETON = "minecraft:skeleton"
SCENE_BOUNDS = (-24, 24, 98, 108, -12, 36)
CLEAR_MOBS = ("kill @e[type=!minecraft:player]", "kill @e[type=minecraft:item]")
WORLD_RULES = (
    "time set noon", "weather clear", "gamerule doDaylightCycle false",
    "gamerule doWeatherCycle false", "gamerule doMobSpawning false", "difficulty normal",
)
SCENE_HELP = ("/bot scene <name> | /bot restart | /bot follow start | "
              "/bot melee zombie | /bot fight list | /bot status | /bot demo stop")
FIGHT_SCENARIOS = {
    "zombies_corner": ("melee_pair_corner", "Watch the robot handle two zombies around a corner."),
    "zombies_front": ("melee_pair_front", "Watch the robot make space against two approaching zombies."),
    "creeper": ("melee_creeper_open", "Watch the robot hit once and back out of blast range."),
    "creeper_lit": ("melee_creeper_late", "A creeper starts close behind the robot and can ignite quickly."),
    "skeleton": ("melee_skeleton_open", "Watch the robot close the distance under fire."),
    "skeleton_shield": ("melee_skeleton_shield", "Watch the robot raise its shield before the skeleton fires."),
    "skeleton_wall": ("melee_skeleton_cover_between", "Watch the robot use the wall as cover on approach."),
    "skeleton_stuck": ("melee_skeleton_cover_stationary", "The skeleton holds its position behind the wall."),
    "mixed": ("mix_zsc", "Watch how the robot handles a zombie, a skeleton, and a creeper."),
    "low_health_retreat": ("strategy_low_health_mixed", "Watch the 8-HP robot retreat from four zombies and a skeleton."),
    "bow_pillar": ("ranged_pillar_with_bow", "Watch the robot use a bow against the zombie on the pillar."),
    "bow_cow": ("ranged_cow_with_bow", "Watch the robot shoot at a fleeing cow across uneven ground."),
    "bow_leader_line": ("ranged_pillar_with_bow", "Walk into the line of fire to see whether the robot holds its shot."),
}
OBSERVE = ObservationRequestV3("navigation_v1")
ROBOT_FALL_Y = 96.0
MAX_ROBOT_RESTARTS = 5
NS = 1_000_000_000


@dataclass(frozen=True)
class Pose:
    x: float
    y: float
    z: float
    yaw: float
    pitch: float = 0

    def teleport(self, player):
        return f"tp {player} {self.x} {self.y} {self.z} {self.yaw} {self.pitch}"


RESET_STAGE_POSE = Pose(0.5, 146, 0.5, 0)
# D173 duels drift about 12 blocks along +z over 8 sword hits; the 25x25 floor let the
# zombie fall off (12-02). Duel scenes get a wider, longer floor; spawns stay the same.
DUEL_FLOOR = ("fill -24 99 -12 24 99 36 minecraft:grass_block",)
# D174 corner scene (centered on DUEL_FLOOR): two 3-high stone walls forming an L corner
# along z=9 (x=-3..9) and x=-3 (z=9..21), leaving 2 open blocks behind the robot at
# (0.5, 100, 12.5) and >=15 blocks of open DUEL_FLOOR clearance in every direction.
ZOMBIE_PAIR_CORNER_WALL_COMMANDS = (
    "fill -3 100 9 9 102 9 minecraft:stone",
    "fill -3 100 9 -3 102 21 minecraft:stone",
)
# Continuous AABBs (min_x, min_y, min_z, max_x, max_y, max_z) matching the fill blocks above.
ZOMBIE_PAIR_CORNER_WALLS = (
    (-3.0, 100.0, 9.0, 10.0, 103.0, 10.0),
    (-3.0, 100.0, 9.0, -2.0, 103.0, 22.0),
)


def _tree(x: int, y: int, z: int) -> tuple[str, ...]:
    """A fixed oak (5-high trunk, persistent leaves from 3 blocks up) standing on surface y."""
    leaves = "minecraft:oak_leaves[persistent=true]"
    return (f"fill {x - 2} {y + 3} {z - 2} {x + 2} {y + 4} {z + 2} {leaves}",
            f"fill {x - 1} {y + 5} {z - 1} {x + 1} {y + 5} {z + 1} {leaves}",
            f"setblock {x} {y + 6} {z} {leaves}",
            f"fill {x} {y} {z} {x} {y + 4} {z} minecraft:oak_log")


# D173 cows on uneven ground (user 12-03: not too small; height differences and trees).
# 49x49 fenced pasture on the duel floor: a three-tier hill (1-block tiers), a 2-high rock
# outcrop with a 1-high ramp on its +z side, a 1-deep ditch, a 1-high terrace along the
# far edge, and oaks (a grove on the west side).
MEADOW = (
    *DUEL_FLOOR,
    "fill -24 100 26 24 100 36 minecraft:grass_block",
    "fill 4 100 10 16 100 22 minecraft:grass_block",
    "fill 7 101 13 13 101 19 minecraft:grass_block",
    "fill 9 102 15 11 102 17 minecraft:grass_block",
    "fill -16 100 8 -8 101 14 minecraft:stone",
    "fill -16 100 15 -8 100 16 minecraft:stone",
    "fill -6 98 18 -2 98 22 minecraft:dirt",
    "fill -6 99 18 -2 99 22 minecraft:air",
    *_tree(-20, 100, 16), *_tree(-22, 100, 23), *_tree(-21, 100, 11),
    *_tree(-21, 101, 29), *_tree(-15, 101, 31), *_tree(-12, 100, 23), *_tree(-19, 101, 34),
    *_tree(-6, 100, 4), *_tree(8, 100, 2), *_tree(20, 100, 2), *_tree(18, 101, 28),
    *_tree(2, 101, 31), *_tree(-17, 100, 20),
    "fill -24 100 -12 24 100 -12 minecraft:oak_fence", "fill -24 100 -11 -24 100 25 minecraft:oak_fence",
    "fill 24 100 -11 24 100 25 minecraft:oak_fence",
    "fill -24 101 26 -24 101 36 minecraft:oak_fence", "fill 24 101 26 24 101 36 minecraft:oak_fence",
    "fill -23 101 36 23 101 36 minecraft:oak_fence",
)


@dataclass(frozen=True)
class Scene:
    robot: Pose
    leader: Pose
    zombie: tuple[float, float, float]
    blocks: tuple[str, ...] = ()
    leader_mode: str = "survival"
    robot_items: tuple[str, ...] = ()
    zombie_fixed: bool = False
    # D173 duel fixtures: extra zombie health, the melee weapon, robot effects.
    zombie_health: float | None = None
    melee_weapon: str = "minecraft:stone_sword"
    robot_effects: tuple[str, ...] = ()
    # D173 cow scenes: the melee target species (default zombie).
    target_type: str = ZOMBIE
    # D174 multi-zombie fixtures: optional extra spawns, gearless adult zombies, night time.
    zombies: tuple[tuple[float, float, float], ...] = ()
    zombie_gear: bool = True
    world_time: str | None = None
    mob_griefing: bool | None = None
    melee_extras: tuple[str, ...] = ()
    rear_creeper: str | None = None
    target_nbt: str = ""
    melee_offhand: str | None = None
    # Vanilla skeletons need sight to acquire a target; the simulator spawns them already aggroed.
    # A 1-HP hit from the robot starts RevengeGoal, which ignores sight (T420 cover scenes).
    provoke_target: bool = False
    stationary_shooter: bool = False
    ranged_ammo: int | None = None
    ranged_leader_crossing: bool = False
    target_knockback_resistance: float | None = None

    def reset_commands(self):
        rules = (
            tuple(f"time set {self.world_time}" if command == "time set noon" else command
                  for command in WORLD_RULES)
            if self.world_time is not None else WORLD_RULES
        )
        return (
            *CLEAR_MOBS,
            # D173: duel scenes extend the floor; clear the whole extension for every scene.
            "fill -24 98 -12 24 108 36 minecraft:air",
            "fill -12 99 -12 12 99 12 minecraft:grass_block",
            *self.blocks,
            *rules,
            *((f"gamerule mobGriefing {str(bool(self.mob_griefing)).lower()}",)
              if self.mob_griefing is not None or self.target_type == CREEPER else ()),
            f"gamemode survival {FOLLOWER}", f"gamemode {self.leader_mode} {LEADER}",
            f"clear {FOLLOWER}", f"clear {LEADER}",
            *(f"give {FOLLOWER} {item}" for item in self.robot_items),
            f"effect clear {FOLLOWER}", f"effect clear {LEADER}",
            heal(FOLLOWER), heal(LEADER),
            *(f"effect give {FOLLOWER} {effect}" for effect in self.robot_effects),
            self.robot.teleport(FOLLOWER), self.leader.teleport(LEADER),
        )

    def zombie_spawns(self):
        return self.zombies if self.zombies else (self.zombie,)

    def _summon_one(self, position):
        x, y, z = position
        fixed = "NoAI:1b," if self.zombie_fixed else ""
        if self.target_type != ZOMBIE:
            return (f"summon {self.target_type} {x} {y} {z} "
                    + '{' + fixed + 'PersistenceRequired:1b' + self.target_nbt + '}')
        if not self.zombie_gear:
            return (f"summon {ZOMBIE} {x} {y} {z} "
                    '{' + fixed + 'PersistenceRequired:1b,IsBaby:0b,ArmorItems:[{},{},{},{}],HandItems:[{},{}]}')
        return (f"summon {ZOMBIE} {x} {y} {z} "
                '{' + fixed + 'PersistenceRequired:1b,ArmorItems:[{},{},{},'
                '{id:"minecraft:leather_helmet",count:1,components:{"minecraft:unbreakable":{}}}]}')

    def summon_zombie(self):
        return self._summon_one(self.zombie)

    def summon_zombies(self):
        return tuple(self._summon_one(position) for position in self.zombie_spawns())

    def melee_equipment_commands(self):
        if self.ranged_ammo is not None:
            return (
                f"item replace entity {FOLLOWER} hotbar.0 with {self.melee_weapon}",
                *((f"item replace entity {FOLLOWER} hotbar.1 with minecraft:bow",
                   f"item replace entity {FOLLOWER} inventory.0 with minecraft:arrow {self.ranged_ammo}")
                  if self.ranged_ammo else ()),
            )
        main_hand = f"item replace entity {FOLLOWER} weapon.mainhand with {self.melee_weapon}"
        if self.melee_offhand is None:
            return (main_hand,)
        return (main_hand, f"item replace entity {FOLLOWER} weapon.offhand with {self.melee_offhand}")

    def zombie_setup(self):
        if self.stationary_shooter:
            target = f"@e[type={self.target_type},limit=1]"
            return (
                f"attribute {target} minecraft:generic.movement_speed base set 0",
                *((f"attribute {target} minecraft:generic.knockback_resistance base set "
                   f"{self.target_knockback_resistance:g}",)
                  if self.target_knockback_resistance is not None else ()),
            )
        if self.zombie_health is None:
            return ()
        if len(self.zombie_spawns()) == 1:
            zombie = f"@e[type={self.target_type},limit=1]"
            return (f"attribute {zombie} minecraft:generic.max_health base set {self.zombie_health:g}",
                    f"data merge entity {zombie} {{Health:{self.zombie_health:g}f}}")
        selector = f"@e[type={self.target_type}]"
        return (
            f"execute as {selector} run attribute @s minecraft:generic.max_health base set {self.zombie_health:g}",
            f"execute as {selector} run data merge entity @s {{Health:{self.zombie_health:g}f}}",
        )


SCENE_LAYOUTS = {
    "flat": Scene(Pose(0.5, 100, 0.5, 0), Pose(0.5, 100, 5.5, 180), (0.5, 100, 6.5)),
    "corner": Scene(Pose(0.5, 100, 0.5, 0), Pose(5.5, 100, 5.5, 180), (5.5, 100, 5.5), (
        "fill 2 100 2 2 103 8 minecraft:stone",
        "fill 2 100 2 8 103 2 minecraft:stone",
    )),
    "stairs": Scene(Pose(-0.5, 100, 5.5, -90), Pose(-0.5, 104, 6.5, 180), (4.5, 100, 0.5), (
        *(f"fill 4 100 {z} 6 {99 + z} {z} minecraft:stone" for z in range(1, 5)),
        "fill -2 103 4 6 103 10 minecraft:stone",
    )),
    "ledge": Scene(Pose(0.5, 100, 0.5, 0), Pose(5.5, 100, 3.5, 90), (0.5, 100, 6.5), (
        "fill -12 98 -12 12 98 -1 minecraft:grass_block replace",
        "fill -12 99 -12 12 99 -1 minecraft:air replace",
    )),
    # D172 terrain scenes: two 3-high stone plateaus with a 4-wide gap at z=2..5
    # across the whole scene (no way around); a 3-high platform without stairs;
    # a sealed 1-thick stone box with the leader inside.
    "gap": Scene(Pose(0.5, 103, -2.5, 0), Pose(0.5, 103, 8.5, 180), (0.5, 103, 8.5), (
        "fill -12 100 -12 12 102 1 minecraft:stone",
        "fill -12 100 6 12 102 12 minecraft:stone",
    ), robot_items=("minecraft:cobblestone 64",)),
    "bridge": Scene(Pose(0.5, 103, -8.5, 0), Pose(0.5, 103, 8.5, 180), (0.5, 103, 8.5), (
        "fill -12 100 -12 12 102 1 minecraft:stone",
        "fill -12 100 6 12 102 12 minecraft:stone",
        "fill 0 102 2 0 102 5 minecraft:stone",
    ), robot_items=("minecraft:cobblestone 64",)),
    "plateau": Scene(Pose(0.5, 100, 0.5, 0), Pose(0.5, 103, 7.5, 180), (0.5, 103, 7.5), (
        "fill -3 100 4 5 102 10 minecraft:stone",
    ), robot_items=("minecraft:cobblestone 64",)),
    "sealed": Scene(Pose(0.5, 100, 0.5, 45), Pose(5.5, 101, 5.5, 180), (5.5, 101, 5.5), (
        "fill 2 100 2 8 103 8 minecraft:stone hollow",
    ), robot_items=("minecraft:iron_pickaxe 1", "minecraft:cobblestone 64")),
    # D172 melee: zombie held (NoAI) on a 3-high stone platform without stairs.
    "zombie_plateau": Scene(Pose(0.5, 100, 0.5, 0), Pose(-8.5, 100, -8.5, 0), (0.5, 103, 6.5), (
        "fill -3 100 4 5 102 10 minecraft:stone",
    ), robot_items=("minecraft:stone_sword 1", "minecraft:cobblestone 64"), zombie_fixed=True),
    # D173 step 0 positive control: a zombie that fights back, 40 health, six
    # blocks away on flat ground; resistance II keeps the robot alive while
    # every hit still shows as a health drop with knockback.
    "zombie_duel": Scene(Pose(0.5, 100, 0.5, 0), Pose(-8.5, 100, -8.5, 0), (0.5, 100, 6.5),
                         DUEL_FLOOR, leader_mode="spectator",
                         zombie_health=40.0, robot_effects=("minecraft:resistance 600 1 true",)),
    "zombie_duel_axe": Scene(Pose(0.5, 100, 0.5, 0), Pose(-8.5, 100, -8.5, 0), (0.5, 100, 6.5),
                             DUEL_FLOOR, leader_mode="spectator", zombie_health=40.0, melee_weapon="minecraft:stone_axe",
                             robot_effects=("minecraft:resistance 600 1 true",)),
    # D173 weapon choice: holding cobblestone (slot 0 after the melee start
    # replaces the placeholder), stone axe in slot 1, stone sword in slot 2.
    "zombie_weapon_choice": Scene(Pose(0.5, 100, 0.5, 0), Pose(-8.5, 100, -8.5, 0), (0.5, 100, 6.5),
                                  DUEL_FLOOR, leader_mode="spectator",
                                  robot_items=("minecraft:dirt 1", "minecraft:stone_axe 1",
                                               "minecraft:stone_sword 1"),
                                  melee_weapon="minecraft:cobblestone",
                                  robot_effects=("minecraft:resistance 600 1 true",)),
    # D173 step 4: cows on open ground and in a 7x7 fence pen (interior x=-2..4,
    # z=2..8), the same geometry as the melee gauge's cow_flee / cow_pen.
    "cow_flat": Scene(Pose(0.5, 100, 0.5, 0), Pose(-8.5, 100, -8.5, 0), (0.5, 100, 6.5),
                      DUEL_FLOOR, leader_mode="spectator", target_type="minecraft:cow"),
    "cow_pen": Scene(Pose(1.5, 100, 3.5, 0), Pose(-8.5, 100, -8.5, 0), (0.5, 100, 6.5), (
        *DUEL_FLOOR,
        "fill -3 100 1 5 100 1 minecraft:oak_fence", "fill -3 100 9 5 100 9 minecraft:oak_fence",
        "fill -3 100 2 -3 100 8 minecraft:oak_fence", "fill 5 100 2 5 100 8 minecraft:oak_fence",
    ), leader_mode="spectator", target_type="minecraft:cow"),
    "cow_meadow": Scene(Pose(0.5, 100, 0.5, 0), Pose(-8.5, 100, -8.5, 0), (0.5, 100, 6.5),
                        MEADOW, leader_mode="spectator", target_type="minecraft:cow"),
    "cow_hill": Scene(Pose(2.5, 100, 5.5, 0), Pose(-8.5, 100, -8.5, 0), (10.5, 103, 16.5),
                      MEADOW, leader_mode="spectator", target_type="minecraft:cow"),
    "cow_grove": Scene(Pose(-10.5, 100, 19.5, 90), Pose(-8.5, 100, -8.5, 0), (-16.5, 100, 19.5),
                       MEADOW, leader_mode="spectator", target_type="minecraft:cow"),
    # Bare hand: 1 damage per hit, so the cow keeps panicking and fleeing for 10 hits.
    "cow_meadow_fist": Scene(Pose(0.5, 100, 0.5, 0), Pose(-8.5, 100, -8.5, 0), (0.5, 100, 6.5),
                             MEADOW, leader_mode="spectator", target_type="minecraft:cow",
                             melee_weapon="minecraft:air"),
    "cow_hill_fist": Scene(Pose(2.5, 100, 5.5, 0), Pose(-8.5, 100, -8.5, 0), (10.5, 103, 16.5),
                           MEADOW, leader_mode="spectator", target_type="minecraft:cow",
                           melee_weapon="minecraft:air"),
    "cow_grove_fist": Scene(Pose(-10.5, 100, 19.5, 90), Pose(-8.5, 100, -8.5, 0), (-16.5, 100, 19.5),
                            MEADOW, leader_mode="spectator", target_type="minecraft:cow",
                            melee_weapon="minecraft:air"),
    # D174 two-zombie fixtures centered on the 49x49 duel floor (x -24..24, z -12..36):
    # robot at (0.5, 100, 12.5) has 24.5 blocks of floor in every direction; spectator leader,
    # stone sword, two adult gearless zombies (night time prevents sunburn without adding armor).
    "zombie_pair_front": Scene(
        Pose(0.5, 100, 12.5, 0), Pose(-8.5, 100, 3.5, 0), (-0.5, 100, 18.5),
        DUEL_FLOOR, leader_mode="spectator",
        zombies=((-0.5, 100, 18.5), (1.5, 100, 18.5)), zombie_gear=False, world_time="midnight",
    ),
    "zombie_pair_flank": Scene(
        Pose(0.5, 100, 12.5, 0), Pose(-8.5, 100, 3.5, 0), (-4.5, 100, 12.5),
        DUEL_FLOOR, leader_mode="spectator",
        zombies=((-4.5, 100, 12.5), (5.5, 100, 12.5)), zombie_gear=False, world_time="midnight",
    ),
    "zombie_pair_staggered": Scene(
        Pose(0.5, 100, 12.5, 0), Pose(-8.5, 100, 3.5, 0), (0.5, 100, 18.5),
        DUEL_FLOOR, leader_mode="spectator",
        zombies=((0.5, 100, 18.5), (0.5, 100, 32.5)), zombie_gear=False, world_time="midnight",
    ),
    "zombie_pair_corner": Scene(
        Pose(0.5, 100, 12.5, -45), Pose(17.5, 100, 12.5, 45), (5.5, 100, 15.5),
        (*DUEL_FLOOR, *ZOMBIE_PAIR_CORNER_WALL_COMMANDS), leader_mode="spectator",
        zombies=((5.5, 100, 15.5), (3.5, 100, 17.5)), zombie_gear=False, world_time="midnight",
    ),
    # D174 stage 2 Fabric counterparts of the sim's hard cases: B starts behind the robot
    # (out of view, known through aggro facts) or closes in from the front-right side.
    "zombie_pair_rear": Scene(
        Pose(0.5, 100, 12.5, 0), Pose(-8.5, 100, 3.5, 0), (0.5, 100, 18.5),
        DUEL_FLOOR, leader_mode="spectator",
        zombies=((0.5, 100, 18.5), (0.5, 100, 7.5)), zombie_gear=False, world_time="midnight",
    ),
    "zombie_pair_side": Scene(
        Pose(0.5, 100, 12.5, 0), Pose(-8.5, 100, 3.5, 0), (0.5, 100, 17.5),
        DUEL_FLOOR, leader_mode="spectator",
        zombies=((0.5, 100, 17.5), (5.5, 100, 15.5)), zombie_gear=False, world_time="midnight",
    ),
    # Edge regression: original front geometry near the north edge (z=-12) of DUEL_FLOOR.
    "zombie_pair_front_edge": Scene(
        Pose(0.5, 100, 0.5, 0), Pose(-8.5, 100, -8.5, 0), (-0.5, 100, 6.5),
        DUEL_FLOOR, leader_mode="spectator",
        zombies=((-0.5, 100, 6.5), (1.5, 100, 6.5)), zombie_gear=False, world_time="midnight",
    ),
    "creeper_open": Scene(
        Pose(0.5, 100, 12.5, 0), Pose(-8.5, 100, 3.5, 0), (0.5, 100, 20.5),
        DUEL_FLOOR, leader_mode="spectator", target_type=CREEPER,
    ),
    "creeper_wall": Scene(
        Pose(0.5, 100, 12.5, 0), Pose(-8.5, 100, 3.5, 0), (0.5, 100, 18.5),
        (*DUEL_FLOOR, "fill -4 100 9 4 102 9 minecraft:stone"),
        leader_mode="spectator", target_type=CREEPER,
    ),
    "creeper_late": Scene(
        Pose(0.5, 100, 12.5, 0), Pose(-8.5, 100, 3.5, 0), (0.5, 100, 10.0),
        DUEL_FLOOR, leader_mode="spectator", target_type=CREEPER,
    ),
    "creeper_griefing": Scene(
        Pose(0.5, 100, 12.5, 0), Pose(-8.5, 100, 3.5, 0), (0.5, 100, 20.5),
        DUEL_FLOOR, leader_mode="spectator", target_type=CREEPER, mob_griefing=True,
    ),
    "corridor": Scene(Pose(0.5, 100, 0.5, -90), Pose(5.5, 105, 3.5, 180, 45), (8.5, 100, 0.5), (
        "fill -1 100 -1 11 104 -1 minecraft:stone",
        "fill -1 100 1 11 104 1 minecraft:stone",
        "fill -1 100 0 -1 104 0 minecraft:stone",
        "fill 11 100 0 11 104 0 minecraft:stone",
        "setblock 5 104 3 minecraft:stone",
    ), leader_mode="creative"),
}

_CREEPER_HOLDING_BOX = "fill -1 131 11 1 134 13 minecraft:stone hollow"
SCENE_LAYOUTS["skeleton_open"] = Scene(
    Pose(0.5, 100, 12.5, 0), Pose(-8.5, 100, 3.5, 0), (0.5, 100, 24.5),
    DUEL_FLOOR, leader_mode="spectator", target_type=SKELETON, mob_griefing=False,
    target_nbt=(',HandItems:[{id:"minecraft:bow",count:1},{}],ArmorItems:[{},{},{},'
                '{id:"minecraft:leather_helmet",count:1,components:{"minecraft:unbreakable":{}}}]'),
)
SCENE_LAYOUTS["skeleton_cover"] = replace(
    SCENE_LAYOUTS["skeleton_open"], blocks=(*DUEL_FLOOR, "fill 3 100 12 3 102 14 minecraft:stone"),
)
SKELETON_COVER_WALLS = {
    "skeleton_cover_between": (-2, 2, 18),
    "skeleton_cover_offline": (4, 8, 18),
    "skeleton_cover_stationary": (-2, 2, 18),
    "skeleton_cover_natural": (-2, 2, 18),
}
for _name, (_left, _right, _z) in SKELETON_COVER_WALLS.items():
    SCENE_LAYOUTS[_name] = replace(
        SCENE_LAYOUTS["skeleton_open"],
        blocks=(*DUEL_FLOOR, f"fill {_left} 100 {_z} {_right} 102 {_z} minecraft:stone"),
        provoke_target=True,
    )
SCENE_LAYOUTS["skeleton_cover_stationary"] = replace(
    SCENE_LAYOUTS["skeleton_cover_stationary"], stationary_shooter=True,
)
SCENE_LAYOUTS["skeleton_cover_natural"] = replace(
    SCENE_LAYOUTS["skeleton_cover_natural"], robot=Pose(4.0, 100, 17.5, 27), provoke_target=False,
)

SCENE_LAYOUTS["skeleton_shield"] = replace(SCENE_LAYOUTS["skeleton_open"], melee_offhand="minecraft:shield")
SCENE_LAYOUTS["creeper_shield_late"] = replace(
    SCENE_LAYOUTS["creeper_late"], melee_offhand="minecraft:shield", target_nbt=",ignited:1b",
)
SCENE_LAYOUTS["zombie_shield"] = replace(
    SCENE_LAYOUTS["zombie_duel"], melee_offhand="minecraft:shield", mob_griefing=False,
)

RANGED_PILLAR = Scene(
    Pose(0.5, 100, 0.5, 0, -28), Pose(-8.5, 100, -8.5, 0), (0.5, 104, 8.5),
    ("fill -1 100 7 1 103 9 minecraft:stone",),
    leader_mode="spectator", zombie_gear=False, world_time="midnight",
    mob_griefing=False, provoke_target=True, stationary_shooter=True,
    # Keep the route contrast intact after a successful shot pushes the target.
    target_knockback_resistance=1.,
)
RANGED_STAIRCASE = (
    "fill -1 100 4 1 100 4 minecraft:stone",
    "fill -1 100 5 1 101 5 minecraft:stone",
    "fill -1 100 6 1 102 6 minecraft:stone",
)
RANGED_LAYOUTS = {
    "ranged_pillar": RANGED_PILLAR,
    "ranged_pillar_route": replace(RANGED_PILLAR, blocks=(*RANGED_PILLAR.blocks, *RANGED_STAIRCASE)),
    "ranged_cow": SCENE_LAYOUTS["cow_meadow"],
    "ranged_leader_crossing": replace(RANGED_PILLAR, ranged_leader_crossing=True),
    "ranged_no_ammo": RANGED_PILLAR,
}
RANGED_CONTROLS = {
    "melee_duel_sword": "zombie_duel",
    "melee_creeper_late": "creeper_late",
    "melee_skeleton_open": "skeleton_open",
}
RANGED_SCENE_LAYOUTS = {
    name + suffix: replace(layout, ranged_ammo=ammo)
    for name, layout in RANGED_LAYOUTS.items()
    for suffix, ammo in (("", 0), ("_with_bow", 1 if name == "ranged_no_ammo" else 16))
}
RANGED_SCENE_LAYOUTS.update({
    name + "_with_bow": replace(SCENE_LAYOUTS[base], ranged_ammo=16)
    for name, base in RANGED_CONTROLS.items()
})


def scene_layout(name):
    if name in RANGED_SCENE_LAYOUTS:
        return RANGED_SCENE_LAYOUTS[name]
    return SCENE_LAYOUTS[name]


_ARM_REAR_CREEPER = "tag @e[type=minecraft:creeper,tag=mc2p_d176_rear,limit=1] add mc2p_d176_armed"
for _name, _mode in (("creeper_pair_behind", "behind"), ("creeper_silent_arrival", "silent"),
                     ("creeper_behind_approach", "approach")):
    SCENE_LAYOUTS[_name] = replace(
        SCENE_LAYOUTS["creeper_open"], rear_creeper=_mode,
        blocks=(*DUEL_FLOOR, _CREEPER_HOLDING_BOX),
    )

SCENE_LAYOUTS["duel_noise"] = replace(
    SCENE_LAYOUTS["zombie_duel"],
    # Elevated pens keep the floor and its walkable approaches identical to the duel.
    blocks=(
        *DUEL_FLOOR,
        "fill -10 106 4 -5 106 9 minecraft:stone",
        "fill -10 107 4 -5 107 4 minecraft:oak_fence",
        "fill -10 107 9 -5 107 9 minecraft:oak_fence",
        "fill -10 107 5 -10 107 8 minecraft:oak_fence",
        "fill -5 107 5 -5 107 8 minecraft:oak_fence",
        "fill 6 106 2 11 106 9 minecraft:stone",
        "fill 6 107 3 8 107 5 minecraft:stone",
        "setblock 7 107 4 minecraft:lava",
        "fill 9 107 2 11 107 2 minecraft:stone",
        "fill 9 107 9 11 107 9 minecraft:stone",
        "fill 9 107 3 9 107 8 minecraft:stone",
        "fill 11 107 3 11 107 8 minecraft:stone",
        "setblock 10 107 3 minecraft:water",
        "gamerule mobGriefing false",
    ),
    melee_extras=tuple(
        f"summon minecraft:cow {x} 107 {z} {{PersistenceRequired:1b}}"
        for x, z in ((-8.5, 5.5), (-6.5, 6.5), (-8.5, 8.5))
    ),
)

SCENE_LAYOUTS["follow_unseen_zombie"] = replace(
    SCENE_LAYOUTS["flat"],
    blocks=(
        *DUEL_FLOOR,
        "fill -7 99 9 -5 102 11 minecraft:stone hollow",
        "summon minecraft:zombie -5.5 100 10.5 {NoAI:1b,PersistenceRequired:1b}",
        "gamerule mobGriefing false",
    ),
)


def heal(player):
    return f"effect give {player} minecraft:instant_health 1 10 true"


class TargetNotVisible(RuntimeError):
    pass


class RobotNeedsReset(Exception):
    pass


class RobotRuntimeSealed(Exception):
    pass


def check_runtime_ready(runtime):
    if runtime.state is not RuntimeStateV1.READY:
        message = f"robot runtime state={runtime.state.value}"
        record = runtime.last_failure
        if record is not None:
            failure = record.failure
            message += f" failure_code={failure.code.value} failure_message={failure.message!r}"
            if record.rejected_operation is not None:
                message += f" rejected_operation={record.rejected_operation}"
            if record.receipt_reason is not None:
                message += f" receipt_reason={record.receipt_reason}"
        raise RobotRuntimeSealed(message)


def robot_alive(own):
    return own is not None and not own.is_dead and own.health_points > 0


def check_robot(own):
    if own is not None and (not robot_alive(own) or own.position.y < ROBOT_FALL_Y):
        raise RobotNeedsReset


class DemoFabricBackend(FabricBehaviorBackendV1):
    respawn_sequence = None

    def step(self, *args, **kwargs):
        result = super().step(*args, **kwargs)
        if result.receipt.reason == "player_respawned":
            self.respawn_sequence = result.observation.sequence_id
        return result


class DemoSourceTracker(NullTraceWriterV0):
    """Keep the input handles registered by the demo's sole active task."""

    def __init__(self):
        self._sources = {}

    def write(self, record_type, payload):
        if record_type == "ordered_source_registered":
            source = payload["source"]
            self._sources[source.source_id] = source
        elif record_type == "ordered_source_unregistered":
            del self._sources[payload["source"].source_id]

    def release_sources(self, runtime):
        for source in tuple(self._sources.values()):
            runtime.cancel_source(source.source_id)
            runtime.unregister_ordered_source(source)


class EntityDemoController:
    """Keep command application and the sole active task on the host thread."""

    def __init__(self, runtime, server, scene, *, log=None, control=None):
        self.runtime = runtime
        self.server = server
        self.scene = scene
        self.log = log if log is not None else lambda message: None
        self.control = control
        self.distance = FOLLOW_STAND_DISTANCE_BLOCKS
        self.stopping = False
        self.task = None
        self._fight_active = False
        self._retreat_floor_bounds = None
        self.reason = "ready"

    def status(self):
        task = self.task
        result = self._idle_status(self.reason)
        if task is not None:
            result.update(task.status(), task=task.kind)
        return result

    def _idle_status(self, reason):
        return dict(scene=self.scene, task="idle", state="idle", reason=reason, distance=self.distance)

    @contextmanager
    def _service_recovery_commands(self):
        if self.control is None:
            yield
            return
        finished = Event()
        status = self._idle_status("robot_respawning")

        def reply_while_recovering():
            # The human client keeps a five-second deadline for each command.
            # Only the host thread can apply commands or touch the Runtime.
            while not finished.wait(.1):
                while not finished.is_set() and (command := self.control.poll()) is not None:
                    if command.kind == "demo_stop":
                        self.control.reply(command.sequence, "applied", dict(status, message="Stopping demo."))
                        return True
                    self.control.reply(command.sequence, "failed", dict(
                        status, message="Robot is restarting. Re-enter the command after the spawn announcement.",
                    ))
            return False

        with ThreadPoolExecutor(max_workers=1) as worker:
            replied = worker.submit(reply_while_recovering)
            try:
                yield
            finally:
                finished.set()
            if replied.result():
                self.stopping = True

    def _release(self, reason, deadline_ns):
        if self.task is not None:
            task, self.task = self.task, None
            try:
                task.release(reason, deadline_ns)
            except (RobotNeedsReset, RobotRuntimeSealed):
                self.task = task
                raise
        self.reason = reason
        return self._finish_fight()

    def _finish_fight(self):
        if not self._fight_active:
            return False
        # Release can consume the control frame's budget, so cleanup gets its own receipt window.
        self.server.apply((*CLEAR_MOBS, f"gamemode survival {LEADER}"), time.perf_counter_ns() + 2 * NS)
        self._fight_active = False
        return True

    def _restore_robot(self, deadline_ns):
        self.log(f"robot restoring scene={self.scene}")
        deadline = min(deadline_ns, time.perf_counter_ns() + 8 * NS)
        task = self.task
        scene = scene_layout(self.scene)
        try:
            self._release_after_body_loss()
            with self._service_recovery_commands(), self.runtime.respawn_frames():
                self.runtime.await_respawn(deadline)
                self._send_robot_to_spawn(task, deadline)
                self.runtime.await_spawn(scene.robot, deadline)
                self.server.apply((f"effect clear {FOLLOWER}",), deadline)
        except TimeoutError:
            try:
                self.runtime.check_robot()
            except RobotRuntimeSealed as error:
                self.recover_sealed_robot(deadline_ns, reason=str(error), interrupted_task=task)
                return
            except RobotNeedsReset:
                pass
            raise
        except RobotRuntimeSealed as error:
            self.recover_sealed_robot(deadline_ns, reason=str(error), interrupted_task=task)
            return
        self.reason = "robot_respawned"
        self.log(f"robot respawned scene={self.scene}")
        self.server.announce(f"[MC2P] robot respawned; returned to {self.scene} spawn.")

    def _release_after_body_loss(self):
        try:
            self.runtime.release_sources()
        finally:
            self._release_after_sealed_runtime()

    def _release_after_sealed_runtime(self):
        task, self.task = self.task, None
        if task is not None:
            task.close_after_body_loss()
        return task

    def _send_robot_to_spawn(self, task, deadline_ns):
        fight_ended = self._finish_fight()
        self.server.apply((
            *(CLEAR_MOBS if not fight_ended and task is not None and task.kind == "melee" else ()),
            f"effect clear {FOLLOWER}", heal(FOLLOWER),
            f"effect give {FOLLOWER} minecraft:resistance 2 4 true",
            scene_layout(self.scene).robot.teleport(FOLLOWER),
        ), deadline_ns)

    def recover_sealed_robot(self, deadline_ns, *, reason, interrupted_task=None):
        self.log(f"robot runtime sealed scene={self.scene} reason={reason}")
        task = self._release_after_sealed_runtime() or interrupted_task
        self.server.announce(f"[MC2P] robot session interrupted; restarting robot at {self.scene} spawn...")
        with self._service_recovery_commands():
            self.runtime.relaunch(deadline_ns)
            self._send_robot_to_spawn(task, deadline_ns)
            self.runtime.await_spawn(scene_layout(self.scene).robot, deadline_ns)
            self.server.apply((f"effect clear {FOLLOWER}",), deadline_ns)
            self.runtime.idle(deadline_ns)
        self.reason = "robot_respawned"
        self.log(f"robot session restored scene={self.scene}")
        self.server.announce(f"[MC2P] robot respawned; returned to {self.scene} spawn.")

    def reset_scene(self, name, deadline_ns, *, teleport_leader=True):
        self._release("scene_reset", deadline_ns)
        scene = scene_layout(name)
        # Leave the sensor's protected sections while staying in entity tracking range.
        self.server.apply(("setblock 0 145 0 minecraft:stone", RESET_STAGE_POSE.teleport(FOLLOWER)), deadline_ns)
        self.runtime.await_spawn(RESET_STAGE_POSE, deadline_ns)
        self.runtime.forget_scene()
        floor = self._retreat_floor_bounds
        if floor is not None:
            self.runtime.forget_scene(floor)
        # Block changes reach the client at the end of the server tick, a teleport at once:
        # rebuild the scene while the robot is out of sensor range, then bring it in, so it
        # never sees the old world (stale air behind new walls).
        robot_teleport = scene.robot.teleport(FOLLOWER)
        deferred = {robot_teleport}
        if not teleport_leader:
            deferred.add(scene.leader.teleport(LEADER))
        commands = tuple(command for command in scene.reset_commands() if command not in deferred)
        if floor is not None:
            x0, x1, y0, y1, z0, z1 = floor
            commands = (f"fill {x0} {y0} {z0} {x1} {y1} {z1} minecraft:air", *commands)
        self.server.apply(commands, deadline_ns)
        self._retreat_floor_bounds = None
        for _ in range(3):
            self.runtime.idle(deadline_ns)
        self.server.apply((robot_teleport, "setblock 0 145 0 minecraft:air"), deadline_ns)
        self.scene = name
        self.runtime.await_spawn(scene.robot, deadline_ns)
        self.runtime.idle(deadline_ns)
        self.reason = "ready"

    def _arm_ranged_trial(self, scene, deadline_ns):
        self.server.apply((
            f"tag @e[type={scene.target_type},limit=1,sort=nearest] add mc2p_d178_target",
            *((f"tag {LEADER} add mc2p_d178_crossing_leader",) if scene.ranged_leader_crossing else ()),
            f"tag {FOLLOWER} add mc2p_d178_measure",
        ), deadline_ns)

    def _start_melee(self, deadline_ns, *, record_ranged=False, leader_mode="creative"):
        self._release("melee_start", deadline_ns)
        scene = scene_layout(self.scene)
        self.server.apply((
            *CLEAR_MOBS,
            f"gamemode {leader_mode} {LEADER}", f"gamemode survival {FOLLOWER}",
            heal(FOLLOWER), scene.robot.teleport(FOLLOWER),
            *(f"effect give {FOLLOWER} {effect}" for effect in scene.robot_effects),
            *scene.melee_equipment_commands(),
        ), deadline_ns)
        self.runtime.survey(scene.robot, deadline_ns)
        self.server.apply((scene.summon_zombie(), *scene.zombie_setup(), *scene.melee_extras), deadline_ns)
        try:
            track_id = self.runtime.find_zombie(deadline_ns, scene.target_type)
            if record_ranged:
                self._arm_ranged_trial(scene, deadline_ns)
            self.task = self.runtime.start_melee(track_id, scene.target_type)
        except (RobotNeedsReset, RobotRuntimeSealed):
            self.server.apply(CLEAR_MOBS, deadline_ns)
            raise
        except TargetNotVisible:
            self.server.apply(CLEAR_MOBS, deadline_ns)
            self.reason = "zombie_not_visible"
            raise

    def _start_encounter(self, entity_types, radius_blocks, deadline_ns, *, summon_commands=None,
                         threat_entity_types=None, reserve_health=6.0, record_ranged=False, leader_mode=None):
        self._release("melee_start", deadline_ns)
        scene = scene_layout(self.scene)
        self.server.apply((
            *CLEAR_MOBS,
            f"gamemode {leader_mode or scene.leader_mode} {LEADER}", f"gamemode survival {FOLLOWER}",
            heal(FOLLOWER), scene.robot.teleport(FOLLOWER),
            *(f"effect give {FOLLOWER} {effect}" for effect in scene.robot_effects),
            *scene.melee_equipment_commands(),
        ), deadline_ns)
        self.runtime.survey(scene.robot, deadline_ns)
        summon = ((*scene.summon_zombies(), *scene.zombie_setup())
                  if summon_commands is None else summon_commands)
        if scene.rear_creeper is not None:
            summon += (
                "tag @e[type=minecraft:creeper,limit=1] add mc2p_d176_front",
                'summon minecraft:creeper 0.5 132 12.5 {PersistenceRequired:1b,'
                f'Tags:["mc2p_d176_rear","mc2p_d176_{scene.rear_creeper}"]}}',
            )
        self.server.apply(summon, deadline_ns)
        try:
            self.runtime.idle(deadline_ns)
            if scene.provoke_target:
                # Not in the summon tick: RevengeGoal ignores a hit recorded at mob age 0
                # (lastAttackedTime equals the goal's initial value). Commands and frames are not lockstep.
                for _ in range(3):
                    self.runtime.idle(deadline_ns)
                self.server.apply((f"damage @e[type={scene.target_type},limit=1,sort=nearest] 1 "
                                   f"minecraft:player_attack by {FOLLOWER}",), deadline_ns)
                self.runtime.idle(deadline_ns)
            if record_ranged:
                self._arm_ranged_trial(scene, deadline_ns)
            if threat_entity_types is None and reserve_health == 6.0:
                self.task = self.runtime.start_encounter(entity_types, radius_blocks)
            else:
                self.task = self.runtime.start_encounter(
                    entity_types, radius_blocks, threat_entity_types=threat_entity_types,
                    reserve_health=reserve_health,
                )
            if scene.rear_creeper is not None:
                self.server.apply((_ARM_REAR_CREEPER,), deadline_ns)
        except BaseException:
            self.server.apply(CLEAR_MOBS, deadline_ns)
            raise

    def _start_fight(self, name, deadline_ns):
        from scripts.entity_follow_scripted import (
            MIXED_SCENARIOS, RANGED_SCENARIOS, RETREAT_FLOOR, SCENARIOS, STRATEGY_FIXTURES, apply_scene_setup_step,
        )

        scenario, description = FIGHT_SCENARIOS[name]
        layout, plan = (SCENARIOS | MIXED_SCENARIOS | STRATEGY_FIXTURES | RANGED_SCENARIOS)[scenario]
        manual_crossing = name == "bow_leader_line"
        mode = "survival" if manual_crossing else scene_layout(layout).leader_mode
        try:
            self.reset_scene(layout, deadline_ns, teleport_leader=not manual_crossing)
            if name == "low_health_retreat":
                # The scripted retreat floor extends beyond the bounds of a normal reset.
                (x0, x1), (y, _), (z0, z1) = RETREAT_FLOOR
                self._retreat_floor_bounds = (x0, x1, y, y, z0, z1)
            for step in plan:
                apply_scene_setup_step(step, self, deadline_ns, leader_mode=mode)
        except TargetNotVisible:
            self._fight_active = True
            self._finish_fight()
            return "failed", f"{name}: target outside direct vision. You are in survival mode."
        except BaseException:
            self._fight_active = True
            raise
        self._fight_active = True
        return "applied", f"{name}: {description} You are in {mode} mode."

    def dispatch(self, command: DemoCommandV1, reply, *, recovery_deadline_ns=None):
        parts = (command.kind, command.scene, command.mode, command.distance_blocks)
        name = " ".join(str(part) for part in parts if part is not None)
        self.log(f"/bot received sequence={command.sequence} kind={name}")
        now = time.perf_counter_ns()
        deadline = now + 4 * NS
        recovery_deadline = recovery_deadline_ns if recovery_deadline_ns is not None else now + 120 * NS
        try:
            if command.kind != "demo_stop":
                self.runtime.check_robot()
            phase, message = self._apply_command(command, deadline)
        except (RobotNeedsReset, RobotRuntimeSealed) as error:
            # Recovery can outlast the human client's command deadline.
            result = self._idle_status("robot_respawning")
            result["message"] = "Robot returned to spawn. Re-enter the command to retry."
            reply(command.sequence, "failed", result)
            self.log(f"/bot reply sequence={command.sequence} phase=failed reason={result['reason']}")
            if isinstance(error, RobotRuntimeSealed):
                self.recover_sealed_robot(recovery_deadline, reason=str(error))
            else:
                self._restore_robot(recovery_deadline)
            return
        result = self.status()
        if message is not None:
            result["message"] = message
        reply(command.sequence, phase, result)
        self.log(f"/bot reply sequence={command.sequence} phase={phase} reason={result['reason']}")
        if command.kind == "demo_stop":
            self.stopping = True

    def _apply_command(self, command, deadline):
        kind = command.kind
        phase = "applied"
        message = None
        if kind in {"scene_select", "scene_restart"}:
            self.reset_scene(command.scene if kind == "scene_select" else self.scene, deadline)
            message = f"{self.scene} ready. {SCENE_HELP}"
        elif kind == "fight_select":
            return self._start_fight(command.scene, deadline)
        elif kind == "follow_start":
            task = self.task
            if (task is not None and task.kind == "follow" and not task.terminal
                    and task.driver.state is not KnownWorldFollowState.STOPPING
                    and task.distance == self.distance):
                return phase, "Follow is already active."
            was_melee = task is not None and task.kind == "melee"
            fight_ended = self._release("follow_start", deadline)
            self.server.apply((
                *(CLEAR_MOBS if was_melee and not fight_ended else ()),
                f"gamemode survival {LEADER}", heal(LEADER),
            ), deadline)
            self.task = self.runtime.start_follow(self.distance)
        elif kind == "follow_distance":
            if self.task is not None and self.task.kind == "follow":
                self._release("follow_distance_changed", deadline)
                self.task = self.runtime.start_follow(command.distance_blocks)
            self.distance = command.distance_blocks
        elif kind == "follow_mode":
            message = "Follow uses unified navigation speed planning."
        elif kind == "follow_stop":
            if self.task is not None and self.task.kind == "follow":
                self._release("follow_stopped", deadline)
        elif kind == "melee_zombie":
            try:
                self._start_melee(deadline)
            except TargetNotVisible:
                phase = "failed"
                message = "Zombie outside direct vision. Choose /bot scene flat to try melee."
        elif kind == "melee_stop":
            if self.task is None or self.task.kind != "melee" or not self._release("melee_stopped", deadline):
                self.server.apply(CLEAR_MOBS, deadline)
        elif kind == "demo_stop":
            message = "Stopping demo."
        elif kind not in {"follow_status", "status"}:
            raise ValueError(f"unexpected controller command: {kind}")
        return phase, message

    def tick(self, deadline_ns):
        try:
            self.runtime.check_robot()
            self._tick_task(deadline_ns)
        except RobotNeedsReset:
            self._restore_robot(deadline_ns)
        except RobotRuntimeSealed as error:
            self.recover_sealed_robot(deadline_ns, reason=str(error))

    def _tick_task(self, deadline_ns):
        task = self.task
        if task is None:
            self.runtime.idle(deadline_ns)
            return
        task.tick(deadline_ns)
        if not task.terminal:
            return
        status = task.status()
        ended = f"task ended task={task.kind} state={status['state']} reason={status['reason']}"
        driver = getattr(task, "driver", None)
        if task.kind == "follow" and driver is not None:
            report = task.session.report
            own = self.runtime.runtime.observation.self_state.value
            pos = own.position
            ended += (
                f" reach_status={driver.reach.status.value} reach_wait={driver.reach.wait_reason}"
                f" navigation_state={report.state.value} navigation_reason={report.reason}"
                f" goal_revision={driver.revision} body_pos={(pos.x, pos.y, pos.z)}"
                f" on_ground={own.is_on_ground} target_source={status['target_source']}"
                f" search_phase={status['search_phase']}"
            )
        self.log(ended)
        fight_ended = self._release(status["reason"], deadline_ns)
        if task.kind == "melee":
            # Synchronous task release can exhaust the control frame's budget.
            if not fight_ended:
                cleanup_deadline = time.perf_counter_ns() + 2 * NS
                self.server.apply(CLEAR_MOBS, cleanup_deadline)
            summary = " ".join(f"{name}={status[name]}" for name in ("hits", "continuous_rec", "external_rec"))
            if status["state"] != "complete":
                summary += f" reason={status['reason']}"
        else:
            summary = f"reason={status['reason']}"
        self.server.announce(f"[MC2P] {task.kind} {status['state']}: {summary}")

    def close(self):
        try:
            self._release("demo_stopped", time.perf_counter_ns() + 2 * NS)
        except RobotNeedsReset:
            try:
                self._release_after_body_loss()
            except RobotRuntimeSealed:
                pass
        except RobotRuntimeSealed:
            self._release_after_sealed_runtime()
        finally:
            self._finish_fight()


def yaw_delta(target, current):
    return (target - current + 180) % 360 - 180


class LiveRuntime:
    """Translate scene preparation and task creation to formal Runtime APIs."""

    def __init__(self, runtime, profiles, search_worker, gc_policy, sources, backend, *,
                 relaunch_robot=None, follow_terrain: str = "place", melee_terrain: str = "off"):
        self.profiles = profiles
        self.search_worker = search_worker
        self.gc_policy = gc_policy
        self.profile = BehaviorProfileV0()
        self.task_number = 0
        self._relaunch_robot = relaunch_robot
        self.follow_terrain = follow_terrain
        self.melee_terrain = melee_terrain
        self.strategy_record = None
        self.strategy_context = None
        self.rebind_runtime(runtime, sources, backend)

    def rebind_runtime(self, runtime, sources, backend):
        self.runtime = runtime
        self.sources = sources
        self.backend = backend
        self._restoring_robot = False
        self._restored_respawn_sequence = None

    def relaunch(self, deadline_ns):
        if self._relaunch_robot is None:
            raise RobotRuntimeSealed("robot relaunch is unavailable")
        runtime, _, sources, backend = self._relaunch_robot(deadline_ns)
        self.rebind_runtime(runtime, sources, backend)

    def _frame(self, deadline_ns, *, look=None):
        check_runtime_ready(self.runtime)
        now = time.perf_counter_ns()
        deadline = min(deadline_ns, now + NS)
        if now >= deadline:
            raise TimeoutError("demo observation deadline")
        task = follow_task(deadline)
        if look is None:
            result = self.runtime.step(task, self.profile, deadline, observation_request=OBSERVE)
        else:
            source = self.runtime.register_ordered_source("entity-demo-survey")
            try:
                observation = self.runtime.observation
                own = observation.self_state.value
                intent = ActionIntentV1(
                    ordered_intent_id(source, 1), source.source_id, source.episode_id,
                    observation.sequence_id, ActionPriorityV0.TASK, now, deadline,
                    look=LookV1(yaw_delta(look[0], own.yaw_degrees), look[1] - own.pitch_degrees),
                    valid_for_ticks=1,
                )
                result = self.runtime.control_frame(task, self.profile, deadline, proposals=(
                    ControlFrameProposalV1((OrderedIntentV1(source, 1, intent),), OBSERVE),
                ))
            finally:
                if self.runtime.state is RuntimeStateV1.READY:
                    self.runtime.cancel_source(source.source_id)
                    self.runtime.unregister_ordered_source(source)
        self.check_robot()
        if result.observation is None or result.report.failure is not None:
            raise RuntimeError(f"demo observation failed: {result.report.failure}")
        return result.observation

    def idle(self, deadline_ns):
        self._frame(deadline_ns)

    def check_robot(self):
        check_runtime_ready(self.runtime)
        if self._restoring_robot:
            return
        observation = self.runtime.observation
        respawn = self.backend.respawn_sequence
        if respawn is not None and respawn != self._restored_respawn_sequence and respawn <= observation.sequence_id:
            raise RobotNeedsReset
        check_robot(observation.self_state.value)

    def release_sources(self):
        check_runtime_ready(self.runtime)
        try:
            self.sources.release_sources(self.runtime)
        except Exception:
            check_runtime_ready(self.runtime)
            raise

    @contextmanager
    def respawn_frames(self):
        self._restoring_robot = True
        try:
            yield
            self._restored_respawn_sequence = self.backend.respawn_sequence
        finally:
            self._restoring_robot = False

    def await_respawn(self, deadline_ns):
        # With all task sources retired, the first frame releases any held movement.
        for _ in range(20):
            own = self._frame(deadline_ns).self_state.value
            if robot_alive(own):
                return
        raise RuntimeError("demo robot respawn was not observed")

    def forget_scene(self, bounds=SCENE_BOUNDS):
        self.runtime.navigation_observation_adapter.forget_bounds(bounds)

    def await_spawn(self, pose, deadline_ns):
        for _ in range(20):
            own = self._frame(deadline_ns).self_state.value
            if (robot_alive(own) and own.is_on_ground
                    and math.dist((own.position.x, own.position.y, own.position.z), (pose.x, pose.y, pose.z)) <= .05
                    and abs(yaw_delta(pose.yaw, own.yaw_degrees)) <= 1
                    and abs(pose.pitch - own.pitch_degrees) <= 1):
                return
        raise RuntimeError("demo robot spawn was not observed")

    def survey(self, pose, deadline_ns):
        self.await_spawn(pose, deadline_ns)
        for offset in range(45, 361, 45):
            pitch = pose.pitch if offset == 360 else 27
            self._frame(deadline_ns, look=(pose.yaw + offset, pitch))

    def find_zombie(self, deadline_ns, entity_type=ZOMBIE):
        for _ in range(20):
            perception = self._frame(deadline_ns).perception
            if perception.status is FieldStatusV0.VALID and perception.value is not None:
                zombies = [entity for entity in perception.value.visible_entities if entity.entity_type == entity_type]
                if len(zombies) == 1:
                    return zombies[0].track_id
        raise TargetNotVisible("zombie_not_visible")

    def find_zombies(self, deadline_ns, entity_type=ZOMBIE, *, min_count=1):
        types = frozenset((entity_type,)) if isinstance(entity_type, str) else frozenset(entity_type)
        for _ in range(20):
            perception = self._frame(deadline_ns).perception
            if perception.status is FieldStatusV0.VALID and perception.value is not None:
                zombies = tuple(entity.track_id for entity in perception.value.visible_entities
                                if entity.entity_type in types)
                if len(zombies) >= min_count:
                    return zombies
        raise TargetNotVisible("zombie_not_visible")

    def _session(self, kind):
        self.task_number += 1
        identity = f"entity-demo-{kind}-{self.task_number}"
        return NavigationSession(
            identity, self.profiles, observation_adapter=self.runtime.navigation_observation_adapter,
        )

    def start_follow(self, distance):
        session = self._session("follow")
        identity = session.session_id
        goal_id = identity + "-goal"
        try:
            selection = select_interaction(
                InteractionRequest(
                    InteractionTask.FOLLOW, None, "minecraft:player", identity, goal_id,
                    overrides={
                        "target_display_name": LEADER,
                        "stand_distance_blocks": distance,
                        "resume_distance_blocks": distance + 1,
                        "retreat_distance_blocks": distance - 1,
                        "target_gaze_enabled": True,
                        "lost_target_search_enabled": True,
                        "terrain_change": self.follow_terrain,
                    },
                ),
                InteractionDependencies(
                    navigation=RuntimeNavigationDriver(self.runtime, session),
                    profiles=self.profiles, search_worker=self.search_worker,
                ),
            )
            if isinstance(selection, CapabilityUnavailable):
                raise RuntimeError(f"follow unavailable: {selection.reason}")
            driver = selection.skill
            task = LiveTask("follow", self, driver)
            task.update_follow()
            return task
        except BaseException:
            session.close_resources_only()
            raise

    def start_melee(self, track_id, entity_type=ZOMBIE):
        session = self._session("melee")
        identity = session.session_id
        goal_id = identity + "-goal"
        try:
            selection = select_interaction(
                InteractionRequest(
                    InteractionTask.ATTACK, track_id, entity_type, identity, goal_id,
                    overrides={"terrain_change": self.melee_terrain},
                ),
                InteractionDependencies(runtime=self.runtime, navigation_session=session,
                                        profiles=self.profiles, search_worker=self.search_worker),
            )
            if isinstance(selection, CapabilityUnavailable):
                raise RuntimeError(f"melee unavailable: {selection.reason}")
            driver = selection.skill
            target = CombatTargetV1(identity, goal_id, 1, self.runtime.observation.episode_id, track_id)
            self.gc_policy.begin_control()
            driver.start(target, time.perf_counter_ns())
            return LiveTask("melee", self, driver)
        except BaseException:
            self.gc_policy.finish_control()
            self.gc_policy.unfreeze()
            session.close_resources_only()
            raise

    def start_encounter(self, entity_types, radius_blocks, *, center=None,
                        threat_entity_types=None, reserve_health=6.0):
        from mc2p.skills.fixed_melee import MeleeEncounterV1
        from mc2p.skills.moving_melee_driver import MovingMeleeDriver

        session = self._session("melee")
        try:
            if center is None:
                own = self.runtime.observation.self_state.value
                center = (float(own.position.x), float(own.position.y), float(own.position.z))
            authority = {}
            if threat_entity_types is not None:
                authority["threat_entity_types"] = frozenset(threat_entity_types)
            if reserve_health != 6.0:
                authority["reserve_health"] = reserve_health
            encounter = MeleeEncounterV1(
                entity_types=frozenset(entity_types),
                center=tuple(float(v) for v in center),
                radius_blocks=float(radius_blocks),
                **authority,
            )
            evidence = {} if self.strategy_record is None else {
                "strategy_record": self.strategy_record, "strategy_context": self.strategy_context,
            }
            driver = MovingMeleeDriver(
                self.runtime, session, profiles=self.profiles,
                search_worker=self.search_worker, terrain_change=self.melee_terrain,
                **evidence,
            )
            self.gc_policy.begin_control()
            driver.start_encounter(encounter, time.perf_counter_ns())
            return LiveTask("melee", self, driver)
        except BaseException:
            self.gc_policy.finish_control()
            self.gc_policy.unfreeze()
            session.close_resources_only()
            raise


class LiveTask:
    def __init__(self, kind, live, driver):
        self.kind, self.live, self.driver = kind, live, driver
        self.follow_result = None
        self.follow_bound = False
        self.follow_sequence = None
        self._first_frame_failure = None

    @property
    def distance(self):
        return self.driver.stand_distance_blocks if self.kind == "follow" else None

    @property
    def session(self):
        # Reach can replace the session after exploration or recovery.
        if self.kind == "melee":
            return self.driver.navigation_session
        return self.driver.navigation.session

    @property
    def terminal(self):
        if self.kind == "melee":
            return self.driver.report.terminal
        return self.driver.state is KnownWorldFollowState.ENDED and self.driver.navigation.source is None

    def status(self):
        if self.kind == "melee":
            report = self.driver.report
            status = dict(state=report.state, reason=report.reason, hits=report.confirmed_hits,
                        continuous_rec=report.continuous_recoveries_completed,
                        external_rec=report.external_recoveries_completed)
            if getattr(self.driver, "encounter_outcome", None) is not None:
                status["outcome"] = self.driver.encounter_outcome
            return status
        status = dict(state=self.driver.state.value,
                      reason=None if self.follow_result is None else self.follow_result.status.value,
                      target_source=self.driver.last_target_source, search_phase=self.driver.search_phase)
        if self.driver.blocked_reason is not None:
            status["blocked_reason"] = self.driver.blocked_reason
        return status

    def update_follow(self):
        if self.terminal:
            return
        sequence = self.live.runtime.observation.sequence_id
        if self.follow_sequence == sequence and self.driver.state is not KnownWorldFollowState.STOPPING:
            return
        now = time.perf_counter_ns()
        if self.follow_bound:
            result = self.driver.update(now)
        else:
            result = self.driver.start(now)
            self.follow_bound = True
        self.follow_result = result
        self.follow_sequence = sequence

    def tick(self, deadline_ns):
        try:
            self._tick_driver(deadline_ns)
        finally:
            self.live.check_robot()

    def _tick_driver(self, deadline_ns):
        check_runtime_ready(self.live.runtime)
        if self.kind == "follow":
            self.update_follow()
            if self.terminal:
                return
        result = self.driver.tick(self.live.profile, deadline_ns)
        if (result is not None and result.report.failure is not None
                and self._first_frame_failure is None):
            report = result.report
            self._first_frame_failure = (
                f"frame={report.action_sequence_id} {report.failure.code.value}: {report.failure.message}"
            )
        if self.kind == "melee":
            self.live.gc_policy.after_control_frame()
        check_runtime_ready(self.live.runtime)
        if result is None:
            if self.kind == "follow":
                self.update_follow()
                if self.terminal:
                    return
            time.sleep(.01)

    def release(self, reason, deadline_ns):
        self._first_frame_failure = None
        try:
            check_runtime_ready(self.live.runtime)
            if not self.terminal:
                if self.kind == "melee":
                    self.driver.cancel(self.live.profile, reason)
                else:
                    self.follow_result = self.driver.cancel()
                self.live.check_robot()
                limit = min(deadline_ns, time.perf_counter_ns() + 2 * NS)
                while not self.terminal and time.perf_counter_ns() < limit:
                    self.tick(limit)
            if not self.terminal or self.live.runtime.ordered_source_stats["active_sources"]:
                raise RuntimeError(f"{self.kind} input release did not complete")
            self.session.close()
        except RobotNeedsReset:
            # The controller retires the task and its current session together.
            raise
        except (RuntimeError, RobotRuntimeSealed) as error:
            runtime = self.live.runtime
            report = self.session.report
            first_error = error.__cause__ or error.__context__ or error
            first_failure = self._first_frame_failure or f"{type(first_error).__name__}: {first_error}"
            disposition = getattr(runtime, "last_failure_disposition", None)
            detail = (
                f"owner={self.kind} runtime.state={runtime.state.value} "
                f"active_sources={runtime.ordered_source_stats['active_sources']} "
                f"session={report.state}/{report.reason} first_failure={first_failure}"
            )
            if disposition is not None:
                detail += f" disposition={disposition.disposition.value}/{disposition.reason_code}"
            if isinstance(error, RobotRuntimeSealed) or runtime.state is not RuntimeStateV1.READY:
                raise RobotRuntimeSealed(f"{error} {detail}") from error
            error.add_note(detail)
            self._close_resources_only()
            raise
        except Exception:
            check_runtime_ready(self.live.runtime)
            self._close_resources_only()
            raise
        except BaseException:
            self._close_resources_only()
            raise
        finally:
            if self.kind == "melee":
                self.live.gc_policy.finish_control()
                self.live.gc_policy.unfreeze()

    def _close_resources_only(self):
        close_driver = getattr(self.driver, "close_resources_only", None)
        try:
            if callable(close_driver):
                close_driver()
        finally:
            self.session.close_resources_only()

    def close_after_body_loss(self):
        try:
            self._close_resources_only()
        finally:
            if self.kind == "melee":
                self.live.gc_policy.finish_control()
                self.live.gc_policy.unfreeze()


@dataclass
class OwnedJava:
    process: subprocess.Popen
    identity: ClientProcessIdentity | None = None

    def stop(self, *, server=False, robot=False):
        result = _stop(self.process, self.identity, server=server)
        passed = result["passed"]
        if robot and not passed:
            # The probe also requires exit code zero. The demo can replace a
            # crashed JVM once the registered process tree is confirmed gone.
            cleanup = result["cleanup"]
            passed = (result["return_code"] not in (None, 0) and not result["errors"]
                      and cleanup is not None and not cleanup["surviving"] and not cleanup["errors"])
        if not passed or (not robot and not result["graceful"]):
            raise RuntimeError(f"demo JVM {self.process.pid} cleanup: {result}")


def start_java(stack, command, directory, environment, log_path, *, server=False, robot=False):
    output = stack.enter_context(log_path.open("xb"))
    process = subprocess.Popen(
        command, cwd=directory, env=environment, stdout=output, stderr=subprocess.STDOUT,
        stdin=subprocess.PIPE if server else subprocess.DEVNULL,
        creationflags=subprocess.CREATE_NO_WINDOW,
    )
    owned = OwnedJava(process)
    stack.callback(owned.stop, server=server, robot=robot)
    owned.identity = ClientProcessIdentity(process.pid, psutil.Process(process.pid).create_time())
    return owned


class ServerConsole:
    def __init__(self, server, output):
        self.server = server
        self.output = output
        self.sequence = 0
        self.joined = set()

    def write(self, commands):
        self.server.process.stdin.write(("\n".join(commands) + "\n").encode("utf-8"))
        self.server.process.stdin.flush()

    def wait(self, marker, deadline_ns):
        while time.perf_counter_ns() < deadline_ns:
            if self.server.process.poll() is not None:
                raise RuntimeError("local Fabric server exited")
            for line in self.output:
                for player in (LEADER, FOLLOWER):
                    if f"{player} joined the game" in line:
                        self.joined.add(player)
                if marker in line:
                    return
            time.sleep(.02)
        raise TimeoutError(f"local server console did not acknowledge {marker}")

    def apply(self, commands, deadline_ns):
        self.sequence += 1
        receipt = f"entity-demo-{self.sequence}"
        self.write((
            *commands,
            f'data modify storage mc2p:entity_demo receipt set value "{receipt}"',
            "data get storage mc2p:entity_demo receipt",
        ))
        self.wait(f'has the following contents: "{receipt}"', deadline_ns)

    def announce(self, message):
        self.write((f"tellraw {LEADER} " + json.dumps({"text": message}),))


def reserve_server_port():
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as listener:
        if hasattr(socket, "SO_EXCLUSIVEADDRUSE"):
            listener.setsockopt(socket.SOL_SOCKET, socket.SO_EXCLUSIVEADDRUSE, 1)
        listener.bind(("127.0.0.1", 0))
        return listener.getsockname()[1]


def launch_runtime(stack, launch, directory, server, server_port, session_id, deadline_ns, timeout_seconds, log,
                   *, username=FOLLOWER):
    directory.mkdir()
    (directory / "options.txt").write_text(
        "pauseOnLostFocus:false\nrenderDistance:2\nsimulationDistance:5\nmaxFps:60\n"
        "enableVsync:false\ntutorialStep:none\njoinedFirstServer:true\nskipMultiplayerWarning:true\n"
        "soundCategory_master:0.0\nautoJump:false\n",
        encoding="utf-8", newline="\n",
    )
    transport = DeploymentTransport()
    token = secrets.token_hex(32)
    try:
        environment = client_environment(
            dict(os.environ), token=token, server_port=server_port, ipc_port=transport.port,
            session_timeout_seconds=max(120, timeout_seconds),
            allow_respawn=True,
        )
        arguments = [
            "-Xms256M", "-Xmx2G", *PROXY_ARGS, "-Djava.net.preferIPv4Stack=true", *launch["jvm_args"],
            "-cp", os.pathsep.join(str(ROOT / item["path"]) for item in launch["classpath"]),
            launch["main_class"], "--username", username, "--uuid", offline_uuid(username),
            "--accessToken", "0", "--version", "1.21", "--gameDir", str(directory),
            "--quickPlayMultiplayer", f"127.0.0.1:{server_port}",
        ]
        argument_file = directory / "client.args"
        write_argument_file(argument_file, arguments)
        robot = start_java(stack, [str(JAVA), "@" + str(argument_file)], directory,
                           environment, directory / "console.log", robot=True)
    finally:
        # On exit the peer must see EOF before the supervisor waits on the JVM.
        stack.callback(transport.close)
    backend = DemoFabricBackend(
        transport=transport, client_identity=robot.identity, token=token, server_port=server_port,
        observation_schema_version="mc2p.client_observation.v3", requested_action_schema="mc2p.client_action.v3",
    )
    sources = DemoSourceTracker()
    runtime = PlayerRuntimeV1(backend, sources)
    stack.callback(close_runtime, runtime, robot, log)
    result = runtime.reset(ResetRequestV0(
        "reset-entity-demo", session_id, "remote-session", 0,
        min(deadline_ns, time.perf_counter_ns() + 90 * NS),
    ))
    if not result.succeeded:
        raise RuntimeError(f"formal robot reset failed: {result.failure}")
    proof = _connection_proof(server.identity, robot.identity, backend.peer_identity_proof, server_port)
    if not validate_connection_evidence(proof, server_port=server_port, ipc_port=transport.port):
        raise RuntimeError("formal robot connection identity proof failed")
    return runtime, robot, sources, backend


def close_runtime(runtime, robot, log):
    sealed = runtime.state is not RuntimeStateV1.READY
    runtime.close()
    if runtime.cleanup_failures:
        message = f"formal robot cleanup: {runtime.cleanup_failures}"
        if sealed or robot.process.poll() is not None:
            log(message)
        else:
            raise RuntimeError(message)


class RobotSessionSlot:
    def __init__(self, launch, run_dir, session_id):
        self._launch = launch
        self._run_dir = run_dir
        self._session_id = session_id
        self._stack = ExitStack()
        self._generation = 0

    def start(self, deadline_ns):
        suffix = f"-r{self._generation}" if self._generation else ""
        with ExitStack() as pending:
            session = self._launch(pending, self._run_dir / (FOLLOWER + suffix),
                                   self._session_id + suffix, deadline_ns)
            self._stack = pending.pop_all()
        self.runtime, self.robot, self.sources, self.backend = session
        return session

    def relaunch(self, deadline_ns):
        if self._generation >= MAX_ROBOT_RESTARTS:
            raise RuntimeError(f"robot restart limit reached ({MAX_ROBOT_RESTARTS})")
        self.close()
        self._generation += 1
        return self.start(deadline_ns)

    def close(self):
        self._stack.close()


def run_demo(scene, timeout_seconds, run_dir, *, follow_terrain: str = "place", melee_terrain: str = "off"):
    with ExitStack() as stack:
        output = None
        try:
            run_dir.mkdir(parents=True, exist_ok=False)
            output = stack.enter_context((run_dir / "demo.log").open("a", encoding="utf-8", newline="\n"))

            def log(message):
                stamp = datetime.now(timezone.utc).isoformat(timespec="milliseconds")
                print(f"{stamp} {message}", file=output, flush=True)

            print(f"Entity demo logs: {run_dir}", flush=True)
            log(f"starting scene={scene} follow_terrain={follow_terrain} melee_terrain={melee_terrain} server_aggro=on")
            _run_demo(scene, timeout_seconds, run_dir, log,
                      follow_terrain=follow_terrain, melee_terrain=melee_terrain)
        except KeyboardInterrupt:
            if output is not None:
                log("exit reason=keyboard_interrupt")
            raise
        except Exception:
            failure = traceback.format_exc()
            print(failure, file=sys.stderr, end="", flush=True)
            if output is not None:
                log("exit reason=exception")
                print(failure, file=output, end="", flush=True)
            raise


def start_demo_server(stack, run_dir, deadline, server_recipe, *,
                      fixture_truth_player: str | None = FOLLOWER):
    """Start the shared local Fabric server with the demo world rules."""
    server_launch = json.loads(server_recipe.read_text("utf-8"))
    inspect_server_launch(server_launch)
    server_dir = run_dir / "server"
    server_log = run_dir / "server-console.log"
    server_port = reserve_server_port()
    # spawn-animals=false makes vanilla discard every animal each tick (summoned cows vanished, D173);
    # each scene reset kills whatever the world generated.
    prepare_server(server_dir, seed=21001, port=server_port, fixture_animals=True)
    properties = server_dir / "server.properties"
    # Vanilla's spawn-monsters property also gates normal hostile gameplay.
    settings = properties.read_text("utf-8").replace("spawn-monsters=false\n", "spawn-monsters=true\n")
    properties.write_text(settings, encoding="utf-8", newline="\n")
    aggro = prepare_server_aggro(
        server_dir,
        observer_uuids=(offline_uuid(FOLLOWER),),
        named_jar=ROOT / "deployment/fabric-server-observation/build/devlibs/mc2p-server-observation-0.1.0-dev.jar",
    )
    extra_jvm_args = list(aggro["jvm_args"])
    if fixture_truth_player is not None:
        extra_jvm_args.extend(fixture_truth_jvm_args(fixture_truth_player))
    blocked_java_options = {"JAVA_TOOL_OPTIONS", "_JAVA_OPTIONS", "JDK_JAVA_OPTIONS", "CLASSPATH"}
    server_environment = {
        key: value for key, value in os.environ.items()
        if key.upper() not in blocked_java_options and not key.upper().startswith(("MC2P_", "FABRIC_"))
    }
    server_arguments = [
        "-Xms256M", "-Xmx1G", *extra_jvm_args, *PROXY_ARGS, *server_launch["jvm_args"],
        "-cp", os.pathsep.join(str(ROOT / item["path"]) for item in server_launch["classpath"]),
        server_launch["main_class"], *server_launch["game_args"],
    ]
    server_args = server_dir / "server.args"
    write_argument_file(server_args, server_arguments)
    server = start_java(stack, [str(JAVA), "@" + str(server_args)], server_dir,
                        server_environment, server_log, server=True)
    console = ServerConsole(server, stack.enter_context(server_log.open(encoding="utf-8", errors="replace")))
    startup_deadline = min(deadline, time.perf_counter_ns() + 60 * NS)
    _live(server.identity)
    console.wait("Done (", startup_deadline)
    console.apply(("forceload add -24 -12 24 36", *WORLD_RULES), startup_deadline)
    console.apply((
        "fill -12 99 -12 12 99 12 minecraft:grass_block", "setworldspawn 0 100 0",
        "gamerule spawnRadius 0", "gamerule doImmediateRespawn true",
    ), startup_deadline)
    return server, console, server_port


def _run_demo(scene, timeout_seconds, run_dir, log, *, follow_terrain: str = "place", melee_terrain: str = "off"):
    deadline = time.perf_counter_ns() + timeout_seconds * NS
    robot_recipe = ROOT / "deployment/fabric-observation-probe/build/launch/client-launch.json"
    human_recipe = ROOT / "deployment/fabric-demo-control/build/launch/client-launch.json"
    server_recipe = ROOT / "deployment/fabric-c1-fixture-server/build/launch/server-launch.json"
    for recipe in (robot_recipe, human_recipe, server_recipe):
        if not recipe.is_file():
            raise FileNotFoundError(f"Missing prepared Fabric launch recipe: {recipe}")
    robot_launch = json.loads(robot_recipe.read_text("utf-8"))
    inspect_launch(robot_launch)
    profiles = NavigationSessionProfiles.load(ROOT / "config/motion-navigation")
    session_id, token = secrets.token_hex(8), secrets.token_hex(32)
    control = DemoControlServer(session_id, token)
    base_environment = dict(os.environ)
    with ExitStack() as stack:
        stack.callback(control.close)
        server, console, server_port = start_demo_server(stack, run_dir, deadline, server_recipe)
        log("server ready")
        recorder = EntityTaskRecorder(
            run_dir / "entity-frames.jsonl",
            leader_name=LEADER,
            truth_path=run_dir / "server" / FIXTURE_ENTITY_TRUTH_FILENAME,
        )
        stack.callback(recorder.close)

        def connect_robot(robot_stack, directory, robot_session_id, robot_deadline):
            return launch_runtime(robot_stack, robot_launch, directory, server, server_port,
                                  robot_session_id, robot_deadline, timeout_seconds, log)

        robot_slot = RobotSessionSlot(connect_robot, run_dir, session_id)
        stack.callback(robot_slot.close)
        robot_slot.start(deadline)
        log("robot ready")
        print("Robot ready. Starting the game window.", flush=True)
        control_port = control.start()
        human_launch = prepare_human_launch(
            run_dir / LEADER, human_recipe, server_port=server_port, control_port=control_port,
            token=token, session_id=session_id, base_environment=base_environment,
        )
        human = start_java(stack, human_launch["command"], human_launch["directory"],
                           human_launch["environment"], human_launch["directory"] / "console.log")
        stack.callback(close_owned_windows, human.identity)
        control.bind_owner(human.identity.pid, human.identity.create_time)

        worker = ExplorationSearchWorker()
        stack.callback(worker.close)
        worker.start()
        gc_policy = stack.enter_context(GcFreezePolicy())
        terrain_kwargs = {}
        if follow_terrain != "place":
            terrain_kwargs["follow_terrain"] = follow_terrain
        if melee_terrain != "off":
            terrain_kwargs["melee_terrain"] = melee_terrain
        live = LiveRuntime(robot_slot.runtime, profiles, worker, gc_policy, robot_slot.sources, robot_slot.backend,
                           relaunch_robot=robot_slot.relaunch, **terrain_kwargs)
        live.strategy_record = recorder.strategy_record
        live.strategy_context = {"run": run_dir.name, "scene": scene}
        log(f"strategy_decisions={recorder.strategy_path.name}")
        controller = EntityDemoController(live, console, scene, log=log, control=control)
        stack.callback(controller.close)
        _live(human.identity)
        startup_deadline = min(deadline, time.perf_counter_ns() + 45 * NS)
        if LEADER not in console.joined:
            console.wait(f"{LEADER} joined the game", startup_deadline)

        def recover_exited_robot():
            if server.process.poll() is not None:
                raise RuntimeError("local Fabric server exited")
            if robot_slot.robot.process.poll() is not None:
                controller.recover_sealed_robot(deadline, reason="robot_process_exited")
                return True
            return False

        while not control.authenticated or not owned_windows(human.identity):
            if human.process.poll() is not None:
                log("exit reason=human_exited")
                return
            if control.failure is not None:
                raise RuntimeError(f"human control failed: {control.failure}")
            if recover_exited_robot():
                continue
            try:
                with live.respawn_frames():
                    live.idle(startup_deadline)
            except RobotRuntimeSealed as error:
                controller.recover_sealed_robot(deadline, reason=str(error))
        log("human ready")
        try:
            controller.reset_scene(scene, startup_deadline)
        except RobotNeedsReset:
            controller._restore_robot(deadline)
        except RobotRuntimeSealed as error:
            controller.recover_sealed_robot(deadline, reason=str(error))
        console.announce(f"[MC2P] {scene} ready. {SCENE_HELP}")
        log(f"initial scene ready scene={scene}")
        exit_reason = "deadline"
        while not controller.stopping and time.perf_counter_ns() < deadline:
            if human.process.poll() is not None:
                exit_reason = "human_exited"
                break
            if control.failure == "control_EOFError":
                exit_reason = "control_EOFError"
                break
            if control.failure is not None:
                raise RuntimeError(f"human control closed: {control.failure}")
            if recover_exited_robot():
                continue
            command = control.poll()
            if command is None:
                controller.tick(deadline)
            else:
                recorder.event("command", kind=command.kind, scene=command.scene,
                               distance=command.distance_blocks)
                controller.dispatch(command, control.reply, recovery_deadline_ns=deadline)
            if live.runtime.state is RuntimeStateV1.READY:
                recorder.sample(live.runtime, controller.task)
        if controller.stopping:
            exit_reason = "stopping"
            controller.close()
            # The control worker drains replies on its own 100 ms receive cycle.
            time.sleep(.2)
        log(f"exit reason={exit_reason}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scene", choices=sorted(SCENES), default="flat")
    parser.add_argument("--timeout-seconds", type=int, default=3600)
    parser.add_argument("--run-dir", type=Path)
    parser.add_argument("--follow-terrain", choices=ENTITY_TERRAIN_CHANGE_MODES, default="place")
    parser.add_argument("--melee-terrain", choices=ENTITY_TERRAIN_CHANGE_MODES, default="off")
    args = parser.parse_args()
    if not 1 <= args.timeout_seconds <= 3600:
        parser.error("--timeout-seconds must be within 1..3600")
    if args.run_dir is None:
        stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S%fZ")
        args.run_dir = ROOT / "artifacts/entity-live-demo" / f"{stamp}-{secrets.token_hex(4)}"
    run_dir = args.run_dir.resolve()
    try:
        run_demo(args.scene, args.timeout_seconds, run_dir,
                 follow_terrain=args.follow_terrain, melee_terrain=args.melee_terrain)
    except KeyboardInterrupt:
        print("Entity demo stopped.", flush=True)
    except Exception:
        raise SystemExit(1) from None


if __name__ == "__main__":
    main()
