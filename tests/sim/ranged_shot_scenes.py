"""D178 scenes with the same block edits, starts and loadouts as the Fabric fixture."""
from __future__ import annotations

from dataclasses import replace
from itertools import product
import math

from mc2p.motion_nav.world_model import Aabb, BlockGeometry
from scripts.entity_follow_scripted import CROSSBOW_SCENES
from scripts.entity_live_demo import CREEPER, RANGED_CONTROLS, SKELETON, ZOMBIE, scene_layout
from tests.sim.backend import Scene, _block_state
from tests.sim.cow_mob import COW_MAX_HEALTH
from tests.sim.hostile_mobs import NOMINAL, CreeperSpawn, RangedMobSpawn, ZombieSpawn
from tests.sim.melee_gauge import armor_reduced_damage
from tests.sim.player_bow import BOW, CROSSBOW, PlayerBowBackend, PlayerCrossbowBackend
from tests.sim.server_aggro import ServerAggroMessageQueue
from tests.sim.two_zombie_gauge import STONE_SWORD_DAMAGE, STONE_SWORD_SPEED, STONE_SWORD_STACK

FENCE = "minecraft:oak_fence"
FENCE_ARMS = {
    "north": Aabb(.375, 0., 0., .625, 1.5, .375),
    "south": Aabb(.375, 0., .625, .625, 1.5, 1.),
    "west": Aabb(0., 0., .375, .375, 1.5, .625),
    "east": Aabb(.625, 0., .375, 1., 1.5, .625),
}


class RangedScene(Scene):
    def geometry(self, block_id):
        material, state = _block_state(block_id)
        if material != FENCE:
            return super().geometry(block_id)
        boxes = [Aabb(.375, 0., .375, .625, 1.5, .625)]
        boxes.extend(box for side, box in FENCE_ARMS.items() if state.get(side) == "true")
        return BlockGeometry(FENCE, "boxes", tuple(sorted(boxes, key=Aabb.as_tuple)))


def scene_from_layout(layout):
    solids = {}
    for command in layout.reset_commands():
        parts = command.split()
        if parts[0] == "fill":
            assert len(parts) == 8
            low, high = tuple(map(int, parts[1:4])), tuple(map(int, parts[4:7]))
            cells = product(*(range(a, b + 1) for a, b in zip(low, high)))
            block = parts[7]
        elif parts[0] == "setblock":
            assert len(parts) == 5
            cells = (tuple(map(int, parts[1:4])),)
            block = parts[4]
        else:
            continue
        for cell in cells:
            if block == "minecraft:air":
                solids.pop(cell, None)
            else:
                solids[cell] = block
    for (x, y, z), block in tuple(solids.items()):
        if block != FENCE:
            continue
        sides = []
        for side, cell in zip(FENCE_ARMS, ((x, y, z-1), (x, y, z+1), (x-1, y, z), (x+1, y, z))):
            adjacent = solids.get(cell)
            if adjacent is not None and not adjacent.startswith("minecraft:oak_leaves"):
                sides.append(side + "=true")
        solids[x, y, z] = FENCE + ("[" + ",".join(sides) + "]" if sides else "")
    return RangedScene(solids, ((-24, 24), (98, 108), (-12, 36)))


def make_backend(name, *, seed=0, divergence=1.0, fabric_use_timing=False):
    layout = scene_layout(RANGED_CONTROLS.get(name, name))
    start = layout.robot
    ammo = layout.ranged_ammo or 0
    clock = [100_000_000]
    parameters = NOMINAL
    armor = 0.
    if layout.target_type == SKELETON:
        armor = 1.  # Leather helmet in skeleton_open.
        target = RangedMobSpawn("target", layout.zombie, profile_id=SKELETON, acquire_by_sight=True, aggro=False)
    elif layout.target_type == CREEPER:
        target = CreeperSpawn("target", layout.zombie)
    elif layout.target_type == ZOMBIE:
        armor = 2. + (1. if layout.zombie_gear else 0.)
        health = layout.zombie_health or 20.
        if layout.provoke_target:
            health -= armor_reduced_damage(1., armor)
        target = ZombieSpawn("target", layout.zombie, initial_health=health)
        if layout.stationary_shooter:
            parameters = replace(NOMINAL, movement_speed_attribute=0., speed_blocks_per_tick=0.,
                                 zombie_knockback=NOMINAL.zombie_knockback
                                 * (1. - (layout.target_knockback_resistance or 0.)))
    else:
        target = ZombieSpawn("target", layout.zombie, initial_health=COW_MAX_HEALTH, aggro=False)

    backend_type = PlayerBowBackend
    hotbar = (STONE_SWORD_STACK, BOW) if ammo else (STONE_SWORD_STACK,)
    crossbow_options = {}
    if name in CROSSBOW_SCENES:
        backend_type = PlayerCrossbowBackend
        hotbar = (STONE_SWORD_STACK, *((BOW,) if layout.has_bow else ()),
                  replace(CROSSBOW, charged_projectile_count=int(layout.preloaded)))
        if layout.leader_block_ticks:
            crossbow_options = dict(blocking_leader=(layout.leader.x, layout.leader.y, layout.leader.z),
                                    leader_clear_tick=layout.leader_block_ticks)

    backend = backend_type(
        clock, scene_from_layout(layout), (start.x, start.y, start.z), start.yaw,
        mobs=(target,), hotbar=hotbar,
        ammo=ammo, seed=seed, divergence=divergence, parameters=parameters,
        cow_track="target" if layout.target_type == "minecraft:cow" else None,
        leader_crossing=layout.ranged_leader_crossing, target_armor=armor,
        target_knockback_resistance=layout.target_knockback_resistance or 0.,
        player_attack_speed=STONE_SWORD_SPEED, player_attack_damage=STONE_SWORD_DAMAGE,
        server_aggro_queue=ServerAggroMessageQueue(), fabric_use_timing=fabric_use_timing, **crossbow_options,
    )
    backend.state = replace(backend.state, pitch_radians=math.radians(start.pitch))
    return backend
