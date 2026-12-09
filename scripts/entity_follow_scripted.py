"""Scripted two-client follow runs on the live demo scenes (D170 step 0).

The leader is a second formal client driven by a waypoint script with real
movement input: it walks, jumps up steps and walks off ledges, so the robot
sees genuine airborne phases instead of teleports.  The robot side runs the
exact demo follow path (``LiveRuntime.start_follow`` and ``LiveTask``).

Usage:
  python scripts/entity_follow_scripted.py --scenario stairs_roundtrip [--rounds 2]
Every run writes ``entity-frames.jsonl`` (robot evidence plus leader ground
truth), ``summary.json`` and the server/client logs under one new directory.
"""
from __future__ import annotations

import argparse
from concurrent.futures import ThreadPoolExecutor
from contextlib import ExitStack
from dataclasses import dataclass, replace
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import secrets
import sys
import time
import traceback

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from mc2p.contracts.action import ActionPriorityV0
from mc2p.contracts.action_v1 import ActionIntentV1, LookV1, MovementV1
from mc2p.contracts.behavior import BehaviorProfileV0
from mc2p.contracts.intent_source import ControlFrameProposalV1, OrderedIntentV1, ordered_intent_id
from mc2p.contracts.observation_request_v3 import ObservationRequestV3
from mc2p.motion_nav.hand import CROSSBOW_ITEM
from mc2p.motion_nav.exploration_search import ExplorationSearchWorker
from mc2p.motion_nav.navigation_session import NavigationSessionProfiles
from mc2p.runtime.gc_policy import GcFreezePolicy
from mc2p.runtime.player_runtime_v1 import RuntimeStateV1
from scripts.entity_live_demo import (
    CREEPER, FOLLOWER, LEADER, NS, RANGED_CONTROLS, RANGED_LAYOUTS, RANGED_SCENE_LAYOUTS,
    SCENE_LAYOUTS, SKELETON, ZOMBIE,
    EntityDemoController, LiveRuntime,
    Pose, RobotNeedsReset, RobotRuntimeSealed, Scene, heal, launch_runtime, scene_layout, start_demo_server,
)
from scripts.entity_task_recorder import EntityTaskRecorder, leader_truth
from scripts.fabric_deployment_launch import ROOT, inspect_launch
from scripts.fabric_deployment_sandbox import FIXTURE_ENTITY_TRUTH_FILENAME
from scripts.follow_scenarios import follow_task

NEAR_HORIZONTAL_BLOCKS = 4.0
NEAR_VERTICAL_BLOCKS = 1.0
WAIT_TIMEOUT_TICKS = 600  # 30 s at 20 Hz
LEADER_TURN_DEGREES = 30.0
ARRIVE_BLOCKS = .3


@dataclass(frozen=True)
class Go:
    x: float
    z: float
    sprint: bool = False
    sneak: bool = False
    label: str = ""


@dataclass(frozen=True)
class Wait:
    ticks: int
    label: str = ""


@dataclass(frozen=True)
class UntilNear:
    """Hold still until the robot is near, or until the timeout."""
    label: str
    timeout_ticks: int = WAIT_TIMEOUT_TICKS


@dataclass(frozen=True)
class StartFollow:
    pass


@dataclass(frozen=True)
class StartMelee:
    pass


@dataclass(frozen=True)
class StartEncounter:
    """Start a multi-target melee encounter centered on the robot's current pose."""
    entity_types: frozenset[str] = frozenset(("minecraft:zombie",))
    radius_blocks: float = 35.0

    def __post_init__(self):
        object.__setattr__(self, "entity_types", frozenset(self.entity_types))


@dataclass(frozen=True)
class UntilTaskEnd:
    """Hold still until the task ends (melee: target dead), or until the timeout."""
    label: str
    timeout_ticks: int = WAIT_TIMEOUT_TICKS


@dataclass(frozen=True)
class Server:
    """Run fixture commands on the server (e.g. remove a bridge)."""
    commands: tuple[str, ...]
    label: str = ""


@dataclass(frozen=True, kw_only=True)
class StartMixedEncounter(StartEncounter):
    spawn: Server


@dataclass(frozen=True)
class UntilRobotIn:
    """Hold still until the robot's feet are inside a box, or until the timeout."""
    box: tuple[float, float, float, float, float, float]  # min x, y, z, max x, y, z
    label: str
    timeout_ticks: int = WAIT_TIMEOUT_TICKS


@dataclass(frozen=True)
class UntilPlaced:
    """Hold still until the robot has confirmed this many terrain changes."""
    count: int
    label: str
    timeout_ticks: int = WAIT_TIMEOUT_TICKS


# Stairs layout: platform top y=104 spans x[-2,7) z[4,11); stairs climb +z on
# x[4,7) from z=1 (top 101) to z=4 (top 104).  The robot starts under the
# platform and the leader on top of it at the same XZ, as in the live demo.
# The grass floor spans x,z in [-12, 13); every waypoint stays inside it.
SCENARIOS = {
    "stairs_roundtrip": ("stairs", (
        StartFollow(),
        UntilNear("robot_reaches_platform", 900),
        Wait(20),
        Go(-3.2, 6.5, label="jump_off_west"),
        Go(-4.5, 3.0),
        UntilNear("robot_down_after_west_jump"),
        Go(5.5, -1.0, label="walk_to_stairs"),
        Go(5.5, 5.2, label="climb_stairs"),
        Go(2.5, 8.5),
        UntilNear("robot_up_again"),
        Wait(20),
        Go(2.5, 11.7, label="jump_off_south"),
        Go(2.5, 12.4),
        UntilNear("robot_down_after_south_jump"),
        Go(-6.0, 12.5, label="cross_view_west"),
        Go(-6.0, -4.0, label="cross_view_north"),
        Go(8.5, -4.0, label="cross_view_east"),
        UntilNear("robot_after_cross"),
        Go(5.5, -1.0),
        Go(5.5, 5.2, label="climb_stairs_2"),
        Go(0.5, 7.5),
        UntilNear("robot_up_third"),
        Go(-3.2, 7.5, label="jump_off_west_2"),
        Go(-3.5, 9.5),
        Go(6.5, 12.5, label="walk_away_during_descent"),
        UntilNear("robot_after_moving_landing"),
        Wait(40, label="settle"),
    )),
    "flat_walk": ("flat", (
        StartFollow(),
        Wait(40),
        Go(0.5, 11.5, label="walk_south"),
        Go(10.5, 11.5, label="walk_east"),
        UntilNear("robot_after_walk"),
        Go(-8.5, 0.5, sprint=True, label="sprint_away"),
        UntilNear("robot_after_sprint"),
        Wait(40, label="settle"),
    )),
    "corner_loss": ("corner", (
        StartFollow(),
        UntilNear("robot_near_start", 300),
        Go(9.5, 5.5, label="around_wall_east"),
        Go(9.5, -2.5, label="behind_wall"),
        Go(4.5, -2.5),
        UntilNear("robot_after_wall"),
        Go(9.5, -2.5, sneak=True, label="sneak_behind_wall"),
        Go(9.5, 10.5, sneak=True),
        UntilNear("robot_after_sneak", 900),
        Wait(40, label="settle"),
    )),
    # D172: static terrain scenes (leader already across) and one dynamic bridge.
    "terrain_gap": ("gap", (
        StartFollow(),
        UntilNear("robot_across_gap", 900),
        Wait(40, label="settle"),
    )),
    "terrain_plateau": ("plateau", (
        StartFollow(),
        UntilNear("robot_on_plateau", 900),
        Wait(40, label="settle"),
    )),
    "terrain_sealed_nodig": ("sealed", (
        StartFollow(),
        Wait(300, label="wait_outside"),
    )),
    "terrain_sealed_dig": ("sealed", (
        StartFollow(),
        UntilRobotIn((3, 100.5, 3, 8, 102, 8), "robot_inside_box", 900),
        Wait(40, label="settle"),
    )),
    "terrain_bridge_removed": ("bridge", (
        StartFollow(),
        UntilRobotIn((-12, 98, -2.0, 12, 108, 12), "robot_near_bridge", 400),
        Server(("fill 0 102 2 0 102 5 minecraft:air",), label="remove_bridge"),
        UntilPlaced(1, "robot_first_block", 600),
        Go(8.5, 9.5, label="leader_walks_east"),
        UntilNear("robot_after_leader_moved", 900),
        Wait(40, label="settle"),
    )),
    "terrain_melee_plateau": ("zombie_plateau", (
        StartMelee(),
        UntilTaskEnd("zombie_killed", 900),
    )),
    "melee_duel_sword": ("zombie_duel", (
        StartMelee(),
        UntilTaskEnd("zombie_killed", 1200),
    )),
    "melee_duel_axe": ("zombie_duel_axe", (
        StartMelee(),
        UntilTaskEnd("zombie_killed", 1200),
    )),
    "melee_weapon_choice": ("zombie_weapon_choice", (
        StartMelee(),
        UntilTaskEnd("zombie_killed", 900),
    )),
    "melee_cow_flat": ("cow_flat", (
        StartMelee(),
        UntilTaskEnd("cow_killed", 900),
    )),
    "melee_cow_pen": ("cow_pen", (
        StartMelee(),
        UntilTaskEnd("cow_killed", 900),
    )),
    "melee_cow_meadow": ("cow_meadow", (
        StartMelee(),
        UntilTaskEnd("cow_killed", 1200),
    )),
    "melee_cow_hill": ("cow_hill", (
        StartMelee(),
        UntilTaskEnd("cow_killed", 1200),
    )),
    "melee_cow_grove": ("cow_grove", (
        StartMelee(),
        UntilTaskEnd("cow_killed", 1200),
    )),
    "melee_cow_meadow_fist": ("cow_meadow_fist", (
        StartMelee(),
        UntilTaskEnd("cow_killed", 1800),
    )),
    "melee_cow_hill_fist": ("cow_hill_fist", (
        StartMelee(),
        UntilTaskEnd("cow_killed", 1800),
    )),
    "melee_cow_grove_fist": ("cow_grove_fist", (
        StartMelee(),
        UntilTaskEnd("cow_killed", 1800),
    )),
    # D174 two-zombie encounters on the 49x49 duel floor.
    "melee_pair_front": ("zombie_pair_front", (
        StartEncounter(frozenset({"minecraft:zombie"}), 35.0),
        UntilTaskEnd("encounter_complete", 1200),
    )),
    "melee_pair_flank": ("zombie_pair_flank", (
        StartEncounter(frozenset({"minecraft:zombie"}), 35.0),
        UntilTaskEnd("encounter_complete", 1200),
    )),
    "melee_pair_staggered": ("zombie_pair_staggered", (
        StartEncounter(frozenset({"minecraft:zombie"}), 35.0),
        UntilTaskEnd("encounter_complete", 1200),
    )),
    "melee_pair_corner": ("zombie_pair_corner", (
        StartEncounter(frozenset({"minecraft:zombie"}), 35.0),
        UntilTaskEnd("encounter_complete", 1200),
    )),
    "melee_pair_rear": ("zombie_pair_rear", (
        StartEncounter(frozenset({"minecraft:zombie"}), 35.0),
        UntilTaskEnd("encounter_complete", 1200),
    )),
    "melee_pair_side": ("zombie_pair_side", (
        StartEncounter(frozenset({"minecraft:zombie"}), 35.0),
        UntilTaskEnd("encounter_complete", 1200),
    )),
    "melee_pair_front_edge": ("zombie_pair_front_edge", (
        StartEncounter(frozenset({"minecraft:zombie"}), 35.0),
        UntilTaskEnd("encounter_complete", 1200),
    )),
    **{
        f"melee_creeper_{variant}": (f"creeper_{variant}", (
            StartEncounter(frozenset({CREEPER}), 35.0),
            UntilTaskEnd("encounter_complete", 1200),
        ))
        for variant in ("open", "wall", "late", "griefing", "pair_behind", "silent_arrival", "behind_approach")
    },
    **{
        f"melee_skeleton_{variant}": (f"skeleton_{variant}", (
            StartEncounter(frozenset({SKELETON}), 35.0),
            UntilTaskEnd("encounter_complete", 1200),
        ))
        for variant in ("open", "cover", "cover_between", "cover_offline", "cover_stationary", "cover_natural", "shield")
    },
    "ledge_steps": ("ledge", (
        StartFollow(),
        UntilNear("robot_near_start", 300),
        Go(0.5, -4.5, label="step_down_ledge"),
        UntilNear("robot_after_step_down"),
        Go(0.5, 4.5, label="step_up_ledge"),
        UntilNear("robot_after_step_up"),
        Wait(40, label="settle"),
    )),
}

SCENARIOS["melee_duel_noise"] = ("duel_noise", SCENARIOS["melee_duel_sword"][1])
SCENARIOS["follow_unseen_zombie"] = ("follow_unseen_zombie", SCENARIOS["flat_walk"][1])
SCENARIOS["melee_creeper_shield_late"] = ("creeper_shield_late", SCENARIOS["melee_creeper_late"][1])
SCENARIOS["melee_zombie_shield"] = ("zombie_shield", SCENARIOS["melee_duel_sword"][1])

RANGED_SCENARIOS = {name: SCENARIOS[name] for name in RANGED_CONTROLS}
for _name in RANGED_LAYOUTS:
    _type = scene_layout(_name).target_type
    _start = StartMelee() if _type == "minecraft:cow" else StartEncounter(frozenset((_type,)))
    _plan = (_start, UntilTaskEnd("target_killed", 1200))
    for _suffix in ("", "_with_bow"):
        _variant = _name + _suffix
        RANGED_SCENARIOS[_variant] = (_variant, _plan)
for _name in RANGED_CONTROLS:
    _variant = _name + "_with_bow"
    RANGED_SCENARIOS[_variant] = (_variant, SCENARIOS[_name][1])


@dataclass(frozen=True)
class CrossbowScene(Scene):
    has_bow: bool = False
    preloaded: bool = False
    leader_block_ticks: int = 0

    @property
    def crossbow_slot(self) -> int:
        return 2 if self.has_bow else 1

    def melee_equipment_commands(self):
        crossbow = CROSSBOW_ITEM
        if self.preloaded:
            crossbow += '[minecraft:charged_projectiles=[{id:"minecraft:arrow",count:1}]]'
        return (
            f"item replace entity {FOLLOWER} hotbar.0 with {self.melee_weapon}",
            *((f"item replace entity {FOLLOWER} hotbar.1 with minecraft:bow",) if self.has_bow else ()),
            f"item replace entity {FOLLOWER} hotbar.{self.crossbow_slot} with {crossbow}",
            f"item replace entity {FOLLOWER} inventory.0 with minecraft:arrow {self.ranged_ammo}",
        )


CROSSBOW_SCENES = {
    "crossbow_pillar": CrossbowScene(**(vars(scene_layout("ranged_pillar")) | {"ranged_ammo": 16})),
    "crossbow_pillar_loaded_with_bow": CrossbowScene(
        **(vars(scene_layout("ranged_pillar_with_bow")) | {"has_bow": True, "preloaded": True}),
    ),
    "crossbow_leader_crossing_loaded": CrossbowScene(
        **(vars(scene_layout("ranged_leader_crossing_with_bow")) | {
            "has_bow": True, "preloaded": True, "leader_block_ticks": 12,
            # Start with a grounded leader in the arc, then clear the line before the fight ends.
            "leader": Pose(.5, 100., 1.5, 0), "leader_mode": "survival", "ranged_leader_crossing": False,
        }),
    ),
}
for _name in ("melee_duel_sword", "melee_skeleton_open"):
    CROSSBOW_SCENES[_name + "_with_crossbow"] = CrossbowScene(
        **(vars(scene_layout(RANGED_CONTROLS[_name])) | {"ranged_ammo": 16, "preloaded": True}),
    )
# Same registry as the D178 bow scenes, so the legacy SCENE_LAYOUTS byte baselines stay unchanged.
RANGED_SCENE_LAYOUTS.update(CROSSBOW_SCENES)
for _name, _layout in CROSSBOW_SCENES.items():
    if _name.endswith("_with_crossbow"):
        _plan = SCENARIOS[_name.removesuffix("_with_crossbow")][1]
    else:
        _plan = RANGED_SCENARIOS["ranged_pillar"][1]
    if _layout.leader_block_ticks:
        _clear_pose = scene_layout("ranged_leader_crossing").leader
        _plan = (
            _plan[0], Wait(_layout.leader_block_ticks, "leader_blocks_shot"),
            Server((_clear_pose.teleport(LEADER),), "leader_clears_shot"), _plan[-1],
        )
    RANGED_SCENARIOS[_name] = (_name, _plan)

MIXED_SPAWNS = {
    "mix_2z1s": ((ZOMBIE, -1.8, 4.2), (ZOMBIE, 2.3, 6.5), (SKELETON, 0., 11.)),
    "mix_z_creeper": ((ZOMBIE, -1.4, 4.8), (CREEPER, 2., 6.)),
    "mix_zsc": ((ZOMBIE, -1.6, 5.), (SKELETON, 1.8, 10.), (CREEPER, 2.8, 5.8)),
    "mix_cover": ((ZOMBIE, 0., 6.), (SKELETON, 0., 11.)),
    "mix_open": ((ZOMBIE, 4., 6.), (SKELETON, 0., 11.)),
    "mix_unauth": ((ZOMBIE, -1., 5.), (SKELETON, 1.8, 9.)),
}
MIXED_NO_RETALIATION = frozenset({"mix_cover", "mix_open"})
MIXED_AUTHORIZATION = {
    name: frozenset({ZOMBIE} if name == "mix_unauth" else {kind for kind, _, _ in spawns})
    for name, spawns in MIXED_SPAWNS.items()
}

def _mixed_plan(name, spawns):
    scene = SCENE_LAYOUTS["skeleton_open"]
    commands = ["time set midnight"]
    if name in MIXED_NO_RETALIATION:
        # Allies won't start RevengeGoal. Ordinary arrows can still hit them.
        commands.extend(("team add mc2p_cover", "team modify mc2p_cover friendlyFire true"))
    for kind, x, z in spawns:
        template = replace(scene, target_type=kind, zombie_gear=False,
                           target_nbt=scene.target_nbt if kind == SKELETON else "")
        command = template._summon_one((scene.robot.x + x, scene.robot.y, scene.robot.z + z))
        if name in MIXED_NO_RETALIATION:
            command = command[:-1] + ',Team:"mc2p_cover"}'
        commands.append(command)
    return ("skeleton_open", (
        StartMixedEncounter(MIXED_AUTHORIZATION[name], spawn=Server(tuple(commands), "spawn_mixed_enemies")),
        UntilTaskEnd("encounter_complete", 600),
    ))


MIXED_SCENARIOS = {name: _mixed_plan(name, spawns) for name, spawns in MIXED_SPAWNS.items()}

RETREAT_FLOOR = ((-36, 36), (99, 104), (-72, 36))
_ZOMBIE_PACK = tuple((ZOMBIE, x, z) for x, z in (
    (-.6, 1.2), (.6, 1.2), (-1.35, .9), (1.35, .9), (-1.9, .7), (1.9, .7),
))
_DUEL_SPAWNS = ((ZOMBIE, -.6, 3.0), (ZOMBIE, .6, 3.0))
RETREAT_SCENARIOS = {
    "strategy_low_health_duel": (8., _DUEL_SPAWNS[:1], "won"),
    "strategy_low_health_zombie_close": (8., ((ZOMBIE, .3, 1.2),), "won"),
    "strategy_low_health_mixed": (8., (*_ZOMBIE_PACK[:4], (SKELETON, 0., 8.)), "disengaged"),
    "strategy_six_zombies": (20., _ZOMBIE_PACK, "disengaged"),
    "strategy_two_zombies": (20., _DUEL_SPAWNS, "won"),
    "strategy_evade": (20., _DUEL_SPAWNS[:1], "idle"),
    # T420: open ground, ranged-only loss; retreating does not reduce exposure, so finish it.
    "strategy_low_health_skeleton": (9., ((SKELETON, 0., 6.),), "won"),
}


def _retreat_plan(name, fixture):
    health, spawns, outcome = fixture
    scene = SCENE_LAYOUTS["skeleton_open"]
    entities = frozenset(kind for kind, _, _ in spawns) if outcome != "idle" else frozenset()
    commands = ["time set midnight"]
    for kind, x, z in spawns:
        template = replace(scene, target_type=kind, zombie_gear=False,
                           target_nbt=scene.target_nbt if kind == SKELETON else "")
        commands.append(template._summon_one((scene.robot.x + x, scene.robot.y, scene.robot.z + z)))
    if health < 20:
        commands.insert(1, f"damage {FOLLOWER} {20 - health:g} minecraft:generic")
    xs, ys, zs = RETREAT_FLOOR
    floor = f"fill {xs[0]} {ys[0]} {zs[0]} {xs[1]} {ys[0]} {zs[1]} minecraft:grass_block"
    return ("skeleton_open", (
        Server((floor,), "retreat_arena_floor"),
        StartMixedEncounter(entities, spawn=Server(tuple(commands), name)),
        UntilTaskEnd(outcome, 600),
    ))


STRATEGY_FIXTURES = {name: _retreat_plan(name, fixture) for name, fixture in RETREAT_SCENARIOS.items()}

SCENARIO_OPTIONS = {
    "terrain_sealed_dig": dict(follow_terrain="place_dig"),
    "terrain_melee_plateau": dict(melee_terrain="place"),
}


def _yaw_to(own, x, z):
    return math.degrees(math.atan2(-(x - own.position.x), z - own.position.z))


def _wrap(value):
    return (value + 180.) % 360. - 180.


class ScriptedLeader:
    """Own one ordered input source on the leader's formal Runtime."""

    def __init__(self, runtime):
        self.runtime = runtime
        self.source = runtime.register_ordered_source("scripted-leader")
        self.sequence = 0

    def proposal(self, step, deadline_ns):
        own = self.runtime.observation.self_state.value
        request = ObservationRequestV3("navigation_v1")
        movement, look = MovementV1(), LookV1(0., max(-10., min(10., -own.pitch_degrees)))
        if isinstance(step, Go):
            error = _wrap(_yaw_to(own, step.x, step.z) - own.yaw_degrees)
            look = LookV1(max(-LEADER_TURN_DEGREES, min(LEADER_TURN_DEGREES, error)), look.pitch_delta_degrees)
            if abs(error) < 60.:
                blocked = own.horizontal_collision and own.is_on_ground and not step.sneak
                movement = MovementV1(forward=1, jump=blocked, sprint=step.sprint and abs(error) < 20.,
                                      sneak=step.sneak)
        self.sequence += 1
        now = time.perf_counter_ns()
        intent = ActionIntentV1(
            ordered_intent_id(self.source, self.sequence), self.source.source_id,
            self.runtime.observation.episode_id, self.runtime.observation.sequence_id,
            ActionPriorityV0.TASK, now, min(deadline_ns, now + 250_000_000),
            movement=movement, look=look, valid_for_ticks=1,
        )
        return ControlFrameProposalV1((OrderedIntentV1(self.source, self.sequence, intent),), request)

    def step(self, step, deadline_ns):
        proposal = self.proposal(step, deadline_ns)
        return self.runtime.control_frame(follow_task(deadline_ns), BehaviorProfileV0(), deadline_ns,
                                          proposals=(proposal,))

    def arrived(self, step):
        own = self.runtime.observation.self_state.value
        return math.hypot(own.position.x - step.x, own.position.z - step.z) <= ARRIVE_BLOCKS


def _near(robot_runtime, leader_runtime):
    robot = robot_runtime.observation.self_state.value
    leader = leader_runtime.observation.self_state.value
    if robot is None or leader is None or not leader.is_on_ground:
        return False
    return (math.hypot(robot.position.x - leader.position.x, robot.position.z - leader.position.z)
            <= NEAR_HORIZONTAL_BLOCKS and abs(robot.position.y - leader.position.y) <= NEAR_VERTICAL_BLOCKS)


def run_scenario(name, run_dir, timeout_seconds):
    scene_name, plan = (SCENARIOS | MIXED_SCENARIOS | STRATEGY_FIXTURES | RANGED_SCENARIOS)[name]
    layout = scene_layout(scene_name)
    run_dir.mkdir(parents=True, exist_ok=False)
    log_file = (run_dir / "run.log").open("a", encoding="utf-8", newline="\n")

    def log(message):
        stamp = datetime.now(timezone.utc).isoformat(timespec="milliseconds")
        print(f"{stamp} {message}", file=log_file, flush=True)

    deadline = time.perf_counter_ns() + timeout_seconds * NS
    summary = dict(scenario=name, scene=name if name in MIXED_SCENARIOS else scene_name,
                   server_aggro=True, phases=[], outcome="error")
    with ExitStack() as stack:
        stack.callback(log_file.close)
        robot_recipe = ROOT / "deployment/fabric-observation-probe/build/launch/client-launch.json"
        server_recipe = ROOT / "deployment/fabric-c1-fixture-server/build/launch/server-launch.json"
        launch = json.loads(robot_recipe.read_text("utf-8"))
        inspect_launch(launch)
        profiles = NavigationSessionProfiles.load(ROOT / "config/motion-navigation")
        try:
            server, console, port = start_demo_server(stack, run_dir, deadline, server_recipe)
            log("server ready server_aggro=on")
            session = secrets.token_hex(8)
            robot_runtime, _, sources, backend = launch_runtime(
                stack, launch, run_dir / FOLLOWER, server, port, session, deadline, timeout_seconds, log)
            leader_runtime, _, _, _ = launch_runtime(
                stack, launch, run_dir / LEADER, server, port, session + "-leader", deadline,
                timeout_seconds, log, username=LEADER)
            log("clients ready")
            worker = ExplorationSearchWorker()
            stack.callback(worker.close)
            worker.start()
            gc_policy = stack.enter_context(GcFreezePolicy())
            live = LiveRuntime(robot_runtime, profiles, worker, gc_policy, sources, backend,
                               **SCENARIO_OPTIONS.get(name, {}))
            controller = EntityDemoController(live, console, scene_name, log=log)
            stack.callback(controller.close)
            recorder = EntityTaskRecorder(
                run_dir / "entity-frames.jsonl",
                leader_name=LEADER,
                truth_path=run_dir / "server" / FIXTURE_ENTITY_TRUTH_FILENAME,
                record_applied_movement=layout.target_type == CREEPER,
            )
            stack.callback(recorder.close)
            live.strategy_record = recorder.strategy_record
            live.strategy_context = {"run": run_dir.name, "scene": name}
            log(f"strategy_decisions={recorder.strategy_path.name}")
            leader = ScriptedLeader(leader_runtime)
            executor = stack.enter_context(ThreadPoolExecutor(max_workers=1))
            hold = Wait(1)
            setup = time.perf_counter_ns() + 60 * NS
            # The leader client must keep stepping while the robot prepares the scene.
            leader.step(hold, setup)
            controller.reset_scene(scene_name, setup)
            console.apply((heal(LEADER), layout.leader.teleport(LEADER)), setup)
            for _ in range(10):
                leader.step(hold, setup)
            log(f"scene ready scene={scene_name}")
            summary["outcome"] = _run_plan(plan, controller, live, leader, executor, recorder, log, deadline, summary)
        except Exception:
            summary["error"] = traceback.format_exc()
            log("exception\n" + summary["error"])
        finally:
            (run_dir / "summary.json").write_text(json.dumps(summary, indent=2), encoding="utf-8", newline="\n")
    return summary


def apply_scene_setup_step(step, controller, deadline, *, record_ranged=False, leader_mode=None):
    """Apply a fixture step that needs neither a scripted leader nor a wait."""
    leader = {} if leader_mode is None else {"leader_mode": leader_mode}
    # Old scripted-plan fakes predate ranged recording; pass it only when a ranged scene asks.
    ranged = {"record_ranged": True} if record_ranged else {}
    if isinstance(step, Server):
        controller.server.apply(step.commands, deadline)
    elif isinstance(step, StartMelee):
        controller._start_melee(deadline, **ranged, **leader)
    elif isinstance(step, StartMixedEncounter):
        controller._start_encounter(step.entity_types, step.radius_blocks, deadline,
                                    summon_commands=step.spawn.commands, **leader)
    elif isinstance(step, StartEncounter):
        controller._start_encounter(step.entity_types, step.radius_blocks, deadline,
                                    **ranged, **leader)
    else:
        return False
    return True


def _run_plan(plan, controller, live, leader, executor, recorder, log, deadline, summary):
    index, step_ticks = 0, 0
    phase_started = None
    creeper_encounter = False
    record_ranged = summary.get("scenario") in RANGED_SCENARIOS
    crossbow_scene = CROSSBOW_SCENES.get(summary.get("scenario"))

    def sample_crossbow():
        observation = live.runtime.observation
        inventory = observation.inventory.value
        if inventory is not None:
            recorder.event(
                "crossbow_state", world_tick=observation.world_time_ticks.value,
                charges={str(slot): stack.charged_projectile_count for slot, stack in enumerate(inventory.main[:9])
                         if stack.item_id == CROSSBOW_ITEM},
            )

    if record_ranged:
        summary["ranged_deadline_ticks"] = next(step.timeout_ticks for step in plan if isinstance(step, UntilTaskEnd))
        if crossbow_scene is not None:
            summary["ranged_crossbow_slot"] = crossbow_scene.crossbow_slot
            summary["ranged_leader_blocks_at_start"] = bool(crossbow_scene.leader_block_ticks)
    while index < len(plan):
        if time.perf_counter_ns() >= deadline:
            return "timeout"
        step = plan[index]
        if isinstance(step, StartFollow):
            controller.server.apply((f"gamemode survival {LEADER}", heal(LEADER)), deadline)
            controller.task = live.start_follow(controller.distance)
            recorder.event("phase", label="start_follow")
            log("follow started")
            index += 1
            continue
        if apply_scene_setup_step(step, controller, deadline, record_ranged=record_ranged):
            if crossbow_scene is not None and isinstance(step, (StartMelee, StartEncounter)):
                sample_crossbow()
            if isinstance(step, StartMelee):
                recorder.event("phase", label="start_melee")
                log("melee started")
            elif isinstance(step, StartEncounter):
                recorder.event("phase", label="start_encounter",
                               entity_types=sorted(step.entity_types),
                               radius_blocks=step.radius_blocks)
                log("encounter started")
                creeper_encounter = CREEPER in step.entity_types
                if creeper_encounter or isinstance(step, StartMixedEncounter):
                    recorder.sample(live.runtime, controller.task, leader_truth=leader_truth(leader.runtime))
            else:
                recorder.event("phase", label=step.label or "server")
                log(f"server step {step.label}")
            index += 1
            continue
        frame_deadline = min(deadline, time.perf_counter_ns() + NS)
        # The controller drops a terminal task in the same tick; keep it for UntilTaskEnd.
        started_task = controller.task
        pending = executor.submit(leader.step, step, frame_deadline)
        failure = None
        try:
            controller.tick(frame_deadline)
        except (RobotNeedsReset, RobotRuntimeSealed) as error:
            failure = error
        pending.result(timeout=5)
        if failure is not None or live.runtime.state is not RuntimeStateV1.READY:
            recorder.event("robot_failure", reason=repr(failure))
            return "robot_failure"
        task = controller.task if controller.task is not None else started_task
        recorder.sample(live.runtime, task, leader_truth=leader_truth(leader.runtime))
        if record_ranged:
            summary["ranged_last_world_tick"] = live.runtime.observation.world_time_ticks.value
            if crossbow_scene is not None:
                sample_crossbow()
        if isinstance(step, UntilTaskEnd):
            if creeper_encounter and controller.task is None and (task is None or not task.terminal):
                recorder.event("robot_failure", reason=controller.reason)
                return "robot_failure"
            step_ticks += 1
            if step_ticks == 1:
                phase_started = time.perf_counter_ns()
            ended = task is not None and task.terminal
            if step.label == "idle" and task is not None:
                report = task.driver.report
                ended = report.reason == "idle" and task.driver.encounter_outcome == "disengaged"
            if ended or step_ticks >= step.timeout_ticks:
                status = None if task is None else task.status()
                reached = ended and status is not None and str(status.get("state")).lower().endswith("complete")
                if step.label in {"won", "disengaged", "idle"}:
                    reached = ended and status is not None and (
                        status.get("reason") == "idle" if step.label == "idle"
                        else status.get("outcome") == step.label
                    )
                summary["phases"].append(dict(
                    label=step.label, reached=reached, ticks=step_ticks,
                    seconds=round((time.perf_counter_ns() - phase_started) / 1e9, 2),
                    status={k: str(v) for k, v in (status or {}).items()}))
                recorder.event("phase_result", label=step.label, reached=reached, ticks=step_ticks)
                log(f"{step.label} reached={reached} ticks={step_ticks} status={status}")
                summary["terrain"] = _terrain_counts(task)
                index += 1
                step_ticks = 0
            continue
        if task is None or task.terminal:
            recorder.event("follow_ended")
            log("follow ended unexpectedly")
            return "follow_ended"
        step_ticks += 1
        done = False
        if isinstance(step, Go):
            done = leader.arrived(step) or step_ticks > 400
            if step.label and step_ticks == 1:
                recorder.event("phase", label=step.label)
        elif isinstance(step, Wait):
            done = step_ticks >= step.ticks
        elif isinstance(step, (UntilRobotIn, UntilPlaced)):
            if step_ticks == 1:
                phase_started = time.perf_counter_ns()
                recorder.event("phase", label="wait:" + step.label)
            if isinstance(step, UntilRobotIn):
                position = live.runtime.observation.self_state.value.position
                low, high = step.box[:3], step.box[3:]
                reached = all(lo <= v <= hi for lo, v, hi in zip(
                    low, (position.x, position.y, position.z), high))
            else:
                reached = _terrain_counts(task)["confirmed"] >= step.count
            if reached or step_ticks >= step.timeout_ticks:
                elapsed = (time.perf_counter_ns() - phase_started) / 1e9
                summary["phases"].append(dict(label=step.label, reached=reached, seconds=round(elapsed, 2),
                                              ticks=step_ticks))
                recorder.event("phase_result", label=step.label, reached=reached, ticks=step_ticks)
                log(f"{step.label} reached={reached} ticks={step_ticks}")
                done = True
        elif isinstance(step, UntilNear):
            if step_ticks == 1:
                phase_started = time.perf_counter_ns()
                recorder.event("phase", label="wait:" + step.label)
            near = _near(live.runtime, leader.runtime)
            if near or step_ticks >= step.timeout_ticks:
                elapsed = (time.perf_counter_ns() - phase_started) / 1e9
                summary["phases"].append(dict(label=step.label, reached=near, seconds=round(elapsed, 2),
                                              ticks=step_ticks))
                recorder.event("phase_result", label=step.label, reached=near, ticks=step_ticks)
                log(f"{step.label} reached={near} ticks={step_ticks}")
                done = True
        if done:
            index += 1
            step_ticks = 0
        summary["terrain"] = _terrain_counts(task)
    return "completed"


def _terrain_counts(task):
    reach = getattr(getattr(task, "driver", None), "reach", None)
    if reach is None:
        return dict(placements=0, minings=0, confirmed=0, dispatches=0)
    placements, minings = reach.confirmed_placements, reach.confirmed_minings
    return dict(placements=placements, minings=minings, confirmed=placements + minings,
                dispatches=len(reach.terrain_dispatches))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scenario", choices=sorted(SCENARIOS.keys() | MIXED_SCENARIOS.keys()
                                                    | STRATEGY_FIXTURES.keys() | RANGED_SCENARIOS.keys()),
                        action="append", required=True)
    parser.add_argument("--rounds", type=int, default=1)
    parser.add_argument("--timeout-seconds", type=int, default=420)
    parser.add_argument("--out", type=Path, default=ROOT / "artifacts/entity-follow-scripted")
    args = parser.parse_args()
    batch = args.out / (datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ") + "-" + secrets.token_hex(3))
    results = []
    for round_index in range(args.rounds):
        for name in args.scenario:
            run_dir = batch / f"{name}-r{round_index + 1}"
            summary = run_scenario(name, run_dir, args.timeout_seconds)
            results.append(dict(run=str(run_dir), outcome=summary["outcome"], phases=summary["phases"]))
            print(json.dumps(results[-1]), flush=True)
    (batch / "batch.json").write_text(json.dumps(results, indent=2), encoding="utf-8", newline="\n")
    print(f"batch={batch}", flush=True)


if __name__ == "__main__":
    main()
