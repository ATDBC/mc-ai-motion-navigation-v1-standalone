"""Small safe-travel fixtures and episode metrics (TEST_ORACLE stays here).

The actor receives HostileMobBackend.observation(), including only filtered
vision and typed server-aggro facts. oracle_frames and scenario setup are test
evidence, never navigation observations. No monster pathfinding is added.
"""
from __future__ import annotations

from dataclasses import asdict, dataclass, replace
from collections import Counter
import math

from mc2p.contracts.action_v1 import MovementV1
from tests.sim.backend import Scene
from tests.sim.hostile_mobs import HostileMobBackend, NOMINAL, ZombieSpawn, _box
from tests.sim.server_aggro import ServerAggroMessageQueue


@dataclass(frozen=True, slots=True)
class SafeTravelScenario:
    name: str
    approach: str = "rear"
    first_hit_body: str = "ground"
    variant: int = 0
    spawn_tick: int = 2
    start: tuple[float, float, float] = (.5, 64., .5)
    goal: tuple[float, float, float] = (.5, 64., 18.5)
    zombie_position: tuple[float, float, float] = (.5, 64., -.7)
    wall: bool = False
    aggro: bool = True
    initial_air_height: float = .75
    initial_vertical_velocity: float = -.025
    layout: str = "open"
    extra_spawns: tuple[tuple[int, ZombieSpawn], ...] = ()

    def __post_init__(self):
        if self.approach not in {"rear", "side"}:
            raise ValueError("approach must be rear or side")
        if self.first_hit_body not in {"ground", "air"}:
            raise ValueError("first_hit_body must be ground or air")
        if self.spawn_tick < 2:
            raise ValueError("backend starts at movement tick 1; spawn_tick must be >=2")
        if self.layout not in {"open", "finite_wall", "closed_wall"}:
            raise ValueError("unsupported safe-travel layout")
        if any(tick < 2 for tick, _ in self.extra_spawns):
            raise ValueError("additional spawn ticks must be >=2")


def scenario_variants(approach="rear", first_hit_body="ground", *, wall=False, count=20):
    """Distinct paired geometries/times, not repetitions of one replay seed."""
    result = []
    for index in range(count):
        x = .38 + .06 * (index % 5)
        z = .38 + .065 * (index // 5)
        spawn_tick = 2 + index % (3 if first_hit_body == "air" else 4)
        if approach == "rear":
            mob = (x + .025 * ((index % 3) - 1), 64., z - (1.02 + .045 * (index % 7)))
        else:
            mob = (x + 1.03 + .04 * (index % 6), 64., z - .12 - .025 * (index % 4))
        name = f"{'wall' if wall else 'open'}-{approach}-{first_hit_body}-{index:02d}"
        result.append(SafeTravelScenario(name, approach, first_hit_body, index, spawn_tick,
            (x, 64., z), (x, 64., 18.5), mob, wall))
    return tuple(result)


TRAVEL_EXPERIMENT_SCENARIOS = (
    "no_mob", "rear_pursuer", "side_intercept", "two_mobs", "finite_wall",
    "closed_wall", "cold_start", "new_mob", "hit_landing",
)

# 待实验校准；先让导航真实获选，再由定时生成的怪物造成首击。
HIT_LANDING_SPAWN_TICK = 8
HIT_LANDING_MOB_START_Z_OFFSET = -.1


def travel_experiment_variants(kind, *, count=20):
    """Paired initial geometry and spawn schedule for experiment one.

    All setup remains TEST_ORACLE. No live monster state is passed to actors.
    Side interception gives the initial table time to arrive; cold_start puts
    the same type of challenge at tick two before the first table is ready.
    """
    if kind not in TRAVEL_EXPERIMENT_SCENARIOS:
        raise ValueError(kind)
    result = []
    for index in range(count):
        x, z = .38+.06*(index % 5), .38+.065*(index // 5)
        spawn = 2+index % 4
        mob = (x, 64., z-3.2-.04*(index % 3))
        changes = {}
        if kind in {"side_intercept", "two_mobs", "new_mob"}:
            spawn = 8+index % 4
            mob = (x+4.+.06*(index % 3), 64., z+7.+.05*(index % 4))
        if kind == "two_mobs":
            changes["extra_spawns"] = ((spawn, ZombieSpawn("second", (x-3.8, 64., z+10.))),)
        if kind == "new_mob":
            changes["extra_spawns"] = ((30+index % 5,
                ZombieSpawn("newcomer", (x-3., 64., z+10.))),)
        if kind in {"finite_wall", "closed_wall"}:
            changes["layout"] = kind
            mob = (3.45+.03*(index % 3), 64., z+(5. if kind == "finite_wall" else .1))
        if kind == "cold_start":
            mob = (x+2.6+.04*(index % 3), 64., z+1.2)
        if kind == "hit_landing":
            # Same fixed spawn for both groups. No body, damage or impulse is
            # injected: the existing mob attack lifts a grounded moving body.
            spawn = HIT_LANDING_SPAWN_TICK
            mob = (x+.025*((index % 3)-1), 64., z+HIT_LANDING_MOB_START_Z_OFFSET)
        result.append(SafeTravelScenario(f"{kind}-{index:02d}", variant=index,
            spawn_tick=spawn, start=(x, 64., z), goal=(x, 64., 18.5),
            zombie_position=mob, **changes))
    return tuple(result)


def flat_scene(*, wall=False, layout="open"):
    solids = {(x, 63, z): "minecraft:stone"
              for x in range(-16, 17) for z in range(-8, 25)}
    if wall:
        # A closed end and both side walls: the target is beyond the closed end.
        # The rear is open, but a pursuer there blocks the attempted +Z escape.
        solids.update({(x, y, 2): "minecraft:stone"
                       for x in range(-1, 3) for y in range(64, 68)})
        solids.update({(x, y, z): "minecraft:stone"
                       for x in (-1, 2) for y in range(64, 68) for z in range(-4, 3)})
    if layout in {"finite_wall", "closed_wall"}:
        # Finite-wall mobs in this simulator can collide but cannot pathfind
        # around its end. The closed-wall negative has no reachable endpoint.
        extent = range(2, 9) if layout == "finite_wall" else range(-8, 25)
        solids.update({(2, y, z): "minecraft:stone"
                       for y in range(64, 68) for z in extent})
    return Scene(solids, ((-16, 16), (62, 69), (-8, 24)))


def _body(state):
    return dict(position=state.position, velocity=state.velocity_blocks_per_tick,
                on_ground=state.on_ground, body_box=state.body_box.as_tuple())


def _overlap(a, b):
    return all(a[i] < b[i+3] and a[i+3] > b[i] for i in range(3))


class SafeTravelBackend(HostileMobBackend):
    """Delayed fixed-coordinate spawn plus copied per-physics-tick evidence."""

    def __init__(self, clock, scenario, *, parameters=NOMINAL, with_mob=True,
                 apply_initial_body=True, **kwargs):
        self.scenario = scenario
        self.context = {}
        self.oracle_frames = []
        queue = kwargs.pop("server_aggro_queue", None) or ServerAggroMessageQueue()
        planned = ((scenario.spawn_tick, ZombieSpawn("pursuer", scenario.zombie_position,
                    scenario.aggro)),) + scenario.extra_spawns if with_mob else ()
        super().__init__(clock, flat_scene(wall=scenario.wall, layout=scenario.layout), scenario.start,
            mobs=tuple(spawn for _, spawn in planned),
            parameters=parameters, server_aggro_queue=queue, **kwargs)
        self._pending_mobs, self._mobs = self._mobs, []
        self._scheduled_mobs = list(zip((tick for tick, _ in planned), self._pending_mobs))
        self._spawned = not with_mob
        if apply_initial_body:
            self.apply_initial_body()
        self._probe()
        self.sample_server_aggro()

    def apply_initial_body(self):
        """TEST_ORACLE setup, before an episode runs; no synthetic hit/impulse."""
        if self.scenario.first_hit_body == "air":
            x, y, z = self.scenario.start
            self.state = replace(self.state, position=(x, y+self.scenario.initial_air_height, z),
                velocity_blocks_per_tick=(0., self.scenario.initial_vertical_velocity, 0.),
                on_ground=False, vertical_collision=False, fall_distance_blocks=0.)

    def _probe(self):
        queue = self.server_aggro_queue
        queue.send_probe(len(queue.probes) + 1 if not queue.probes else next(reversed(queue.probes))+1,
                         8000+self.sequence*100)

    def advance(self, movement, look_yaw=0., look_pitch=0.):
        tick = self.movement_tick + 1
        ready = [mob for at, mob in self._scheduled_mobs if at <= tick]
        self._mobs.extend(ready)
        self._scheduled_mobs = [(at, mob) for at, mob in self._scheduled_mobs if at > tick]
        self._pending_mobs = [mob for _, mob in self._scheduled_mobs]
        self._spawned = not self._scheduled_mobs
        pre = self.state
        event_cursor = len(self.events)
        self._probe()
        super().advance(movement, look_yaw, look_pitch)
        at_attack, post_attack, opportunities, separations, centers = [], [], [], [], []
        # The mob moves before attacking; its post position therefore reproduces
        # the exact attack geometry against the cached pre-physics player body.
        for mob in self.test_truth:
            if mob.health <= 0:
                continue
            box = _box(mob.position, mob.bounding_box_size).as_tuple()
            expand = self.parameters.melee_expansion_blocks
            attack = (box[0]-expand, box[1], box[2]-expand,
                      box[3]+expand, box[4], box[5]+expand)
            pre_range = _overlap(attack, pre.body_box.as_tuple())
            post_range = _overlap(attack, self.state.body_box.as_tuple())
            eye = (pre.position[0], pre.position[1]+(1.27 if pre.pose == "crouching" else 1.62), pre.position[2])
            line = self._unobstructed((mob.position[0], mob.position[1]+1.74, mob.position[2]), eye)
            if pre_range:
                at_attack.append(mob.track_id)
            if post_range:
                post_attack.append(mob.track_id)
            if mob.aggro and pre_range and line:
                opportunities.append(mob.track_id)
            own_box = self.state.body_box.as_tuple()
            separations.append(math.sqrt(sum(max(box[i]-own_box[i+3], own_box[i]-box[i+3], 0.)**2
                                             for i in range(3))))
            centers.append(math.hypot(self.state.position[0]-mob.position[0],
                                      self.state.position[2]-mob.position[2]))
        frame = dict(test_oracle=True, tick=self.movement_tick, pre=_body(pre), post=_body(self.state),
            movement=asdict(movement), events=[dict(e) for e in self.events[event_cursor:]],
            attack_opportunities=opportunities, at_attack_in_range=at_attack,
            post_in_attack_range=post_attack, separation=min(separations, default=None),
            horizontal_center_distance=min(centers, default=None),
            damage_taken=self.damage_taken, health=self.health,
            mobs=[asdict(mob) for mob in self.test_truth], context=dict(self.context))
        self.oracle_frames.append(frame)


def make_backend(clock, scenario, *, parameters=NOMINAL, with_mob=True, **kwargs):
    return SafeTravelBackend(clock, scenario, parameters=parameters, with_mob=with_mob, **kwargs)


class EpisodeMetrics:
    """Deduplicate actual hits; report opportunities separately, never as damage."""

    def __init__(self):
        self._frames = {}
        self._hits = {}

    def observe(self, frame):
        self._frames[frame["tick"]] = frame
        for event in frame.get("events", ()):
            if event.get("kind") != "zombie_hit" or event.get("damage", 0) <= 0:
                continue
            key = (event.get("episode_id"), event["movement_tick"], event["track_id"])
            self._hits[key] = dict(event)

    def result(self, *, arrived, outcome, baseline_ticks=None):
        frames = [self._frames[t] for t in sorted(self._frames)]
        hits = sorted(self._hits.values(), key=lambda event: (event["movement_tick"], event["track_id"]))
        ticks = [event["movement_tick"] for event in hits]
        first = ticks[0] if ticks else None
        post = [] if first is None else [frame for frame in frames if frame["tick"] >= first]
        first60 = [] if first is None else [frame for frame in frames if first < frame["tick"] <= first+60]
        repeat60 = [] if first is None else [tick for tick in ticks[1:] if tick <= first+60]
        separated = [frame["tick"] for frame in post if not frame.get("post_in_attack_range", ())]
        recovery_runs, run_start, run_end = [], None, None
        for frame in post:
            if frame.get("context", {}).get("recovery", False):
                if run_start is None:
                    run_start = frame["tick"]
                run_end = frame["tick"]
            elif run_start is not None:
                recovery_runs.append(run_end-run_start+1)
                run_start = run_end = None
        if run_start is not None:
            recovery_runs.append(run_end-run_start+1)
        neutral = lambda frame: not any((frame.get("movement", {}).get("forward", 0),
            frame.get("movement", {}).get("strafe", 0), frame.get("movement", {}).get("jump", False)))
        separation = [frame["separation"] for frame in post if frame.get("separation") is not None]
        center_distance = [frame["horizontal_center_distance"] for frame in post
                           if frame.get("horizontal_center_distance") is not None]
        phase = lambda frame: frame.get("context", {}).get("phase") or "unspecified"
        # Repeated delivery on another frame must not move an injury to that
        # later frame's phase. Attribute it to its actual physical hit tick.
        hits_by_phase = Counter(phase(self._frames.get(event["movement_tick"], {})) for event in hits)
        neutral_by_phase = Counter(phase(frame) for frame in frames if neutral(frame))
        last_tick = frames[-1]["tick"] if frames else 1
        total_ticks = len(frames)
        return dict(arrived=arrived, outcome=outcome, ticks=total_ticks, last_tick=last_tick,
            total_damage=frames[-1].get("damage_taken", 0.) if frames else 0.,
            zombie_damage=sum(event["damage"] for event in hits), hit_count=len(hits),
            hit_ticks=ticks, first_hit_tick=first, second_hit_tick=ticks[1] if len(ticks) > 1 else None,
            repeat_hits_within_60=len(repeat60), repeated_within_60=bool(repeat60),
            repeat_hit_ticks_within_60=repeat60,
            observed_60_after_first=first is not None and last_tick >= first+60,
            leave_attack_range_ticks=None if not separated else separated[0]-first,
            neutral_ticks=sum(neutral(frame) for frame in frames),
            neutral_ticks_within_60=sum(neutral(frame) for frame in first60),
            recovery_ticks_within_60=sum(bool(frame.get("context", {}).get("recovery", False))
                                         for frame in first60),
            damage_within_60=sum(event["damage"] for event in hits
                                 if first is not None and first < event["movement_tick"] <= first+60),
            hits_by_phase=dict(hits_by_phase), neutral_ticks_by_phase=dict(neutral_by_phase),
            post_hit_neutral_ticks=sum(neutral(frame) for frame in post),
            recovery_ticks=sum(recovery_runs), recovery_durations=recovery_runs,
            minimum_separation=min(separation, default=None),
            minimum_horizontal_center_distance=min(center_distance, default=None),
            attack_opportunity_ticks=sum(bool(frame.get("attack_opportunities")) for frame in frames),
            attack_opportunities=sum(len(frame.get("attack_opportunities", ())) for frame in frames),
            extra_ticks=None if baseline_ticks is None or not arrived else total_ticks-baseline_ticks)
