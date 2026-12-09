"""T152 reproducible no-destination evasion experiment, using spawned workers.

All truth access is confined to fixture setup and evidence collection here.
The production actor only receives the ordinary Runtime observation. Threat
scores are nominal-model estimates, never safety guarantees. The original
scenarios use straight pursuit; T154 scenarios use the independent land-navigation
fixture. Neither fixture reads actor assessments.
"""
from __future__ import annotations

import argparse
from collections import Counter
from dataclasses import asdict, dataclass, replace
import hashlib
import json
import math
import os
from pathlib import Path
import sys
import time
import traceback

os.environ['PYTHONDONTWRITEBYTECODE'] = '1'
sys.dont_write_bytecode = True

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from scripts.risk_tiered_tracking import add_risk_tiered_tracking_argument, tracking_admitter

from mc2p.contracts.behavior import BehaviorProfileV0
from mc2p.contracts.reset import ResetRequestV0
from mc2p.motion_nav import runtime_adapter as adapter_module
from mc2p.motion_nav.navigation_session import NavigationSession, NavigationSessionProfiles
from mc2p.motion_nav.planner_worker import PlannerWorker
from mc2p.motion_nav.motion_worker import MotionSolverWorker
from mc2p.motion_nav.movement_transition import MovementMode
from mc2p.motion_nav.known_map_planner import (
    KnownMapBounds, KnownMapSnapshotBuilder, SurfacePlanningRequest, SurfacePlanningStatus,
)
from mc2p.motion_nav.world_model import WorldKnowledge
from mc2p.runtime.player_runtime_v1 import PlayerRuntimeV1, RuntimeStateV1
from mc2p.skills import evasion_driver as driver_module
from mc2p.skills.evasion_driver import EvasionDriver
from mc2p.skills.navigation_session_driver import RuntimeNavigationDriver
from tests.sim import backend as backend_module
from tests.sim.backend import Perturbations, Scene
from tests.sim.hostile_mobs import HostileMobBackend, ROBUST, ZombieSpawn
from tests.sim.runner import seed_memory
from tests.sim.server_aggro import ServerAggroMessageQueue
from tests.test_player_runtime import _RecordingTrace


STRAIGHT_SCENARIOS = ('rear', 'side', 'two_mobs', 'fence_center', 'fence_corner',
             'cold_start', 'low_food', 'no_mob')
PATH_SCENARIOS = ('house_closed', 'house_door', 'pillar_2', 'step_1', 'wall_detour',
                  'house_opened', 'pillar_edge')
SCENARIOS = STRAIGHT_SCENARIOS + PATH_SCENARIOS
GROUPS = ('fixed_push', 'dynamic_push', 'evasion', 'stay', 'shared')


def write_json(path, payload):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(payload, ensure_ascii=False, indent=2, default=str)+'\n',
                    encoding='utf-8', newline='\n')


def expanded_knowledge(session, **kwargs):
    # Same explicit fixture capacity as T149; returns the production type.
    kwargs.setdefault('max_known_cells', 193*8*193)
    return WorldKnowledge(session, **kwargs)


@dataclass(frozen=True)
class EvasionScenario:
    kind: str
    variant: int
    start: tuple[float, float, float]
    spawns: tuple[tuple[int, ZombieSpawn], ...]
    food: int = 20

    @property
    def name(self):
        return f'{self.kind}-{self.variant:02d}'

    @property
    def window(self):
        return 400 if self.kind in PATH_SCENARIOS else 600 if self.kind.startswith('fence_') else 260


def scenario_variants(kind, *, count=20, start_index=0):
    """Different paired subcell geometry and fixed spawn times, as T147/T149."""
    if kind not in SCENARIOS:
        raise ValueError(kind)
    if kind in PATH_SCENARIOS:
        return path_scenario_variants(kind, count=count, start_index=start_index)
    rows = []
    for i in range(start_index, start_index+count):
        x, z = .38+.06*(i % 5), .38+.065*(i//5)
        at = 2+i % 4
        start = (x, 64., z)
        mob = (x+.025*((i % 3)-1), 64., z-3.2-.04*(i % 3))
        extra = ()
        if kind == 'side':
            mob = (x+3.1+.06*(i % 3), 64., z+.8+.05*(i % 4))
        if kind == 'two_mobs':
            mob = (x+3.2+.06*(i % 3), 64., z+1.4+.05*(i % 4))
            extra = ((at, ZombieSpawn('second', (x-2.9-.03*(i % 4), 64., z+1.7))),)
        if kind == 'fence_center':
            mob = (x+3.2+.04*(i % 3), 64., z+.025*((i % 3)-1))
        if kind == 'fence_corner':
            x, z = -8.62+.06*(i % 5), -8.62+.065*(i//5)
            start = (x, 64., z)
            mob = (x+2.25+.04*(i % 3), 64., z+2.25+.025*(i % 4))
        if kind == 'cold_start':
            at = 2
            mob = (x+.025*((i % 3)-1), 64., z-1.2-.015*(i % 3))
        spawns = () if kind == 'no_mob' else ((at, ZombieSpawn('pursuer', mob)),)+extra
        rows.append(EvasionScenario(kind, i, start, spawns, 6 if kind == 'low_food' else 20))
    return tuple(rows)


def path_scenario_variants(kind, *, count=10, start_index=0):
    rows = []
    for i in range(start_index, start_index+count):
        angle = -.25+.055*(i % 10)
        distance = 6.2+.32*(i % 10)
        start = (.5, 66. if kind in ('pillar_2', 'pillar_edge') else
                 65. if kind == 'step_1' else 64., -.65 if kind == 'pillar_edge' else .5)
        mob = (.5+math.sin(angle)*distance, 64., .5-math.cos(angle)*distance)
        if kind == 'wall_detour':
            start = (3.5, 64., .5)
            mob = (-3.5-.08*(i % 5), 64., -.6+.22*(i % 10))
        rows.append(EvasionScenario(kind, i, start, ((1, ZombieSpawn('pursuer', mob)),)))
    return tuple(rows)


def make_scenario_scene(scenario):
    if scenario.kind not in PATH_SCENARIOS:
        return make_scene(scenario.kind.startswith('fence_'))
    from tests.sim.mob_pathfinding_scenarios import house, finite_wall, platform
    base = make_scene()
    solids = dict(base.solids)
    if scenario.kind.startswith('house_'):
        source = house(door=scenario.kind == 'house_door').scene
        # Reuse the 5x5 interior; this experiment requests two-high walls, no roof.
        solids.update({cell: block for cell, block in source.solids.items() if cell[1] <= 65})
    elif scenario.kind == 'wall_detour':
        solids.update(finite_wall().scene.solids)
    else:
        source = platform().scene
        solids.update({cell: block for cell, block in source.solids.items()
                       if cell[1] <= (64 if scenario.kind == 'step_1' else 65)})
    return Scene(solids, base.volume)


def scenario_perturbations(scenario):
    return Perturbations(world_edits={120: {(0, 64, -3): None, (0, 65, -3): None}}) \
        if scenario.kind == 'house_opened' else Perturbations()


def make_scene(fence=False):
    solids = {(x, 63, z): 'minecraft:stone'
              for x in range(-96, 97) for z in range(-96, 97)}
    if fence:
        # Interior [-10,10) x [-10,10) is exactly twenty by twenty blocks.
        solids.update({(x, y, z): 'minecraft:stone'
                       for y in range(64, 68) for x in range(-11, 11)
                       for z in range(-11, 11)
                       if x in (-11, 10) or z in (-11, 10)})
    return Scene(solids, ((-96, 96), (62, 69), (-96, 96)))


class EvasionBackend(HostileMobBackend):
    """TEST_ORACLE delayed setup and immutable evidence, outside the actor."""

    def __init__(self, clock, scenario, *, pace_seconds=.05):
        self.scenario = scenario
        self.frames = []
        self.dispatches = []
        self.blocking_io_ns_total = 0
        self.response_received_perf_ns = None
        self.pace_seconds = pace_seconds
        self._last_physical_start = time.perf_counter()
        queue = ServerAggroMessageQueue()
        parameters = replace(ROBUST, navigation_mode='path') if scenario.kind in PATH_SCENARIOS else ROBUST
        super().__init__(clock, make_scenario_scene(scenario),
                         scenario.start, mobs=tuple(m for _, m in scenario.spawns),
                         parameters=parameters, server_aggro_queue=queue,
                         perturbations=scenario_perturbations(scenario))
        # Static fixture preparation precedes actor input and its deadlines.
        if self._mobs:
            self._nearby_mob_collisions(self._mobs[0], self.parameters.speed_blocks_per_tick)
        self._scheduled = list(zip((t for t, _ in scenario.spawns), self._mobs))
        self._mobs = []
        self.state = replace(self.state, food_points=scenario.food)
        self._probe()
        self.sample_server_aggro()

    def _build_truth(self):
        # A two-cell fixture edit must not rebuild all 300k known cells inside
        # a live Runtime deadline. Keep unchanged truth and update actual edits.
        if self.scenario.kind != 'house_opened' or not hasattr(self, 'truth'):
            return super()._build_truth()
        from mc2p.motion_nav.world_model import ObservationStamp
        changed = {cell for cell in self._collision_solids.keys() | self.scene.solids.keys()
                   if self._collision_solids.get(cell) != self.scene.solids.get(cell)}
        stamp = ObservationStamp(self._truth_session, self.sequence, self.sequence, 'sim', self.sequence)
        solid = {cell: self.scene.geometry(self.scene.solids[cell]) for cell in changed
                 if cell in self.scene.solids}
        air = tuple(cell for cell in changed if cell not in self.scene.solids)
        if solid:
            self.truth.observe_blocks(stamp, solid)
        if air:
            self.truth.confirm_air(stamp, air)
        self.world = backend_module.PhysicsWorldView(self.truth.view(), backend_module.JAVA_1_21_RULESET)
        self._collision_solids = dict(self.scene.solids)

    def _probe(self):
        q = self.server_aggro_queue
        q.send_probe(next(reversed(q.probes))+1 if q.probes else 1,
                     8000+self.sequence*100)

    def observation(self, **kwargs):
        observation = super().observation(**kwargs)
        result = replace(observation, self_state=replace(observation.self_state,
            value=replace(observation.self_state.value, food_points=self.scenario.food)),
            food_points=replace(observation.food_points, value=float(self.scenario.food)))
        # This synchronous fixture advances one game tick regardless of local
        # CPU time. Stamp its completed snapshot in the Python receive domain,
        # so simulator work does not age the newly produced entity positions.
        received_ns = time.monotonic_ns()
        request_span_ns = result.received_at_monotonic_ns-result.request_started_at_monotonic_ns
        self.clock[0] = received_ns
        result = replace(result, received_at_monotonic_ns=received_ns,
            request_started_at_monotonic_ns=max(0, received_ns-request_span_ns))
        # Reset has no backend step. Use its real response time for the initial
        # observation, rather than the calculator's synthetic monotonic stamp.
        self.response_received_perf_ns = time.perf_counter_ns()
        return result

    def advance(self, movement, look_yaw=0., look_pitch=0.):
        tick = self.movement_tick+1
        self._mobs.extend(m for t, m in self._scheduled if t <= tick)
        self._scheduled = [(t, m) for t, m in self._scheduled if t > tick]
        pre = self.state
        cursor = len(self.events)
        opportunity_cursor = len(self.attack_opportunities)
        edits = self.perturbations.world_edits.get(tick, {})
        removed_boxes = []
        if self.scenario.kind == 'house_opened' and edits and all(block is None for block in edits.values()):
            removed_boxes = [box for cell in edits if cell in self.scene.solids
                for box in self.scene.geometry(self.scene.solids[cell]).world_boxes(cell)]
        self._probe()
        super().advance(movement, look_yaw, look_pitch)
        if removed_boxes:
            # The fixture's edit only removes blocks. Preserve every remaining
            # obstacle's relative serial order, updating its touched buckets.
            # Rebuilding the 37k-block index here would consume a live deadline.
            removed = {box.as_tuple() for box in removed_boxes}
            touched = {(x, y, z) for box in removed_boxes
                for x in range(math.floor(box.min_x), math.floor(box.max_x)+1)
                for y in range(math.floor(box.min_y), math.floor(box.max_y)+1)
                for z in range(math.floor(box.min_z), math.floor(box.max_z)+1)}
            for cell in touched:
                remaining = [(serial, box) for serial, box in self._mob_collision_cells.get(cell, ())
                             if box.as_tuple() not in removed]
                if remaining:
                    self._mob_collision_cells[cell] = remaining
                else:
                    self._mob_collision_cells.pop(cell, None)
            self._mob_collision_scene = self.scene
        self.frames.append(dict(test_oracle=True, tick=self.movement_tick,
            pre=dict(position=pre.position, velocity=pre.velocity_blocks_per_tick,
                     on_ground=pre.on_ground),
            post=dict(position=self.state.position, velocity=self.state.velocity_blocks_per_tick,
                      on_ground=self.state.on_ground),
            actual_displacement=tuple(self.state.position[i]-pre.position[i] for i in range(3)),
            movement=asdict(movement), events=self.events[cursor:],
            attack_opportunities=self.attack_opportunities[opportunity_cursor:],
            world_changed=bool(self.perturbations.world_edits.get(tick)),
            mobs=[asdict(m) for m in self.test_truth], health=self.health,
            damage_taken=self.damage_taken))

    def step(self, *args, **kwargs):
        # A Runtime request is dispatched when it enters the backend, before
        # the fixture waits for its next physical tick. Keep these clocks apart.
        dispatch_perf_ns = time.perf_counter_ns()
        observation_received_perf_ns = self.response_received_perf_ns
        target = self._last_physical_start+self.pace_seconds
        sleep_started_ns = time.perf_counter_ns()
        time.sleep(max(0., target-time.perf_counter()))
        self.blocking_io_ns_total += time.perf_counter_ns()-sleep_started_ns
        self._last_physical_start = time.perf_counter()
        # CalculatorBackend.step adds one nominal tick before sampling input.
        # Formal spawned jobs use the host monotonic clock for their deadlines.
        before_sync = self.clock[0]
        host = time.monotonic_ns()
        self.clock[0] = host-50_000_000
        action = args[0] if args else kwargs['action']
        deadline = args[1] if len(args) > 1 else kwargs['deadline_monotonic_ns']
        self.dispatches.append(dict(action_deadline_ns=action.deadline_monotonic_ns,
            request_sequence_id=action.request_sequence_id,
            dispatch_perf_ns=dispatch_perf_ns,
            observation_received_perf_ns=observation_received_perf_ns,
            observation_to_dispatch_ns=None if observation_received_perf_ns is None
                else dispatch_perf_ns-observation_received_perf_ns,
            backend_deadline_ns=deadline, actor_before_sync_ns=before_sync,
            host_sync_ns=host, actor_after_sync_ns=self.clock[0],
            calculator_step_clock_ns=self.clock[0]+50_000_000))
        result = super().step(*args, **kwargs)
        self.response_received_perf_ns = time.perf_counter_ns()
        return result


class FrameTiming:
    """Fixture-only boundary timers; no serialization occurs in timed methods.

    The complete frame includes simulator CPU and navigation result adoption.
    Only actual backend blocking is removed, matching control_decision_ms.
    """

    def __init__(self, driver):
        self.driver = driver
        self.runtime = driver.navigation.runtime
        self.navigation_ns = Counter()
        self.candidate_calls = 0
        for name, label in (('prepare_proposals', 'prepare'),
                            ('advance_prepared', 'advance')):
            original = getattr(driver.navigation, name)

            def timed(*args, _original=original, _label=label, **kwargs):
                blocking_before = self.runtime.backend_blocking_io_ns_total
                started = time.perf_counter_ns()
                try:
                    return _original(*args, **kwargs)
                finally:
                    finished = time.perf_counter_ns()
                    blocked = self.runtime.backend_blocking_io_ns_total-blocking_before
                    self.navigation_ns[_label] += finished-started-blocked
            setattr(driver.navigation, name, timed)
        original_candidate = driver._evaluate_candidate

        def evaluated(*args, **kwargs):
            self.candidate_calls += 1
            return original_candidate(*args, **kwargs)
        driver._evaluate_candidate = evaluated

    def start(self):
        self.navigation_ns.clear()
        self.candidate_calls = 0
        self.driver_count = len(self.driver.stats.driver_ns)
        self.blocking_before = self.runtime.backend_blocking_io_ns_total
        self.backend_before = self.runtime.backend_elapsed_ns_total
        self.started_ns = time.perf_counter_ns()

    def finish(self):
        finished_ns = time.perf_counter_ns()
        wall_ns = finished_ns-self.started_ns
        blocked_ns = self.runtime.backend_blocking_io_ns_total-self.blocking_before
        backend_ns = self.runtime.backend_elapsed_ns_total-self.backend_before
        decision_ns = wall_ns-blocked_ns
        driver_ns = sum(self.driver.stats.driver_ns[self.driver_count:])
        prepare_ns, advance_ns = self.navigation_ns['prepare'], self.navigation_ns['advance']
        category = ('selecting' if self.candidate_calls else
                    'idle' if self.driver.state.value == 'idle' else 'non_selecting')
        return dict(started_perf_ns=self.started_ns, finished_perf_ns=finished_ns,
            category=category, candidate_calls=self.candidate_calls,
            wall_ns=wall_ns, control_decision_ns=decision_ns,
            control_ex_backend_ns=wall_ns-backend_ns,
            backend_elapsed_ns=backend_ns, backend_blocking_ns=blocked_ns,
            backend_local_ns=backend_ns-blocked_ns,
            driver_ns=driver_ns, navigation_prepare_ns=prepare_ns,
            navigation_advance_ns=advance_ns,
            other_ns=decision_ns-driver_ns-prepare_ns-advance_ns)


class DynamicPushDriver(EvasionDriver):
    def _may_stop(self):
        return False


class FixedPushDriver(DynamicPushDriver):
    def _choose_direction(self, facts, body, tick, now):
        direction = self.direction
        if direction is None:
            threats = self.reaction.threats
            if not threats:
                return
            nearest = min(threats, key=lambda t: math.hypot(
                body.position[0]-t.predicted_position[0], body.position[2]-t.predicted_position[2]))
            dx = body.position[0]-nearest.predicted_position[0]
            dz = body.position[2]-nearest.predicted_position[2]
            length = math.hypot(dx, dz)
            if length <= 1e-12:
                return
            direction = dx/length, dz/length
        candidate = self._evaluate_candidate(direction, facts, body)
        if candidate.run >= 1.:
            self._submit_candidate(candidate, body, tick, now)
        else:
            self.stats.decision_reports.append(dict(tick=tick, reason='no_executable_direction'))


class StayDriver(EvasionDriver):
    def _may_start(self, stop_earliest):
        return False


def driver_class(group, interval):
    base = {'fixed_push': FixedPushDriver, 'dynamic_push': DynamicPushDriver,
            'evasion': EvasionDriver, 'stay': StayDriver}[group]
    if interval == 1:
        return base

    class EveryTwoTicksDriver(base):
        def _choose_direction(self, facts, body, tick, now):
            if self.direction is None or tick % 2 == 0:
                return super()._choose_direction(facts, body, tick, now)
    return EveryTwoTicksDriver


def percentiles(values):
    ordered = sorted(values)
    def at(q):
        if not ordered:
            return None
        index = (len(ordered)-1)*q
        low = math.floor(index)
        high = math.ceil(index)
        return ordered[low]+(ordered[high]-ordered[low])*(index-low)
    return dict(count=len(ordered), p50=at(.5), p95=at(.95), p99=at(.99), maximum=max(ordered, default=None))


def session_snapshot(session):
    d, r = session.diagnostics, session.report
    return dict(state=r.state.value, reason=r.reason, terminal=r.terminal, goal_revision=r.goal_revision,
                observed_goal_status=str(r.observed_goal_status),
                incumbent=d.incumbent_route_id, pending=d.pending_route_id,
                action_kind=d.action_kind, retry_total_failures=d.retry_total_failures,
                recovery_total_starts=d.recovery_total_starts)


def survival_success(living, completed, navigation, session, error):
    return bool(living and completed and navigation is not None and session is not None
        and navigation['state'] in ('running', 'stopping', 'interaction_suspended')
        and not session['terminal'] and error is None)


def experiment_stop_condition(frame_index, navigation, driver):
    if driver.state.value == 'failed' and driver.reason == 'replace_goal_rejected':
        return 'replace_goal_rejected'
    if frame_index == 0 and (navigation.state.value not in
            ('running', 'stopping', 'interaction_suspended') or navigation.session.report.terminal):
        return 'first_frame_navigation_failed'
    return None


def prediction_summary(records):
    """Compare lowercase mode names; pending five-tick windows stay explicit."""
    pairs, tick_pairs = Counter(), Counter()
    startup_mismatches = tick_mismatches = 0
    errors, vector_errors = [], []
    for record in records:
        predicted_mode = record['predicted_mode'].casefold()
        actual = record['actual']
        if actual:
            actual_mode = str(actual[0]['mode']).casefold()
            pairs[f'{predicted_mode}/{actual_mode}'] += 1
            startup_mismatches += predicted_mode != actual_mode
        for frame in actual:
            actual_mode = str(frame['mode']).casefold()
            tick_pairs[f'{predicted_mode}/{actual_mode}'] += 1
            tick_mismatches += predicted_mode != actual_mode
            errors.append(frame['position_error'])
        if record['complete']:
            vector_errors.append(record['five_tick_vector_error'])
    return dict(records=len(records), completed_records=len(vector_errors),
        pending_records=sum(not r['complete'] for r in records),
        startup_mode_pairs=dict(pairs), startup_mode_mismatches=startup_mismatches,
        tick_mode_pairs=dict(tick_pairs), tick_mode_mismatches=tick_mismatches,
        per_tick_displacement_error=percentiles(errors),
        five_tick_vector_error=percentiles(vector_errors))


def prewarm_planner(planner, session, observation, *, timeout_seconds=10.):
    """Fixture-only planning before the first physical tick can spawn a mob."""
    started = time.perf_counter_ns()
    frame = session.ingest(observation)
    start, missing = session._surface_for_body(frame)
    if start is None:
        raise RuntimeError(f'prewarm requires known start support: {missing}')
    x, z = start.column_x, start.column_z
    y = math.floor(frame.body.position[1])
    clearance = max((math.ceil(max((point[1] for point in getattr(profile, 'reference_positions', ())),
                                  default=0.)) for profile in session.profiles.action_profiles.all_profiles()), default=0)
    bounds = KnownMapBounds(x-2, x+2, y, y, z-2, z+2, True, max(0, clearance))
    snapshot = KnownMapSnapshotBuilder(frame.world, bounds).advance(frame.world, 10_000).snapshot
    request = SurfacePlanningRequest(0, 'fixture-warmup', 'fixture-warmup', 0,
        frame.session.value, start, replace(start, column_x=x+1), maximum_planning_seconds=5.)
    if not planner.submit_surface_snapshot(snapshot, session.profiles.ground,
            session.profiles.action_profiles, request, ground_mode_profile=(None if session.profiles.ground_modes is None
                else session.profiles.ground_modes.require(MovementMode.WALK))):
        raise RuntimeError('prewarm planner submission was busy')
    deadline = time.perf_counter()+timeout_seconds
    while time.perf_counter() < deadline:
        for result in planner.poll_available():
            if result.request_id != request.request_id:
                raise RuntimeError('prewarm received unrelated planning result')
            if result.status in {SurfacePlanningStatus.INTERNAL_ERROR, SurfacePlanningStatus.TIMEOUT,
                                 SurfacePlanningStatus.UNSUPPORTED}:
                raise RuntimeError(f'prewarm planning failed: {result.status}: {result.reasons}')
            return dict(elapsed_ns=time.perf_counter_ns()-started, status=result.status.value)
        if not planner.is_alive():
            raise RuntimeError('prewarm planner died')
        time.sleep(.001)
    raise TimeoutError('prewarm planning did not complete')


def episode(scenario, group, output, *, direction_interval=1, window=None, pace_seconds=.05,
            use_mob_paths=False, prewarm=False, risk_tiered_tracking="off"):
    """One cold episode; cleanup-generated frames are excluded from all metrics."""
    output.mkdir(parents=True, exist_ok=True)
    prefix = output/f'{scenario.name}-{group}'
    clock = [time.monotonic_ns()]
    origin = time.perf_counter()
    # Scoped test fixture constructor substitution, as in T149, not an actor patch.
    original_backend = backend_module.WorldKnowledge
    original_adapter = adapter_module.WorldKnowledge
    backend_module.WorldKnowledge = expanded_knowledge
    adapter_module.WorldKnowledge = expanded_knowledge
    game = runtime = session = planner = motion = driver = nav = None
    rows, replacements, worker_events = [], [], []
    error = None
    stop_condition = None
    final_nav = final_session = None
    initial_accepted = False
    startup = {}
    first_frame = None
    window = scenario.window if window is None else window
    evidence_count = 0
    try:
        game = EvasionBackend(clock, scenario, pace_seconds=pace_seconds)
        runtime = PlayerRuntimeV1(game, _RecordingTrace(), lambda: clock[0])
        runtime.reset(ResetRequestV0('evasion-reset', game.episode, 'test', 1, clock[0]+10_000_000_000))
        seed_memory(runtime, game.scene)
        profiles = NavigationSessionProfiles.load(ROOT/'config/motion-navigation')
        planner = PlannerWorker()
        motion = MotionSolverWorker()
        worker_events.append(dict(kind='created', planner_pid=planner.pid, motion_pid=motion.pid))
        session = NavigationSession('evasion', profiles, planner_worker=planner,
            route_admitter=tracking_admitter(risk_tiered_tracking),
            motion_worker=motion, clock_ns=lambda: clock[0])
        nav = RuntimeNavigationDriver(runtime, session, clock_ns=lambda: clock[0])
        if prewarm:
            startup['prewarm'] = prewarm_planner(planner, session, runtime.observation)
        replace_goal = nav.replace_goal
        def observed_replace(goal_id, revision, goal, now_ns):
            accepted = replace_goal(goal_id, revision, goal, now_ns)
            b = goal.region
            target = ((b.min_x+b.max_x)/2, (b.min_y+b.max_y)/2, (b.min_z+b.max_z)/2)
            replacements.append(dict(tick=game.movement_tick, goal_id=goal_id,
                revision=revision, accepted=accepted, target=target,
                position=game.state.position, session=session_snapshot(session)))
            return accepted
        nav.replace_goal = observed_replace
        driver = driver_class(group, direction_interval)(nav, task_id='evasion-task',
                                                       goal_id='evasion-goal', profiles=profiles,
                                                       use_mob_paths=use_mob_paths)
        frame_timing = FrameTiming(driver)
        startup['actor_before_sync_ns'] = clock[0]
        clock[0] = time.monotonic_ns()
        startup['actor_after_sync_ns'] = clock[0]
        driver.start(clock[0])
        startup['after_start_host_ns'] = time.monotonic_ns()
        startup['after_start_actor_ns'] = clock[0]
        initial_accepted = nav.source is not None and nav.state.value == 'running' and not session.report.terminal
        if not initial_accepted:
            raise RuntimeError('STOP_CONDITION:initial_point_goal_rejected')
        start_tick = game.movement_tick
        profile = BehaviorProfileV0()
        for frame_index in range(window):
            prior_tick = game.movement_tick
            dispatch_count = len(game.dispatches)
            goal_count = len(replacements)
            before_ns_count = len(driver.stats.driver_ns)
            before_sync_clock_ns = clock[0]
            # Building a synchronous observation also takes host time. Keep
            # each prepare on the same clock as the real spawned workers and
            # backend dispatch, rather than carrying the prior step's timestamp.
            clock[0] = time.monotonic_ns()
            owner_deadline_ns = clock[0]+2_000_000_000
            before_prepare_clock_ns = clock[0]
            before_prepare_host_ns = time.monotonic_ns()
            path_report_count = len(driver.stats.path_reports)
            frame_timing.start()
            proposals = driver.prepare_proposals(owner_deadline_ns, now_ns=clock[0])
            after_prepare_host_ns = time.monotonic_ns()
            stop_condition = experiment_stop_condition(frame_index, nav, driver)
            if frame_index == 0 and (stop_condition or not nav.has_prepared_frame):
                first_frame = dict(owner_deadline_ns=owner_deadline_ns,
                    before_prepare_clock_ns=before_prepare_clock_ns,
                    before_prepare_host_ns=before_prepare_host_ns,
                    nav_last_runtime_failure=nav.last_runtime_failure,
                    result_report_failure=None, action_deadline_ns=None,
                    dispatches=[])
            if stop_condition:
                break
            if not nav.has_prepared_frame:
                break
            prepared = nav.prepared_proposal
            selected_route = None if prepared is None else prepared.route_owner_id
            state = driver.state.value
            reason = driver.reason
            direction = driver.direction
            target = driver.target
            evidence_frame = driver._frame
            result = driver.advance_prepared(profile, proposals=proposals)
            timing = frame_timing.finish()
            if use_mob_paths:
                path_report = (driver.stats.path_reports[-1] if len(driver.stats.path_reports) > path_report_count else
                               dict(tick=prior_tick, entities=[], skipped='no_driver_evaluation'))
            else:
                facts = driver.facts.snapshot(before_prepare_clock_ns)
                path_report = dict(tick=prior_tick, entities=[dict(identity=f.identity,
                    has_path=any(getattr(sample, 'path', None) is not None for sample in f.sources),
                    excluded=False, reason='disabled',
                    path=next((asdict(sample.path) for sample in f.sources
                               if getattr(sample, 'path', None) is not None), None)) for f in facts.entries])
            path_report = dict(path_report, player_position=evidence_frame.body.position,
                               geometry_revision=evidence_frame.world.geometry_revision,
                               identity_tracks={f'server:{game.server_aggro_queue.server_session_id}/'
                                   f'{game.server_aggro_queue.dimension}/{m.entity_uuid}': m.track_id
                                   for m in game._mobs})
            frame_clock = dict(actor_before_sync_ns=before_sync_clock_ns,
                actor_after_sync_ns=before_prepare_clock_ns,
                before_prepare_host_ns=before_prepare_host_ns,
                after_prepare_host_ns=after_prepare_host_ns,
                owner_deadline_ns=owner_deadline_ns)
            frame_clock.update(after_advance_clock_ns=clock[0],
                after_advance_host_ns=time.monotonic_ns(),
                action_deadline_ns=None if nav.last_frame_diagnostics is None else
                    nav.last_frame_diagnostics.action_deadline_ns)
            failure = result.report.failure
            stop_condition = experiment_stop_condition(frame_index, nav, driver)
            if frame_index == 0:
                first_frame = dict(owner_deadline_ns=owner_deadline_ns,
                    before_prepare_clock_ns=before_prepare_clock_ns,
                    before_prepare_host_ns=before_prepare_host_ns,
                    nav_last_runtime_failure=nav.last_runtime_failure,
                    result_report_failure=None, action_deadline_ns=None,
                    dispatches=[])
                first_frame.update(after_advance_clock_ns=clock[0],
                    after_advance_host_ns=time.monotonic_ns(),
                    action_deadline_ns=None if nav.last_frame_diagnostics is None else
                        nav.last_frame_diagnostics.action_deadline_ns,
                    nav_last_runtime_failure=nav.last_runtime_failure,
                    result_report_failure=None if failure is None else asdict(failure),
                    dispatches=list(game.dispatches))
            session.motion_residual(runtime.observation, runtime.input_ledger)
            physical = [dict(f) for f in game.frames if f['tick'] > prior_tick]
            costs = driver.stats.driver_ns[before_ns_count:]
            row = dict(index=frame_index, tick_before=prior_tick, tick_after=game.movement_tick,
                state=state, reason=reason, direction=direction, target=target,
                timing=timing,
                clock=frame_clock, dispatches=game.dispatches[dispatch_count:],
                driver_ns=costs, selected_route_owner=selected_route,
                path_report=path_report,
                selected_intents=None if result.decision is None else result.decision.selected_intents,
                actual_movement=None if nav.last_frame_diagnostics is None
                    or nav.last_frame_diagnostics.action_movement is None
                    else asdict(nav.last_frame_diagnostics.action_movement),
                reaction=None if driver.reaction is None else dict(
                    earliest=driver.reaction.earliest_attack_tick,
                    summary=asdict(driver.reaction.summary)),
                replacements=replacements[goal_count:], session=session_snapshot(session),
                navigation_state=nav.state.value, navigation_reason=nav.reason,
                runtime_failure=nav.last_runtime_failure,
                result_report_failure=None if failure is None else asdict(failure),
                physical=physical)
            rows.append(row)
            if stop_condition:
                break
            if runtime.state is not RuntimeStateV1.READY or driver.state.value == 'failed':
                break
            if nav.state.value not in ('running', 'stopping', 'interaction_suspended'):
                break
            if game.health <= 0:
                break
        evidence_count = len(game.frames)
        final_nav = dict(state=nav.state.value, reason=nav.reason)
        final_session = session_snapshot(session)
    except Exception:
        error = traceback.format_exc()
        if 'STOP_CONDITION:' in error:
            stop_condition = error.split('STOP_CONDITION:')[-1].split('\n')[0]
        if nav is not None:
            final_nav = dict(state=nav.state.value, reason=nav.reason)
        if session is not None:
            final_session = session_snapshot(session)
        if game is not None:
            evidence_count = len(game.frames)
    finally:
        # Freeze episode evidence before cleanup sends its neutral control tail.
        evidence = [] if game is None else list(game.frames[:evidence_count])
        dispatch_evidence = [] if game is None else list(game.dispatches)
        stats = None if driver is None else asdict(driver.stats)
        if session is not None:
            session.close_resources_only()
        if runtime is not None:
            runtime.close()
        if planner is not None:
            planner.close()
        if motion is not None:
            motion.close()
        backend_module.WorldKnowledge = original_backend
        adapter_module.WorldKnowledge = original_adapter
    completed = len(rows) == window and sum(len(r['physical']) for r in rows) >= window
    living = bool(evidence and evidence[-1]['health'] > 0)
    hits = [e for f in evidence for e in f['events']
            if e['kind'] == 'zombie_hit' and e.get('damage', 0) > 0]
    hit_ticks = [e['movement_tick'] for e in hits]
    stats = stats or {}
    total_motion = sum(math.hypot(f['actual_displacement'][0], f['actual_displacement'][2]) for f in evidence)
    last_position = scenario.start if not evidence else tuple(evidence[-1]['post']['position'])
    inside = lambda p: all(-95.7 <= p[i] <= 96.7 for i in (0, 2))
    boundary_targets = [r for r in replacements if not inside(r['target'])]
    boundary_body = [f['tick'] for f in evidence
                     if not inside(f['post']['position'])]
    states = Counter(r['state'] for r in rows)
    slow = sum(r['state'] == 'evading' and f['pre']['on_ground'] and
               math.hypot(f['actual_displacement'][0], f['actual_displacement'][2]) < .1
               for r in rows for f in r['physical'])
    reports = Counter(r.get('reason', 'unspecified') for r in stats.get('decision_reports', []))
    summary = dict(risk_tiered_tracking=risk_tiered_tracking, scenario=scenario.kind, variant=scenario.variant, group=group,
        direction_interval=direction_interval, use_mob_paths=use_mob_paths, prewarm=prewarm, fixture=asdict(scenario),
        observation_window=window, observed_frames=len(rows), physical_frames=len(evidence),
        ran_full_window=completed, navigation_final=final_nav, session_final=final_session,
        survival_success=survival_success(living, completed, final_nav, final_session, error),
        alive_at_end=living, initial_point_goal_accepted=initial_accepted,
        startup_clock=startup, first_frame=first_frame,
        attack_opportunity_count=sum(len(f.get('attack_opportunities', ())) for f in evidence),
        attack_opportunity_ticks=[f['tick'] for f in evidence if f.get('attack_opportunities')],
        hit_count=len(hits), damage=sum(e['damage'] for e in hits), first_hit_tick=hit_ticks[0] if hits else None,
        hits_after_first=max(0, len(hits)-1), hit_ticks=hit_ticks,
        replace_goal_count=len(replacements), direction_changes=stats.get('direction_changes', 0),
        oscillations=stats.get('oscillations', 0), evading_slow_frames=slow,
        idle_frames=states['idle'], evading_frames=states['evading'], reports=dict(reports),
        invalid_fact_frames=stats.get('invalid_fact_frames', 0),
        invalid_fact_reasons=stats.get('invalid_fact_reasons', {}),
        invalid_fact_fraction=stats.get('invalid_fact_frames', 0)/max(1, len(rows)),
        invalid_facts_above_ten_percent=stats.get('invalid_fact_frames', 0) > len(rows)*.1,
        driver_ms=percentiles([v/1e6 for v in stats.get('driver_ns', [])]),
        driver_timing_ns=stats.get('driver_ns', []),
        prediction_actuals=stats.get('prediction_actuals', []),
        prediction_summary=prediction_summary(stats.get('prediction_actuals', [])),
        physics_calibration=stats.get('calibration'),
        body_path_length=total_motion, body_displacement=math.dist(last_position, scenario.start),
        restart_count=sum(row['state'] == 'evading' and (i == 0 or rows[i-1]['state'] != 'evading')
                          for i, row in enumerate(rows)),
        known_map_boundary=dict(targets=boundary_targets, body_ticks=boundary_body,
                               affected=bool(boundary_targets or boundary_body)),
        error=error, stop_condition=stop_condition,
        elapsed_seconds=time.perf_counter()-origin,
        evidence=dict(frames=str(prefix.with_suffix('.frames.jsonl')),
                      stats=str(prefix.with_suffix('.stats.json'))))
    with prefix.with_suffix('.frames.jsonl').open('w', encoding='utf-8', newline='\n') as stream:
        for row in rows:
            stream.write(json.dumps(row, ensure_ascii=False, default=str)+'\n')
    write_json(prefix.with_suffix('.stats.json'), stats)
    write_json(prefix.with_suffix('.dispatches.json'), dispatch_evidence)
    write_json(prefix.with_suffix('.replacements.json'), replacements)
    write_json(prefix.with_suffix('.workers.json'), worker_events)
    write_json(prefix.with_suffix('.summary.json'), summary)
    return summary


def shared_episode(scenario, output, *, window=None, pace_seconds=.05, risk_tiered_tracking="off"):
    """Exercise the same world and observation stream through encounter evade."""
    from mc2p.skills.moving_melee_driver import MovingMeleeDriver

    output.mkdir(parents=True, exist_ok=True)
    prefix = output / scenario.name
    original_backend = backend_module.WorldKnowledge
    original_adapter = adapter_module.WorldKnowledge
    backend_module.WorldKnowledge = expanded_knowledge
    adapter_module.WorldKnowledge = expanded_knowledge
    clock = [time.monotonic_ns()]
    runtime = session = planner = motion = driver = None
    frames, decisions = [], []
    error = None
    window = scenario.window if window is None else window
    try:
        game = EvasionBackend(clock, scenario, pace_seconds=pace_seconds)
        runtime = PlayerRuntimeV1(game, _RecordingTrace(), lambda: clock[0])
        runtime.reset(ResetRequestV0('evasion-reset', game.episode, 'test', 1, clock[0]+10_000_000_000))
        seed_memory(runtime, game.scene)
        profiles = NavigationSessionProfiles.load(ROOT / 'config/motion-navigation')
        planner, motion = PlannerWorker(), MotionSolverWorker()
        session = NavigationSession(
            'evasion', profiles, planner_worker=planner, motion_worker=motion,
            route_admitter=tracking_admitter(risk_tiered_tracking),
            observation_adapter=runtime.navigation_observation_adapter, clock_ns=lambda: clock[0],
        )
        driver = MovingMeleeDriver(
            runtime, session, profiles=profiles, clock_ns=lambda: clock[0],
            strategy_record=decisions.append, strategy_context={"seed": scenario.variant},
        )
        profile = BehaviorProfileV0()
        clock[0] = time.monotonic_ns()
        driver.start_evade(clock[0])
        for _ in range(window):
            clock[0] = time.monotonic_ns()
            observation = runtime.observation
            prior = game.movement_tick
            physical_cursor = len(game.frames)
            driver.tick(profile, clock[0]+2_000_000_000)
            active = driver.strategy.retreating
            destination = driver.reach.destination
            center = None
            if destination is not None and destination.reason == 'encounter_retreat':
                region = destination.goal.region
                center = ((region.min_x + region.max_x) / 2, (region.min_z + region.max_z) / 2)
            frames.append(dict(
                tick_before=prior, tick_after=game.movement_tick, seq=observation.sequence_id,
                state=('failed' if driver.report.terminal else 'evading' if active else 'idle'),
                calm_frames=driver.strategy.calm_frames,
                target=center, physical=game.frames[physical_cursor:],
                nav=driver.reach.status.value, reason=driver.report.reason,
            ))
            if game.health <= 0 or driver.report.terminal or runtime.state is not RuntimeStateV1.READY:
                break
        attacks = driver.report.attack_submissions
    except Exception:
        error = traceback.format_exc()
        attacks = None
    finally:
        if driver is not None:
            driver.close_resources_only()
        if session is not None:
            session.close_resources_only()
        if motion is not None:
            motion.close()
        if planner is not None:
            planner.close()
        if runtime is not None:
            runtime.close()
        backend_module.WorldKnowledge = original_backend
        adapter_module.WorldKnowledge = original_adapter
    summary = shared_summary(scenario, window, frames, decisions, attacks, error)
    write_json(prefix.with_suffix('.summary.json'), summary)
    for suffix, rows in (('.frames.jsonl', frames), ('.strategy-decisions.jsonl', decisions)):
        with prefix.with_suffix(suffix).open('w', encoding='utf-8', newline='\n') as stream:
            for row in rows:
                stream.write(json.dumps(row, ensure_ascii=False) + '\n')
    return summary


def shared_summary(scenario, window, frames, decisions, attacks, error):
    physical = [p for row in frames for p in row['physical']]
    hits = [event for frame in physical for event in frame['events']
            if event['kind'] == 'zombie_hit' and event.get('damage', 0.) > 0.]
    health = None if not physical else physical[-1]['health']
    starts, first_input = [], []
    calm = [row['state']['calm_frames'] for row in decisions
            if row['event'] == 'decision' and row['state']['finished']]
    previous_state = 'idle'
    previous_target = direction = None
    direction_changes = 0
    waiting_input = False
    for row in frames:
        active = row['state'] == 'evading'
        if active and previous_state == 'idle':
            starts.append(row['tick_before'])
            waiting_input = True
        if not active and previous_state == 'evading':
            previous_target = direction = None
            waiting_input = False
        for p in row['physical']:
            if waiting_input and (p['movement']['forward'] or p['movement']['strafe']) and math.hypot(
                    p['actual_displacement'][0], p['actual_displacement'][2]) > .015:
                first_input.append(p['tick'] - starts[-1])
                waiting_input = False
        target = row['target']
        if active and target is not None and target != previous_target and row['physical']:
            position = row['physical'][0]['pre']['position']
            heading = math.atan2(target[1] - position[2], target[0] - position[0])
            if direction is not None and math.cos(heading - direction) < math.cos(math.radians(15)):
                direction_changes += 1
            direction, previous_target = heading, target
        previous_state = row['state']
    return dict(scenario=scenario.kind, variant=scenario.variant, group='shared',
                survival_success=error is None and len(physical) >= window and health > 0,
                physical_frames=len(physical), final_health=health, damage=sum(e['damage'] for e in hits),
                direction_changes=direction_changes, starts=starts, first_effective_input=first_input,
                idle_frames=sum(row['state'] == 'idle' for row in frames), calm_frames_before_idle=calm,
                attack_submissions=attacks, last_frame=frames[-1]['reason'] if frames else None,
                error=error, stop_condition=None)



def aggregate(rows):
    groups = {}
    for row in rows:
        key = f"{row['scenario']}/{row['group']}/interval-{row['direction_interval']}"
        groups.setdefault(key, []).append(row)
    result = {}
    for key, items in groups.items():
        first_hits = [r['first_hit_tick'] for r in items if r['first_hit_tick'] is not None]
        result[key] = dict(risk_tiered_tracking=sorted({r.get("risk_tiered_tracking", "off") for r in items}), runs=len(items), survival=sum(r['survival_success'] for r in items),
            alive_at_end=sum(r['alive_at_end'] for r in items),
            full_window=sum(r['ran_full_window'] for r in items),
            hit_count=sum(r['hit_count'] for r in items), damage=sum(r['damage'] for r in items),
            first_hit_ticks=first_hits, hits_after_first=sum(r['hits_after_first'] for r in items),
            replace_goal_count=sum(r['replace_goal_count'] for r in items),
            direction_changes=sum(r['direction_changes'] for r in items),
            oscillations=sum(r['oscillations'] for r in items),
            evading_slow_frames=sum(r['evading_slow_frames'] for r in items),
            idle_frames=sum(r['idle_frames'] for r in items),
            evading_frames=sum(r['evading_frames'] for r in items),
            invalid_fact_frames=sum(r['invalid_fact_frames'] for r in items),
            invalid_fact_reasons=dict(sum((Counter(r['invalid_fact_reasons']) for r in items), Counter())),
            invalid_facts_above_ten_percent_runs=sum(r['invalid_facts_above_ten_percent'] for r in items),
            reports=dict(sum((Counter(r['reports']) for r in items), Counter())),
            boundary_runs=sum(r['known_map_boundary']['affected'] for r in items),
            outcomes=dict(Counter(f"{r['navigation_final']}" for r in items)),
            errors=sum(r['error'] is not None for r in items),
            body_path_length=sum(r['body_path_length'] for r in items),
            body_displacement=sum(r['body_displacement'] for r in items))
        result[key]['driver_ms'] = percentiles([v/1e6 for r in items for v in r['driver_timing_ns']])
        result[key]['prediction_summary'] = prediction_summary([p for r in items for p in r['prediction_actuals']])
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--scenarios', nargs='+', choices=SCENARIOS, default=list(SCENARIOS))
    parser.add_argument('--groups', nargs='+', choices=GROUPS, default=list(GROUPS[:-1]))
    parser.add_argument('--count', type=int, default=20)
    parser.add_argument('--start-index', type=int, default=0)
    parser.add_argument('--use-mob-paths', action='store_true')
    parser.add_argument('--prewarm', action='store_true',
                        help='finish one planning request before spawning mobs (default: off)')
    parser.add_argument('--direction-interval', type=int, choices=(1, 2), default=1)
    parser.add_argument('--window', type=int, help='smoke/diagnostic only; default uses prescribed windows')
    parser.add_argument('--start-ticks', type=int, default=driver_module.START_TICKS)
    parser.add_argument('--calm-frames', type=int, default=driver_module.CALM_FRAMES)
    parser.add_argument('--switch-margin', type=float, default=driver_module.SWITCH_MARGIN)
    add_risk_tiered_tracking_argument(parser)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    manifest = dict(script_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
        driver_sha256=hashlib.sha256((ROOT/'mc2p/skills/evasion_driver.py').read_bytes()).hexdigest(),
        risk_tiered_tracking=args.risk_tiered_tracking, code_root=str(ROOT), arguments={k:str(v) if isinstance(v, Path) else v for k,v in vars(args).items()},
        workers='PlannerWorker(spawn)+MotionSolverWorker(spawn)',
        pacing='minimum 50 ms between physical tick starts, no inbox barrier',
        parameters=asdict(ROBUST), path_navigation_scenarios=list(PATH_SCENARIOS), known_map='193x193, y=62..69; fence interior20x20, wall4 high',
        interpretation='nominal-model scores and heuristic current-position separation, not safety guarantees',
        constants=dict(START_TICKS=args.start_ticks, CALM_FRAMES=args.calm_frames,
                       SWITCH_MARGIN=args.switch_margin, PUSH_DISTANCE=driver_module.PUSH_DISTANCE))
    write_json(args.output/'manifest.json', manifest)
    rows = []
    for kind in args.scenarios:
        for group in args.groups:
            limit = min(args.start_index+args.count, 5 if group == 'stay' or kind == 'no_mob' else 20)
            count = max(0, limit-args.start_index)
            for scenario in scenario_variants(kind, count=count, start_index=args.start_index):
                original_constants = (driver_module.START_TICKS, driver_module.CALM_FRAMES,
                                      driver_module.SWITCH_MARGIN)
                try:
                    driver_module.START_TICKS = args.start_ticks
                    driver_module.CALM_FRAMES = args.calm_frames
                    driver_module.SWITCH_MARGIN = args.switch_margin
                    if group == 'shared':
                        row = shared_episode(scenario, args.output, window=args.window,
                                             risk_tiered_tracking=args.risk_tiered_tracking)
                    else:
                        row = episode(scenario, group, args.output, direction_interval=args.direction_interval, prewarm=args.prewarm,
                                      window=args.window, use_mob_paths=args.use_mob_paths,
                                      risk_tiered_tracking=args.risk_tiered_tracking)
                finally:
                    (driver_module.START_TICKS, driver_module.CALM_FRAMES,
                     driver_module.SWITCH_MARGIN) = original_constants
                rows.append(row)
                write_json(args.output/'episodes.json', rows)
                write_json(args.output/'aggregate.json', aggregate([r for r in rows if r.get('group') != 'shared']))
                if group == 'shared':
                    print(kind, group, scenario.variant, 'survival=', row['survival_success'],
                          'damage=', row['damage'], flush=True)
                    if row['error']:
                        print(row['error'], file=sys.stderr, flush=True)
                        return 2
                    continue
                print(kind, group, scenario.variant, 'full=',row['ran_full_window'],
                      'survival=',row['survival_success'], 'hits=',row['hit_ticks'],
                      'nav=',row['navigation_final'], 'ms=',row['driver_ms'], flush=True)
                if row['stop_condition'] or row['error']:
                    print(row['stop_condition'] or row['error'], file=sys.stderr, flush=True)
                    return 2
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
