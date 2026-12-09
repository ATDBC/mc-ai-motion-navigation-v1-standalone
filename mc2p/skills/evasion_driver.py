"""Continuous destination-free evasion from lawful threat observations.

Exposure bands are nominal-model estimates, never a safety guarantee. The
endpoint separation score compares current predicted mob positions, not future
separation. Navigation remains the sole player-input owner.
"""
from __future__ import annotations

from dataclasses import dataclass, field, replace
from enum import StrEnum
import math
from time import perf_counter_ns

from mc2p.contracts.behavior import BehaviorProfileV0
from mc2p.contracts.common import ContractViolation, require_identifier
from mc2p.motion_nav import physics_1_21 as physics
from mc2p.motion_nav.block_motion_traits import default_block_motion_catalog
from mc2p.motion_nav.goal_planning_policy import GoalPlanningPolicy
from mc2p.motion_nav.goal_reach_policy import GoalReachPolicy
from mc2p.motion_nav.geometry import QueryStatus, query_support, sweep
from mc2p.motion_nav.ground_modes import NavigationUrgency
from mc2p.motion_nav.motion_residual import _ORDINARY_PLAYER_ASSUMPTIONS
from mc2p.motion_nav.physics_adapter import PhysicsWorldView, build_physics_state
from mc2p.motion_nav.physics_types import JAVA_1_21_RULESET, TickInput, food_allows_sprint
from mc2p.motion_nav.support_surfaces import query_support_surfaces
from mc2p.motion_nav.world_model import Aabb
from mc2p.skills.navigation_session_driver import RuntimeNavigationDriver
from mc2p.skills.safe_travel_driver import (
    GEOMETRY_SAMPLE_STEP, GROUND_EPSILON, KnownWorldThreatGeometry, SafeTravelDriver,
)
from mc2p.skills.threat_facts import ThreatFacts
from mc2p.skills.threat_reaction import (
    REACTION_HORIZON_TICKS, ReactionBody, evaluate_reaction,
    evaluate_earliest_attack, prepare_attack_evaluation,
    stationary_attack,
)

# 待实验校准；单位分别是 tick、有效帧、格、格。
START_TICKS = 30
CALM_FRAMES = 10
SWITCH_MARGIN = 2.
PUSH_DISTANCE = 16.
# 待实验校准；沿用 T149/T151 的续接延迟与距离余量。
CONTINUATION_DELAY_TICKS = 8
CONTINUATION_MARGIN = 2.
RUN_SAMPLE_STEP = .25


class EvasionState(StrEnum):
    IDLE = 'idle'
    EVADING = 'evading'
    FAILED = 'failed'


@dataclass(slots=True)
class EvasionStats:
    goal_changes: int = 0
    direction_changes: int = 0
    oscillations: int = 0
    invalid_fact_frames: int = 0
    invalid_fact_reasons: dict[str, int] = field(default_factory=dict)
    idle_frames: int = 0
    evading_frames: int = 0
    evading_slow_frames: int = 0
    driver_ns: list[int] = field(default_factory=list)
    decision_reports: list[dict] = field(default_factory=list)
    goal_submissions: list[dict] = field(default_factory=list)
    prediction_actuals: list[dict] = field(default_factory=list)
    calibration: dict = field(default_factory=dict)
    path_reports: list[dict] = field(default_factory=list)


@dataclass(frozen=True, slots=True)
class EvasionCandidate:
    direction: tuple[float, float]
    run: float
    trajectory: tuple
    earliest: int | None
    band: int
    separation: float


class EvasionDriver:
    """One persistent point goal, revised as destination-free flight proceeds."""
    def __init__(self, navigation: RuntimeNavigationDriver, *, task_id: str,
                 goal_id: str, profiles, use_mob_paths: bool = False):
        if not isinstance(navigation, RuntimeNavigationDriver):
            raise ContractViolation('evasion requires formal navigation')
        require_identifier(task_id, 'evasion task')
        require_identifier(goal_id, 'evasion goal')
        self.navigation, self.profiles = navigation, profiles
        self.use_mob_paths = use_mob_paths
        # The first observed geometry stays attached to this sampled-path token.
        # A changed revision cannot make an old token fresh again.
        self._path_geometry = {}
        self.task_id, self.goal_id = task_id, goal_id
        self.state, self.reason = EvasionState.IDLE, 'not_started'
        self.stats, self.facts = EvasionStats(), ThreatFacts()
        self.reaction = None
        self.direction = self.target = None
        self._frame = self._geometry = self._previous_body = None
        self._revision, self._calm_frames = 1, 0
        self._prepared_controls = None
        self._direction_history = []
        self._in_band_zero = False
        self._predictions = []
        self._slipperiness = default_block_motion_catalog().air_slipperiness
        self._retention = self._slipperiness * physics._AIR_RETENTION
        self._movement_speed = _ORDINARY_PLAYER_ASSUMPTIONS['movement_speed_attribute']
        self.continuation_threshold = None

    _point_goal = staticmethod(SafeTravelDriver._point_goal)

    def _acceleration(self, sprint):
        speed = self._movement_speed * (physics._SPRINT_SPEED_MULTIPLIER if sprint else 1.)
        acceleration = speed * physics._GROUND_ACCELERATION_NUMERATOR / self._slipperiness**3
        # Reuse vanilla's retained forward input rather than hand-writing it.
        return physics._input_velocity(0., 1., acceleration, 0.)[1]

    def _initialize_physics(self, frame):
        """Calibrate once with step, recentering to avoid depending on a long lane."""
        state = build_physics_state(frame, JAVA_1_21_RULESET,
                                    _ORDINARY_PLAYER_ASSUMPTIONS).require_state()
        origin = state.position
        state = replace(state, on_ground=True, sprinting=False, sneaking=False,
                        velocity_blocks_per_tick=(0., -state.gravity_attribute, 0.),
                        food_points=20)
        world = PhysicsWorldView(frame.world, JAVA_1_21_RULESET)
        self._movement_speed = state.movement_speed_attribute
        def advance(current, tick_input):
            result = physics.step(current, tick_input, world, JAVA_1_21_RULESET)
            if result.next_state is None:
                raise RuntimeError('evasion startup physics calibration: '+str(result))
            following = result.next_state
            delta = tuple(b-a for a,b in zip(current.position, following.position))
            return replace(following, position=origin), delta
        resting = state
        for _ in range(120):
            state, displacement = advance(state, TickInput(1.,0.,False,False,True,0.))
        full_speed = math.hypot(displacement[0], displacement[2])
        full_state = state
        coast, coast_steps = 0., []
        for tick in range(120):
            state, displacement = advance(state, TickInput(0.,0.,False,False,False,0.))
            distance = math.hypot(displacement[0], displacement[2])
            coast += distance
            coast_steps.append(distance)
            if not any(state.velocity_blocks_per_tick[i] for i in (0,2)):
                break
        self.continuation_threshold = coast + CONTINUATION_DELAY_TICKS*full_speed + CONTINUATION_MARGIN
        errors = {}
        for name, initial, yaw in (('rest',resting,0.), ('turn_90',full_state,math.pi/2),
                                    ('turn_180',full_state,math.pi)):
            # Explicit conversion: step stores post-damping velocity; the cheap
            # model and all logged speeds use actual per-tick displacement.
            actual_velocity = tuple(v/self._retention if i != 1 else 0.
                                    for i,v in enumerate(initial.velocity_blocks_per_tick))
            body = ReactionBody(origin, actual_velocity, full_speed, on_ground=True)
            direction = (-math.sin(yaw), math.cos(yaw))
            predicted = self._trajectory(body, direction, sprint=True)
            current, cumulative, rows = initial, list(origin), []
            for tick in range(1,REACTION_HORIZON_TICKS+1):
                current, delta = advance(current, TickInput(1.,0.,False,False,True,yaw))
                cumulative = [a+b for a,b in zip(cumulative,delta)]
                rows.append(math.hypot(predicted[tick][1][0]-cumulative[0],
                                       predicted[tick][1][2]-cumulative[2]))
            errors[name] = rows
        self.stats.calibration = dict(braking_distance=coast,
            sprint_full_speed_blocks_per_tick=full_speed,
            continuation_threshold=self.continuation_threshold,
            coast_displacements=coast_steps, position_errors_by_tick=errors,
            maximum_position_error={name:max(rows) for name,rows in errors.items()},
            note='二维位移递推不模拟 step 的逐轴微小残余清零；尾部误差逐 tick 保留。')

    def start(self, now_ns):
        frame = self.navigation.session.ingest(self.navigation.runtime.observation)
        self._frame, self._geometry = frame, KnownWorldThreatGeometry(frame.world)
        self._initialize_physics(frame)
        self.target = frame.body.position
        self.navigation.start(self.goal_id, self._revision, self._point_goal(self.target), now_ns,
            task_id=self.task_id, reach_policy=GoalReachPolicy.KEEP_ACTIVE_ON_REACH,
            planning_policy=GoalPlanningPolicy.PROVED_LOCAL_DIRECT_THEN_BACKGROUND,
            urgency=NavigationUrgency.URGENT)
        self.state, self.reason = EvasionState.IDLE, 'idle'

    def _update_geometry(self, world):
        previous = None if self._geometry is None else self._geometry.world
        if (previous is None or previous.session != world.session
                or previous.geometry_revision != world.geometry_revision):
            self._geometry = KnownWorldThreatGeometry(world)
        else:
            # Cells only supply collision/fluid geometry here. Keep their
            # cache, but query uncached cells through the fresh WorldView.
            self._geometry.world = world

    def _body(self, frame):
        current = frame.body
        previous = self._previous_body
        if previous is not None and current.movement_tick_id != previous.movement_tick_id:
            ticks = (current.movement_tick_id-previous.movement_tick_id
                     if current.movement_tick_id is not None and previous.movement_tick_id is not None else 1)
            velocity = tuple((b-a)/max(1,ticks) for a,b in zip(previous.position,current.position))
        else:
            # No displacement history is available at cold start. Use the
            # explicit stored-to-displacement conversion only for this frame.
            velocity = tuple(v*self.profiles.ground.tick_seconds/self._retention
                             if i != 1 else 0. for i,v in enumerate(current.velocity_blocks_per_second))
        self._previous_body = current
        box = current.body_box
        return ReactionBody(current.position, velocity,
            self.stats.calibration['sprint_full_speed_blocks_per_tick'],
            (box.max_x-box.min_x,box.max_y-box.min_y,box.max_z-box.min_z),
            on_ground=current.is_on_ground)

    def _trajectory(self, body, direction, *, run=math.inf, sprint=None):
        """Retain both horizontal displacement components, including inertia.

        A displacement d leaves stored velocity retention*d. Next tick adds
        input acceleration before moving, exactly the ground operation order.
        Tiny residual clearing and wall/corner collision are intentionally omitted.
        """
        if sprint is None:
            sprint = food_allows_sprint(self._frame.body.food_points)
        acceleration = self._acceleration(sprint) if direction is not None else 0.
        x,y,z = body.position
        vx,vz = body.velocity[0],body.velocity[2]
        path = [(0,body.position)]
        travelled = 0.
        for tick in range(1,REACTION_HORIZON_TICKS+1):
            vx = vx*self._retention + (direction[0]*acceleration if direction else 0.)
            vz = vz*self._retention + (direction[1]*acceleration if direction else 0.)
            distance = math.hypot(vx,vz)
            available = max(0.,run-travelled)
            fraction = min(1.,available/distance) if distance else 0.
            x,z = x+vx*fraction,z+vz*fraction
            travelled += distance*fraction
            path.append((tick,(x,y,z)))
        return tuple(path)

    @staticmethod
    def _invalid_fact_reasons(facts, reaction):
        reasons = []
        if reaction.summary.observation_unavailable:
            reasons.append('observation_unavailable')
        if reaction.summary.coverage_uncertain:
            reasons.append('coverage_uncertain')
        # A stale/occluded sample must not veto a usable source for the same mob.
        if any(not any(s.validity == 'valid' for s in f.sources) for f in facts.entries):
            reasons.append('no_valid_source')
        if any('unsupported_attack_model' in t.earliest_attack.uncertainties for t in reaction.threats):
            reasons.append('unsupported_attack_model')
        return tuple(reasons)

    def _may_start(self, stop_earliest):
        return stop_earliest is not None and stop_earliest <= START_TICKS

    def _parking_earliest(self, facts, body, trajectory, tick, *, invalid_reasons=()):
        """Filter only the parking state transition; preserve the full reaction."""
        world = self._frame.world
        geometry_token = world.session, world.geometry_revision
        present_tokens = {(fact.identity, source.path.first_seen_server_tick)
            for fact in facts.entries for source in fact.sources
            if source.source == 'server_aggro' and source.path is not None}
        self._path_geometry = {token: revision for token, revision in self._path_geometry.items()
                               if token in present_tokens}
        excluded, reports = set(), []
        for fact in facts.entries:
            path_sources = tuple(source for source in fact.sources
                if source.source == 'server_aggro' and source.path is not None)
            # Register first sight even if another condition prevents exclusion.
            for source in path_sources:
                token = fact.identity, source.path.first_seen_server_tick
                self._path_geometry.setdefault(token, geometry_token)
            usable = next((source for source in path_sources if source.validity == 'valid'), None)
            path = usable.path if usable is not None else path_sources[0].path if path_sources else None
            report = dict(identity=fact.identity, has_path=bool(path_sources), excluded=False,
                reason='', path=None if path is None else dict(target_block=path.target_block,
                    end_node=path.end_node, reaches_target=path.reaches_target,
                    first_seen_server_tick=path.first_seen_server_tick))
            if invalid_reasons:
                reason = 'invalid_facts'
            elif usable is None:
                reason = 'c1_no_valid_server_path'
            elif path.reaches_target:
                reason = 'c1_reaches_target'
            elif body.on_ground is not True:
                reason = 'c2_not_grounded'
            elif any(tuple(math.floor(value) for value in point) != path.target_block
                     for _, point in trajectory):
                reason = 'c3_target_block_mismatch'
            elif self._path_geometry[(fact.identity, path.first_seen_server_tick)] != geometry_token:
                reason = 'c5_geometry_changed'
            else:
                reason = self._parking_attack_reason(fact, path, body, trajectory, report=report)
            report['reason'] = reason
            if reason == 'excluded':
                report['excluded'] = True
                excluded.add(fact.identity)
            reports.append(report)
        self.stats.path_reports.append(dict(tick=tick, entities=reports))
        return min((threat.earliest_attack.value for threat in self.reaction.threats
                    if threat.identity not in excluded and type(threat.earliest_attack.value) is int),
                   default=None)

    def _parking_endpoint_placements(self, path, report):
        """Use known support at the node center, retaining the old uncertain fallback."""
        endpoint = path.end_node
        x, y, z = endpoint[0]+.5, endpoint[1], endpoint[2]+.5
        world = self._frame.world
        surfaces = query_support_surfaces(world, endpoint[0], endpoint[2], y, y+1,
                                          body_width=.6, body_height=1.95)
        status = surfaces.status
        heights = []
        if status is QueryStatus.FEASIBLE:
            # The column query can choose an off-center representative. Verify
            # each candidate at the exact endpoint center with the zombie body.
            for height in sorted({surface.position[1] for surface in surfaces.surfaces
                                  if y <= surface.position[1] < y+1}):
                box = Aabb(x-.3, height, z-.3, x+.3, height+1.95, z+.3)
                clearance = sweep(box, (0., 0., 0.), world)
                support = query_support(box, world)
                if any(result.missing_cells or result.status in (QueryStatus.NEEDS_INFORMATION, QueryStatus.UNSUPPORTED)
                       for result in (clearance, support)):
                    status = (QueryStatus.NEEDS_INFORMATION
                              if (clearance.missing_cells or support.missing_cells
                                  or QueryStatus.NEEDS_INFORMATION in (clearance.status, support.status))
                              else QueryStatus.UNSUPPORTED)
                    break
                if (clearance.status is QueryStatus.FEASIBLE
                        and support.status is QueryStatus.FEASIBLE
                        and support.support_fraction >= .5):
                    heights.append(height)
        fallback = None
        if status in (QueryStatus.NEEDS_INFORMATION, QueryStatus.UNSUPPORTED):
            fallback = 'uncertain'
        elif not heights:
            status, fallback = QueryStatus.BLOCKED, 'no_standing_surface'
        if fallback is not None:
            heights = [float(y), y+.5]
        if report is not None:
            report['endpoint_support'] = dict(status=status.value, heights=heights, fallback=fallback)
        return tuple((x, height, z) for height in heights)

    def _parking_attack_reason(self, fact, path, body, trajectory, *, report=None):
        placements = self._parking_endpoint_placements(path, report)
        for source in fact.sources:
            if source.validity != 'valid':
                continue
            for _, point in trajectory:
                standing_body = replace(body, position=point)
                current = stationary_attack(source, source.position, standing_body,
                                             geometry=self._geometry)
                if current.value is not False:
                    return 'c4_current_attack' if current.value is True else 'c4_unknown_attack'
                for placement in placements:
                    attack = stationary_attack(source, placement, standing_body,
                        geometry=self._geometry, horizontal_padding=.5)
                    if attack.value is not False:
                        return 'c4_endpoint_attack' if attack.value is True else 'c4_unknown_attack'
        return 'excluded'

    def _may_stop(self):
        return True

    def _update_state(self, facts, body, stop_trajectory, stop_earliest, tick, now):
        if self.state is EvasionState.IDLE and self._may_start(stop_earliest):
            self.state, self.reason = EvasionState.EVADING, 'evading'
            self._calm_frames = 0
            self._in_band_zero = False
        elif self.state is EvasionState.EVADING:
            self._calm_frames = self._calm_frames+1 if stop_earliest is None else 0
            if body.on_ground and self._calm_frames >= CALM_FRAMES and self._may_stop():
                if self._replace(self._point_goal(stop_trajectory[-1][1]), now):
                    self.target = stop_trajectory[-1][1]
                    self.direction = None
                    self.state, self.reason = EvasionState.IDLE, 'idle'
                    self._calm_frames = 0
                    self.stats.goal_submissions.append(dict(tick=tick,revision=self._revision,
                        target=self.target,reason='calm_stop'))
                    record = self.stats.goal_submissions[-1]
                    self._record_prediction(record, stop_trajectory, 'None')

    def _candidate_directions(self, body):
        directions = [(math.cos(i*math.tau/8),math.sin(i*math.tau/8)) for i in range(8)]
        if self.direction is not None:
            directions.append(self.direction)
        for threat in self.reaction.threats:
            dx = body.position[0]-threat.predicted_position[0]
            dz = body.position[2]-threat.predicted_position[2]
            distance = math.hypot(dx,dz)
            if distance:
                directions.append((dx/distance,dz/distance))
        unique = []
        for direction in directions:
            if not any(math.dist(direction,other)<1e-7 for other in unique):
                unique.append(direction)
        return unique

    def _run_distance(self, direction, body, *, flat_groups=None):
        # Keep flat_path's exact sampled positions, including an extra midpoint
        # when floating point distance rounds just above 0.25. Only entering a
        # new integer footprint requires checking support/body cells again.
        if abs(body.position[1]-round(body.position[1])) > GROUND_EPSILON:
            return 0.
        groups = {} if flat_groups is None else flat_groups
        y, size = body.position[1], body.size
        level, top = round(y), math.ceil(y+size[1])

        def clear(x, z):
            key = (math.floor(x-size[0]/2), math.floor(x+size[0]/2-1.e-9),
                   math.floor(z-size[2]/2), math.floor(z+size[2]/2-1.e-9), level, top)
            if key not in groups:
                groups[key] = self._geometry.flat_point((x,y,z),size)
            return groups[key]

        previous = body.position
        run = 0.
        for step in range(1,round(PUSH_DISTANCE/RUN_SAMPLE_STEP)+1):
            distance = step*RUN_SAMPLE_STEP
            point = (body.position[0]+distance*direction[0],y,
                     body.position[2]+distance*direction[1])
            count = max(1,math.ceil(math.dist(previous,point)/GEOMETRY_SAMPLE_STEP))
            if any(not clear(previous[0]+(point[0]-previous[0])*n/count,
                             previous[2]+(point[2]-previous[2])*n/count)
                   for n in range(count+1)) or not clear(point[0],point[2]):
                break
            run,previous = distance,point
        return run

    def _evaluate_candidate(self, direction, facts, body, *, flat_groups=None, prepared=None):
        run = self._run_distance(direction,body,flat_groups=flat_groups)
        trajectory = self._trajectory(body,direction,run=run)
        if prepared is None:
            prepared = prepare_attack_evaluation(facts,body,geometry=self._geometry)
        earliest = evaluate_earliest_attack(prepared,trajectory=trajectory)
        band = 3 if earliest is None else 0 if earliest<=5 else 1 if earliest<=20 else 2
        endpoint = trajectory[-1][1]
        # This driver supplies no motion bounds; known-world geometry has no
        # separation certificate. Every valid prepared source is retained, just
        # as in the full candidate reaction before this timing-only extraction.
        separation = min((math.hypot(endpoint[0]-s.point[0],endpoint[2]-s.point[2])
                          for s, _ in prepared.sources),default=math.inf)
        return EvasionCandidate(direction,run,trajectory,earliest,band,separation)

    def _choose_direction(self, facts, body, tick, now):
        if not body.on_ground:
            return
        self.reaction = evaluate_reaction(facts,body,trajectory=self._trajectory(body,None),
                                         geometry=self._geometry)
        flat_groups = {}
        prepared = prepare_attack_evaluation(facts,body,geometry=self._geometry)
        candidates = [self._evaluate_candidate(d,facts,body,flat_groups=flat_groups,prepared=prepared)
                      for d in self._candidate_directions(body)]
        executable = [c for c in candidates if c.run>=1.]
        if not executable:
            self.stats.decision_reports.append(dict(tick=tick,reason='no_executable_direction'))
            return
        best = max(executable,key=lambda c:(c.band,c.separation))
        zero = best.band==0
        if zero and not self._in_band_zero:
            self.stats.decision_reports.append(dict(tick=tick,reason='no_candidate_after_5_ticks'))
        self._in_band_zero = zero
        current = next((c for c in candidates if self.direction is not None
                        and math.dist(c.direction,self.direction)<1e-7),None)
        if current is not None and current.run>=1.:
            change = (best.band>current.band or current.run<self.continuation_threshold
                      or best.band==current.band and best.separation-current.separation>=SWITCH_MARGIN)
            if not change:
                best = current
        self._submit_candidate(best,body,tick,now)

    def _remember_direction(self, tick):
        if self.direction is None:
            return
        self._direction_history = [(old_tick,direction) for old_tick,direction in self._direction_history
                                   if tick-old_tick<=20 and math.dist(direction,self.direction)>1e-7]
        self._direction_history.append((tick,self.direction))

    def _replace(self, goal, now):
        revision = self._revision+1
        if not self.navigation.replace_goal(self.goal_id,revision,goal,now):
            self.state,self.reason = EvasionState.FAILED,'replace_goal_rejected'
            self.stats.decision_reports.append(dict(reason=self.reason,revision=revision))
            return False
        self._revision = revision
        self.stats.goal_changes += 1
        return True

    def _submit_candidate(self, candidate, body, tick, now):
        if candidate.run<1. or not body.on_ground:
            return
        changed = self.direction is None or math.dist(self.direction,candidate.direction)>1e-7
        remaining = (math.inf if self.target is None else
            (self.target[0]-body.position[0])*candidate.direction[0]
            +(self.target[2]-body.position[2])*candidate.direction[1])
        if not changed and remaining>self.continuation_threshold:
            self._remember_direction(tick)
            return
        direction = candidate.direction
        target = (body.position[0]+min(PUSH_DISTANCE,candidate.run)*direction[0],body.position[1],
                  body.position[2]+min(PUSH_DISTANCE,candidate.run)*direction[1])
        if not self._replace(self._point_goal(target),now):
            return
        if changed and self.direction is not None:
            self.stats.direction_changes += 1
            if any(tick-old_tick<=20 and sum(a*b for a,b in zip(direction,old_direction))>=math.cos(math.radians(30))
                   for old_tick,old_direction in self._direction_history):
                self.stats.oscillations += 1
        self.direction,self.target = direction,target
        self._remember_direction(tick)
        mode = 'Sprint' if food_allows_sprint(self._frame.body.food_points) else 'Walk'
        record = dict(tick=tick,revision=self._revision,target=target,direction=direction,
            run=candidate.run,earliest=candidate.earliest,band=candidate.band,
            separation=candidate.separation)
        self.stats.goal_submissions.append(record)
        self._record_prediction(record,candidate.trajectory,mode)

    def _record_prediction(self, record, trajectory, mode):
        predicted = [tuple(b-a for a,b in zip(trajectory[i-1][1],trajectory[i][1]))
                     for i in range(1,6)]
        record.update(predicted_mode=mode,predicted_displacements=predicted,actual=[],complete=False)
        self.stats.prediction_actuals.append(record)
        self._predictions.append(record)

    def prepare_proposals(self, owner_deadline_ns, *, now_ns=None):
        if self.state is EvasionState.FAILED:
            self._prepared_controls = None
            return ()
        if self.navigation.source is None or self.navigation.state.value in {
                'ready','success','failed','cancelled','stopped','interaction_required','unresolved'}:
            self.state,self.reason = EvasionState.FAILED,self.navigation.reason
            self._prepared_controls = None
            return ()
        observation = self.navigation.runtime.observation
        now = observation.received_at_monotonic_ns if now_ns is None else now_ns
        self.facts.update(observation,now_ns=now)
        facts = self.facts.snapshot(now)
        frame = self.navigation.session.ingest(observation)
        self._frame = frame
        self._update_geometry(frame.world)
        body = self._body(frame)
        tick = frame.body.movement_tick_id or observation.sequence_id
        if not self.navigation.session.report.terminal:
            started = perf_counter_ns()
            stop_trajectory = self._trajectory(body,None)
            self.reaction = evaluate_reaction(facts,body,trajectory=stop_trajectory,geometry=self._geometry)
            invalid_reasons = self._invalid_fact_reasons(facts,self.reaction)
            stop_earliest = self.reaction.earliest_attack_tick
            if self.use_mob_paths:
                stop_earliest = self._parking_earliest(facts,body,stop_trajectory,tick,
                                                     invalid_reasons=invalid_reasons)
            if invalid_reasons:
                self.stats.invalid_fact_frames += 1
                for reason in invalid_reasons:
                    self.stats.invalid_fact_reasons[reason] = self.stats.invalid_fact_reasons.get(reason,0)+1
            else:
                self._update_state(facts,body,stop_trajectory,stop_earliest,tick,now)
                if self.state is EvasionState.EVADING:
                    self._choose_direction(facts,body,tick,now)
            self.stats.driver_ns.append(perf_counter_ns()-started)
        self.stats.idle_frames += int(self.state is EvasionState.IDLE)
        self.stats.evading_frames += int(self.state is EvasionState.EVADING)
        self.stats.evading_slow_frames += int(self.state is EvasionState.EVADING and body.on_ground
                                             and math.hypot(body.velocity[0],body.velocity[2])<.1)
        if self.state is EvasionState.FAILED:
            self._prepared_controls = None
            return ()
        proposals = self.navigation.prepare_proposals(owner_deadline_ns)
        self._prepared_controls = proposals
        return proposals

    tick = prepare_proposals

    def advance_prepared(self, profile=None, *, proposals=None):
        before = self._frame.body.position
        prepared = self.navigation.prepared_proposal
        control = None if prepared is None else prepared.route_control
        controller = None if control is None else getattr(control.executor,'_controller',None)
        controller_profile = getattr(controller,'mode_profile',None)
        controller_mode = None if controller_profile is None else controller_profile.mode.value
        route_mode = None
        if control is not None and prepared.route_decision is not None:
            action = control.route.action_route.actions[prepared.route_decision.action_index]
            transition = getattr(action,'transition',None)
            route_mode = None if transition is None else transition.mode.value
        frame = None if prepared is None else prepared.control_frame
        movement_ids = {item.intent.intent_id for item in (() if frame is None else frame.intents)
                        if item.intent.movement is not None}
        controls = self._prepared_controls if proposals is None else proposals
        self._prepared_controls = None
        result = self.navigation.advance_prepared(profile or BehaviorProfileV0(),proposals=controls)
        own = self.navigation.runtime.observation.self_state.value
        if own is not None:
            position = (own.position.x,own.position.y,own.position.z)
            displacement = tuple(b-a for a,b in zip(before,position))
            movement = self.navigation.last_frame_diagnostics.action_movement
            input_mode = ('Sprint' if movement.sprint else 'Walk') if movement is not None and (movement.forward or movement.strafe) else 'None'
            selected = (() if result.decision is None else result.decision.selected_intents)
            navigation_selected = any(kind=='movement' and identity in movement_ids for kind,identity in selected)
            mode = (controller_mode or route_mode or input_mode) if navigation_selected else 'None'
            for record in tuple(self._predictions):
                index = len(record['actual'])
                predicted = record['predicted_displacements'][index]
                record['actual'].append(dict(tick=own.movement_tick_id,mode=mode,input_mode=input_mode,
                    controller_mode=controller_mode,route_mode=route_mode,navigation_selected=navigation_selected,
                    displacement=displacement,position_error=math.dist(predicted,displacement)))
                if len(record['actual'])==5:
                    record['complete'] = True
                    record['five_tick_vector_error'] = math.dist(
                        tuple(sum(p[i] for p in record['predicted_displacements']) for i in range(3)),
                        tuple(sum(p['displacement'][i] for p in record['actual']) for i in range(3)))
                    self._predictions.remove(record)
        if result.decision is None or self.navigation.state.value in {'failed','unresolved','stopped','cancelled'}:
            self.state,self.reason = EvasionState.FAILED,self.navigation.reason
        return result
