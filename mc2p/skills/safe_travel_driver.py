"""D146 flat-ground travel parent; navigation retains sole control ownership.

All tuning constants below are 待实验校准. Risk estimates are opportunities,
not promises of damage; missing trusted mob bounds remain explicitly unknown.
"""
from __future__ import annotations

from dataclasses import dataclass, field, replace
from enum import StrEnum
import math
from types import SimpleNamespace

from mc2p.contracts.behavior import BehaviorProfileV0
from mc2p.contracts.common import ContractViolation, require_identifier
from mc2p.contracts.server_aggro import SERVER_AGGRO_MAX_AGE_NS
from mc2p.motion_nav.goal_planning_policy import GoalPlanningPolicy
from mc2p.motion_nav.goal_reach_policy import GoalReachPolicy
from mc2p.motion_nav.ground_modes import NavigationUrgency
from mc2p.motion_nav.movement_transition import GoalState, GoalSupport, MovementMode
from mc2p.motion_nav.route_risk import (
    RouteRiskDisposition as D, RouteRiskHook as H, RouteRiskVerdict,
    admission_preview,
)
from mc2p.motion_nav.world_model import Aabb, CellKnowledge
from mc2p.skills.navigation_session_driver import RuntimeNavigationDriver
from mc2p.skills.engagement_memory import POSITION_FRESHNESS_NS
from mc2p.skills.threat_cost_recipe import ThreatCostRecipe, usable_threat_route_costs
from mc2p.skills.threat_facts import ThreatFacts
from mc2p.skills.threat_reaction import (
    IMMINENT_ATTACK_TICKS, ReactionBody, ReactionEvidence, evaluate_reaction,
)

# 待实验校准；距离单位为格，时间单位为 tick / ns。
REPLAN_ATTACK_TICKS = 20
RETREAT_DISTANCES = (3., 5.)
RETREAT_DIRECTIONS = 8
MAX_EXTRA_RETREATS = 3
GEOMETRY_SAMPLE_STEP = .25
GOAL_HALF_EXTENT = .25
GOAL_SPEED_LIMIT = .6
GROUND_EPSILON = 1.e-5
COST_COVERAGE_MARGIN = 6
COST_REFRESH_LEAD_NS = 200_000_000
UPPER_DECISION_REPEAT_TICKS = 100


class SafeTravelState(StrEnum):
    READY = 'ready'
    TRAVELLING = 'travelling'
    RETREATING = 'retreating'
    ARRIVED = 'arrived'
    NEEDS_DECISION = 'needs_decision'
    FAILED = 'failed'


@dataclass(slots=True)
class SafeTravelStats:
    goal_changes: int = 0
    search_requests: int = 0
    route_changes: int = 0
    retreats: int = 0
    warning_to_effective_ticks: list[int] = field(default_factory=list)
    table_frames: int = 0
    total_frames: int = 0
    table_returns: list[dict] = field(default_factory=list)
    search_events: list[dict] = field(default_factory=list)
    decision_reports: list[dict] = field(default_factory=list)


def risk_disposition(earliest, *, hook, baseline=None, supported=True):
    """A rejects only imminent deterioration; B reports absolute urgency."""
    if not supported:
        return D.UNSUPPORTED
    if earliest is None or earliest > REPLAN_ATTACK_TICKS:
        return D.ALLOW
    if earliest <= IMMINENT_ATTACK_TICKS and (hook is H.EXECUTION
            or baseline is None or earliest < baseline):
        return D.RETREAT_REQUIRED
    return D.PREFER_REPLAN


def straight_trajectory(start, end, speed):
    duration = max(1, math.ceil(math.dist(start, end) / speed))
    return tuple((tick, tuple(start[i]+(end[i]-start[i])*tick/duration for i in range(3)))
                 for tick in range(duration+1))


class KnownWorldThreatGeometry:
    """Collision eye rays from lawful cell knowledge; no separation proof."""
    def __init__(self, world):
        self.world = world
        self._cells = {}

    def cell(self, position):
        if position not in self._cells:
            self._cells[position] = self.world.cell(position)
        return self._cells[position]

    def separation(self, sample, body, trajectory, horizon_ticks, *, now_ns):
        return ReactionEvidence(None, (), ('no_movement_separation_certificate',))

    def line_of_sight(self, start, end):
        low = tuple(math.floor(min(a, b)) for a, b in zip(start, end))
        high = tuple(math.floor(max(a, b)) for a, b in zip(start, end))
        unknown = False
        for x in range(low[0], high[0]+1):
            for y in range(low[1], high[1]+1):
                for z in range(low[2], high[2]+1):
                    cell = self.cell((x, y, z))
                    if cell.knowledge is CellKnowledge.UNKNOWN:
                        unknown = True
                        continue
                    block = cell.block
                    if block is None or block.collision_kind == 'empty':
                        continue
                    if block.collision_kind == 'unsupported':
                        unknown = True
                        continue
                    for box in block.world_boxes((x, y, z)):
                        enter, leave = 0., 1.
                        for axis, (a, b) in enumerate(zip(start, end)):
                            lo, hi = box.as_tuple()[axis], box.as_tuple()[axis+3]
                            delta = b-a
                            if abs(delta) < 1.e-12:
                                if not lo <= a <= hi:
                                    leave = -1.
                                    break
                            else:
                                aa, bb = (lo-a)/delta, (hi-a)/delta
                                enter, leave = max(enter, min(aa, bb)), min(leave, max(aa, bb))
                        if enter <= leave and leave >= 0 and enter <= 1:
                            return ReactionEvidence(False, ('known_collision_eye_ray',))
        return ReactionEvidence(None if unknown else True, ('known_collision_eye_ray',),
                                ('unknown_ray_cells',) if unknown else ())

    def flat_point(self, point, size=(.6, 1.8, .6)):
        x, y, z = point
        if abs(y-round(y)) > GROUND_EPSILON:
            return False
        for xx in range(math.floor(x-size[0]/2), math.floor(x+size[0]/2-1.e-9)+1):
            for zz in range(math.floor(z-size[2]/2), math.floor(z+size[2]/2-1.e-9)+1):
                support = self.cell((xx, round(y)-1, zz))
                if (support.block is None or support.block.collision_kind != 'full_cube'
                        or support.block.fluid):
                    return False
                for yy in range(round(y), math.ceil(y+size[1])):
                    cell = self.cell((xx, yy, zz))
                    if cell.knowledge is CellKnowledge.UNKNOWN:
                        return False
                    if cell.block is not None and (cell.block.collision_kind != 'empty' or cell.block.fluid):
                        return False
        return True

    def flat_path(self, points, *, size=(.6, 1.8, .6)):
        if not points:
            return False
        level = points[0][1]
        if any(abs(p[1]-level) > GROUND_EPSILON for p in points):
            return False
        for a, b in zip(points, points[1:]):
            count = max(1, math.ceil(math.dist(a, b)/GEOMETRY_SAMPLE_STEP))
            if any(not self.flat_point(tuple(a[i]+(b[i]-a[i])*n/count for i in range(3)), size)
                   for n in range(count+1)):
                return False
        return self.flat_point(points[-1], size)


class SafeTravelRiskPolicy:
    """One frame's read-only inputs; callbacks never call navigation."""
    def __init__(self, facts, body, geometry, baseline):
        self.facts, self.body, self.geometry, self.baseline = facts, body, geometry, baseline
        self.assessments = []

    def __call__(self, value):
        # An involuntary airborne recovery keeps its landing owner. Only
        # planned route geometry is restricted to this stage's flat ground.
        parts = value.route_geometry
        supported = all(k == 'walk' for k in value.action_kinds)
        supported &= all(self.geometry.flat_path(part, size=self.body.size) for part in parts)
        body = replace(self.body, position=value.position,
                       velocity=value.velocity_blocks_per_tick, on_ground=value.on_ground)
        reaction = evaluate_reaction(self.facts, body, trajectory=value.preview,
                                     geometry=self.geometry)
        disposition = risk_disposition(reaction.earliest_attack_tick, hook=value.hook,
            baseline=self.baseline, supported=supported)
        self.assessments.append((value, reaction, disposition))
        return RouteRiskVerdict(disposition, 'flat_threat_route')


class SafeTravelDriver:
    def __init__(self, navigation: RuntimeNavigationDriver, *, task_id: str,
                 goal_id: str, goal: GoalState, profiles):
        if not isinstance(navigation, RuntimeNavigationDriver) or type(goal) is not GoalState:
            raise ContractViolation('safe travel requires formal navigation and GoalState')
        require_identifier(task_id, 'safe travel task')
        require_identifier(goal_id, 'safe travel goal')
        self.navigation, self.profiles = navigation, profiles
        self.task_id, self.goal_id, self.goal = task_id, goal_id, goal
        self.state, self.reason = SafeTravelState.READY, 'not_started'
        self.stats = SafeTravelStats()
        self.facts = ThreatFacts()
        self.reaction = None
        self.policy = None
        self.signals = ()
        self._revision = 1
        self._retreat_goal = None
        self._retreat_revision = None
        self._extra_retreats = 0
        self._last_risk = D.ALLOW
        self._cost_version = 0
        self._cost_inflight = None
        self._pending_cost_facts = None
        self._published_identities = frozenset()
        self._last_table = None
        self._warning_tick = None
        self._warning_position = None
        self._warning_target = None
        self._last_selected_owner = None
        self._selected_route = None
        self._selected_action_index = 0
        self._hold_goal_pending = False
        self._prepared_controls = None
        self._decision_report_tick = None
        self._frame = None
        self._geometry = None

    @property
    def sprint_speed(self):
        motion = self.profiles.ground_modes.require(MovementMode.SPRINT).motion
        return motion.maximum_speed_blocks_per_second * motion.tick_seconds

    @staticmethod
    def _center(goal):
        b = goal.region
        return ((b.min_x+b.max_x)/2, (b.min_y+b.max_y)/2, (b.min_z+b.max_z)/2)

    @staticmethod
    def _point_goal(point):
        x, y, z = point
        return GoalState(Aabb(x-GOAL_HALF_EXTENT, y-.1, z-GOAL_HALF_EXTENT,
            x+GOAL_HALF_EXTENT, y+.1, z+GOAL_HALF_EXTENT), GoalSupport.SOLID,
            frozenset({MovementMode.WALK, MovementMode.SPRINT}), frozenset({'standing'}), GOAL_SPEED_LIMIT)

    def start(self, now_ns):
        self.navigation.start(self.goal_id, 1, self.goal, now_ns, task_id=self.task_id,
            reach_policy=GoalReachPolicy.KEEP_ACTIVE_ON_REACH,
            planning_policy=GoalPlanningPolicy.PROVED_LOCAL_DIRECT_THEN_BACKGROUND,
            urgency=NavigationUrgency.URGENT)
        self.state, self.reason = SafeTravelState.TRAVELLING, 'travelling'

    def _body(self, frame):
        box = frame.body.body_box
        return ReactionBody(frame.body.position,
            tuple(v*self.profiles.ground.tick_seconds for v in frame.body.velocity_blocks_per_second), self.sprint_speed,
            (box.max_x-box.min_x, box.max_y-box.min_y, box.max_z-box.min_z),
            on_ground=frame.body.is_on_ground)

    def _baseline_preview(self, frame):
        route = self._selected_route
        owners = self.navigation.session.diagnostics
        if route is not None and route.route_id not in {
                owners.incumbent_route_id, owners.pending_route_id}:
            route = None
        if route is None:
            return ((0, frame.body.position), (REPLAN_ATTACK_TICKS, frame.body.position))
        index = min(self._selected_action_index, len(route.action_route.actions)-1)
        actions = route.action_route.actions[index:]
        # Trim already traversed points only for this estimated A comparison.
        # B always receives the navigation hook's actual one-tick preview.
        first = actions[0]
        fixed = getattr(first, 'fixed_route', None)
        if fixed is not None and len(fixed.points) > 1:
            p = frame.body.position
            def distance(i):
                a, b = fixed.points[i], fixed.points[i+1]
                aa, bb = (a.x, a.y, a.z), (b.x, b.y, b.z)
                dd = sum((bb[j]-aa[j])**2 for j in range(3))
                t = min(1., max(0., sum((p[j]-aa[j])*(bb[j]-aa[j]) for j in range(3))/dd)) if dd else 0.
                return math.dist(p, tuple(aa[j]+t*(bb[j]-aa[j]) for j in range(3)))
            nearest = min(range(len(fixed.points)-1), key=distance)
            from mc2p.motion_nav.fixed_route import FixedRoute, RoutePoint
            shortened = FixedRoute(fixed.route_id, (RoutePoint(*p),)+fixed.points[nearest+1:])
            first = replace(first, fixed_route=shortened)
            actions = (first,)+actions[1:]
        remaining = SimpleNamespace(action_route=replace(route.action_route, actions=actions),
            fixed_route=getattr(first, 'fixed_route', None))
        return admission_preview(frame, remaining, self.profiles.ground, self.profiles.ground_modes)[0]

    def _replace(self, goal, now_ns):
        self._revision += 1
        accepted = self.navigation.replace_goal(self.goal_id, self._revision, goal, now_ns)
        if accepted:
            self.stats.goal_changes += 1
        return accepted

    def _decision(self, reason, tick, now_ns):
        first = self.state is not SafeTravelState.NEEDS_DECISION
        self.state, self.reason = SafeTravelState.NEEDS_DECISION, reason
        if first:
            self._hold_goal_pending = True
        if (self._hold_goal_pending and self._frame.body.is_on_ground
                and self._geometry.flat_point(self._frame.body.position)):
            # Airborne recovery keeps its owner until a supported hold exists.
            self._replace(self._point_goal(self._frame.body.position), now_ns)
            self._hold_goal_pending = False
        if (self._decision_report_tick is None
                or tick-self._decision_report_tick >= UPPER_DECISION_REPEAT_TICKS):
            self.stats.decision_reports.append({'tick': tick, 'reason': reason})
            self._decision_report_tick = tick

    def retreat_candidates(self, facts, body, geometry):
        candidates = []
        for distance in RETREAT_DISTANCES:
            for direction in range(RETREAT_DIRECTIONS):
                angle = direction*math.tau/RETREAT_DIRECTIONS
                point = (body.position[0]+distance*math.cos(angle), body.position[1],
                         body.position[2]+distance*math.sin(angle))
                if not geometry.flat_path((body.position, point), size=body.size):
                    continue
                trajectory = straight_trajectory(body.position, point, self.sprint_speed)
                result = evaluate_reaction(facts, body, trajectory=trajectory, geometry=geometry)
                candidates.append((point, result.earliest_attack_tick, trajectory))
        return tuple(candidates)

    def _retreat(self, facts, body, tick, now_ns):
        if not body.on_ground:
            # Knockback is not a flat-ground route. Let navigation land first.
            return
        candidates = self.retreat_candidates(facts, body, self._geometry)
        if not candidates:
            self._decision('无安全撤离动作', tick, now_ns)
            return
        point, _, _ = max(candidates, key=lambda c: math.inf if c[1] is None else c[1])
        goal = self._point_goal(point)
        if self._replace(goal, now_ns):
            self._retreat_goal = goal
            self._retreat_revision = self._revision
            self.state, self.reason = SafeTravelState.RETREATING, 'retreating'
            self.stats.retreats += 1
            self._warning_target = point

    def _refresh_costs(self, facts, frame, now_ns):
        session = self.navigation.session
        table = session.latest_route_costs
        if table is not None and table.identity != self._last_table:
            self._last_table = table.identity
            # Keep the returned original sample basis, including per-source ages.
            remaining = SERVER_AGGRO_MAX_AGE_NS-(now_ns-table.basis.sampled_at_ns)
            for _, sources in table.basis.source_basis[2]:
                source_remaining = [
                    (SERVER_AGGRO_MAX_AGE_NS if sample[0] == 'server_aggro' else POSITION_FRESHNESS_NS)
                    -sample[3]-(now_ns-sample[2])
                    for sample in sources if sample[4] == 'valid']
                remaining = min(remaining, max(source_remaining, default=-1))
            self.stats.table_returns.append({'tick': frame.body.movement_tick_id,
                'identity': table.identity, 'remaining_ns': remaining})
        if self._cost_inflight is not None and (table is not None and table.identity == self._cost_inflight
                or not session.diagnostics.planning_work_owned):
            self._cost_inflight = None
        usable = usable_threat_route_costs(table, facts, world_session=frame.session.value,
            geometry_version=frame.world.geometry_revision, body_position=frame.body.position, now_ns=now_ns)
        self.stats.total_frames += 1
        self.stats.table_frames += int(usable.usable)
        identities = frozenset(f.identity for f in facts.entries)
        soon = usable_threat_route_costs(table, replace(facts, decision_ns=now_ns+COST_REFRESH_LEAD_NS),
            world_session=frame.session.value, geometry_version=frame.world.geometry_revision,
            body_position=frame.body.position, now_ns=now_ns+COST_REFRESH_LEAD_NS)
        if self._cost_version == 0 or identities-self._published_identities or not soon.usable:
            self._pending_cost_facts = facts
        elif self._pending_cost_facts is not None:
            self._pending_cost_facts = facts
        if self._cost_inflight is not None or self._pending_cost_facts is None:
            return
        if session.diagnostics.planning_work_owned:
            return
        current = self._pending_cost_facts
        x, y, z = frame.body.position
        gx, _, gz = self._center(self.goal)
        coverage = (math.floor(min(x, gx))-COST_COVERAGE_MARGIN,
            math.ceil(max(x, gx))+COST_COVERAGE_MARGIN, round(y), round(y),
            math.floor(min(z, gz))-COST_COVERAGE_MARGIN,
            math.ceil(max(z, gz))+COST_COVERAGE_MARGIN)
        recipe = ThreatCostRecipe(self.task_id+'-costs', self._cost_version+1,
            current, coverage, movement_tick=frame.body.movement_tick_id or 0)
        if session.publish_cost_recipe(recipe, build_only=self._cost_version != 0):
            self._cost_version += 1
            self._cost_inflight = recipe.identity
            self._published_identities = identities
            self._pending_cost_facts = None

    def tick(self, owner_deadline_ns, *, now_ns=None):
        """Prepare one frame; an ended navigation returns () with no prepared frame.

        Session failure can still retain a STOPPING body owner. Such frames
        keep using navigation's landing protection. Once Runtime cannot prepare,
        state becomes FAILED and callers must not call advance_prepared().
        """
        return self.prepare_proposals(owner_deadline_ns, now_ns=now_ns)

    def prepare_proposals(self, owner_deadline_ns, *, now_ns=None):
        """Use tick's no-prepared-frame terminal return convention."""
        if self.navigation.source is None or self.navigation.state.value in {
                'ready', 'success', 'failed', 'cancelled', 'stopped',
                'interaction_required', 'unresolved'}:
            self.state, self.reason = SafeTravelState.FAILED, self.navigation.reason
            self._prepared_controls = None
            return ()
        observation = self.navigation.runtime.observation
        now = observation.received_at_monotonic_ns if now_ns is None else now_ns
        self.facts.update(observation, now_ns=now)
        facts = self.facts.snapshot(now)
        frame = self.navigation.session.ingest(observation)
        self._frame, self._geometry = frame, KnownWorldThreatGeometry(frame.world)
        if self.navigation.session.report.terminal:
            # A failed business task may still owe its airborne stopping tail.
            proposals = self.navigation.prepare_proposals(owner_deadline_ns)
            self._prepared_controls = proposals
            self.signals = self.navigation.prepared_proposal.route_risk_signals
            return proposals
        body = self._body(frame)
        tick = frame.body.movement_tick_id or observation.sequence_id
        preview = self._baseline_preview(frame)
        self.reaction = evaluate_reaction(facts, body, trajectory=preview, geometry=self._geometry)
        baseline = self.reaction.earliest_attack_tick
        self.policy = SafeTravelRiskPolicy(facts, body, self._geometry, baseline)
        self.navigation.session.select_route_risk(self.policy, fact_basis=f'{self.task_id}-facts-{facts.version}-{observation.sequence_id}')
        prior_b = tuple(s for s in self.signals if s.hook is H.EXECUTION)
        retreat = self.reaction.immediate_retreat or any(s.disposition is D.RETREAT_REQUIRED for s in prior_b)
        unsupported = any(s.disposition is D.UNSUPPORTED for s in self.signals)
        if retreat and self._warning_tick is None and self.state is not SafeTravelState.RETREATING:
            self._warning_tick, self._warning_position = tick, body.position
        if unsupported:
            self._decision('能力不足：仅支持同层完整方块地面', tick, now)
        elif self.state not in {SafeTravelState.NEEDS_DECISION, SafeTravelState.ARRIVED, SafeTravelState.FAILED}:
            reached = self.navigation.session.report.observed_goal_status
            reached = reached is not None and reached.value == 'satisfied'
            if self.state is SafeTravelState.RETREATING and reached:
                target = self._center(self.goal)
                if self._geometry.flat_path((body.position, target), size=body.size):
                    back = evaluate_reaction(facts, body,
                        trajectory=straight_trajectory(body.position, target, self.sprint_speed), geometry=self._geometry)
                    rank = {D.ALLOW: 0, D.PREFER_REPLAN: 1, D.RETREAT_REQUIRED: 2, D.UNSUPPORTED: 3}
                    current_band = risk_disposition(baseline, hook=H.EXECUTION)
                    back_band = risk_disposition(back.earliest_attack_tick, hook=H.EXECUTION)
                else:
                    rank, current_band, back_band = {D.ALLOW: 0, D.UNSUPPORTED: 3}, D.ALLOW, D.UNSUPPORTED
                if rank[back_band] <= rank[current_band]:
                    self._replace(self.goal, now)
                    self._retreat_goal = None
                    self.state, self.reason = SafeTravelState.TRAVELLING, 'resuming_goal'
                elif self._extra_retreats < MAX_EXTRA_RETREATS:
                    self._extra_retreats += 1
                    self._retreat(facts, body, tick, now)
                else:
                    self._decision('需要上层决定', tick, now)
            elif retreat and self.state is not SafeTravelState.RETREATING:
                self._retreat(facts, body, tick, now)
            elif reached and self.state is SafeTravelState.TRAVELLING:
                self.state, self.reason = SafeTravelState.ARRIVED, 'arrived'
        if self.state is SafeTravelState.NEEDS_DECISION:
            self._decision(self.reason, tick, now)
        self._refresh_costs(facts, frame, now)
        current_risk = max((risk_disposition(baseline, hook=H.EXECUTION),
            *(s.disposition for s in prior_b)),
            key=lambda d: (D.ALLOW, D.PREFER_REPLAN, D.RETREAT_REQUIRED, D.UNSUPPORTED).index(d))
        self._consider_search(current_risk, tick)
        proposals = self.navigation.prepare_proposals(owner_deadline_ns)
        self._prepared_controls = proposals
        self.signals = self.navigation.prepared_proposal.route_risk_signals
        return proposals

    def _consider_search(self, current_risk, tick):
        order = (D.ALLOW, D.PREFER_REPLAN, D.RETREAT_REQUIRED, D.UNSUPPORTED)
        if order.index(current_risk) > order.index(self._last_risk):
            requested = self.navigation.session.request_cost_replan()
            self.stats.search_requests += int(requested)
            self.stats.search_events.append({'tick': tick, 'from': self._last_risk.value,
                'to': current_risk.value, 'requested': requested})
        self._last_risk = current_risk

    def advance_prepared(self, profile=None, *, proposals=None):
        prepared = self.navigation.prepared_proposal
        before = self._frame.body.position
        route = self.navigation.session.active_route
        if prepared is not None and (route is None or route.route_id != prepared.route_owner_id):
            route = self._selected_route
        route_is_retreat = (prepared is not None and route is not None
            and route.route_id == prepared.route_owner_id
            and route.goal_revision == self._retreat_revision)
        control = None if prepared is None else prepared.control_frame
        movement_ids = {item.intent.intent_id for item in (() if control is None else control.intents)
                        if item.intent.movement is not None}
        controls = self._prepared_controls if proposals is None else proposals
        self._prepared_controls = None
        result = self.navigation.advance_prepared(profile or BehaviorProfileV0(), proposals=controls)
        if result.decision is None:
            self.state, self.reason = SafeTravelState.FAILED, self.navigation.reason
            return result
        selected = (() if result.decision is None else result.decision.selected_intents)
        navigation_selected = any(kind == 'movement' and identity in movement_ids for kind, identity in selected)
        if prepared is not None and navigation_selected:
            owner = prepared.route_owner_id
            current_owner = self.navigation.session.diagnostics.incumbent_route_id
            if owner is not None and owner == current_owner and route is not None and route.route_id == owner:
                self._selected_route = route
                if prepared.route_decision is not None:
                    self._selected_action_index = prepared.route_decision.action_index
            if owner is not None and owner == current_owner and owner != self._last_selected_owner:
                if self._last_selected_owner is not None:
                    self.stats.route_changes += 1
                self._last_selected_owner = owner
            if route_is_retreat and self._warning_tick is not None and self._warning_target is not None:
                observation = self.navigation.runtime.observation
                own = observation.self_state.value
                if own is not None:
                    position = (own.position.x, own.position.y, own.position.z)
                    target = self._warning_target
                    movement = self.navigation.last_frame_diagnostics.action_movement
                    effective = movement is not None and (movement.forward or movement.strafe)
                    effective &= sum((position[i]-before[i])*(target[i]-before[i]) for i in (0, 2)) > 1.e-6
                    if effective:
                        tick = own.movement_tick_id
                        self.stats.warning_to_effective_ticks.append(tick-self._warning_tick)
                        self._warning_tick = self._warning_position = self._warning_target = None
        if self.navigation.state.value in {'failed', 'unresolved', 'stopped', 'cancelled'}:
            self.state, self.reason = SafeTravelState.FAILED, self.navigation.reason
        return result
