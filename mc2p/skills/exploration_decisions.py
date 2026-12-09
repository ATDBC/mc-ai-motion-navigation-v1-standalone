"""Choose a destination and publish the worker's known route geometry."""
from __future__ import annotations

from bisect import bisect_left
from collections.abc import Callable
from dataclasses import dataclass, replace
from enum import Enum
import math
import time

from mc2p.contracts.common import ContractViolation
from mc2p.motion_nav.actions.registry import ACTION_REGISTRY
from mc2p.motion_nav.exploration_route import RouteProjection, StrictAdviceLeg, SuggestedRoute
from mc2p.motion_nav.exploration_search import (
    ExplorationSearchClient, ExplorationSearchTask, SearchIdentity, face_id, fact_value,
)
from mc2p.motion_nav.fixed_route import FixedRouteConfig
from mc2p.motion_nav.ground_navigation import merge_collinear_ground_runs
from mc2p.motion_nav.known_map_planner import SurfacePlanningRequest
from mc2p.motion_nav.motion_risk import TaskDamageBudget
from mc2p.motion_nav.movement_transition import GoalState, MovementMode, ResourceState
from mc2p.motion_nav.navigation_session import _INFORMATION_WAIT_LIMIT_FRAMES
from mc2p.motion_nav.support_surfaces import SurfaceNodeId, query_surface_by_id
from mc2p.motion_nav.terrain_change_planner import (
    MiningStep, PlacementStep, TerrainChangePolicy, TerrainLedger,
    build_required_block_mining, build_required_interaction, normalize_terrain_change_policy,
)
from mc2p.motion_nav.thin_snow import thin_snow_foundation
from mc2p.motion_nav.world_interaction import PlacementPosture, RequiredBlockMining, RequiredInteraction
from mc2p.motion_nav.world_model import Aabb, BlockPos, CellKnowledge


class ExplorationState(str, Enum):
    READY = "ready"
    EXPLORING = "exploring"
    ARRIVED = "arrived"
    NO_ROUTE = "no_route"
    FAILED = "failed"


_DESTINATION_INTERVAL_TICKS = 5
_NO_GAIN_TICKS = 10
_AIR_RANGE_BLOCKS = 16.0
_EDGE_LOOK_OFFSET = .30
_EDGE_LOOK_HALF_WIDTH = .12
_EDGE_LOOK_RADIUS = .18
_DEFAULT_STANDING_EYE_HEIGHT = 1.62
_ORDINARY_STOP_TOLERANCE = FixedRouteConfig().endpoint_tolerance_blocks
_LEVEL_LOOK_PITCH = math.radians(25.)
_LEVEL_LOOK_MAX_PREFIX_DISTANCE = .75
_FLAT_GOAL_Y_SPAN = 0.2 + 1.0e-9


def _strict_leg_key(leg):
    kind, profile, start, end = leg.identity
    return kind, profile, face_id(start), face_id(end)


@dataclass(frozen=True)
class ExplorationTermination:
    state: ExplorationState
    reason: str


@dataclass(frozen=True)
class ExplorationSubmission:
    goal: GoalState
    scope_columns: tuple | None
    suggested_points: tuple
    reaches_destination: bool
    search_sequence: int
    source: tuple | None = None
    strict_legs: tuple[StrictAdviceLeg, ...] = ()
    traversal_groups: tuple[tuple[int, int], ...] = ()
    endpoint_half_width: float | None = None


@dataclass(frozen=True)
class PlannedExplorationPlacement:
    requirement: RequiredInteraction
    required_placements: int
    step_kind: str
    chain_count: int = 1


@dataclass(frozen=True)
class PlannedExplorationMining:
    requirement: RequiredBlockMining
    required_minings: int
    work_face: tuple
    lower_block_id: str | None = None


@dataclass(frozen=True)
class ExplorationDecision:
    submission: ExplorationSubmission | None = None
    forward_missing: tuple = ()
    terminal: ExplorationTermination | None = None
    planned_placement: PlannedExplorationPlacement | None = None
    planned_mining: PlannedExplorationMining | None = None


@dataclass(frozen=True, slots=True)
class _DropObservation:
    action: tuple
    position: tuple[float, float, float]
    cells: tuple


class ExplorationDecisions:
    def __init__(self, *, goal: GoalState, profiles, search_worker=None,
                 terrain_change_policy: TerrainChangePolicy | None = None,
                 ledger: Callable[[], TerrainLedger] | None = None):
        self.goal = self._destination = goal
        self._profiles = profiles
        self._goal_position = self._center(goal)
        self._search = ExplorationSearchClient(search_worker)
        policy = self._terrain_change_policy = normalize_terrain_change_policy(terrain_change_policy)
        if ledger is None:
            if policy is not None:
                raise ContractViolation("terrain change policy requires a terrain ledger")
            empty_ledger = TerrainLedger(0, 0)
            self._ledger: Callable[[], TerrainLedger] = lambda: empty_ledger
        else:
            if not callable(ledger):
                raise ContractViolation("terrain ledger supplier must be callable")
            self._ledger = ledger
        self._placement_disabled = False
        self._available_placement_blocks: int | None = None
        self._hotbar_mining_tools: tuple[str, ...] | None = None
        self._mining_inventory_paused = False
        self._placement_sequence = 0
        self._mining_sequence = 0
        self._view = None
        self._current = self._current_position = None
        self._information = None
        self._submitted = self._submitted_position = self._submitted_goal = None
        self._goal_submission_context = None
        self._last_destination_submit = -_DESTINATION_INTERVAL_TICKS
        self._last_submission = None
        self._last_rejection = None
        self._last_deviation = None
        self._last_extension = None
        self._excluded = {}
        self._watch = {}
        self.exclusion_events = []
        self._suggested_route = None
        self._route_key = None
        self._route_source = None
        self._missing_wait = None
        self._drop_observation = None
        self._terminal = None
        self.route_recompute_timings = []
        self.logic_timings = []

    @staticmethod
    def _center(goal):
        region = goal.region.as_tuple()
        return tuple((region[i] + region[i + 3]) / 2 for i in range(3))

    @classmethod
    def _resolve_goal_position(cls, goal: GoalState, session=None) -> tuple[float, float, float]:
        center = cls._center(goal)
        if goal.region.max_y - goal.region.min_y <= _FLAT_GOAL_Y_SPAN:
            return center
        lookup = getattr(session, 'goal_surface', None)
        if not callable(lookup):
            return center
        surface = lookup(goal)
        if surface is None:
            return center
        if (math.floor(surface[0]), math.floor(surface[2])) == (math.floor(center[0]), math.floor(center[2])):
            return center[0], surface[1], center[2]
        return surface

    @property
    def view(self):
        return self._view

    @property
    def search_diagnostics(self):
        return dict(self._search.diagnostics, pending=self._search.pending)

    def replace_destination(self, goal: GoalState, *, session=None):
        """Retarget search and invalidate advice for the previous destination."""
        if self.goal == goal:
            return
        self.goal = self._destination = goal
        self._goal_position = self._resolve_goal_position(goal, session)
        self._suggested_route = self._route_key = None
        self._route_source = self._information = None
        self._last_submission = None
        self._missing_wait = self._terminal = self._view = None
        self._drop_observation = None

    def bind(self, frame, *, state_anchor=None, damage_budget=None,
             available_placement_blocks: int | None = None,
             hotbar_mining_tools: tuple[str, ...] | None = None,
             recently_placed: tuple = (), session=None):
        self._observe_placement_blocks(available_placement_blocks)
        self._observe_mining_tools(hotbar_mining_tools)
        self._view = self._search.bind(
            frame.world, self._task(frame, state_anchor, damage_budget, recently_placed, session=session))
        return self._view

    def close(self):
        self._search.close()

    def subgoal(self, position):
        return self._subgoal(position)

    def _subgoal(self, position):
        x, y, z = position
        return replace(self.goal, region=Aabb(x - .5, y - .08, z - .5,
                                              x + .5, y + .08, z + .5))

    @staticmethod
    def _inside(position, goal):
        region = goal.region.as_tuple()
        return all(lo <= value <= hi for lo, value, hi in
                   zip(region[:3], position, region[3:]))

    @staticmethod
    def _reentry_context(frame):
        return frame.world.geometry_revision, tuple(math.floor(v) for v in frame.body.position)

    @property
    def remaining_placement_budget(self) -> int:
        return self._ledger().placement_remaining

    @property
    def effective_placement_budget(self) -> int:
        policy = self._terrain_change_policy
        if policy is None or self._placement_disabled:
            return 0
        remaining = self._ledger().placement_remaining
        if self._available_placement_blocks is not None:
            remaining = min(remaining, self._available_placement_blocks)
        return policy.effective_placement_budget(remaining)

    @property
    def remaining_mining_budget(self) -> int:
        return self._ledger().mining_remaining

    @property
    def effective_mining_budget(self) -> int:
        policy = self._terrain_change_policy
        if policy is None or self._mining_inventory_paused or self._hotbar_mining_tools == ():
            return 0
        return policy.effective_mining_budget(self._ledger().mining_remaining)

    @property
    def placement_temporarily_unavailable(self) -> bool:
        return self._placement_disabled

    def _observe_placement_blocks(self, available_placement_blocks: int | None) -> None:
        if available_placement_blocks is None:
            return
        if (self._placement_disabled
                and (self._available_placement_blocks is None
                     or available_placement_blocks > self._available_placement_blocks)):
            self._placement_disabled = False
        self._available_placement_blocks = available_placement_blocks

    def _observe_mining_tools(self, hotbar_mining_tools: tuple[str, ...] | None) -> None:
        if hotbar_mining_tools is not None and hotbar_mining_tools != self._hotbar_mining_tools:
            self._hotbar_mining_tools = hotbar_mining_tools
            self._mining_inventory_paused = False

    def _terrain_changed(self, reason: str) -> None:
        self._route_key = self._suggested_route = self._route_source = None
        self._last_submission = None
        self._search.route_rejected(reason)

    def placement_settled(self, interaction_id: str, destination: BlockPos) -> bool:
        if self._ledger().settle(interaction_id, "placement", destination):
            self._terrain_changed('placement_confirmed')
            return True
        return False

    def mining_settled(self, interaction_id: str) -> bool:
        if self._ledger().settle(interaction_id, "mining", None):
            self._terrain_changed('mining_confirmed')
            return True
        return False

    def placement_dependency_changed(self) -> None:
        self._terrain_changed('placement_dependency_changed')

    def mining_dependency_changed(self) -> None:
        self._terrain_changed('mining_dependency_changed')

    def disable_placement(self) -> None:
        self._placement_disabled = True
        self._terrain_changed('placement_inventory_unavailable')

    def pause_mining_for_tools(self) -> None:
        self._mining_inventory_paused = True
        self._terrain_changed('mining_tools_unavailable')

    def exclude_placement(self, step_kind: str, destination, dependencies, world, tick: int) -> None:
        self._exclude_interaction(('placement', step_kind, destination), dependencies, world, tick)

    def exclude_mining(self, planned: PlannedExplorationMining, world, tick: int) -> None:
        requirement = planned.requirement
        key = ('mine', planned.work_face, requirement.target, requirement.face)
        self._exclude_interaction(key, requirement.dependencies, world, tick)

    def _exclude_interaction(self, key, dependencies, world, tick: int) -> None:
        self._excluded[key] = {p: fact_value(world.cell(p)) for p in dependencies}
        self._watch.pop(key, None)
        self.exclusion_events.append(dict(tick=tick, kind='excluded', source=key))
        self._terrain_changed('mining_failed' if key[0] == 'mine' else 'placement_failed')

    def _task(self, frame, state_anchor, damage_budget=None, recently_placed=(), *, session=None):
        goal = self.goal
        goal_position = self._resolve_goal_position(goal, session)
        self._goal_position = goal_position
        damage_budget = damage_budget or TaskDamageBudget(goal.risk_policy_id)
        policy = self._terrain_change_policy
        rem_place = self.effective_placement_budget
        rem_dig = self.effective_mining_budget
        active_policy = None
        if policy is not None and (rem_place > 0 or rem_dig > 0):
            placement = policy.placement if rem_place > 0 else None
            mining = policy.mining if rem_dig > 0 else None
            active_policy = policy
            if placement is not policy.placement or mining is not policy.mining:
                active_policy = normalize_terrain_change_policy(replace(policy, placement=placement, mining=mining))
        intent = (('exploration',) if active_policy is None else
                  ('exploration', 'terrain_change', active_policy.identity_key(rem_place, rem_dig)))
        tools = self._hotbar_mining_tools or ()
        if rem_dig > 0 and (self._hotbar_mining_tools is not None or recently_placed):
            intent = (*intent, tools, recently_placed)
        identity = SearchIdentity(frame.world.session.value,
            (goal.region.as_tuple(), goal.support.value,
             tuple(sorted(m.value for m in goal.allowed_modes)),
             tuple(sorted(goal.allowed_poses)), goal.minimum_resources.values,
             goal.maximum_terminal_speed_blocks_per_second,
             goal.required_yaw_radians, goal.maximum_yaw_error_radians, goal.risk_policy_id,
             damage_budget.maximum_expected_damage_points),
            intent, tuple(self._excluded),
            tuple(spec.kind_name for spec in ACTION_REGISTRY.edge_generation_specs))
        body = frame.body
        node = lambda p: SurfaceNodeId(math.floor(p[0]), math.floor(p[2]), math.floor(p[1]), 0)
        request = SurfacePlanningRequest(1, 'exploration-search', 'exploration-destination', 0,
            frame.world.session.value, node(body.position), node(goal_position),
            initial_resources=ResourceState((('food_points', float(body.food_points)),)),
            minimum_resources=goal.minimum_resources, goal_state=goal,
            damage_budget=damage_budget,
            entry_physics_state=None if state_anchor is None else state_anchor.physics_state)
        modes = self._profiles.ground_modes
        return ExplorationSearchTask(identity, 0, 0, body, goal_position, request,
            self._profiles.ground, self._profiles.action_profiles,
            None if modes is None else modes.require(MovementMode.WALK), goal_state=goal,
            terrain_change_policy=active_policy,
            remaining_placement_budget=rem_place,
            remaining_mining_budget=rem_dig,
            hotbar_mining_tools=tools if rem_dig > 0 else (),
            recently_placed=recently_placed if rem_dig > 0 else ())

    @staticmethod
    def _cell_unresolved(world, position):
        return (world.cell(position).knowledge is CellKnowledge.UNKNOWN
                and thin_snow_foundation(world, position) is None)

    def _unknowns(self, world, node):
        view = self._view
        if view is None:
            return ()
        return tuple(p for p, source in view.questions if source == node
                     and self._cell_unresolved(world, p))

    def _route_questions(self, world):
        if self._view is None:
            return ()
        return tuple(dict.fromkeys(p for p, _ in self._view.questions
                     if self._cell_unresolved(world, p)))

    def _update_exclusions(self, world, tick, *, paused=None):
        for node, facts in tuple(self._excluded.items()):
            if isinstance(facts, dict):
                changed = any(fact_value(world.cell(p)) != value for p, value in facts.items())
            else:
                changed = any(world.cell(p).knowledge is not CellKnowledge.UNKNOWN for p in facts)
            if changed:
                del self._excluded[node]
                self._watch.pop(node, None)
                self.exclusion_events.append(dict(tick=tick, kind='restored', source=node))
        for node, (started, questions) in tuple(self._watch.items()):
            if node == paused:
                continue
            if any(not self._cell_unresolved(world, p) for p in questions):
                del self._watch[node]
            elif tick - started >= _NO_GAIN_TICKS:
                self._excluded[node] = questions
                del self._watch[node]
                self.exclusion_events.append(dict(tick=tick, kind='excluded', source=node))

    def request_air(self, frame, view, forward_missing=(), *, observation, air_request):
        own = observation.self_state.value
        if own is None or own.eye_height_blocks is None:
            return ()
        eye = own.position.x, own.position.y + own.eye_height_blocks, own.position.z
        cells = dict.fromkeys((*forward_missing,
            *(() if view is None else view.start_missing),
            *(() if view is None else view.missing),
            *(() if view is None else (p for p, _ in view.questions))))
        requested = []
        for cell in cells:
            if frame.world.cell(cell).knowledge is not CellKnowledge.UNKNOWN:
                continue
            if math.dist(eye, tuple(v + .5 for v in cell)) > _AIR_RANGE_BLOCKS:
                continue
            request, _ = air_request((cell,), max_positions=1)
            requested.extend(request.air_positions)
            if len(requested) >= 128:
                break
        return tuple(requested)

    def scope_columns(self):
        bounds = () if self._view is None else self._view.route_bounds
        return tuple(math.floor(value) for value in bounds) if bounds else None

    def failed_subgoal(self, frame, tick, reason):
        self._route_key = self._suggested_route = self._route_source = None
        if (reason != 'planning_scope_too_small'
                and (self._goal_submission_context is None
                     or self._goal_submission_context == self._reentry_context(frame))):
            return ExplorationTermination(ExplorationState.FAILED, reason)
        self._search.route_rejected('navigation_goal_replan')
        return None

    def destination_ready(self, tick):
        return tick - self._last_destination_submit >= _DESTINATION_INTERVAL_TICKS

    def destination_submitted(self, frame, tick):
        self._submitted = 'G'
        self._submitted_position = self._goal_position
        self._submitted_goal = self.goal
        self._last_destination_submit = tick
        self._goal_submission_context = self._reentry_context(frame)

    def restarted(self):
        self._last_submission = self._last_rejection = self._last_extension = None
        self._last_deviation = None
        self._information = None

    def _route(self, view):
        known = tuple(point.position for point in view.prefix_points)
        if not (view.strict_legs or view.traversal_groups):
            known = merge_collinear_ground_runs(known)
        whole = tuple(point.position for point in view.route)
        optimistic = ()
        if view.suffix_valid and not view.all_known:
            optimistic = whole[view.prefix_boundary:] if known else whole
            if known and len(optimistic) < 2:
                optimistic = ()
        source = view.questions[0][1] if view.questions else None
        if view.direct:
            optimistic = merge_collinear_ground_runs(optimistic)
        return SuggestedRoute(source, tuple(view.prefix_faces), known, optimistic,
            direct=view.direct, questions=tuple(p for p, _ in view.questions),
            gate_won=False, search_failed=not bool(view.route))

    def _status(self, frame, tick, session, forward_missing=()):
        view = self._view
        status = view.status
        if status in ('no_route_within_complete_scope', 'scope_too_small', 'no_known_route'):
            if session.active_route is not None:
                return None
        if status in ('no_route_within_complete_scope', 'scope_too_small'):
            if not forward_missing:
                return ExplorationTermination(ExplorationState.NO_ROUTE, status)
            status = 'no_known_route'
        if status == 'unsupported':
            return ExplorationTermination(ExplorationState.FAILED,
                '/'.join(('unsupported', *view.reasons)))
        if status == 'no_known_route':
            missing = tuple(sorted(set((*view.start_missing, *view.missing, *forward_missing))))
            if not missing:
                return ExplorationTermination(ExplorationState.NO_ROUTE, status)
            key = self._goal_position, missing
            if self._missing_wait is None or self._missing_wait[0] != key:
                self._missing_wait = key, tick
            elif any(frame.world.cell(p).knowledge is not CellKnowledge.UNKNOWN for p in missing):
                self._missing_wait = key, tick
            elif tick-self._missing_wait[1] >= _INFORMATION_WAIT_LIMIT_FRAMES:
                return ExplorationTermination(ExplorationState.NO_ROUTE, status)
        else:
            self._missing_wait = None
        if (status == 'timeout_exhausted' and session.active_route is None
                and view.remaining_prefix_blocks < .5):
            return ExplorationTermination(ExplorationState.FAILED, 'search_timeout')
        return None

    @staticmethod
    def _drop_occluded_at_ordinary_stop(point, region, dx, dz, target, questions, eye_height):
        """True if an ordinary stop before the ledge hides any lower target-column question."""
        eye = _DEFAULT_STANDING_EYE_HEIGHT if eye_height is None else eye_height
        if eye <= 1.e-6:
            return False
        if dx:
            lip = region.max_x if dx > 0 else region.min_x
            stop = min(max(point[0] - dx * _ORDINARY_STOP_TOLERANCE, region.min_x), region.max_x)
            d_lip = (lip - stop) * dx
        else:
            lip = region.max_z if dz > 0 else region.min_z
            stop = min(max(point[2] - dz * _ORDINARY_STOP_TOLERANCE, region.min_z), region.max_z)
            d_lip = (lip - stop) * dz
        if d_lip <= 0.:
            return False
        ledge_y = point[1]
        for qx, qy, qz in questions:
            if (qx, qz) != (target[0], target[1]):
                continue
            y_top = qy + 1.
            if y_top >= ledge_y - 1.e-7:
                continue
            far = ((qx + 1. - lip) if dx > 0 else (lip - qx)) if dx else (
                (qz + 1. - lip) if dz > 0 else (lip - qz))
            if far <= 0.:
                continue
            visible_start = d_lip * (ledge_y - y_top) / eye
            if visible_start >= far - 1.e-6:
                return True
        return False

    def _drop_observation_point(self, frame, action, point, questions, *, eye_height=None):
        if (action is None or action[0] != 'controlled_drop' or point is None
                or not any(y < point[1] for _, y, _ in questions)):
            return None
        _, _, source, target = action
        dx, dz = target[0] - source[0], target[1] - source[1]
        depth = source[2] - target[2]
        if abs(dx) + abs(dz) != 1 or depth < 2. - 1.e-7:
            return None
        surface, _ = query_surface_by_id(frame.world, SurfaceNodeId(*source),
                                         allow_partial_surfaces=True)
        if surface is None or abs(surface.position[1] - point[1]) > 1.e-7:
            return None
        exit_question = any((x, z) != (target[0], target[1]) for x, _, z in questions)
        if (depth <= 3 and not exit_question
                and not self._drop_occluded_at_ordinary_stop(
                    surface.position, surface.region, dx, dz, target, questions, eye_height)):
            return None
        x, y, z = surface.position
        region = surface.region
        x = min(max(x + _EDGE_LOOK_OFFSET * dx, region.min_x + .10), region.max_x - .10)
        z = min(max(z + _EDGE_LOOK_OFFSET * dz, region.min_z + .10), region.max_z - .10)
        return _DropObservation(action, (x, y, z), questions)

    @staticmethod
    def _at_drop_observation(body, point, questions, look_granted, eye_height):
        if (not look_granted or eye_height is None or not body.is_on_ground
                or abs(body.position[1] - point[1]) > .08
                or math.hypot(body.position[0] - point[0], body.position[2] - point[2]) > _EDGE_LOOK_RADIUS
                or math.hypot(body.velocity_blocks_per_second[0], body.velocity_blocks_per_second[2]) > .6):
            return False
        x, y, z = (sum(cell[i] + .5 for cell in questions) / len(questions) for i in range(3))
        dx, dz = x - body.position[0], z - body.position[2]
        yaw = math.atan2(-dx, dz)
        pitch = -math.atan2(y - body.position[1] - eye_height, math.hypot(dx, dz))
        return (abs((yaw - body.yaw_radians + math.pi) % math.tau - math.pi) <= math.radians(8)
                and abs(pitch - body.pitch_radians) <= math.radians(8))

    def decide(self, frame, tick, *, session, state_anchor=None, look_granted=False,
               eye_height=None, available_placement_blocks: int | None = None,
               hotbar_mining_tools: tuple[str, ...] | None = None,
               recently_placed: tuple = ()):
        """Publish the complete known part of the latest search route."""
        started = time.perf_counter_ns()
        self._observe_placement_blocks(available_placement_blocks)
        self._observe_mining_tools(hotbar_mining_tools)
        parts = {}
        self._terminal = None
        probe = self._drop_observation
        paused = None if probe is None else (probe.action, probe.cells)
        self._update_exclusions(frame.world, tick, paused=paused)
        progress = getattr(session, 'route_advice_progress', None)
        forward_missing = self._observe_navigation(progress, frame, tick)
        task = self._task(frame, state_anchor, getattr(session, 'remaining_damage_budget', None),
                          recently_placed, session=session)
        view = self._search.observe(frame.world, task)
        self._view = view
        parts.update(self._search.last_parts_ns)
        key = (view.sequence, view.prefix_boundary, view.valid_boundary, view.suffix_valid,
               view.prefix_points, view.prefix_faces, view.questions, view.direct,
               view.strict_legs, view.traversal_groups, view.question_action,
               view.planned_placement, view.planned_mining)
        recomputed = key != self._route_key
        if recomputed:
            self._suggested_route = self._route(view)
            self._route_key = key
            previous_source = self._route_source
            self._route_source = (self._suggested_route.source if view.question_action is None else
                                  (view.question_action, self._suggested_route.questions))
            if previous_source != self._route_source:
                self._watch.pop(previous_source, None)
        route = self._suggested_route
        source = route.source
        watch_key = self._route_source
        valid = watch_key not in self._excluded
        known = route.known if valid else ()
        self._current = 'G' if view.all_known else None
        self._current_position = (self._goal_position if view.all_known
                                  else known[1] if len(known) > 1 else None)
        questions = self._unknowns(frame.world, source)
        self._information = None if source is None or not questions else (source, questions)
        point = next((p.position for p in reversed(view.route) if p.surface_id == source), None)
        at_source = point is not None and self._inside(frame.body.position, self._subgoal(point))
        probe = self._drop_observation
        if probe is not None and ((probe.action, probe.cells) != watch_key or not valid or not questions):
            self._watch.pop((probe.action, probe.cells), None)
            self._drop_observation = probe = None
        approaching_drop = (point is not None and frame.body.position[1] == point[1]
                            and bool(known) and math.dist(known[-1], point) <= 1.e-7
                            and math.dist(frame.body.position, point) <= 1.5)
        if probe is None and approaching_drop and questions and valid:
            self._drop_observation = probe = self._drop_observation_point(
                frame, view.question_action, point, route.questions, eye_height=eye_height)
        if view.direct:
            self._watch.clear()
        elif probe is not None:
            key = probe.action, probe.cells
            if self._at_drop_observation(frame.body, probe.position, questions, look_granted, eye_height):
                started, watched = self._watch.setdefault(key, (tick, questions))
                if watched != questions:
                    self._watch[key] = tick, questions
                elif tick - started >= _NO_GAIN_TICKS:
                    self._excluded[key] = questions
                    del self._watch[key]
                    self.exclusion_events.append(dict(tick=tick, kind='excluded', source=key))
                    self._drop_observation = probe = None
                    known = ()
            else:
                self._watch.pop(key, None)
        elif self._information is not None and watch_key not in self._watch and valid:
            exhausted_before_action = (
                view.question_action is not None and session.active_route is None
                and progress is not None and progress.reason == 'route_advice_extension_required'
            )
            if at_source or exhausted_before_action:
                self._watch[watch_key] = tick, questions
        self._terminal = self._status(frame, tick, session, forward_missing)
        planned_placement = self._ready_placement(frame, view, session)
        planned_mining = self._ready_mining(frame, view, session)
        advice = None
        previous = self._last_submission
        if probe is not None and known and math.dist(known[-1], probe.position) > 1.e-7:
            known = (*known, probe.position)
        hold_probe = (
            probe is None and previous is not None and previous.endpoint_half_width is not None
            and previous.source not in self._excluded and self._search.pending
            and not view.all_known and not view.strict_legs and not view.traversal_groups
            and len(previous.suggested_points) >= 2 and bool(known)
            and math.dist(known[-1], previous.suggested_points[-2]) <= 1.e-7
        )
        if planned_placement is not None or planned_mining is not None:
            advice = None
        elif hold_probe:
            # Keep the in-flight ledge approach while the post-observation search is
            # still running, instead of regressing to the cell center behind it.
            advice = previous
        elif len(known) >= 2:
            advice = ExplorationSubmission(self.goal, self.scope_columns(), known, view.all_known,
                                           view.sequence, watch_key, view.strict_legs, view.traversal_groups,
                                           endpoint_half_width=_EDGE_LOOK_HALF_WIDTH if probe is not None else None)
        elif (previous is not None and len(previous.suggested_points) >= 2
                and (previous.source in self._excluded
                     or any((_strict_leg_key(leg), ()) in self._excluded
                            for leg in previous.strict_legs)
                     or (view.sequence == previous.search_sequence and len(route.known) < 2))):
            advice = ExplorationSubmission(self.goal, None, (), False, view.sequence)
        submission = (advice if self._terminal is None and advice != previous else None)
        sample = dict(tick=tick, elapsed_ns=time.perf_counter_ns()-started,
                      recomputed=recomputed, parts=parts,
                      drop_observation=None if probe is None else (probe.position, questions),
                      drop_observation_waiting=probe is not None and (probe.action, probe.cells) in self._watch)
        self.logic_timings.append(sample)
        if recomputed:
            self.route_recompute_timings.append(dict(sample))
        return ExplorationDecision(submission, forward_missing, self._terminal,
                                   planned_placement, planned_mining)

    def _ready_mining(self, frame, view, session) -> PlannedExplorationMining | None:
        raw = view.planned_mining
        policy = self._terrain_change_policy
        if (raw is None or policy is None or self.effective_mining_budget <= 0
                or self._terminal is not None):
            return None
        (work_face, target, face, block_id, work_pos, tolerance,
         dependencies, break_ticks, required_minings) = raw
        if ('mine', work_face, target, face) in self._excluded:
            return None
        if not self._at_work_face(frame.body, work_face, work_pos):
            return None
        self._mining_sequence += 1
        step = MiningStep(
            work_node=SurfaceNodeId(*work_face),
            target=target,
            face=face,
            expected_block_id=block_id,
            work_position=work_pos,
            work_position_tolerance=tolerance,
            dependencies=dependencies,
            expected_break_ticks=break_ticks,
        )
        requirement = build_required_block_mining(
            step,
            request_id=f"explore-mine-{view.sequence}-{self._mining_sequence}",
            goal_id="exploration-destination",
            goal_revision=session.report.goal_revision,
            world_session=frame.session.value,
            policy=policy,
        )
        lower = frame.world.cell((target[0], target[1] - 1, target[2])).block if required_minings == 2 else None
        return PlannedExplorationMining(
            requirement, required_minings, work_face,
            lower_block_id=None if lower is None else lower.material_key,
        )

    def _ready_placement(self, frame, view, session) -> PlannedExplorationPlacement | None:
        raw = view.planned_placement
        policy = self._terrain_change_policy
        if (raw is None or policy is None or self.effective_placement_budget <= 0
                or self._terminal is not None):
            return None
        (step_kind, work_face, support, face, destination, work_pos,
         posture_value, tolerance, dependencies, required_placements, *rest) = raw
        chain_count = rest[0] if rest else required_placements
        if ('placement', step_kind, destination) in self._excluded:
            return None
        if not self._at_work_face(frame.body, work_face, work_pos):
            return None
        self._placement_sequence += 1
        step = PlacementStep(
            kind=step_kind,
            work_node=SurfaceNodeId(*work_face),
            support=support,
            face=face,
            destination=destination,
            work_position=work_pos,
            posture=PlacementPosture(posture_value),
            work_position_tolerance=tolerance,
            dependencies=dependencies,
        )
        req = build_required_interaction(
            step,
            request_id=f"explore-place-{view.sequence}-{self._placement_sequence}",
            goal_id="exploration-destination",
            goal_revision=session.report.goal_revision,
            world_session=frame.session.value,
            policy=policy,
            use_material_policy=True,
        )
        return PlannedExplorationPlacement(req, required_placements, step_kind, chain_count=chain_count)

    @staticmethod
    def _at_work_face(body, work_face, work_pos) -> bool:
        if not body.is_on_ground or abs(body.position[1] - work_pos[1]) > 0.1:
            return False
        wx, wz, _, _ = work_face
        return ((math.floor(body.position[0]), math.floor(body.position[2])) == (wx, wz)
                or math.hypot(body.position[0] - (wx + 0.5),
                              body.position[2] - (wz + 0.5)) <= 0.45)

    def submitted(self, frame, tick, submission):
        self._last_submission = submission
        if submission.reaches_destination:
            self._goal_submission_context = self._reentry_context(frame)

    def _observe_navigation(self, progress, frame, tick):
        if progress is None:
            return ()
        failed_leg = getattr(progress, 'failed_leg', None)
        reported_missing = getattr(progress, 'missing_cells', ())
        missing = tuple(sorted({cell for cell in reported_missing
                                if frame.world.cell(cell).knowledge is CellKnowledge.UNKNOWN}))
        rejected = progress.reason in ('route_advice_blocked', 'route_advice_not_attachable')
        leg_key = None if failed_leg is None else _strict_leg_key(failed_leg)
        rejection = (progress.goal_revision, getattr(progress, 'failure_version', None) or progress.version,
                     progress.reason, leg_key, reported_missing)
        blocked_leg = failed_leg is not None and rejected and not reported_missing
        if failed_leg is not None and (missing or blocked_leg) and rejection != self._last_rejection:
            self._last_rejection = rejection
            key = (leg_key, missing)
            if key not in self._excluded:
                self._excluded[key] = (missing if missing else
                    {p: fact_value(frame.world.cell(p)) for p in failed_leg.read_cells})
                self._watch.pop(key, None)
                self.exclusion_events.append(dict(tick=tick, kind='excluded', source=key))
        if rejected and rejection != self._last_rejection:
            self._last_rejection = rejection
            self._search.route_rejected(progress.reason)
        if progress.reason == 'route_advice_extension_required' and progress.need is not None:
            if progress.need.need_id != self._last_extension:
                self._last_extension = progress.need.need_id
                self._search.needs_route_extension()
        deviation = progress.deviation_observation_sequence
        if deviation is not None and deviation != self._last_deviation:
            self._last_deviation = deviation
            self._search.body_displaced()
        return missing

    def goal_missing(self, frame):
        if self._view is None:
            return ()
        return tuple(dict.fromkeys(p for p in (*self._view.start_missing, *self._view.missing)
                                  if frame.world.cell(p).knowledge is CellKnowledge.UNKNOWN))

    def look_request(self, frame, goal_missing, forward_missing):
        if self._drop_observation is not None:
            return self._route_questions(frame.world), None
        cells = tuple(p for p in forward_missing
                      if frame.world.cell(p).knowledge is CellKnowledge.UNKNOWN)
        if cells:
            return cells, None
        if self._view is not None and self._view.status == 'no_known_route':
            return self.goal_missing(frame), None
        cells = self._route_questions(frame.world)
        target = self._goal_position if self._view is not None and self._view.direct else None
        if not cells and target is None and abs(frame.body.pitch_radians) > _LEVEL_LOOK_PITCH:
            target = self._prefix_lookahead(frame.body.position)
        return cells, target

    def _prefix_lookahead(self, position):
        route = self._suggested_route
        if route is None or self._route_source in self._excluded:
            return None
        prefix = RouteProjection(route.known)
        projected = prefix.project(position)
        if projected is None or projected[0] > _LEVEL_LOOK_MAX_PREFIX_DISTANCE:
            return None
        along = projected[-1]
        remaining = prefix.distances[-1] - along
        if remaining <= 0.:
            return None
        ahead = along + min(1., remaining / 2.)
        index = bisect_left(prefix.distances, ahead) - 1
        start, end = prefix.points[index:index + 2]
        fraction = ((ahead - prefix.distances[index])
                    / (prefix.distances[index + 1] - prefix.distances[index]))
        return tuple(a + (b - a) * fraction for a, b in zip(start, end))

    def look_target(self, cells, *, observation, target=None):
        return self._look_target(cells, observation=observation, target=target)

    def _look_target(self, cells, *, observation, target=None):
        if cells:
            return tuple(sum(p[i] + .5 for p in cells) / len(cells) for i in range(3))
        if target is None:
            return None
        own = observation.self_state.value
        if own is None or own.eye_height_blocks is None:
            return target
        eye_y = own.position.y + own.eye_height_blocks
        if math.hypot(target[0] - own.position.x, target[2] - own.position.z) < 1.:
            yaw = math.radians(own.yaw_degrees)
            return own.position.x - math.sin(yaw), eye_y, own.position.z + math.cos(yaw)
        return target[0], eye_y, target[2]
