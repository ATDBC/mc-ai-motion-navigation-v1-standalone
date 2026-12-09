"""Reach: the sole owner of navigation, exploration and body recovery for an entity task (D170 §3.3).

Reach does not know whether it follows a player or chases a mob.  Callers give
it a ``Destination``; Reach decides direct versus exploring, submits and
throttles revisions, rebuilds the same-task session after a terminal result,
and owns external-motion (knockback) recovery.  A terminal navigation result is
classified once, here:

- needs exploration -> explore (route-advice planning policy);
- destination unreachable -> ``UNREACHABLE`` for that destination key; the
  caller picks another destination, which restarts at once;
- information timeout -> ``WAITING_INFO`` until a missing cell becomes known
  or the destination changes;
- recovery budget exhausted -> ``BLOCKED`` until the destination changes;
- anything else -> rebuild and resubmit the same destination (the retry ledger
  carried by the rebuilt session bounds it; when it refuses, ``BLOCKED``).

Waiting releases the body; nothing here retries on a timer.
"""
from __future__ import annotations

from dataclasses import dataclass, replace
from enum import StrEnum
import math
from typing import Callable, Iterable

from mc2p.contracts.behavior import BehaviorProfileV0
from mc2p.contracts.common import ContractViolation, FieldStatusV0
from mc2p.contracts.intent_source import ControlFrameProposalV1
from mc2p.contracts.observation import Vec3V0
from mc2p.contracts.observation_v3 import ObservationSnapshotV3
from mc2p.motion_nav.external_motion import (
    DamageKnockbackDetector, ExternalMotionDetection, ExternalMotionEventV1,
)
from mc2p.motion_nav.external_motion_recovery import ExternalMotionRecoveryController
from mc2p.motion_nav.goal_motion import GoalMotion, GoalMotionRefreshStatus
from mc2p.motion_nav.goal_observation import ObservedGoalStatus
from mc2p.motion_nav.goal_planning_policy import GoalPlanningPolicy
from mc2p.motion_nav.goal_reach_policy import GoalReachPolicy
from mc2p.motion_nav.movement_transition import GoalState
from mc2p.motion_nav.navigation_session import (
    ExternalMotionReentryStatus, NavigationSessionReport, NavigationSessionState,
)
from mc2p.motion_nav.terrain_change_planner import (
    TerrainChangePolicy, normalize_terrain_change_policy,
)
from mc2p.motion_nav.world_interaction import (
    MiningToolPolicy, spendable_placement_blocks, summarize_hotbar_mining_tools,
)
from mc2p.motion_nav.world_model import Aabb, CellKnowledge
from mc2p.runtime.player_runtime_v1 import PlayerRuntimeV1, RuntimeStateV1, RuntimeStepResultV1
from mc2p.skills.exploration_decisions import ExplorationDecisions
from mc2p.skills.exploration_step import ExplorationStep
from mc2p.skills.external_motion_recovery_driver import ExternalMotionRecoveryDriver
from mc2p.skills.threat_facts import ThreatFacts
from mc2p.skills.gaze_arbiter import GazeArbiter, GazeChoice
from mc2p.skills.navigation_session_driver import (
    RuntimeNavigationDriver, RuntimeNavigationDriverState, _OwnerDeadlineExpired,
)
from mc2p.skills.placement_handoff import (
    TerrainInteractionHandoffStatus, TerrainWork,
)
from mc2p.skills.standoff import StandoffHeight, standoff_region


EXPLORATION_DESTINATION_HOLD_BLOCKS = 0.5
_POSITION_EPSILON_BLOCKS = 1.0e-9
_AIRBORNE_HOLD_SEARCH_DEPTH_BLOCKS = 4
_STEP_WINDOW_NS = 500_000_000
_EXPLORE_REASONS = frozenset((
    "goal_surface_requires_information", "no_known_route_requires_information",
    "planning_scope_too_small", "planning_scope_too_small_retry_exhausted",
))
_UNREACHABLE_REASONS = frozenset((
    "goal_surface_unavailable", "no_known_route", "no_route_within_complete_scope",
))
_BUDGET_REASONS = frozenset((
    "task_recovery_rate_exhausted", "task_recovery_limit_exhausted",
    "task_recovery_budget_exhausted", "task_no_progress_deadline_exhausted",
))
_MOTION_REVISION_REASONS = frozenset((
    "motion_state", "expired", "velocity_change", "coverage_short",
))


class ReachStatus(StrEnum):
    IDLE = "idle"
    MOVING = "moving"
    ARRIVED = "arrived"
    EXPLORING = "exploring"
    WAITING_INFO = "waiting_info"
    UNREACHABLE = "unreachable"
    BLOCKED = "blocked"
    RECOVERING = "recovering"
    RELEASING = "releasing"
    ENDED = "ended"


WAITING_STATUSES = frozenset((ReachStatus.WAITING_INFO, ReachStatus.UNREACHABLE, ReachStatus.BLOCKED))


class ReachUpdate(StrEnum):
    STARTED = "started"
    REVISED = "revised"
    UNCHANGED = "unchanged"
    THROTTLED = "throttled"
    EXPLORING = "exploring"
    WAITING = "waiting"
    REJECTED = "rejected"


@dataclass(frozen=True, slots=True)
class Destination:
    """One navigation destination and why it was chosen.

    ``anchor`` is the reference for throttling and exploration holding: the
    target's floor point for stands, the point itself otherwise.
    """

    goal: GoalState
    anchor: Vec3V0
    kind: str
    reason: str
    urgent: bool = False
    motion: GoalMotion | None = None
    target_still: bool = True

    @property
    def key(self):
        return self.kind, self.goal.region.as_tuple()


@dataclass(frozen=True, slots=True)
class ReachPrepared:
    proposals: tuple[ControlFrameProposalV1, ...] = ()
    look_accepted: bool = False
    gaze: GazeChoice | None = None
    reason: str | None = None
    deadline_ns: int | None = None


class ExternalMotionOutcome(StrEnum):
    NONE = "none"
    CONTINUED = "continued"
    RECOVERY_STARTED = "recovery_started"
    DURING_RECOVERY = "during_recovery"


@dataclass(frozen=True, slots=True)
class ExternalRecoveryStep:
    result: RuntimeStepResultV1 | None
    state: str
    reason: str | None = None
    detail: str | None = None


def segment_sight_clear(world, eye: Vec3V0, point: Vec3V0, *, require_known: bool = False) -> bool:
    """True unless a known solid block intersects the segment from eye to point."""
    if world is None:
        return not require_known
    sx, sy, sz = eye.x, eye.y, eye.z
    tx, ty, tz = point.x, point.y, point.z
    dx, dy, dz = tx - sx, ty - sy, tz - sz
    distance = math.sqrt(dx * dx + dy * dy + dz * dz)
    if distance <= .6:
        return True
    steps = int(distance / .25)
    previous_cell = None
    boxes = ()
    for index in range(1, steps + 1):
        d = index * .25
        if d <= .3 or distance - d <= .3:
            continue
        t = d / distance
        px, py, pz = sx + dx * t, sy + dy * t, sz + dz * t
        cell = (math.floor(px), math.floor(py), math.floor(pz))
        if cell != previous_cell:
            previous_cell = cell
            boxes = ()
            fact = world.cell(cell)
            if require_known and fact.knowledge is CellKnowledge.UNKNOWN:
                return False
            if fact.knowledge is CellKnowledge.BLOCK and fact.block is not None:
                if fact.block.collision_kind == "full_cube":
                    return False
                if fact.block.collision_kind == "boxes":
                    boxes = fact.block.world_boxes(cell)
        for box in boxes:
            if (box.min_x - 1.0e-6 <= px <= box.max_x + 1.0e-6
                    and box.min_y - 1.0e-6 <= py <= box.max_y + 1.0e-6
                    and box.min_z - 1.0e-6 <= pz <= box.max_z + 1.0e-6):
                return False
    return True


class Reach:
    def __init__(self, navigation: RuntimeNavigationDriver, *, task_id: str, goal_id: str,
                 profiles=None, search_worker=None, clock_ns: Callable[[], int] | None = None,
                 revision_distance_blocks: float = .5,
                 max_revision_interval_ns: int = 250_000_000,
                 terrain_change_policy: TerrainChangePolicy | None = None,
                 threat_facts: ThreatFacts | None = None,
                 yield_target_to_sound: bool = False) -> None:
        if not isinstance(navigation, RuntimeNavigationDriver):
            raise ContractViolation("reach requires RuntimeNavigationDriver")
        self._navigation = navigation
        self._clock = (lambda: self._navigation.runtime.monotonic_ns()) if clock_ns is None else clock_ns
        self._task_id = task_id
        self._goal_id = goal_id
        self._profiles = profiles
        self._search_worker = search_worker
        self._threat_facts = threat_facts
        self._yield_target_to_sound = yield_target_to_sound
        self.revision_distance_blocks = revision_distance_blocks
        self.max_revision_interval_ns = max_revision_interval_ns
        policy = self._terrain_change_policy = normalize_terrain_change_policy(terrain_change_policy)
        self._terrain_authorized = False
        self._mining_tool_policy = (
            None if policy is None or policy.mining is None
            else MiningToolPolicy(
                policy.mining.allowed_tool_kinds,
                policy.mining.min_tool_durability_reserve,
                policy.mining.max_expected_break_ticks,
            )
        )
        self._terrain_work = (
            None if policy is None or type(navigation.runtime) is not PlayerRuntimeV1
            else TerrainWork(
                navigation.runtime,
                policy=policy,
                may_continue=self._may_continue_terrain_work,
                clock_ns=self._now,
            )
        )
        self._interaction_destination_key = None
        self._pending_destination_after_interaction = False
        self._pending_external_motion: tuple[ExternalMotionEventV1, int, Callable | None] | None = None
        self._material_shortage_pending = False
        self._wait_placement_blocks: int | None = None
        self.terrain_dispatches: list[dict] = []
        self._root_id = navigation.session.report.session_id
        self._generation = 0
        self._revision = 0
        self._destination: Destination | None = None
        self._submitted: Destination | None = None
        self._submitted_at_ns: int | None = None
        self._submitted_motion: GoalMotion | None = None
        self._pending_planned_revision: tuple[Destination, str] | None = None
        self._motion_submissions: dict[int, GoalMotion] = {}
        self._motion_expired = False
        # idle | direct | exploring | waiting | ended
        self._mode = "idle"
        self._wait: tuple[ReachStatus, str, tuple] | None = None
        self._wait_revision: int | None = None
        self._wait_box: tuple[int, int, int, int, int, int] | None = None
        self._cached_world: tuple[tuple[str, int], object] | None = None
        self._unreachable: list[tuple] = []
        self._last_missing: tuple = ()
        self._decisions: ExplorationDecisions | None = None
        self._destination_anchor: Vec3V0 | None = None
        self._step = ExplorationStep(task_id=task_id, goal_id=goal_id, clock_ns=self._now)
        self._ground_optimization_enabled = False
        self._ending = False
        self._ended_reason: str | None = None
        self._prepared: ReachPrepared | None = None
        self._prepared_kind: str | None = None
        self._prepared_observation: tuple[str, int] | None = None
        self.destination_log: list[dict] = []
        self.mode_transitions: list[dict] = []
        self.failure_log: list[dict] = []
        self.motion_revision_counts: dict[str, int] = {}
        self.last_motion_revision_reason: str | None = None
        self._gate_history: list = []
        # External motion (knockback) recovery, moved intact from KeepDistance (T353/T354).
        self._external_detector = DamageKnockbackDetector()
        self._last_detection_sample: tuple[str, int] | None = None
        self.last_external_motion_observation: ObservationSnapshotV3 | None = None
        self.last_external_motion_event: ExternalMotionEventV1 | None = None
        self.last_external_motion_detected_at_ns: int | None = None
        self._reentry_reason: str | None = None
        self._recovery_control = ExternalMotionRecoveryController()
        self.recovery_driver: ExternalMotionRecoveryDriver | None = None
        self.external_motion_events = 0
        self.external_recoveries_completed = 0
        self.continuous_recoveries_completed = 0
        self.last_continuous_recovery_outcome = None
        self._continuous_event: ExternalMotionEventV1 | None = None
        self._continuous_start_tick: int | None = None
        self.navigation_continuation_detail: str | None = None

    # ------------------------------------------------------------------ views
    def _now(self) -> int:
        return self._clock()

    @property
    def navigation(self) -> RuntimeNavigationDriver:
        return self._navigation

    @property
    def runtime(self):
        return self._navigation.runtime

    @property
    def report(self) -> NavigationSessionReport:
        return self._navigation.session.report

    @property
    def revision(self) -> int:
        return self._revision

    @property
    def destination(self) -> Destination | None:
        return self._destination

    @property
    def submitted(self) -> Destination | None:
        return self._submitted

    @property
    def mode(self) -> str:
        return self._mode

    @property
    def unreachable_keys(self) -> tuple:
        return tuple(self._unreachable)

    @property
    def status(self) -> ReachStatus:
        if self._mode == "ended":
            return ReachStatus.ENDED
        if self._ending:
            return ReachStatus.RELEASING
        if self.recovery_driver is not None or self.continuous_recovery_active:
            return ReachStatus.RECOVERING
        if self._wait is not None:
            return self._wait[0]
        if self._mode == "idle":
            return ReachStatus.IDLE
        if self._mode == "exploring":
            return ReachStatus.EXPLORING
        if self.satisfied:
            return ReachStatus.ARRIVED
        return ReachStatus.MOVING

    @property
    def wait_reason(self) -> str | None:
        return None if self._wait is None else self._wait[1]

    @property
    def terrain_change_policy(self) -> TerrainChangePolicy | None:
        return self._terrain_change_policy

    @property
    def terrain_work(self) -> TerrainWork | None:
        return self._terrain_work

    @property
    def interaction_active(self) -> bool:
        return self._terrain_work is not None and self._terrain_work.active

    @property
    def confirmed_placements(self) -> int:
        return 0 if self._terrain_work is None else self._terrain_work.confirmed_placements

    @property
    def confirmed_minings(self) -> int:
        return 0 if self._terrain_work is None else self._terrain_work.confirmed_minings

    def _may_continue_terrain_work(self) -> bool:
        return (
            not self._ending
            and self._mode != "ended"
            and self._destination is not None
            and self._interaction_destination_key is not None
            and self._destination.key == self._interaction_destination_key
        )

    def _available_placement_blocks(self, observation) -> int | None:
        policy = self._terrain_change_policy
        if policy is None or policy.placement is None:
            return None
        inventory = getattr(observation, "inventory", None)
        if (inventory is None
                or inventory.status is not FieldStatusV0.VALID
                or inventory.value is None):
            return None
        return spendable_placement_blocks(inventory.value, policy.placement.material)

    def _hotbar_mining_tools(self, observation) -> tuple[str, ...] | None:
        if self._mining_tool_policy is None:
            return None
        inventory = getattr(observation, "inventory", None)
        if (inventory is None
                or inventory.status is not FieldStatusV0.VALID
                or inventory.value is None):
            return ()
        return summarize_hotbar_mining_tools(inventory.value, self._mining_tool_policy)

    @property
    def released(self) -> bool:
        return (self._navigation.source is None and not self._navigation.has_prepared_frame
                and self._prepared is None and self.recovery_driver is None
                and not self.interaction_active)

    @property
    def satisfied(self) -> bool:
        return (self._mode == "direct" and not self.report.terminal
                and self.report.observed_goal_status is ObservedGoalStatus.SATISFIED)

    def goal_surface(self, goal: GoalState) -> tuple[float, float, float] | None:
        return self._navigation.goal_surface(goal)

    def goal_surface_status(self, goal: GoalState) -> str:
        return self._navigation.goal_surface_status(goal)

    def compare_approach_routes(self, goal: GoalState, recipe) -> bool:
        compare = getattr(self._navigation.session, "compare_approach_routes", None)
        return compare is not None and compare(self.runtime.observation, goal, recipe)

    def take_approach_comparison(self):
        take = getattr(self._navigation.session, "take_approach_comparison", None)
        return None if take is None else take()

    def follow_approach(self, destination: Destination, path, now_ns: int) -> bool:
        result = self.set_destination(destination, now_ns)
        if result not in (ReachUpdate.STARTED, ReachUpdate.REVISED, ReachUpdate.UNCHANGED):
            return False
        return self._navigation.session.update_route_advice(
            self._goal_id, self._revision, route_version=1,
            points=tuple(node.position for node in path), reaches_destination=True,
        )

    def _current_world(self):
        observation = self.runtime.observation
        key = (observation.episode_id, observation.sequence_id)
        cached = self._cached_world
        if cached is not None and cached[0] == key:
            return cached[1]
        world = self._navigation.session.ingest(observation).world
        self._cached_world = (key, world)
        return world

    def point_sight_clear(self, eye: Vec3V0, point: Vec3V0, *, require_known: bool = False) -> bool:
        """True unless a known solid block intersects the segment from eye to point."""
        return segment_sight_clear(self._current_world(), eye, point, require_known=require_known)

    def sight_clear(self, stand: Vec3V0, target: Vec3V0, target_height: float = 1.8) -> bool:
        """True unless a known solid block intersects the eye-to-eye segment (a visible head counts)."""
        return self.point_sight_clear(
            Vec3V0(stand.x, stand.y + 1.62, stand.z),
            Vec3V0(target.x, target.y + .9 * target_height, target.z),
        )

    @property
    def active_goal(self) -> GoalState | None:
        if self._mode == "exploring" and self._decisions is not None:
            return self._decisions.goal
        if self._mode == "direct" and not self.report.terminal:
            return self._navigation.goal
        return None

    @property
    def gate_events(self) -> tuple:
        snapshot = getattr(self._navigation.session, "checkpoint_snapshot", None)
        current = () if snapshot is None else snapshot.events
        return tuple(dict(event) for event in (*self._gate_history, *current))

    @property
    def search_diagnostics(self) -> dict:
        return {} if self._decisions is None else dict(self._decisions.search_diagnostics)

    def diagnostics(self) -> dict:
        return dict(
            status=self.status.value, mode=self._mode, wait_reason=self.wait_reason,
            revision=self._revision, generation=self._generation,
            nav_state=self.report.state.value, nav_reason=self.report.reason,
            destination_kind=None if self._destination is None else self._destination.kind,
            goal=None if self.active_goal is None else self.active_goal.region.as_tuple(),
            unreachable=len(self._unreachable),
        )

    # ----------------------------------------------------------- destinations
    def set_destination(self, destination: Destination, now_ns: int) -> ReachUpdate:
        """Accept the caller's destination for this frame; submission is throttled here."""
        if type(destination) is not Destination:
            raise ContractViolation("reach destination must be typed")
        if self._ending or self._mode == "ended":
            return ReachUpdate.REJECTED
        previous = self._destination
        self._destination = destination
        if self.recovery_driver is not None:
            return ReachUpdate.THROTTLED
        if self.continuous_recovery_active:
            own = self.runtime.observation.self_state.value
            if (own is None or not own.is_on_ground
                    or self.interaction_active or self._wait is not None
                    or self._mode != "direct" or self.report.terminal):
                return ReachUpdate.THROTTLED
            submitted = self._submitted
            if submitted is None or destination.key == submitted.key:
                return ReachUpdate.UNCHANGED
            return self._replace(destination, now_ns, destination.reason)
        if self.interaction_active:
            if (self._interaction_destination_key is not None
                    and destination.key != self._interaction_destination_key):
                self._terrain_work.request_stop("destination_changed")
                self._pending_destination_after_interaction = True
            if self.interaction_active:
                return ReachUpdate.THROTTLED
            self._interaction_destination_key = None
            self._pending_destination_after_interaction = False
        if self._wait is not None:
            return self._resume_after_wait(destination, now_ns, previous)
        if self._mode == "idle":
            if not self.released:
                return ReachUpdate.THROTTLED
            return self._start(destination, now_ns, reason=destination.reason)
        if self.report.terminal:
            # The next prepared frame classifies the terminal result.
            return ReachUpdate.THROTTLED
        if self._mode == "exploring":
            return self._update_exploring(destination)
        if self._exploration_needed():
            return ReachUpdate.EXPLORING
        return self._update_direct(destination, now_ns)

    @staticmethod
    def _hold_goal(position: Vec3V0) -> GoalState:
        return standoff_region(position, position, half_extent_blocks=.5, height=StandoffHeight.AT_STAND)

    def _airborne_hold_anchor(self, position: Vec3V0) -> Vec3V0:
        if callable(getattr(self._navigation.session, "ingest", None)):
            self._current_world()
        goal = self._hold_goal(position)
        if self.goal_surface(goal) is not None:
            return position
        region = goal.region
        top_y = region.min_y
        for step in range(1, _AIRBORNE_HOLD_SEARCH_DEPTH_BLOCKS + 1):
            probe = replace(
                goal,
                region=Aabb(
                    region.min_x, top_y - step, region.min_z,
                    region.max_x, top_y - (step - 1), region.max_z,
                ),
            )
            surface = self.goal_surface(probe)
            if surface is not None:
                return Vec3V0(position.x, surface[1], position.z)
            if self.goal_surface_status(probe) == "needs_information":
                return position
        return position

    def hold_destination(self, position: Vec3V0, reason: str) -> Destination:
        observation = self.runtime.observation
        own = None if observation is None else observation.self_state.value
        anchor = (
            self._airborne_hold_anchor(position)
            if own is not None and not own.is_on_ground
            else position
        )
        return Destination(self._hold_goal(anchor), anchor, "hold", reason, urgent=True)

    def point_destination(self, point: Vec3V0, own_position: Vec3V0, reason: str, *,
                          half_extent_blocks: float = .75) -> Destination:
        goal = standoff_region(point, own_position, half_extent_blocks=half_extent_blocks,
                               height=StandoffHeight.AT_STAND)
        return Destination(goal, point, "point", reason, urgent=True)

    def _log_destination(self, old: GoalState | None, new: GoalState | None, reason: str) -> None:
        if new is None or old == new:
            return
        observation = self.runtime.observation
        own = observation.self_state.value
        tick = None if own is None else own.movement_tick_id
        self.destination_log.append(dict(
            tick=observation.sequence_id if tick is None else tick,
            old=None if old is None else old.region.as_tuple(),
            new=new.region.as_tuple(), reason=reason,
            kind=None if self._destination is None else self._destination.kind,
        ))
        if len(self.destination_log) > 512:
            del self.destination_log[:256]

    def _start(self, destination: Destination, now_ns: int, *, reason: str) -> ReachUpdate:
        if self._terrain_change_policy is not None and not self._terrain_authorized:
            set_auth = getattr(self._navigation.session, "set_terrain_authorization", None)
            if callable(set_auth):
                set_auth(self._terrain_change_policy, known_map_planning=True)
            self._terrain_authorized = True
        self._material_shortage_pending = False
        revision = self._revision + 1
        motion = None if destination.motion is None else replace(destination.motion, goal_revision=revision)
        # A same-task successor can already own the exploration planning policy.
        route_advice = self.report.planning_policy is GoalPlanningPolicy.FOLLOW_ROUTE_ADVICE
        old = self._navigation.goal
        self._navigation.start(
            self._goal_id, revision, destination.goal, now_ns, task_id=self._task_id,
            reach_policy=GoalReachPolicy.KEEP_ACTIVE_ON_REACH,
            planning_policy=(GoalPlanningPolicy.FOLLOW_ROUTE_ADVICE if route_advice
                             else GoalPlanningPolicy.PROVED_LOCAL_DIRECT_THEN_BACKGROUND),
            **({} if motion is None else {"motion": motion}),
        )
        self._revision = revision
        self._mode = "direct"
        self._wait = None
        self._record_submission(destination, motion, now_ns)
        self._log_destination(old, destination.goal, reason)
        if route_advice and self._profiles is not None:
            self._enter_exploration(reason)
            return ReachUpdate.EXPLORING
        return ReachUpdate.STARTED

    def _record_submission(self, destination: Destination, motion: GoalMotion | None, now_ns: int) -> None:
        self._submitted = destination
        self._submitted_at_ns = now_ns
        self._submitted_motion = motion
        self._pending_planned_revision = None
        self._motion_expired = False
        if motion is not None:
            self._motion_submissions[self._revision] = motion
        self._motion_submissions = {
            revision: value for revision, value in self._motion_submissions.items()
            if revision >= self._revision - 1}

    def _is_immediate_planned_revision(
        self, destination: Destination, submitted: Destination,
    ) -> bool:
        """Exceptions that bypass background-plan coalescing / interval throttling.

        1. Stand unavailable: caller marked ``stand_invalid`` or the currently
           submitted goal surface is now unavailable.
        2. Target lost / search / stop-hold transitions: ``hold`` (lost-target
           waiting, no-stand hold, search arrived, in-range hold), ``point``
           (last-seen / vantage search), or leaving ``hold``/``point`` /
           ``target_reacquired`` back to live tracking.
        Cancellation (``end``) and knockback recovery (``observe_external_motion``,
        ``continuous_recovery_active``) already bypass ``_update_direct``.
        """
        if destination.reason in ("stand_invalid", "target_reacquired"):
            return True
        if destination.kind in ("hold", "point") or submitted.kind in ("hold", "point"):
            return True
        surface_status = getattr(self._navigation.session, "goal_surface_status", None)
        if not callable(surface_status):
            return False
        if callable(getattr(self._navigation.session, "ingest", None)):
            self._current_world()
        return surface_status(submitted.goal) == "unavailable"

    def _coalesces_planned_revisions(self) -> bool:
        return (
            self._navigation.current_goal_uses_background_planning()
            and self._navigation.current_goal_is_cross_height()
        )

    def _replace_stale_pending_planned_revision(self, require_new_goal: bool) -> bool:
        pending = self._pending_planned_revision
        submitted = self._submitted
        if pending is None or submitted is None or self._mode != "direct" or self._ending:
            return False
        destination, reason = pending
        if require_new_goal and destination.key == submitted.key:
            return False
        if destination.key == submitted.key and reason not in _MOTION_REVISION_REASONS:
            self._pending_planned_revision = None
            return False
        if (reason in ("velocity_change", "motion_state")
                and self._navigation.holds_landing_responsibility()):
            return False
        self._pending_planned_revision = None
        if reason in _MOTION_REVISION_REASONS:
            self.motion_revision_counts[reason] = self.motion_revision_counts.get(reason, 0) + 1
            self.last_motion_revision_reason = reason
        return self._replace(destination, self._now(), reason) is ReachUpdate.REVISED

    def _flush_pending_planned_revision(self, now_ns: int) -> None:
        pending = self._pending_planned_revision
        if pending is None or self._submitted is None or self._submitted_at_ns is None:
            self._pending_planned_revision = None
            return
        destination, reason = pending
        submitted = self._submitted
        if destination.key == submitted.key and reason not in _MOTION_REVISION_REASONS:
            self._pending_planned_revision = None
            return
        if (reason in ("velocity_change", "motion_state")
                and self._navigation.holds_landing_responsibility()):
            return
        if self._coalesces_planned_revisions():
            if not self._is_immediate_planned_revision(destination, submitted):
                if (self._navigation.background_replacement_in_flight()
                        or now_ns - self._submitted_at_ns < self.max_revision_interval_ns):
                    return
        self._pending_planned_revision = None
        if reason in _MOTION_REVISION_REASONS:
            self.motion_revision_counts[reason] = self.motion_revision_counts.get(reason, 0) + 1
            self.last_motion_revision_reason = reason
        self._replace(destination, now_ns, reason)

    def _update_direct(self, destination: Destination, now_ns: int) -> ReachUpdate:
        submitted = self._submitted
        assert submitted is not None and self._submitted_at_ns is not None
        self.last_motion_revision_reason = None
        displacement = math.dist(_xyz(destination.anchor), _xyz(submitted.anchor))
        reason = destination.reason if destination.urgent and destination.key != submitted.key else None
        motion = destination.motion
        route_status = (None, None, False)
        if motion is not None or self._submitted_motion is not None:
            route_status = self._navigation.goal_motion_route_status()
        if motion is not None and self._submitted_motion is not None:
            refresh = self._navigation.update_goal_motion(replace(motion, goal_revision=self._revision))
            if refresh is GoalMotionRefreshStatus.EXPIRED:
                self._motion_expired = True
        motion_reason: str | None = None
        if reason is None:
            motion_reason = self._motion_revision_reason(destination, submitted, route_status)
            if motion_reason in ("velocity_change", "motion_state") and self._navigation.holds_landing_responsibility():
                return ReachUpdate.THROTTLED
            reason = motion_reason
        if self._coalesces_planned_revisions():
            if motion is not None and reason is None:
                self._pending_planned_revision = None
                return (ReachUpdate.UNCHANGED if displacement <= _POSITION_EPSILON_BLOCKS
                        else ReachUpdate.THROTTLED)
            if reason is None and (destination.key == submitted.key or displacement <= _POSITION_EPSILON_BLOCKS):
                self._pending_planned_revision = None
                return ReachUpdate.UNCHANGED
            effective_reason = reason or destination.reason
            immediate = self._is_immediate_planned_revision(destination, submitted)
            interval_elapsed = now_ns - self._submitted_at_ns >= self.max_revision_interval_ns
            if not immediate and (
                    self._navigation.background_replacement_in_flight()
                    or not interval_elapsed):
                self._pending_planned_revision = (destination, effective_reason)
                return ReachUpdate.THROTTLED
            self._pending_planned_revision = None
            if motion_reason is not None:
                self.motion_revision_counts[motion_reason] = self.motion_revision_counts.get(motion_reason, 0) + 1
                self.last_motion_revision_reason = motion_reason
            return self._replace(destination, now_ns, effective_reason)
        self._pending_planned_revision = None
        if motion_reason is not None:
            self.motion_revision_counts[motion_reason] = self.motion_revision_counts.get(motion_reason, 0) + 1
            self.last_motion_revision_reason = motion_reason
        if route_status[2] and not destination.urgent:
            return ReachUpdate.THROTTLED
        if motion is not None and reason is None:
            return (ReachUpdate.UNCHANGED if displacement <= _POSITION_EPSILON_BLOCKS
                    else ReachUpdate.THROTTLED)
        if reason is None and (destination.key == submitted.key or displacement <= _POSITION_EPSILON_BLOCKS):
            return ReachUpdate.UNCHANGED
        interval_elapsed = now_ns - self._submitted_at_ns >= self.max_revision_interval_ns
        if reason is None and displacement < self.revision_distance_blocks and not interval_elapsed:
            return ReachUpdate.THROTTLED
        return self._replace(destination, now_ns, reason or destination.reason)

    def _replace(self, destination: Destination, now_ns: int, reason: str) -> ReachUpdate:
        revision = self._revision + 1
        motion = None if destination.motion is None else replace(destination.motion, goal_revision=revision)
        motion_kwargs = {} if motion is None and self._submitted_motion is None else {"motion": motion}
        policy_kwargs = ({"planning_policy": GoalPlanningPolicy.PROVED_LOCAL_DIRECT_THEN_BACKGROUND}
                         if self.report.planning_policy is GoalPlanningPolicy.FOLLOW_ROUTE_ADVICE else {})
        old = self._navigation.goal
        if not self._navigation.replace_goal(self._goal_id, revision, destination.goal, now_ns,
                                             **motion_kwargs, **policy_kwargs):
            return ReachUpdate.REJECTED
        self._revision = revision
        self._record_submission(destination, motion, now_ns)
        self._log_destination(old, destination.goal, reason)
        return ReachUpdate.REVISED

    def _motion_revision_reason(self, destination: Destination, submitted: Destination,
                                route_status) -> str | None:
        motion = destination.motion
        if (destination.target_still != submitted.target_still
                or (motion is None) != (self._submitted_motion is None)):
            return "motion_state"
        if motion is None:
            return None
        if self._motion_expired:
            return "expired"
        previous = self._submitted_motion
        old_speed = math.hypot(previous.velocity_blocks_per_tick[0], previous.velocity_blocks_per_tick[2])
        speed = math.hypot(motion.velocity_blocks_per_tick[0], motion.velocity_blocks_per_tick[2])
        if abs(speed - old_speed) * 20 > .5:
            return "velocity_change"
        revision, route, _ = route_status
        old_motion = self._motion_submissions.get(revision)
        if route is not None and old_motion is not None:
            extension = max(0., _route_remaining(route, old_motion.reference_position))
            line = destination.kind == "stand_line"
            remaining = _route_remaining(route, motion.reference_position, extend_start=line)
            if line:
                length = sum(math.hypot(b.x - a.x, b.z - a.z) for a, b in zip(route.points, route.points[1:]))
                if remaining > length + _POSITION_EPSILON_BLOCKS:
                    return "coverage_short"
            if remaining < min(1.5, .5 * extension):
                return "coverage_short"
        return None

    def _update_exploring(self, destination: Destination) -> ReachUpdate:
        decisions = self._decisions
        assert decisions is not None
        if decisions.goal == destination.goal or not destination.urgent:
            # The exploring frame keeps the held destination until its anchor moves.
            return ReachUpdate.EXPLORING
        own = self.runtime.observation.self_state.value
        if (destination.kind != "point" and own is not None and own.is_on_ground
                and not self._navigation.session.current_action_requires_route_look()
                and self._navigation.goal_surface_status(destination.goal) == "available"
                and self._handoff_exploration(destination, destination.goal, "destination_known")):
            return ReachUpdate.REVISED
        self._replace_exploration_destination(destination, destination.reason)
        return ReachUpdate.EXPLORING

    # ------------------------------------------------------------ exploration
    def _exploration_needed(self) -> bool:
        report = self.report
        return (self._profiles is not None and report.reason in _EXPLORE_REASONS
                and (report.state is NavigationSessionState.NEEDS_INFORMATION
                     or (report.state is NavigationSessionState.FAILED
                         and report.reason.startswith("planning_scope_too_small"))))

    def _enter_exploration(self, reason: str) -> None:
        self._submitted_motion = None
        self._pending_planned_revision = None
        self._motion_submissions.clear()
        self._motion_expired = False
        if not self._ground_optimization_enabled:
            self._navigation.session.enable_ground_route_optimization()
            self._ground_optimization_enabled = True
        destination = self._destination
        assert destination is not None
        policy = self._terrain_change_policy
        has_ledger = hasattr(self._navigation.session, "terrain_ledger")
        self._decisions = ExplorationDecisions(
            goal=destination.goal, profiles=self._profiles, search_worker=self._search_worker,
            terrain_change_policy=policy if has_ledger else None,
            ledger=(None if policy is None or not has_ledger
                    else (lambda: self._navigation.session.terrain_ledger)),
        )
        self._destination_anchor = destination.anchor
        self._mode = "exploring"
        self._take_over_planning()
        self.mode_transitions.append(dict(direction="direct->exploring", reason=reason,
                                          tick=self._tick_id()))

    def _take_over_planning(self) -> None:
        report = self.report
        if not report.terminal and report.planning_policy is not GoalPlanningPolicy.FOLLOW_ROUTE_ADVICE:
            self._step.clear_advice(self._navigation)

    def _replace_exploration_destination(self, destination: Destination, reason: str) -> None:
        old = self._decisions.goal
        self._decisions.replace_destination(destination.goal)
        self._destination_anchor = destination.anchor
        self._log_destination(old, self._decisions.goal, reason)

    def _handoff_exploration(self, destination: Destination, goal: GoalState, reason: str, *,
                             scope_columns=None) -> bool:
        old = self._navigation.goal
        if not self._navigation.replace_goal(
                self._goal_id, self._revision + 1, goal, self._now(), scope_columns=scope_columns,
                planning_policy=GoalPlanningPolicy.PROVED_LOCAL_DIRECT_THEN_BACKGROUND):
            return False
        self._revision += 1
        self._record_submission(destination, None, self._now())
        self._log_destination(old, goal, reason)
        self._step.release(self._navigation)
        self._discard_decisions()
        self._mode = "direct"
        self.mode_transitions.append(dict(direction="exploring->direct", reason=reason, tick=self._tick_id()))
        return True

    def _discard_decisions(self) -> None:
        if self._decisions is not None:
            self._decisions.close()
            self._decisions = None
        if self._ground_optimization_enabled:
            self._navigation.session.restore_ground_route_optimization()
            self._ground_optimization_enabled = False

    def _tick_id(self) -> int:
        observation = self.runtime.observation
        own = observation.self_state.value
        tick = None if own is None else own.movement_tick_id
        return observation.sequence_id if tick is None else tick

    # ------------------------------------------------------- terminal results
    def _classify_terminal(self) -> tuple[ReachStatus | None, str]:
        reason = self.report.reason or ""
        if reason in _UNREACHABLE_REASONS:
            return ReachStatus.UNREACHABLE, reason
        if reason == "information_timeout" or reason.endswith("requires_information"):
            return ReachStatus.WAITING_INFO, reason
        if reason in _BUDGET_REASONS:
            return ReachStatus.BLOCKED, reason
        return None, reason

    def _wait_for(self, status: ReachStatus, reason: str, missing: tuple = ()) -> None:
        destination = self._destination
        self.failure_log.append(dict(
            tick=self._tick_id(), reason=reason, status=status.value,
            destination=None if destination is None else destination.key[1], missing=len(missing)))
        if len(self.failure_log) > 256:
            del self.failure_log[:128]
        if status is ReachStatus.UNREACHABLE and destination is not None and destination.key not in self._unreachable:
            self._unreachable.append(destination.key)
            del self._unreachable[:-64]
        self._step.release(self._navigation)
        self._discard_decisions()
        self._pending_planned_revision = None
        self._wait = (status, reason, missing)
        self._record_wait_world(destination)
        self._mode = "waiting"

    def _record_wait_world(self, destination: Destination | None) -> None:
        self._wait_placement_blocks = self._available_placement_blocks(self.runtime.observation)
        world = self._current_world()
        if world is None:
            self._wait_revision = None
            self._wait_box = None
            return
        self._wait_revision = world.geometry_revision
        own = self.runtime.observation.self_state.value
        xs, ys, zs = [], [], []
        if own is not None:
            xs.append(own.position.x)
            ys.append(own.position.y)
            zs.append(own.position.z)
        if destination is not None:
            r = destination.goal.region
            xs.extend((r.min_x, r.max_x))
            ys.extend((r.min_y, r.max_y))
            zs.extend((r.min_z, r.max_z))
        if xs:
            self._wait_box = (
                math.floor(min(xs)) - 2, math.floor(max(xs)) + 2,
                math.floor(min(ys)) - 2, math.floor(max(ys)) + 3,
                math.floor(min(zs)) - 2, math.floor(max(zs)) + 2,
            )
        else:
            self._wait_box = None

    def _wait_world_opened(self) -> tuple[bool, int | None]:
        if self._wait_revision is None:
            return False, None
        world = self._current_world()
        if world is None:
            return False, None
        current_rev = world.geometry_revision
        if current_rev == self._wait_revision:
            return False, current_rev
        changes = world.changes_since(self._wait_revision)
        if changes is None:
            return True, current_rev
        box = self._wait_box
        if box is None:
            return False, current_rev
        min_x, max_x, min_y, max_y, min_z, max_z = box
        for cell in changes:
            cx, cy, cz = cell
            if min_x <= cx <= max_x and min_y <= cy <= max_y and min_z <= cz <= max_z:
                return True, current_rev
        return False, current_rev

    def _wait_materials_increased(self) -> bool:
        if self._terrain_change_policy is None or self._terrain_change_policy.placement is None:
            return False
        current = self._available_placement_blocks(self.runtime.observation)
        if current is None:
            return False
        if self._wait_placement_blocks is None:
            self._wait_placement_blocks = current
            return False
        if current > self._wait_placement_blocks:
            return True
        if current < self._wait_placement_blocks:
            self._wait_placement_blocks = current
        return False

    def _handle_terminal(self, now_ns: int) -> None:
        """Called once the terminal session released the body."""
        status, reason = self._classify_terminal()
        if status is None:
            self.failure_log.append(dict(tick=self._tick_id(), reason=reason, status="retry",
                                         destination=None if self._destination is None
                                         else self._destination.key[1], missing=0))
            if not self._restart(self._destination, now_ns, f"retry/{reason}"):
                self._wait_for(ReachStatus.BLOCKED, reason)
            return
        if status is ReachStatus.UNREACHABLE and self._material_shortage_pending:
            self._material_shortage_pending = False
            self._wait_for(ReachStatus.BLOCKED, "insufficient_placement_materials")
            return
        missing = self._last_missing if status is ReachStatus.WAITING_INFO else ()
        self._wait_for(status, reason, missing)
        if status is ReachStatus.UNREACHABLE and self._destination is not None:
            # The caller may already hold a different destination for this frame.
            pass

    def _resume_after_wait(self, destination: Destination, now_ns: int,
                           previous: Destination | None) -> ReachUpdate:
        if not self.released:
            return ReachUpdate.WAITING
        status, reason, missing = self._wait
        changed = previous is None or destination.key != previous.key
        if destination.key in self._unreachable:
            ready = False
        elif status is ReachStatus.UNREACHABLE:
            ready = True
        elif status is ReachStatus.WAITING_INFO:
            ready = changed or self._missing_known(missing)
        else:
            ready = changed
        reopen = status is ReachStatus.BLOCKED
        if not ready:
            opened, current_rev = self._wait_world_opened()
            if current_rev is not None:
                self._wait_revision = current_rev
            if opened or self._wait_materials_increased():
                self.forget_unreachable()
                ready = True
                reopen = True
        if not ready:
            return ReachUpdate.WAITING
        if not self._restart(destination, now_ns, f"resume_after_{status.value}",
                             reopen=reopen):
            return ReachUpdate.WAITING
        return ReachUpdate.STARTED

    def _missing_known(self, missing) -> bool:
        if not missing:
            return True
        frame = self._navigation.session.ingest(self.runtime.observation)
        return any(frame.world.cell(cell).knowledge is not CellKnowledge.UNKNOWN for cell in missing)

    def forget_unreachable(self) -> None:
        """The target moved to new ground: earlier verdicts no longer apply."""
        self._unreachable.clear()

    def _restart(self, destination: Destination | None, now_ns: int, reason: str, *,
                 reopen: bool = False) -> bool:
        if destination is None or not self.released:
            return False
        session = self._navigation.session
        evidence = session.same_task_continuation_evidence()
        if evidence is None and reopen:
            evidence = session.reopen_persistent_continuation(demand_changed=True)
        if evidence is None:
            return False
        self._rebuild(session, evidence, "r")
        self._wait = None
        self._wait_revision = None
        self._wait_box = None
        self._wait_placement_blocks = None
        self._material_shortage_pending = False
        self._mode = "idle"
        self._start(destination, now_ns, reason=reason)
        return True

    def _rebuild(self, session, evidence, purpose: str) -> None:
        self._step.release(self._navigation)
        self._discard_decisions()
        self._pending_planned_revision = None
        self._cached_world = None
        snapshot = getattr(session, "checkpoint_snapshot", None)
        if snapshot is not None:
            self._gate_history.extend(dict(event) for event in snapshot.events)
            del self._gate_history[:-2048]
        self._generation += 1
        successor = session.rebuild_same_task(f"{self._root_id}-{purpose}{self._generation}", evidence)
        self._navigation = RuntimeNavigationDriver(
            self._navigation.runtime, successor, clock_ns=self._clock,
            observation_request=self._navigation.observation_request)

    # ------------------------------------------------------------- frame flow
    def task(self, deadline_ns: int):
        return self._navigation._task(deadline_ns)

    @property
    def needs_transport_completion(self) -> bool:
        return self._navigation._local_not_dispatched is not None

    def prepare(self, profile: BehaviorProfileV0, owner_deadline_ns: int,
                gaze: GazeArbiter) -> ReachPrepared:
        """Prepare one shared frame; the caller sends it and calls ``adopt`` or ``discard``."""
        if self._prepared is not None:
            raise ContractViolation("reach already has a prepared frame")
        observation = self.runtime.observation
        key = observation.episode_id, observation.sequence_id
        if self._prepared_observation == key:
            raise ContractViolation("reach observation already prepared")
        try:
            prepared = self._prepare(profile, owner_deadline_ns, gaze)
        except BaseException:
            if self._navigation.has_prepared_frame:
                self._navigation.discard_prepared()
            self._prepared_kind = None
            raise
        if prepared.proposals:
            self._prepared = prepared
            self._prepared_observation = key
        return prepared

    def adopt(self, result: RuntimeStepResultV1) -> None:
        if self._prepared is None:
            raise ContractViolation("reach has no prepared frame")
        kind = self._prepared_kind
        self._prepared = None
        self._prepared_kind = None
        self._cached_world = None
        if kind == "navigation":
            self._navigation.adopt_result(result)
        elif type(result.observation) is ObservationSnapshotV3:
            self._navigation.session.ingest(result.observation)
        if not self.report.terminal and self.report.missing_cells:
            self._last_missing = tuple(self.report.missing_cells)
        self.sync_continuous_recovery()
        if self._ending and self._navigation.source is None:
            self._mode = "ended"

    def discard(self) -> None:
        if self._prepared is None:
            raise ContractViolation("reach has no prepared frame")
        if self._navigation.has_prepared_frame:
            self._navigation.discard_prepared()
        self._prepared = None
        self._prepared_kind = None
        self._prepared_observation = None

    def _choose_gaze(self, gaze: GazeArbiter, deadline: int, now: int, *, info_aim=None):
        cues = () if self._threat_facts is None else self._threat_facts.unresolved_cues
        return gaze.choose(self.runtime, deadline, now, info_aim=info_aim, sound_cues=cues,
                           yield_target_to_sound=self._yield_target_to_sound)

    def _idle(self, owner_deadline_ns: int, gaze: GazeArbiter, reason: str) -> ReachPrepared:
        now = self._now()
        deadline = min(owner_deadline_ns, now + _STEP_WINDOW_NS)
        if deadline <= now:
            raise _OwnerDeadlineExpired("reach idle window expired")
        choice = self._choose_gaze(gaze, deadline, now)
        gaze.accept_sound(choice, self.runtime.observation)
        intents = () if choice.envelope is None or not choice.owned else (choice.envelope,)
        self._prepared_kind = "idle"
        proposal = ControlFrameProposalV1(intents, self._navigation._current_observation_request())
        return ReachPrepared((proposal,), look_accepted=choice.envelope is not None, gaze=choice,
                             reason=reason, deadline_ns=deadline)

    def _navigation_frame(self, owner_deadline_ns: int, gaze: GazeArbiter, *, info_aim=None,
                          own_look: bool = True) -> ReachPrepared:
        navigation = self._navigation
        now = self._now()
        deadline = min(owner_deadline_ns, now + _STEP_WINDOW_NS)
        if deadline <= now:
            raise _OwnerDeadlineExpired("reach action window expired")
        choice = self._choose_gaze(gaze, deadline, now, info_aim=info_aim) if own_look else GazeChoice(None, None)
        stale_cb = (
            self._replace_stale_pending_planned_revision
            if (self._mode == "direct"
                and self._pending_planned_revision is not None
                and not self._ending)
            else None
        )
        proposals = navigation.prepare_proposals(
            deadline, conditioned_look=choice.envelope, conditioned_look_priority=choice.priority,
            **({} if stale_cb is None else {"on_stale_background_end": stale_cb}),
        )
        self._prepared_kind = "navigation"
        accepted = (choice.envelope is not None
                    and navigation.prepared_proposal.caller_look_accepted
                    and (choice.priority == "preferred"
                         or not navigation.session.current_action_requires_route_look()))
        if choice.envelope is not None and not accepted:
            gaze.rejected()
        if accepted and choice.owned:
            gaze.accept_sound(choice, self.runtime.observation)
            proposals = (ControlFrameProposalV1((choice.envelope,)), *proposals)
        return ReachPrepared(proposals, look_accepted=accepted, gaze=choice,
                             deadline_ns=navigation._prepared_deadline_ns)

    def _release_frame(self, owner_deadline_ns: int, gaze: GazeArbiter, reason: str,
                       then: Callable[[], ReachPrepared]) -> ReachPrepared:
        """Release the current session; keep advancing it while the body hands off."""
        navigation = self._navigation
        if navigation.source is None:
            return then()
        if navigation.state is not RuntimeNavigationDriverState.STOPPING and navigation.release(reason):
            return then()
        return self._navigation_frame(owner_deadline_ns, gaze, own_look=False)

    def _prepare(self, profile, owner_deadline_ns, gaze: GazeArbiter) -> ReachPrepared:
        if self.continuous_recovery_active:
            return self._navigation_frame(owner_deadline_ns, gaze, own_look=False)
        if self._ending:
            def ended() -> ReachPrepared:
                self._mode = "ended"
                return ReachPrepared(reason="released")
            return self._release_frame(owner_deadline_ns, gaze, self._ended_reason or "reach_ended", ended)
        if self._mode == "waiting":
            if self._wait is not None and self.released and self._destination is not None:
                opened, current_rev = self._wait_world_opened()
                if current_rev is not None:
                    self._wait_revision = current_rev
                if opened or self._wait_materials_increased():
                    self.forget_unreachable()
                    if self._restart(self._destination, self._now(),
                                     f"resume_after_{self._wait[0].value}", reopen=True):
                        return self._prepare(profile, owner_deadline_ns, gaze)
            return self._release_frame(owner_deadline_ns, gaze, self.wait_reason or "reach_waiting",
                                       lambda: self._idle(owner_deadline_ns, gaze, "waiting"))
        if self._mode == "idle":
            if self._navigation.source is not None:
                return self._release_frame(owner_deadline_ns, gaze, "reach_idle",
                                           lambda: self._idle(owner_deadline_ns, gaze, "idle"))
            return self._idle(owner_deadline_ns, gaze, "idle")
        if self._mode == "direct":
            if (self._pending_planned_revision is not None
                    and not self.report.terminal
                    and not self._exploration_needed()
                    and self._navigation.state is not RuntimeNavigationDriverState.INTERACTION_REQUIRED):
                self._flush_pending_planned_revision(self._now())
            report = self.report
            if report.terminal and not self._exploration_needed():
                def classify() -> ReachPrepared:
                    self._handle_terminal(self._now())
                    if self._mode == "waiting":
                        return self._idle(owner_deadline_ns, gaze, "waiting")
                    return self._prepare(profile, owner_deadline_ns, gaze)
                return self._release_frame(owner_deadline_ns, gaze, report.reason, classify)
            if (self._terrain_work is not None
                    and self._navigation.state is RuntimeNavigationDriverState.INTERACTION_REQUIRED):
                return self._begin_required_interaction(profile, owner_deadline_ns, gaze)
            if not self._exploration_needed():
                return self._navigation_frame(owner_deadline_ns, gaze)
            self._enter_exploration(report.reason)
        elif self._exploration_needed():
            self._take_over_planning()
        return self._exploring_frame(profile, owner_deadline_ns, gaze)

    def _begin_required_interaction(
        self, profile, owner_deadline_ns: int, gaze: GazeArbiter,
    ) -> ReachPrepared:
        assert self._terrain_work is not None
        gaze.release(self.runtime)
        self._step.release_look(self._navigation)
        self._interaction_destination_key = (
            None if self._destination is None else self._destination.key
        )
        self._pending_destination_after_interaction = False
        outcome = self._terrain_work.begin_required(self._navigation)
        if outcome.status is TerrainInteractionHandoffStatus.INVENTORY_UNAVAILABLE:
            self._interaction_destination_key = None
            mining = self._terrain_work.last_required_is_mining
            if not self._navigation.suspend_for_interaction():
                return self._navigation_frame(owner_deadline_ns, gaze, own_look=False)
            if mining:
                self._navigation.session.reject_required_mining(
                    self.runtime.observation, outcome.reason,
                )
            else:
                self._material_shortage_pending = True
                self._navigation.session.reject_required_placement(
                    self.runtime.observation, outcome.reason,
                )
            self._navigation.resume_after_interaction()
            return self._prepare(profile, owner_deadline_ns, gaze)
        if outcome.status is TerrainInteractionHandoffStatus.SUSPENDING:
            self._interaction_destination_key = None
            return self._navigation_frame(owner_deadline_ns, gaze, own_look=False)
        self.terrain_dispatches.append(dict(
            tick=self._tick_id(), source="required",
            interaction_id=outcome.interaction_id,
            destination_key=self._interaction_destination_key,
        ))
        return ReachPrepared(reason="terrain_interaction_started")

    def tick_interaction(
        self, profile: BehaviorProfileV0, owner_deadline_ns: int,
    ) -> RuntimeStepResultV1 | None:
        """Advance the active terrain interaction exclusively (D170 §3.5 exception 3)."""
        work = self._terrain_work
        if work is None or not work.active:
            raise ContractViolation("reach has no active terrain interaction")
        self._cached_world = None
        observation = self.runtime.observation
        frame = self._navigation.session.ingest(observation)
        tick = frame.body.movement_tick_id
        if tick is None:
            tick = observation.sequence_id
        deadline = min(owner_deadline_ns, self._now() + _STEP_WINDOW_NS)
        previous_id = work.active_interaction_id
        outcome = work.tick(
            self._navigation, profile, deadline, frame=frame, tick=tick,
        )
        if work.active and work.active_interaction_id != previous_id:
            self.terrain_dispatches.append(dict(
                tick=tick, source=work.mode or "chained",
                interaction_id=work.active_interaction_id,
                destination_key=self._interaction_destination_key,
            ))
        self._cached_world = None
        if work.active:
            return outcome.step_result
        self._interaction_destination_key = None
        if self._ending:
            if not self._navigation.session.report.terminal:
                self._navigation.session.cancel(self._ended_reason or "reach_ended")
            if self._navigation.source is None:
                self._mode = "ended"
            return outcome.step_result
        if self._pending_external_motion is not None:
            return outcome.step_result
        if self._navigation.state is RuntimeNavigationDriverState.INTERACTION_SUSPENDED:
            self._navigation.resume_after_interaction()
        if self._pending_destination_after_interaction and self._destination is not None:
            self._pending_destination_after_interaction = False
            destination = self._destination
            if self._mode == "direct" and not self.report.terminal:
                self._replace(destination, self._now(), "destination_changed_after_interaction")
            elif self._mode == "exploring" and self._decisions is not None:
                self._update_exploring(destination)
                if (self._mode == "exploring" and self._decisions is not None
                        and self._decisions.goal != destination.goal):
                    self._replace_exploration_destination(
                        destination, "destination_changed_after_interaction",
                    )
        elif (outcome.status in (TerrainInteractionHandoffStatus.FAILED,
                                 TerrainInteractionHandoffStatus.CANCELLED)
                and self._mode == "direct"
                and not work.last_required_is_mining
                and not self.report.terminal):
            self._navigation.session.cancel(outcome.reason)
        return outcome.step_result

    def _exploring_frame(self, profile, owner_deadline_ns, gaze: GazeArbiter) -> ReachPrepared:
        session = self._navigation.session
        observation = self.runtime.observation
        frame = session.ingest(observation)
        tick = frame.body.movement_tick_id
        if tick is None:
            tick = observation.sequence_id
        decisions = self._decisions
        destination = self._destination
        latest = destination.goal
        if decisions.goal != latest:
            displacement = math.dist(_xyz(destination.anchor), _xyz(self._destination_anchor))
            if displacement > EXPLORATION_DESTINATION_HOLD_BLOCKS:
                self._replace_exploration_destination(destination, "anchor_moved")
            elif _inside(frame.body.position, decisions.goal) and not _inside(frame.body.position, latest):
                self._replace_exploration_destination(destination, "old_destination_reached")
            elif replace(decisions.goal, region=latest.region) != latest:
                self._replace_exploration_destination(destination, "goal_contract_changed")
            elif (self._navigation.goal_surface_status(decisions.goal) == "unavailable"
                  and self._navigation.goal_surface_status(latest) != "unavailable"):
                self._replace_exploration_destination(destination, "held_destination_unavailable")
        if session.report.terminal:
            continued = self._continue_failed_subgoal(frame, tick)
            if self._mode == "waiting":
                return self._release_frame(owner_deadline_ns, gaze, self.wait_reason or "reach_waiting",
                                           lambda: self._idle(owner_deadline_ns, gaze, "waiting"))
            if not continued:
                return self._navigation_frame(owner_deadline_ns, gaze, own_look=False)
            session = self._navigation.session
            frame = session.ingest(self.runtime.observation)
        ledger = getattr(self.runtime, "input_ledger", None)
        anchor = None if ledger is None else session.execution_anchor(observation, ledger)
        if self._terrain_change_policy is None:
            decision = decisions.decide(frame, tick, session=session, state_anchor=anchor)
        else:
            decision = decisions.decide(
                frame, tick, session=session, state_anchor=anchor,
                available_placement_blocks=self._available_placement_blocks(observation),
                hotbar_mining_tools=self._hotbar_mining_tools(observation),
                recently_placed=(() if self._mining_tool_policy is None
                                 else tuple(sorted(session.terrain_ledger.recently_placed))),
            )
        if decision.terminal is not None:
            if decisions.placement_temporarily_unavailable:
                self._wait_for(ReachStatus.BLOCKED, "insufficient_placement_materials")
                return self._release_frame(owner_deadline_ns, gaze, "insufficient_placement_materials",
                                           lambda: self._idle(owner_deadline_ns, gaze, "waiting"))
            # The exploration search proved this destination unreachable.
            self._wait_for(ReachStatus.UNREACHABLE, decision.terminal.reason)
            return self._release_frame(owner_deadline_ns, gaze, decision.terminal.reason,
                                       lambda: self._idle(owner_deadline_ns, gaze, "waiting"))
        planned = decision.planned_mining or decision.planned_placement
        if planned is not None and self._terrain_work is not None:
            gaze.release(self.runtime)
            self._step.release_look(self._navigation)
            if session.active_route is not None:
                self._step.clear_advice(self._navigation)
            self._interaction_destination_key = (
                None if self._destination is None else self._destination.key
            )
            self._pending_destination_after_interaction = False
            outcome = self._terrain_work.begin_planned(
                self._navigation, decisions, planned, frame, tick,
            )
            if outcome.status is TerrainInteractionHandoffStatus.SUSPENDING:
                self._interaction_destination_key = None
                return self._navigation_frame(owner_deadline_ns, gaze, own_look=False)
            if outcome.status is TerrainInteractionHandoffStatus.ACTIVE:
                self.terrain_dispatches.append(dict(
                    tick=tick, source="planned",
                    interaction_id=outcome.interaction_id,
                    destination_key=self._interaction_destination_key,
                ))
                return ReachPrepared(reason="terrain_interaction_started")
            self._interaction_destination_key = None
        view = decisions.view
        if view is not None and view.all_known:
            # Any remaining goal difference is confined to the region.
            if decisions.goal == latest or (view.route and _inside(view.route[-1].position, latest)):
                goal, reason = latest, "known_route_to_latest_goal"
            else:
                goal, reason = decisions.goal, "known_route_to_held_destination"
            self._handoff_exploration(destination, goal, reason, scope_columns=decisions.scope_columns())
            return self._navigation_frame(owner_deadline_ns, gaze)
        navigation = self._navigation
        old = navigation.goal
        stepped = self._step.tick(
            navigation, decisions, decision, frame, tick, profile, owner_deadline_ns,
            next_revision=lambda: self._revision + 1,
            control=lambda _profile, deadline, aim: self._exploring_control(deadline, gaze, aim))
        if navigation.goal_revision is not None and navigation.goal_revision > self._revision:
            self._revision = navigation.goal_revision
            self._log_destination(old, navigation.goal, "exploration_goal_submitted")
        return stepped.result

    def _exploring_control(self, owner_deadline_ns, gaze: GazeArbiter, aim) -> ReachPrepared:
        session = self._navigation.session
        if (session.current_action_requires_route_look()
                or session.report.state is NavigationSessionState.NEEDS_INFORMATION):
            return self._navigation_frame(owner_deadline_ns, gaze, own_look=False)
        return self._navigation_frame(owner_deadline_ns, gaze, info_aim=aim)

    def _continue_failed_subgoal(self, frame, tick) -> bool:
        navigation = self._navigation
        session = navigation.session
        if navigation.goal == self._decisions.goal:
            terminal = self._decisions.failed_subgoal(frame, tick, session.report.reason)
            if terminal is not None:
                self._wait_for(ReachStatus.UNREACHABLE, terminal.reason)
                return False
        self._step.release(navigation)
        if navigation.source is not None and (
                navigation.state is RuntimeNavigationDriverState.STOPPING
                or not navigation.release(session.report.reason)):
            return False
        evidence = session.same_task_continuation_evidence()
        if evidence is None:
            self._wait_for(ReachStatus.BLOCKED, "navigation_task_continuation_unavailable")
            return False
        decisions = self._decisions
        self._decisions = None  # keep the search across the rebuild
        optimized = self._ground_optimization_enabled
        self._ground_optimization_enabled = False
        self._rebuild(session, evidence, "x")
        self._decisions = decisions
        if optimized:
            self._navigation.session.enable_ground_route_optimization()
            self._ground_optimization_enabled = True
        revision = navigation.goal_revision if navigation.goal == decisions.goal else self._revision + 1
        self._navigation.start(
            self._goal_id, revision, decisions.goal, self._now(), task_id=self._task_id,
            reach_policy=GoalReachPolicy.KEEP_ACTIVE_ON_REACH,
            planning_policy=GoalPlanningPolicy.FOLLOW_ROUTE_ADVICE)
        self._revision = max(self._revision, revision)
        self._log_destination(navigation.goal, decisions.goal, "exploration_rebuilt")
        decisions.restarted()
        decisions.destination_submitted(frame, tick)
        return True

    # -------------------------------------------------------------- lifecycle
    def end(self, reason: str) -> None:
        """Begin releasing the body; ``status`` becomes ENDED once released."""
        self._record_continuous_end("continuous_recovery_aborted", reason=reason)
        self._pending_external_motion = None
        self._pending_destination_after_interaction = False
        self._pending_planned_revision = None
        self._ending = True
        self._ended_reason = reason
        if self.interaction_active:
            self._terrain_work.cancel(reason)
        if not self.interaction_active:
            self._interaction_destination_key = None
            if (self._navigation.state is RuntimeNavigationDriverState.INTERACTION_SUSPENDED
                    and not self._navigation.session.report.terminal):
                self._navigation.session.cancel(reason)
        self._step.release(self._navigation)
        self._discard_decisions()
        if (not self.interaction_active
                and self._navigation.source is None
                and not self._navigation.has_prepared_frame):
            self._mode = "ended"

    def try_finish_end(self) -> bool:
        """Release without a frame when the body is already quiescent."""
        if not self._ending:
            return False
        if self.interaction_active:
            return False
        navigation = self._navigation
        if navigation.state is RuntimeNavigationDriverState.INTERACTION_SUSPENDED:
            if not navigation.session.report.terminal:
                navigation.session.cancel(self._ended_reason or "reach_ended")
            self._mode = "ended"
            return True
        if navigation.source is None:
            self._mode = "ended"
            return True
        if (navigation.has_prepared_frame or self._prepared is not None
                or navigation.state is RuntimeNavigationDriverState.STOPPING):
            return False
        if self.runtime.state is not RuntimeStateV1.READY or navigation.release(self._ended_reason):
            if navigation.source is None:
                self._mode = "ended"
                return True
        return False

    def close_resources_only(self) -> None:
        try:
            if self._decisions is not None:
                self._decisions.close()
        finally:
            self._decisions = None
            self._ground_optimization_enabled = False
            self.recovery_driver = None
            self._pending_external_motion = None
            self._interaction_destination_key = None
            self._pending_destination_after_interaction = False
            self._pending_planned_revision = None

    # -------------------------------------------------- external motion (T353)
    def detect_external_motion(self, observation: ObservationSnapshotV3, *,
                               target_revision: int = 0) -> ExternalMotionDetection:
        sample = observation.episode_id, observation.sequence_id
        if sample == self._last_detection_sample:
            return ExternalMotionDetection(None, "duplicate_observation")
        navigation = self._navigation
        runtime = navigation.runtime
        residual = navigation.session.motion_residual(observation, runtime.input_ledger)
        detection = self._external_detector.observe(observation, residual)
        self._last_detection_sample = sample
        runtime.record_task_event("external_motion_detection", {
            "schema_version": "mc2p.external-motion-detection-event.v1",
            "episode_id": observation.episode_id, "task_id": self._task_id,
            "goal_id": self._goal_id, "target_revision": target_revision,
            "observation_sequence_id": observation.sequence_id, "detection": detection,
        })
        if detection.event is not None:
            self.last_external_motion_event = detection.event
            self.last_external_motion_observation = observation
            self.last_external_motion_detected_at_ns = self._now()
        return detection

    def _try_continue_after_external_motion(self, event: ExternalMotionEventV1) -> bool:
        navigation = self._navigation
        if self.recovery_driver is not None or navigation.source is None:
            return False
        runtime = navigation.runtime
        observation = runtime.observation
        reentry = navigation.session.external_motion_reentry(observation)
        self._reentry_reason = reentry.reason
        if reentry.status is not ExternalMotionReentryStatus.CONTINUE_NAVIGATION:
            return False
        continuous = not event.is_on_ground and navigation.session.flat_knockback_active
        if continuous:
            if self._continuous_event is None:
                self._continuous_start_tick = event.movement_tick_id
            self._continuous_event = event
        self.external_motion_events += 1
        runtime.record_task_event("external_motion_recovery", {
            "schema_version": "mc2p.external-motion-recovery-event.v1",
            "episode_id": event.episode_id, "recovery_scope_id": self._task_id,
            "stage": "navigation_reanchored", "observation_sequence_id": observation.sequence_id,
            "movement_tick_id": observation.self_state.value.movement_tick_id, "event": event,
            "reason": reentry.reason,
            "mode": "flat_airborne_continuous" if continuous else "grounded_reentry",
            "start_movement_tick_id": self._continuous_start_tick if continuous else None,
            "movement_source_id": navigation.source.source_id,
        })
        return True

    @property
    def continuous_recovery_active(self) -> bool:
        return self._continuous_event is not None and self._navigation.session.flat_knockback_active

    @property
    def self_damage_pending(self) -> bool:
        """True when the external-motion detector has self-damage awaiting knockback attribution."""
        return self._external_detector.has_pending_damage

    def sync_continuous_recovery(self, *, revalidate=False) -> ExternalMotionEventV1 | None:
        event = self._continuous_event
        if event is None:
            return None
        session = self._navigation.session
        if revalidate:
            session.revalidate_flat_knockback(self.runtime.observation)
        outcome = session.flat_knockback_outcome
        if outcome is None:
            return None
        if outcome.resume_mode is not None:
            self.continuous_recoveries_completed += 1
            self.last_continuous_recovery_outcome = outcome
            self._record_continuous_end("continuous_recovery_completed", outcome)
        elif not self.runtime.observation.self_state.value.is_on_ground:
            return event
        else:
            self._record_continuous_end("continuous_recovery_aborted", outcome)
        return None

    def _record_continuous_end(self, stage, outcome=None, *, reason=None) -> None:
        event = self._continuous_event
        if event is None:
            return
        runtime = self.runtime
        observation = runtime.observation
        tick = observation.self_state.value.movement_tick_id if outcome is None else outcome.movement_tick_id
        runtime.record_task_event("external_motion_recovery", {
            "schema_version": "mc2p.external-motion-recovery-event.v1",
            "episode_id": event.episode_id, "recovery_scope_id": self._task_id, "stage": stage,
            "observation_sequence_id": (observation.sequence_id if outcome is None
                                        else outcome.observation_sequence_id),
            "movement_tick_id": tick,
            "elapsed_ticks": None if tick is None else tick - self._continuous_start_tick,
            "resume_mode": None if outcome is None else outcome.resume_mode,
            "reason": reason if outcome is None else outcome.rejection,
            "event_id": event.event_id,
        })
        self._continuous_event = None
        self._continuous_start_tick = None

    def observe_external_motion(
        self, *, task_deadline_ns: int, target_revision: int = 0,
        before_handoff: Callable[[], Iterable[str]] | None = None,
        on_event: Callable[[ExternalMotionEventV1], None] | None = None,
    ) -> ExternalMotionOutcome:
        """Check the newest observation for knockback and classify the outcome."""
        runtime = self.runtime
        if (runtime.state is not RuntimeStateV1.READY or self._ending or self._mode == "ended"
                or not hasattr(runtime, "input_ledger")):
            return ExternalMotionOutcome.NONE
        if (self.recovery_driver is None and not self.interaction_active
                and self._pending_external_motion is not None):
            pending_event, pending_deadline, pending_handoff = self._pending_external_motion
            self._pending_external_motion = None
            self._begin_external_recovery(
                pending_event,
                max(pending_deadline, task_deadline_ns),
                pending_handoff if before_handoff is None else before_handoff,
            )
            return ExternalMotionOutcome.RECOVERY_STARTED
        detection = self.detect_external_motion(runtime.observation, target_revision=target_revision)
        event = detection.event
        if event is not None:
            if self.recovery_driver is not None:
                self.recovery_driver.observe_event(event)
                self.external_motion_events += 1
                return ExternalMotionOutcome.DURING_RECOVERY
            if self.interaction_active:
                if on_event is not None:
                    on_event(event)
                released, _ = self._terrain_work.cancel("external_motion")
                if released:
                    self._interaction_destination_key = None
                    self._pending_destination_after_interaction = False
                    self._begin_external_recovery(event, task_deadline_ns, before_handoff)
                    return ExternalMotionOutcome.RECOVERY_STARTED
                self._pending_external_motion = (event, task_deadline_ns, before_handoff)
                return ExternalMotionOutcome.NONE
            if on_event is not None:
                on_event(event)
            if self._try_continue_after_external_motion(event):
                return ExternalMotionOutcome.CONTINUED
            self._begin_external_recovery(event, task_deadline_ns, before_handoff)
            return ExternalMotionOutcome.RECOVERY_STARTED
        if self.recovery_driver is None:
            aborted = self.sync_continuous_recovery(revalidate=True)
            if aborted is not None:
                self._begin_external_recovery(aborted, task_deadline_ns, before_handoff)
                return ExternalMotionOutcome.RECOVERY_STARTED
        return ExternalMotionOutcome.NONE

    def _begin_external_recovery(self, event: ExternalMotionEventV1, task_deadline_ns: int,
                                 before_handoff) -> None:
        self._pending_planned_revision = None
        navigation = self._navigation
        runtime = navigation.runtime
        already_counted = self._continuous_event == event
        if self._continuous_event is not None:
            self._record_continuous_end(
                "continuous_recovery_aborted", navigation.session.flat_knockback_outcome,
                reason="flat_knockback_external_handoff")
        old_source = None if navigation.source is None else navigation.source.source_id
        retired = [] if old_source is None else [old_source]
        if before_handoff is not None:
            retired.extend(before_handoff())
        if self._step.look_source is not None:
            retired.append(self._step.look_source.source_id)
            self._step.release_look(navigation)
        recovery = ExternalMotionRecoveryDriver(
            runtime, task_deadline_ns=task_deadline_ns, clock_ns=self._clock,
            observation_request=navigation.observation_request,
            controller=self._recovery_control, evidence_scope_id=self._task_id)
        recovery.start(event)
        self.recovery_driver = recovery
        if (navigation.source is not None
                or navigation.state is RuntimeNavigationDriverState.INTERACTION_SUSPENDED):
            navigation.transfer_to_successor(recovery, "external_motion_recovery_owns_body")
        runtime.record_task_event("external_motion_recovery", {
            "schema_version": "mc2p.external-motion-recovery-event.v1",
            "episode_id": event.episode_id, "recovery_scope_id": self._task_id,
            "stage": "parent_handoff", "observation_sequence_id": runtime.observation.sequence_id,
            "event_id": event.event_id, "old_movement_source_id": old_source,
            "retired_source_ids": tuple(retired), "old_front_invalidated": navigation.source is None,
            "recovery_source_id": recovery.source.source_id,
            "navigation_reentry_reason": self._reentry_reason,
        })
        if not already_counted:
            self.external_motion_events += 1

    def tick_external_recovery(
        self, profile: BehaviorProfileV0, owner_deadline_ns: int, *,
        after_step: Callable[[], None] | None = None,
    ) -> ExternalRecoveryStep:
        """Recovery advances its own neutral frames exclusively (D170 §3.5)."""
        recovery = self.recovery_driver
        if recovery is None:
            raise ContractViolation("reach has no active external recovery")
        runtime = self.runtime
        recovery.task_deadline_ns = owner_deadline_ns
        result = recovery.tick(profile, min(owner_deadline_ns, self._now() + _STEP_WINDOW_NS))
        if runtime.state is not RuntimeStateV1.READY:
            self._handle_recovery_control_unavailable()
            return ExternalRecoveryStep(result, "runtime_not_ready", runtime.state.value)
        if after_step is not None:
            after_step()
        report = recovery.report
        if report.state == "cancelled":
            self.recovery_driver = None
            self._handle_recovery_control_unavailable()
            self._wait_for(ReachStatus.BLOCKED, "external_recovery_cancelled")
            return ExternalRecoveryStep(result, "cancelled", report.reason)
        if not report.complete:
            return ExternalRecoveryStep(result, "running", report.reason)
        self.external_recoveries_completed += 1
        observation = runtime.observation
        runtime.record_task_event("external_motion_recovery", {
            "schema_version": "mc2p.external-motion-recovery-event.v1",
            "episode_id": observation.episode_id, "recovery_scope_id": self._task_id,
            "stage": "parent_reanchored", "observation_sequence_id": observation.sequence_id,
            "movement_tick_id": observation.self_state.value.movement_tick_id,
            "completed_generation": report.active_generation,
        })
        self.recovery_driver = None
        if report.task_limit_reason is not None:
            self._wait_for(ReachStatus.BLOCKED, report.task_limit_reason)
            return ExternalRecoveryStep(result, "task_limit", report.task_limit_reason)
        detail = self._resume_after_external_recovery()
        self.navigation_continuation_detail = detail
        if detail is not None:
            self._handle_recovery_control_unavailable()
            self._wait_for(ReachStatus.BLOCKED, "navigation_task_continuation_unavailable")
            return ExternalRecoveryStep(result, "continuation_failed",
                                        "navigation_task_continuation_unavailable", detail)
        return ExternalRecoveryStep(result, "completed", report.reason)

    def _resume_after_external_recovery(self) -> str | None:
        navigation = self._navigation
        runtime, session = navigation.runtime, navigation.session
        try:
            completed = navigation.complete_body_transfer(runtime.observation, runtime.input_ledger)
        except ContractViolation as error:
            return "body_transfer_contract/" + str(error)
        if not completed:
            return session.body_transfer_reason or "body_transfer_incomplete"
        evidence = session.same_task_continuation_evidence()
        if evidence is None:
            return "same_task_continuation_evidence_unavailable"
        try:
            self._rebuild(session, evidence, "k")
        except ContractViolation as error:
            return "rebuild_same_task/" + str(error)
        # The next destination from the caller starts the rebuilt session.
        self._mode = "idle"
        self._wait = None
        self._submitted = None
        self._submitted_motion = None
        self._motion_submissions.clear()
        return None

    def _handle_recovery_control_unavailable(self) -> None:
        session = self._navigation.session
        if session.body_transfer_pending:
            session.handle_control_unavailable()

    def cancel_external_recovery(self, profile: BehaviorProfileV0, reason: str, deadline_ns: int):
        result = None
        if self.recovery_driver is not None:
            self.recovery_driver.task_deadline_ns = deadline_ns
            result = self.recovery_driver.cancel(profile, reason)
            self.recovery_driver = None
        self._handle_recovery_control_unavailable()
        return result


def _xyz(point: Vec3V0) -> tuple[float, float, float]:
    return point.x, point.y, point.z


def _inside(position, goal: GoalState) -> bool:
    region = goal.region.as_tuple()
    return all(lo <= value <= hi for lo, value, hi in zip(region[:3], position, region[3:]))


def _route_remaining(route, position, *, extend_start: bool = False) -> float:
    lengths = [math.hypot(b.x - a.x, b.z - a.z) for a, b in zip(route.points, route.points[1:])]
    total, offset, closest = sum(lengths), 0., None
    for index, (a, b, length) in enumerate(zip(route.points, route.points[1:], lengths)):
        if length <= 1.0e-9:
            offset += length
            continue
        dx, dz = b.x - a.x, b.z - a.z
        ratio = ((position[0] - a.x) * dx + (position[2] - a.z) * dz) / (length * length)
        if not extend_start or index != 0:
            ratio = max(0., ratio)
        if index + 1 != len(lengths):
            ratio = min(1., ratio)
        distance = math.hypot(position[0] - a.x - dx * ratio, position[2] - a.z - dz * ratio)
        candidate = distance, -(offset + length * ratio)
        if closest is None or candidate < closest:
            closest = candidate
        offset += length
    return 0. if closest is None else total + closest[1]
