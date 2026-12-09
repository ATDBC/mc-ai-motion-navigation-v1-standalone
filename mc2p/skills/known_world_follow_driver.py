"""Follow a legally observed player (D170).

The skill owns only follow decisions: which player, what to do when it is out
of sight, and when the task ends.  Target belief is ``TargetTrack``, where to
stand is ``StandPolicy``, getting there (including waiting on unreachable
stands and knockback recovery) is ``Reach``, the camera is ``GazeArbiter`` and
the frame is ``EntityFrame``.  Navigation trouble is never a follow state: the
robot keeps following and looking at the player while Reach waits.
"""
from __future__ import annotations

from dataclasses import dataclass
from enum import StrEnum
import math

from mc2p.contracts.common import (
    ContractViolation, FieldStatusV0, require_identifier, require_nonnegative_int,
)
from mc2p.contracts.observation import Vec3V0
from mc2p.contracts.observation_v3 import ObservationSnapshotV3
from mc2p.motion_nav.runtime_adapter import world_session_from_observation
from mc2p.motion_nav.terrain_change_planner import entity_terrain_change_policy
from mc2p.motion_nav.world_model import WorldSessionId
from mc2p.runtime.player_runtime_v1 import RuntimeStateV1
from mc2p.skills.entity_frame import EntityFrame
from mc2p.skills.follow_search import (
    SEARCH_MAX_DISTANCE_BLOCKS, SEARCH_MAX_DURATION_NS, SEARCH_SWEEP_TICKS,
    SEARCH_VANTAGE_PAUSE_TICKS, SEARCH_VANTAGE_TIMEOUT_NS, SHORT_LOSS_HOLD_NS,
    SHORT_LOSS_IDLE_NS, FollowSearchPhase, SearchVantage, select_search_vantage,
)
from mc2p.skills.follow_types import FollowEntity, FollowNameplateEntity, FollowSelf, FollowView
from mc2p.skills.threat_facts import ThreatFacts
from mc2p.skills.gaze_arbiter import GazeArbiter, ScanPlan, sweep_plan
from mc2p.skills.local_perception import project_follow_view
from mc2p.skills.navigation_session_driver import RuntimeNavigationDriver
from mc2p.skills.reach import WAITING_STATUSES, Destination, Reach, ReachStatus
from mc2p.skills.stand_policy import STAND_KINDS, Body, DistanceSpec, StandPolicy, StandStatus
from mc2p.skills.target_track import TargetSample, TargetTrack


FOLLOW_STAND_DISTANCE_BLOCKS = 2.5
FOLLOW_STANDOFF_SOURCE = "trail"
FOLLOW_ARRIVAL_HALF_EXTENT_BLOCKS = .5
FOLLOW_RESUME_DISTANCE_BLOCKS = 3.5
FOLLOW_RETREAT_DISTANCE_BLOCKS = 1.5
FOLLOW_TARGET_STILL_DISPLACEMENT_BLOCKS = 1.0
FOLLOW_FALLBACK_ARRIVAL_HALF_EXTENT_BLOCKS = 1.0
FOLLOW_REVISION_DISTANCE_BLOCKS = .5
FOLLOW_MAX_REVISION_INTERVAL_NS = 250_000_000
# Leave room for the last movement sample and navigation's braking input.
_SEARCH_STOP_RESERVE_BLOCKS = 1.0
_PLAYER_HEIGHT_BLOCKS = 1.8
_SETTLED_SPEED_BLOCKS_PER_TICK = .005
_HOLD_REFRESH_BLOCKS = .5
_LEVEL_CHANGE_BLOCKS = .6


class KnownWorldFollowState(StrEnum):
    READY = "ready"
    FOLLOWING = "following"
    NEEDS_TARGET_OBSERVATION = "needs_target_observation"
    SEARCHING = "searching"
    TARGET_LOST_WAITING = "target_lost_waiting"
    STOPPING = "stopping"
    ENDED = "ended"


class KnownWorldFollowStatus(StrEnum):
    STARTED = "started"
    FOLLOWING = "following"
    HOLDING_POSITION = "holding_position"
    WAITING_FOR_ROUTE = "waiting_for_route"
    DUPLICATE_OBSERVATION = "duplicate_observation"
    STALE_OBSERVATION = "stale_observation"
    OBSERVATION_REWRITTEN = "observation_rewritten"
    OBSERVATION_UNAVAILABLE = "observation_unavailable"
    NEEDS_TARGET_OBSERVATION = "needs_target_observation"
    SEARCHING_LAST_SEEN = "searching_last_seen"
    SEARCHING_VANTAGE = "searching_vantage"
    TARGET_LOST_WAITING = "target_lost_waiting"
    TARGET_INVALID = "target_invalid"
    TARGET_DEAD = "target_dead"
    SESSION_CHANGED = "session_changed"
    CANCELLED = "cancelled"
    CANCEL_PENDING = "cancel_pending"
    NOT_ACTIVE = "not_active"


@dataclass(frozen=True, slots=True)
class KnownWorldFollowResult:
    status: KnownWorldFollowStatus
    state: KnownWorldFollowState
    revision: int
    observation_sequence_id: int | None
    submitted_target_position: Vec3V0 | None
    pending_end_status: KnownWorldFollowStatus | None = None


class KnownWorldFollowDriver:
    """Own follow identity, observation validation, loss handling and task lifecycle."""

    def __init__(self, navigation: RuntimeNavigationDriver, *, task_id: str,
                 goal_id: str, target_track_id: str | None, target_entity_type: str,
                 target_display_name: str | None = None,
                 stand_distance_blocks: float = FOLLOW_STAND_DISTANCE_BLOCKS,
                 arrival_half_extent_blocks: float = FOLLOW_ARRIVAL_HALF_EXTENT_BLOCKS,
                 resume_distance_blocks: float = FOLLOW_RESUME_DISTANCE_BLOCKS,
                 retreat_distance_blocks: float = FOLLOW_RETREAT_DISTANCE_BLOCKS,
                 target_still_displacement_blocks: float = FOLLOW_TARGET_STILL_DISPLACEMENT_BLOCKS,
                 fallback_arrival_half_extent_blocks: float = FOLLOW_FALLBACK_ARRIVAL_HALF_EXTENT_BLOCKS,
                 revision_distance_blocks: float = FOLLOW_REVISION_DISTANCE_BLOCKS,
                 max_revision_interval_ns: int = FOLLOW_MAX_REVISION_INTERVAL_NS,
                 standoff_source: str = FOLLOW_STANDOFF_SOURCE,
                 track_moving_target: bool = True,
                 target_gaze_enabled: bool = True,
                 lost_target_search_enabled: bool = True,
                 terrain_change: str = "place",
                 profiles=None, search_worker=None) -> None:
        if not isinstance(navigation, RuntimeNavigationDriver):
            raise ContractViolation("known-world follow requires RuntimeNavigationDriver")
        if standoff_source not in ("line", "trail"):
            raise ContractViolation("follow standoff source must be line or trail")
        for name, value in (("moving-target tracking", track_moving_target),
                            ("target gaze enabled", target_gaze_enabled),
                            ("lost target search enabled", lost_target_search_enabled)):
            if type(value) is not bool:
                raise ContractViolation(f"follow {name} must be bool")
        terrain_change_policy = entity_terrain_change_policy(terrain_change)
        require_identifier(task_id, "follow task id")
        require_identifier(goal_id, "follow goal id")
        if target_track_id is not None or target_entity_type != "minecraft:player":
            require_identifier(target_track_id, "follow target track id")
        if target_display_name is not None and (
                type(target_display_name) is not str or not target_display_name):
            raise ContractViolation("follow target display name must be a non-empty string")
        self.terrain_change = terrain_change
        self._threat_facts = ThreatFacts()
        self.reach = Reach(navigation, task_id=task_id, goal_id=goal_id, profiles=profiles,
                           search_worker=search_worker, revision_distance_blocks=revision_distance_blocks,
                           max_revision_interval_ns=max_revision_interval_ns,
                           terrain_change_policy=terrain_change_policy,
                           threat_facts=self._threat_facts, yield_target_to_sound=True)
        self.gaze = GazeArbiter("follow-gaze")
        self.frame = EntityFrame(self.reach, self.gaze)
        self.track = TargetTrack(still_displacement_blocks=target_still_displacement_blocks)
        self.stand = StandPolicy(DistanceSpec(
            stand_distance_blocks=stand_distance_blocks,
            arrival_half_extent_blocks=arrival_half_extent_blocks,
            fallback_arrival_half_extent_blocks=fallback_arrival_half_extent_blocks,
            resume_distance_blocks=resume_distance_blocks,
            retreat_distance_blocks=retreat_distance_blocks,
            target_still_displacement_blocks=target_still_displacement_blocks,
            standoff_source=standoff_source, track_moving_target=track_moving_target,
        ))
        self.task_id = task_id
        self.goal_id = goal_id
        self._requested_target_track_id = target_track_id
        self.target_track_id = target_track_id
        self.target_entity_type = target_entity_type
        self.target_display_name = target_display_name
        self.stand_distance_blocks = stand_distance_blocks
        self.arrival_half_extent_blocks = arrival_half_extent_blocks
        self.resume_distance_blocks = resume_distance_blocks
        self.retreat_distance_blocks = retreat_distance_blocks
        self.target_still_displacement_blocks = target_still_displacement_blocks
        self.fallback_arrival_half_extent_blocks = fallback_arrival_half_extent_blocks
        self.revision_distance_blocks = revision_distance_blocks
        self.max_revision_interval_ns = max_revision_interval_ns
        self.standoff_source = standoff_source
        self.track_moving_target = track_moving_target
        self._target_gaze_enabled = target_gaze_enabled
        self._lost_target_search_enabled = lost_target_search_enabled
        self.last_target_source: str | None = None
        self.nameplate_update_count = 0
        self._state = KnownWorldFollowState.READY
        self._last_status: KnownWorldFollowStatus | None = None
        self._world_session: WorldSessionId | None = None
        self._controller_clock_id: str | None = None
        self._last_observation: ObservationSnapshotV3 | None = None
        self._last_now_ns: int | None = None
        self._pending_end_status: KnownWorldFollowStatus | None = None
        self._acquire_scan: ScanPlan | None = None
        self._last_ground_y: float | None = None
        self._reacquired_count = 0
        self._wait_scan_done = False
        self._wait_scan_completed_count = 0
        self._clear_loss()

    # ------------------------------------------------------------------ views
    @property
    def state(self) -> KnownWorldFollowState:
        return self._state

    @property
    def navigation(self) -> RuntimeNavigationDriver:
        return self.reach.navigation

    @property
    def revision(self) -> int:
        return self.reach.revision

    @property
    def blocked_reason(self) -> str | None:
        return self.reach.wait_reason if self.reach.status in WAITING_STATUSES else None

    @property
    def search_phase(self) -> FollowSearchPhase | None:
        return self._search_phase

    @property
    def last_seen_target_position(self) -> Vec3V0 | None:
        return self.track.estimate.last_seen_position

    @property
    def target_is_still(self) -> bool:
        return self.track.still

    @property
    def target_ground_y_fallbacks(self) -> int:
        return self.track.estimate.ground_fallbacks

    @property
    def standoff_source_counts(self):
        return dict(self.stand.source_counts)

    @property
    def last_standoff_source(self) -> str | None:
        return self.stand.last_source

    @property
    def last_submitted_stand_position(self) -> Vec3V0 | None:
        submitted = self.reach.submitted
        if submitted is None or submitted.kind not in STAND_KINDS:
            return None
        region = submitted.goal.region
        return Vec3V0((region.min_x + region.max_x) / 2, (region.min_y + region.max_y) / 2,
                      (region.min_z + region.max_z) / 2)

    @property
    def motion_static_fallback_reason(self) -> str | None:
        return self.stand.motion_static_fallback_reason

    @property
    def motion_revision_counts(self):
        return dict(self.reach.motion_revision_counts)

    @property
    def goal_revisions(self) -> tuple:
        return tuple(self.reach.destination_log)

    @property
    def external_motion_events(self) -> int:
        return self.reach.external_motion_events

    @property
    def continuous_recoveries_completed(self) -> int:
        return self.reach.continuous_recoveries_completed

    @property
    def external_recoveries_completed(self) -> int:
        return self.reach.external_recoveries_completed

    @property
    def gaze_yield_count(self) -> int:
        return self.gaze.yields

    @property
    def search_elapsed_ns(self) -> int:
        return self._search_elapsed_ns

    @property
    def search_distance_blocks(self) -> float:
        return self._search_distance_blocks

    @property
    def search_vantages_visited(self) -> int:
        return len(self._visited_cells)

    @property
    def reacquired_count(self) -> int:
        return self._reacquired_count

    @property
    def wait_scan_completed_count(self) -> int:
        return self._wait_scan_completed_count

    def diagnostics(self) -> dict:
        reach = self.reach
        report = reach.report
        goal = reach.active_goal
        return {
            "state": self._state.value,
            "status": None if self._last_status is None else self._last_status.value,
            "search_phase": self._search_phase,
            "blocked": reach.status in WAITING_STATUSES,
            "blocked_reason": self.blocked_reason,
            "revision": reach.revision,
            "mode": reach.mode,
            "reach": reach.status.value,
            "nav_state": report.state.value,
            "nav_reason": report.reason,
            "goal": None if goal is None else [round(v, 3) for v in goal.region.as_tuple()],
            "destination": None if reach.destination is None else reach.destination.kind,
            "target_source": self.last_target_source,
            "target_ground": self.track.estimate.ground_status.value,
            "gaze": None if self.gaze.last_kind is None else self.gaze.last_kind.name.lower(),
        }

    def _result(self, status: KnownWorldFollowStatus,
                observation: ObservationSnapshotV3 | None = None) -> KnownWorldFollowResult:
        self._last_status = status
        submitted = self.reach.submitted
        return KnownWorldFollowResult(
            status, self._state, self.reach.revision,
            None if observation is None else observation.sequence_id,
            None if submitted is None else submitted.anchor, self._pending_end_status)

    def _observation(self) -> ObservationSnapshotV3:
        observation = self.reach.runtime.observation
        if type(observation) is not ObservationSnapshotV3:
            raise ContractViolation("known-world follow requires current Observation V3")
        return observation

    # ------------------------------------------------------------ target choice
    def _nearest_player(self, entities, own: FollowSelf):
        return min(
            (entity for entity in entities if entity.entity_type == "minecraft:player"
             and (self.target_display_name is None or entity.display_name == self.target_display_name)),
            key=lambda entity: (math.dist(
                (entity.position.x, entity.position.y, entity.position.z),
                (own.position.x, own.position.y, own.position.z)), entity.track_id),
            default=None)

    def _target(self, view: FollowView, observation: ObservationSnapshotV3,
                ) -> tuple[KnownWorldFollowStatus | None, FollowEntity | FollowNameplateEntity | None]:
        tracked_group = observation.tracked_entity
        tracked = tracked_group.value
        target = next((entity for entity in view.entities if entity.track_id == self.target_track_id), None)
        if self.target_track_id is None:
            target = self._nearest_player(view.entities, view.own)
        if target is not None and target.entity_type != self.target_entity_type:
            return KnownWorldFollowStatus.TARGET_INVALID, None
        if (tracked_group.status is FieldStatusV0.VALID and tracked is not None
                and tracked.track_id == self.target_track_id):
            if tracked.entity_type != self.target_entity_type:
                return KnownWorldFollowStatus.TARGET_INVALID, None
            if tracked.is_dead:
                return KnownWorldFollowStatus.TARGET_DEAD, None
            if target is not None and tracked.is_loaded:
                return None, target
        if target is not None:
            # Selection by name or distance can bind a different track than requested.
            # Terrain interactions use interaction_v1 without entity_track_id.
            if (self._requested_target_track_id is None
                    or target.track_id != self._requested_target_track_id
                    or self.reach.interaction_active):
                return None, target
            return KnownWorldFollowStatus.NEEDS_TARGET_OBSERVATION, target
        if self.target_entity_type == "minecraft:player":
            plate = next((entity for entity in view.nameplate_entities
                          if entity.track_id == self.target_track_id), None)
            if plate is None and (self.target_track_id is None or self.target_display_name is not None):
                plate = self._nearest_player(view.nameplate_entities, view.own)
            if plate is not None:
                return None, plate
        return KnownWorldFollowStatus.NEEDS_TARGET_OBSERVATION, None

    def _sample(self, target, observation: ObservationSnapshotV3) -> TargetSample:
        self.target_track_id = target.track_id
        if isinstance(target, FollowNameplateEntity):
            self.last_target_source = "nameplate"
            self.nameplate_update_count += 1
            on_ground, height = None, _PLAYER_HEIGHT_BLOCKS
        else:
            self.last_target_source = "direct_vision"
            tracked = observation.tracked_entity.value
            on_ground = (tracked.is_on_ground if tracked is not None and tracked.track_id == target.track_id
                         else target.on_ground)
            height = target.size.y
        own = observation.self_state.value
        return TargetSample(target.position, self.last_target_source, observation.sequence_id,
                            own.movement_tick_id, on_ground, height)

    # ------------------------------------------------------------- lifecycle
    def start(self, now_ns: int) -> KnownWorldFollowResult:
        require_nonnegative_int(now_ns, "known-world follow start time")
        if self._world_session is not None or self._state is KnownWorldFollowState.ENDED:
            return self._result(KnownWorldFollowStatus.NOT_ACTIVE)
        observation = self._observation()
        self._world_session = world_session_from_observation(observation)
        self._controller_clock_id = observation.controller_clock_id
        self._last_observation = None
        self._last_now_ns = now_ns
        self._state = KnownWorldFollowState.NEEDS_TARGET_OBSERVATION
        result = self.update(now_ns)
        if result.status in (KnownWorldFollowStatus.FOLLOWING, KnownWorldFollowStatus.HOLDING_POSITION,
                             KnownWorldFollowStatus.WAITING_FOR_ROUTE):
            return self._result(KnownWorldFollowStatus.STARTED, observation)
        return result

    def update(self, now_ns: int) -> KnownWorldFollowResult:
        require_nonnegative_int(now_ns, "known-world follow update time")
        if self._state is KnownWorldFollowState.STOPPING:
            return self._finish_stopping()
        if self._world_session is None or self._state is KnownWorldFollowState.ENDED:
            return self._result(KnownWorldFollowStatus.NOT_ACTIVE)
        if self.reach.runtime.state is not RuntimeStateV1.READY:
            return self._end(KnownWorldFollowStatus.SESSION_CHANGED,
                             "known_world_follow_control_unavailable")
        observation = self._observation()
        if now_ns < self._last_now_ns:
            return self._end(KnownWorldFollowStatus.SESSION_CHANGED, "known_world_follow_clock_changed")
        self._last_now_ns = now_ns
        if (world_session_from_observation(observation) != self._world_session
                or observation.controller_clock_id != self._controller_clock_id):
            return self._end(KnownWorldFollowStatus.SESSION_CHANGED, "known_world_follow_session_changed")
        previous = self._last_observation
        if previous is not None:
            if observation.sequence_id < previous.sequence_id:
                return self._result(KnownWorldFollowStatus.STALE_OBSERVATION, observation)
            if observation.sequence_id == previous.sequence_id:
                if observation != previous:
                    return self._end(KnownWorldFollowStatus.OBSERVATION_REWRITTEN,
                                     "known_world_follow_observation_rewritten")
                return self._result(KnownWorldFollowStatus.DUPLICATE_OBSERVATION, observation)
            if (observation.received_at_monotonic_ns < previous.received_at_monotonic_ns
                    or observation.request_started_at_monotonic_ns < previous.request_started_at_monotonic_ns
                    or observation.client_sample.started_at_monotonic_ns
                    < previous.client_sample.completed_at_monotonic_ns):
                return self._end(KnownWorldFollowStatus.SESSION_CHANGED,
                                 "known_world_follow_observation_clock_changed")
        self._last_observation = observation
        if now_ns >= observation.received_at_monotonic_ns:
            self._threat_facts.update(observation, now_ns=now_ns)
        self.gaze.clear_requests()
        view = project_follow_view(observation, now_ns, self._controller_clock_id)
        if not view.available:
            return self._result(KnownWorldFollowStatus.OBSERVATION_UNAVAILABLE, observation)
        status, target = self._target(view, observation)
        if status in (KnownWorldFollowStatus.TARGET_INVALID, KnownWorldFollowStatus.TARGET_DEAD):
            return self._end(status, "known_world_follow_target_invalid")
        world = self.reach.navigation.session.ingest(observation).world
        if status is None and target is not None:
            estimate = self.track.observe(self._sample(target, observation), world, now_ns)
            return self._follow(view.own, estimate, observation, now_ns)
        self.track.observe(None, world, now_ns)
        if self.track.estimate.last_seen_position is None:
            return self._acquire(view.own, observation)
        if not self._lost_target_search_enabled or view.entities_truncated:
            self._look_at_last_seen()
            self._state = KnownWorldFollowState.NEEDS_TARGET_OBSERVATION
            return self._result(KnownWorldFollowStatus.NEEDS_TARGET_OBSERVATION, observation)
        return self._update_loss(view.own, observation, now_ns)

    def _acquire(self, own: FollowSelf, observation) -> KnownWorldFollowResult:
        """No sighting yet: scan, including up at a nameplate on a floor overhead."""
        if self._acquire_scan is None or self._acquire_scan.done:
            yaw = own.yaw
            self._acquire_scan = ScanPlan(
                tuple(((yaw + 45. * step) % 360., -60.) for step in range(1, 9))
                + tuple(((yaw + 45. * step) % 360., 0.) for step in range(1, 9)), max_ticks=80)
        self.gaze.want_scan(self._acquire_scan)
        self._state = KnownWorldFollowState.NEEDS_TARGET_OBSERVATION
        return self._result(KnownWorldFollowStatus.NEEDS_TARGET_OBSERVATION, observation)

    def _follow(self, own: FollowSelf, estimate, observation, now_ns: int) -> KnownWorldFollowResult:
        if self._acquire_scan is not None or self._search_phase is not None:
            if self._search_phase not in (None, "short_loss"):
                self.stand.note_reacquired()
                self._reacquired_count += 1
            self._acquire_scan = None
            self.gaze.stop_scan()
            self._clear_loss()
        self._state = KnownWorldFollowState.FOLLOWING
        if (estimate.ground_y is not None and self._last_ground_y is not None
                and abs(estimate.ground_y - self._last_ground_y) > _LEVEL_CHANGE_BLOCKS):
            # The target stands on new ground: earlier unreachable verdicts no longer apply.
            self.reach.forget_unreachable()
        if estimate.ground_y is not None:
            self._last_ground_y = estimate.ground_y
        if self._target_gaze_enabled:
            self.gaze.want_target(estimate.position, estimate.height_blocks)
        reach = self.reach
        current = reach.destination
        decision = self.stand.decide(
            estimate, self.track, Body(own.position, own.yaw, own.on_ground), current,
            satisfied=reach.satisfied, direct=reach.mode == "direct",
            surface_status=reach.goal_surface_status, sight=reach.sight_clear,
            unreachable=reach.unreachable_keys, goal_surface=reach.goal_surface)
        if decision.destination is not None:
            reach.set_destination(decision.destination, now_ns)
        elif reach.status not in WAITING_STATUSES:
            self._hold(own.position, decision.reason, now_ns)
        status = (KnownWorldFollowStatus.WAITING_FOR_ROUTE if reach.status in WAITING_STATUSES
                  else KnownWorldFollowStatus.HOLDING_POSITION if decision.status in (
                      StandStatus.HOLD_POSITION, StandStatus.UNAVAILABLE)
                  else KnownWorldFollowStatus.FOLLOWING)
        return self._result(status, observation)

    def _hold(self, position: Vec3V0, reason: str, now_ns: int) -> None:
        current = self.reach.destination
        if (current is None or current.kind != "hold"
                or math.dist((position.x, position.y, position.z),
                             (current.anchor.x, current.anchor.y, current.anchor.z)) > _HOLD_REFRESH_BLOCKS):
            self.reach.set_destination(self.reach.hold_destination(position, reason), now_ns)
        else:
            self.reach.set_destination(current, now_ns)

    def _look_at_last_seen(self) -> None:
        estimate = self.track.estimate
        if self._target_gaze_enabled and estimate.last_seen_position is not None:
            self.gaze.want_target(estimate.last_seen_position, estimate.height_blocks)

    # ---------------------------------------------------------------- loss
    def _clear_loss(self) -> None:
        self._search_phase: FollowSearchPhase | None = None
        self._lost_since_ns: int | None = None
        self._search_started_at_ns: int | None = None
        self._search_elapsed_ns = 0
        self._search_distance_blocks = 0.
        self._last_search_position: Vec3V0 | None = None
        self._visited_cells: set[tuple[int, int, int]] = set()
        self._vantage: SearchVantage | None = None
        self._vantage_started_at_ns: int | None = None
        self._arrived_tick: int | None = None
        self._sweep: ScanPlan | None = None
        self._wait_scan_done = False

    def _last_seen_ground(self) -> Vec3V0:
        estimate = self.track.estimate
        position = estimate.last_seen_position
        y = position.y if estimate.last_seen_ground_y is None else estimate.last_seen_ground_y
        return Vec3V0(position.x, y, position.z)

    def _point_reached(self, own: FollowSelf, point: Vec3V0) -> bool:
        reach = self.reach
        if reach.status is ReachStatus.ARRIVED:
            return True
        return (own.on_ground and math.hypot(own.velocity.x, own.velocity.z) <= .02
                and abs(own.position.y - point.y) <= .6
                and math.hypot(own.position.x - point.x, own.position.z - point.z) <= 1.2)

    def _go(self, destination: Destination, now_ns: int) -> None:
        self.reach.set_destination(destination, now_ns)

    def _update_loss(self, own: FollowSelf, observation, now_ns: int) -> KnownWorldFollowResult:
        phase = self._search_phase
        if phase == "target_lost_waiting":
            return self._wait(own, observation, now_ns)
        if phase in (None, "short_loss"):
            # Short loss: keep the current destination and look where the target was.
            self._search_phase = "short_loss"
            if self._lost_since_ns is None:
                self._lost_since_ns = now_ns
            elapsed = now_ns - self._lost_since_ns
            self._look_at_last_seen()
            if (self.reach.interaction_active
                    or (elapsed < SHORT_LOSS_HOLD_NS
                        and not (self.reach.satisfied and elapsed >= SHORT_LOSS_IDLE_NS))):
                self._state = KnownWorldFollowState.NEEDS_TARGET_OBSERVATION
                return self._result(KnownWorldFollowStatus.NEEDS_TARGET_OBSERVATION, observation)
            self._search_started_at_ns = now_ns
            self._last_search_position = own.position
            self._search_phase = "going_to_last_seen"
            self._state = KnownWorldFollowState.SEARCHING
            self._arrived_tick = None
            point = self._last_seen_ground()
            if self.reach.goal_surface_status(self.reach.point_destination(
                    point, own.position, "search_last_seen").goal) == "unavailable":
                return self._next_vantage(own, observation, now_ns)
            self._go(self.reach.point_destination(point, own.position, "search_last_seen"), now_ns)
            return self._result(KnownWorldFollowStatus.SEARCHING_LAST_SEEN, observation)

        self._search_distance_blocks += math.dist(
            (own.position.x, own.position.y, own.position.z),
            (self._last_search_position.x, self._last_search_position.y, self._last_search_position.z))
        self._last_search_position = own.position
        self._search_elapsed_ns = now_ns - self._search_started_at_ns
        if (self._search_elapsed_ns >= SEARCH_MAX_DURATION_NS
                or self._search_distance_blocks >= SEARCH_MAX_DISTANCE_BLOCKS - _SEARCH_STOP_RESERVE_BLOCKS):
            return self._begin_wait(own, observation, now_ns)
        self._state = KnownWorldFollowState.SEARCHING
        tick = observation.self_state.value.movement_tick_id
        tick = observation.sequence_id if tick is None else tick
        stuck = self.reach.status in WAITING_STATUSES
        if phase == "going_to_last_seen":
            point = self._last_seen_ground()
            if self._arrived_tick is None:
                if stuck:
                    return self._next_vantage(own, observation, now_ns)
                if self._point_reached(own, point):
                    self._hold(own.position, "search_arrived", now_ns)
                    self._arrived_tick = tick
                    direction = self.track.estimate.last_seen_direction
                    yaw = own.yaw if direction is None else math.degrees(math.atan2(-direction[0], direction[1]))
                    self._sweep = ScanPlan(((yaw % 360., 0.), ((yaw + 55.) % 360., 0.),
                                            ((yaw - 55.) % 360., 0.)), max_ticks=3 * SEARCH_SWEEP_TICKS)
                else:
                    self._go(self.reach.point_destination(point, own.position, "search_last_seen"), now_ns)
                    self._look_at_last_seen()
            if self._arrived_tick is not None:
                if self._sweep.done:
                    return self._next_vantage(own, observation, now_ns)
                self.gaze.want_scan(self._sweep)
            return self._result(KnownWorldFollowStatus.SEARCHING_LAST_SEEN, observation)

        vantage = self._vantage
        if vantage is None:
            return self._next_vantage(own, observation, now_ns)
        if self._arrived_tick is None:
            if self._point_reached(own, vantage.position):
                self._hold(own.position, "search_arrived", now_ns)
                self._arrived_tick = tick
            elif stuck or now_ns - self._vantage_started_at_ns >= SEARCH_VANTAGE_TIMEOUT_NS:
                return self._next_vantage(own, observation, now_ns)
            else:
                self._go(self.reach.point_destination(vantage.position, own.position, "search_vantage"), now_ns)
        elif tick - self._arrived_tick >= SEARCH_VANTAGE_PAUSE_TICKS:
            return self._next_vantage(own, observation, now_ns)
        self.gaze.want_point(vantage.aim_position)
        return self._result(KnownWorldFollowStatus.SEARCHING_VANTAGE, observation)

    def _next_vantage(self, own: FollowSelf, observation, now_ns: int) -> KnownWorldFollowResult:
        world = self.reach.navigation.session.ingest(observation).world
        while True:
            vantage = select_search_vantage(world, own.position, self._last_seen_ground(),
                                            self.track.estimate.last_seen_direction, self._visited_cells)
            if vantage is None:
                return self._begin_wait(own, observation, now_ns)
            self._visited_cells.add(vantage.cell)
            destination = self.reach.point_destination(vantage.position, own.position, "search_vantage")
            if self.reach.goal_surface_status(destination.goal) != "unavailable":
                break
        self._search_phase = "searching_vantages"
        self._state = KnownWorldFollowState.SEARCHING
        self._vantage = vantage
        self._vantage_started_at_ns = now_ns
        self._arrived_tick = None
        self._go(destination, now_ns)
        self.gaze.want_point(vantage.aim_position)
        return self._result(KnownWorldFollowStatus.SEARCHING_VANTAGE, observation)

    def _begin_wait(self, own: FollowSelf, observation, now_ns: int) -> KnownWorldFollowResult:
        self._search_phase = "target_lost_waiting"
        self._sweep = None
        self._wait_scan_done = False
        self._hold(own.position, "target_lost_waiting", now_ns)
        return self._wait(own, observation, now_ns)

    def _wait(self, own: FollowSelf, observation, now_ns: int) -> KnownWorldFollowResult:
        """Stand still, sweep once, then face the last-seen direction with a level gaze."""
        self._state = KnownWorldFollowState.TARGET_LOST_WAITING
        if self.reach.status not in WAITING_STATUSES:
            self._hold(own.position, "target_lost_waiting", now_ns)
        settled = own.on_ground and math.hypot(own.velocity.x, own.velocity.z) <= _SETTLED_SPEED_BLOCKS_PER_TICK
        if not self._wait_scan_done and settled:
            if self._sweep is None:
                self._sweep = sweep_plan(own.yaw, pitch=0., step=45., turns=8, max_ticks=45)
            if self._sweep.done:
                self._wait_scan_done = True
                self._wait_scan_completed_count += 1
            else:
                self.gaze.want_scan(self._sweep)
        if self._wait_scan_done:
            direction = self.track.estimate.last_seen_direction
            self.gaze.want_idle(None if direction is None
                                else math.degrees(math.atan2(-direction[0], direction[1])))
        return self._result(KnownWorldFollowStatus.TARGET_LOST_WAITING, observation)

    # ------------------------------------------------------------------ frame
    def tick(self, profile, owner_deadline_ns):
        if self._state is KnownWorldFollowState.ENDED:
            return None
        result = self.frame.step(profile, owner_deadline_ns, target_revision=self.reach.revision)
        if self._state is KnownWorldFollowState.STOPPING and self.reach.status is ReachStatus.ENDED:
            self._finish_stopping()
        return result

    # ------------------------------------------------------------------- end
    def _end(self, status: KnownWorldFollowStatus, reason: str) -> KnownWorldFollowResult:
        observation = self.reach.runtime.observation
        reach = self.reach
        if reach.recovery_driver is not None:
            from mc2p.contracts.behavior import BehaviorProfileV0
            reach.cancel_external_recovery(BehaviorProfileV0(), reason, reach._now() + 500_000_000)
        self.gaze.release(reach.runtime)
        reach.end(reason)
        self._pending_end_status = status
        self._state = KnownWorldFollowState.STOPPING
        reach.try_finish_end()
        if reach.status is ReachStatus.ENDED:
            return self._finish_stopping()
        return self._result(KnownWorldFollowStatus.CANCEL_PENDING, observation)

    def _finish_stopping(self) -> KnownWorldFollowResult:
        reach = self.reach
        if reach.status is not ReachStatus.ENDED and not reach.try_finish_end():
            return self._result(KnownWorldFollowStatus.CANCEL_PENDING, reach.runtime.observation)
        self.gaze.release(reach.runtime)
        self._state = KnownWorldFollowState.ENDED
        status = self._pending_end_status or KnownWorldFollowStatus.CANCELLED
        self._pending_end_status = None
        return self._result(status, reach.runtime.observation)

    def close_resources_only(self) -> None:
        self.reach.close_resources_only()

    def cancel(self) -> KnownWorldFollowResult:
        if self._state is KnownWorldFollowState.ENDED:
            return self._result(KnownWorldFollowStatus.NOT_ACTIVE)
        if self._state is KnownWorldFollowState.STOPPING:
            return self._finish_stopping()
        if self.reach.runtime.state is not RuntimeStateV1.READY and self.reach.navigation.source is None:
            self._state = KnownWorldFollowState.ENDED
            return self._result(KnownWorldFollowStatus.CANCELLED)
        return self._end(KnownWorldFollowStatus.CANCELLED, "known_world_follow_cancelled")
