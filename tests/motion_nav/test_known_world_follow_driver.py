"""F1-B thin target manager over the formal Runtime navigation driver."""
from __future__ import annotations

import ast
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

from mc2p.contracts.action_v1 import MovementV1
from mc2p.contracts.behavior import BehaviorProfileV0
from mc2p.contracts.intent_source import ControlFrameProposalV1
from mc2p.contracts.observation import Vec3V0
from mc2p.contracts.observation_request_v3 import ObservationRequestV3
from mc2p.contracts.observation_v2 import ObservationGroupV2
from mc2p.contracts.observation_v3 import PlayerNameplateV3, TrackedEntityStateV3
from mc2p.contracts.reset import ResetRequestV0
from mc2p.motion_nav.goal_observation import ObservedGoalStatus
from mc2p.motion_nav.goal_reach_policy import GoalReachPolicy
from mc2p.motion_nav.goal_planning_policy import GoalPlanningPolicy
from mc2p.motion_nav.navigation_handoff import StopCause
from mc2p.motion_nav.navigation_session import (
    NavigationSession, NavigationSessionProfiles, NavigationSessionState, PendingPlanningRecovery,
)
from mc2p.motion_nav.retry_ledger import (
    RecoveryFinishEvidence, RecoveryFinishKind, RecoveryIdentity, RecoveryLimitStatus, RetryCause,
)
from mc2p.runtime.player_runtime_v1 import PlayerRuntimeV1, RuntimeStateV1
from mc2p.skills.gaze_arbiter import GazeKind
from mc2p.skills.known_world_follow_driver import (
    FOLLOW_ARRIVAL_HALF_EXTENT_BLOCKS,
    FOLLOW_MAX_REVISION_INTERVAL_NS,
    FOLLOW_REVISION_DISTANCE_BLOCKS,
    KnownWorldFollowDriver,
    KnownWorldFollowState,
    KnownWorldFollowStatus,
)
from mc2p.skills.follow_types import MOVEMENT_FRESHNESS_NS
from mc2p.skills.navigation_session_driver import RuntimeNavigationDriver, RuntimeNavigationDriverState
from mc2p.skills.reach import ReachStatus, WAITING_STATUSES
from mc2p.motion_nav.goal_motion import GoalMotionRefreshStatus
from tests.follow_fixtures import player_value
from tests.follow_v3_fixtures import follow_snapshot
from tests.navigation_session_fixtures import FakeNavigationSession
from tests.melee_backend_fixtures import MeleeBackend
from tests.sim.approach_follow_scenes import TRACK_ID, FollowingVisionBackend, FollowScene
from tests.sim.backend import Scene
from tests.sim.runner import CONFIG, InlineMotionWorker, InlinePlannerWorker, Scenario
from tests.test_player_runtime import _RecordingTrace, _task


TRACK = "player-target-1"
NOW = 100_000_000


def observation(
    sequence: int,
    relative=(4.0, 0.0, 0.0),
    *,
    received: int | None = None,
    episode: str = "episode-1",
    track_id: str = TRACK,
    entity_type: str = "minecraft:player",
    visible: bool = True,
    tracked: bool = True,
    tracked_track_id: str | None = None,
    movement_tick: int | None = None,
    position=(.5, 64., .5),
):
    entities = (
        [player_value(track_id, relative, entity_type=entity_type)]
        if visible else []
    )
    snapshot = follow_snapshot(
        sequence=sequence,
        received=NOW if received is None else received,
        position=position,
        entities=entities,
        episode=episode,
        self_changes={"movement_tick_id": sequence if movement_tick is None else movement_tick},
    )
    if not tracked:
        return snapshot
    return with_tracked_target(
        snapshot,
        track_id=track_id if tracked_track_id is None else tracked_track_id,
        entity_type=entity_type,
        relative=relative,
    )


def with_tracked_target(
    snapshot,
    *,
    dead: bool = False,
    entity_type="minecraft:player",
    track_id=TRACK,
    relative=(4.0, 0.0, 0.0),
):
    tracked = TrackedEntityStateV3(
        track_id, entity_type, Vec3V0(*relative), Vec3V0(0.0, 0.0, 0.0),
        0.0, 0.0, Vec3V0(.6, 1.8, .6), "standing", True, True, dead,
        0.0 if dead else 20.0, 20.0,
    )
    return replace(snapshot, tracked_entity=ObservationGroupV2.valid(
        snapshot.world_time_ticks.value,
        "client_registered_entity",
        tracked,
    ))


def report(
    *,
    terminal=False,
    satisfied=False,
    state=NavigationSessionState.EXECUTING,
    reason="tracking_fixed_route",
    planning_policy=GoalPlanningPolicy.PROVED_LOCAL_DIRECT_THEN_BACKGROUND,
    session_id="follow-spy-session",
):
    return SimpleNamespace(
        session_id=session_id,
        terminal=terminal,
        state=state,
        reason=reason,
        planning_policy=planning_policy,
        missing_cells=(),
        observed_goal_status=(
            ObservedGoalStatus.SATISFIED
            if satisfied else ObservedGoalStatus.NOT_SATISFIED
        ),
    )


def nameplate_observation(sequence, relative, *, received=NOW, position=(.5, 64., .5)):
    snapshot = observation(sequence, relative, received=received, visible=False, tracked=False,
                           position=position)
    plate = PlayerNameplateV3(TRACK, "minecraft:player", "Player", Vec3V0(*relative))
    return replace(snapshot, perception=replace(snapshot.perception, value=replace(
        snapshot.perception.value, visible_player_nameplates=(plate,),
    )))


class NavigationSpy(RuntimeNavigationDriver):
    """Public bridge surface only; there are no Session private fields to read."""

    def __init__(self, snapshot, *, satisfied=False):
        self.runtime = SimpleNamespace(
            observation=snapshot,
            state=RuntimeStateV1.READY,
            has_ordered_source=lambda _source: False,
            cancel_source=lambda _source_id: None,
            unregister_ordered_source=lambda _source: None,
        )
        self.session = SimpleNamespace(
            report=report(satisfied=satisfied),
            ingest=lambda _snapshot: SimpleNamespace(world=None),
        )
        self.source = None
        self._state = RuntimeNavigationDriverState.READY
        self._observation_request = None
        self._prepared_deadline_ns = None
        self.start_calls = []
        self.replace_calls = []
        self.release_calls = []
        self.replace_accepted = True
        self.release_accepted = True
        self._goal = self._goal_revision = None
        self.surface_statuses = []
        self.surface_queries = []

    def goal_motion_route_status(self):
        return None, None, False

    def update_goal_motion(self, motion):
        return GoalMotionRefreshStatus.APPLIED

    def goal_surface_status(self, goal):
        self.surface_queries.append(goal)
        return self.surface_statuses.pop(0) if self.surface_statuses else "available"

    def start(self, *args, **kwargs):
        self.start_calls.append((args, kwargs))
        self.source = object()
        self._state = RuntimeNavigationDriverState.RUNNING
        self._goal_revision, self._goal = args[1:3]

    def replace_goal(self, *args, **kwargs):
        self.replace_calls.append((args, kwargs))
        if self.replace_accepted:
            self._goal_revision, self._goal = args[1:3]
        return self.replace_accepted

    def release(self, reason):
        self.release_calls.append(reason)
        if self.release_accepted:
            self.source = None
            self._state = RuntimeNavigationDriverState.READY
        return self.release_accepted


class FollowBackend(MeleeBackend):
    def __init__(self, clock, *, distance=5.0):
        super().__init__(clock, distance=distance)
        self.track = TRACK
        self.yaw = 0.
        self.pitch = 0.
        self.apply_yaw = True

    def step(self, action, deadline, *, observation_request=None):
        if self.apply_yaw:
            self.yaw = (self.yaw + action.look.yaw_delta_degrees + 180.) % 360. - 180.
        self.pitch += action.look.pitch_delta_degrees
        return super().step(action, deadline, observation_request=observation_request)

    def observation(self):
        snapshot = super().observation()
        perception = snapshot.perception.value
        assert perception is not None
        visible = tuple(
            replace(entity, entity_type="minecraft:player")
            for entity in perception.visible_entities
        )
        snapshot = replace(
            snapshot,
            yaw_degrees=replace(snapshot.yaw_degrees, value=self.yaw),
            pitch_degrees=replace(snapshot.pitch_degrees, value=self.pitch),
            self_state=replace(snapshot.self_state, value=replace(
                snapshot.self_state.value, yaw_degrees=self.yaw, pitch_degrees=self.pitch,
            )),
            perception=replace(
                snapshot.perception,
                value=replace(perception, visible_entities=visible),
            ),
        )
        tracked = snapshot.tracked_entity.value
        if tracked is not None:
            snapshot = replace(
                snapshot,
                tracked_entity=replace(
                    snapshot.tracked_entity,
                    value=replace(tracked, entity_type="minecraft:player"),
                ),
            )
        return snapshot


class KnownWorldFollowComponentTests(unittest.TestCase):
    def driver(self, snapshot=None, *, satisfied=False, **kwargs):
        navigation = NavigationSpy(
            observation(1) if snapshot is None else snapshot,
            satisfied=satisfied,
        )
        driver = KnownWorldFollowDriver(
            navigation,
            task_id="follow-task-1",
            goal_id="follow-goal-1",
            target_track_id=TRACK,
            target_entity_type="minecraft:player",
            **kwargs,
        )
        return navigation, driver

    def test_trail_selects_corner_and_counts_only_submissions(self):
        navigation, driver = self.driver(observation(1, (0., 0., 4.)),
                                         standoff_source="trail",
                                         track_moving_target=False)
        driver.start(NOW)
        self.assertEqual(driver.standoff_source_counts, {"line": 1})
        positions = [(0., 0., 4. + step * .5) for step in range(1, 7)]
        positions += [(step * .5, 0., 7.) for step in range(1, 5)]
        for sequence, relative in enumerate(positions, 2):
            navigation.runtime.observation = observation(sequence, relative,
                                                        received=NOW + sequence * 50_000_000)
            driver.update(NOW + sequence * 50_000_000)
        self.assertEqual(driver.last_standoff_source, "trail")
        self.assertEqual(driver.last_submitted_stand_position, Vec3V0(.5, 64., 7.))
        self.assertGreaterEqual(driver.standoff_source_counts.get("trail", 0), 1)
        counts = dict(driver.standoff_source_counts)
        navigation.runtime.observation = observation(12, positions[-1], received=NOW + 600_000_000)
        driver.update(NOW + 600_000_000)
        self.assertEqual(driver.standoff_source_counts, counts)
        copy = driver.standoff_source_counts
        copy["trail"] = 999
        self.assertEqual(driver.standoff_source_counts, counts)

    def test_unavailable_trail_uses_line_and_expanded_line(self):
        navigation, driver = self.driver(observation(1, (0., 0., 4.)),
                                         standoff_source="trail")
        driver.start(NOW)
        for sequence in range(2, 8):
            navigation.runtime.observation = observation(sequence, (0., 0., 4. + (sequence - 1) * .5),
                                                        received=NOW + sequence * 50_000_000)
            driver.update(NOW + sequence * 50_000_000)
        # current_ok ("available"), trail ("unavailable"), line ("unavailable"),
        # expanded ("available"), and 8 ring candidates ("unavailable") -> falls back to expanded.
        navigation.surface_statuses = [
            "available", "unavailable", "unavailable", "available",
            *("unavailable",) * 8,
        ]
        navigation.runtime.observation = observation(8, (0., 0., 7.5), received=NOW + 400_000_000)
        driver.update(NOW + 400_000_000)
        self.assertEqual(driver.last_standoff_source, "line_expanded")
        self.assertEqual(driver.standoff_source_counts["line_expanded"], 1)

    def test_start_binds_only_the_declared_visible_player(self):
        snapshot = with_tracked_target(follow_snapshot(
            sequence=1,
            received=NOW,
            position=(.5, 64.0, .5),
            entities=[
                player_value(TRACK, (4.0, 0.0, 0.0)),
                player_value("player-other", (6.0, 0.0, 0.0)),
            ],
            episode="episode-1",
        ))
        navigation, driver = self.driver(snapshot)

        result = driver.start(NOW)

        self.assertEqual(result.status, KnownWorldFollowStatus.STARTED)
        self.assertEqual(result.state, KnownWorldFollowState.FOLLOWING)
        self.assertEqual((driver.task_id, driver.goal_id, driver.target_track_id),
                         ("follow-task-1", "follow-goal-1", TRACK))
        self.assertEqual(driver.revision, 1)
        self.assertEqual(len(navigation.start_calls), 1)
        args, options = navigation.start_calls[0]
        self.assertEqual(args[:2], ("follow-goal-1", 1))
        self.assertEqual(options["task_id"], "follow-task-1")
        self.assertIs(options["reach_policy"], GoalReachPolicy.KEEP_ACTIVE_ON_REACH)
        self.assertIs(
            options["planning_policy"],
            GoalPlanningPolicy.PROVED_LOCAL_DIRECT_THEN_BACKGROUND,
        )
        goal = args[2]
        half_extent = FOLLOW_ARRIVAL_HALF_EXTENT_BLOCKS
        self.assertEqual(
            goal.region.as_tuple(),
            (2.0 - half_extent, 63.9, .5 - half_extent,
             2.0 + half_extent, 64.1, .5 + half_extent),
        )

    def test_revision_is_throttled_by_distance_and_time(self):
        navigation, driver = self.driver(revision_distance_blocks=1.0)
        driver.start(NOW)

        navigation.runtime.observation = observation(
            2, (4.6, 0.0, 0.0), received=NOW + 50_000_000,
        )
        throttled = driver.update(NOW + 50_000_000)
        duplicate = driver.update(NOW + 60_000_000)
        navigation.runtime.observation = observation(
            3,
            (5.2, 0.0, 0.0),
            received=NOW + 100_000_000,
        )
        distance_revision = driver.update(NOW + 100_000_000)
        navigation.runtime.observation = observation(
            4,
            (5.8, 0.0, 0.0),
            received=NOW + FOLLOW_MAX_REVISION_INTERVAL_NS + 100_000_000,
        )
        interval_revision = driver.update(
            NOW + FOLLOW_MAX_REVISION_INTERVAL_NS + 100_000_000,
        )

        self.assertEqual(throttled.status, KnownWorldFollowStatus.FOLLOWING)
        self.assertEqual(throttled.revision, 1)
        self.assertEqual(duplicate.status,
                         KnownWorldFollowStatus.DUPLICATE_OBSERVATION)
        self.assertEqual(distance_revision.status, KnownWorldFollowStatus.FOLLOWING)
        self.assertEqual(distance_revision.revision, 2)
        self.assertEqual(interval_revision.status, KnownWorldFollowStatus.FOLLOWING)
        self.assertEqual(interval_revision.revision, 3)
        self.assertEqual(driver.revision, 3)
        self.assertEqual(len(navigation.replace_calls), 2)

    def test_standoff_follows_horizontal_line_with_small_arrival_region(self):
        navigation, driver = self.driver(observation(1, (3., 0., 4.)))
        driver.start(NOW)
        region = navigation.start_calls[0][0][2].region
        self.assertAlmostEqual((region.min_x + region.max_x) / 2, 2.)
        self.assertAlmostEqual((region.min_z + region.max_z) / 2, 2.5)
        self.assertEqual(region.max_x - region.min_x, 1.)
        self.assertEqual(region.max_z - region.min_z, 1.)

    def test_still_target_requires_a_full_deduplicated_movement_tick_window(self):
        navigation, driver = self.driver(observation(1, (3.2, 0., 0.)), satisfied=True)
        driver.start(NOW)
        for sequence in range(2, 22):
            now = NOW + sequence * 50_000_000
            navigation.runtime.observation = observation(
                sequence, (3.2, 0., 0.), received=now, movement_tick=1,
            )
            driver.update(now)
        self.assertFalse(driver.target_is_still)
        for movement_tick in range(2, 41):
            sequence = 21 + movement_tick
            now = NOW + sequence * 50_000_000
            navigation.runtime.observation = observation(
                sequence, (3.2, 0., 0.), received=now, movement_tick=movement_tick,
            )
            driver.update(now)
        self.assertTrue(driver.target_is_still)
        now += 50_000_000
        navigation.runtime.observation = observation(62, (3.3, 0., 0.), received=now,
                                                     movement_tick=41)
        before_rev = driver.revision
        self.assertEqual(driver.update(now).status, KnownWorldFollowStatus.FOLLOWING)
        self.assertEqual(driver.revision, before_rev)
        self.assertTrue(driver.target_is_still)

    def test_sparse_ticks_never_fill_the_two_second_still_window(self):
        navigation, driver = self.driver()
        driver.start(NOW)
        for sequence in range(2, 25):
            now = NOW + sequence * 50_000_000
            navigation.runtime.observation = observation(
                sequence, received=now, movement_tick=sequence * 2,
            )
            driver.update(now)
        self.assertFalse(driver.target_is_still)

    def test_moving_target_uses_stand_distance_after_repeated_satisfaction(self):
        navigation, driver = self.driver(observation(1, (3., 0., 0.)), satisfied=True)
        driver.start(NOW)
        for sequence in range(2, 21):
            now = NOW + sequence * 50_000_000
            navigation.runtime.observation = observation(
                sequence, (3. + .1 * sequence, 0., 0.), received=now,
            )
            driver.update(now)
        self.assertFalse(driver.target_is_still)
        self.assertGreater(len(navigation.replace_calls), 0)

    def test_unavailable_small_stand_uses_the_larger_region(self):
        navigation, driver = self.driver()
        # line unavailable, expanded available, all 8 ring candidates unavailable -> falls back to expanded.
        navigation.surface_statuses = ["unavailable", "available", *("unavailable",) * 8]
        result = driver.start(NOW)
        self.assertEqual(result.status, KnownWorldFollowStatus.STARTED)
        small, larger = navigation.surface_queries[:2]
        self.assertEqual(small.region.max_x - small.region.min_x, 1.)
        self.assertEqual(larger.region.max_x - larger.region.min_x, 2.)
        self.assertEqual((small.region.min_x + small.region.max_x) / 2,
                         (larger.region.min_x + larger.region.max_x) / 2)
        self.assertEqual(navigation.start_calls[0][0][2], larger)

    def test_missing_information_keeps_the_small_region(self):
        navigation, driver = self.driver()
        navigation.surface_statuses = ["needs_information", "needs_information"]
        self.assertEqual(driver.start(NOW).status, KnownWorldFollowStatus.STARTED)
        self.assertEqual(len(navigation.surface_queries), 2)
        self.assertEqual(navigation.start_calls[0][0][2], navigation.surface_queries[0])

    def test_unavailable_stand_keeps_follow_active_and_can_start_later(self):
        for distance, statuses in (
            (.6, ["unavailable"] * 11),
            (2.5, ["unavailable", "unavailable"]),
        ):
            with self.subTest(distance=distance):
                navigation, driver = self.driver(observation(1, (distance, 0., 0.)))
                navigation.surface_statuses = list(statuses)
                result = driver.start(NOW)
                self.assertEqual(result.status, KnownWorldFollowStatus.STARTED)
                self.assertEqual(driver.state, KnownWorldFollowState.FOLLOWING)
                self.assertEqual(driver.reach.submitted.kind, "hold")
                self.assertEqual(driver.revision, 1)
                navigation.runtime.observation = observation(2, received=NOW + 50_000_000)
                result = driver.update(NOW + 50_000_000)
                self.assertEqual(result.status, KnownWorldFollowStatus.FOLLOWING)
                self.assertEqual(driver.reach.submitted.kind, "stand_line")
                self.assertEqual(driver.revision, 2)

    def test_unavailable_update_preserves_the_existing_navigation_goal(self):
        navigation, driver = self.driver()
        driver.start(NOW)
        # current_ok ("available"), then target moved to 2.5 (dist 1.5 >= 0.5) -> line/expanded unavailable -> hold_position.
        navigation.surface_statuses = ["available", "unavailable", "unavailable"]
        navigation.runtime.observation = observation(2, (2.5, 0., 0.), received=NOW + 50_000_000)
        result = driver.update(NOW + 50_000_000)
        self.assertEqual(result.status, KnownWorldFollowStatus.HOLDING_POSITION)
        self.assertEqual(result.state, KnownWorldFollowState.FOLLOWING)
        self.assertEqual(driver.reach.submitted.kind, "hold")
        self.assertFalse(navigation.release_calls)

    def test_coincident_target_starts_behind_current_yaw(self):
        for yaw, expected in ((0., (.5, -2.)), (90., (3., .5))):
            with self.subTest(yaw=yaw):
                snapshot = observation(1, (0., 0., 0.))
                snapshot = replace(
                    snapshot, yaw_degrees=replace(snapshot.yaw_degrees, value=yaw),
                    self_state=replace(
                        snapshot.self_state,
                        value=replace(snapshot.self_state.value, yaw_degrees=yaw),
                    ),
                )
                navigation, driver = self.driver(snapshot)
                driver.start(NOW)
                region = navigation.start_calls[0][0][2].region
                self.assertAlmostEqual((region.min_x + region.max_x) / 2, expected[0])
                self.assertAlmostEqual((region.min_z + region.max_z) / 2, expected[1])

    def test_near_coincident_target_reuses_last_valid_direction(self):
        navigation, driver = self.driver()
        driver.start(NOW)
        navigation.runtime.observation = observation(
            2, (0., 0., 1.e-7), received=NOW + 50_000_000,
        )
        result = driver.update(NOW + 50_000_000)
        self.assertEqual(result.status, KnownWorldFollowStatus.FOLLOWING)
        self.assertEqual(result.revision, 2)
        region = navigation.replace_calls[0][0][2].region
        self.assertAlmostEqual((region.min_x + region.max_x) / 2, -2.)
        self.assertAlmostEqual((region.min_z + region.max_z) / 2, .5000001)

    def test_airborne_target_keeps_ground_anchor_without_revision(self):
        navigation, driver = self.driver()
        started = driver.start(NOW)
        for sequence, height in ((2, .8), (3, 1.2), (4, .4)):
            now = NOW + sequence * FOLLOW_MAX_REVISION_INTERVAL_NS
            snapshot = observation(sequence, (4., height, 0.), received=now)
            navigation.runtime.observation = replace(snapshot, tracked_entity=replace(
                snapshot.tracked_entity,
                value=replace(snapshot.tracked_entity.value, is_on_ground=False),
            ))
            result = driver.update(now)
            self.assertEqual(result.status, KnownWorldFollowStatus.FOLLOWING)
            self.assertEqual(result.revision, 1)
            self.assertEqual(result.submitted_target_position, started.submitted_target_position)
        self.assertEqual(driver.target_ground_y_fallbacks, 0)
        self.assertFalse(navigation.replace_calls)

    def test_diagonal_jump_down_keeps_destination_until_player_lands(self):
        own_position = (.5, 0., .5)
        navigation, driver = self.driver(observation(1, (4., 4., 0.), position=own_position))
        self.assertIs(driver.start(NOW).status, KnownWorldFollowStatus.STARTED)
        self.assertEqual(driver.gaze._target[0], Vec3V0(4.5, 4., .5))
        airborne = (6., 3., 2.)
        midway = (7., 2., 3.)
        landed = (8., 0., 4.)
        for sequence, relative in enumerate((airborne, midway, landed), 2):
            now = NOW + sequence * FOLLOW_MAX_REVISION_INTERVAL_NS
            if relative == midway:
                snapshot = nameplate_observation(sequence, relative, received=now, position=own_position)
            else:
                snapshot = observation(sequence, relative, received=now, position=own_position)
                tracked = snapshot.tracked_entity
                snapshot = replace(snapshot, tracked_entity=replace(tracked, value=replace(
                    tracked.value, is_on_ground=relative == landed,
                )))
            navigation.runtime.observation = snapshot
            result = driver.update(now)
            self.assertEqual(driver.gaze._target[0], Vec3V0(.5 + relative[0], relative[1], .5 + relative[2]))
            if relative != landed:
                # D170 + Amend 1 §3: airborne horizontal move >= 0.5 revises X/Z while
                # staying projected onto the upper floor (y=4.0 -> min_y=3.9).
                self.assertAlmostEqual(navigation.goal.region.min_y, 3.9)
        self.assertIs(result.status, KnownWorldFollowStatus.FOLLOWING)
        self.assertAlmostEqual(navigation.goal.region.min_y, -.1)
        self.assertEqual(driver.goal_revisions[-1]["reason"], "target_changed_level")

    def test_repeated_nameplate_on_confirmed_new_floor_releases_airborne_hold(self):
        navigation, driver = self.driver(observation(1, (4., 4., 0.)))
        driver.start(NOW)
        now = NOW + 50_000_000
        snapshot = observation(2, (6., 2., 2.), received=now)
        tracked = snapshot.tracked_entity
        navigation.runtime.observation = replace(snapshot, tracked_entity=replace(
            tracked, value=replace(tracked.value, is_on_ground=False),
        ))
        res_air = driver.update(now)
        self.assertIs(res_air.status, KnownWorldFollowStatus.FOLLOWING)
        # D170 + Amend 1 §3: stays projected on upper floor y=68.0 (min_y=67.9) while airborne.
        self.assertAlmostEqual(navigation.goal.region.min_y, 67.9)
        for sequence in (3, 4):
            now += 50_000_000
            navigation.runtime.observation = nameplate_observation(sequence, (7., 0., 3.), received=now)
            result = driver.update(now)
            if sequence == 3:
                self.assertAlmostEqual(navigation.goal.region.min_y, 67.9)
        self.assertIs(result.status, KnownWorldFollowStatus.FOLLOWING)
        self.assertAlmostEqual(navigation.goal.region.min_y, 63.9)
        self.assertEqual(driver.goal_revisions[-1]["reason"], "target_changed_level")
        rev_after_land = result.revision

        for sequence, x in ((5, 7.5), (6, 8.)):
            now += 50_000_000
            navigation.runtime.observation = nameplate_observation(sequence, (x, 0., 3.), received=now)
            result = driver.update(now)
        self.assertIs(result.status, KnownWorldFollowStatus.FOLLOWING)
        self.assertEqual(result.revision, rev_after_land + 2)
        self.assertEqual(result.submitted_target_position, Vec3V0(8.5, 64., 3.5))

    def test_cross_floor_source_flicker_keeps_platform_and_exploration(self):
        relative = (4., 4., 0.)
        navigation, driver = self.driver(nameplate_observation(1, relative), profiles=object())
        navigation.session.enable_ground_route_optimization = Mock()
        navigation.session.restore_ground_route_optimization = Mock()
        navigation.session.report.session_id = "follow-session"
        navigation.session.report.planning_policy = GoalPlanningPolicy.FOLLOW_ROUTE_ADVICE
        # Nameplate starts on platform when line/expanded/ring are unavailable.
        navigation.surface_statuses = ["unavailable"] * 10 + ["available"]
        self.assertIs(driver.start(NOW).status, KnownWorldFollowStatus.STARTED)
        entry = driver.reach
        self.addCleanup(entry.close_resources_only)
        decisions = entry._decisions
        held = navigation.goal
        for sequence in range(2, 8):
            now = NOW + sequence * 50_000_000
            if sequence % 2 == 0:
                navigation.surface_statuses = ["available", "needs_information", "available", "available"]
                snapshot = observation(sequence, relative, received=now)
            else:
                navigation.surface_statuses = ["available"] * 4
                snapshot = nameplate_observation(sequence, relative, received=now)
            navigation.runtime.observation = snapshot
            self.assertIs(driver.update(now).status, KnownWorldFollowStatus.FOLLOWING)
            self.assertEqual(entry.mode, "exploring")
            self.assertIs(entry._decisions, decisions)
            self.assertEqual(decisions.goal, held)
        self.assertEqual(driver.revision, 1)
        self.assertEqual(len(driver.goal_revisions), 1)
        self.assertEqual(driver.motion_revision_counts.get("spec_change", 0), 0)
        self.assertFalse(navigation.replace_calls)

    def test_first_airborne_target_uses_own_ground_height_and_counts_fallbacks(self):
        snapshot = observation(1, (4., 1., 0.))
        snapshot = replace(snapshot, tracked_entity=replace(
            snapshot.tracked_entity,
            value=replace(snapshot.tracked_entity.value, is_on_ground=False),
        ))
        navigation, driver = self.driver(snapshot)
        result = driver.start(NOW)
        self.assertEqual(result.submitted_target_position.y, 65.)
        region = navigation.start_calls[0][0][2].region
        self.assertEqual((region.min_y, region.max_y), (64.9, 65.1))
        navigation.runtime.observation = observation(
            2, (4., .5, 0.), received=NOW + 50_000_000,
        )
        result = driver.update(NOW + 50_000_000)
        self.assertEqual(result.submitted_target_position.y, 64.5)
        self.assertEqual(driver.target_ground_y_fallbacks, 1)

    def test_close_target_retreats_without_waiting_for_revision_interval(self):
        navigation, driver = self.driver(observation(1, (1.75, 0., 0.)), satisfied=True)
        driver.start(NOW)
        navigation.runtime.observation = observation(
            2, (1.2, 0., 0.), received=NOW + 50_000_000,
        )
        result = driver.update(NOW + 50_000_000)
        self.assertEqual(result.status, KnownWorldFollowStatus.FOLLOWING)
        self.assertEqual(result.revision, 2)
        region = navigation.replace_calls[0][0][2].region
        self.assertLess(region.max_x, .5)

    def test_current_tracked_life_fact_is_required_to_start_or_revise(self):
        navigation, driver = self.driver(observation(1, tracked=False))

        missing_start = driver.start(NOW)

        self.assertEqual(
            missing_start.status,
            KnownWorldFollowStatus.NEEDS_TARGET_OBSERVATION,
        )
        self.assertFalse(navigation.start_calls)

        navigation.runtime.observation = observation(
            2, received=NOW + 50_000_000,
        )
        started = driver.update(NOW + 50_000_000)
        navigation.runtime.observation = observation(
            3, (5.0, 0.0, 0.0), received=NOW + 100_000_000,
            tracked=False,
        )
        missing_revision = driver.update(NOW + 100_000_000)

        self.assertEqual(started.status, KnownWorldFollowStatus.FOLLOWING)
        self.assertEqual(started.revision, 1)
        self.assertEqual(
            missing_revision.status,
            KnownWorldFollowStatus.NEEDS_TARGET_OBSERVATION,
        )
        self.assertFalse(navigation.replace_calls)

        navigation.runtime.observation = observation(
            4, (5.0, 0.0, 0.0), received=NOW + 150_000_000,
        )
        revised = driver.update(NOW + 150_000_000)
        self.assertEqual(revised.status, KnownWorldFollowStatus.FOLLOWING)
        self.assertEqual(revised.revision, 2)
        self.assertEqual(len(navigation.replace_calls), 1)

    def test_satisfied_goal_leaving_hold_region_revises_immediately(self):
        navigation, driver = self.driver(
            observation(1, (3.49, 0.0, 0.0)), satisfied=True,
        )
        driver.start(NOW)
        for sequence in range(2, 41):
            now = NOW + (sequence - 1) * 50_000_000
            navigation.runtime.observation = observation(
                sequence, (3.49, 0.0, 0.0), received=now,
            )
            driver.update(now)
        self.assertTrue(driver.target_is_still)
        previous_submissions = len(navigation.replace_calls)
        navigation.runtime.observation = observation(
            41, (4.0, 0.0, 0.0), received=now + 50_000_000,
        )

        result = driver.update(now + 50_000_000)

        self.assertEqual(result.status, KnownWorldFollowStatus.FOLLOWING)
        self.assertEqual(len(navigation.replace_calls), previous_submissions + 1)

    def test_satisfied_goal_stays_revision_free_during_long_hold(self):
        navigation, driver = self.driver(
            observation(1, (2.0, 0.0, 0.0)), satisfied=True,
        )
        driver.start(NOW)

        for sequence, distance in ((2, 2.1), (3, 2.2), (4, 2.3)):
            now = NOW + (sequence - 1) * FOLLOW_MAX_REVISION_INTERVAL_NS
            navigation.runtime.observation = observation(
                sequence, (distance, 0.0, 0.0), received=now,
            )
            result = driver.update(now)
            self.assertEqual(result.status, KnownWorldFollowStatus.FOLLOWING)
            self.assertEqual(result.revision, 1)

        self.assertEqual(driver.revision, 1)
        self.assertFalse(navigation.replace_calls)

    def test_unsatisfied_goal_keeps_interval_revision_inside_hold(self):
        navigation, driver = self.driver(
            observation(1, (2.0, 0.0, 0.0)), satisfied=False,
        )
        driver.start(NOW)
        now = NOW + FOLLOW_MAX_REVISION_INTERVAL_NS
        navigation.runtime.observation = observation(
            2, (2.55, 0.0, 0.0), received=now,
        )

        result = driver.update(now)

        self.assertEqual(result.status, KnownWorldFollowStatus.FOLLOWING)
        self.assertEqual(driver.revision, 2)
        self.assertEqual(len(navigation.replace_calls), 1)

    def test_missing_or_changed_track_never_submits_a_remembered_position(self):
        navigation, driver = self.driver()
        driver.start(NOW)
        navigation.runtime.observation = observation(
            2, (5.0, 0.0, 0.0), received=NOW + 50_000_000,
            track_id="player-other",
        )

        missing = driver.update(NOW + 50_000_000)

        self.assertEqual(missing.status,
                         KnownWorldFollowStatus.NEEDS_TARGET_OBSERVATION)
        self.assertEqual(missing.state,
                         KnownWorldFollowState.NEEDS_TARGET_OBSERVATION)
        self.assertFalse(navigation.replace_calls)

        navigation.runtime.observation = observation(
            3, (4.8, 0.0, 0.0), received=NOW + 100_000_000,
        )
        visible_again = driver.update(NOW + 100_000_000)
        self.assertEqual(visible_again.status, KnownWorldFollowStatus.FOLLOWING)
        self.assertEqual(driver.revision, 2)

    def test_old_duplicate_and_rewritten_observations_are_typed(self):
        navigation, driver = self.driver(observation(2))
        driver.start(NOW)

        duplicate = driver.update(NOW + 1)
        navigation.runtime.observation = observation(1, received=NOW + 2)
        stale = driver.update(NOW + 2)
        navigation.runtime.observation = observation(
            2, (5.0, 0.0, 0.0), received=NOW,
        )
        rewritten = driver.update(NOW + 3)

        self.assertEqual(duplicate.status,
                         KnownWorldFollowStatus.DUPLICATE_OBSERVATION)
        self.assertEqual(stale.status, KnownWorldFollowStatus.STALE_OBSERVATION)
        self.assertEqual(rewritten.status,
                         KnownWorldFollowStatus.OBSERVATION_REWRITTEN)
        self.assertEqual(len(navigation.release_calls), 1)
        self.assertFalse(navigation.replace_calls)

    def test_duplicate_observation_must_still_be_fresh(self):
        navigation, driver = self.driver(observation(1))
        driver.start(NOW)

        duplicate = driver.update(NOW + MOVEMENT_FRESHNESS_NS + 1)
        self.assertEqual(duplicate.status, KnownWorldFollowStatus.DUPLICATE_OBSERVATION)
        navigation.runtime.observation = observation(2, received=NOW)
        expired = driver.update(NOW + MOVEMENT_FRESHNESS_NS + 2)
        self.assertEqual(expired.status, KnownWorldFollowStatus.OBSERVATION_UNAVAILABLE)

    def test_expired_same_sequence_rewrite_still_ends_the_task(self):
        navigation, driver = self.driver(observation(1))
        driver.start(NOW)
        navigation.runtime.observation = observation(1, (5.0, 0.0, 0.0))

        rewritten = driver.update(NOW + MOVEMENT_FRESHNESS_NS + 1)

        self.assertEqual(
            rewritten.status,
            KnownWorldFollowStatus.OBSERVATION_REWRITTEN,
        )
        self.assertEqual(rewritten.state, KnownWorldFollowState.ENDED)
        self.assertEqual(len(navigation.release_calls), 1)

    def test_type_change_and_observed_death_end_the_bound_task(self):
        for invalid, expected in (
            (observation(2, entity_type="minecraft:zombie"),
             KnownWorldFollowStatus.TARGET_INVALID),
            (with_tracked_target(observation(2), dead=True),
             KnownWorldFollowStatus.TARGET_DEAD),
        ):
            with self.subTest(expected=expected):
                navigation, driver = self.driver()
                driver.start(NOW)
                navigation.runtime.observation = replace(
                    invalid, received_at_monotonic_ns=NOW + 50_000_000,
                    request_started_at_monotonic_ns=NOW + 49_000_000,
                )

                result = driver.update(NOW + 50_000_000)

                self.assertEqual(result.status, expected)
                self.assertEqual(result.state, KnownWorldFollowState.ENDED)
                self.assertEqual(len(navigation.release_calls), 1)
                self.assertFalse(navigation.replace_calls)

    def test_world_or_clock_change_ends_without_goal_revision(self):
        changed_world = observation(
            2, (5.0, 0.0, 0.0), received=NOW + 50_000_000,
            episode="episode-2",
        )
        changed_clock = replace(
            observation(2, received=NOW + 50_000_000),
            controller_clock_id="controller-other",
        )
        for changed in (changed_world, changed_clock):
            with self.subTest(changed=changed.episode_id):
                navigation, driver = self.driver()
                driver.start(NOW)
                navigation.runtime.observation = changed

                result = driver.update(NOW + 50_000_000)

                self.assertEqual(result.status,
                                 KnownWorldFollowStatus.SESSION_CHANGED)
                self.assertEqual(result.state, KnownWorldFollowState.ENDED)
                self.assertEqual(len(navigation.release_calls), 1)
                self.assertFalse(navigation.replace_calls)

    def test_terminal_navigation_and_cancel_return_typed_results(self):
        navigation, driver = self.driver()
        driver.start(NOW)
        navigation.session.report = report(terminal=True, state=NavigationSessionState.FAILED, reason="no_route")
        navigation.runtime.observation = observation(2, received=NOW + 50_000_000)
        still_following = driver.update(NOW + 50_000_000)

        # D170: terminal navigation does not end follow; Reach classifies it on the next frame.
        self.assertEqual(still_following.state, KnownWorldFollowState.FOLLOWING)
        self.assertEqual(still_following.status, KnownWorldFollowStatus.FOLLOWING)

        navigation, driver = self.driver()
        driver.start(NOW)
        navigation.release_accepted = False
        cancelling = driver.cancel()
        later = driver.update(NOW + 1)
        self.assertEqual(cancelling.status,
                         KnownWorldFollowStatus.CANCEL_PENDING)
        self.assertEqual(cancelling.state, KnownWorldFollowState.STOPPING)
        self.assertEqual(later.status,
                         KnownWorldFollowStatus.CANCEL_PENDING)
        self.assertFalse(navigation.replace_calls)

    def test_prepared_cancel_waits_then_retries_release(self):
        navigation, driver = self.driver()
        driver.start(NOW)
        navigation._prepared_deadline_ns = NOW + 500_000_000

        pending = driver.cancel()

        self.assertEqual(pending.status,
                         KnownWorldFollowStatus.CANCEL_PENDING)
        self.assertEqual(pending.state, KnownWorldFollowState.STOPPING)
        self.assertFalse(navigation.release_calls)

        navigation._prepared_deadline_ns = None
        ended = driver.update(NOW + 1)
        self.assertEqual(ended.status, KnownWorldFollowStatus.CANCELLED)
        self.assertEqual(ended.state, KnownWorldFollowState.ENDED)
        self.assertEqual(len(navigation.release_calls), 1)

    def test_source_has_no_legacy_follower_or_session_private_access(self):
        source_path = (
            Path(__file__).resolve().parents[2]
            / "mc2p/skills/known_world_follow_driver.py"
        )
        source = source_path.read_text(encoding="utf-8")
        self.assertNotIn("RuleFollower", source)
        self.assertNotIn("PlaygroundFollower", source)
        self.assertNotIn("navigation_controller", source)
        private_session_access = [
            node.attr
            for node in ast.walk(ast.parse(source))
            if isinstance(node, ast.Attribute)
            and node.attr.startswith("_")
            and isinstance(node.value, ast.Attribute)
            and node.value.attr == "session"
        ]
        self.assertEqual(private_session_access, [])


class KnownWorldFollowRuntimeTests(unittest.TestCase):
    def setUp(self):
        self.clock = [NOW]
        self.backend = FollowBackend(self.clock)
        self.runtime = PlayerRuntimeV1(
            self.backend, _RecordingTrace(), lambda: self.clock[0],
        )
        self.assertTrue(self.runtime.reset(ResetRequestV0(
            "follow-reset", "episode-1", "test", 1, 2_000_000_000,
        )).succeeded)
        bootstrap_deadline = self.clock[0] + 500_000_000
        self.runtime.control_frame(
            _task(bootstrap_deadline), BehaviorProfileV0(), bootstrap_deadline,
            proposals=(ControlFrameProposalV1(
                observation_request=ObservationRequestV3(
                    "navigation_v1", entity_track_id=TRACK,
                ),
            ),),
        )
        self.bootstrap_actions = len(self.backend.actions)
        self.session = FakeNavigationSession()
        self.navigation = RuntimeNavigationDriver(
            self.runtime,
            self.session,
            clock_ns=lambda: self.clock[0],
            observation_request=ObservationRequestV3(
                "navigation_v1", entity_track_id=TRACK,
            ),
        )
        self.follow = KnownWorldFollowDriver(
            self.navigation,
            task_id="follow-runtime-task",
            goal_id="follow-runtime-goal",
            target_track_id=TRACK,
            target_entity_type="minecraft:player",
        )

    def tearDown(self):
        self.runtime.close()

    def test_unstarted_follow_ticks_neutral_idle_frame_without_starting_navigation(self):
        before = len(self.backend.actions)
        result = self.follow.tick(BehaviorProfileV0(), self.clock[0] + 500_000_000)
        self.assertIsNotNone(result)
        self.assertEqual(len(self.backend.actions), before + 1)
        self.assertEqual(self.backend.actions[-1].movement, MovementV1())
        self.assertIsNone(self.navigation.source)
        self.assertEqual(self.session.starts, [])

    def test_real_runtime_bridge_starts_and_revises_same_task(self):
        started = self.follow.start(self.clock[0])
        self.backend.distance += FOLLOW_REVISION_DISTANCE_BLOCKS + .1
        self.navigation.tick(
            BehaviorProfileV0(), self.clock[0] + 500_000_000,
        )
        revised = self.follow.update(self.clock[0])

        self.assertEqual(started.status, KnownWorldFollowStatus.STARTED)
        self.assertEqual(revised.status, KnownWorldFollowStatus.FOLLOWING)
        self.assertEqual(revised.revision, 2)
        self.assertEqual(self.session.starts[0][:2],
                         ("follow-runtime-goal", 1))
        self.assertEqual(self.session.start_options[0]["task_id"],
                         "follow-runtime-task")
        self.assertIs(self.session.start_options[0]["reach_policy"],
                      GoalReachPolicy.KEEP_ACTIVE_ON_REACH)
        self.assertIs(
            self.session.start_options[0]["planning_policy"],
            GoalPlanningPolicy.PROVED_LOCAL_DIRECT_THEN_BACKGROUND,
        )
        self.assertEqual(self.session.updates[0][:2],
                         ("follow-runtime-goal", 2))
        self.assertEqual(len(self.backend.actions), self.bootstrap_actions + 1)

    def test_airborne_cancel_keeps_navigation_owner_until_safe_tail_finishes(self):
        self.follow.start(self.clock[0])
        self.backend.own_ground = False
        self.session.handoff_ready = False
        self.navigation.tick(
            BehaviorProfileV0(), self.clock[0] + 500_000_000,
        )

        cancelling = self.follow.cancel()

        self.assertEqual(cancelling.status,
                         KnownWorldFollowStatus.CANCEL_PENDING)
        self.assertEqual(self.navigation.state, RuntimeNavigationDriverState.STOPPING)
        self.assertIsNotNone(self.navigation.source)
        self.assertEqual(self.runtime.ordered_source_stats["active_sources"], 1)

        self.backend.own_ground = True
        self.session.handoff_ready = True
        self.navigation.tick(
            BehaviorProfileV0(), self.clock[0] + 500_000_000,
        )
        self.assertEqual(self.session.state, NavigationSessionState.CANCELLED)
        self.assertIsNone(self.navigation.source)
        self.assertEqual(self.runtime.ordered_source_stats["active_sources"], 0)
        ended = self.follow.update(self.clock[0])
        self.assertEqual(ended.status, KnownWorldFollowStatus.CANCELLED)
        self.assertEqual(ended.state, KnownWorldFollowState.ENDED)

    def test_prepared_cancel_discards_then_follow_retries_release(self):
        self.follow.start(self.clock[0])
        deadline = self.clock[0] + 500_000_000
        self.navigation.prepare_proposals(deadline)

        pending = self.follow.cancel()

        self.assertEqual(pending.status,
                         KnownWorldFollowStatus.CANCEL_PENDING)
        self.assertEqual(self.session.state, NavigationSessionState.EXECUTING)
        self.assertIsNotNone(self.navigation.source)

        self.navigation.discard_prepared()
        ended = self.follow.update(self.clock[0])
        self.assertEqual(ended.status, KnownWorldFollowStatus.CANCELLED)
        self.assertEqual(ended.state, KnownWorldFollowState.ENDED)
        self.assertIsNone(self.navigation.source)

    def test_prepared_terminal_adopts_then_reach_releases_and_waits(self):
        self.follow.start(self.clock[0])
        deadline = self.clock[0] + 500_000_000
        proposals = self.navigation.prepare_proposals(deadline)
        self.session.state = NavigationSessionState.FAILED
        self.session.reason = "task_recovery_budget_exhausted"

        result = self.runtime.control_frame(
            _task(deadline), BehaviorProfileV0(), deadline,
            proposals=proposals,
        )
        self.navigation.adopt_result(result)
        self.follow.update(self.clock[0])
        self.follow.tick(BehaviorProfileV0(), self.clock[0] + 500_000_000)
        waiting = self.follow.update(self.clock[0])
        self.assertEqual(waiting.status, KnownWorldFollowStatus.WAITING_FOR_ROUTE)
        self.assertEqual(waiting.state, KnownWorldFollowState.FOLLOWING)
        self.assertEqual(self.follow.reach.status, ReachStatus.BLOCKED)
        self.assertEqual(self.follow.blocked_reason, "task_recovery_budget_exhausted")
        self.assertIsNone(self.navigation.source)

    def test_static_budget_exhausted_waits_for_changed_destination_without_timer_retry(self):
        self.follow.start(self.clock[0])
        session = self.follow.navigation.session
        session.state, session.reason = NavigationSessionState.FAILED, "task_recovery_budget_exhausted"
        self.follow.tick(BehaviorProfileV0(), self.clock[0] + 500_000_000)
        self.assertIs(self.follow.update(self.clock[0]).status, KnownWorldFollowStatus.WAITING_FOR_ROUTE)
        self.assertIs(self.follow.reach.status, ReachStatus.BLOCKED)

        # D170: no timer-based retry; advancing 5s with unchanged target stays waiting.
        self.clock[0] += 5_000_000_000
        self.follow.tick(BehaviorProfileV0(), self.clock[0] + 500_000_000)
        self.assertIs(self.follow.update(self.clock[0]).status, KnownWorldFollowStatus.WAITING_FOR_ROUTE)
        self.assertIs(self.follow.navigation.session, session)

        # Moving the target changes the destination and reopens a successor session.
        self.backend.distance += 2.0
        self.follow.tick(BehaviorProfileV0(), self.clock[0] + 500_000_000)
        resumed = self.follow.update(self.clock[0])
        self.assertIs(resumed.status, KnownWorldFollowStatus.FOLLOWING)
        self.assertIsNot(self.follow.navigation.session, session)
        self.assertIsNone(self.follow.blocked_reason)

    def test_unreachable_wait_holds_for_same_destination_and_resumes_when_target_moves(self):
        self.follow.start(self.clock[0])
        session = self.follow.navigation.session
        # Make every alternate stand unavailable so StandPolicy keeps the unreachable destination.
        self.session.goal_surface_status = lambda _goal: "unavailable"
        session.state, session.reason = NavigationSessionState.FAILED, "no_known_route"
        self.follow.tick(BehaviorProfileV0(), self.clock[0] + 500_000_000)
        self.assertIs(self.follow.reach.status, ReachStatus.UNREACHABLE)
        self.assertIs(self.follow.update(self.clock[0]).status, KnownWorldFollowStatus.WAITING_FOR_ROUTE)
        self.assertIsNone(self.navigation.source)

        # Same target position stays waiting without rebuilding.
        self.follow.tick(BehaviorProfileV0(), self.clock[0] + 500_000_000)
        self.assertIs(self.follow.update(self.clock[0]).status, KnownWorldFollowStatus.WAITING_FOR_ROUTE)
        self.assertIs(self.follow.navigation.session, session)
        self.assertEqual(self.backend.actions[-1].movement, MovementV1())

        # Moving the target to standable ground picks a new stand and resumes.
        self.session.goal_surface_status = lambda _goal: "available"
        self.backend.distance += 2.0
        self.follow.tick(BehaviorProfileV0(), self.clock[0] + 500_000_000)
        resumed = self.follow.update(self.clock[0])
        self.assertIs(resumed.state, KnownWorldFollowState.FOLLOWING)
        self.assertIs(resumed.status, KnownWorldFollowStatus.FOLLOWING)
        self.assertIsNot(self.follow.navigation.session, session)

    def enter_waiting(self, *, pitch=0., visible=True, reason="task_recovery_budget_exhausted"):
        self.assertIs(self.follow.start(self.clock[0]).status, KnownWorldFollowStatus.STARTED)
        self.backend.pitch = pitch
        self.backend.visible = visible
        self.navigation.tick(BehaviorProfileV0(), self.clock[0] + 500_000_000)
        self.session.state, self.session.reason = NavigationSessionState.FAILED, reason
        self.follow.tick(BehaviorProfileV0(), self.clock[0] + 500_000_000)
        result = self.follow.update(self.clock[0])
        self.assertIn(self.follow.reach.status, WAITING_STATUSES)
        self.assertIsNone(self.navigation.source)
        return result

    def step_waiting(self):
        before = len(self.backend.actions)
        self.follow.tick(BehaviorProfileV0(), self.clock[0] + 500_000_000)
        self.assertEqual(len(self.backend.actions), before + 1)
        action = self.backend.actions[-1]
        self.assertEqual(action.movement, MovementV1())
        self.assertEqual(self.backend.query_track, TRACK)
        return self.follow.update(self.clock[0])

    def test_waiting_visible_target_keeps_target_gaze_and_neutral_body(self):
        self.enter_waiting()
        for _ in range(8):
            result = self.step_waiting()
            self.assertIs(result.state, KnownWorldFollowState.FOLLOWING)
            self.assertIs(result.status, KnownWorldFollowStatus.WAITING_FOR_ROUTE)
            self.assertIs(self.follow.gaze.last_kind, GazeKind.TARGET)
        self.assertIs(self.follow.navigation.session, self.session)
        self.assertIsNone(self.navigation.source)

    def test_cancel_while_waiting_releases_gaze_source_immediately(self):
        self.enter_waiting()
        self.step_waiting()
        self.assertIsNotNone(self.follow.gaze.source)
        self.assertEqual(self.runtime.ordered_source_stats["active_sources"], 1)
        result = self.follow.cancel()
        self.assertIs(result.status, KnownWorldFollowStatus.CANCELLED)
        self.assertIs(result.state, KnownWorldFollowState.ENDED)
        self.assertIsNone(self.follow.gaze.source)
        self.assertEqual(self.runtime.ordered_source_stats["active_sources"], 0)


class KnownWorldFollowRecoveryLimitTests(unittest.TestCase):
    def setUp(self):
        self.clock = [NOW]
        start, target = (.5, 0., .5), (.5, 0., 5.5)
        scene = Scene({}, ((-4, 4), (-1, 4), (-3, 10))).with_floor()
        scenario = Scenario("follow-rate-limit", scene, start, target, preload_map=False)
        self.backend = FollowingVisionBackend(
            self.clock, scene, start, 0.,
            follow_scene=FollowScene(scenario.name, scenario, (target, (.5, 0., 6.5))),
        )
        self.runtime = PlayerRuntimeV1(self.backend, _RecordingTrace(), lambda: self.clock[0])
        self.addCleanup(self.runtime.close)
        self.assertTrue(self.runtime.reset(ResetRequestV0(
            "follow-reset", self.backend.episode, "test", 1, 2_000_000_000,
        )).succeeded)
        request = ObservationRequestV3("navigation_v1", entity_track_id=TRACK_ID)
        # Keep the precharges below the next formal recovery observation identity.
        while self.runtime.observation.sequence_id <= 12:
            deadline = self.clock[0] + 500_000_000
            self.runtime.control_frame(_task(deadline), BehaviorProfileV0(), deadline, proposals=(
                ControlFrameProposalV1(observation_request=request),
            ))
        self.session = NavigationSession(
            scenario.name, NavigationSessionProfiles.load(CONFIG),
            planner_worker=InlinePlannerWorker(), motion_worker=InlineMotionWorker(),
            clock_ns=lambda: self.clock[0],
        )
        navigation = RuntimeNavigationDriver(
            self.runtime, self.session, clock_ns=lambda: self.clock[0], observation_request=request,
        )
        self.follow = KnownWorldFollowDriver(
            navigation, task_id="follow-runtime-task", goal_id="follow-runtime-goal",
            target_track_id=TRACK_ID, target_entity_type="minecraft:player",
        )
        self.addCleanup(lambda: self.follow.navigation.session.close())
        self.addCleanup(self.follow.cancel)
        self.assertIs(self.follow.start(self.clock[0]).status, KnownWorldFollowStatus.STARTED)
        self.follow.tick(BehaviorProfileV0(), self.clock[0] + 500_000_000)
        self.assertTrue(self.session.has_owned_body_control)
        self.ledger = self.session._retry_ledger
        self.first_start_ns = self.clock[0]
        for index in range(12):
            identity = RecoveryIdentity(index)
            self.assertTrue(self.ledger.begin_recovery(identity, RetryCause.EXECUTION).first_seen)
            self.ledger.finish_recovery(identity, RecoveryFinishEvidence(RecoveryFinishKind.SAFE_RELEASE))
            if index == 0:
                self.clock[0] += 1_000_000_000
        self.session._pending_planning_recovery = PendingPlanningRecovery(
            "active_route_dependency_changed", RetryCause.DEPENDENCY,
        )
        self.session._supervisor.route.request_stop(StopCause.DEPENDENCY_CHANGED)
        for _ in range(12):
            self.follow.tick(BehaviorProfileV0(), self.clock[0] + 500_000_000)
            if self.session.report.terminal:
                break
        self.assertEqual(self.session.report.reason, "task_recovery_rate_exhausted")
        self.assertIs(self.session.report.state, NavigationSessionState.FAILED)
        # Next tick releases the terminal session and places Reach into BLOCKED waiting.
        self.follow.tick(BehaviorProfileV0(), self.clock[0] + 500_000_000)
        blocked = self.follow.update(self.clock[0])
        self.assertIs(blocked.status, KnownWorldFollowStatus.WAITING_FOR_ROUTE)
        self.assertIs(blocked.state, KnownWorldFollowState.FOLLOWING)
        self.assertIs(self.follow.reach.status, ReachStatus.BLOCKED)
        self.assertEqual(self.follow.blocked_reason, "task_recovery_rate_exhausted")
        self.assertTrue(self.session.persistent_limit_holding_available)
        self.assertIsNone(self.follow.navigation.source)

    def step_blocked(self):
        frame = self.follow.tick(BehaviorProfileV0(), self.clock[0] + 500_000_000)
        self.assertIsNone(frame.report.failure)
        self.assertEqual(frame.decision.action.movement, MovementV1())
        return self.follow.update(self.clock[0])

    def test_recovery_rate_limit_holds_neutral_and_cancels(self):
        self.assertIs(self.step_blocked().status, KnownWorldFollowStatus.WAITING_FOR_ROUTE)
        result = self.follow.cancel()
        self.assertIs(result.status, KnownWorldFollowStatus.CANCELLED)
        self.assertIs(result.state, KnownWorldFollowState.ENDED)
        self.assertEqual(self.runtime.ordered_source_stats["active_sources"], 0)

    def test_recovery_rate_limit_rebuilds_same_task_only_after_window_slides(self):
        self.assertIs(self.step_blocked().status, KnownWorldFollowStatus.WAITING_FOR_ROUTE)
        self.clock[0] = self.first_start_ns + 59_000_000_000
        self.assertIs(self.step_blocked().status, KnownWorldFollowStatus.WAITING_FOR_ROUTE)
        self.assertIs(self.follow.navigation.session, self.session)
        self.assertEqual(self.ledger.recovery_starts_in_window, 12)
        self.assertIs(self.ledger.recovery_limit_status, RecoveryLimitStatus.PERSISTENT_RATE_EXHAUSTED)

        # Slide past 60s window and move target to trigger reopen_persistent_continuation.
        self.clock[0] = self.first_start_ns + 60_000_000_000
        self.backend.player_tick = 10
        resumed = self.step_blocked()
        self.assertIs(resumed.status, KnownWorldFollowStatus.FOLLOWING)
        successor = self.follow.navigation.session
        self.assertIsNot(successor, self.session)
        self.assertIs(successor._retry_ledger, self.ledger)
        self.assertEqual(self.ledger.task_id, "follow-runtime-task")
        self.assertEqual(self.ledger.recovery_starts_in_window, 11)
        self.assertEqual(self.ledger.recovery_starts_at_limit_decision, 12)

    def test_recovery_rate_limit_stays_waiting_while_target_is_stationary(self):
        self.clock[0] = self.first_start_ns + 59_000_000_000
        self.assertIs(self.step_blocked().status, KnownWorldFollowStatus.WAITING_FOR_ROUTE)
        self.clock[0] = self.first_start_ns + 60_000_000_000
        self.assertIs(self.step_blocked().status, KnownWorldFollowStatus.WAITING_FOR_ROUTE)
        self.assertIs(self.follow.navigation.session, self.session)


if __name__ == "__main__":
    unittest.main()
