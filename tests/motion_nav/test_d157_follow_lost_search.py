"""Lost-player behavior through the follow entry and legal native vision."""
from __future__ import annotations

from dataclasses import replace
import math
from types import SimpleNamespace
import unittest

from mc2p.contracts.intent_source import ControlFrameProposalV1
from mc2p.contracts.observation import Vec3V0
from mc2p.contracts.observation_request_v3 import ObservationRequestV3
from mc2p.contracts.reset import ResetRequestV0
from mc2p.motion_nav.goal_observation import ObservedGoalStatus
from mc2p.motion_nav.navigation_session import NavigationSession, NavigationSessionProfiles
from mc2p.motion_nav.world_model import (
    BlockGeometry, CellFact, CellKnowledge, ObservationStamp, WorldSessionId, WorldView,
)
from mc2p.runtime.player_runtime_v1 import PlayerRuntimeV1
from mc2p.skills.follow_search import (
    SEARCH_MAX_DISTANCE_BLOCKS, SEARCH_MAX_DURATION_NS, select_search_vantage, sweep_aim_point,
)
from mc2p.skills.follow_types import MOVEMENT_FRESHNESS_NS
from mc2p.skills.interaction_selection import (
    InteractionDependencies, InteractionRequest, InteractionSelection, InteractionTask,
    select_interaction,
)
from mc2p.skills.known_world_follow_driver import (
    KnownWorldFollowDriver, KnownWorldFollowState, KnownWorldFollowStatus,
)
from mc2p.skills.navigation_session_driver import RuntimeNavigationDriver
from tests.motion_nav.test_d157_follow_gaze import PROFILE, START, STONE
from tests.motion_nav.test_known_world_follow_driver import NOW, TRACK, NavigationSpy, observation, report
from tests.sim.approach_follow_scenes import (
    TRACK_ID, FixedDelaySearchWorker, FollowScene, FollowingVisionBackend,
    _install_runtime_recording, _motion_delivery_barrier,
)
from tests.sim.backend import Scene
from tests.sim.runner import CONFIG, InlineMotionWorker, InlinePlannerWorker, Scenario
from tests.test_player_runtime import _RecordingTrace, _task


class SearchVantageTests(unittest.TestCase):
    def setUp(self):
        self.session = WorldSessionId("vantage-world")
        stamp = ObservationStamp(self.session, 1, 1, "vantage-clock", 1)
        self.air = CellFact(CellKnowledge.AIR, stamp)
        self.solid = CellFact(CellKnowledge.BLOCK, stamp, BlockGeometry.full_cube(STONE))
        self.fluid = CellFact(CellKnowledge.BLOCK, stamp, BlockGeometry.empty(
            "minecraft:water", fluid=True))
        self.grass = CellFact(CellKnowledge.BLOCK, stamp, BlockGeometry.empty("minecraft:short_grass"))
        self.own = Vec3V0(.5, 0., .5)
        self.last_seen = Vec3V0(.5, 0., 2.5)

    def select(self, facts, visited=None):
        return select_search_vantage(
            WorldView.detached(self.session, 1, 1, facts),
            self.own, self.last_seen, (0., 1.), set() if visited is None else visited,
        )

    def test_only_known_stands_with_two_cells_of_clearance_are_candidates(self):
        facts = {(x, y, z): self.air for x, z in (
            (0, 1), (0, 3), (0, 5), (2, 4), (4, 4), (6, 4),
        ) for y in (0, 1)}
        facts[0, -1, 1] = self.solid  # too near the robot
        facts[0, -1, 3] = self.fluid
        facts[0, -1, 5] = self.solid  # visited
        facts[2, -1, 4] = self.solid
        facts[2, 1, 4] = self.solid  # low ceiling
        facts[6, -1, 4] = self.solid  # body in water
        facts[6, 0, 4] = self.fluid
        visited = {(0, 0, 5)}
        self.assertIsNone(self.select(facts, visited))  # (4, 4) has unknown support
        facts[4, -1, 4] = self.solid
        facts[4, 0, 4] = self.grass
        self.assertEqual(self.select(facts, visited).cell, (4, 0, 4))

    def test_heading_and_unknown_frontier_prefer_the_forward_vantage(self):
        facts = {(x, 1, z): self.air for x in range(-4, 5) for z in range(-1, 8)}
        del facts[0, 1, 6]
        for x, z in ((0, 4), (2, 2), (-2, 2)):
            facts[x, -1, z] = self.solid
            facts[x, 0, z] = self.air
        front = self.select(facts)
        self.assertEqual(front.cell, (0, 0, 4))
        self.assertEqual(front.unknown_neighbors, 1)
        self.assertEqual(front.aim_position, Vec3V0(.5, 1.5, 6.5))

    def test_sweep_starts_forward_and_looks_to_both_sides(self):
        points = [sweep_aim_point(self.own, 1.62, (0., 1.), 90., index)
                  for index in range(3)]
        self.assertEqual(points[0], Vec3V0(.5, 1.62, 4.5))
        self.assertLess(points[1].x, .5)
        self.assertGreater(points[2].x, .5)
        self.assertEqual(points[1].z, points[2].z)


class FollowLossObservationTests(unittest.TestCase):
    def started(self, *, satisfied=True, **parameters):
        navigation = NavigationSpy(observation(1), satisfied=satisfied)
        follow = KnownWorldFollowDriver(
            navigation, task_id="loss-task", goal_id="loss-goal",
            target_track_id=TRACK, target_entity_type="minecraft:player",
            **parameters,
        )
        follow.start(NOW)
        return navigation, follow

    def test_fresh_absence_replaces_satisfied_old_stand_after_half_second(self):
        navigation, follow = self.started()
        for tick in range(1, 12):
            now = NOW + tick * 50_000_000
            navigation.runtime.observation = observation(tick + 1, received=now, visible=False)
            result = follow.update(now)
            if tick < 11:
                self.assertEqual(result.status, KnownWorldFollowStatus.NEEDS_TARGET_OBSERVATION)
                self.assertFalse(navigation.replace_calls)

        self.assertEqual(result.status.value, "searching_last_seen")
        self.assertEqual(result.state.value, "searching")
        self.assertEqual(len(navigation.replace_calls), 1)
        self.assertEqual(result.submitted_target_position, Vec3V0(4.5, 64., .5))

    def test_moving_old_route_holds_two_seconds_and_uses_last_ground_height(self):
        navigation, follow = self.started(satisfied=False)
        now = NOW + 50_000_000
        airborne = observation(2, (4.4, .8, 0.), received=now)
        tracked = airborne.tracked_entity
        navigation.runtime.observation = replace(airborne, tracked_entity=replace(
            tracked, value=replace(tracked.value, is_on_ground=False),
        ))
        follow.update(now)
        previous_revisions = len(navigation.replace_calls)

        lost_at = now + 50_000_000
        for sequence, offset in ((3, 0), (4, 500_000_000), (5, 1_999_999_999)):
            navigation.runtime.observation = observation(sequence, received=lost_at + offset, visible=False)
            self.assertIs(follow.update(lost_at + offset).status,
                          KnownWorldFollowStatus.NEEDS_TARGET_OBSERVATION)
        self.assertEqual(len(navigation.replace_calls), previous_revisions)

        now = lost_at + 2_000_000_000
        navigation.runtime.observation = observation(6, received=now, visible=False)
        result = follow.update(now)
        self.assertIs(result.status, KnownWorldFollowStatus.SEARCHING_LAST_SEEN)
        self.assertEqual(result.submitted_target_position, Vec3V0(4.9, 64., .5))

    def test_unstandable_last_seen_point_uses_a_known_vantage(self):
        navigation, follow = self.started()
        session = WorldSessionId("known-vantage-fallback")
        stamp = ObservationStamp(session, 1, 1, "vantage-clock", NOW)
        world = WorldView.detached(session, 1, 1, {
            (3, 63, 2): CellFact(CellKnowledge.BLOCK, stamp, BlockGeometry.full_cube(STONE)),
            (3, 64, 2): CellFact(CellKnowledge.AIR, stamp),
            (3, 65, 2): CellFact(CellKnowledge.AIR, stamp),
        })
        navigation.session.ingest = lambda _: SimpleNamespace(world=world)
        navigation.surface_statuses = ["unavailable"]
        for sequence, elapsed in ((2, 50_000_000), (3, 550_000_000)):
            now = NOW + elapsed
            navigation.runtime.observation = observation(sequence, received=now, visible=False)
            result = follow.update(now)
        self.assertIs(result.status, KnownWorldFollowStatus.SEARCHING_VANTAGE)
        self.assertEqual(result.submitted_target_position, Vec3V0(3.5, 64., 2.5))
        self.assertEqual(len(navigation.replace_calls), 1)
        self.assertFalse(navigation.release_calls)

    def test_repeated_stale_frames_do_not_start_loss_or_accumulate_budget(self):
        navigation, follow = self.started()
        self.assertIs(follow.update(NOW + 1).status, KnownWorldFollowStatus.DUPLICATE_OBSERVATION)
        now = NOW + MOVEMENT_FRESHNESS_NS + 1
        navigation.runtime.observation = observation(2, received=NOW)
        self.assertIs(follow.update(now).status, KnownWorldFollowStatus.OBSERVATION_UNAVAILABLE)
        self.assertIsNone(follow.search_phase)
        self.assertFalse(navigation.replace_calls)

        for index in range(12):
            now += 50_000_000
            navigation.runtime.observation = observation(index + 3, received=now, visible=False)
            follow.update(now)
            if index == 10:
                navigation.session.report = report()
        self.assertEqual(follow.search_phase, "going_to_last_seen")
        elapsed = follow.search_elapsed_ns
        self.assertGreater(elapsed, 0)
        self.assertIs(follow.update(now + 1).status, KnownWorldFollowStatus.DUPLICATE_OBSERVATION)
        navigation.runtime.observation = observation(15, received=now, visible=False)
        self.assertIs(follow.update(now + MOVEMENT_FRESHNESS_NS + 1).status,
                      KnownWorldFollowStatus.OBSERVATION_UNAVAILABLE)
        self.assertEqual(follow.search_elapsed_ns, elapsed)
        self.assertEqual(follow.search_distance_blocks, 0.)
        self.assertEqual(len(navigation.replace_calls), 1)

    def test_policy_can_disable_search_for_an_extended_absence(self):
        navigation, follow = self.started(lost_target_search_enabled=False)
        now = NOW + 50_000_000
        for sequence in (2, 3):
            navigation.runtime.observation = observation(sequence, received=now, visible=False)
            self.assertIs(follow.update(now).status, KnownWorldFollowStatus.NEEDS_TARGET_OBSERVATION)
            now += 3_000_000_000
        self.assertIsNone(follow.search_phase)
        self.assertFalse(navigation.replace_calls)

    def test_search_time_budget_stops_even_without_body_progress(self):
        navigation, follow = self.started()
        lost_at = NOW + 50_000_000
        search_started_at = lost_at + 500_000_000
        for sequence, now in ((2, lost_at), (3, search_started_at)):
            navigation.runtime.observation = observation(sequence, received=now, visible=False)
            follow.update(now)
        self.assertEqual(follow.search_phase, "going_to_last_seen")
        navigation.session.report = report()

        deadline = search_started_at + SEARCH_MAX_DURATION_NS
        navigation.runtime.observation = observation(4, received=deadline - 1, visible=False)
        self.assertIs(follow.update(deadline - 1).state, KnownWorldFollowState.SEARCHING)
        navigation.runtime.observation = observation(5, received=deadline, visible=False)
        result = follow.update(deadline)
        self.assertIs(result.status, KnownWorldFollowStatus.TARGET_LOST_WAITING)
        self.assertEqual(follow.search_elapsed_ns, SEARCH_MAX_DURATION_NS)
        self.assertEqual(follow.search_distance_blocks, 0.)
        self.assertEqual(result.submitted_target_position, Vec3V0(.5, 64., .5))
        navigation.runtime.observation = observation(6, received=deadline + 50_000_000)
        reacquired = follow.update(deadline + 50_000_000)
        self.assertIs(reacquired.state, KnownWorldFollowState.FOLLOWING)
        self.assertIs(reacquired.status, KnownWorldFollowStatus.FOLLOWING)
        self.assertIsNone(follow.search_phase)
        self.assertEqual(follow.search_elapsed_ns, 0)
        self.assertEqual(follow.reacquired_count, 1)


def corner_scene():
    path = ((.5, 0., 5.5), (4.5, 0., 6.5), (4.5, 0., 10.5), (1.5, 0., 11.5))
    wall = {(x, y, 8): STONE for x in range(-6, 4) for y in range(3)}
    name = "2b_corner_true_loss"
    return FollowScene(name, Scenario(
        name, Scene(wall, ((-8, 11), (-1, 5), (-4, 17))), START, path[-1],
        preload_map=False, max_ticks=200,
    ), path, player_speed=.40, target_sneaking=True)


def cross_floor_scene():
    blocks = {(x, y, z): STONE
              for x in range(-2, 3) for z in range(9, 15) for y in range((z - 9) // 2 + 1)}
    blocks.update({(x, 2, z): STONE for x in range(-2, 7) for z in range(-1, 18)
                   if x >= 3 or z >= 13 or z <= 2})
    path = ((.5, 0., 4.5), (.5, 0., 8.6), (.5, 1., 9.4), (.5, 1., 10.6),
            (.5, 2., 11.4), (.5, 2., 12.6), (.5, 3., 13.4), (.5, 3., 15.5),
            (4.5, 3., 15.5), (4.5, 3., .5), (.5, 3., .5))
    name = "3_same_xz_cross_floor"
    return FollowScene(name, Scenario(
        name, Scene(blocks, ((-4, 9), (-1, 8), (-4, 21))), START, path[-1],
        preload_map=False, max_ticks=320,
    ), path, player_speed=.36, target_sneaking=True)


def hidden_support_scene():
    target = (.5, 0., 4.2)
    wall = {(x, 0, 3): STONE for x in range(-4, 5)}
    name = "lost_beyond_low_wall"
    return FollowScene(name, Scenario(
        name, Scene(wall, ((-6, 7), (-1, 4), (-4, 12))), START, target, preload_map=False,
    ), (target,))


class LossVisionBackend(FollowingVisionBackend):
    target_override = None
    target_dead = False

    def player_position(self, tick=None):
        return (self.target_override if self.target_override is not None
                else super().player_position(tick))

    def observation(self, **kwargs):
        snapshot = super().observation(**kwargs)
        _, height, _ = self.player_position()
        tracked = snapshot.tracked_entity
        return replace(snapshot, tracked_entity=replace(
            tracked, value=replace(
                tracked.value, is_dead=self.target_dead, health_points=0. if self.target_dead else 20.,
                is_on_ground=math.isclose(height, round(height), abs_tol=1e-6),
            ),
        ))


class FollowVisionCase(unittest.TestCase):
    def start_scene(self, spec, *, worker_delay=2, move_player=True, pitch=0.,
                    expected_start_status=KnownWorldFollowStatus.STARTED):
        self.clock = [NOW]
        self.backend = LossVisionBackend(
            self.clock, spec.scenario.scene.with_floor(), spec.scenario.start,
            spec.scenario.yaw_degrees, follow_scene=spec,
        )
        runtime = self.runtime = PlayerRuntimeV1(self.backend, _RecordingTrace(), lambda: self.clock[0])
        self.addCleanup(runtime.close)
        self.assertTrue(runtime.reset(ResetRequestV0(
            "lost-search-reset", self.backend.episode, "test", 1, 2_000_000_000,
        )).succeeded)
        self.backend.state = replace(self.backend.state, pitch_radians=math.radians(pitch))
        request = ObservationRequestV3("navigation_v1", entity_track_id=TRACK_ID)
        deadline = self.clock[0] + 500_000_000
        runtime.control_frame(_task(deadline), PROFILE, deadline, proposals=(
            ControlFrameProposalV1(observation_request=request),
        ))
        profiles = NavigationSessionProfiles.load(CONFIG)
        session = NavigationSession(
            "follow-loss/" + spec.name, profiles, planner_worker=InlinePlannerWorker(),
            motion_worker=InlineMotionWorker(), planning_margin_cells=1, clock_ns=lambda: self.clock[0],
        )
        _motion_delivery_barrier(session)
        navigation = RuntimeNavigationDriver(
            runtime, session, clock_ns=lambda: self.clock[0], observation_request=request,
        )
        self.search = FixedDelaySearchWorker(worker_delay)
        selection = select_interaction(InteractionRequest(
            InteractionTask.FOLLOW, TRACK_ID, "minecraft:player", "loss-task", "loss-goal",
        ), InteractionDependencies(navigation=navigation, profiles=profiles, search_worker=self.search))
        self.assertIsInstance(selection, InteractionSelection)
        self.assertIs(selection.params["lost_target_search_enabled"], True)
        self.follow = selection.skill
        self.addCleanup(lambda follow=self.follow: follow.navigation.session.close())
        self.addCleanup(self.follow.cancel)
        self.calls, self.sources = _install_runtime_recording(runtime)
        self.assertIs(self.follow.start(self.clock[0]).status, expected_start_status)
        self.backend.player_motion_enabled = move_player
        self.rows = []

    def step(self, *, expected_damage=0., pitch_at_wait=None):
        calls = self.calls[0]
        navigation = self.follow.navigation
        result = self.follow.update(self.clock[0])
        self.rows.append((self.backend.movement_tick, self.backend.state.position,
                          self.backend.player_position(), self.backend.last_player_visible,
                          result.status.value, self.follow.search_phase, navigation.session.report.reason,
                          self.follow.last_target_source))
        self.assertEqual(self.calls[0], calls, self.rows[-3:])
        if result.state is not KnownWorldFollowState.ENDED:
            if pitch_at_wait is not None and result.state is KnownWorldFollowState.TARGET_LOST_WAITING:
                self.backend.state = replace(self.backend.state, pitch_radians=math.radians(pitch_at_wait))
            frame = self.follow.tick(PROFILE, self.clock[0] + 500_000_000)
            if frame is None:
                self.assertTrue(self.follow.reach.report.terminal, self.rows[-3:])
                self.assertEqual(self.calls[0], calls, self.rows[-3:])
            else:
                self.assertEqual(self.calls[0], calls + 1, self.rows[-3:])
                self.assertIsNone(frame.report.failure, self.rows[-3:])
        self.assertIsNone(navigation.last_contract_violation, self.rows[-3:])
        self.assertIsNone(self.follow.navigation.last_contract_violation, self.rows[-3:])
        self.assertEqual(self.backend.damage_taken, expected_damage, self.rows[-3:])
        return result

    def run_until(self, condition, max_ticks, **step_options):
        for _ in range(max_ticks):
            result = self.step(**step_options)
            if condition(result):
                return result
            if result.state is KnownWorldFollowState.ENDED:
                break
        self.fail(f"condition unmet after {len(self.rows)} ticks: {self.rows[-12:]}")

    def settled_with_player(self, result):
        position = self.backend.state.position
        target = self.backend.player_position()
        return (result.state is KnownWorldFollowState.FOLLOWING and self.backend.last_player_visible
                and target == self.backend.follow_scene.player_path[-1]
                and self.follow.navigation.session.report.observed_goal_status is ObservedGoalStatus.SATISFIED
                and abs(position[1] - target[1]) <= .15
                and 1.8 <= math.hypot(position[0] - target[0], position[2] - target[2]) <= 3.2)


class FollowLossVisionTests(FollowVisionCase):
    def test_opaque_corner_search_reacquires_player_and_settles_at_standoff(self):
        spec = corner_scene()
        self.start_scene(spec)
        self.run_until(self.settled_with_player, spec.scenario.max_ticks)
        self.assertTrue(any(row[5] in {"short_loss", "going_to_last_seen"} for row in self.rows), self.rows[-12:])
        self.assertTrue(any(not row[3] and row[2] == spec.player_path[-1] for row in self.rows))
        self.assertIsNone(self.follow.search_phase)
        self.assertGreater(self.backend.state.position[2], 9.)

    def test_same_xz_across_opaque_floors_reaches_the_player_upstairs(self):
        spec = cross_floor_scene()
        self.start_scene(spec)
        self.run_until(self.settled_with_player, spec.scenario.max_ticks)
        self.assertEqual(self.backend.player_position(), spec.player_path[-1])
        self.assertEqual(self.backend.state.position[1], 3.)
        self.assertTrue(any(row[5] in {"short_loss", "going_to_last_seen"} for row in self.rows))
        self.assertIsNone(self.follow.search_phase)

    def test_reacquisition_revises_immediately_with_exploration_still_pending(self):
        self.start_scene(hidden_support_scene(), worker_delay=20)
        entry = self.follow.reach
        self.run_until(lambda _: entry.report.observed_goal_status is ObservedGoalStatus.SATISFIED, 35)
        self.backend.target_override = (100., 0., 100.)
        self.run_until(lambda _: (self.follow.search_phase == "going_to_last_seen"
                       and entry.mode == "exploring" and entry.search_diagnostics.get("pending", False)), 60)
        navigation = self.follow.navigation
        source = navigation.source
        revision = navigation.goal_revision

        self.backend.target_override = (1.6, 0., 2.5)
        self.run_until(lambda _: self.backend.last_player_visible, 6)
        self.assertIs(self.follow.navigation, navigation)
        self.assertEqual(self.follow.search_phase, "going_to_last_seen")
        result = self.step()
        self.assertIs(result.state, KnownWorldFollowState.FOLLOWING)
        self.assertIs(result.status, KnownWorldFollowStatus.FOLLOWING)
        self.assertEqual(result.submitted_target_position, Vec3V0(1.6, 0., 2.5))
        self.assertGreater(navigation.goal_revision, revision)
        self.assertIs(navigation.source, source)
        self.assertEqual(entry.mode, "direct")
        self.assertFalse(entry.search_diagnostics.get("pending", False))
        self.assertNotIn("exploration-look", self.sources.values())
        self.assertIsNone(self.follow.search_phase)
        self.assertEqual(self.follow.search_elapsed_ns, 0)
        self.assertEqual(self.follow.search_vantages_visited, 0)

    def run_to_vantage(self):
        self.run_until(lambda _: self.follow.search_phase == "short_loss", 40)
        self.backend.target_override = (100., 0., 100.)
        self.run_until(lambda _: self.follow.search_phase == "searching_vantages", 80)

    def run_to_wait(self, *, pitch=None):
        self.run_until(lambda result: result.status is KnownWorldFollowStatus.TARGET_LOST_WAITING,
                       260, pitch_at_wait=pitch)

    def assert_released(self, result, status, *, frame_limit):
        frames = 0
        while self.follow.state is KnownWorldFollowState.STOPPING and frames < frame_limit:
            result = self.step()
            frames += 1
        self.assertIs(self.follow.state, KnownWorldFollowState.ENDED)
        terminal = (self.follow._last_status
                    if result.status in (KnownWorldFollowStatus.CANCEL_PENDING,
                                         KnownWorldFollowStatus.NOT_ACTIVE)
                    else result.status)
        self.assertIs(terminal, status)
        self.assertFalse(self.sources)
        self.assertEqual(self.runtime.ordered_source_stats["active_sources"], 0)
        self.assertEqual(self.runtime.ordered_source_stats["active_intents"], 0)

    def test_distance_budget_holds_position_and_cancel_releases_all_sources(self):
        self.start_scene(corner_scene())
        self.run_to_vantage()
        self.run_to_wait()
        self.run_until(lambda _: math.hypot(
            self.backend.state.velocity_blocks_per_tick[0],
            self.backend.state.velocity_blocks_per_tick[2],
        ) <= .005, 10)
        self.assertGreater(self.follow.search_distance_blocks, 22.)
        self.assertLessEqual(self.follow.search_distance_blocks, SEARCH_MAX_DISTANCE_BLOCKS)
        self.assertLessEqual(self.follow.search_elapsed_ns, SEARCH_MAX_DURATION_NS)
        self.assertGreater(self.follow.search_vantages_visited, 1)
        self.assertLessEqual(set(self.sources.values()), {"navigation-session", "follow-gaze"})
        self.assertIn("navigation-session", self.sources.values())
        vx, _, vz = self.backend.state.velocity_blocks_per_tick
        self.assertLessEqual(math.hypot(vx, vz), .005)
        self.assert_released(self.follow.cancel(), KnownWorldFollowStatus.CANCELLED, frame_limit=3)
        start_index = next(index for index, row in enumerate(self.rows) if row[5] == "going_to_last_seen")
        positions = [row[1] for row in self.rows[start_index:]] + [self.backend.state.position]
        self.assertLessEqual(sum(math.dist(a, b) for a, b in zip(positions, positions[1:])),
                             SEARCH_MAX_DISTANCE_BLOCKS)

    def test_wait_scan_levels_and_leaves_only_the_navigation_source(self):
        self.start_scene(corner_scene())
        self.run_to_vantage()
        self.run_to_wait(pitch=65.)
        # Wait for braking into the hold region before checking stationary sweep.
        self.run_until(lambda _: math.hypot(
            self.backend.state.velocity_blocks_per_tick[0],
            self.backend.state.velocity_blocks_per_tick[2],
        ) <= .005, 10)
        self.backend.state = replace(self.backend.state, pitch_radians=math.radians(65.))
        position = self.backend.state.position
        swept = 0.
        for _ in range(45):
            yaw, pitch = self.backend.state.yaw_radians, self.backend.state.pitch_radians
            result = self.step()
            self.assertIs(result.state, KnownWorldFollowState.TARGET_LOST_WAITING)
            if abs(math.degrees(pitch)) <= 15.:
                swept += abs(math.degrees(
                    (self.backend.state.yaw_radians - yaw + math.pi) % math.tau - math.pi,
                ))
        self.assertLessEqual(abs(math.degrees(self.backend.state.pitch_radians)), 6.)
        self.assertGreaterEqual(swept, 360. - 1e-6)
        self.assertLess(math.dist(self.backend.state.position, position), .05)
        self.assertFalse(self.follow.gaze.scanning)
        self.assertEqual(self.follow.wait_scan_completed_count, 1)
        self.assertLessEqual(set(self.sources.values()), {"navigation-session", "follow-gaze"})

    def test_cancel_during_wait_scan_releases_all_sources(self):
        self.start_scene(corner_scene())
        self.run_to_vantage()
        self.run_to_wait(pitch=65.)
        self.run_until(lambda _: self.follow.gaze.scanning, 10)
        self.assertTrue(self.follow.gaze.scanning)
        self.assertIn("follow-gaze", self.sources.values())
        result = self.follow.cancel()
        self.assertFalse(self.follow.gaze.scanning)
        self.assertNotIn("follow-gaze", self.sources.values())
        self.assert_released(result, KnownWorldFollowStatus.CANCELLED, frame_limit=3)

    def test_dead_target_ends_short_loss_search_and_wait(self):
        for phase in ("short_loss", "searching_vantages", "target_lost_waiting"):
            with self.subTest(phase=phase):
                self.start_scene(corner_scene())
                if phase == "short_loss":
                    self.run_until(lambda _: self.follow.search_phase == phase, 40)
                else:
                    self.run_to_vantage()
                    if phase == "target_lost_waiting":
                        self.run_to_wait()
                revision = self.follow.revision
                self.backend.target_dead = True
                self.step()
                result = self.step()
                self.assertEqual(self.follow.revision, revision)
                end_status = result.pending_end_status or result.status
                if end_status is KnownWorldFollowStatus.NOT_ACTIVE:
                    end_status = self.follow._last_status
                self.assertIs(end_status, KnownWorldFollowStatus.TARGET_DEAD)
                self.assertNotIn("follow-gaze", self.sources.values())
                self.assert_released(result, KnownWorldFollowStatus.TARGET_DEAD, frame_limit=12)
