"""D157 player nameplates through the legal observation and follow paths."""
from collections import Counter
from dataclasses import replace
from itertools import product
import math
import unittest
from unittest.mock import Mock, patch

from mc2p.contracts.action_v1 import AttackEntityV1, MovementV1
from mc2p.contracts.behavior import BehaviorProfileV0
from mc2p.contracts.common import ContractViolation
from mc2p.contracts.observation import Vec3V0
from mc2p.contracts.observation_v2 import ObservationGroupV2
from mc2p.contracts.observation_v3 import PlayerNameplateV3
from mc2p.contracts.reset import ResetRequestV0
from mc2p.motion_nav.goal_planning_policy import GoalPlanningPolicy
from mc2p.motion_nav.navigation_session import NavigationSessionState
from mc2p.motion_nav.world_model import CellKnowledge
from mc2p.runtime.player_runtime_v1 import PlayerRuntimeV1
from mc2p.runtime.trace import trace_projection
from mc2p.skills.entity_facts import visible_entities
from mc2p.skills.fixed_melee import CombatTargetV1
from mc2p.skills.known_world_follow_driver import (
    KnownWorldFollowDriver, KnownWorldFollowState, KnownWorldFollowStatus,
)
from mc2p.skills.local_perception import project_follow_view
from mc2p.skills.moving_melee_driver import MovingMeleeDriver
from mc2p.skills.navigation_session_driver import RuntimeNavigationDriverState
from mc2p.skills.reach import EXPLORATION_DESTINATION_HOLD_BLOCKS, ReachStatus, WAITING_STATUSES
from mc2p.skills.stand_policy import (
    Body, DistanceSpec, PLATFORM_HALF_EXTENT_BLOCKS, StandPolicy, StandStatus,
)
from mc2p.skills.standoff import StandoffHeight, standoff_goal, standoff_region
from mc2p.skills.target_track import TargetSample, TargetTrack
from scripts.formal_observation_v3_trace import restore_observation_v3_trace
from scripts.entity_live_demo import SCENE_LAYOUTS
from tests.motion_nav import test_d157_follow_lost_search as lost_search
from tests.motion_nav.test_known_world_follow_driver import NOW, TRACK, NavigationSpy, observation, report
from tests.moving_melee_session_fixtures import real_melee_session
from tests.melee_backend_fixtures import MeleeBackend
from tests.test_player_runtime import _RecordingTrace


def nameplate(track_id=TRACK, relative=(4., 0., 0.), name="Player"):
    return PlayerNameplateV3(track_id, "minecraft:player", name, Vec3V0(*relative))


def with_nameplates(snapshot, *plates):
    perception = snapshot.perception
    return replace(snapshot, perception=replace(
        perception, value=replace(perception.value, visible_player_nameplates=plates),
    ))


class NameplateObservationTests(unittest.TestCase):
    def test_contract_rejects_invalid_names_types_and_collections(self):
        plate = nameplate()
        for changes in ({"track_id": ""}, {"entity_type": "minecraft:zombie"},
                        {"display_name": ""}, {"display_name": 23},
                        {"relative_position": (1., 2., 3.)}):
            with self.subTest(changes=changes), self.assertRaises(ContractViolation):
                replace(plate, **changes)
        perception = observation(1).perception.value
        for plates in ([plate], (plate, plate), (object(),),
                       tuple(nameplate(f"player-{index}") for index in range(65))):
            with self.subTest(plates=plates), self.assertRaises(ContractViolation):
                replace(perception, visible_player_nameplates=plates)

    def test_trace_restores_current_and_historical_values(self):
        hidden = observation(1, visible=False, tracked=False)
        current = with_nameplates(hidden, nameplate())
        old = trace_projection(hidden)
        old["perception"]["value"].pop("visible_player_nameplates")
        raw = trace_projection(current)
        self.assertEqual(trace_projection(restore_observation_v3_trace(raw)), raw)
        self.assertEqual(restore_observation_v3_trace(old), hidden)
        raw["perception"]["value"]["visible_player_nameplates"][0]["velocity"] = 0
        with self.assertRaises(ValueError):
            restore_observation_v3_trace(raw)

    def test_follow_projects_world_coordinates(self):
        snapshot = with_nameplates(observation(1, visible=False, tracked=False),
                                   nameplate(relative=(3.25, 1., -5.)))
        view = project_follow_view(snapshot, NOW, snapshot.controller_clock_id)
        plate, = view.nameplate_entities
        self.assertTrue(view.available)
        self.assertEqual(view.entities, ())
        self.assertEqual((plate.track_id, plate.entity_type, plate.display_name),
                         (TRACK, "minecraft:player", "Player"))
        self.assertEqual(plate.position, Vec3V0(3.75, 65., -4.5))


class NameplateFollowTests(unittest.TestCase):
    def driver(self, snapshot, *, track_id=TRACK, entity_type="minecraft:player", display_name=None,
               profiles=None):
        navigation = NavigationSpy(snapshot, satisfied=True)
        return navigation, KnownWorldFollowDriver(
            navigation, task_id="nameplate-task", goal_id="nameplate-goal",
            target_track_id=track_id, target_entity_type=entity_type,
            target_display_name=display_name, profiles=profiles,
        )

    def test_same_floor_nameplate_holds_platform_until_anchor_moves(self):
        own = Vec3V0(.5, 64., .5)
        body = Body(own, 0., True)
        spec = DistanceSpec(2.5, .5, 1., 3.5, 1.5, .25, "line", False)
        policy = StandPolicy(spec)
        track = TargetTrack()
        held_anchor = Vec3V0(4.5, 64., .5)
        est1 = track.observe(TargetSample(held_anchor, "nameplate", 1, 1, None), None, NOW)
        # Force platform selection when line/expanded/ring are unavailable.
        statuses = iter(["unavailable"] * 10 + ["available"])
        first = policy.decide(est1, track, body, None, satisfied=False, direct=True,
                              surface_status=lambda _: next(statuses), sight=lambda *_: True)
        self.assertIs(first.status, StandStatus.NEW)
        self.assertEqual(first.destination.kind, "platform")

        # Small horizontal jitter (< 0.5 blocks) holds the platform via anchor_steady.
        est2 = track.observe(TargetSample(Vec3V0(4.75, 64., .5), "nameplate", 2, 2, None), None,
                             NOW + 50_000_000)
        held = policy.decide(est2, track, body, first.destination, satisfied=False, direct=True,
                             surface_status=lambda _: "available", sight=lambda *_: True)
        self.assertIs(held.status, StandStatus.KEEP)
        self.assertEqual(held.destination, first.destination)

        # Larger move switches to line standoff when available.
        est3 = track.observe(TargetSample(Vec3V0(5.5, 64., .5), "direct_vision", 3, 3, True), None,
                             NOW + 100_000_000)
        switched = policy.decide(est3, track, body, first.destination, satisfied=False, direct=True,
                                 surface_status=lambda _: "available", sight=lambda *_: True)
        self.assertIs(switched.status, StandStatus.NEW)
        self.assertEqual(switched.destination.kind, "stand_line")

    def test_airborne_direct_sample_requires_stable_nameplate_for_new_floor(self):
        own = Vec3V0(.5, 0., .5)
        body = Body(own, 0., True)
        spec = DistanceSpec(2.5, .5, 1., 3.5, 1.5, .25, "line", False)
        policy = StandPolicy(spec)
        track = TargetTrack()
        est0 = track.observe(TargetSample(Vec3V0(4.5, 0., .5), "direct_vision", 1, 1, True), None, NOW)
        first = policy.decide(est0, track, body, None, satisfied=False, direct=True,
                              surface_status=lambda _: "available", sight=lambda *_: True)
        # Airborne direct sample holds ground floor.
        est_air = track.observe(TargetSample(Vec3V0(4.5, 2.5, .5), "direct_vision", 2, 2, False),
                                None, NOW + 50_000_000)
        self.assertIs(policy.decide(est_air, track, body, first.destination, satisfied=False, direct=True,
                                    surface_status=lambda _: "available",
                                    sight=lambda *_: True).status, StandStatus.KEEP)
        # First nameplate at y=4.0 while airborne stays airborne until confirmed by a second sample at y=4.0.
        est_np1 = track.observe(TargetSample(Vec3V0(4.5, 4., .5), "nameplate", 3, 3, None),
                                None, NOW + 100_000_000)
        self.assertIs(policy.decide(est_np1, track, body, first.destination, satisfied=False, direct=True,
                                    surface_status=lambda _: "available",
                                    sight=lambda *_: True).status, StandStatus.KEEP)
        est_np2 = track.observe(TargetSample(Vec3V0(4.5, 4., .5), "nameplate", 4, 4, None),
                                None, NOW + 150_000_000)
        platform = standoff_region(Vec3V0(4.5, 4., .5), own,
                                   half_extent_blocks=PLATFORM_HALF_EXTENT_BLOCKS,
                                   height=StandoffHeight.AT_STAND)
        moved = policy.decide(est_np2, track, body, first.destination, satisfied=False, direct=True,
                              surface_status=lambda g: "needs_information" if g == platform else "unavailable",
                              sight=lambda *_: True)
        self.assertIs(moved.status, StandStatus.NEW)
        self.assertEqual(moved.destination.kind, "platform")
        self.assertEqual(moved.destination.goal, platform)

    def test_direct_vision_takes_priority_and_nameplate_hints_at_ground_height(self):
        visible = with_nameplates(observation(1), nameplate(relative=(8., 7., 0.)))
        navigation, follow = self.driver(visible)
        self.assertIs(follow.start(NOW).status, KnownWorldFollowStatus.STARTED)
        self.assertEqual(follow.last_seen_target_position, Vec3V0(4.5, 64., .5))
        self.assertEqual((follow.last_target_source, follow.nameplate_update_count), ("direct_vision", 0))

        # First nameplate at y=71.5 with unknown support stays airborne until confirmed by a second sample.
        now = NOW + 50_000_000
        hidden = observation(2, received=now, visible=False, tracked=False)
        navigation.runtime.observation = with_nameplates(hidden, nameplate(relative=(8., 7.5, 0.)))
        result = follow.update(now)
        self.assertIs(result.state, KnownWorldFollowState.FOLLOWING)
        self.assertEqual((follow.last_target_source, follow.nameplate_update_count), ("nameplate", 1))
        self.assertEqual(follow.target_track_id, TRACK)
        self.assertEqual(follow.last_seen_target_position, Vec3V0(8.5, 71.5, .5))
        self.assertEqual(follow.track.estimate.ground_y, 64.)
        self.assertEqual(len(follow.track.trail.points), 1)

        now += 50_000_000
        hidden2 = observation(3, received=now, visible=False, tracked=False)
        navigation.runtime.observation = with_nameplates(hidden2, nameplate(relative=(8., 7.5, 0.)))
        result2 = follow.update(now)
        self.assertEqual(result2.submitted_target_position, Vec3V0(8.5, 71.5, .5))

        now += 50_000_000
        airborne = observation(4, (8., 7.5, 0.), received=now)
        tracked = airborne.tracked_entity
        navigation.runtime.observation = replace(airborne, tracked_entity=replace(
            tracked, value=replace(tracked.value, is_on_ground=False),
        ))
        rev_before = follow.revision
        self.assertIs(follow.update(now).status, KnownWorldFollowStatus.FOLLOWING)
        self.assertEqual(follow.revision, rev_before)
        self.assertEqual(follow.last_target_source, "direct_vision")
        self.assertEqual(follow.target_ground_y_fallbacks, 0)

    def test_nameplate_needs_no_tracked_state_and_reacquires_from_search_or_wait(self):
        for wait in (False, True):
            with self.subTest(wait=wait):
                initially_hidden = with_nameplates(observation(1, visible=False, tracked=False), nameplate())
                navigation, follow = self.driver(initially_hidden)
                self.assertIs(follow.start(NOW).status, KnownWorldFollowStatus.STARTED)
                self.assertEqual(follow.last_target_source, "nameplate")
                self.assertEqual(follow.target_ground_y_fallbacks, 0)
                self.assertIsNone(follow.track.estimate.ground_y)
                self.assertEqual(follow.track.trail.points, ())

                now = NOW + 50_000_000
                navigation.runtime.observation = observation(2, received=now, visible=False, tracked=False)
                follow.update(now)
                now += 550_000_000
                navigation.runtime.observation = observation(3, received=now, visible=False, tracked=False)
                self.assertIs(follow.update(now).status, KnownWorldFollowStatus.SEARCHING_LAST_SEEN)

                sequence = 4
                if wait:
                    now += lost_search.SEARCH_MAX_DURATION_NS
                    navigation.session.report = report()
                    navigation.runtime.observation = observation(sequence, received=now, visible=False, tracked=False)
                    self.assertIs(follow.update(now).status, KnownWorldFollowStatus.TARGET_LOST_WAITING)
                    sequence += 1

                now += 50_000_000
                navigation.runtime.observation = with_nameplates(
                    observation(sequence, received=now, visible=False, tracked=False),
                    nameplate(relative=(7., 0., 0.)),
                )
                result = follow.update(now)
                self.assertIs(result.state, KnownWorldFollowState.FOLLOWING)
                self.assertIsNone(follow.search_phase)
                self.assertEqual(follow.reacquired_count, 1)
                self.assertEqual(follow.last_target_source, "nameplate")

    def test_binding_precedes_named_and_nearest_player_selection(self):
        frame = with_nameplates(observation(1, visible=False, tracked=False),
                                nameplate("near", (2., 0., 0.)),
                                nameplate("named", (3., 0., 0.), "Named"),
                                nameplate("bound", (4., 0., 0.)))
        for track_id, display_name, expected in (
            ("bound", "Named", "bound"),
            ("missing", "Named", "named"),
            (None, None, "near"),
        ):
            with self.subTest(track_id=track_id, display_name=display_name):
                _, follow = self.driver(frame, track_id=track_id, display_name=display_name)
                self.assertIs(follow.start(NOW).status, KnownWorldFollowStatus.STARTED)
                self.assertEqual(follow.target_track_id, expected)

    def test_non_player_follow_ignores_player_nameplates(self):
        frame = with_nameplates(
            observation(1, visible=False, entity_type="minecraft:zombie"), nameplate(),
        )
        navigation, follow = self.driver(frame, entity_type="minecraft:zombie")
        self.assertIs(follow.start(NOW).status, KnownWorldFollowStatus.NEEDS_TARGET_OBSERVATION)
        self.assertFalse(navigation.start_calls)
        self.assertEqual(follow.nameplate_update_count, 0)

    def test_reacquired_player_within_standoff_cancels_approach_when_both_line_stands_fail(self):
        relative = (2.5, 0., 0.)
        hidden = with_nameplates(observation(1, visible=False, tracked=False),
                                 nameplate(relative=relative))
        navigation, follow = self.driver(hidden)
        self.assertIs(follow.start(NOW).status, KnownWorldFollowStatus.STARTED)
        now = NOW + 50_000_000
        navigation.runtime.observation = observation(2, relative, received=now)
        # current_ok ("unavailable") forces re-selection; line and expanded are both unavailable.
        navigation.surface_statuses = ["unavailable", "unavailable", "unavailable"]

        result = follow.update(now)

        self.assertIs(result.status, KnownWorldFollowStatus.HOLDING_POSITION)
        self.assertEqual(result.submitted_target_position, Vec3V0(.5, 64., .5))
        self.assertEqual(len(navigation.replace_calls), 1)

    def test_held_cross_floor_standoff_losing_support_switches_to_platform(self):
        relative = (4., 4., 0.)
        navigation, follow = self.driver(observation(1, relative), profiles=object())
        navigation.session.enable_ground_route_optimization = Mock()
        navigation.session.restore_ground_route_optimization = Mock()
        navigation.session.current_action_requires_route_look = Mock(return_value=False)
        navigation.session.report.session_id = "follow-session"
        navigation.session.report.planning_policy = GoalPlanningPolicy.FOLLOW_ROUTE_ADVICE
        self.assertIs(follow.start(NOW).status, KnownWorldFollowStatus.STARTED)
        entry = follow.reach
        self.addCleanup(entry.close_resources_only)
        self.assertEqual(follow.last_standoff_source, "line")
        self.assertEqual(entry.mode, "exploring")
        platform = standoff_region(Vec3V0(4.5, 68., .5), Vec3V0(.5, 64., .5),
                                   half_extent_blocks=.75, height=StandoffHeight.AT_STAND)
        navigation.goal_surface_status = Mock(side_effect=lambda goal: (
            "available" if goal == platform else "unavailable"
        ))

        now = NOW + 50_000_000
        navigation.runtime.monotonic_ns = lambda: now
        navigation.runtime.observation = observation(2, relative, received=now)
        result = follow.update(now)

        self.assertIs(result.status, KnownWorldFollowStatus.FOLLOWING)
        self.assertEqual(follow.last_standoff_source, "platform")
        self.assertEqual(entry.destination.goal, platform)
        # D170 Reach hands off immediately to direct when the urgent replacement platform is available.
        self.assertEqual(entry.mode, "direct")
        self.assertEqual(navigation.goal, platform)
        self.assertEqual(len(navigation.replace_calls), 1)


class NameplateCornerTests(lost_search.FollowVisionCase):
    def test_simulated_nameplate_requires_player_range_fov_and_no_sneaking(self):
        self.start_scene(replace(lost_search.corner_scene(), target_sneaking=False), move_player=False)
        backend = self.backend
        x, y, z = backend.state.position
        for target, sneaking, entity_type, expected in (
            ((x, y, z + 63.), False, "minecraft:player", True),
            ((x, y, z + 64.), False, "minecraft:player", False),
            ((x, y, z - 5.), False, "minecraft:player", False),
            ((x, y + 10., z + 1.), False, "minecraft:player", False),
            ((x, y, z + 5.), True, "minecraft:player", False),
            ((x, y, z + 5.), False, "minecraft:zombie", False),
        ):
            with self.subTest(target=target, sneaking=sneaking, entity_type=entity_type):
                backend.target_override = target
                backend.target_sneaking = sneaking
                backend.target_entity_type = entity_type
                plates = backend.observation().perception.value.visible_player_nameplates
                self.assertEqual(bool(plates), expected)

    def test_same_opaque_l_corner_with_and_without_sneaking(self):
        corner = lost_search.corner_scene()
        scene = corner.scenario.scene
        solids = scene.solids | {(3, y, 9): lost_search.STONE for y in range(3)}
        scenario = replace(corner.scenario, scene=replace(scene, solids=solids))
        for sneaking in (False, True):
            with self.subTest(sneaking=sneaking):
                spec = replace(corner, scenario=scenario, target_sneaking=sneaking)
                self.start_scene(spec)
                self.run_until(self.settled_with_player, scenario.max_ticks)
                self.assertTrue(any(not row[3] and row[2] == spec.player_path[-1] for row in self.rows))
                self.assertGreater(self.backend.state.position[2], 9.)
                self.assertEqual(self.follow.last_target_source, "direct_vision")
                self.assertEqual(self.follow.target_track_id, self.backend.requested_track_id)
                searching = [row[5] in {"going_to_last_seen", "searching_vantages"} for row in self.rows]
                search_enters = sum(current and not previous
                                    for previous, current in zip([False, *searching], searching))
                if sneaking:
                    self.assertEqual(self.follow.nameplate_update_count, 0)
                    self.assertGreater(search_enters, 0)
                    self.assertGreater(self.follow.reacquired_count, 0)
                else:
                    self.assertGreater(self.follow.nameplate_update_count, 0)
                    self.assertTrue(any(not row[3] and row[7] == "nameplate" for row in self.rows))
                    self.assertEqual(search_enters, 0)
                own = self.backend.state.position
                target = self.backend.player_position()
                print(f"\nnameplate corner sneaking={sneaking}: ticks={self.rows[-1][0]}, "
                      f"nameplate_updates={self.follow.nameplate_update_count}, "
                      f"search_enters={search_enters}, reacquired={self.follow.reacquired_count}, "
                      f"standoff={math.dist(own, target):.2f}")


def demo_scene(layout, *, start=None, target=None, yaw=None, player_path=None):
    demo = SCENE_LAYOUTS[layout]
    blocks = {}
    for command in demo.blocks:
        _, x0, y0, z0, x1, y1, z1, block = command.split()
        blocks.update({cell: block for cell in product(
            range(int(x0), int(x1) + 1), range(int(y0) - 100, int(y1) - 99),
            range(int(z0), int(z1) + 1),
        )})
    if start is None:
        start = (demo.robot.x, demo.robot.y - 100., demo.robot.z)
    if target is None:
        target = (demo.leader.x, demo.leader.y - 100., demo.leader.z)
    path = (target,) if player_path is None else player_path
    scenario = lost_search.Scenario(
        f"demo_{layout}", lost_search.Scene(blocks, ((-12, 12), (-1, 8), (-12, 12))),
        start, path[-1], yaw_degrees=demo.robot.yaw if yaw is None else yaw,
        preload_map=False, max_ticks=320,
    )
    return lost_search.FollowScene(scenario.name, scenario, path)


class DemoNameplateFollowTests(lost_search.FollowVisionCase):
    def start_corner_with_prior_view(self, *, start, target, yaw, prior_position, prior_yaw):
        reset = lost_search.LossVisionBackend.reset

        def reset_after_prior_view(backend, request):
            state = backend.state
            backend.state = replace(state, position=prior_position, yaw_radians=math.radians(prior_yaw))
            try:
                return reset(backend, request)
            finally:
                backend.state = state

        # The reset observation represents what the robot saw on its previous
        # pass. The follow task starts at the current pose with that same map.
        with patch.object(lost_search.LossVisionBackend, "reset", reset_after_prior_view):
            self.start_scene(demo_scene("corner", start=start, target=target, yaw=yaw))

    def start_corner_east_of_wall(self):
        self.start_corner_with_prior_view(
            start=(9.73, 0., 3.54), target=(8.9, 0., 5.9), yaw=79.,
            prior_position=(7.5, 0., .76), prior_yaw=90.,
        )
        self.assertEqual(self.follow.last_target_source, "direct_vision")
        entry = self.follow.reach
        self.assertEqual(entry.mode, "direct")
        return entry

    def observe_target(self, position):
        self.backend.target_override = position
        self.follow.tick(lost_search.PROFILE, self.clock[0] + 500_000_000)
        return self.follow.navigation.session.ingest(self.runtime.observation)

    def test_6070ccde_jump_nameplate_approaches_known_ground_around_corner(self):
        entry = self.start_corner_east_of_wall()
        target = (2.64, 1.001, .76)
        frame = self.observe_target(target)
        self.assertFalse(self.backend.last_player_visible)
        self.assertTrue(self.runtime.observation.perception.value.visible_player_nameplates)
        self.assertIs(frame.world.cell((2, -1, 0)).knowledge, CellKnowledge.BLOCK)
        for y in (0, 1):
            self.assertIs(frame.world.cell((2, y, 0)).knowledge, CellKnowledge.AIR)

        result = self.step()
        self.assertIs(result.state, KnownWorldFollowState.FOLLOWING)
        self.assertEqual(self.follow.last_target_source, "nameplate")
        self.assertEqual(self.follow.last_submitted_stand_position.y, 0.)
        self.assertNotEqual(entry.report.reason, "goal_surface_unavailable")
        revision = entry.revision
        self.observe_target((2.64, .28, .76))
        self.assertIs(self.step().state, KnownWorldFollowState.FOLLOWING)
        self.assertEqual(self.follow.last_target_source, "nameplate")
        self.assertEqual(entry.revision, revision)
        start = self.backend.state.position
        self.run_until(lambda _: math.dist(start, self.backend.state.position) > .5, 24)
        self.assertIsNone(entry.wait_reason)

    def test_airborne_nameplate_with_no_plausible_support_keeps_current_route(self):
        entry = self.start_corner_east_of_wall()
        target = (2.64, 3.001, .76)
        frame = self.observe_target(target)
        self.assertFalse(self.backend.last_player_visible)
        self.assertTrue(self.runtime.observation.perception.value.visible_player_nameplates)
        self.assertIs(frame.world.cell((2, 2, 0)).knowledge, CellKnowledge.AIR)
        revision = entry.revision

        # D170 + Amend 1 §3: airborne horizontal move >= 0.5 blocks reselects on last
        # known floor y=0.0 (never targeting floating y=3.001) without failing navigation.
        result = self.step()
        self.assertIs(result.state, KnownWorldFollowState.FOLLOWING)
        self.assertEqual(entry.revision, revision + 1)
        self.assertEqual(self.follow.last_submitted_stand_position.y, 0.)
        self.assertFalse(entry.report.terminal)

    def test_t1_retreat_prefers_known_expanded_stand_over_wall_backside(self):
        self.start_corner_with_prior_view(
            start=(5.5, 0., 1.5), target=(5.5, 0., -1.), yaw=180.,
            prior_position=(5.5, 0., .5), prior_yaw=0.,
        )
        entry = self.follow.reach
        self.observe_target((5.5, .28, .01))
        self.assertIs(self.follow.update(self.clock[0]).status, KnownWorldFollowStatus.FOLLOWING)
        # D170 + Amend 1 §3: airborne horizontal move (1.01 >= 0.5) reselects immediately on y=0.0.
        self.assertEqual(self.follow.last_submitted_stand_position.y, 0.)
        self.assertIn(self.follow.last_standoff_source, ("line_expanded", "ring"))

        frame = self.observe_target((5.5, 0., .01))
        self.assertTrue(self.backend.last_player_visible)
        own = Vec3V0(*frame.body.position)
        anchor = Vec3V0(5.5, 0., .01)
        rel = Vec3V0(anchor.x - own.x, anchor.y - own.y, anchor.z - own.z)
        _, line = standoff_goal(own, rel, distance_blocks=self.follow.stand_distance_blocks,
                                half_extent_blocks=self.follow.arrival_half_extent_blocks,
                                height=StandoffHeight.AT_STAND)
        _, expanded = standoff_goal(own, rel, distance_blocks=self.follow.stand_distance_blocks,
                                    half_extent_blocks=1., height=StandoffHeight.AT_STAND)
        self.assertGreater(line.region.max_z, 3.)
        self.assertIs(frame.world.cell((5, 0, 2)).knowledge, CellKnowledge.BLOCK)
        self.assertIs(frame.world.cell((5, 0, 3)).knowledge, CellKnowledge.UNKNOWN)
        self.assertEqual(entry.navigation.goal_surface_status(line), "needs_information")
        self.assertEqual(entry.navigation.goal_surface_status(expanded), "available")

        self.assertIs(self.step().state, KnownWorldFollowState.FOLLOWING)
        self.assertIn(self.follow.last_standoff_source, ("line_expanded", "ring"))
        for _ in range(8):
            self.assertIs(self.step().state, KnownWorldFollowState.FOLLOWING)
            self.assertEqual(entry.mode, "direct")
            self.assertNotEqual(entry.report.reason, "no_route_within_complete_scope")

    def test_terminal_direct_navigation_releases_without_ticking_failed_driver(self):
        entry = self.start_corner_east_of_wall()
        navigation = entry.navigation
        unavailable = standoff_region(
            Vec3V0(2.64, 1.001, .76), self.runtime.observation.self_state.value.position,
            half_extent_blocks=.75, height=StandoffHeight.AT_STAND,
        )
        self.assertEqual(navigation.goal_surface_status(unavailable), "unavailable")
        self.assertTrue(navigation.replace_goal(navigation.goal_id, entry.revision + 1,
                                                unavailable, self.clock[0]))
        self.assertIs(navigation.state, RuntimeNavigationDriverState.FAILED)
        self.assertEqual(entry.report.reason, "goal_surface_unavailable")

        deadline = self.clock[0] + 500_000_000
        prepared = entry.prepare(lost_search.PROFILE, deadline, self.follow.gaze)
        self.assertEqual(prepared.reason, "waiting")
        self.assertIs(entry.status, ReachStatus.UNREACHABLE)
        self.assertIsNone(navigation.source)
        entry.discard()

    def test_revision_that_ends_navigation_enters_unreachable_wait_and_releases(self):
        entry = self.start_corner_east_of_wall()
        # Stand target once on y=1.0 (a known block) so TargetTrack's last ground_y=1.0,
        # then move to (2.64, 1.001, .76) over known air: StandPolicy targets y=1.0 and
        # the real session rejects the accepted revision with goal_surface_unavailable.
        self.backend.scene.solids[(7, 0, 3)] = "minecraft:stone"
        self.backend._build_truth()
        self.observe_target((7.5, 1., 3.5))
        self.follow.update(self.clock[0])
        self.assertEqual(self.follow.track.estimate.ground_y, 1.)
        self.observe_target((2.64, 1.001, .76))
        navigation = entry.navigation
        revision = entry.revision
        # Let the surface precheck succeed and exercise the real session's
        # failure on the accepted revision.
        with patch.object(navigation, "goal_surface_status", return_value="available"):
            self.follow.update(self.clock[0])

        self.assertEqual(entry.report.reason, "goal_surface_unavailable")
        self.assertEqual(entry.revision, revision + 1)
        self.assertEqual(entry.revision, navigation.goal_revision)
        self.follow.tick(lost_search.PROFILE, self.clock[0] + 500_000_000)
        self.assertIs(entry.status, ReachStatus.UNREACHABLE)
        self.assertIsNone(navigation.source)

    def start_flat_follow_before_standoff_air_is_seen(
        self, initial_target, settled_target, *, begin_exploring=False,
    ):
        hidden_air = (0, 0, 3)
        observe_blocks_and_air = lost_search.LossVisionBackend._observe_blocks_and_air
        observation = lost_search.LossVisionBackend.observation

        def observe_with_delayed_air(backend, air_positions):
            blocks, air = observe_blocks_and_air(backend, air_positions)
            visible = backend.visible_air_cells
            offset = tuple(cell - origin for cell, origin in zip(hidden_air, visible.origin))
            backend.visible_air_cells = replace(
                visible, offsets=tuple(cell for cell in visible.offsets if cell != offset),
            )
            backend._reported_visual_air.discard(hidden_air)
            backend._reported_air.discard(hidden_air)
            return ([block for block in blocks if block.position != hidden_air],
                    [result for result in air if tuple(result["position"]) != hidden_air])

        def observe_with_interpolated_target(backend, **kwargs):
            snapshot = observation(backend, **kwargs)
            tracked = snapshot.tracked_entity
            # Fabric can report grounded while the remote position still interpolates.
            return replace(snapshot, tracked_entity=replace(
                tracked, value=replace(tracked.value, is_on_ground=True),
            ))

        with (
            patch.object(lost_search.LossVisionBackend, "_observe_blocks_and_air",
                         observe_with_delayed_air),
            patch.object(lost_search.LossVisionBackend, "observation",
                         observe_with_interpolated_target),
        ):
            spec = demo_scene("flat", player_path=(initial_target, settled_target))
            self.start_scene(spec, move_player=False)
            if begin_exploring:
                self.step()

    def test_demo_flat_replaces_failed_held_destination_as_target_settles(self):
        initial_target = (.5, .44, 5.5)
        settled_target = (.5, 0., 5.61)
        self.start_flat_follow_before_standoff_air_is_seen(initial_target, settled_target,
                                                          begin_exploring=True)
        entry = self.follow.reach
        self.assertEqual(entry.mode, "exploring")
        navigation = entry.navigation
        held = navigation.goal
        self.assertEqual(entry._decisions.goal, held)
        self.assertAlmostEqual(held.region.min_y, .34)
        self.assertAlmostEqual(held.region.max_y, .54)
        frame = navigation.session.ingest(self.runtime.observation)
        self.assertIs(frame.world.cell((0, 0, 3)).knowledge, CellKnowledge.UNKNOWN)
        self.assertEqual(navigation.goal_surface_status(held), "needs_information")

        frame = self.observe_target(settled_target)
        self.assertIs(frame.world.cell((0, 0, 3)).knowledge, CellKnowledge.AIR)
        self.assertIs(navigation.session.report.planning_policy, GoalPlanningPolicy.FOLLOW_ROUTE_ADVICE)
        self.assertFalse(navigation.session.report.terminal)
        self.assertEqual(navigation.goal_surface_status(held), "unavailable")

        self.assertIs(self.follow.update(self.clock[0]).state, KnownWorldFollowState.FOLLOWING)
        latest = entry.destination.goal
        self.assertEqual((latest.region.min_y, latest.region.max_y), (-.1, .1))
        self.assertEqual(navigation.goal_surface_status(latest), "available")
        self.assertLessEqual(math.dist(initial_target, settled_target),
                             EXPLORATION_DESTINATION_HOLD_BLOCKS)
        # D170 Reach hands off immediately to direct when the urgent replacement is already available.
        self.assertEqual(entry.mode, "direct")
        self.assertIsNone(entry.wait_reason)
        self.assertTrue(any(item["reason"] == "destination_known"
                            for item in entry.destination_log))
        self.assertEqual(entry.diagnostics()["generation"], 0)
        self.assertIs(entry.navigation, navigation)
        self.assertEqual(entry.navigation.goal, latest)

        self.follow.tick(lost_search.PROFILE, self.clock[0] + 500_000_000)
        self.assertIsNone(entry.wait_reason)
        distance = math.dist(self.backend.state.position, settled_target)
        self.run_until(lambda _: math.dist(self.backend.state.position, settled_target)
                       < distance - .25, 20)
        self.assertIsNone(entry.wait_reason)

    def test_blocked_follow_rebuilds_when_target_settles_to_standable_ground(self):
        initial_target = (.5, .44, 5.5)
        settled_target = (.5, 0., 5.61)
        self.start_flat_follow_before_standoff_air_is_seen(initial_target, settled_target)
        entry = self.follow.reach
        navigation = entry.navigation
        self.assertEqual(entry.submitted.anchor, Vec3V0(*initial_target))

        # Let navigation fail on the unstandable elevated goal, then follow rebuilds on settled ground.
        self.backend.target_override = settled_target
        navigation.tick(lost_search.PROFILE, self.clock[0] + 500_000_000)
        navigation.session.ingest(self.runtime.observation)
        self.assertTrue(entry.report.terminal)
        self.assertEqual(entry.report.reason, "goal_surface_unavailable")
        self.assertTrue(self.backend.last_player_visible)

        self.step()
        self.step()
        self.assertIsNot(entry.navigation.session, navigation.session)
        self.assertEqual(entry.submitted.anchor, Vec3V0(*settled_target))
        self.run_until(self.settled_with_player, 120)

    def test_blocked_follow_rebuilds_when_target_lands_without_moving(self):
        target = (.5, 0., 5.5)
        grounded = False
        observation = lost_search.LossVisionBackend.observation

        def observe_target_grounding(backend, **kwargs):
            snapshot = observation(backend, **kwargs)
            tracked = snapshot.tracked_entity
            return replace(snapshot, tracked_entity=replace(
                tracked, value=replace(tracked.value, is_on_ground=grounded),
            ))

        with patch.object(lost_search.LossVisionBackend, "observation", observe_target_grounding):
            self.start_scene(demo_scene("flat", target=target), move_player=False)
            entry = self.follow.reach
            navigation = entry.navigation
            unavailable = standoff_region(
                Vec3V0(.5, .44, 3.), self.runtime.observation.self_state.value.position,
                half_extent_blocks=.5, height=StandoffHeight.AT_STAND,
            )
            self.assertEqual(navigation.goal_surface_status(unavailable), "unavailable")
            self.assertTrue(navigation.replace_goal(navigation.goal_id, entry.revision + 1,
                                                    unavailable, self.clock[0]))
            self.assertEqual(entry.report.reason, "goal_surface_unavailable")
            self.follow.tick(lost_search.PROFILE, self.clock[0] + 500_000_000)
            self.assertIs(entry.status, ReachStatus.UNREACHABLE)
            self.assertIsNone(navigation.source)

            grounded = True
            self.follow.tick(lost_search.PROFILE, self.clock[0] + 500_000_000)
            self.follow.update(self.clock[0])
            self.assertIsNot(entry.navigation.session, navigation.session)
            self.run_until(self.settled_with_player, 120)

    def settle(self, label):
        self.run_until(self.settled_with_player, self.backend.follow_scene.scenario.max_ticks)
        own = self.backend.state.position
        self.assertEqual(self.follow.last_target_source, "direct_vision")
        self.assertEqual(self.follow.stand.spec.stand_distance_blocks, 2.5)
        print(f"\n{label}: ticks={len(self.rows)}, feet_y={own[1]:.2f}, "
              f"standoff={math.dist(own, self.backend.player_position()):.2f}, "
              f"nameplate_frames={self.follow.nameplate_update_count}, "
              f"first_direct_tick={next(row[0] for row in self.rows if row[7] == 'direct_vision')}")

    def test_demo_corner_rounds_the_wall_and_restores_direct_standoff(self):
        for start, target, yaw in (
            ((.5, 0., .5), (3.5, 0., 3.5), -45.),
            ((1., 0., 5.5), (4.5, 0., 5.5), -90.),
        ):
            with self.subTest(start=start, target=target):
                self.start_scene(demo_scene("corner", start=start, target=target, yaw=yaw))
                self.assertEqual(self.follow.last_target_source, "nameplate")
                self.settle(f"demo corner {start} -> {target}")
                x, _, z = self.backend.state.position
                self.assertTrue(x > 3. or z > 9.)

    def test_demo_corner_sneaking_uses_lost_target_search(self):
        path = ((1.5, 0., 7.5), (1.5, 0., 9.5), (4.5, 0., 9.5), (4.5, 0., 5.5))
        spec = demo_scene("corner", player_path=path)
        self.start_scene(replace(spec, target_sneaking=True, player_speed=.24))
        self.settle("demo corner sneaking")
        self.assertEqual(self.follow.nameplate_update_count, 0)
        self.assertTrue(any(row[5] == "going_to_last_seen" for row in self.rows))
        self.assertEqual(self.follow.reacquired_count, 1)

    def test_demo_stairs_nameplate_reaches_the_second_floor(self):
        # The live demo's acquisition sweep looks up from the default spawn.
        self.start_scene(demo_scene("stairs", yaw=0.), pitch=-60.)
        self.assertEqual(self.follow.last_target_source, "nameplate")
        self.settle("demo stairs stationary")
        self.assertEqual(self.backend.state.position[1], 4.)

    def test_demo_stairs_keeps_upper_platform_through_airborne_direct_vision(self):
        spec = demo_scene("stairs", yaw=0.)
        self.start_scene(spec, pitch=-60.)
        self.assertEqual(self.follow.last_target_source, "nameplate")
        entry = self.follow.reach
        target_y = spec.player_path[-1][1]
        ascent_treads = set()
        apex_direct_vision = False

        for _ in range(spec.scenario.max_ticks):
            own = self.backend.state
            own_y = own.position[1]
            near_airborne = not own.on_ground and abs(own_y - target_y) <= .6
            session = self.follow.navigation.session
            action_kind = session.diagnostics.action_kind if near_airborne else None
            result = self.step()
            if own.on_ground and 0. < own_y < target_y:
                ascent_treads.add(own_y)
            if not own.on_ground or own_y < target_y:
                self.assertFalse(any(
                    transition["direction"] == "exploring->direct"
                    and transition["reason"] == "standoff_changed"
                    for transition in entry.mode_transitions
                ), self.rows[-4:])
                if (near_airborne and action_kind == "JumpUpSegment" and self.rows[-1][3]
                        and self.follow.last_target_source == "direct_vision"):
                    apex_direct_vision = True
            if self.settled_with_player(result):
                break
        else:
            self.fail(f"stairs follow did not settle: {self.rows[-12:]}")
        self.assertEqual(ascent_treads, {1., 2., 3.})
        self.assertTrue(apex_direct_vision)
        self.assertTrue(self.backend.state.on_ground)
        self.assertEqual(self.backend.state.position[1], target_y)
        self.assertIn(self.follow.last_standoff_source, ("trail", "line", "line_expanded", "ring"))
        self.assertEqual(self.follow.stand.spec.stand_distance_blocks, 2.5)
        settled_position = self.backend.state.position
        for _ in range(12):
            self.assertTrue(self.settled_with_player(self.step()), self.rows[-4:])
        self.assertLess(math.dist(self.backend.state.position, settled_position), .05)
        vx, _, vz = self.backend.state.velocity_blocks_per_tick
        self.assertLess(math.hypot(vx, vz), .005)

    def test_demo_stairs_looks_at_unknown_neighbors_before_moving(self):
        # The scene is simulated 100 blocks below the Fabric layout.
        neighbors = {(-2, -1, 5), (-1, -1, 4), (-1, -1, 6), (0, 0, 5)}
        observe = lost_search.LossVisionBackend._observe_blocks_and_air

        def observe_from_stairs(backend, air_positions):
            blocks, air = observe(backend, air_positions)
            if backend.sequence == 0 or backend.state.pitch_radians < math.radians(-30.):
                visible = backend.visible_air_cells
                offsets = {tuple(cell[i] - visible.origin[i] for i in range(3)) for cell in neighbors}
                backend.visible_air_cells = replace(
                    visible, offsets=tuple(offset for offset in visible.offsets if offset not in offsets),
                )
                backend._reported_visual_air.difference_update(neighbors)
                blocks = [block for block in blocks if block.position not in neighbors]
                air = [result for result in air if tuple(result["position"]) not in neighbors]
            return blocks, air

        with patch.object(lost_search.LossVisionBackend, "_observe_blocks_and_air", observe_from_stairs):
            self.start_scene(demo_scene("stairs", yaw=0.), pitch=-60.)
            self.assertEqual(self.follow.last_target_source, "nameplate")
            frame = self.runtime.navigation_observation_adapter.latest_frame
            self.assertEqual({frame.world.cell(cell).knowledge for cell in neighbors},
                             {CellKnowledge.UNKNOWN})
            entry = self.follow.reach
            revision = entry.revision
            self.run_until(
                lambda _: entry._decisions is not None and entry._decisions.view is not None
                and any(cell in neighbors for cell, _ in entry._decisions.view.questions), 10,
            )
            self.assertIs(entry.report.planning_policy, GoalPlanningPolicy.FOLLOW_ROUTE_ADVICE)
            self.assertEqual(entry.revision, revision)
            self.assertGreater(math.degrees(self.backend.state.pitch_radians), -30.)
            decisions = entry._decisions
            start = frame.body.position
            self.run_until(lambda _: math.dist(self.backend.state.position, start) > .25, 25)
            self.assertFalse(decisions.exclusion_events)
            self.settle("demo stairs with unknown neighbors")
            self.assertEqual(self.backend.state.position[1], 4.)

    def test_demo_stairs_sneaking_search_keeps_the_second_floor_destination(self):
        self.start_scene(demo_scene("stairs", yaw=0.), pitch=-60.)
        self.assertEqual(self.follow.last_target_source, "nameplate")
        self.backend.target_sneaking = True
        result = self.run_until(
            lambda result: result.status is KnownWorldFollowStatus.SEARCHING_LAST_SEEN, 50,
        )
        self.assertEqual(result.submitted_target_position, Vec3V0(-.5, 4., 6.5))
        print(f"\ndemo stairs sneaking: search_tick={len(self.rows)}, search_y=4.00")

    def test_demo_stairs_visible_edge_reaches_the_second_floor(self):
        spec = demo_scene("stairs", start=(1.5, 0., 1.5), target=(4.4, 4., 4.6), yaw=-43.)
        self.start_scene(spec, pitch=-34.)
        self.assertEqual(self.follow.last_target_source, "direct_vision")
        self.settle("demo stairs visible edge")
        self.assertEqual(self.backend.state.position[1], 4.)

    def test_demo_stairs_nameplate_to_direct_vision_at_second_floor_edges(self):
        def settled_safely(result):
            self.assertIsNot(result.state, KnownWorldFollowState.ENDED, self.rows[-12:])
            entry = self.follow.reach
            self.assertNotEqual(entry.wait_reason, "task_recovery_rate_exhausted")
            self.assertNotEqual(entry.report.reason, "task_recovery_rate_exhausted")
            return self.settled_with_player(result)

        for target in ((2.5, 4., 5.5), (4.5, 4., 5.5), (5.5, 4., 4.5)):
            with self.subTest(target=target):
                spec = demo_scene("stairs", start=(-.5, 0., 5.5), target=target, yaw=-90.)
                self.start_scene(spec)
                self.assertEqual(self.follow.last_target_source, "nameplate")
                self.run_until(settled_safely, spec.scenario.max_ticks)
                self.assertEqual(self.follow.last_target_source, "direct_vision")
                self.assertEqual(self.backend.state.position[1], 4.)

    def test_demo_stairs_holds_platform_when_cliff_air_at_stand_height_is_unknown(self):
        observe = lost_search.LossVisionBackend._observe_blocks_and_air

        def delay_cliff_air(backend, air_positions):
            blocks, air = observe(backend, air_positions)
            if not reveal_air:
                def masked(cell):
                    return cell[1] == 4 and cell[2] < 4

                visible = backend.visible_air_cells
                backend.visible_air_cells = replace(visible, offsets=tuple(
                    offset for offset in visible.offsets
                    if not masked(tuple(origin + delta for origin, delta in zip(visible.origin, offset)))
                ))
                for reported in (backend._reported_air, backend._reported_visual_air):
                    reported.difference_update(tuple(cell for cell in reported if masked(cell)))
                blocks = [block for block in blocks if not masked(block.position)]
                air = [result for result in air if not masked(result["position"])]
            return blocks, air

        for target in ((2.5, 4., 5.5), (4.5, 4., 5.5)):
            with (self.subTest(target=target), patch.object(
                lost_search.LossVisionBackend, "_observe_blocks_and_air", delay_cliff_air,
            )):
                reveal_air = False
                spec = demo_scene("stairs", target=target)
                self.start_scene(spec)
                self.assertEqual(self.follow.last_target_source, "nameplate")
                entry = self.follow.reach
                checked_promotion = False

                def settled_safely(result):
                    nonlocal checked_promotion, reveal_air
                    self.assertIsNot(result.state, KnownWorldFollowState.ENDED, self.rows[-12:])
                    self.assertNotIn(entry.status, WAITING_STATUSES, self.rows[-12:])
                    self.assertNotEqual(entry.wait_reason, "search_timeout", self.rows[-12:])
                    if not checked_promotion and self.follow.last_target_source == "direct_vision":
                        own = self.rows[-1][1]
                        distance_spec = self.follow.stand.spec
                        _, line = standoff_goal(
                            Vec3V0(*own), Vec3V0(*(end - start for start, end in zip(own, target))),
                            distance_blocks=distance_spec.stand_distance_blocks,
                            half_extent_blocks=distance_spec.arrival_half_extent_blocks,
                            height=StandoffHeight.AT_STAND,
                        )
                        region = line.region
                        columns = tuple(product(
                            range(math.floor(region.min_x), math.floor(region.max_x) + 1),
                            range(math.floor(region.min_z), math.floor(region.max_z) + 1),
                        ))
                        world = self.runtime.navigation_observation_adapter.latest_frame.world
                        self.assertEqual({world.cell((x, 3, z)).knowledge for x, z in columns},
                                         {CellKnowledge.AIR}, (columns, self.rows[-12:]))
                        self.assertEqual({world.cell((x, 4, z)).knowledge for x, z in columns},
                                         {CellKnowledge.UNKNOWN}, (columns, self.rows[-12:]))
                        self.assertEqual(entry.navigation.goal_surface_status(line), "needs_information")
                        checked_promotion = True
                    if checked_promotion and self.backend.state.position[1] > 0.:
                        reveal_air = True
                    return self.settled_with_player(result)

                self.run_until(settled_safely, spec.scenario.max_ticks)
                self.assertTrue(checked_promotion)
                self.assertEqual(self.backend.state.position[1], 4.)

    def test_demo_stairs_replaces_the_unsupported_west_standoff(self):
        for z, yaw in ((6.5, -90.), (7.5, -104.)):
            with self.subTest(z=z):
                self.assert_demo_stairs_west_standoff(z, yaw)

    def assert_demo_stairs_west_standoff(self, z, yaw):
        spec = demo_scene("stairs", start=(-4.5, 0., z), target=(-.5, 4., 6.5), yaw=yaw)
        west_air = set(product(range(-5, -2), range(1, 5), range(5, 10)))
        support = (-3, 3, math.floor(z))
        reveal_air = False
        observe = lost_search.LossVisionBackend._observe_blocks_and_air

        def observe_delayed_west_air(backend, air_positions):
            blocks, air = observe(backend, air_positions)
            if not reveal_air:
                visible = backend.visible_air_cells
                offsets = {tuple(cell[i] - visible.origin[i] for i in range(3)) for cell in west_air}
                backend.visible_air_cells = replace(
                    visible, offsets=tuple(offset for offset in visible.offsets if offset not in offsets),
                )
                backend._reported_air.difference_update(west_air)
                backend._reported_visual_air.difference_update(west_air)
                blocks = [block for block in blocks if block.position not in west_air]
                air = [result for result in air if tuple(result["position"]) not in west_air]
            return blocks, air

        with patch.object(lost_search.LossVisionBackend, "_observe_blocks_and_air", observe_delayed_west_air):
            self.start_scene(spec, pitch=-43.)
            entry = self.follow.reach
            self.assertEqual(self.follow.last_target_source, "direct_vision")
            own = Vec3V0(-4.5, 0., z)
            target = Vec3V0(-.5, 4., 6.5)
            _, west_line = standoff_goal(
                own, Vec3V0(target.x - own.x, target.y - own.y, target.z - own.z),
                distance_blocks=self.follow.stand_distance_blocks,
                half_extent_blocks=self.follow.arrival_half_extent_blocks,
                height=StandoffHeight.AT_STAND,
            )
            frame = self.runtime.navigation_observation_adapter.latest_frame
            self.assertIs(frame.world.cell(support).knowledge, CellKnowledge.UNKNOWN)
            self.assertEqual(entry.navigation.goal_surface_status(west_line), "needs_information")

            reveal_air = True
            self.run_until(lambda _: self.runtime.navigation_observation_adapter.latest_frame
                           .world.cell(support).knowledge is CellKnowledge.AIR, 15)
            self.assertEqual(entry.navigation.goal_surface_status(west_line), "unavailable")
            self.assertNotEqual(entry.report.reason, "goal_surface_unavailable")
            self.settle(f"demo stairs west standoff at z={z}")
            self.assertEqual(self.backend.state.position[1], 4.)
            self.assertIsNone(entry.wait_reason)

    def test_demo_stairs_moving_ascent(self):
        # Script grounded samples on each tread and airborne samples between them.
        path = ((5.5, 0., -1.5), (5.5, 0., .55), *(
            (5.5, float(y), z) for y in range(1, 5) for z in (y + .05, y + .55)
        ), (5.5, 4., 8.5))
        spec = demo_scene("stairs", start=(5.5, 0., -5.5), yaw=0., player_path=path)
        self.start_scene(replace(spec, player_speed=.17))
        self.assertEqual(self.follow.last_target_source, "direct_vision")
        fallback_reasons = Counter()
        far_stops = []
        for _ in range(spec.scenario.max_ticks):
            result = self.step()
            vel = self.backend.state.velocity_blocks_per_tick
            target = self.backend.player_position()
            own = self.backend.state.position
            far_stops.append(math.dist(own, target) > 3.5 and math.hypot(vel[0], vel[2]) <= .005)
            fallback_reasons[self.follow.motion_static_fallback_reason] += 1
            if self.settled_with_player(result) or result.state is KnownWorldFollowState.ENDED:
                break
        stop_events = sum(current and not previous
                          for previous, current in zip([False, *far_stops], far_stops))
        print(f"\ndemo stairs moving: ticks={len(self.rows)}, stops_while_far={stop_events} "
              f"({sum(far_stops)} frames), trail_short={fallback_reasons['trail_short']}")
        self.assertTrue(self.settled_with_player(result), self.rows[-12:])
        self.assertTrue(any(row[3] and 0. < row[2][1] < 4. for row in self.rows))

    def test_demo_corner_sealed_player_waits_and_resumes_when_doorway_opens(self):
        spec = demo_scene("corner", start=(1., 0., 5.5), target=(5.5, 0., 8.5), yaw=-60.)
        scene = spec.scenario.scene
        enclosure = {(x, y, z): lost_search.STONE
                     for x, y, z in product(range(3, 9), range(4), range(4, 12))
                     if x in {3, 8} or z in {4, 11} or y == 3}
        scenario = replace(spec.scenario, scene=replace(scene, solids=scene.solids | enclosure))
        self.start_scene(replace(spec, scenario=scenario))
        self.assertEqual(self.follow.last_target_source, "nameplate")
        self.wait_for_blocked_follow(scenario.max_ticks)
        self.assertFalse(any(row[3] for row in self.rows))

        def inside_room(position):
            x, _, z = position
            return 4. <= x < 8. and 5. <= z < 11.

        self.assertFalse(any(inside_room(row[1]) for row in self.rows))
        failed_session = self.follow.navigation.session
        self.backend.perturbations.world_edits[self.backend.movement_tick + 1] = {
            (5, y, 4): None for y in (0, 1)
        }
        self.run_until(self.settled_with_player, scenario.max_ticks)
        self.assertIsNot(self.follow.navigation.session, failed_session)
        self.assertTrue(inside_room(self.backend.state.position))

    def wait_for_blocked_follow(self, max_ticks):
        self.run_until(lambda result: result.status is KnownWorldFollowStatus.WAITING_FOR_ROUTE
                       and self.follow.navigation.source is None, max_ticks)
        session = self.follow.navigation.session
        revision = self.follow.revision
        searches = len(self.search.submissions)
        for _ in range(20):
            self.assertIs(self.step().status, KnownWorldFollowStatus.WAITING_FOR_ROUTE)
            self.assertIsNone(self.follow.navigation.source)
            self.assertEqual(self.backend.applied[-1], MovementV1())
        self.assertIs(self.follow.navigation.session, session)
        self.assertEqual(self.follow.revision, revision)
        self.assertEqual(len(self.search.submissions), searches)

    def test_unreachable_high_wall_resumes_when_player_returns_to_ground(self):
        with patch.object(KnownWorldFollowDriver, "start", autospec=True,
                          side_effect=KnownWorldFollowDriver.start) as start:
            self.start_high_wall_follow()
            self.backend.target_override = (.5, 4., 8.5)
            self.wait_for_blocked_follow(220)
            self.assertEqual(self.backend.state.position[1], 0.)
            failed_session = self.follow.navigation.session
            self.backend.target_override = None
            self.run_until(self.settled_with_player, 160)
            self.assertIsNot(self.follow.navigation.session, failed_session)
        start.assert_called_once()

    def test_cancel_blocked_follow_releases_immediately(self):
        self.start_high_wall_follow()
        self.backend.target_override = (.5, 4., 8.5)
        self.wait_for_blocked_follow(220)
        result = self.follow.cancel()
        self.assertIs(result.status, KnownWorldFollowStatus.CANCELLED)
        self.assertIs(result.state, KnownWorldFollowState.ENDED)
        self.assertIsNone(self.follow.blocked_reason)
        self.assertFalse(self.sources)

    def start_high_wall_follow(self):
        spec = demo_scene("flat", target=(.5, 0., 6.5))
        scene = spec.scenario.scene
        wall = {(x, y, 8): lost_search.STONE for x, y in product(range(-3, 4), range(4))}
        scenario = replace(spec.scenario, scene=replace(scene, solids=scene.solids | wall))
        self.start_scene(replace(spec, scenario=scenario))

    def test_flat_knockback_recovers_with_the_same_navigation_owner(self):
        self.start_scene(demo_scene("flat", target=(.5, 0., 10.5)))
        self.advance_to_knockback()
        navigation = self.follow.navigation
        self.hit_following_robot((0., 1., .38))
        self.assertGreaterEqual(self.follow.external_motion_events, 1)
        self.settle_after_knockback()
        self.assertIs(self.follow.navigation, navigation)
        self.assertGreaterEqual(self.follow.continuous_recoveries_completed, 1)
        self.assertEqual(self.follow.external_recoveries_completed, 0)

    def test_ledge_knockback_hands_off_and_resumes_following(self):
        spec = demo_scene("flat", start=(.5, 1., .5), target=(.5, 1., 10.5))
        scene = spec.scenario.scene
        ledge = {(x, 0, z): lost_search.STONE for x, z in product(range(3), range(-3, 12))}
        scenario = replace(spec.scenario, scene=replace(scene, solids=scene.solids | ledge))
        self.start_scene(replace(spec, scenario=scenario), pitch=10.)
        self.advance_to_knockback()
        navigation = self.follow.navigation
        self.hit_following_robot((-1., 0., .45))
        self.assertEqual(self.follow.external_motion_events, 1)
        self.assertIsNone(navigation.source)
        self.assertIn("external-motion-recovery", self.sources.values())
        self.settle_after_knockback()
        self.assertIsNot(self.follow.navigation, navigation)
        self.assertGreaterEqual(self.follow.external_recoveries_completed, 1)

    def advance_to_knockback(self):
        self.run_until(lambda _: self.backend.state.velocity_blocks_per_tick[2] > .12, 80)
        for _ in range(4):
            self.step()

    def hit_following_robot(self, knockback):
        tick = self.backend.movement_tick + 1
        self.backend.perturbations.knockbacks[tick] = knockback
        self.backend.perturbations.report_hurt_animation = True
        advance = self.backend.advance

        def advance_with_hit(*args, **kwargs):
            advance(*args, **kwargs)
            if self.backend.movement_tick == tick:
                self.backend.apply_damage(2.)

        with patch.object(self.backend, "advance", side_effect=advance_with_hit):
            self.step(expected_damage=2.)

    def settle_after_knockback(self):
        for _ in range(160):
            result = self.step(expected_damage=2.)
            self.assertIsNot(result.state, KnownWorldFollowState.ENDED)
            if self.settled_with_player(result):
                return
        self.fail(self.rows[-12:])


class NameplateMeleeTests(unittest.TestCase):
    def test_nameplate_only_gives_no_moving_melee_attack_permission(self):
        class NameplateOnlyBackend(MeleeBackend):
            def observation(self):
                snapshot = super().observation()
                snapshot = replace(snapshot, tracked_entity=ObservationGroupV2.missing(
                    snapshot.world_time_ticks.value, "client_registered_entity", "entity_unavailable",
                ))
                return with_nameplates(snapshot, nameplate(self.track, (0., 0., self.distance)))

        clock = [NOW]
        backend = NameplateOnlyBackend(clock)
        backend.track = TRACK
        backend.visible = backend.targeted = False
        runtime = PlayerRuntimeV1(backend, _RecordingTrace(), lambda: clock[0])
        self.addCleanup(runtime.close)
        self.assertTrue(runtime.reset(ResetRequestV0(
            "reset", "episode-1", "test", 1, 5_000_000_000,
        )).succeeded)
        self.assertEqual(visible_entities(runtime.observation), ())
        self.assertEqual(runtime.observation.perception.value.visible_player_nameplates[0].track_id, TRACK)
        session = real_melee_session(runtime, clock)
        self.addCleanup(session.close)
        driver = MovingMeleeDriver(runtime, session, clock_ns=lambda: clock[0])
        driver.start(CombatTargetV1("melee-task", "melee-goal", 1, "episode-1", TRACK), clock[0])
        for _ in range(12):
            if driver.report.terminal:
                break
            driver.tick(BehaviorProfileV0(), clock[0] + 2_000_000_000)
            self.assertIsNone(driver.strike_driver)
        self.assertEqual(driver.report.attack_submissions, 0)
        self.assertFalse(any(isinstance(action.operation, AttackEntityV1) for action in backend.actions))
