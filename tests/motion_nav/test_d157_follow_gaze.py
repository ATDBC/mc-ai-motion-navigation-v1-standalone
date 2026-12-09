"""Target gaze uses the same legal view and input arbitration as following."""
from __future__ import annotations

from dataclasses import dataclass, replace
import math
import unittest
from unittest.mock import patch

from mc2p.contracts.action_v1 import LookV1, MovementV1
from mc2p.contracts.behavior import BehaviorProfileV0
from mc2p.contracts.common import ContractViolation
from mc2p.contracts.intent_source import ControlFrameProposalV1
from mc2p.contracts.observation import Vec3V0
from mc2p.contracts.observation_request_v3 import ObservationRequestV3
from mc2p.contracts.reset import ResetRequestV0
from mc2p.motion_nav.action_route import JumpUpSegment, WalkSegment
from mc2p.motion_nav.navigation_session import (
    NavigationSession, NavigationSessionProfiles,
)
from mc2p.runtime.player_runtime_v1 import PlayerRuntimeV1
from mc2p.skills.entity_frame import EntityFrame
from mc2p.skills.gaze_arbiter import GazeArbiter, GazeKind
from mc2p.skills.interaction_selection import (
    InteractionDependencies, InteractionRequest, InteractionSelection, InteractionTask,
    select_interaction,
)
from mc2p.skills.known_world_follow_driver import KnownWorldFollowState, KnownWorldFollowStatus
from mc2p.skills.navigation_session_driver import RuntimeNavigationDriver
from mc2p.skills.reach import Destination, Reach
from mc2p.skills.standoff import StandoffHeight, standoff_goal
from mc2p.skills.target_gaze import target_gaze_angles
from tests.motion_nav.test_exploration_driver import _corner
from tests.motion_nav.test_known_world_follow_driver import FollowBackend
from tests.sim.approach_follow_scenes import (
    FixedDelaySearchWorker, TRACK_ID, FollowScene, FollowingVisionBackend,
    _motion_delivery_barrier,
)
from tests.sim.backend import SLAB_ID, Scene
from tests.sim.c1_melee_jump import build_jump_case
from tests.sim.explore_runner import complete_truth_halo
from tests.sim.native_vision import NativeVisionBackend
from tests.sim.runner import CONFIG, InlineMotionWorker, InlinePlannerWorker, Scenario, seed_memory
from tests.test_player_runtime import _RecordingTrace, _task


PROFILE = BehaviorProfileV0()
START = (.5, 0., .5)
STONE = "minecraft:stone"


def flat_visible_turn():
    path = ((.5, 0., 4.5), (.5, 0., 10.5), (8.5, 0., 10.5))
    return FollowScene("1_flat_visible_turn", Scenario(
        "1_flat_visible_turn", Scene({}, ((-4, 12), (-1, 5), (-4, 15))),
        START, path[-1], max_ticks=105), path, player_speed=.22)


def same_xz_stairs():
    # Raise the leading edge of the player's box to each half-step's height
    # before it reaches the step. The glass return keeps the upper turn visible.
    ascent = tuple((.5, .5 * (z - 3), z - .3) for z in range(4, 10))
    path = ((.5, 0., 3.5), *ascent, (.5, 3., 9.5), (.5, 3., 11.5),
            (2.5, 3., 11.5), (2.5, 3., .5), (.5, 3., .5))
    blocks = {(x, 2, z): "minecraft:glass"
              for x in range(-1, 6) for z in range(-1, 13)
              if z >= 9 or x >= 2 or z <= 1}
    for z in range(4, 9):
        half_steps = z - 3
        for x in (-1, 0, 1):
            blocks[x, (half_steps - 1) // 2, z] = SLAB_ID if half_steps % 2 else STONE
    return FollowScene("same_xz_stairs", Scenario(
        "same_xz_stairs", Scene(blocks, ((-4, 8), (-1, 8), (-4, 15))),
        START, path[-1], max_ticks=98), path, player_speed=.26)


def jump_up_platform():
    target = (2.5, 1., 9.5)
    blocks = {(x, 0, z): STONE for x in range(-4, 6) for z in range(6, 14)}
    return FollowScene("jump_up_platform", Scenario(
        "jump_up_platform", Scene(blocks, ((-5, 6), (-1, 5), (-4, 15))),
        START, target), (target,))


@dataclass(frozen=True)
class FollowFrame:
    position: tuple[float, float, float]
    target: tuple[float, float, float]
    yaw_error: float
    pitch: float
    visible: bool
    unobstructed: bool
    moving_with_target_look: bool


def _yaw_error(position, yaw, target):
    target_yaw = math.degrees(math.atan2(position[0] - target[0], target[2] - position[2]))
    return abs((target_yaw - yaw + 180.) % 360. - 180.)


class TargetGazeAngleTests(unittest.TestCase):
    def test_geometry_uses_lower_torso_and_clips_vertical_aim(self):
        own = Vec3V0(.5, 64., .5)
        yaw, pitch = target_gaze_angles(own, 1.62, Vec3V0(3., 64., .5))
        self.assertEqual(yaw, -90.)
        self.assertAlmostEqual(pitch, 17.95, places=1)
        self.assertEqual(target_gaze_angles(own, 1.62, Vec3V0(.5, 64., -2.))[0], -180.)
        self.assertLess(target_gaze_angles(own, 1.62, Vec3V0(.5, 65., 3.))[1], 0.)
        self.assertGreater(target_gaze_angles(own, 1.62, Vec3V0(.5, 63., 3.))[1], pitch)
        self.assertEqual(target_gaze_angles(own, 1.62, Vec3V0(.5, 74., .5))[1], -35.)
        self.assertEqual(target_gaze_angles(own, 1.62, Vec3V0(.5, 54., .5))[1], 35.)
        self.assertEqual(target_gaze_angles(own, 1.62, Vec3V0(.5, 54., .5),
                                           max_abs_pitch_degrees=12.)[1], 12.)

    def test_geometry_rejects_invalid_input(self):
        own = Vec3V0(.5, 64., .5)
        target = Vec3V0(.5, 64., 3.)
        invalid = (
            ((own.x, own.y, own.z), 1.62, target, {}),
            (own, 1.62, None, {}),
            (own, 0., target, {}),
            (own, float("inf"), target, {}),
            (own, True, target, {}),
            (own, 1.62, target, {"target_height_blocks": -1.}),
            (own, 1.62, target, {"target_height_blocks": float("nan")}),
            (own, 1.62, target, {"aim_height_fraction": 1.01}),
            (own, 1.62, target, {"aim_height_fraction": -.01}),
            (own, 1.62, target, {"max_abs_pitch_degrees": 90.1}),
            (own, 1.62, target, {"max_abs_pitch_degrees": float("-inf")}),
        )
        for position, eyes, target_position, options in invalid:
            with self.subTest(position=position, eyes=eyes, target=target_position, options=options):
                with self.assertRaises(ContractViolation):
                    target_gaze_angles(position, eyes, target_position, **options)

    def test_lazy_source_holds_dead_zone_resets_on_yield_and_releases(self):
        clock = [100_000_000]
        backend = FollowBackend(clock)
        runtime = PlayerRuntimeV1(backend, _RecordingTrace(), lambda: clock[0])
        self.addCleanup(runtime.close)
        gaze = GazeArbiter("target-gaze")
        gaze.want_target(Vec3V0(.5, 65., 4.5))
        self.assertIsNone(gaze.choose(runtime, 500_000_000, clock[0]).envelope)
        reset = runtime.reset(ResetRequestV0("target-gaze-reset", "episode-1",
                                            "test", 1, 500_000_000))
        self.assertTrue(reset.succeeded)
        self.assertEqual(runtime.ordered_source_stats["active_sources"], 0)
        own = runtime.observation.self_state.value
        angle = math.radians(own.yaw_degrees)
        aligned = Vec3V0(own.position.x - 6. * math.sin(angle),
                         own.position.y + own.eye_height_blocks - .81,
                         own.position.z + 6. * math.cos(angle))

        def propose(target):
            gaze.clear_requests()
            gaze.want_target(target)
            choice = gaze.choose(runtime, clock[0] + 500_000_000, clock[0])
            self.assertIs(choice.kind, GazeKind.TARGET)
            self.assertIsNotNone(choice.envelope)
            return choice.envelope

        def control(proposal):
            deadline = clock[0] + 500_000_000
            result = runtime.control_frame(_task(deadline), PROFILE, deadline, proposals=(
                ControlFrameProposalV1((proposal,)),
            ))
            self.assertIsNone(result.report.failure)
            self.assertEqual(dict(result.decision.selected_intents)["look"], proposal.intent.intent_id)

        dead_zone = propose(aligned)
        self.assertEqual(dead_zone.intent.look, LookV1())
        self.assertEqual(dead_zone.intent.valid_for_ticks, 1)
        self.assertTrue(runtime.has_ordered_source(dead_zone.source))
        control(dead_zone)

        side = Vec3V0(own.position.x + 6. * math.cos(angle), aligned.y,
                      own.position.z + 6. * math.sin(angle))
        first = propose(side)
        control(first)
        second = propose(side)
        self.assertGreater(abs(second.intent.look.yaw_delta_degrees),
                           abs(first.intent.look.yaw_delta_degrees))
        control(second)
        gaze.rejected()
        resumed = propose(side)
        self.assertEqual(resumed.intent.look.yaw_delta_degrees, first.intent.look.yaw_delta_degrees)
        self.assertGreater(resumed.sequence, second.sequence)
        stale = clock[0] + 600_000_000
        gaze.clear_requests()
        gaze.want_target(side)
        self.assertIsNone(gaze.choose(runtime, stale + 500_000_000, stale).envelope)
        gaze.release(runtime)
        gaze.release(runtime)
        self.assertFalse(runtime.has_ordered_source(dead_zone.source))
        self.assertEqual(runtime.ordered_source_stats["active_sources"], 0)
        self.assertEqual(runtime.ordered_source_stats["active_intents"], 0)


class FollowGazeTests(unittest.TestCase):
    def case(self, spec, *, enabled=True):
        clock = [100_000_000]
        backend = FollowingVisionBackend(
            clock, spec.scenario.scene.with_floor(), spec.scenario.start,
            spec.scenario.yaw_degrees, follow_scene=spec,
        )
        runtime = PlayerRuntimeV1(backend, _RecordingTrace(), lambda: clock[0])
        self.addCleanup(runtime.close)
        deadline = clock[0] + 500_000_000
        reset = runtime.reset(ResetRequestV0("follow-gaze-reset", backend.episode,
                                            "test", 1, deadline))
        self.assertTrue(reset.succeeded)
        seed_memory(runtime, backend.scene)
        request = ObservationRequestV3("navigation_v1", entity_track_id=TRACK_ID)
        runtime.control_frame(_task(deadline), PROFILE, deadline, proposals=(
            ControlFrameProposalV1(observation_request=request),
        ))
        profiles = NavigationSessionProfiles.load(CONFIG)
        session = NavigationSession(
            "follow-gaze", profiles, planner_worker=InlinePlannerWorker(),
            motion_worker=InlineMotionWorker(), clock_ns=lambda: clock[0],
        )
        self.addCleanup(session.close)
        _motion_delivery_barrier(session)
        navigation = RuntimeNavigationDriver(
            runtime, session, clock_ns=lambda: clock[0], observation_request=request,
        )
        selection = select_interaction(InteractionRequest(
            InteractionTask.FOLLOW, TRACK_ID, "minecraft:player", "gaze-task", "gaze-goal",
            overrides={} if enabled else {"target_gaze_enabled": False},
        ), InteractionDependencies(navigation=navigation, profiles=profiles))
        self.assertIsInstance(selection, InteractionSelection)
        follow = selection.skill
        self.addCleanup(follow.cancel)
        self.assertEqual(follow.start(clock[0]).status, KnownWorldFollowStatus.STARTED)
        self.assertIsNone(follow.gaze.source)
        return follow, runtime, backend, clock

    def run_scene(self, spec, *, enabled=True):
        follow, runtime, backend, clock = self.case(spec, enabled=enabled)
        backend.player_motion_enabled = True
        rows = []
        with patch.object(runtime, "control_frame", wraps=runtime.control_frame) as control:
            for _ in range(spec.scenario.max_ticks):
                follow.update(clock[0])
                self.assertIsNot(follow.state, KnownWorldFollowState.ENDED, follow.navigation.session.report)
                previous_calls = control.call_count
                previous_tick = backend.movement_tick
                result = follow.tick(PROFILE, clock[0] + 500_000_000)
                self.assertEqual(control.call_count - previous_calls, 1)
                self.assertEqual(backend.movement_tick - previous_tick, 1)
                self.assertIsNone(result.report.failure)
                own = runtime.observation.self_state.value
                position = (own.position.x, own.position.y, own.position.z)
                target = backend.player_position()
                error = _yaw_error(position, own.yaw_degrees, target)
                eye = backend._eye()
                torso = target[0], target[1] + .9, target[2]
                clear = math.dist(eye, torso) <= 16. and backend._entity_ray_clear(eye, torso)
                selected_id = dict(result.decision.selected_intents).get("look", "")
                gaze_source = follow.gaze.source
                movement = result.decision.action.movement
                moving_with_target_look = (
                    bool(movement.forward or movement.strafe) and gaze_source is not None
                    and selected_id.startswith(f"{gaze_source.source_id}/")
                )
                rows.append(FollowFrame(position, target, error, own.pitch_degrees,
                                        backend.last_player_visible, clear, moving_with_target_look))
            follow.cancel()
            for _ in range(20):
                if follow.state is KnownWorldFollowState.ENDED:
                    break
                follow.tick(PROFILE, clock[0] + 500_000_000)
                follow.update(clock[0])
        self.assertEqual(follow.state, KnownWorldFollowState.ENDED)
        self.assertEqual(runtime.ordered_source_stats["active_sources"], 0)
        self.assertEqual(backend.damage_taken, 0.)
        return rows, follow

    def test_flat_visible_turn_tracks_player_with_one_runtime_frame_per_tick(self):
        enabled, follow = self.run_scene(flat_visible_turn())
        disabled, _ = self.run_scene(flat_visible_turn(), enabled=False)
        errors = sorted(row.yaw_error for row in enabled)
        baseline = sorted(row.yaw_error for row in disabled)
        index = math.ceil(len(errors) * .95) - 1
        self.assertLess(errors[index], 15.)
        self.assertLess(errors[index], baseline[index] * .65)
        self.assertTrue(all(row.visible for row in enabled))
        self.assertLessEqual(max(abs(row.pitch) for row in enabled), 35.)
        self.assertLess(math.dist(enabled[-1].position, enabled[-1].target), 3.)
        self.assertTrue(any(row.moving_with_target_look for row in enabled))
        accepted = follow.gaze.kind_counts.get("target", 0) - follow.gaze.yields
        self.assertGreater(accepted, len(enabled) // 2)

    def test_same_xz_upper_floor_retains_player_during_unoccluded_turn(self):
        enabled, follow = self.run_scene(same_xz_stairs())
        self.assertEqual(enabled[-1].target[::2], START[::2])
        self.assertEqual(enabled[-1].target[1], 3.)
        # D170 StandPolicy climbs directly onto the glass upper floor via JumpUp;
        # target gaze yields during JumpUp camera lock and reacquires smoothly.
        upper = [row for row in enabled if row.target[1] >= 2.5]
        self.assertEqual(enabled[-1].position[1], 3.)
        self.assertLess(math.dist(enabled[-1].position, enabled[-1].target), 3.)
        self.assertTrue(any(row.moving_with_target_look for row in upper))
        self.assertGreater(follow.gaze.yields, 0)
        self.assertLessEqual(max(abs(row.pitch) for row in enabled), 35.)
        self.assertTrue(enabled[-1].visible)
        self.assertTrue(all(row.visible for row in upper[-25:]))

    def test_jump_up_approach_and_takeoff_own_look_and_airborne_cancel_releases_gaze(self):
        follow, runtime, backend, clock = self.case(jump_up_platform())
        session = follow.navigation.session
        approach_yields = 0
        for _ in range(120):
            follow.update(clock[0])
            frame = session.ingest(runtime.observation)
            executor = session._executor
            upcoming_jump = False
            if executor is not None:
                index = executor.action_index
                actions = executor.route.actions
                if (0 <= index < len(actions) - 1
                        and isinstance(actions[index], WalkSegment)
                        and isinstance(actions[index + 1], JumpUpSegment)):
                    entry = actions[index + 1].entry_window.reference_point
                    upcoming_jump = math.dist(frame.body.position[::2], entry[::2]) <= 3.
            yielded_before = follow.gaze_yield_count
            result = follow.tick(PROFILE, clock[0] + 500_000_000)
            self.assertIsNone(result.report.failure)
            if upcoming_jump:
                self.assertGreater(follow.gaze_yield_count, yielded_before)
                approach_yields += 1
            if result.decision.action.movement.jump:
                self.assertGreater(follow.gaze_yield_count, yielded_before)
                break
        else:
            self.fail(f"jump-up never took off: {session.report}")
        self.assertGreater(approach_yields, 0)
        self.assertFalse(backend.state.on_ground)
        self.assertEqual(runtime.ordered_source_stats["active_sources"], 2)

        self.assertEqual(follow.cancel().status, KnownWorldFollowStatus.CANCEL_PENDING)
        self.assertIs(follow.state, KnownWorldFollowState.STOPPING)
        self.assertTrue(runtime.has_ordered_source(follow.navigation.source))
        self.assertEqual(runtime.ordered_source_stats["active_sources"], 1)
        for _ in range(20):
            follow.tick(PROFILE, clock[0] + 500_000_000)
            if follow.update(clock[0]).state is KnownWorldFollowState.ENDED:
                break
        self.assertIs(follow.state, KnownWorldFollowState.ENDED)
        self.assertEqual(runtime.ordered_source_stats["active_sources"], 0)
        self.assertEqual(backend.damage_taken, 0.)

    def test_missing_cells_take_look_and_target_gaze_resumes_while_exploring(self):
        class _HaloBackend(NativeVisionBackend):
            def _build_truth(self):
                super()._build_truth()
                complete_truth_halo(self)

        clock = [100_000_000]
        scene, initial, destination = _corner()
        backend = _HaloBackend(clock, scene.with_floor(), initial, full_view_air=True)
        runtime = PlayerRuntimeV1(backend, _RecordingTrace(), lambda: clock[0])
        self.addCleanup(runtime.close)
        self.assertTrue(runtime.reset(ResetRequestV0(
            "gaze-explore-reset", backend.episode, "test", 1, 10_000_000_000)).succeeded)
        profiles = NavigationSessionProfiles.load(CONFIG)
        motion = InlineMotionWorker()
        session = NavigationSession(
            "gaze-explore-session", profiles, planner_worker=InlinePlannerWorker(),
            motion_worker=motion, planning_margin_cells=1, clock_ns=lambda: clock[0],
        )
        self.addCleanup(session.close)
        _motion_delivery_barrier(session)
        navigation = RuntimeNavigationDriver(runtime, session, clock_ns=lambda: clock[0])
        reach = Reach(
            navigation, task_id="gaze-explore", goal_id="gaze-explore-goal",
            profiles=profiles, search_worker=FixedDelaySearchWorker(2),
        )
        self.addCleanup(reach.close_resources_only)
        gaze = GazeArbiter("explore-gaze")
        self.addCleanup(gaze.release, runtime)
        frame = EntityFrame(reach, gaze)
        dest_vec = Vec3V0(*destination)
        own_vec = Vec3V0(*initial)
        rel = Vec3V0(dest_vec.x - own_vec.x, dest_vec.y - own_vec.y, dest_vec.z - own_vec.z)
        _, goal = standoff_goal(own_vec, rel, distance_blocks=2.5, half_extent_blocks=.5,
                                height=StandoffHeight.AT_STAND)
        reach.set_destination(Destination(goal, dest_vec, "line", "explore", urgent=True), clock[0])

        look_target = reach._step.look_target
        requests = []

        def record_look_target(nav, decisions, cells, *, target=None):
            aim = look_target(nav, decisions, cells, target=target)
            requests.append((cells, aim))
            return aim

        saw_missing = saw_info_look = saw_restored_gaze = False
        with patch.object(reach._step, "look_target", record_look_target):
            for _ in range(30):
                motion.observe_simulated_movement_tick(backend.movement_tick)
                gaze.clear_requests()
                gaze.want_target(Vec3V0(.5, 64., 13.))
                requests.clear()
                result = frame.step(PROFILE, clock[0] + 500_000_000)
                self.assertIsNotNone(result)
                self.assertIsNone(result.report.failure)
                if reach.mode != "exploring":
                    continue
                self.assertEqual(reach.mode, "exploring")
                cells, aim = requests[-1]
                selected_id = dict(result.decision.selected_intents).get("look", "")
                nav_source = reach.navigation.source
                gaze_source = gaze.source
                if (cells and nav_source is not None
                        and selected_id.startswith(f"{nav_source.source_id}/")):
                    saw_missing = True
                if (cells and aim is not None and gaze.last_kind is GazeKind.INFO
                        and gaze_source is not None
                        and selected_id.startswith(f"{gaze_source.source_id}/")):
                    saw_info_look = True
                if (saw_info_look and aim is None and gaze.last_kind is GazeKind.TARGET
                        and gaze_source is not None
                        and selected_id.startswith(f"{gaze_source.source_id}/")):
                    saw_restored_gaze = True
                if saw_missing and saw_restored_gaze:
                    break
        self.assertTrue(saw_missing)
        self.assertTrue(saw_info_look, "missing-cell INFO look never reached arbitration")
        self.assertTrue(saw_restored_gaze, "target gaze did not return when exploration look cleared")
        self.assertIsNone(reach._step.look_source)

    def test_stationary_follow_selects_target_look_and_releases_on_target_death(self):
        spec = flat_visible_turn()
        target = (.5, 0., 3.)
        spec = replace(spec, player_path=(target,))
        follow, runtime, backend, clock = self.case(spec)
        for _ in range(8):
            result = follow.tick(PROFILE, clock[0] + 500_000_000)
            self.assertEqual(result.decision.action.movement, MovementV1())
            selected = dict(result.decision.selected_intents)
            look_source = follow.gaze.source
            self.assertTrue(selected["look"].startswith(f"{look_source.source_id}/"))
            follow.update(clock[0])
        self.assertEqual(follow.gaze.kind_counts.get("target", 0) - follow.gaze.yields, 8)
        self.assertGreater(backend.state.pitch_radians, 0.)
        observe = backend.observation

        def observed_death(**kwargs):
            snapshot = observe(**kwargs)
            tracked = snapshot.tracked_entity
            return replace(snapshot, tracked_entity=replace(
                tracked, value=replace(tracked.value, is_dead=True, health_points=0.),
            ))

        with patch.object(backend, "observation", observed_death):
            follow.tick(PROFILE, clock[0] + 500_000_000)
        self.assertEqual(follow.update(clock[0]).status, KnownWorldFollowStatus.TARGET_DEAD)
        self.assertIs(follow.state, KnownWorldFollowState.ENDED)
        self.assertEqual(runtime.ordered_source_stats["active_sources"], 0)

    def test_moving_melee_uses_gaze_arbiter_during_pursuit_and_required_aim_on_strike(self):
        case = build_jump_case(dict(trial_id="d157-follow-gaze-melee",
            start_position=dict(x=.5, y=64., z=.5), target_position=dict(x=1.5, y=64., z=6.5)), (
            "fill -4 63 -4 4 63 15 minecraft:stone",
            "fill -4 64 -4 4 70 15 minecraft:air",
        ))
        self.addCleanup(case.close)
        navigation = case.driver.reach.navigation
        with patch.object(navigation, "prepare_proposals", wraps=navigation.prepare_proposals) as prepare:
            for _ in range(75):
                result = case.tick()
                self.assertIsNone(result.report.failure)
                if case.backend.hit_rows:
                    break
        look_calls = [call.kwargs for call in prepare.call_args_list
                      if call.kwargs.get("conditioned_look") is not None]
        self.assertTrue(look_calls, "melee did not prepare conditioned pursuit")
        priorities = {call.get("conditioned_look_priority", "required") for call in look_calls}
        self.assertIn("preferred", priorities)
        self.assertIn("required", priorities)
        self.assertTrue(case.backend.hit_rows)
