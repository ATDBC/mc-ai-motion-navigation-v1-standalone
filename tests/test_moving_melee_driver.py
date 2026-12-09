"""C1-B composes moving pursuit and the shared one-strike driver."""
from dataclasses import replace
from contextlib import ExitStack
import math
import unittest
from unittest.mock import patch

from mc2p.contracts.action_v1 import AttackEntityV1, LookV1, MovementV1
from mc2p.contracts.behavior import BehaviorProfileV0
from mc2p.contracts.common import ContractViolation
from mc2p.contracts.reset import ResetRequestV0
from mc2p.runtime.player_runtime_v1 import PlayerRuntimeV1
from mc2p.runtime.player_runtime_v1 import RuntimeStateV1
from mc2p.motion_nav.motion_residual import MotionResidualResult, MotionResidualStatus
from mc2p.motion_nav.navigation_session import NavigationSessionState
from mc2p.skills.fixed_melee import CombatTargetV1
from mc2p.skills.engagement_memory import EngagementEventKind
from mc2p.skills.attack_evidence import AttackTaskOutcome
from mc2p.skills.melee_strike_driver import MeleeStrikeDriver, MeleeStrikeOutcome
from mc2p.skills.moving_melee_driver import MovingMeleeDriver
from mc2p.skills.navigation_session_driver import RuntimeNavigationDriverState
from tests.melee_backend_fixtures import MeleeBackend, TRACK
from tests.moving_melee_session_fixtures import (
    TERMINAL_RELEASE_MAX_FRAMES, WORLD_CHANGE_RELEASE_MAX_FRAMES,
    change_physical_world, physical_melee_case, real_melee_session,
)
from tests.test_player_runtime import _RecordingTrace


# T262: permanent distance navigation stays present while the strike exits.
STRIKE_EXIT_MAX_FRAMES = 10
PURSUIT_MOTION_MAX_FRAMES = 20
PURSUIT_MOVING_SPEED_BLOCKS_PER_TICK = .1
EXTERNAL_RECOVERY_MAX_FRAMES = 160
COMPOSED_ATTACK_MAX_FRAMES = 80
REACQUIRE_TRANSITION_MAX_FRAMES = 20


class MovingMeleeDriverTests(unittest.TestCase):
    def setUp(self):
        self.clock = [100_000_000]
        self.backend = MeleeBackend(self.clock)
        self.trace = _RecordingTrace()
        self.runtime = PlayerRuntimeV1(self.backend, self.trace, lambda: self.clock[0])
        self.assertTrue(self.runtime.reset(
            ResetRequestV0("reset", "episode-1", "test", 1, 5_000_000_000)
        ).succeeded)
        self.profile = BehaviorProfileV0()
        self.target = CombatTargetV1(
            "combat-task", "combat-goal", 1, "episode-1", TRACK,
        )

    def tearDown(self):
        self.runtime.close()

    def session(self, **kwargs):
        session = real_melee_session(self.runtime, self.clock, **kwargs)
        self.addCleanup(session.close)
        return session

    def driver(self):
        return MovingMeleeDriver(
            self.runtime, self.session(),
            clock_ns=lambda: self.clock[0],
        )

    def physical_driver(self, *, distance=2.5, ledge=False, target_entity_type=None):
        from tests.sim.runtime_faults import TRACK as PHYSICAL_TRACK

        self.runtime.close()
        with ExitStack() as stack:
            if ledge:
                from tests.sim.melee_gauge import gauge_scene

                scene = gauge_scene("still")
                for (x, y, z), material in tuple(scene.solids.items()):
                    if y == 63 and z <= -1:
                        del scene.solids[x, y, z]
                        scene.solids[x, y - 1, z] = material
                scene = replace(scene, volume=(scene.volume[0], (62, 68), scene.volume[2]))
                stack.enter_context(patch("tests.sim.melee_gauge.gauge_scene", return_value=scene))
            if target_entity_type is not None:
                from tests.sim import melee_gauge

                original_config = melee_gauge._scenario_target_config

                def custom_config(name):
                    _, size, hp, armor, mode, immortal = original_config(name)
                    return (target_entity_type, size, hp, armor, mode, immortal)

                stack.enter_context(
                    patch("tests.sim.melee_gauge._scenario_target_config", side_effect=custom_config)
                )
            case = physical_melee_case(self, distance=distance)
        self.clock, self.backend, self.runtime = case.clock, case.backend, case.runtime
        self.trace = case.trace
        self.target = CombatTargetV1('gauge-task', 'gauge-goal', 1,
                                    self.backend.episode, PHYSICAL_TRACK)
        return case.driver

    def tick(self, driver):
        return driver.tick(self.profile, self.clock[0] + 2_000_000_000)

    def position_physical_target(self, distance):
        position = self.backend.state.position
        target = (position[0], position[1], position[2] + distance)
        self.move_physical_target(target)

    def move_physical_target(self, target):
        delta = tuple(new - old for new, old in zip(target, self.backend.target))
        self.backend.target_offset = tuple(old + change for old, change in
                                           zip(self.backend.target_offset, delta))
        self.backend.target = target

    def wall_physical_driver(self):
        from tests.sim.melee_gauge import gauge_scene
        from tests.sim.backend import Scene

        base = gauge_scene('still')
        solids = dict(base.solids)
        solids.update({(1, y, z): 'minecraft:stone'
                       for y in range(64, 68) for z in range(-2, 6)})
        scene = Scene(solids, base.volume)
        with patch('tests.sim.melee_gauge.gauge_scene', return_value=scene):
            return self.physical_driver()

    def await_terminal_release(self, driver):
        # Physical movement needs later input samples and braking before release.
        for _ in range(TERMINAL_RELEASE_MAX_FRAMES):
            if driver.report.terminal:
                break
            self.tick(driver)

    def damage_physical_body(self, driver, *, airborne=True):
        # Every observation follows the same parent post-frame path as production.
        first = self.backend.movement_tick + 1
        if airborne:
            self.backend.perturbations.knockbacks[first] = (0., -1., .4)
        else:
            # Horizontal entity pushing can keep a supported body on the ground.
            self.backend.perturbations.impulses[first] = (.1, 0., 0.)
        self.backend.scheduled_damage_by_tick[first] = 2.
        self.tick(driver)

    def await_recovery_return(self, driver):
        for _ in range(EXTERNAL_RECOVERY_MAX_FRAMES):
            if driver.recovery_driver is None:
                break
            self.tick(driver)

    def test_death_before_attack_completes_without_attack(self):
        driver = self.physical_driver()
        self.backend.target_health = 0.0
        driver.start(self.target, self.clock[0])
        self.await_terminal_release(driver)
        self.assertEqual((driver.report.state, driver.report.reason),
                         ("complete", "target_dead"))
        self.assertEqual(driver.report.attack_submissions, 0)

    def test_stationary_target_is_approached_and_killed_in_real_session(self):
        driver = self.physical_driver(distance=6.0)
        self.backend.target_health = 5.0
        start = self.backend.state.position
        target = self.backend.target
        driver.start(self.target, self.clock[0])

        for _ in range(COMPOSED_ATTACK_MAX_FRAMES):
            if driver.report.terminal:
                break
            self.tick(driver)

        self.assertEqual((driver.report.state, driver.report.reason),
                         ("complete", "target_dead"))
        self.assertEqual(driver.report.attack_submissions, 1)
        hit, = self.backend.hit_rows
        self.assertEqual(hit["target_before"], target)
        self.assertGreater(hit["position"][2] - start[2], 1.0)
        self.assertEqual(self.backend.target_health, 0.0)
        self.assertEqual(self.runtime.ordered_source_stats["active_sources"], 0)

    def test_two_hits_with_reapproach_then_explicit_death(self):
        driver = self.physical_driver()
        driver.start(self.target, self.clock[0])
        while driver.report.confirmed_hits < 1:
            self.tick(driver)

        self.backend.target_hurt = 0
        self.position_physical_target(5.0)
        for _ in range(STRIKE_EXIT_MAX_FRAMES):
            self.tick(driver)
            if driver.strike_driver is None:
                break
        self.assertIsNotNone(driver.approach_driver)
        self.assertIsNone(driver.strike_driver)

        self.position_physical_target(2.5)
        self.tick(driver)
        while driver.report.confirmed_hits < 2:
            self.tick(driver)
        self.assertEqual(driver.report.attack_submissions, 2)

        self.backend.target_health = 0.0
        self.await_terminal_release(driver)
        self.assertEqual((driver.report.state, driver.report.reason),
                         ("complete", "target_dead"))

    def test_health_decline_and_unload_are_not_death(self):
        driver = self.driver()
        driver.start(self.target, self.clock[0])
        self.backend.health = 1.0
        self.tick(driver)
        self.assertFalse(driver.report.terminal)
        self.backend.query_track = "missing"
        self.backend.track = "other"
        for _ in range(3):
            if driver.report.terminal:
                break
            self.tick(driver)
        self.assertNotEqual(driver.report.reason, "target_dead")

    def check_death_during_reapproach(self, cancel_steps):
        driver = self.physical_driver()
        driver.start(self.target, self.clock[0])
        while driver.report.confirmed_hits < 1:
            self.tick(driver)
        self.backend.target_hurt = 0
        self.position_physical_target(5.0)
        for _ in range(STRIKE_EXIT_MAX_FRAMES):
            self.tick(driver)
            if driver.strike_driver is None:
                break
        approach = driver.approach_driver
        self.assertIsNotNone(approach)
        self.assertIsNone(driver.strike_driver)
        approach.session.cancel_steps = cancel_steps
        attacks_before_death = driver.report.attack_submissions

        self.backend.target_health = 0.0
        # A normal approach observation brings in tracked is_dead.
        approach.tick(self.profile, self.clock[0] + 2_000_000_000)
        self.tick(driver)
        if cancel_steps:
            self.assertFalse(driver.report.terminal)
            self.assertIsNotNone(approach.source)
        self.await_terminal_release(driver)

        self.assertEqual((driver.report.state, driver.report.reason),
                         ("complete", "target_dead"))
        self.assertIsNone(approach.source)
        self.assertIsNone(driver.approach_driver)
        self.assertEqual(driver.report.attack_submissions, attacks_before_death)


    def test_death_during_reapproach_completes_after_navigation_releases(self):
        self.check_death_during_reapproach(cancel_steps=0)

    def test_death_during_reapproach_waits_for_retained_navigation(self):
        self.check_death_during_reapproach(cancel_steps=2)

    def test_lost_target_during_reapproach_still_fails_and_releases_navigation(self):
        from mc2p.contracts.observation_v2 import ObservationGroupV2

        driver = self.physical_driver()
        driver.start(self.target, self.clock[0])
        while driver.report.confirmed_hits < 1:
            self.tick(driver)
        self.backend.target_hurt = 0
        self.position_physical_target(5.0)
        for _ in range(STRIKE_EXIT_MAX_FRAMES):
            self.tick(driver)
            if driver.strike_driver is None:
                break
        approach = driver.approach_driver
        self.assertIsNotNone(approach)
        observation = self.backend.observation

        def unavailable(**kwargs):
            snapshot = observation(**kwargs)
            return replace(snapshot,
                perception=replace(snapshot.perception, value=replace(
                    snapshot.perception.value, visible_entities=())),
                tracked_entity=ObservationGroupV2.missing(snapshot.world_time_ticks.value,
                    'client_registered_entity', 'entity_unavailable'))

        self.backend.observation = unavailable
        approach.tick(self.profile, self.clock[0] + 2_000_000_000)
        self.await_terminal_release(driver)
        self.assertEqual((driver.report.state, driver.report.reason),
                         ("failed", "target_unavailable"))
        self.assertIsNone(approach.source)
        self.assertIsNone(driver.approach_driver)

    def test_observation_gap_keeps_the_active_approach_until_reanchored(self):
        self.runtime.close()
        self.backend = MeleeBackend(self.clock, distance=5.0)
        self.runtime = PlayerRuntimeV1(self.backend, self.trace, lambda: self.clock[0])
        self.assertTrue(self.runtime.reset(
            ResetRequestV0("reset-gap", "episode-1", "test", 1, 5_000_000_000)
        ).succeeded)
        driver = self.driver()
        driver.start(self.target, self.clock[0])
        approach = driver.approach_driver

        approach.tick(self.profile, self.clock[0] + 2_000_000_000)
        approach.tick(self.profile, self.clock[0] + 2_000_000_000)

        self.tick(driver)

        self.assertFalse(driver.report.terminal)
        self.assertIs(driver.approach_driver, approach)
        self.assertFalse(driver._engagement.awaiting_continuity_reanchor)
        self.assertIsNotNone(driver._fact)


    def test_hidden_engaged_target_refreshes_before_starting_another_strike(self):
        driver = self.wall_physical_driver()
        driver.start(self.target, self.clock[0])
        while driver.report.confirmed_hits < 1:
            self.tick(driver)
        self.backend.target_hurt = 0
        self.move_physical_target((2.5, 64., 2.))
        self.assertFalse(self.backend.target_visible())
        # Permanent distance control may yield this look during a route frame.
        for _ in range(REACQUIRE_TRANSITION_MAX_FRAMES):
            if driver.report.terminal:
                break
            self.tick(driver)
            if driver.gaze.source is not None and driver.strike_driver is None:
                break
        self.assertGreaterEqual(driver.report.engagement_position_uses, 1)
        self.assertIsNotNone(driver.gaze.source)
        self.assertIsNone(driver.strike_driver)
        self.position_physical_target(2.5)
        for _ in range(REACQUIRE_TRANSITION_MAX_FRAMES):
            if driver.report.terminal:
                break
            self.tick(driver)
            if driver.strike_driver is not None:
                break
        self.assertIsNotNone(driver.strike_driver)

    def test_hidden_engaged_target_that_moves_out_of_range_resumes_navigation(self):
        driver = self.wall_physical_driver()
        session = driver.navigation_session
        driver.start(self.target, self.clock[0])
        while driver.report.confirmed_hits < 1:
            self.tick(driver)
        self.backend.target_hurt = 0
        self.move_physical_target((2.5, 64., 2.))
        self.assertFalse(self.backend.target_visible())
        for _ in range(REACQUIRE_TRANSITION_MAX_FRAMES):
            if driver.report.terminal:
                break
            self.tick(driver)
            if driver.gaze.source is not None and driver.strike_driver is None:
                break
        self.assertIsNotNone(driver.gaze.source)

        own = self.backend.state.position
        self.move_physical_target((own[0] + 6., 64., own[2]))
        for _ in range(REACQUIRE_TRANSITION_MAX_FRAMES):
            if driver.report.terminal:
                break
            self.tick(driver)
            if driver.navigation_session.report.state is NavigationSessionState.EXECUTING:
                break

        self.assertIsNotNone(driver.approach_driver)
        self.assertIs(driver.navigation_session, session)
        self.assertEqual(
            driver.navigation_session.report.state,
            NavigationSessionState.EXECUTING,
        )
        self.assertEqual(driver.report.state, "pursuing")

    def test_out_of_range_engaged_target_releases_reacquisition_before_route_ready(self):
        driver = self.wall_physical_driver()
        driver.start(self.target, self.clock[0])
        while driver.report.confirmed_hits < 1:
            self.tick(driver)
        self.backend.target_hurt = 0
        self.move_physical_target((2.5, 64., 2.))
        for _ in range(REACQUIRE_TRANSITION_MAX_FRAMES):
            self.tick(driver)
            if driver.gaze.source is not None and driver.strike_driver is None:
                break
        self.assertIsNotNone(driver.gaze.source)
        own = self.backend.state.position
        self.move_physical_target((own[0] + 6., 64., own[2]))
        self.tick(driver)
        self.tick(driver)
        self.assertFalse(driver.report.terminal)
        self.assertIsNotNone(driver.approach_driver)
        self.assertEqual(driver.report.state, "pursuing")
        self.assertEqual(driver.report.reason, "outside_stable_attack_distance")

    def test_transient_target_gap_inside_strike_returns_to_reacquisition(self):
        driver = self.wall_physical_driver()
        driver.start(self.target, self.clock[0])
        self.assertIsNotNone(driver.strike_driver)
        driver._observe(EngagementEventKind.CONFIRMED_HIT)
        self.move_physical_target((2.5, 64., 2.))
        self.assertFalse(self.backend.target_visible())

        driver.strike_driver._state = "failed"
        driver.strike_driver._reason = "target_or_observation_unavailable"
        driver._adopt_strike_report()

        self.assertFalse(driver.report.terminal)
        self.assertEqual((driver.report.state, driver.report.reason),
                         ("pursuing", "target_observation_gap"))
        self.assertTrue(driver._engagement.active)
        self.assertIsNone(driver.strike_driver)

        for _ in range(REACQUIRE_TRANSITION_MAX_FRAMES):
            if driver.report.terminal:
                break
            self.tick(driver)
            if driver.gaze.source is not None:
                break
        self.assertIsNotNone(driver.gaze.source)

    def test_reacquire_uses_observed_eye_and_tracked_target_center(self):
        from mc2p.skills.target_gaze import target_gaze_angles

        driver = self.wall_physical_driver()
        driver.start(self.target, self.clock[0])
        while driver.report.confirmed_hits < 1:
            self.tick(driver)
        self.backend.target_hurt = 0
        self.move_physical_target((2.5, 64., 2.))
        self.assertFalse(self.backend.target_visible())
        requests = []

        def record_gaze(own_pos, eye_height, feet, **kwargs):
            own = self.runtime.observation.self_state.value
            tracked = self.runtime.observation.tracked_entity.value
            if driver.strike_driver is None and tracked is not None:
                requests.append((own_pos, eye_height, feet, kwargs.get("target_height_blocks"), own, tracked))
            return target_gaze_angles(own_pos, eye_height, feet, **kwargs)

        turn = None
        with patch('mc2p.skills.gaze_arbiter.target_gaze_angles', side_effect=record_gaze):
            for _ in range(REACQUIRE_TRANSITION_MAX_FRAMES):
                if driver.report.terminal:
                    break
                result = self.tick(driver)
                if (result is not None and driver.gaze.source is not None
                        and driver.strike_driver is None
                        and result.decision.action.look.yaw_delta_degrees < 0):
                    turn = result
                    break
        self.assertIsNotNone(turn, driver.report)
        self.assertTrue(requests)
        for own_pos, eye_height, feet, height, own, tracked in requests:
            self.assertEqual(own.pose, 'standing')
            self.assertEqual(eye_height, own.eye_height_blocks)
            self.assertEqual(own_pos, own.position)
            self.assertAlmostEqual(height, tracked.bounding_box_size.y)
        selected = dict(turn.decision.selected_intents)
        self.assertTrue(selected['look'].startswith(f"{driver.gaze.source.source_id}/"))
        self.assertEqual(self.runtime.state, RuntimeStateV1.READY)

    def test_cancel_while_pursuing_releases_navigation(self):
        driver = self.physical_driver(distance=5.0)
        driver.start(self.target, self.clock[0])
        self.tick(driver)
        navigation = driver.approach_driver
        self.assertIsNotNone(navigation)
        self.assertIsNotNone(navigation.source)
        result = driver.cancel(self.profile, "user_cancelled")
        self.assertIsNotNone(result)
        self.await_terminal_release(driver)
        self.assertEqual(driver.report.state, "cancelled")
        self.assertEqual(driver.report.attack_submissions, 0)
        self.assertEqual(self.backend.attack_rows, [])
        self.assertIsNone(navigation.source)
        self.assertEqual(self.runtime.ordered_source_stats["active_sources"], 0)

    def test_cancel_composed_strike_releases_combat_source_before_navigation(self):
        for cancel_steps in (0, 2):
            with self.subTest(cancel_steps=cancel_steps):
                driver = self.physical_driver(distance=5.0)
                self.backend.confirm_hit = False
                driver.navigation_session.cancel_steps = cancel_steps
                driver.start(self.target, self.clock[0])
                self.position_physical_target(2.5)
                for _ in range(20):
                    self.tick(driver)
                    if driver.report.attack_submissions:
                        break
                self.assertIsNotNone(driver.approach_driver)
                strike = driver.strike_driver
                self.assertIsNotNone(strike)
                self.assertTrue(strike.report.attack_submitted)
                combat_source = strike._combat_source
                self.assertTrue(self.runtime.has_ordered_source(combat_source))
                attacks_before = driver.report.attack_submissions
                navigation = driver.approach_driver
                release_order = []
                cancel_strike, end_distance = strike.cancel, driver.reach.end

                def cancel_attack(*args, **kwargs):
                    release_order.append('strike')
                    return cancel_strike(*args, **kwargs)

                def stop_approach(*args, **kwargs):
                    release_order.append('approach')
                    self.assertFalse(self.runtime.has_ordered_source(combat_source))
                    return end_distance(*args, **kwargs)

                with patch.object(strike, 'cancel', cancel_attack), patch.object(
                    driver.reach, 'end', stop_approach,
                ):
                    driver.cancel(self.profile, "cancel_after_attack_submit")
                self.await_terminal_release(driver)
                self.assertEqual(release_order, ['strike', 'approach'])
                self.assertEqual(driver.report.state, "cancelled")
                self.assertEqual(driver.report.attack_submissions, attacks_before)
                self.assertIsNone(driver.strike_driver)
                self.assertFalse(self.runtime.has_ordered_source(combat_source))
                self.assertIsNone(navigation.source)
                self.assertEqual(self.runtime.ordered_source_stats["active_sources"], 0)

                next_driver = self.driver()
                next_driver.start(replace(self.target, task_id='next-task',
                                          goal_id='next-goal'), self.clock[0])
                for _ in range(5):
                    self.tick(next_driver)
                    if next_driver.report.attack_submissions:
                        break
                self.assertEqual(next_driver.report.attack_submissions, 1)
                next_driver.cancel(self.profile, "next_task_cleanup")

    def test_cancel_while_airborne_keeps_navigation_until_safe_stop_finishes(self):
        driver = self.physical_driver(distance=5.0)
        driver.navigation_session.cancel_steps = 2
        driver.start(self.target, self.clock[0])
        self.tick(driver)
        self.backend.perturbations.impulses[self.backend.movement_tick + 1] = (0., .3, 0.)
        for _ in range(2):
            driver.approach_driver.tick(self.profile, self.clock[0] + 2_000_000_000)

        driver.cancel(self.profile, "user_cancelled")

        self.assertEqual(driver.report.state, "cancelling")
        self.assertIsNotNone(driver.approach_driver)
        self.assertIsNotNone(driver.approach_driver.source)

        self.await_terminal_release(driver)

        self.assertEqual(driver.report.state, "cancelled")
        self.assertIsNone(driver.approach_driver)

    def test_pursuit_deadline_hands_control_to_task_layer_after_safe_stop(self):
        driver = self.physical_driver(distance=5.0)
        driver.start(self.target, self.clock[0])
        for _ in range(PURSUIT_MOTION_MAX_FRAMES):
            self.tick(driver)
            velocity = self.backend.state.velocity_blocks_per_tick
            if math.hypot(velocity[0], velocity[2]) > PURSUIT_MOVING_SPEED_BLOCKS_PER_TICK:
                break
        self.assertGreater(math.hypot(velocity[0], velocity[2]),
                           PURSUIT_MOVING_SPEED_BLOCKS_PER_TICK)
        self.clock[0] = driver._deadline_ns

        result = driver.tick(self.profile, self.clock[0] + 2_000_000_000)

        self.assertIsNotNone(result)
        self.assertEqual(driver.report.state, "cancelling")
        self.assertEqual(driver.report.reason, "pursuit_deadline_exhausted")
        self.assertIsNotNone(driver.approach_driver)

        self.await_terminal_release(driver)

        self.assertEqual(driver.report.state, "needs_task_decision")
        self.assertEqual(driver.report.reason, "pursuit_deadline_exhausted")
        self.assertIsNone(driver.approach_driver)


    def test_damage_knockback_releases_approach_then_recovers_from_latest_body(self):
        driver = self.physical_driver(distance=5.0, ledge=True)
        driver.start(self.target, self.clock[0])
        old_approach = driver.approach_driver

        self.damage_physical_body(driver)
        self.tick(driver)

        self.assertIsNone(driver.approach_driver)
        self.assertIsNotNone(driver.recovery_driver)
        self.assertEqual(driver.report.state, "recovering_external_motion")
        self.assertEqual(driver.report.external_motion_events, 1)
        self.assertIs(old_approach.state, RuntimeNavigationDriverState.STOPPED)

        self.await_recovery_return(driver)

        self.assertIsNone(driver.recovery_driver)
        self.assertEqual(driver.report.external_recoveries_completed, 1)
        self.assertIsNotNone(driver.approach_driver)
        self.assertEqual(driver.report.state, "pursuing")

    def test_external_motion_detection_processes_each_observation_once(self):
        session = self.session()
        calls = 0
        original = session.motion_residual

        def counted(snapshot, ledger):
            nonlocal calls
            calls += 1
            return original(snapshot, ledger)

        session.motion_residual = counted
        driver = MovingMeleeDriver(
            self.runtime, session, clock_ns=lambda: self.clock[0],
        )
        driver.start(self.target, self.clock[0])

        first = driver._detect_external_motion(self.runtime.observation)
        duplicate = driver._detect_external_motion(self.runtime.observation)

        self.assertEqual(calls, 1)
        self.assertEqual(first.reason, "duplicate_observation")
        self.assertEqual(duplicate.reason, "duplicate_observation")
        self.assertEqual(
            sum(kind == "external_motion_detection"
                for kind, _ in self.trace.records),
            1,
        )

    def test_damage_on_unsupported_surface_still_invalidates_navigation_and_recovers(self):
        driver = self.physical_driver(distance=5.0, ledge=True)
        driver.start(self.target, self.clock[0])
        driver.navigation_session.motion_residual = lambda *_: MotionResidualResult(
            MotionResidualStatus.UNSUPPORTED, 0, 1,
            reasons=("surface_motion_rule_not_supported",),
        )

        self.damage_physical_body(driver)
        self.tick(driver)

        self.assertIsNone(driver.approach_driver)
        self.assertIsNotNone(driver.recovery_driver)
        self.assertEqual(driver.report.state, "recovering_external_motion")
        self.assertEqual(driver.report.external_motion_events, 1)
        self.assertEqual(
            driver.recovery_driver._event.source.value,
            "damage_with_unverified_motion",
        )

    def test_grounded_external_motion_keeps_safe_navigation_owner(self):
        driver = self.physical_driver(distance=5.0)
        driver.start(self.target, self.clock[0])
        approach = driver.approach_driver

        self.damage_physical_body(driver, airborne=False)
        self.tick(driver)

        self.assertIs(driver.approach_driver, approach)
        self.assertIsNone(driver.recovery_driver)
        self.assertEqual(driver.report.state, "pursuing")
        self.assertEqual(driver.report.external_motion_events, 1)

    def test_damage_observed_inside_approach_tick_starts_recovery_immediately(self):
        driver = self.physical_driver(distance=5.0, ledge=True)
        driver.start(self.target, self.clock[0])
        approach = driver.approach_driver
        self.assertIsNotNone(approach)
        # The composed navigation frame produces the actual damage observation.
        self.damage_physical_body(driver)

        self.assertEqual(driver.report.external_motion_events, 1)
        self.assertEqual(driver.report.state, "recovering_external_motion")
        self.assertIsNone(driver.approach_driver)
        self.assertIsNotNone(driver.recovery_driver)
        self.assertEqual(
            driver.last_external_motion_observation.sequence_id,
            driver.recovery_driver._event.observation_sequence_id,
        )

    def test_damage_observed_inside_strike_tick_starts_recovery_before_adoption(self):
        driver = self.physical_driver()
        driver.start(self.target, self.clock[0])
        strike = driver.strike_driver
        self.assertIsNotNone(strike)
        original_tick = strike.tick

        def damaged_tick(profile, deadline, **kwargs):
            first = self.backend.movement_tick + 1
            self.backend.perturbations.knockbacks[first] = (0., -1., .4)
            self.backend.scheduled_damage_by_tick[first] = 2.
            return original_tick(profile, deadline, **kwargs)

        strike.tick = damaged_tick
        self.tick(driver)

        self.assertEqual(driver.report.external_motion_events, 1)
        self.assertEqual(driver.report.state, "recovering_external_motion")
        self.assertIsNotNone(driver.recovery_driver)

        self.tick(driver)

        self.assertTrue(driver._engagement.active)
        self.assertNotEqual(driver._engagement.revocation_reason, "observation_gap")

    def test_flat_airborne_hit_interrupts_strike_and_observes_submitted_attack(self):
        driver = self.physical_driver(distance=5.)
        driver.start(self.target, self.clock[0])
        for _ in range(3):
            self.tick(driver)
        approach = driver.approach_driver
        source = approach.source
        self.position_physical_target(2.5)
        self.backend.confirm_hit = False
        for _ in range(COMPOSED_ATTACK_MAX_FRAMES):
            self.tick(driver)
            if driver.report.attack_submissions:
                break
        strike = driver.strike_driver
        self.assertTrue(strike.report.attack_submitted)
        attacks = driver.report.attack_submissions
        self.assertIs(approach.source, source)
        with (
            patch.object(strike, "interrupt_for_external_motion",
                         wraps=strike.interrupt_for_external_motion) as interrupt,
            patch.object(strike, "observe_after_external_motion",
                         wraps=strike.observe_after_external_motion) as observe,
        ):
            self.damage_physical_body(driver)
            self.assertTrue(driver.reach.continuous_recovery_active)
            interrupt.assert_called_once()
            self.assertIsNone(strike.control_source_id)
            self.backend.target_health -= 4.
            self.backend.target_hurt = 10
            for _ in range(12):
                if self.backend.state.on_ground:
                    break
                result = self.tick(driver)
                self.assertEqual(driver.report.attack_submissions, attacks)
                self.assertIsNone(result.decision.action.operation)
            self.assertGreater(observe.call_count, 0)
            self.assertEqual(driver.report.confirmed_hits, 1)
        self.assertIs(driver.approach_driver, approach)
        self.assertIsNone(driver.recovery_driver)

    def test_target_revision_during_recovery_is_kept_without_abandoning_body(self):
        driver = self.physical_driver(distance=5.0, ledge=True)
        driver.start(self.target, self.clock[0])
        self.damage_physical_body(driver)
        self.tick(driver)
        recovery = driver.recovery_driver

        revised = replace(self.target, revision=2)
        driver.replace_target(revised, self.clock[0])

        self.assertIs(driver.recovery_driver, recovery)
        self.assertEqual(driver.report.state, "recovering_external_motion")
        self.assertEqual(driver.report.target_revision, 2)

    def test_world_change_during_recovery_fails_closed(self):
        driver = self.physical_driver()
        driver.start(self.target, self.clock[0])
        self.damage_physical_body(driver)
        self.tick(driver)
        self.runtime._observation = replace(
            self.runtime.observation, episode_id="episode-2",
        )

        result = self.tick(driver)

        self.assertIsNone(result)
        self.assertEqual((driver.report.state, driver.report.reason),
                         ("failed", "world_session_changed"))
        self.assertIs(self.runtime.state, RuntimeStateV1.FAILED)

    def test_separate_recoveries_share_one_task_event_budget(self):
        driver = self.physical_driver(distance=5.0, ledge=True)
        driver.start(self.target, self.clock[0])
        self.damage_physical_body(driver)
        self.tick(driver)
        first_controller = driver.recovery_driver.controller
        self.await_recovery_return(driver)
        self.assertIsNone(driver.recovery_driver)

        self.damage_physical_body(driver)
        self.tick(driver)

        self.assertIs(driver.recovery_driver.controller, first_controller)
        self.assertEqual(driver.recovery_driver.report.events, 2)

    def test_recovery_event_budget_returns_control_to_task_strategy(self):
        driver = self.physical_driver(distance=5.0, ledge=True)
        driver.start(self.target, self.clock[0])
        self.damage_physical_body(driver)
        self.tick(driver)
        recovery = driver.recovery_driver
        self.assertIsNotNone(recovery)
        event = recovery._event
        own = self.runtime.observation.self_state.value
        for offset in range(1, 5):
            recovery.observe_event(replace(
                event,
                event_id=f"{event.event_id}/repeat/{offset}",
                generation=event.generation + offset,
                observation_sequence_id=self.runtime.observation.sequence_id,
                movement_tick_id=own.movement_tick_id,
            ))

        # Physical landing and body release replace the legacy fixed-body hook.
        for _ in range(EXTERNAL_RECOVERY_MAX_FRAMES):
            if driver.report.terminal:
                break
            self.tick(driver)

        self.assertEqual(driver.report.state, "needs_task_decision")
        self.assertEqual(
            driver.report.reason, "external_motion/event_budget_exhausted",
        )
        self.assertTrue(driver.report.terminal)


    def test_combat_step_can_share_selected_navigation_movement(self):
        driver = self.physical_driver(distance=2.9, target_entity_type="minecraft:cow")
        advance = self.backend.advance

        def moving_target(*args, **kwargs):
            # Slow retreat keeps a real distance error while the strike aims.
            x, y, z = self.backend.target_offset
            self.backend.target_offset = (x, y, z + .05)
            return advance(*args, **kwargs)

        self.backend.advance = moving_target
        driver.start(self.target, self.clock[0])
        attack = None
        for _ in range(COMPOSED_ATTACK_MAX_FRAMES):
            if driver.report.terminal:
                break
            navigation_source = driver.reach.navigation.source
            with patch.object(self.runtime, 'control_frame', wraps=self.runtime.control_frame) as control:
                result = self.tick(driver)
            if (result is None or not isinstance(result.decision.action.operation, AttackEntityV1)):
                continue
            proposals = control.call_args.kwargs['proposals']
            movements = [envelope.intent.movement
                for proposal in proposals for envelope in proposal.intents
                if envelope.source == navigation_source and envelope.intent.movement is not None]
            self.assertEqual(len(movements), 1)
            self.assertNotEqual(movements[0], MovementV1())
            self.assertEqual(result.decision.action.movement, movements[0])
            self.assertIsInstance(result.decision.action.operation, AttackEntityV1)
            attack = result
            break
        self.assertIsNotNone(attack, driver.report)
        self.assertNotEqual(driver.report.state, "failed")
        self.assertEqual(self.runtime.state, RuntimeStateV1.READY)

    def test_real_approach_proposal_keeps_moving_when_strike_look_is_compatible(self):
        self.runtime.close()
        self.backend = MeleeBackend(self.clock, distance=5.0)
        self.runtime = PlayerRuntimeV1(self.backend, self.trace, lambda: self.clock[0])
        self.assertTrue(self.runtime.reset(
            ResetRequestV0("reset-composed", "episode-1", "test", 1, 5_000_000_000)
        ).succeeded)
        session = self.session()
        driver = MovingMeleeDriver(
            self.runtime, session, clock_ns=lambda: self.clock[0],
        )
        driver.start(self.target, self.clock[0])
        self.assertIsNotNone(driver.approach_driver)



    def test_visible_pursuit_turns_toward_target_while_navigation_keeps_moving(self):
        driver = self.physical_driver(distance=6.0)
        session = driver.navigation_session
        driver.start(self.target, self.clock[0])

        composed = None
        with patch(
            "mc2p.skills.gaze_arbiter.target_gaze_angles",
            return_value=(15.0, 0.0),
        ):
            for _ in range(COMPOSED_ATTACK_MAX_FRAMES):
                if driver.report.terminal:
                    break
                result = self.tick(driver)
                if (result is not None
                        and abs(result.decision.action.look.yaw_delta_degrees)
                            > 0.0):
                    composed = result
                    break

        self.assertIsNotNone(composed)
        self.assertEqual(
            composed.decision.action.movement,
            MovementV1(forward=1),
        )
        selected = dict(composed.decision.selected_intents)
        self.assertIn("movement", selected)
        self.assertIn("look", selected)
        self.assertTrue(session.conditioned_look_requests)
        self.assertEqual(
            session.conditioned_look_requests[-1][0],
            composed.decision.action.look.yaw_delta_degrees,
        )

    def test_large_strike_turn_recomputes_and_keeps_same_frame_movement(self):
        driver = self.physical_driver(distance=5.0, target_entity_type="minecraft:cow")
        session = driver.navigation_session
        driver.start(self.target, self.clock[0])
        own = self.backend.state.position
        yaw = math.radians(15.)
        self.move_physical_target((own[0], 64., own[2] + 2.9))
        advance = self.backend.advance
        target_shifted = False

        def moving_target(*args, **kwargs):
            nonlocal target_shifted
            x, y, z = self.backend.target_offset
            self.backend.target_offset = (x, y, z + .05)
            result = advance(*args, **kwargs)
            if not target_shifted and self.backend.profile == "interaction_v1":
                # The target moves after the interaction request's gaze, so
                # the strike must correct the full turn on its next frame.
                own = self.backend.state.position
                self.move_physical_target((own[0] - 2.9 * math.sin(yaw), 64.,
                                           own[2] + 2.9 * math.cos(yaw)))
                target_shifted = True
            return result

        self.backend.advance = moving_target

        composed = None
        with patch(
            "mc2p.skills.melee_strike_driver.combat_aim_angles",
            side_effect=lambda *args, **kwargs: (
                15.0, self.runtime.observation.self_state.value.pitch_degrees),
        ):
            for _ in range(COMPOSED_ATTACK_MAX_FRAMES):
                if driver.report.terminal:
                    break
                result = self.tick(driver)
                if (result is not None
                        and result.decision.action.look
                           == LookV1(15.0, 0.0)):
                    composed = result
                    break

        self.assertIsNotNone(composed)
        self.assertEqual(
            composed.decision.action.movement,
            MovementV1(forward=1),
        )
        self.assertEqual(composed.decision.action.look, LookV1(15.0, 0.0))
        self.assertTrue(session.conditioned_look_requests)
        conditioned = session.conditioned_look_requests[-1]
        self.assertEqual(conditioned[0], 15.0)
        self.assertEqual(
            conditioned[1],
            dict(composed.decision.selected_intents)["look"],
        )

    def test_stable_combat_look_keeps_each_ground_travel_axis(self):
        from tests.sim.c1_melee_jump import build_jump_case

        for dx, dz in ((6., 0.), (0., 6.), (-6., 0.), (0., -6.)):
            with self.subTest(target_direction=(dx, dz)):
                trial = dict(trial_id='ground-combat-direction',
                    start_position=dict(x=.5, y=64., z=.5),
                    target_position=dict(x=.5+dx, y=64., z=.5+dz))
                case = build_jump_case(trial, (
                    'fill -10 63 -10 10 63 10 minecraft:stone',
                    'fill -10 64 -10 10 68 10 minecraft:air',
                ))
                try:
                    attack = None
                    for _ in range(160):
                        self.assertFalse(case.driver.report.terminal, case.driver.report)
                        result = case.tick()
                        if result is not None and isinstance(result.decision.action.operation, AttackEntityV1):
                            attack = result
                            break
                    self.assertIsNotNone(attack)
                    selected = dict(attack.decision.selected_intents)
                    self.assertIn('movement', selected)
                    self.assertIn('look', selected)
                    self.assertIn('operation', selected)
                    self.assertEqual(case.runtime.state, RuntimeStateV1.READY)
                    self.assertTrue(case.backend.state.on_ground)
                finally:
                    case.close()

    def test_target_leaving_range_during_composed_strike_reuses_active_approach(self):
        self.runtime.close()
        self.backend = MeleeBackend(self.clock, distance=5.0)
        self.runtime = PlayerRuntimeV1(self.backend, self.trace, lambda: self.clock[0])
        self.assertTrue(self.runtime.reset(
            ResetRequestV0("reset-composed-reapproach", "episode-1", "test", 1,
                           5_000_000_000)
        ).succeeded)
        session = self.session()
        driver = MovingMeleeDriver(
            self.runtime, session, clock_ns=lambda: self.clock[0],
        )
        driver.start(self.target, self.clock[0])
        original_approach = driver.approach_driver
        self.assertIsNotNone(original_approach)
        strike = MeleeStrikeDriver(
            self.runtime, clock_ns=lambda: self.clock[0],
        )
        strike.start(self.target, self.clock[0])
        self.assertEqual(strike.report.outcome, MeleeStrikeOutcome.NEEDS_APPROACH)
        driver.strike_driver = strike

        driver._adopt_strike_report()

        self.assertIsNone(driver.strike_driver)
        self.assertIs(driver.approach_driver, original_approach)
        self.assertEqual(driver.report.state, "pursuing")
        self.assertTrue(self.runtime.has_ordered_source(original_approach.source))

    def test_target_revision_before_attack_rebinds_without_using_old_request(self):
        driver = self.driver()
        driver.start(self.target, self.clock[0])
        revised = CombatTargetV1(
            self.target.task_id, self.target.goal_id, 2,
            self.target.episode_id, self.target.track_id,
        )
        driver.replace_target(revised, self.clock[0])
        self.assertEqual(driver.report.target_revision, 2)
        for _ in range(8):
            if driver.report.confirmed_hits:
                break
            self.tick(driver)
        self.assertEqual(driver.report.confirmed_hits, 1)

    def test_world_session_change_fails_without_attack(self):
        driver = self.physical_driver()
        driver.start(self.target, self.clock[0])
        navigation = driver.reach.navigation
        change_physical_world(self, self.runtime, self.backend, navigation, self.clock)
        # The same-episode world change requires Runtime recreation.
        for _ in range(WORLD_CHANGE_RELEASE_MAX_FRAMES):
            if driver.report.terminal:
                break
            self.tick(driver)
        self.assertTrue(driver.report.terminal)
        self.assertEqual(driver.report.state, "failed")
        self.assertEqual(driver.report.attack_submissions, 0)
        self.assertEqual(self.runtime.state, RuntimeStateV1.FAILED)
        self.assertEqual(self.runtime.last_failure_disposition.disposition, 'recreate_runtime')


    def test_hit_confirmation_timeout_is_bounded_and_returned_to_task_policy(self):
        driver = self.physical_driver()
        driver.start(self.target, self.clock[0])
        self.backend.confirm_hit = False
        while driver.report.attack_submissions == 0:
            self.tick(driver)
        for _ in range(80):
            if driver.report.terminal:
                break
            self.tick(driver)
        self.assertEqual((driver.report.state, driver.report.reason),
                         ("needs_task_decision", "hit_confirmation_uncertain"))
        self.assertEqual(driver.report.attack_submissions, 2)
        self.assertEqual(driver.report.attack_retry.confirmation_timeouts_total, 2)
        self.assertEqual(driver.report.attack_retry.consecutive_confirmation_timeouts, 2)
        self.assertIs(
            driver.report.task_outcome,
            AttackTaskOutcome.CONFIRMATION_RETRY_EXHAUSTED,
        )
        self.assertEqual(self.runtime.ordered_source_stats["active_sources"], 0)

    def test_operation_rejection_retries_once_then_returns_to_task_policy(self):
        driver = self.physical_driver()
        driver.start(self.target, self.clock[0])
        self.backend.operation_reject_reason = "entity_target_mismatch"

        for _ in range(80):
            if driver.report.terminal:
                break
            self.tick(driver)

        self.assertEqual(
            (driver.report.state, driver.report.reason),
            ("needs_task_decision", "attack_operation_rejected"),
        )
        self.assertEqual(driver.report.attack_submissions, 2)
        self.assertEqual(self.runtime.state.value, "ready")
        self.assertIs(
            driver.report.task_outcome,
            AttackTaskOutcome.GATE_RETRY_EXHAUSTED,
        )

    def test_gate_rejection_and_confirmation_timeout_do_not_share_budget(self):
        driver = self.physical_driver()
        driver.start(self.target, self.clock[0])
        self.backend.operation_reject_reason = "entity_target_mismatch"
        for _ in range(30):
            self.tick(driver)
            if driver.report.attack_retry.gate_rejections_total == 1:
                break

        self.backend.operation_reject_reason = None
        self.backend.confirm_hit = False
        self.backend.target_hurt = 0
        for _ in range(60):
            self.tick(driver)
            if driver.report.attack_retry.confirmation_timeouts_total == 1:
                break

        self.assertFalse(driver.report.terminal)
        self.assertIsNone(driver.report.task_outcome)
        self.assertEqual(
            (driver.report.attack_retry.gate_rejections_total,
             driver.report.attack_retry.confirmation_timeouts_total),
            (1, 1),
        )
        self.assertEqual(
            (driver.report.attack_retry.consecutive_gate_rejections,
             driver.report.attack_retry.consecutive_confirmation_timeouts),
            (0, 1),
        )

    def test_alternating_attack_failures_return_to_task_policy(self):
        driver = self.physical_driver()
        driver.start(self.target, self.clock[0])
        self.backend.confirm_hit = False
        with patch(
            "mc2p.skills.melee_strike_driver.CONFIRMATION_NS",
            100_000_000,
        ):
            for failure_index in range(6):
                before = (
                    driver.report.attack_retry.gate_rejections_total
                    + driver.report.attack_retry.confirmation_timeouts_total
                )
                self.backend.operation_reject_reason = (
                    "entity_target_mismatch" if failure_index % 2 == 0 else None
                )
                self.backend.target_hurt = 0
                for _ in range(30):
                    if driver.report.terminal:
                        break
                    self.tick(driver)
                    after = (
                        driver.report.attack_retry.gate_rejections_total
                        + driver.report.attack_retry.confirmation_timeouts_total
                    )
                    if after > before:
                        break

        for _ in range(TERMINAL_RELEASE_MAX_FRAMES):
            if driver.report.terminal:
                break
            self.tick(driver)
        self.assertTrue(driver.report.terminal, driver.report)
        self.assertEqual(
            (driver.report.state, driver.report.reason),
            ("needs_task_decision", "attack_progress_exhausted"),
        )
        self.assertIs(
            driver.report.task_outcome,
            AttackTaskOutcome.NO_PROGRESS_RETRY_EXHAUSTED,
        )
        self.assertEqual(
            driver.report.attack_retry.failures_since_confirmed_hit,
            6,
        )

    def test_confirmed_hit_clears_streak_but_keeps_failure_history(self):
        driver = self.physical_driver()
        driver.start(self.target, self.clock[0])
        self.backend.operation_reject_reason = "entity_target_mismatch"
        for _ in range(30):
            self.tick(driver)
            if driver.report.attack_retry.gate_rejections_total == 1:
                break

        self.backend.operation_reject_reason = None
        self.backend.confirm_hit = True
        self.backend.target_hurt = 0
        for _ in range(30):
            self.tick(driver)
            if driver.report.confirmed_hits == 1:
                break

        retry = driver.report.attack_retry
        self.assertEqual(retry.gate_rejections_total, 1)
        self.assertEqual(retry.confirmed_hits_total, 1)
        self.assertEqual(retry.consecutive_gate_rejections, 0)
        self.assertIsNone(driver.report.task_outcome)

    def test_unprovable_attack_rejection_fails_runtime_and_stops_calling_it(self):
        driver = self.physical_driver()
        driver.start(self.target, self.clock[0])
        self.backend.reject_reason = "backend_rejected"
        calls_after_failure = []
        depth = [0]
        with ExitStack() as stack:
            # Count calls entering Runtime from the parent, including private
            # methods; internal completion of the failing call stays nested.
            for name, member in vars(PlayerRuntimeV1).items():
                if name.startswith('__') or not callable(member):
                    continue
                original = getattr(self.runtime, name)

                def checked(*args, _original=original, _name=name, **kwargs):
                    if depth[0] == 0 and self.runtime.state is not RuntimeStateV1.READY:
                        calls_after_failure.append(_name)
                    depth[0] += 1
                    try:
                        return _original(*args, **kwargs)
                    finally:
                        depth[0] -= 1

                stack.enter_context(patch.object(self.runtime, name, checked))
            result = None
            for _ in range(80):
                if driver.report.terminal:
                    break
                result = self.tick(driver)
            self.assertTrue(driver.report.terminal, driver.report)
            self.assertEqual(driver.report.state, 'failed')
            self.assertEqual(self.runtime.state, RuntimeStateV1.FAILED)
            self.assertIsNotNone(result.report.failure)
            self.assertIn(result.report.failure.code.value, driver.report.reason)
            attack = next(action for action in self.backend.actions
                          if isinstance(action.operation, AttackEntityV1))
            self.assertIsNone(attack.first_effect_window)
            with self.assertRaises(ContractViolation):
                self.tick(driver)
            with self.assertRaises(ContractViolation):
                driver.cancel(self.profile, 'after_runtime_failure')
            self.assertEqual(calls_after_failure, [])


if __name__ == "__main__":
    unittest.main()
