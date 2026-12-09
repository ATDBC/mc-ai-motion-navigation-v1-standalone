"""Real melee/navigation ownership across synchronous long-jump boundaries."""
from dataclasses import dataclass, replace
import unittest

from mc2p.contracts.behavior import BehaviorProfileV0
from mc2p.contracts.reset import ResetRequestV0
from mc2p.motion_nav.navigation_session import NavigationSession, NavigationSessionProfiles
from mc2p.runtime.player_runtime_v1 import PlayerRuntimeV1
from mc2p.skills.fixed_melee import CombatTargetV1
from mc2p.skills.moving_melee_driver import MovingMeleeDriver
from tests.sim.continuity_courses import ContinuityCourse, course_scene, long_jump_courses
from tests.sim.runner import CONFIG, InlineMotionWorker, InlinePlannerWorker, seed_memory
from tests.sim.runtime_faults import FaultBackend, TRACK
from tests.test_player_runtime import _RecordingTrace


class PendingTakeoffBackend(FaultBackend):
    """Return admission before the first jump sample, using the real sampler."""
    pending_takeoff = None

    def step(self, action, deadline, *, observation_request=None):
        if (self.pending_takeoff is None and action.movement.jump
                and action.first_effect_window is not None):
            self.pending_takeoff = action
            self.actions.append(action)
            self.sequence += 1
            self.clock[0] += 1_000_000
            self.submitted_commands.append((action.request_sequence_id, action.movement,
                action.first_effect_window.earliest_tick, action.deadline_monotonic_ns))
            self._client_timing.admit(action, self.movement_tick, self.clock[0], self.sequence - 1)
            return self._step_response(action, observation_request, "window_pending",
                status="pending_confirmation", reason="window_pending")
        return super().step(action, deadline, observation_request=observation_request)


@dataclass
class MeleeSyncCase:
    clock: list[int]
    backend: FaultBackend
    runtime: PlayerRuntimeV1
    session: NavigationSession
    driver: MovingMeleeDriver
    trace: _RecordingTrace

    def tick(self):
        return self.driver.tick(BehaviorProfileV0(), self.clock[0] + 5_000_000_000)

    def close(self):
        self.driver.navigation_session.close()
        self.runtime.close()


def build_melee_sync_case(kind="long_jump", course_name="lj-gap-2", *, pending_takeoff=False):
    """Known gap world with real v3 sampling; only workers and game are simulated."""
    course = next(row for row in long_jump_courses() if row.name == course_name)
    if kind == "jump_up":
        course = ContinuityCourse("melee-up-down", {
            (x, z): 64 if z in (3, 4) else 63
            for x in (-1, 0, 1) for z in range(12)
        }, course.start, course.goal)
    elif kind != "long_jump":
        raise ValueError("unsupported melee test action")
    course = replace(course, heights={**course.heights, **{
        (x, z): 63 for x in (-1, 0, 1) for z in range(12, 19)
    }})
    clock = [100_000_000]
    backend_type = PendingTakeoffBackend if pending_takeoff else FaultBackend
    backend = backend_type(clock, course_scene(course).with_floor(), course.start,
                           action_timing_v3=True)
    backend.perturbations.report_hurt_animation = True
    backend.target = (.5, 64., 14.)
    trace = _RecordingTrace()
    runtime = PlayerRuntimeV1(backend, trace, lambda: clock[0])
    reset = runtime.reset(ResetRequestV0("reset-melee-sync", backend.episode, "test", 1,
                                       10_000_000_000))
    if not reset.succeeded:
        raise AssertionError("melee simulation reset failed")
    seed_memory(runtime, backend.scene)
    session = NavigationSession("melee-sync", NavigationSessionProfiles.load(CONFIG),
                                planner_worker=InlinePlannerWorker(),
                                motion_worker=InlineMotionWorker(),
                                observation_adapter=runtime.navigation_observation_adapter,
                                clock_ns=lambda: clock[0])
    driver = MovingMeleeDriver(runtime, session, clock_ns=lambda: clock[0])
    driver.start(CombatTargetV1("melee-task", "melee-goal", 1, backend.episode, TRACK),
                 clock[0])
    return MeleeSyncCase(clock, backend, runtime, session, driver, trace)


class MeleeSyncHandoffTests(unittest.TestCase):
    def case(self):
        case = build_melee_sync_case()
        self.addCleanup(case.close)
        return case

    def advance_to(self, case, phase):
        jumped = False
        for _ in range(180):
            approach = case.driver.approach_driver
            self.assertIsNotNone(approach, case.driver.report)
            self.assertFalse(case.driver.report.terminal, case.driver.report)
            state = case.backend.state
            if phase == "approach" and state.on_ground and state.position[2] > 1.:
                return approach
            if phase == "airborne" and not state.on_ground:
                return approach
            if phase == "landing" and jumped and state.on_ground:
                return approach
            case.tick()
            jumped = jumped or any(action.movement.jump for action in case.backend.actions)
        self.fail("melee never reached phase " + phase)

    def check_cancel(self, phase):
        case = self.case()
        approach = self.advance_to(case, phase)
        source = approach.source
        self.assertIsNotNone(source)
        before = len(case.backend.actions)
        case.driver.cancel(BehaviorProfileV0(), "test_cancel_" + phase)
        for _ in range(120):
            if case.driver.report.terminal:
                break
            self.assertIs(case.driver.approach_driver, approach)
            self.assertIs(approach.source, source)
            case.tick()
        self.assertEqual(case.driver.report.state, "cancelled", case.driver.report)
        self.assertTrue(case.backend.state.on_ground)
        self.assertIsNone(approach.source)
        self.assertIsNone(case.driver.approach_driver)
        self.assertFalse(any(action.movement.jump for action in case.backend.actions[before:]))
        self.assertEqual(case.backend.damage_taken, 0.)

    def check_revision(self, phase):
        case = self.case()
        approach = self.advance_to(case, phase)
        source = approach.source
        before = len(case.backend.actions)
        case.backend.target = (.5, 64., 15.)
        target = replace(case.driver._target, revision=2)
        case.driver.replace_target(target, case.clock[0])
        self.assertIs(case.driver.approach_driver, approach)
        self.assertIs(approach.source, source)
        self.assertEqual(case.driver.report.target_revision, 2)
        for _ in range(180):
            if case.driver.strike_driver is not None:
                break
            self.assertFalse(case.driver.report.terminal, case.driver.report)
            if not case.backend.state.on_ground:
                self.assertIs(case.driver.approach_driver, approach)
                self.assertIs(approach.source, source)
            case.tick()
        self.assertIsNotNone(case.driver.strike_driver, case.driver.report)
        self.assertTrue(case.backend.state.on_ground)
        self.assertEqual(case.backend.damage_taken, 0.)
        if phase != "approach":
            self.assertFalse(any(action.movement.jump for action in case.backend.actions[before:]))

    def test_cancel_during_approach(self):
        self.check_cancel("approach")

    def test_cancel_during_airborne(self):
        self.check_cancel("airborne")

    def test_cancel_on_landing(self):
        self.check_cancel("landing")

    def test_target_revision_during_approach(self):
        self.check_revision("approach")

    def test_target_revision_during_airborne(self):
        self.check_revision("airborne")

    def test_target_revision_on_landing(self):
        self.check_revision("landing")

    def pending_case(self):
        case = build_melee_sync_case(pending_takeoff=True)
        self.addCleanup(case.close)
        for _ in range(180):
            self.assertFalse(case.driver.report.terminal, case.driver.report)
            case.tick()
            action = case.backend.pending_takeoff
            if action is not None:
                break
        else:
            self.fail("no takeoff admitted")
        self.assertIs(case.backend._client_timing.pending, action)
        self.assertTrue(case.backend.state.on_ground)
        self.assertIsNone(case.runtime.input_ledger.sample(action.first_effect_window.earliest_tick))
        self.assertFalse(any(sample.jump for sample in case.backend.sampled_inputs))
        self.assertTrue(case.session.has_owned_body_control)
        return case

    def test_cancel_while_first_jump_input_is_pending(self):
        case = self.pending_case()
        approach = case.driver.approach_driver
        source = approach.source
        case.driver.cancel(BehaviorProfileV0(), "cancel_pending_jump")
        for _ in range(120):
            if case.driver.report.terminal:
                break
            self.assertIs(case.driver.approach_driver, approach)
            self.assertIs(approach.source, source)
            case.tick()
        self.assertEqual(case.driver.report.state, "cancelled", case.driver.report)
        self.assertIsNone(approach.source)
        self.assertTrue(case.backend.state.on_ground)
        self.assertEqual(case.backend.damage_taken, 0.)

    def test_target_revision_while_first_jump_input_is_pending(self):
        case = self.pending_case()
        approach = case.driver.approach_driver
        source = approach.source
        case.backend.target = (.5, 64., 15.)
        case.driver.replace_target(replace(case.driver._target, revision=2), case.clock[0])
        self.assertIs(case.driver.approach_driver, approach)
        self.assertIs(approach.source, source)
        for _ in range(180):
            if case.driver.strike_driver is not None:
                break
            self.assertFalse(case.driver.report.terminal, case.driver.report)
            if not case.backend.state.on_ground:
                self.assertIs(case.driver.approach_driver, approach)
                self.assertIs(approach.source, source)
            case.tick()
        self.assertIsNotNone(case.driver.strike_driver, case.driver.report)
        self.assertEqual(case.driver.report.target_revision, 2)
        self.assertTrue(case.backend.state.on_ground)
        self.assertEqual(case.backend.damage_taken, 0.)

    def test_target_entering_attack_range_in_air_keeps_landing_owner(self):
        case = self.case()
        approach = self.advance_to(case, "airborne")
        source = approach.source
        while case.backend.state.position[2] < 4.:
            self.assertFalse(case.backend.state.on_ground)
            case.tick()
        # The target now stands on the far side within melee reach. The
        # existing airborne lease must finish before combat takes the view.
        case.backend.target = (.5, 64., 6.5)
        observed_close_target = False
        for _ in range(30):
            if case.backend.state.on_ground:
                break
            self.assertIs(case.driver.approach_driver, approach)
            self.assertIs(approach.source, source)
            self.assertIsNone(case.driver.strike_driver)
            case.tick()
            fact = case.driver._fact
            observed_close_target = observed_close_target or (
                fact is not None and case.driver._within_attack_distance(fact))
        self.assertTrue(observed_close_target)
        self.assertTrue(case.backend.state.on_ground)
        self.assertEqual(case.backend.damage_taken, 0.)

    def test_fixture_reaches_real_long_jump(self):
        case = build_melee_sync_case()
        self.addCleanup(case.close)
        for _ in range(180):
            self.assertFalse(case.driver.report.terminal, case.driver.report)
            case.tick()
            if any(row.movement.jump for row in case.backend.actions):
                break
        else:
            self.fail("melee never submitted a jump")
        self.assertTrue(any(row.first_effect_window is not None
                            for row in case.backend.actions if row.movement.jump))
        self.assertTrue(case.session.has_owned_body_control)


if __name__ == "__main__":
    unittest.main()
