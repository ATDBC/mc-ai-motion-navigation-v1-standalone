from dataclasses import replace
import math
from types import SimpleNamespace
import unittest

from mc2p.contracts.action_v1 import MovementV1
from mc2p.motion_nav.action_route import ActionRoute, WalkSegment
from mc2p.motion_nav.action_route_executor import ActionRouteExecutor
from mc2p.motion_nav.actions.profiles import ActionProfiles
from mc2p.motion_nav.fixed_route import (
    FixedRoute, FixedRouteController, FixedRouteState, RoutePoint,
)
from mc2p.motion_nav.ground_traversal import verify_ground_traversal
from mc2p.motion_nav.navigation_session import NavigationSession
from mc2p.motion_nav.online_motion import project_movement_command
from mc2p.motion_nav.physics_1_21 import step
from mc2p.motion_nav.physics_types import JAVA_1_21_RULESET
from mc2p.motion_nav.runtime_adapter import BodyState, NavigationFrame
from mc2p.motion_nav.world_model import ObservationStamp
from tests.motion_nav.test_fixed_route_walk import profile
from tests.motion_nav.test_ground_traversal import downhill_fixture, traversal_fixture


def frame_from_state(state, world, sequence):
    stamp = ObservationStamp(
        state.session, sequence, sequence, "continuous-height-test", 50_000_000,
    )
    body = BodyState(
        state.session, sequence, stamp, state.position,
        tuple(value * 20.0 for value in state.velocity_blocks_per_tick),
        state.yaw_radians, state.pitch_radians, state.pose, state.body_box,
        state.on_ground, state.horizontal_collision, state.vertical_collision,
        state.sprinting, state.sneaking, state.food_points,
        state.saturation_points, state.swimming, state.submerged_in_water,
        state.game_mode, state.fall_distance_blocks, (), state.climbing,
        state.fall_flying, state.flying, state.allow_flying,
        state.is_using_item,
    )
    return NavigationFrame(state.session, body, world._world, "test")


class ContinuousHeightExecutionTests(unittest.TestCase):
    def _direct_walk(self, route, frame, plan=None):
        executor = ActionRouteExecutor(profile(), ActionProfiles())
        walk = WalkSegment(route, ((0, 64, 0),), (), traversal_plan=plan)
        action_route = ActionRoute(route.route_id, (walk,))
        executor.start(action_route, frame)
        incumbent = SimpleNamespace(
            route=SimpleNamespace(action_route=action_route),
            executor=executor, action_index=0,
            requires_safe_handoff=executor.requires_safe_handoff,
        )
        session = SimpleNamespace(
            _supervisor=SimpleNamespace(incumbent_route=incumbent),
            _current_risk_action_has_started=lambda: False,
        )
        return executor, session

    def test_direct_walk_requires_observed_last_touchdown_and_same_height_tail(self):
        state, route, world, landings = downhill_fixture(2)
        proof = verify_ground_traversal(
            state, route, world, profile(), maximum_ticks=200, drop_landing=landings,
        ).plan
        self.assertIsNotNone(proof)
        executor, session = self._direct_walk(route, frame_from_state(state, world, 0), proof)

        landings_seen = 0
        previous = state
        for sequence, actual in enumerate(proof.trajectory, 1):
            frame = frame_from_state(actual, world, sequence)
            if actual.on_ground and not previous.on_ground:
                landings_seen += 1
            executor.decide(frame)
            with self.subTest(landings_seen=landings_seen, grounded=actual.on_ground,
                              sequence=sequence):
                self.assertEqual(
                    NavigationSession._ordinary_walk_can_continue_during_direct(session, frame),
                    landings_seen == 2 and actual.on_ground,
                )
            if landings_seen == 2:
                airborne = frame_from_state(replace(actual, on_ground=False), world, sequence + 1)
                self.assertFalse(
                    NavigationSession._ordinary_walk_can_continue_during_direct(session, airborne)
                )
                another_height = frame_from_state(
                    replace(actual, position=(actual.position[0], actual.position[1] + .2,
                                              actual.position[2])),
                    world, sequence + 1,
                )
                self.assertFalse(
                    NavigationSession._ordinary_walk_can_continue_during_direct(session, another_height)
                )
                break
            previous = actual
        self.assertEqual(landings_seen, 2)

    def test_ordinary_direct_walk_still_accepts_grounded_walk(self):
        state, route, world, _ = downhill_fixture(1)
        route = replace(route, points=route.points[:2])
        frame = frame_from_state(state, world, 1)
        _, session = self._direct_walk(route, frame)

        self.assertTrue(NavigationSession._ordinary_walk_can_continue_during_direct(session, frame))
        airborne = frame_from_state(replace(state, on_ground=False), world, 2)
        self.assertFalse(NavigationSession._ordinary_walk_can_continue_during_direct(session, airborne))

    def test_verified_walk_brakes_into_next_jump_gap_entry(self):
        from tests.sim.backend import Perturbations
        from tests.sim.continuity_courses import all_courses, course_scene
        from tests.sim.runner import LatencyMotionWorker, Scenario, run

        course = next(course for course in all_courses() if course.name == "irregular-field")
        result = run(Scenario(
            course.name, course_scene(course), course.start, course.goal,
            yaw_degrees=course.yaw_degrees, damage_points=course.damage_budget,
            perturbations=Perturbations(impulses={47: (.15, 0., 0.)}),
            max_ticks=240,
        ), motion_factory=LatencyMotionWorker)

        self.assertEqual(result.outcome, "success", result.reason)
        self.assertEqual(result.damage, 0.)
        self.assertFalse(result.violations)
        approach = [
            row for row in result.trace
            if row["position"][1] == 65. and 7.38 <= row["position"][2] <= 7.62
        ]
        braking = next((
            row for row in approach
            if row["session_reason"] == "braking_verified_ground_traversal"
        ), None)
        self.assertIsNotNone(braking)
        entry = result.trace[result.trace.index(braking) - 1]
        vx, _, vz = entry["velocity"]
        self.assertTrue(entry["on_ground"])
        self.assertLessEqual(abs(entry["position"][0] - .5), .08)
        self.assertLessEqual(abs(entry["position"][2] - 7.5), .12)
        self.assertGreater(math.degrees(math.atan2(abs(vx), vz)), 5.)
        self.assertLessEqual(20. * math.hypot(vx, vz), 3.)
        self.assertTrue(any(
            row["action_kind"] == "JumpGapSegment"
            and row["session_reason"] == "submit_verified_command"
            and row["movement_tick"] > braking["movement_tick"]
            for row in result.trace
        ))
        self.assertNotIn("ground_traversal_stalled", {
            row["session_reason"] for row in result.trace
        })

    def _run(self, state, route, world, *, delay_first_release=False,
             delay_every_input=False, held_yaw_offset_degrees=0.0,
             proof_speed=0.0, actual_speed=None):
        direction = (
            -1.0 if route.points[-1].z < route.points[0].z else 1.0
        )
        state = replace(
            state,
            yaw_radians=(
                state.yaw_radians
                + held_yaw_offset_degrees * 3.141592653589793 / 180.0
            ),
            velocity_blocks_per_tick=(
                0.0, -0.0784000015258789, direction * proof_speed / 20.0,
            ),
        )
        proof = verify_ground_traversal(
            state, route, world, profile(), maximum_ticks=80,
        ).plan
        self.assertIsNotNone(proof)
        if actual_speed is not None:
            state = replace(
                state,
                velocity_blocks_per_tick=(
                    0.0, -0.0784000015258789,
                    direction * actual_speed / 20.0,
                ),
            )
        controller = FixedRouteController(profile())
        controller.start(route, frame_from_state(state, world, 0),
                         traversal_plan=proof)
        reasons = []
        airborne = False
        previous_movement = None
        delayed = False
        for sequence in range(1, 90):
            decision = controller.decide(
                frame_from_state(state, world, sequence),
            )
            reasons.append(decision.reason)
            if decision.state is FixedRouteState.SUCCEEDED:
                return state, reasons, airborne
            self.assertNotIn(decision.state, {
                FixedRouteState.FAILED, FixedRouteState.UNSUPPORTED,
                FixedRouteState.BLOCKED, FixedRouteState.INPUT_LOST,
            }, msg=(sequence, decision.reason, state.position,
                    state.velocity_blocks_per_tick, state.on_ground))
            applied = decision.movement
            if delay_every_input:
                applied = previous_movement or MovementV1()
            if (delay_first_release and not delayed
                    and previous_movement is not None
                    and previous_movement.forward != 0
                    and decision.movement.forward == 0):
                applied = previous_movement
                delayed = True
            projected = project_movement_command(state, applied)
            self.assertIsNotNone(projected.tick_input)
            calculated = step(
                state, projected.tick_input, world, JAVA_1_21_RULESET,
            )
            self.assertIsNotNone(calculated.next_state)
            state = calculated.next_state
            airborne = airborne or not state.on_ground
            previous_movement = decision.movement
        self.fail("continuous-height route did not finish")

    def test_two_half_block_ascents_execute_without_static_step_stop(self):
        state, route, world = traversal_fixture()

        final, reasons, _ = self._run(state, route, world)

        self.assertAlmostEqual(final.position[1], 2.0)
        self.assertIn("tracking_verified_ground_traversal", reasons)
        self.assertNotIn("ordinary_ground_state_lost", reasons)

    def test_two_half_block_descents_allow_planned_short_airborne_motion(self):
        state, route, world = traversal_fixture()
        downhill = replace(
            route,
            route_id="continuous-downhill",
            points=tuple(reversed(route.points)),
        )
        state = replace(
            state,
            position=(0.5, 2.0, 2.5),
            yaw_radians=3.141592653589793,
        )

        final, reasons, airborne = self._run(state, downhill, world)

        self.assertTrue(airborne)
        self.assertAlmostEqual(final.position[1], 1.0)
        self.assertNotIn("ordinary_ground_state_lost", reasons)

    def test_one_tick_late_release_stays_inside_verified_tracking_envelope(self):
        state, route, world = traversal_fixture()

        final, reasons, _ = self._run(
            state, route, world, delay_first_release=True,
        )

        self.assertAlmostEqual(final.position[1], 2.0)
        self.assertNotIn("ground_traversal_left_verified_envelope", reasons)

    def test_closed_loop_handles_yaw_speed_and_one_tick_input_delay(self):
        state, route, world = traversal_fixture()
        cases = (
            (state, route, 2.0),
            (replace(
                state,
                position=(0.5, 2.0, 2.5),
                yaw_radians=3.141592653589793,
            ), replace(
                route,
                route_id="continuous-downhill-robust",
                points=tuple(reversed(route.points)),
            ), 1.0),
        )
        for start, path, expected_y in cases:
            with self.subTest(route=path.route_id):
                final, reasons, _ = self._run(
                    start, path, world,
                    delay_every_input=True,
                    held_yaw_offset_degrees=45.0,
                    proof_speed=0.0,
                    actual_speed=2.0,
                )
                self.assertAlmostEqual(final.position[1], expected_y)
                self.assertNotIn(
                    "ground_traversal_left_verified_envelope", reasons,
                )

    def test_four_one_block_descents_remain_one_closed_loop_walk_when_input_is_late(self):
        from tests.motion_nav.test_continuous_descent import world_and_anchor

        anchor, world = world_and_anchor(stair_count=4, speed=1.5)
        route = FixedRoute(
            "four-continuous-descents",
            tuple(
                RoutePoint(.5, 64.0 - index, .5 + index)
                for index in range(5)
            ),
        )

        final, reasons, airborne = self._run(
            anchor.physics_state,
            route,
            world,
            delay_every_input=True,
            held_yaw_offset_degrees=45.0,
            proof_speed=1.5,
            actual_speed=2.0,
        )

        self.assertTrue(airborne)
        self.assertAlmostEqual(final.position[1], 60.0)
        self.assertNotIn("ordinary_ground_state_lost", reasons)
        self.assertNotIn(
            "ground_traversal_left_verified_envelope", reasons,
        )

    def _l_turn_three_block_drop_fixture(self):
        from mc2p.motion_nav.physics_adapter import PhysicsWorldView
        from mc2p.motion_nav.support_surfaces import HorizontalRegion
        from mc2p.motion_nav.world_model import BlockGeometry, WorldKnowledge, WorldSessionId
        from tests.motion_nav.test_b10_gap_solver import fixture as gap_fixture

        session = WorldSessionId("l-turn-three-block-drop-test")
        world = WorldKnowledge(session)
        stamp = ObservationStamp(session, 1, 1, "test", 1)
        blocks = {}
        for x in range(-1, 4):
            for z in range(28, 33):
                blocks[(x, 63, z)] = BlockGeometry.full_cube("minecraft:stone")
        for x in range(-1, 3):
            for y in (64, 65, 66):
                blocks[(x, y, 29)] = BlockGeometry.full_cube("minecraft:stone")
                blocks[(x, y, 32)] = BlockGeometry.full_cube("minecraft:stone")
        for y in (64, 65, 66):
            for z in (30, 31):
                blocks[(2, y, z)] = BlockGeometry.full_cube("minecraft:stone")
        world.confirm_air(stamp, tuple(
            (x, y, z)
            for x in range(-2, 5)
            for y in range(62, 71)
            for z in range(27, 34)
            if (x, y, z) not in blocks
        ))
        world.observe_blocks(stamp, blocks)
        anchor, _, _, _ = gap_fixture()
        entry_state = replace(
            anchor.physics_state,
            session=session,
            movement_tick_id=0,
            position=(2.3116, 67.0, 29.6238),
            velocity_blocks_per_tick=(-1.305 / 20.0, -0.0784000015258789, 0.549 / 20.0),
            yaw_radians=1.635,
            on_ground=True,
        )
        route = FixedRoute(
            "l-turn-three-block-drop",
            (
                RoutePoint(2.3116, 67.0, 29.6238),
                RoutePoint(1.5, 67.0, 29.5),
                RoutePoint(1.5, 64.0, 30.5),
                RoutePoint(0.5, 64.0, 30.5),
            ),
        )
        landings = ((2, HorizontalRegion(1.0, 30.0, 2.0, 31.0)),)
        physics_world = PhysicsWorldView(world.view(), JAVA_1_21_RULESET)
        proof = verify_ground_traversal(
            entry_state, route, physics_world, profile(),
            maximum_ticks=200, drop_landing=landings,
        ).plan
        self.assertIsNotNone(proof)
        return entry_state, route, physics_world, proof

    def test_three_block_drop_with_lower_turn_does_not_stall_on_upper_ledge(self):
        state, route, world, proof = self._l_turn_three_block_drop_fixture()
        controller = FixedRouteController(profile())
        controller.start(route, frame_from_state(state, world, 0), traversal_plan=proof)
        for sequence in range(1, 60):
            decision = controller.decide(frame_from_state(state, world, sequence),
                                         physics_state=state)
            if decision.state is FixedRouteState.SUCCEEDED:
                self.assertAlmostEqual(state.position[1], 64.0)
                self.assertLessEqual(
                    math.hypot(state.position[0] - 0.5, state.position[2] - 30.5), 0.35,
                )
                return
            self.assertIs(decision.state, FixedRouteState.RUNNING,
                          msg=(sequence, decision.reason, state.position))
            projected = project_movement_command(state, decision.movement)
            self.assertIsNotNone(projected.tick_input)
            calculated = step(state, projected.tick_input, world, JAVA_1_21_RULESET)
            self.assertIsNotNone(calculated.next_state)
            state = calculated.next_state
        self.fail(f"L-turn drop did not finish: pos={state.position}")

    def test_stationary_ledge_corner_never_loops_on_neutral_and_drops_cleanly(self):
        entry_state, route, world, proof = self._l_turn_three_block_drop_fixture()
        corner_state = replace(
            entry_state,
            position=(1.2365, 67.0, 30.2981),
            velocity_blocks_per_tick=(0.0, -0.0784000015258789, 0.0),
            yaw_radians=1.635,
            on_ground=True,
        )
        controller = FixedRouteController(profile())
        controller.start(route, frame_from_state(corner_state, world, 0), traversal_plan=proof)
        controller._segment_index = 1
        controller._progress = controller._geometry.cumulative[1] + 0.7981
        first = controller.decide(frame_from_state(corner_state, world, 1),
                                  physics_state=corner_state)
        self.assertIs(first.state, FixedRouteState.RUNNING)
        self.assertNotEqual(first.movement, MovementV1())
        state = corner_state
        for sequence in range(2, 60):
            decision = first if sequence == 2 else controller.decide(
                frame_from_state(state, world, sequence), physics_state=state,
            )
            if decision.state is FixedRouteState.SUCCEEDED:
                self.assertAlmostEqual(state.position[1], 64.0)
                return
            self.assertIs(decision.state, FixedRouteState.RUNNING,
                          msg=(sequence, decision.reason, state.position))
            projected = project_movement_command(state, decision.movement)
            calculated = step(state, projected.tick_input, world, JAVA_1_21_RULESET)
            state = calculated.next_state
        self.fail(f"corner drop did not finish: pos={state.position}")

    def test_traversal_stall_counts_grounded_neutral_frames_instead_of_hanging(self):
        state, route, world, proof = self._l_turn_three_block_drop_fixture()
        stopped = replace(
            state,
            position=(1.5, 67.0, 29.5),
            velocity_blocks_per_tick=(0.0, -0.0784000015258789, 0.0),
        )
        controller = FixedRouteController(profile())
        controller.start(route, frame_from_state(stopped, world, 0), traversal_plan=proof)
        # Simulate repeated neutral decisions while grounded without progress.
        for sequence in range(1, 23):
            controller._previous_movement = MovementV1()
            decision = controller.decide(frame_from_state(stopped, world, sequence),
                                         physics_state=stopped)
            if decision.state is FixedRouteState.NEEDS_REPLAN:
                self.assertEqual(decision.reason, "ground_traversal_stalled")
                self.assertEqual(sequence, 21)
                return
        self.fail("grounded neutral traversal did not trigger ground_traversal_stalled")

    def test_ordinary_braking_stall_counts_stopped_grounded_frames(self):
        from mc2p.motion_nav.ground_motion import PlanarBodyState
        from tests.motion_nav.test_fixed_route_walk import FlatFixture

        fixture = FlatFixture()
        route = FixedRoute("braking-stall", (RoutePoint(0.5, 1.0, 0.5), RoutePoint(0.5, 1.0, 3.5)))
        body = PlanarBodyState(0.5, 0.5, 0.0, 0.0, 0.0)
        controller = FixedRouteController(profile())
        controller.start(route, fixture.frame(0, body))
        controller._sync_takeoff_stopped = True
        for sequence in range(1, 23):
            decision = controller.decide(fixture.frame(sequence, body))
            if decision.state is FixedRouteState.BLOCKED:
                self.assertEqual(decision.reason, "fixed_route_stalled")
                self.assertEqual(sequence, 21)
                return
        self.fail("stopped BRAKING controller did not trigger fixed_route_stalled")


if __name__ == "__main__":
    unittest.main()
