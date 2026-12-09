from dataclasses import replace
import unittest

from mc2p.motion_nav.action_route import ActionRoute, WalkSegment
from mc2p.motion_nav.action_route_executor import ActionRouteState
from mc2p.motion_nav.fixed_route import FixedRoute, FixedRouteConfig, FixedRouteController, FixedRouteState, RoutePoint
from mc2p.contracts.common import ContractViolation
from mc2p.contracts.action_v1 import MovementV1
from mc2p.motion_nav.world_model import BlockGeometry, ObservationStamp, WorldQueryCache
from mc2p.motion_nav.ground_motion import PlanarBodyState
from mc2p.motion_nav.movement_transition import MovementMode, ResourceState
from mc2p.motion_nav.online_motion import project_movement_command
from mc2p.motion_nav.physics_adapter import PhysicsWorldView, build_physics_state
from mc2p.motion_nav.physics_1_21 import step
from mc2p.motion_nav.physics_types import JAVA_1_21_RULESET
from tests.motion_nav import test_b08_ground_modes as b08
from tests.motion_nav.test_fixed_route_walk import FlatFixture


class ContinuousSprintHandoffTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        b08.B08GroundModeTests.setUpClass.__func__(cls)

    transition = b08.B08GroundModeTests.transition
    executor = b08.B08GroundModeTests.executor

    @staticmethod
    def physics(frame):
        return build_physics_state(frame, JAVA_1_21_RULESET, {
            "jumping_cooldown_ticks": 0, "movement_speed_attribute": .1,
            "step_height_blocks": .6, "gravity_attribute": .08,
            "jump_strength_attribute": .42,
        }).state

    def test_sprint_to_walk_keeps_forward_input_at_shared_boundary(self):
        fixture = FlatFixture()
        initial = fixture.frame(0, PlanarBodyState(.5, .5, 0, 0, 0))
        route = ActionRoute("d147-sprint-walk", (
            WalkSegment(FixedRoute("sprint-prefix", (
                RoutePoint(.5, 1., .5), RoutePoint(.5, 1., 5.5))),
                ((0, 1, 0), (0, 1, 5)), (), self.transition(MovementMode.SPRINT)),
            WalkSegment(FixedRoute("walk-tail", (
                RoutePoint(.5, 1., 5.5), RoutePoint(.5, 1., 8.5))),
                ((0, 1, 5), (0, 1, 8)), (), self.transition(MovementMode.WALK)),
        ))
        executor = self.executor()
        executor.start(route, initial)
        frame = fixture.frame(1, PlanarBodyState(.5, 5.5, 0, 3.064335, 0))
        frame = replace(frame, body=replace(frame.body, is_sprinting=True))
        decision = executor.decide(frame)
        self.assertIs(decision.state, ActionRouteState.RUNNING)
        self.assertEqual(decision.action_index, 1)
        self.assertGreater(decision.movement.forward, 0)
        self.assertFalse(decision.movement.sprint)

    def test_sprint_tracking_keeps_forward_across_one_block_route_points(self):
        fixture = FlatFixture()
        frame = fixture.frame(0, PlanarBodyState(.5, .5, 0, 0, 0))
        frame = replace(frame, body=replace(frame.body,
            velocity_blocks_per_second=(0., -1.568000030517578, 0.)))
        sprint = self.profiles.require(MovementMode.SPRINT)
        controller = FixedRouteController(sprint.motion, mode_profile=sprint)
        controller.start(FixedRoute("d147b-grid-straight", tuple(
            RoutePoint(.5, 1., z + .5) for z in range(16))), frame)
        state = self.physics(frame)
        world = PhysicsWorldView(frame.world, JAVA_1_21_RULESET)
        for tick in range(40):
            body = PlanarBodyState(state.position[0], state.position[2],
                state.velocity_blocks_per_tick[0] * 20,
                state.velocity_blocks_per_tick[2] * 20, state.yaw_radians)
            frame = fixture.frame(tick, body)
            frame = replace(frame, body=replace(frame.body, is_sprinting=state.sprinting,
                velocity_blocks_per_second=tuple(v * 20 for v in state.velocity_blocks_per_tick)))
            decision = controller.decide(frame, physics_state=state)
            self.assertIs(decision.state, FixedRouteState.RUNNING)
            self.assertGreater(decision.movement.forward, 0,
                (tick, state.position, decision.reason))
            state = step(state, project_movement_command(state, decision.movement).tick_input,
                         world, JAVA_1_21_RULESET).next_state
            self.assertIsNotNone(state)

    def test_sprint_keeps_forward_until_continuous_walk_takes_ownership(self):
        fixture = FlatFixture()
        # The observed straight-20 state immediately before its old tick72 gap,
        # translated eight blocks to stay inside this fixture's known floor.
        initial = fixture.frame(0, PlanarBodyState(
            .4699717986547214, 10.228259329750003,
            .2726560682151305, 2.93828775236598, 0.))
        initial = replace(initial, body=replace(initial.body, is_sprinting=True,
            velocity_blocks_per_second=(.2726560682151305, -1.568000030517578, 2.93828775236598)))
        route = ActionRoute("d147b-moving-interface", (
            WalkSegment(FixedRoute("d147b-sprint-prefix", (
                RoutePoint(.5, 1., .5), RoutePoint(.5, 1., 10.5))),
                ((0, 1, 0), (0, 1, 10)), (), self.transition(MovementMode.SPRINT)),
            WalkSegment(FixedRoute("d147b-walk-suffix", (
                RoutePoint(.5, 1., 10.5), RoutePoint(.5, 1., 13.5))),
                ((0, 1, 10), (0, 1, 13)), (), self.transition(MovementMode.WALK)),
        ))
        executor = self.executor()
        executor.start(route, initial)
        state = self.physics(initial)
        world = PhysicsWorldView(initial.world, JAVA_1_21_RULESET)
        reached_walk = False
        for tick in range(4):
            body = PlanarBodyState(state.position[0], state.position[2],
                state.velocity_blocks_per_tick[0] * 20,
                state.velocity_blocks_per_tick[2] * 20, state.yaw_radians)
            frame = fixture.frame(tick, body)
            frame = replace(frame, body=replace(frame.body, is_sprinting=state.sprinting,
                velocity_blocks_per_second=tuple(v * 20 for v in state.velocity_blocks_per_tick)))
            decision = executor.decide(frame)
            self.assertIs(decision.state, ActionRouteState.RUNNING)
            self.assertGreater(decision.movement.forward, 0,
                (tick, state.position, decision.reason_code, decision.action_index))
            if decision.action_index == 1:
                self.assertFalse(decision.movement.sprint)
                reached_walk = True
                break
            state = step(state, project_movement_command(state, decision.movement).tick_input,
                         world, JAVA_1_21_RULESET).next_state
            self.assertIsNotNone(state)
        self.assertTrue(reached_walk)

    def test_moving_scoring_prefix_stops_at_corner_or_height_change(self):
        fixture = FlatFixture()
        frame = fixture.frame(0, PlanarBodyState(.5, 4.95, 0., 3.064335, 0.))
        frame = replace(frame, body=replace(frame.body, is_sprinting=True))
        sprint = self.profiles.require(MovementMode.SPRINT)
        route = FixedRoute("d147b-prefix-boundary", (
            RoutePoint(.5, 1., .5), RoutePoint(.5, 1., 5.5)))
        for name, end, blocked in (("straight", RoutePoint(.5, 1., 9.5), False),
                                   ("corner", RoutePoint(4.5, 1., 6.5), True),
                                   ("height", RoutePoint(.5, 2., 9.5), True)):
            with self.subTest(boundary=name):
                following = FixedRoute(f"d147b-next-{name}", (
                    RoutePoint(.5, 1., 5.5), RoutePoint(.5, 1., 6.5), end))
                controller = FixedRouteController(sprint.motion,
                    FixedRouteConfig(input_lease_ticks=8), mode_profile=sprint,
                    handoff_route=following)
                controller.start(route, frame)
                candidate = controller._evaluate_candidate(frame, controller._planar(frame),
                    MovementV1(forward=1), (.5, 5.5), braking=False,
                    query_cache=WorldQueryCache(frame.world))
                self.assertEqual(candidate.blocked, blocked)

    def test_moving_scoring_route_requires_shared_ground_endpoint(self):
        fixture = FlatFixture()
        frame = fixture.frame(0, PlanarBodyState(.5, .5, 0., 0., 0.))
        sprint = self.profiles.require(MovementMode.SPRINT)
        controller = FixedRouteController(sprint.motion, mode_profile=sprint,
            handoff_route=FixedRoute("d147b-wrong-entry", (
                RoutePoint(.5, 1., 6.5), RoutePoint(.5, 1., 9.5))))
        with self.assertRaises(ContractViolation):
            controller.start(FixedRoute("d147b-original-end", (
                RoutePoint(.5, 1., .5), RoutePoint(.5, 1., 5.5))), frame)

    def test_moving_scoring_does_not_bypass_whole_lease_collision_check(self):
        fixture = FlatFixture()
        fixture.world.observe_blocks(ObservationStamp(fixture.session, 1, 1, "test-clock", 50_000_000),
            {(x, y, 3): BlockGeometry.full_cube("minecraft:stone")
             for x in (-1, 0, 1) for y in (1, 2)})
        frame = fixture.frame(0, PlanarBodyState(.5, 2.4, 0., 3.064335, 0.))
        frame = replace(frame, body=replace(frame.body, is_sprinting=True))
        sprint = self.profiles.require(MovementMode.SPRINT)
        controller = FixedRouteController(sprint.motion, mode_profile=sprint,
            handoff_route=FixedRoute("d147b-wall-tail", (
                RoutePoint(.5, 1., 10.5), RoutePoint(.5, 1., 13.5))))
        controller.start(FixedRoute("d147b-wall-approach", (
            RoutePoint(.5, 1., .5), RoutePoint(.5, 1., 10.5))), frame)
        decision = controller.decide(frame)
        self.assertLessEqual(decision.movement.forward, 0)

    def test_sprint_faces_the_next_straight_before_requesting_forward(self):
        fixture = FlatFixture()
        initial = fixture.frame(0, PlanarBodyState(.5, .5, 0, 0, 0))
        route = ActionRoute("east-sprint", (
            WalkSegment(FixedRoute("east-straight", (
                RoutePoint(.5, 1., .5), RoutePoint(10.5, 1., .5))),
                ((0, 1, 0), (10, 1, 0)), (), self.transition(MovementMode.SPRINT)),
        ))
        executor = self.executor()
        executor.start(route, initial)
        decision = executor.decide(initial)
        self.assertIs(decision.state, ActionRouteState.RUNNING)
        self.assertTrue(decision.movement.sprint)
        self.assertGreater(decision.movement.forward, 0)
        self.assertEqual(decision.look.yaw_delta_degrees, -90.)
        self.assertEqual(decision.input_lease_ticks, 1)

    def test_reentered_sprint_segment_rechecks_remaining_distance_and_food(self):
        fixture = FlatFixture()
        transition = replace(self.transition(MovementMode.SPRINT),
            minimum_entry_resources=ResourceState((("food_points", 10.),)))
        route = ActionRoute("reentered-sprint", (
            WalkSegment(FixedRoute("reentered-straight", (
                RoutePoint(.5, 1., .5), RoutePoint(.5, 1., 10.5))),
                ((0, 1, 0), (0, 1, 10)), (), transition),
        ))
        for z, food in ((9.5, 20), (.5, 9)):
            with self.subTest(position=z, food=food):
                frame = fixture.frame(0, PlanarBodyState(.5, z, 0, 2.5, 0))
                frame = replace(frame, body=replace(frame.body, food_points=food))
                executor = self.executor()
                executor.start(route, frame)
                decision = executor.decide(frame)
                self.assertIs(decision.state, ActionRouteState.RUNNING)
                self.assertFalse(decision.movement.sprint)

    def test_food_drop_changes_remaining_segment_to_walk_without_failure(self):
        fixture = FlatFixture()
        initial = fixture.frame(0, PlanarBodyState(.5, .5, 0, 0, 0))
        sprint = replace(self.profiles.require(MovementMode.SPRINT), minimum_food_points=10)
        walk = self.profiles.require(MovementMode.WALK)
        controller = FixedRouteController(sprint.motion, mode_profile=sprint,
                                          fallback_mode_profile=walk)
        controller.start(FixedRoute("food-drop", (
            RoutePoint(.5, 1., .5), RoutePoint(.5, 1., 10.5))), initial)
        frame = fixture.frame(1, PlanarBodyState(.5, 2.5, 0, 3.064335, 0))
        frame = replace(frame, body=replace(frame.body, is_sprinting=True, food_points=9))
        decision = controller.decide(frame)
        self.assertIs(decision.state, FixedRouteState.RUNNING)
        self.assertGreater(decision.movement.forward, 0)
        self.assertFalse(decision.movement.sprint)
        self.assertIs(controller.mode_profile.mode, MovementMode.WALK)
        self.assertEqual(controller.profile, walk.motion)
        # Raising food again does not revive this segment's old permission.
        later = fixture.frame(2, PlanarBodyState(.5, 2.75, 0, 2.743, 0))
        later = replace(later, body=replace(later.body, food_points=20))
        self.assertFalse(controller.decide(later).movement.sprint)

    def test_formal_walk_tail_keeps_moving_while_actual_inertia_decreases(self):
        fixture = FlatFixture()
        frame = fixture.frame(0, PlanarBodyState(.5, 5.5, 0, 3.064335, 0))
        frame = replace(frame, body=replace(frame.body, is_sprinting=True,
            velocity_blocks_per_second=(0., -1.568000030517578, 3.064335)))
        walk = self.profiles.require(MovementMode.WALK)
        controller = FixedRouteController(walk.motion, mode_profile=walk,
            entry_mode_profile=self.profiles.require(MovementMode.SPRINT))
        controller.start(FixedRoute("formal-tail", (
            RoutePoint(.5, 1., 5.5), RoutePoint(.5, 1., 8.5))), frame)
        state = self.physics(frame)
        velocities = []
        decisions = []
        world = PhysicsWorldView(frame.world, JAVA_1_21_RULESET)
        for tick in range(50):
            body = PlanarBodyState(state.position[0], state.position[2],
                state.velocity_blocks_per_tick[0] * 20,
                state.velocity_blocks_per_tick[2] * 20, state.yaw_radians)
            frame = fixture.frame(tick, body)
            frame = replace(frame, body=replace(frame.body, is_sprinting=state.sprinting,
                velocity_blocks_per_second=tuple(v * 20 for v in state.velocity_blocks_per_tick)))
            decision = controller.decide(frame, physics_state=state)
            decisions.append(decision)
            velocities.append(body.velocity_z)
            if decision.state is FixedRouteState.SUCCEEDED:
                break
            self.assertIn(decision.state, {FixedRouteState.RUNNING, FixedRouteState.BRAKING}, decision)
            self.assertFalse(decision.movement.sprint)
            state = step(state, project_movement_command(state, decision.movement).tick_input,
                         world, JAVA_1_21_RULESET).next_state
            self.assertIsNotNone(state)
        self.assertIs(decisions[-1].state, FixedRouteState.SUCCEEDED)
        self.assertGreater(decisions[0].movement.forward, 0)
        self.assertGreater(decisions[0].physics_steps, 0)
        self.assertGreater(velocities[0], velocities[1])
        self.assertGreater(velocities[1], velocities[2])
        self.assertTrue(all(speed > 1. for speed in velocities[:6]))


def sprint_trace_gaps(rows):
    """List every requested/sampled zero-forward Sprint tick, without hiding holds.

    Classification names describe declared controller intent only. A safety
    hold remains in the output so its underlying constraint can be reviewed.
    """
    gaps = []
    for row in rows:
        issued = [entry.get("movement", {})
                  for entry in row.get("issued_movement_v1", ())]
        bad_issued = [movement for movement in issued
                      if movement.get("sprint") and movement.get("forward", 0) == 0]
        sampled = row.get("sampled_input", {})
        bad_sampled = bool(sampled.get("sprint") and sampled.get("forward", 0) == 0)
        if not bad_issued and not bad_sampled:
            continue
        reason = row.get("session_reason", "")
        state = row.get("fixed_route_state")
        declared = [entry for entry in row.get("ground_controller_decisions", ())
                    if entry.get("movement", {}).get("sprint")
                    and entry.get("movement", {}).get("forward", 0) == 0]
        if declared:
            reason, state = declared[-1].get("reason", reason), declared[-1].get("state", state)
        if state == "cancelling" or reason.startswith("cancel_"):
            category = "declared_cancellation"
        elif state == "braking" or reason in {
                "goal_braking", "completion_region_tail_braking", "corner_speed_control"}:
            category = "declared_deceleration"
        elif state in {"needs_information", "blocked", "needs_replan", "unsupported"}:
            category = "declared_safety_hold"
        elif reason.startswith("tracking_") or reason == "ground_mode_confirmation_pending":
            category = "unintended_tracking_gap"
        else:
            category = "unexplained_gap"
        gaps.append(dict(
            movement_tick=row.get("movement_tick", row.get("tick")),
            category=category, reason=reason, fixed_route_state=state,
            sample_state=row.get("sample_state"), issued=bad_issued,
            sampled=sampled if bad_sampled else None,
            actual_sprinting=row.get("actual_sprinting"),
            actual_profile_mode=row.get("actual_profile_mode"),
            action_transition_mode=row.get("action_transition_mode"),
            action_index=row.get("action_index"), position=row.get("position"),
            velocity=row.get("velocity"),
        ))
    return gaps


class SprintTraceScanTests(unittest.TestCase):
    def test_tracking_gap_is_detected_in_both_issued_and_leased_sample(self):
        rows = [dict(movement_tick=25, session_reason="tracking_fixed_route",
                     sample_state="leased", actual_sprinting=False,
                     issued_movement_v1=[dict(movement=dict(forward=0, strafe=0, sprint=True))],
                     sampled_input=dict(forward=0, strafe=0, sprint=True)),
                dict(movement_tick=26, session_reason="ground_mode_confirmation_pending",
                     sampled_input=dict(forward=1, strafe=0, sprint=True))]
        gaps = sprint_trace_gaps(rows)
        self.assertEqual(len(gaps), 1)
        self.assertEqual(gaps[0]["category"], "unintended_tracking_gap")
        self.assertEqual(gaps[0]["movement_tick"], 25)
        self.assertTrue(gaps[0]["issued"])
        self.assertIsNotNone(gaps[0]["sampled"])

    def test_declared_braking_and_safety_holds_stay_visible(self):
        rows = [dict(movement_tick=2, fixed_route_state="braking", session_reason="goal_braking",
                     sampled_input=dict(forward=0, sprint=True)),
                dict(movement_tick=3, fixed_route_state="blocked", session_reason="no_safe_ground_candidate",
                     issued_movement_v1=[dict(movement=dict(forward=0, sprint=True))]),
                dict(movement_tick=4, sampled_input=dict(forward=0, sprint=True))]
        self.assertEqual([row["category"] for row in sprint_trace_gaps(rows)],
                         ["declared_deceleration", "declared_safety_hold", "unexplained_gap"])

    def test_walk_neutral_and_forward_sprint_are_not_gaps(self):
        self.assertEqual(sprint_trace_gaps([
            dict(sampled_input=dict(forward=0, sprint=False)),
            dict(sampled_input=dict(forward=1, sprint=True)),
        ]), [])


if __name__ == "__main__":
    unittest.main()
