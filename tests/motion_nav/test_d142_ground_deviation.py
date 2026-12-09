from dataclasses import replace
from pathlib import Path
import unittest
from unittest.mock import patch

from mc2p.contracts.action_v1 import MovementV1
from mc2p.motion_nav.fixed_route import (
    FixedRoute, FixedRouteController, FixedRouteState, RoutePoint,
)
from mc2p.motion_nav.geometry import QueryStatus, query_support, sweep
from mc2p.motion_nav.ground_motion import PlanarBodyState
from mc2p.motion_nav.movement_transition import MovementMode
from mc2p.motion_nav.navigation_session import NavigationSession, NavigationSessionProfiles
from mc2p.motion_nav.navigation_lifecycle import NavigationTransitionAction
from mc2p.motion_nav.online_motion import MotionTickPhase, StateAnchor
from mc2p.motion_nav.physics_types import JAVA_1_21_RULESET
from mc2p.motion_nav.runtime_adapter import BodyState, NavigationFrame
from mc2p.motion_nav.safety import evaluate_body_release_state, released_ground_tail
from mc2p.motion_nav.world_model import ObservationStamp
from tests.motion_nav.test_fixed_route_walk import FlatFixture, profile
from tests.motion_nav.test_navigation_session import _source
from tests.sim.backend import CalculatorBackend, Perturbations, Scene
from tests.sim.runner import LatencyMotionWorker, Scenario, run


ROOT = Path(__file__).resolve().parents[2]


class GroundDeviationTests(unittest.TestCase):
    def test_near_full_speed_push_replans_and_completes(self):
        scene = Scene({(x, 63, z): "minecraft:stone"
                       for x in range(-4, 5) for z in range(-2, 16)},
                      ((-6, 6), (60, 69), (-4, 18)))
        for name, impulse in (("side", (.4, 0., 0.)),
                              ("forward", (0., 0., .15)),
                              ("airborne", (0., .36, -.4))):
            with self.subTest(name=name):
                result = run(Scenario(
                    name, scene, (.5, 64., .5), (.5, 64., 11.5),
                    perturbations=Perturbations(impulses={23: impulse}),
                    max_ticks=250,
                ), motion_factory=LatencyMotionWorker)
                self.assertTrue(any(tick == 23 for _, tick in result.applied_perturbations))
                self.assertEqual(result.violations, [])
                self.assertEqual(result.damage, 0.)
                self.assertEqual(result.outcome, "success", result.reason)
                before_push = next(row for row in result.trace if row["movement_tick"] == 22)
                self.assertGreater(before_push["velocity"][2], .117)
                replanned = next(row for row in result.trace if row["request_generation"] > 1)
                self.assertTrue(replanned["on_ground"])
                if name == "airborne":
                    airborne = [row for row in result.trace if not row["on_ground"]]
                    self.assertTrue(airborne)
                    self.assertGreater(replanned["movement_tick"], airborne[-1]["movement_tick"])

    def test_airborne_deviation_waits_until_landing_even_if_height_recovers(self):
        fixture = FlatFixture()
        body = PlanarBodyState(.5, .5, 0., 0., 0.)
        controller = FixedRouteController(profile())
        controller.start(FixedRoute("landing-replan", (
            RoutePoint(.5, 1., .5), RoutePoint(.5, 1., 5.5),
        )), fixture.frame(0, body))
        for tick, height in ((1, 1.4), (2, 1.0)):
            decision = controller.decide(fixture.frame(tick, body, body_y=height, on_ground=False))
            self.assertIs(decision.state, FixedRouteState.RUNNING)
            self.assertEqual(decision.reason, "ordinary_ground_state_lost_awaiting_landing")
            self.assertEqual(decision.movement, MovementV1())
        landed = controller.decide(fixture.frame(3, body))
        self.assertIs(landed.state, FixedRouteState.NEEDS_REPLAN)
        self.assertEqual(landed.movement, MovementV1())

    def test_grounded_height_and_speed_deviations_request_replan(self):
        for height, speed, reason in ((1.2, 0., "fixed_route_level_mismatch"),
                                      (1., 8., "ordinary_ground_speed_outside_model")):
            with self.subTest(reason=reason):
                fixture = FlatFixture()
                body = PlanarBodyState(.5, .5, 0., 0., 0.)
                controller = FixedRouteController(profile())
                controller.start(FixedRoute(reason, (
                    RoutePoint(.5, 1., .5), RoutePoint(.5, 1., 5.5),
                )), fixture.frame(0, body))
                decision = controller.decide(fixture.frame(
                    1, replace(body, velocity_z=speed), body_y=height))
                self.assertIs(decision.state, FixedRouteState.NEEDS_REPLAN)
                self.assertEqual(decision.reason, reason)

    def test_ground_pose_loss_replans_and_mode_air_loss_waits(self):
        fixture = FlatFixture()
        body = PlanarBodyState(.5, .5, 0., 0., 0.)
        initial = fixture.frame(0, body)
        route = FixedRoute("pose-replan", (RoutePoint(.5, 1., .5), RoutePoint(.5, 1., 5.5)))
        controller = FixedRouteController(profile())
        controller.start(route, initial)
        crouched = replace(fixture.frame(1, body),
                           body=replace(fixture.frame(1, body).body, pose="crouching"))
        decision = controller.decide(crouched)
        self.assertIs(decision.state, FixedRouteState.NEEDS_REPLAN)
        self.assertEqual(decision.reason, "ordinary_ground_state_lost")
        sprint = NavigationSessionProfiles.load(ROOT / "config/motion-navigation").ground_modes.require(
            MovementMode.SPRINT)
        controller = FixedRouteController(sprint.motion, mode_profile=sprint)
        controller.start(route, initial)
        airborne = controller.decide(fixture.frame(1, body, body_y=1.4, on_ground=False))
        self.assertIs(airborne.state, FixedRouteState.RUNNING)
        self.assertEqual(airborne.reason, "ground_mode_ground_state_lost_awaiting_landing")
        self.assertEqual(airborne.movement, MovementV1())
        self.assertIs(controller.decide(fixture.frame(2, body)).state, FixedRouteState.NEEDS_REPLAN)

    def test_ownerless_wait_and_terminal_edge_brake_without_changing_result(self):
        for terminal in (NavigationTransitionAction.MARK_FAILED,
                         NavigationTransitionAction.MARK_COMPLETE,
                         NavigationTransitionAction.MARK_CANCELLED,
                         NavigationTransitionAction.MARK_CLOSED,
                         NavigationTransitionAction.BEGIN_PLANNING, None):
            with self.subTest(terminal=terminal):
                backend = CalculatorBackend([100_000_000], Scene(
                    {(x, 63, z): "minecraft:stone" for x in range(-1, 2) for z in range(-3, 1)},
                    ((-4, 4), (60, 69), (-5, 5))), (.5, 64., 1.27), 0.)
                backend.state = replace(backend.state, velocity_blocks_per_tick=(0., -.0784, .02))
                session = NavigationSession(
                    "edge-terminal", NavigationSessionProfiles.load(ROOT / "config/motion-navigation"),
                    clock_ns=lambda: 100_000_000,
                )
                self.addCleanup(session.close_resources_only)
                session.bind_source(_source())
                # Isolate the already ownerless business terminal from route stopping.
                if terminal is not None:
                    session._transition(terminal, "edge-test")
                expected = session.report
                violations = []
                for tick in range(1, 21):
                    state = backend.state
                    stamp = ObservationStamp(state.session, tick, tick, "sim", tick)
                    body = BodyState(state.session, tick, stamp, state.position,
                                     tuple(v * 20 for v in state.velocity_blocks_per_tick),
                                     state.yaw_radians, state.pitch_radians, state.pose,
                                     state.body_box, state.on_ground, state.horizontal_collision,
                                     state.vertical_collision, is_sneaking=state.sneaking,
                                     health_points=20.)
                    frame = NavigationFrame(state.session, body, backend.truth.view(), "fabric")
                    anchor = StateAnchor(state.session, tick, tick, MotionTickPhase.AFTER_MOVEMENT,
                                         None, None, JAVA_1_21_RULESET.ruleset_id,
                                         JAVA_1_21_RULESET.state_schema, "mc2p.input-projection.v1", state)
                    if tick == 1:
                        self.assertFalse(released_ground_tail(frame, state).completed)
                    proposal = session.propose(frame, anchor, 1_000_000_000)
                    self.assertEqual(proposal.report.reason, expected.reason)
                    self.assertEqual(proposal.report.state, expected.state)
                    intent = proposal.control_frame.intents[0].intent
                    movement = intent.movement
                    if tick == 1:
                        self.assertNotEqual(movement, MovementV1())
                        self.assertEqual(intent.valid_for_ticks, 1)
                        with patch.object(session, "_has_body_owner", return_value=True):
                            owned = session.propose(frame, anchor, 1_000_000_000)
                            self.assertTrue(all(item.intent.movement in (None, MovementV1())
                                                for item in owned.control_frame.intents))
                        stale = session.propose(
                            frame, replace(anchor, observation_sequence_id=tick + 1),
                            1_000_000_000,
                        )
                        self.assertTrue(all(item.intent.movement in (None, MovementV1())
                                            for item in stale.control_frame.intents))
                    backend.advance(
                        movement,
                        0. if intent.look is None else intent.look.yaw_delta_degrees,
                        0. if intent.look is None else intent.look.pitch_delta_degrees,
                    )
                    support = query_support(backend.state.body_box, frame.world)
                    if (not backend.state.on_ground or support.status is not QueryStatus.FEASIBLE
                            or sweep(backend.state.body_box, (0., 0., 0.), frame.world).status
                            is not QueryStatus.FEASIBLE):
                        violations.append(tick)
                self.assertEqual(violations, [])
                self.assertEqual(backend.state.position[1], 64.)
                self.assertEqual(backend.state.fall_distance_blocks, 0.)
                self.assertEqual(backend.damage_taken, 0.)
                self.assertEqual(backend.state.pose, "standing")
                self.assertTrue(evaluate_body_release_state(frame, backend.state).can_release)

    def test_ownerless_recovery_cannot_emit_input_without_bound_source(self):
        backend = CalculatorBackend([100_000_000], Scene(
            {(x, 63, z): "minecraft:stone" for x in range(-1, 2) for z in range(-3, 1)},
            ((-4, 4), (60, 69), (-5, 5))), (.5, 64., 1.27), 0.)
        state = replace(backend.state, velocity_blocks_per_tick=(0., -.0784, .02))
        stamp = ObservationStamp(state.session, 1, 1, "sim", 1)
        body = BodyState(state.session, 1, stamp, state.position,
                         tuple(v * 20 for v in state.velocity_blocks_per_tick),
                         state.yaw_radians, state.pitch_radians, state.pose, state.body_box,
                         state.on_ground, state.horizontal_collision, state.vertical_collision,
                         health_points=20.)
        frame = NavigationFrame(state.session, body, backend.truth.view(), "fabric")
        anchor = StateAnchor(state.session, 1, 1, MotionTickPhase.AFTER_MOVEMENT,
                             None, None, JAVA_1_21_RULESET.ruleset_id,
                             JAVA_1_21_RULESET.state_schema, "mc2p.input-projection.v1", state)
        session = NavigationSession(
            "unbound-recovery", NavigationSessionProfiles.load(ROOT / "config/motion-navigation"),
            clock_ns=lambda: 100_000_000,
        )
        self.addCleanup(session.close_resources_only)
        self.assertFalse(released_ground_tail(frame, state).completed)
        self.assertIsNone(session.propose(frame, anchor, 1_000_000_000).control_frame)


if __name__ == "__main__":
    unittest.main()
