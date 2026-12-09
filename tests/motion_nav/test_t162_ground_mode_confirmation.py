from __future__ import annotations

from dataclasses import replace
from pathlib import Path
import unittest

from mc2p.contracts.action_v1 import MovementV1
from mc2p.motion_nav.block_motion_traits import BlockMotionCatalog
from mc2p.motion_nav.environment_identity import load_frozen_environment
from mc2p.motion_nav.fixed_route import FixedRoute, FixedRouteController, RoutePoint
from mc2p.motion_nav.ground_modes import load_ground_mode_profiles
from mc2p.motion_nav.ground_motion import PlanarBodyState
from mc2p.motion_nav.movement_transition import MovementMode
from mc2p.motion_nav.world_model import BlockGeometry, ObservationStamp
from tests.motion_nav.test_fixed_route_walk import FlatFixture


CONFIG = Path(__file__).resolve().parents[2] / "config/motion-navigation"


class GroundModeConfirmationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        environment = load_frozen_environment(CONFIG / "environment-v1.json")
        catalog = BlockMotionCatalog.load(
            CONFIG / "block-motion-facts-1_21.json",
            CONFIG / "vanilla-block-registry-1_21.json",
        )
        cls.profiles = load_ground_mode_profiles(
            CONFIG / "ground-modes-b08-v1.json",
            environment=environment, catalog=catalog,
        )

    def test_walk_confirmation_can_keep_advancing_while_sprint_is_released(self):
        fixture = FlatFixture()
        frame = fixture.frame(0, PlanarBodyState(.5, .5, 0.0, .5, 0.0))
        frame = replace(frame, body=replace(frame.body, is_sprinting=True))
        walk = self.profiles.require(MovementMode.WALK)
        controller = FixedRouteController(walk.motion, mode_profile=walk)
        controller.start(FixedRoute("release-sprint", (
            RoutePoint(.5, 1.0, .5), RoutePoint(.5, 1.0, 6.5),
        )), frame)

        decision = controller.decide(frame)

        self.assertEqual(decision.reason, "ground_mode_confirmation_pending")
        self.assertGreater(decision.movement.forward, 0)
        self.assertFalse(decision.movement.sprint)
        released = fixture.frame(1, PlanarBodyState(.5, .6, 0.0, 1.0, 0.0))
        confirmed = controller.decide(released)
        self.assertEqual(confirmed.reason, "tracking_fixed_route")
        self.assertGreater(confirmed.movement.forward, 0)
        self.assertFalse(confirmed.movement.sprint)

    def test_mode_confirmation_does_not_allow_a_wall_collision(self):
        fixture = FlatFixture()
        stamp = ObservationStamp(fixture.session, 1, 1, "test-clock", 50_000_000)
        fixture.world.observe_blocks(stamp, {
            (x, y, 1): BlockGeometry.full_cube("minecraft:stone")
            for x in range(-1, 2) for y in (1, 2)
        })
        frame = fixture.frame(0, PlanarBodyState(.5, .65, 0.0, 0.0, 0.0))
        frame = replace(frame, body=replace(frame.body, is_sprinting=True))
        walk = self.profiles.require(MovementMode.WALK)
        controller = FixedRouteController(walk.motion, mode_profile=walk)
        controller.start(FixedRoute("wall-during-confirmation", (
            RoutePoint(.5, 1.0, .65), RoutePoint(.5, 1.0, 6.5),
        )), frame)

        decision = controller.decide(frame)

        self.assertLessEqual(decision.movement.forward, 0)
        self.assertFalse(decision.movement.sprint)

    def test_airborne_sprint_does_not_wait_for_mode_confirmation(self):
        fixture = FlatFixture()
        frame = fixture.frame(0, PlanarBodyState(.5, .5, 0.0, .5, 0.0),
                              body_y=1.3, on_ground=False)
        frame = replace(frame, body=replace(frame.body, is_sprinting=True))
        sprint = self.profiles.require(MovementMode.SPRINT)
        controller = FixedRouteController(sprint.motion, mode_profile=sprint)
        controller.start(FixedRoute("airborne-sprint", (
            RoutePoint(.5, 1.0, .5), RoutePoint(.5, 1.0, 6.5),
        )), frame)

        decision = controller.decide(frame)

        self.assertEqual(decision.reason, "ground_mode_ground_state_lost_awaiting_landing")
        self.assertEqual(decision.movement, MovementV1())

    def test_unconfirmed_sprint_release_still_times_out(self):
        fixture = FlatFixture()
        walk = self.profiles.require(MovementMode.WALK)
        frame = fixture.frame(0, PlanarBodyState(.5, .5, 0.0, .5, 0.0))
        frame = replace(frame, body=replace(frame.body, is_sprinting=True))
        controller = FixedRouteController(walk.motion, mode_profile=walk)
        controller.start(FixedRoute("unconfirmed-release", (
            RoutePoint(.5, 1.0, .5), RoutePoint(.5, 1.0, 6.5),
        )), frame)

        for sequence in range(walk.confirmation_ticks):
            observed = replace(frame, body=replace(frame.body, sequence_id=sequence))
            decision = controller.decide(observed)
            self.assertEqual(decision.reason, "ground_mode_confirmation_pending")
            self.assertGreater(decision.movement.forward, 0)
            controller.register_submission(0, control_sequence=sequence,
                requested_movement_tick=sequence)
        observed = replace(frame, body=replace(frame.body, sequence_id=walk.confirmation_ticks))
        decision = controller.decide(observed)

        self.assertEqual(decision.reason, "ground_mode_confirmation_timeout")
        self.assertEqual(decision.movement, MovementV1())

    def test_unselected_sprint_requests_do_not_spend_confirmation_ticks(self):
        fixture = FlatFixture()
        sprint = self.profiles.require(MovementMode.SPRINT)
        frame = fixture.frame(0, PlanarBodyState(.5, .5, 0.0, 0.0, 0.0))
        controller = FixedRouteController(sprint.motion, mode_profile=sprint)
        controller.start(FixedRoute("unselected-sprint", (
            RoutePoint(.5, 1.0, .5), RoutePoint(.5, 1.0, 6.5),
        )), frame)

        for sequence in range(sprint.confirmation_ticks * 3):
            observed = replace(frame, body=replace(frame.body, sequence_id=sequence))
            decision = controller.decide(observed)
            self.assertEqual(decision.reason, "ground_mode_confirmation_pending")
            self.assertTrue(decision.movement.sprint)

    def test_only_selected_confirmation_frames_count_and_each_counts_once(self):
        fixture = FlatFixture()
        sprint = self.profiles.require(MovementMode.SPRINT)
        frame = fixture.frame(0, PlanarBodyState(.5, .5, 0.0, 0.0, 0.0))
        controller = FixedRouteController(sprint.motion, mode_profile=sprint)
        controller.start(FixedRoute("interrupted-sprint-confirmation", (
            RoutePoint(.5, 1.0, .5), RoutePoint(.5, 1.0, 6.5),
        )), frame)

        for sequence in range(sprint.confirmation_ticks * 2):
            observed = replace(frame, body=replace(frame.body, sequence_id=sequence))
            decision = controller.decide(observed)
            self.assertEqual(decision.reason, "ground_mode_confirmation_pending")
            if sequence % 2:
                controller.register_submission(0, control_sequence=sequence,
                    requested_movement_tick=sequence)
                controller.register_submission(0, control_sequence=sequence,
                    requested_movement_tick=sequence)
        observed = replace(frame, body=replace(frame.body,
            sequence_id=sprint.confirmation_ticks * 2))
        decision = controller.decide(observed)

        self.assertEqual(decision.reason, "ground_mode_confirmation_timeout")
        self.assertEqual(decision.movement, MovementV1())


if __name__ == "__main__":
    unittest.main()
