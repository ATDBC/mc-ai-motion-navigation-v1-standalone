"""D150: preserve the existing entry and corner rules with tracking off/full."""
from dataclasses import replace
import math
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from mc2p.contracts.action_v1 import MovementV1
from mc2p.motion_nav.fixed_route import (
    DEFAULT_RISK_TIERED_TRACKING, FULL_RISK_TIERED_TRACKING,
    FixedRoute, FixedRouteConfig, FixedRouteController, RoutePoint, _Candidate,
)
from mc2p.motion_nav.ground_motion import PlanarBodyState
from mc2p.motion_nav.movement_transition import MovementMode
from mc2p.motion_nav.route_admission import RouteAdmitter
from mc2p.motion_nav.segment_entry import SegmentEntryWindow
from mc2p.motion_nav.world_model import BlockGeometry, ObservationStamp, WorldQueryCache
from tests.motion_nav.test_fixed_route_walk import FlatFixture, apply, profile
from tests.motion_nav import test_t151b_sprint_forward_entry as sprint_fixture


CONFIGS = (DEFAULT_RISK_TIERED_TRACKING, FULL_RISK_TIERED_TRACKING)


class EntryRuleBehaviorTests(unittest.TestCase):
    def controller(self, config, body, *, corner=False, strict=None, window=None):
        fixture = FlatFixture()
        points = ((RoutePoint(.5, 1., .5), RoutePoint(.5, 1., 2.5), RoutePoint(6.5, 1., 2.5))
                  if corner else (RoutePoint(.5, 1., .5), RoutePoint(.5, 1., 8.5)))
        controller = FixedRouteController(profile(),
            config=FixedRouteConfig(handoff_entry_window=window,
                                    corner_speed_blocks_per_second=1.20))
        controller.start(FixedRoute("docking-rule", points,
            risk_tiered_tracking=config, strict_entry_distance_blocks=strict), fixture.frame(0, body))
        return controller, fixture

    def test_stopping_inside_entry_still_brakes_with_off_and_full(self):
        window = SegmentEntryWindow((.5, 1., 8.5), (0., 1.), -.1, .1, .2,
            .9, 1.1, 0., .1, math.pi, frozenset({"standing"}),
            frozenset({MovementMode.WALK}), None, None, "docking-entry")
        body = PlanarBodyState(.5, 8.5, 0., .5, 0.)
        for config in CONFIGS:
            with self.subTest(config=config):
                controller, fixture = self.controller(config, body, window=window)
                decision = controller.decide(fixture.frame(1, body))
                self.assertEqual(decision.reason, "goal_braking")

    def test_only_full_safe_control_replaces_corner_brake(self):
        body = PlanarBodyState(.5, 1.6, 0., 2., 0.)
        for config in CONFIGS:
            with self.subTest(config=config):
                controller, fixture = self.controller(config, body, corner=True)
                decision = controller.decide(fixture.frame(1, body))
                if config.enabled:
                    self.assertNotEqual(decision.movement, MovementV1())
                    self.assertEqual(decision.reason, "tracking_fixed_route")
                else:
                    self.assertEqual(decision.movement, MovementV1())
                    self.assertEqual(decision.reason, "corner_speed_control")

    def test_near_strict_entry_keeps_corner_brake_with_off_and_full(self):
        body = PlanarBodyState(.5, 1.6, 0., 2., 0.)
        for config in CONFIGS:
            with self.subTest(config=config):
                controller, fixture = self.controller(config, body, corner=True, strict=1.)
                decision = controller.decide(fixture.frame(1, body))
                self.assertEqual(decision.reason, "corner_speed_control")
                self.assertEqual(decision.movement, MovementV1())

    def test_strict_entry_distance_changes_relaxed_eligibility_only_with_full(self):
        body = PlanarBodyState(.5, .5, 0., 3., 0.)
        for config in CONFIGS:
            for strict in (.55, 8.):
                with self.subTest(config=config, strict=strict):
                    controller, fixture = self.controller(config, body, strict=strict)
                    frame = fixture.frame(0, body)
                    checked = controller._evaluate_candidate(frame, body, MovementV1(forward=1),
                        (.5, 3.), braking=False, query_cache=WorldQueryCache(frame.world))
                    expected = ("eligible" if strict == 8. else "strict_entry_within_release_distance")
                    self.assertEqual(checked.relaxed_reason, expected if config.enabled else "disabled")
                    self.assertEqual(checked.relaxed_eligible, config.enabled and strict == 8.)


class RelaxedEntryBehaviorTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        sprint_fixture.SprintForwardEntryTests.setUpClass()
        cls.fixture = sprint_fixture.SprintForwardEntryTests()

    def inputs(self, config):
        candidate = self.fixture.candidate
        frame = self.fixture.observation((2., 1., 1.5), sprint=False)
        frame = replace(frame, body=replace(frame.body,
            velocity_blocks_per_second=(0., 0., 0.), yaw_radians=-math.pi/2))
        admitter = RouteAdmitter(risk_tiered_tracking=config)
        route = admitter._surface_action_route(candidate, frame, 0., (), "docking-relaxed")
        return admitter, admitter._risk_tiered_action_routes(route), candidate, frame

    def test_relaxed_proof_is_disabled_off_and_available_full(self):
        for config in CONFIGS:
            with self.subTest(config=config):
                admitter, route, candidate, frame = self.inputs(config)
                dependencies = admitter._relaxed_connection_dependencies(route, candidate, frame)
                if config.enabled:
                    self.assertTrue(dependencies)
                else:
                    self.assertIsNone(dependencies)

    def test_airborne_wrong_mode_missing_profile_and_speed_reject_before_probe(self):
        for config in CONFIGS:
            admitter, route, candidate, frame = self.inputs(config)
            missing = replace(candidate, ground_profile=None, ground_mode_profiles=())
            cases = ((candidate, replace(frame, body=replace(frame.body, is_on_ground=False))),
                     (candidate, replace(frame, body=replace(frame.body, is_sprinting=True))),
                     (candidate, replace(frame, body=replace(frame.body,
                         velocity_blocks_per_second=(100., 0., 0.)))),
                     (missing, frame))
            for chosen, observed in cases:
                with self.subTest(config=config, candidate=chosen is candidate, body=observed.body):
                    with patch.object(FixedRouteController, "_evaluate_candidate") as evaluate:
                        self.assertIsNone(admitter._relaxed_connection_dependencies(route, chosen, observed))
                    evaluate.assert_not_called()

    def test_relaxed_probes_stop_at_first_accepted_input_and_keep_order(self):
        admitter, route, candidate, frame = self.inputs(FULL_RISK_TIERED_TRACKING)
        seen = []

        def evaluate(controller, observed, body, movement, target, **kwargs):
            seen.append(movement)
            return _Candidate(movement, 0., (), len(seen) == 1, False, .006,
                              False, True, "eligible")

        with patch.object(FixedRouteController, "_evaluate_candidate", evaluate):
            result = admitter._relaxed_connection_dependencies(route, candidate, frame)
        self.assertEqual(result, ())
        self.assertEqual(seen, [MovementV1(forward=-1, strafe=-1), MovementV1(forward=-1)])

    def test_approaching_target_can_prove_entry_without_route_progress(self):
        admitter, route, candidate, frame = self.inputs(FULL_RISK_TIERED_TRACKING)

        def evaluate(controller, observed, body, movement, target, **kwargs):
            return _Candidate(movement, 0., (), False, False, 0., False, True, "eligible")

        def rollout(controller, body, movement, target, **kwargs):
            return SimpleNamespace(tracking_end=replace(body, x=target[0], z=target[1]))

        with patch.object(FixedRouteController, "_prepare_candidate_rollout", rollout), \
                patch.object(FixedRouteController, "_evaluate_candidate", evaluate) as evaluate_mock:
            self.assertEqual(admitter._relaxed_connection_dependencies(route, candidate, frame), ())

    def test_noneligible_unsafe_unknown_and_no_gain_inputs_cannot_prove_entry(self):
        admitter, route, candidate, frame = self.inputs(FULL_RISK_TIERED_TRACKING)
        for fields in (dict(relaxed_eligible=False), dict(blocked=True),
                       dict(unsupported=True), dict(missing=((0, 3, 0),)),
                       dict(progress_gain=.005)):
            seen = []

            def evaluate(controller, observed, body, movement, target, **kwargs):
                seen.append(movement)
                return replace(_Candidate(movement, 0., (), False, False, .006,
                    False, True, "eligible"), **fields)

            def rollout(controller, body, *args, **kwargs):
                return SimpleNamespace(tracking_end=body)

            with self.subTest(fields=fields), \
                    patch.object(FixedRouteController, "_prepare_candidate_rollout", rollout), \
                    patch.object(FixedRouteController, "_evaluate_candidate", evaluate):
                self.assertIsNone(admitter._relaxed_connection_dependencies(route, candidate, frame))
            self.assertEqual(len(seen), 8)
            self.assertNotIn(MovementV1(), seen)


class DockingRegressionTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        sprint_fixture.SprintForwardEntryTests.setUpClass()
        cls.candidate = sprint_fixture.SprintForwardEntryTests.candidate

    def test_level_walk_docks_at_the_farthest_proved_vertex(self):
        from mc2p.motion_nav.route_docking import RouteEntryKind, dock_route_entry
        frame = sprint_fixture.SprintForwardEntryTests().observation(sprint=False)
        entry = dock_route_entry(self.candidate, frame, starts_at_first_action=False,
                                 relaxed_admission=False)

        self.assertIs(entry.kind, RouteEntryKind.FORWARD)
        self.assertEqual(entry.entry_index, len(self.candidate.path) - 1)
        self.assertEqual(entry.forward.following, self.candidate.path[-1])
        self.assertTrue(entry.connection_dependencies)

    def test_strict_entry_release_distance_includes_cross_track(self):
        from mc2p.motion_nav.route_docking import strict_entry_within_release
        self.assertFalse(strict_entry_within_release(8., 8., 1., .5, .1))
        self.assertTrue(strict_entry_within_release(8., 8., 0., .5, .1))
        for distance, progress, release, tolerance in (
                (8., 7., .5, .1), (8., 7.5, .5, .1), (8., 8., 0., 0.)):
            with self.subTest(distance=distance, progress=progress):
                self.assertEqual(strict_entry_within_release(
                    distance, progress, 0., release, tolerance),
                    distance - progress <= release + tolerance)

    def test_full_returns_from_lateral_offset_at_strict_endpoint(self):
        fixture = FlatFixture()
        body = PlanarBodyState(2., 8.5, 0., 0., 0.)
        controller = FixedRouteController(profile())
        controller.start(FixedRoute('strict-endpoint-offset', (
            RoutePoint(.5, 1., .5), RoutePoint(.5, 1., 8.5)),
            risk_tiered_tracking=FULL_RISK_TIERED_TRACKING,
            strict_entry_distance_blocks=8.), fixture.frame(0, body))
        for tick in range(1, 61):
            decision = controller.decide(fixture.frame(tick, body))
            self.assertNotEqual(decision.reason, 'fixed_route_has_no_forward_control')
            body = apply(body, decision.movement, controller.profile)
            if abs(body.x - .5) <= controller.config.endpoint_tolerance_blocks:
                break
        self.assertLessEqual(abs(body.x - .5), controller.config.endpoint_tolerance_blocks)

    def test_relaxed_entry_rejects_a_gap_or_wall_on_the_straight_path(self):
        from mc2p.motion_nav.route_docking import dock_route_entry, RouteEntryKind
        for obstruction in ('gap', 'wall', 'none'):
            fixture = FlatFixture()
            stamp = ObservationStamp(fixture.session, 1, 1, 'test-clock', 50_000_000)
            if obstruction == 'gap':
                fixture.world.confirm_air(stamp, tuple(
                    (13, y, z) for y in (-1, 0) for z in range(-16, 17)))
            elif obstruction == 'wall':
                fixture.world.observe_blocks(stamp, {
                    (13, y, z): BlockGeometry.full_cube('minecraft:stone')
                    for y in (1, 2) for z in range(-16, 17)})
            frame = fixture.frame(2, PlanarBodyState(14.5, 1.5, 0., 0., 0.))
            for relaxed in (False, True):
                with self.subTest(obstruction=obstruction, relaxed=relaxed):
                    decision = dock_route_entry(self.candidate, frame,
                        starts_at_first_action=False, relaxed_admission=relaxed)
                    expected = (RouteEntryKind.RELAXED_PENDING
                                if relaxed and obstruction == 'none' else RouteEntryKind.REJECTED)
                    self.assertIs(decision.kind, expected)

    def test_ground_prefix_nearest_point_stops_at_a_strict_action(self):
        from mc2p.motion_nav.route_docking import ground_prefix_nearest_point
        fixture = FlatFixture()
        frame = fixture.frame(0, PlanarBodyState(7.5, 3.5, 0., 0., 0.))
        strict = replace(self.candidate.segments[1], transition=replace(
            self.candidate.segments[1].transition, mode=MovementMode.CROUCH))
        candidate = replace(self.candidate,
            segments=(self.candidate.segments[0], strict, *self.candidate.segments[2:]))
        self.assertEqual(ground_prefix_nearest_point(candidate, frame), (2.5, 1.5))
        # Segment interiors and endpoints are both eligible nearest points.
        self.assertEqual(ground_prefix_nearest_point(self.candidate, frame), (7.5, 1.5))
        end = fixture.frame(1, PlanarBodyState(14.5, 3.5, 0., 0., 0.))
        self.assertEqual(ground_prefix_nearest_point(self.candidate, end), (12.5, 1.5))

    def test_empty_ground_prefix_uses_the_path_start(self):
        from mc2p.motion_nav.route_docking import ground_prefix_nearest_point
        fixture = FlatFixture()
        frame = fixture.frame(0, PlanarBodyState(7.5, 3.5, 0., 0., 0.))
        strict = replace(self.candidate.segments[0], transition=replace(
            self.candidate.segments[0].transition, mode=MovementMode.CROUCH))
        candidate = replace(self.candidate, segments=(strict, *self.candidate.segments[1:]))
        self.assertEqual(ground_prefix_nearest_point(candidate, frame), (1.5, 1.5))


if __name__ == "__main__":
    unittest.main()
