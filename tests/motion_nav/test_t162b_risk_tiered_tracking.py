"""D149 opt-in tracking changes only individually proven flat-ground controls."""
from dataclasses import replace
import math
import unittest
from unittest.mock import patch

from mc2p.contracts.action_v1 import MovementV1
from mc2p.motion_nav.fixed_route import (
    FixedRoute, FixedRouteController, FixedRouteConfig, RiskTieredTrackingConfig, RoutePoint,
)
from mc2p.motion_nav.ground_motion import PlanarBodyState
from mc2p.motion_nav.route_admission import RouteAdmitter, ActiveRouteTracker, AdmissionStatus
from mc2p.motion_nav.route_validation import (
    DependencyOwnerKind, ActiveRouteValidationDisposition, ActiveRouteValidationReason,
    RouteProgressEvidence,
)
from mc2p.motion_nav.world_model import Aabb, BlockGeometry, ObservationStamp, WorldQueryCache
from tests.motion_nav.test_fixed_route_walk import FlatFixture, profile, apply
from tests.motion_nav import test_t151b_sprint_forward_entry as sprint_fixture


ON = RiskTieredTrackingConfig(True, True, True, True)


class RiskTieredTrackingTests(unittest.TestCase):
    def controller(self, fixture=None, body=None, *, config=ON, points=None, strict=None):
        fixture = fixture or FlatFixture()
        body = body or PlanarBodyState(.5, .5, 0., 0., 0.)
        points = points or (RoutePoint(.5, 1., .5), RoutePoint(.5, 1., 8.5))
        controller = FixedRouteController(profile(), FixedRouteConfig(corner_speed_blocks_per_second=1.20))
        controller.start(FixedRoute("risk-test", points,
            risk_tiered_tracking=config, strict_entry_distance_blocks=strict), fixture.frame(0, body))
        return controller, fixture, body

    def candidate(self, controller, fixture, body, movement=MovementV1(forward=1)):
        frame = fixture.frame(0, body)
        return controller._evaluate_candidate(frame, body, movement, (.5, 3.),
            braking=False, query_cache=WorldQueryCache(frame.world))

    def test_full_cube_candidate_enters_and_hole_exits_before_edge_is_unsafe(self):
        controller, fixture, body = self.controller(body=PlanarBodyState(.82, .5, 0., 0., 0.))
        self.assertTrue(self.candidate(controller, fixture, body).relaxed_eligible)
        stamp = ObservationStamp(fixture.session, 1, 1, "test-clock", 50_000_000)
        fixture.world.confirm_air(stamp, ((1, 0, 0),))
        checked = self.candidate(controller, fixture, body)
        self.assertFalse(checked.relaxed_eligible)
        self.assertEqual(checked.relaxed_reason, "support_unknown_or_edge")
        self.assertFalse(checked.blocked, "partial contact remains valid under the original strict rules")

    def test_unknown_air_cell_exits_even_with_known_foot_contact(self):
        controller, fixture, body = self.controller()
        fixture.world.invalidate(ObservationStamp(fixture.session, 1, 1, "test-clock", 50_000_000),
                                 ((0, 2, 0),))
        checked = self.candidate(controller, fixture, body)
        self.assertFalse(checked.relaxed_eligible)
        self.assertTrue(checked.missing)

    def test_slab_at_same_support_height_exits(self):
        fixture = FlatFixture()
        stamp = ObservationStamp(fixture.session, 1, 1, "test-clock", 50_000_000)
        fixture.world.observe_blocks(stamp, {(0, 0, 0): BlockGeometry(
            "minecraft:grass_block", "boxes", (Aabb(0., .5, 0., 1., 1., 1.),))})
        controller, _, body = self.controller(fixture=fixture)
        checked = self.candidate(controller, fixture, body)
        self.assertFalse(checked.relaxed_eligible)
        self.assertEqual(checked.relaxed_reason, "support_not_full_cube")

    def test_supported_geometry_with_unsupported_material_exits(self):
        fixture = FlatFixture("minecraft:ice")
        controller, _, body = self.controller(fixture=fixture)
        checked = self.candidate(controller, fixture, body)
        self.assertFalse(checked.relaxed_eligible)
        self.assertTrue(checked.unsupported)

    def test_unknown_support_cannot_hide_behind_feasible_partial_contact(self):
        controller, fixture, body = self.controller(body=PlanarBodyState(.82, .5, 0., 0., 0.))
        fixture.world.invalidate(ObservationStamp(fixture.session, 1, 1, "test-clock", 50_000_000),
                                 ((1, 0, 0),))
        checked = self.candidate(controller, fixture, body)
        self.assertFalse(checked.relaxed_eligible)

    def test_inherited_sprint_inertia_keeps_original_physics_deceleration_strict(self):
        from mc2p.motion_nav.movement_transition import MovementMode
        sprint_fixture.SprintForwardEntryTests.setUpClass()
        modes = sprint_fixture.SprintForwardEntryTests.profiles.ground_modes
        walk, sprint = modes.require(MovementMode.WALK), modes.require(MovementMode.SPRINT)
        fixture = FlatFixture("minecraft:stone")
        body = PlanarBodyState(.5, .5, 0., 3.5, 0.)
        frame = fixture.frame(0, body)
        frame = replace(frame, body=replace(frame.body, is_sprinting=True, food_points=20))
        controller = FixedRouteController(walk.motion, mode_profile=walk, entry_mode_profile=sprint)
        controller.start(FixedRoute("inherited-inertia", (RoutePoint(.5, 1., .5),
            RoutePoint(.5, 1., 8.5)), risk_tiered_tracking=ON), frame)
        self.assertTrue(controller._needs_walking_deceleration(frame))
        candidate = controller._evaluate_candidate(frame, body, MovementV1(forward=1), (.5, 3.),
            braking=False, query_cache=WorldQueryCache(frame.world))
        self.assertFalse(candidate.relaxed_eligible)
        self.assertEqual(candidate.relaxed_reason, "inherited_sprint_deceleration")
        # Only after the observed Sprint flag and inherited speed disappear is
        # the same controller's ordinary candidate allowed to become relaxed.
        settled = replace(body, velocity_z=0.)
        next_frame = fixture.frame(1, settled)
        candidate = controller._evaluate_candidate(next_frame, settled, MovementV1(forward=1), (.5, 3.),
            braking=False, query_cache=WorldQueryCache(next_frame.world))
        self.assertTrue(candidate.relaxed_eligible)

    def test_strict_entry_uses_entire_candidate_release_distance_each_frame(self):
        body = PlanarBodyState(.5, .5, 0., 3., 0.)
        far, fixture, _ = self.controller(body=body, strict=8.)
        near, _, _ = self.controller(fixture=fixture, body=body, strict=.55)
        self.assertTrue(self.candidate(far, fixture, body).relaxed_eligible)
        checked = self.candidate(near, fixture, body)
        self.assertFalse(checked.relaxed_eligible)
        self.assertEqual(checked.relaxed_reason, "strict_entry_within_release_distance")
        # A later observation on the same route tightens without an action change.
        moved = replace(body, z=7.9)
        checked = self.candidate(far, fixture, moved)
        self.assertFalse(checked.relaxed_eligible)

    def test_armed_sync_approach_stays_relaxed_far_from_original_strict_entry(self):
        body = PlanarBodyState(.5, .5, 0., 3., 0.)
        for metadata in (None, 8.):
            with self.subTest(metadata=metadata):
                controller, fixture, _ = self.controller(body=body, strict=metadata)
                controller.set_sync_takeoff_approach((.5, 10.5), (0, 1))
                controller._enter_sync_takeoff_approach()
                self.assertTrue(controller._sync_takeoff_approach_active())
                self.assertTrue(self.candidate(controller, fixture, body).relaxed_eligible)
                near = replace(body, z=7.9)
                candidate = self.candidate(controller, fixture, near)
                self.assertFalse(candidate.relaxed_eligible)
                self.assertEqual(candidate.relaxed_reason, "strict_entry_within_release_distance")

    def test_deviation_subswitch_only_removes_veto_for_proven_candidate(self):
        body = PlanarBodyState(1.2, .5, 0., 0., 0.)
        for deviation, blocked in ((False, True), (True, False)):
            with self.subTest(deviation=deviation):
                controller, fixture, _ = self.controller(body=body,
                    config=RiskTieredTrackingConfig(True, False, deviation, False))
                candidate = self.candidate(controller, fixture, body)
                self.assertTrue(candidate.relaxed_eligible)
                self.assertEqual(candidate.blocked, blocked)
        fixture.world.confirm_air(ObservationStamp(fixture.session, 2, 2, "test-clock", 100_000_000), ((1, 0, 0),))
        self.assertTrue(self.candidate(controller, fixture, body).blocked)

    def test_lookahead_subswitch_advances_past_missed_corner_only_when_proven(self):
        points = (RoutePoint(.5, 1., .5), RoutePoint(.5, 1., 2.5), RoutePoint(6.5, 1., 2.5))
        body = PlanarBodyState(2., 2.5, 2., 0., -math.pi/2)
        controllers = []
        for lookahead in (False, True):
            controller, fixture, _ = self.controller(body=body, points=points,
                config=RiskTieredTrackingConfig(True, False, True, lookahead))
            controller.decide(fixture.frame(1, body))
            controllers.append(controller)
        self.assertLess(controllers[0]._progress, 2.1)
        self.assertGreater(controllers[1]._progress, 3.)

    def test_lookahead_alone_keeps_cross_track_veto_and_unproven_corner_brake(self):
        cfg = RiskTieredTrackingConfig(True, False, False, True)
        controller, fixture, body = self.controller(body=PlanarBodyState(1.2, .5, 0., 0., 0.), config=cfg)
        self.assertTrue(self.candidate(controller, fixture, body).blocked)
        points = (RoutePoint(.5, 1., .5), RoutePoint(.5, 1., 2.5), RoutePoint(6.5, 1., 2.5))
        body = PlanarBodyState(.5, 1.6, 0., 2., 0.)
        controller, fixture, _ = self.controller(points=points, body=body, config=cfg, strict=1.)
        decision = controller.decide(fixture.frame(1, body))
        self.assertEqual(decision.reason, "corner_speed_control")
        self.assertEqual(decision.movement, MovementV1())

    def test_disabled_switch_preserves_candidate_order_scores_and_inputs_tick_by_tick(self):
        plain, fixture, body = self.controller(config=RiskTieredTrackingConfig())
        disabled, _, _ = self.controller(fixture=fixture, body=body,
            config=RiskTieredTrackingConfig(False, True, True, True))
        for tick in range(80):
            frame = fixture.frame(tick, body)
            if plain.state.value in {"succeeded", "blocked"}:
                break
            target = (.5, min(8.5, body.z + .9))
            a = plain._ranked_tracking_candidates(frame, body, target, WorldQueryCache(frame.world))
            b = disabled._ranked_tracking_candidates(frame, body, target, WorldQueryCache(frame.world))
            self.assertEqual(a, b)
            decisions = (plain.decide(frame), disabled.decide(frame))
            self.assertEqual(replace(decisions[0], control_time_ns=0), replace(decisions[1], control_time_ns=0))
            body = apply(body, decisions[0].movement, plain.profile)


class RelaxedAdmissionTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        sprint_fixture.SprintForwardEntryTests.setUpClass()
        cls.fixture = sprint_fixture.SprintForwardEntryTests()

    def admission(self, config=ON):
        observed = self.fixture.observation((2., 1., 1.5), sprint=False)
        observed = replace(observed, body=replace(observed.body,
            velocity_blocks_per_second=(0., 0., 0.), yaw_radians=-math.pi/2))
        candidate = self.fixture.candidate
        admitter = RouteAdmitter(risk_tiered_tracking=config)
        # Isolate the alternative proof: neither legacy geometric result exists.
        with patch("mc2p.motion_nav.route_docking.first_support_connection", return_value=(False, 0., ())), \
             patch("mc2p.motion_nav.route_docking.select_forward_ground_entry", return_value=None):
            result = admitter.admit_surface(candidate, observed,
                expected_request_id=candidate.request_id, goal_id=candidate.goal_id,
                goal_revision=candidate.goal_revision, changed_cells=())
        return result, candidate, observed

    def test_admission_subswitch_and_master_switch(self):
        for config, accepted in ((ON, True),
                (replace(ON, admission=False), False), (replace(ON, enabled=False), False)):
            result, _, _ = self.admission(config)
            self.assertEqual(result.status is AdmissionStatus.ACCEPTED, accepted, result)

    def test_strict_distance_spans_following_walk_segments(self):
        from mc2p.motion_nav.action_route import ActionRoute, WalkSegment, StepSegment
        from mc2p.motion_nav.step_transition import StepEdge
        candidate = self.fixture.candidate
        points = tuple(RoutePoint(*node.position) for node in candidate.path[:4])
        edge = candidate.segments[2]
        step = StepSegment(StepEdge(edge.start, edge.end, "test-step", "up",
            edge.cost_seconds, edge.dependencies, edge.transition), candidate.path[2].surface,
            candidate.path[3].surface, edge.dependencies, edge.transition)
        a = WalkSegment(FixedRoute("first", points[:2]), tuple(n.node_id for n in candidate.path[:2]), ())
        b = WalkSegment(FixedRoute("second", points[1:3]), tuple(n.node_id for n in candidate.path[1:3]), ())
        result = RouteAdmitter(risk_tiered_tracking=ON)._risk_tiered_action_routes(
            ActionRoute("distance", (a, b, step)))
        self.assertAlmostEqual(result.actions[0].fixed_route.strict_entry_distance_blocks, 2.)
        self.assertAlmostEqual(result.actions[1].fixed_route.strict_entry_distance_blocks, 1.)

    def test_raw_reference_has_no_fake_connector_and_candidate_owner_survives_leg_retirement(self):
        result, candidate, observed = self.admission()
        self.assertIs(result.status, AdmissionStatus.ACCEPTED, result)
        route = result.route
        self.assertEqual(route.connection_length_blocks, 0.)
        self.assertEqual(route.connection_dependencies, ())
        self.assertIsNone(route.validation_plan.initial_connection)
        action = route.action_route.actions[0]
        self.assertEqual(action.fixed_route.points[0], RoutePoint(*candidate.path[0].position))
        non_recipe = [owner for owner in route.validation_plan.owners
                      if owner.kind is DependencyOwnerKind.NON_RECIPE]
        self.assertTrue(non_recipe)
        proof_owner = non_recipe[-1]
        proof_dependencies = set(route.validation_plan.dependencies_for_owner(proof_owner.owner_id))
        walk_plan = route.validation_plan.action_plans[0]
        first_leg = walk_plan.legs[0]
        shared = proof_dependencies.intersection(route.validation_plan.dependencies_for_owner(first_leg.owner_ref))
        self.assertTrue(shared, "candidate proof deliberately overlaps ordinary leg recipes")
        tracker = ActiveRouteTracker(route)
        progress = tracker.record_progress(0, RouteProgressEvidence(0, action.fixed_route.route_id,
            first_leg.end_progress_blocks + .01, 10), observation_sequence_id=10)
        self.assertIs(progress.disposition, ActiveRouteValidationDisposition.CONTINUE)
        self.assertTrue(proof_dependencies.issubset(tracker.effective_dependencies))
        changed = next(iter(shared))
        validation = tracker.validate(observed.world, (changed,), ground_profile=candidate.ground_profile)
        self.assertIs(validation.disposition, ActiveRouteValidationDisposition.STOP)
        self.assertIs(validation.reason, ActiveRouteValidationReason.NON_RECIPE_OWNER_CHANGED)


if __name__ == "__main__":
    unittest.main()
