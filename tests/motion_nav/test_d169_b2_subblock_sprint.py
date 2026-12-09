"""D169 Sprint across ordinary changes of support height."""

from dataclasses import replace
import math
from pathlib import Path
import unittest
from unittest.mock import patch

from mc2p.contracts.action_v1 import MovementV1
from mc2p.motion_nav.actions.profiles import ActionProfiles
from mc2p.motion_nav.fixed_route import (
    FixedRoute, FixedRouteConfig, FixedRouteController, FixedRouteState, RoutePoint,
)
from mc2p.motion_nav.flat_sprint import annotate_sprint_candidate, sprint_braking_distance
from mc2p.motion_nav.geometry import QueryStatus
from mc2p.motion_nav.ground_modes import NavigationUrgency
from mc2p.motion_nav.ground_navigation import prove_ground_polyline
from mc2p.motion_nav.known_map_planner import (
    KnownMapBounds, KnownMapSnapshotBuilder, SurfacePlanningRequest,
    SurfacePlanningStatus, SurfaceWalkEdge, build_surface_graph, plan_known_surface_snapshot,
)
from mc2p.motion_nav.motion_risk import landing_damage_points
from mc2p.motion_nav.movement_transition import MovementMode, ResourceState
from mc2p.motion_nav.navigation_session import NavigationSessionProfiles
from mc2p.motion_nav.online_motion import project_movement_command
from mc2p.motion_nav.physics_1_21 import step
from mc2p.motion_nav.physics_adapter import PhysicsWorldView
from mc2p.motion_nav.physics_types import JAVA_1_21_RULESET
from mc2p.motion_nav.route_admission import AdmissionStatus, RouteAdmitter
from mc2p.motion_nav.route_validation import GroundCapabilityIdentity
from mc2p.motion_nav.support_surfaces import SurfaceNodeId, query_support_surfaces
from mc2p.motion_nav.world_model import BlockGeometry, ObservationStamp
from scripts.exploration_gauge import load_scene
from tests.motion_nav.test_continuous_descent import world_and_anchor
from tests.motion_nav.test_continuous_height_execution import frame_from_state
from tests.sim import d169_scenes
from tests.sim.backend import SLAB_ID, CalculatorBackend, Scene
from tests.sim.explore_runner import run_exploration
from tests.sim.material_scenes import hidden_material_scene
from tests.sim.native_vision import NativeVisionBackend
from tests.sim.runner import _goal


def _runway(snow):
    layers = (1, 1, 2, 4, 5, 2, 1, 1, 1, 2, 4, 5, 2, 1)
    stone = "minecraft:stone"
    solids = {}
    points = []
    for z, layer_count in enumerate(layers):
        for x in range(-1, 2):
            if snow:
                solids[x, 63, z] = stone
                solids[x, 64, z] = f"minecraft:snow[layers={layer_count}]"
            else:
                solids[x, 63 + z // 2, z] = stone
                if z % 2:
                    solids[x, 64 + z // 2, z] = f"{SLAB_ID}[type=bottom]"
        height = 64. + ((layer_count - 1) / 8 if snow else z / 2)
        points.append((.5, height, z + .5))
    scene = Scene(solids, ((-3, 3), (61, 74), (-2, len(points) + 2)))
    return scene, tuple(points)


class SubblockSprintPlanningTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.profiles = NavigationSessionProfiles.load(Path("config/motion-navigation"))

    def _runway_frame(self, snow):
        scene, points = _runway(snow)
        backend = CalculatorBackend([0], scene, points[0])
        self.addCleanup(backend.close)
        return backend.state, frame_from_state(backend.state, backend.world, 1), points

    def _prove(self, frame, points):
        legs, status, missing = prove_ground_polyline(
            frame.world, points, ground_profile=self.profiles.ground)
        self.assertIs(status, QueryStatus.FEASIBLE, missing)
        self.assertEqual(len(legs), len(points) - 1)
        start, = query_support_surfaces(frame.world, 0, 0, points[0][1], points[0][1],
                                        allow_thin_snow=True).surfaces
        request = SurfacePlanningRequest(
            1, "subblock-sprint", "goal", 1, frame.session.value,
            start.node_id, legs[-1][0].node_id, goal_state=_goal(points[-1]),
            initial_resources=ResourceState((("food_points", 20.),)),
        )
        return request, legs

    def _admit_polyline(self, frame, request, legs):
        admitted = RouteAdmitter().admit_ground_polyline(
            request, frame, legs, ground_profile=self.profiles.ground,
            ground_modes=self.profiles.ground_modes,
            capability_identity=GroundCapabilityIdentity.from_profile(self.profiles.ground),
        )
        self.assertIs(admitted.status, AdmissionStatus.ACCEPTED, admitted.reason)
        return admitted.route.action_route.actions

    def _assert_sprint_then_walk(self, actions, points):
        self.assertEqual([action.transition.mode for action in actions],
                         [MovementMode.SPRINT, MovementMode.WALK])
        sprint, tail = actions
        self.assertTrue(all(action.traversal_plan is None for action in actions))
        self.assertGreater(len({point.y for point in sprint.fixed_route.points}), 1)
        cut = sprint.fixed_route.points[-1]
        self.assertEqual(cut, tail.fixed_route.points[0])
        self.assertIn((cut.x, cut.y, cut.z), points)
        tail_length = points[-1][2] - cut.z
        self.assertGreaterEqual(tail_length, sprint_braking_distance())
        self.assertLessEqual(tail_length, sprint_braking_distance() + 1.)
        if points[-1][1] - points[0][1] > .6:
            self.assertGreater(cut.y - points[0][1], .6)

    def test_height_changes_keep_a_real_sprint_to_walk_vertex(self):
        for snow in (True, False):
            with self.subTest(snow=snow):
                state, frame, points = self._runway_frame(snow)
                request, legs = self._prove(frame, points)
                self._assert_sprint_then_walk(self._admit_polyline(frame, request, legs), points)
                bounds = KnownMapBounds(0, 0, 64, math.ceil(max(point[1] for point in points)),
                                        0, len(points) - 1, True)
                snapshot = KnownMapSnapshotBuilder(frame.world, bounds).advance(
                    frame.world, 100_000).snapshot
                walk = self.profiles.ground_modes.require(MovementMode.WALK)
                candidate = plan_known_surface_snapshot(
                    snapshot, walk.motion, ActionProfiles({}),
                    replace(request, entry_physics_state=state), ground_mode_profile=walk,
                )
                self.assertIs(candidate.status, SurfacePlanningStatus.COMPLETE, candidate.reasons)
                candidate = annotate_sprint_candidate(
                    candidate, request, frame, self.profiles.ground_modes, physics_state=state)
                admitted = RouteAdmitter().admit_surface(
                    candidate, frame, expected_request_id=request.request_id,
                    goal_id=request.goal_id, goal_revision=request.goal_revision, changed_cells=(),
                )
                self.assertIs(admitted.status, AdmissionStatus.ACCEPTED, admitted.reason)
                self._assert_sprint_then_walk(admitted.route.action_route.actions, points)

    def test_crouch_and_crawl_retain_level_only_edges(self):
        _, frame, _ = self._runway_frame(snow=False)
        bounds = KnownMapBounds(0, 0, 64, 65, 0, 1, True)
        for movement_mode in (MovementMode.CROUCH, MovementMode.CRAWL):
            with self.subTest(mode=movement_mode):
                mode = self.profiles.ground_modes.require(movement_mode)
                graph = build_surface_graph(frame.world, bounds, mode.motion, ActionProfiles({}),
                                            ground_mode_profile=mode)
                self.assertGreaterEqual(len(graph.nodes), 2)
                self.assertFalse(any(type(edge) is SurfaceWalkEdge for edge in graph.edges))

    def test_one_block_ledge_keeps_its_ground_traversal_plan(self):
        anchor, world = world_and_anchor()
        state = anchor.physics_state
        world._world._owner.observe_blocks(
            ObservationStamp(state.session, 1, 1, "test", 50_000_000),
            {(0, 62, z): BlockGeometry.full_cube("minecraft:grass_block") for z in range(2, 6)},
        )
        world = PhysicsWorldView(world._world._owner.view(), JAVA_1_21_RULESET)
        frame = frame_from_state(state, world, 1)
        bounds = KnownMapBounds(-1, 1, 61, 64, -1, 5, True)
        snapshot = KnownMapSnapshotBuilder(frame.world, bounds).advance(
            frame.world, 100_000).snapshot
        request = SurfacePlanningRequest(
            1, "one-block-ledge", "goal", 1, frame.session.value,
            SurfaceNodeId(0, 0, 64, 0), SurfaceNodeId(0, 5, 63, 0),
            entry_physics_state=state, initial_resources=ResourceState((("food_points", 20.),)),
        )
        walk = self.profiles.ground_modes.require(MovementMode.WALK)
        candidate = plan_known_surface_snapshot(
            snapshot, walk.motion,
            ActionProfiles({"controlled_drop": self.profiles.action_profiles.profiles_for(
                "controlled_drop")[0]}),
            request, ground_mode_profile=walk,
        )
        self.assertIs(candidate.status, SurfacePlanningStatus.COMPLETE, candidate.reasons)
        plan, = candidate.ground_traversal_plans
        selected = annotate_sprint_candidate(
            candidate, request, frame, self.profiles.ground_modes, physics_state=state)
        self.assertEqual(selected.ground_traversal_plans, (plan,))
        protected_pairs = set(zip(plan.surface_node_path, plan.surface_node_path[1:]))
        self.assertTrue(protected_pairs)
        self.assertFalse(any(edge.transition.mode is MovementMode.SPRINT
                             for edge in selected.segments
                             if (edge.start, edge.end) in protected_pairs))

    def test_urgency_and_food_keep_the_polyline_in_walk(self):
        _, frame, points = self._runway_frame(snow=True)
        request, legs = self._prove(frame, points)
        for urgency, food in ((NavigationUrgency.UNHURRIED, 20), (NavigationUrgency.DEFAULT, 9)):
            with self.subTest(urgency=urgency, food=food):
                observed = replace(frame, body=replace(frame.body, food_points=food))
                action, = self._admit_polyline(observed, replace(request, urgency=urgency), legs)
                self.assertIs(action.transition.mode, MovementMode.WALK)
                self.assertIsNone(action.traversal_plan)


class SubblockSprintExecutionTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.profiles = NavigationSessionProfiles.load(Path("config/motion-navigation"))
        cls.walk = cls.profiles.ground_modes.require(MovementMode.WALK)
        cls.sprint = cls.profiles.ground_modes.require(MovementMode.SPRINT)

    def _pit_start(self, position, velocity, *, airborne=False, food=20):
        fixture = d169_scenes.pit_side_slab()
        backend = CalculatorBackend([0], fixture.scene, position)
        self.addCleanup(backend.close)
        state = replace(backend.state, on_ground=not airborne, sprinting=True,
                        velocity_blocks_per_tick=velocity, food_points=food)
        frame = frame_from_state(state, backend.world, 1)
        route = FixedRoute("half-block-drop", (
            RoutePoint(.5, 64., 1.5), RoutePoint(.5, 63.5, 2.5), RoutePoint(*fixture.goal),
        ))
        controller = FixedRouteController(
            self.sprint.motion, mode_profile=replace(self.sprint, minimum_food_points=10),
            fallback_mode_profile=self.walk,
        )
        controller.start(route, frame)
        return controller, state, frame, backend.world

    def _step(self, state, command, world):
        projected = project_movement_command(state, command)
        result = step(state, projected.tick_input, world, JAVA_1_21_RULESET)
        self.assertIsNotNone(result.next_state, result)
        self.assertEqual(landing_damage_points(state, result.next_state), 0.)
        return result.next_state

    def _coast(self, state, world):
        for _ in range(50):
            state = self._step(state, MovementV1(), world)
            self.assertFalse(state.sprinting)
            self.assertLessEqual(state.fall_distance_blocks, .65)
            yield state
            if state.on_ground and math.hypot(*state.velocity_blocks_per_tick[::2]) == 0.:
                return
        self.fail(f"Release did not settle at {state.position}")

    def test_airborne_sprint_continues_across_a_half_block_drop(self):
        controller, state, frame, world = self._pit_start(
            (.5, 64., 2.35), (0., -.0784, .22), airborne=True)
        decision = controller.decide(frame, physics_state=state)
        self.assertIs(decision.state, FixedRouteState.RUNNING, decision)
        self.assertTrue(decision.movement.sprint, decision)
        self.assertGreater(decision.movement.forward, 0, decision)
        after = self._step(state, decision.movement, world)
        self.assertTrue(after.sprinting)
        self.assertLess(after.position[1], state.position[1])

    def test_airborne_food_loss_gives_up_sprint_and_keeps_moving(self):
        controller, state, frame, world = self._pit_start(
            (.5, 64., 2.35), (0., -.0784, .22), airborne=True, food=9)
        decision = controller.decide(frame, physics_state=state)
        self.assertIs(decision.state, FixedRouteState.RUNNING, decision)
        self.assertFalse(decision.movement.sprint, decision)
        self.assertGreater(decision.movement.forward, 0, decision)
        self.assertFalse(self._step(state, decision.movement, world).sprinting)

    def test_braking_reserve_covers_sprint_from_the_edge_of_a_slab(self):
        fixture = d169_scenes.pit_side_slab()
        position = (.5, 64., 2.14)
        backend = CalculatorBackend([0], fixture.scene, position)
        self.addCleanup(backend.close)
        state = replace(backend.state, sprinting=True,
                        velocity_blocks_per_tick=(0., -.0784000015258789, .15321679))
        reserved = sprint_braking_distance(state, backend.world._world)
        self.assertTrue(math.isfinite(reserved))
        for sprinting in (True, True, False, False, False, False, False, False):
            state = self._step(state, MovementV1(forward=1, sprint=sprinting), backend.world)
        self.assertEqual(state.position[1], 63.5)
        self.assertGreaterEqual(reserved, state.position[2] - position[2])

    def test_handoff_accepts_the_supported_seam_on_the_first_walk_leg(self):
        scene, *_ = hidden_material_scene("t287-half-step")
        position = (.5, 64.5, 5.77)
        backend = CalculatorBackend([0], scene, position)
        self.addCleanup(backend.close)
        state = replace(backend.state, sprinting=True,
                        velocity_blocks_per_tick=(0., -.0784000015258789, .15321679))
        frame = frame_from_state(state, backend.world, 1)
        boundary = RoutePoint(.5, 64., 5.5)
        successor = FixedRoute("walk-tail", (boundary, RoutePoint(.5, 64.5, 6.5),
                                             RoutePoint(.5, 64.5, 7.5)))
        controller = FixedRouteController(
            self.sprint.motion, FixedRouteConfig(handoff_speed_blocks_per_second=5.7),
            mode_profile=self.sprint, fallback_mode_profile=self.walk,
            successor_route=successor, handoff_route=successor,
        )
        controller.start(FixedRoute("sprint", (RoutePoint(.5, 64., 2.5), boundary)), frame)
        self.assertLess(backend.world.support(state.body_box).support_fraction,
                        controller.config.minimum_support_fraction)
        decision = controller.decide(frame, physics_state=state)
        self.assertIs(decision.state, FixedRouteState.SUCCEEDED, decision)

    def test_inherited_sprint_corrects_away_from_the_pit(self):
        controller, state, _, world = self._pit_start((.76, 64., 1.97), (.075, -.0784, .22))
        straight = MovementV1(forward=1, sprint=True)
        after = self._step(state, straight, world)
        unsafe = tuple(self._coast(after, world))
        corridor = controller.config.maximum_cross_track_blocks
        self.assertGreater(max(sample.position[0] - .5 for sample in unsafe), corridor)

        for sequence in range(1, 121):
            frame = frame_from_state(state, world, sequence)
            decision = controller.decide(frame, physics_state=state)
            if sequence == 1:
                self.assertNotEqual(decision.movement, straight, decision)
                self.assertNotEqual(decision.movement, MovementV1(), decision)
                self.assertIs(controller._authorize_subblock_walk(straight, 1).status,
                              QueryStatus.BLOCKED)
                self.assertTrue(decision.movement.strafe < 0 or not decision.movement.sprint)
                for held_ticks in range(1, decision.input_lease_ticks + 1):
                    applied = state
                    for _ in range(held_ticks):
                        applied = self._step(applied, decision.movement, world)
                    for sample in (applied, *self._coast(applied, world)):
                        self.assertGreaterEqual(sample.position[1], 63.5)
                        self.assertLessEqual(abs(sample.position[0] - .5), corridor)
            if decision.state is FixedRouteState.SUCCEEDED:
                break
            self.assertIn(decision.state, (FixedRouteState.RUNNING, FixedRouteState.BRAKING), decision)
            state = self._step(state, decision.movement, world)
            self.assertGreaterEqual(state.position[1], 63.5)
            self.assertLessEqual(abs(state.position[0] - .5), corridor)
        self.assertIs(decision.state, FixedRouteState.SUCCEEDED, decision)
        self.assertLessEqual(math.hypot(state.position[0] - .5, state.position[2] - 7.5),
                             controller.config.endpoint_tolerance_blocks)

    def _formal_run(self, scene, start, goal, *, yaw=0., velocity=None, check_releases=False):
        backends, observed, decisions, releases = [], [], [], []
        decide = FixedRouteController.decide
        extend = FixedRouteController._extend_ordinary_input_lease

        class Backend(NativeVisionBackend):
            def __init__(self, *args, **kwargs):
                super().__init__(*args, full_view_air=True, **kwargs)
                if velocity is not None:
                    self.state = replace(self.state, velocity_blocks_per_tick=velocity)
                backends.append(self)

        def record(controller, frame, **kwargs):
            decision = decide(controller, frame, **kwargs)
            decisions.append(decision.reason)
            return decision

        def verify_lease(controller, frame, decision, state, query_cache):
            decision = extend(controller, frame, decision, state, query_cache)
            body = frame.body
            if (check_releases and body.is_sprinting and not body.is_on_ground
                    and decision.movement.sprint):
                truth = replace(backends[0].state, yaw_radians=body.yaw_radians,
                                pitch_radians=body.pitch_radians)
                world = backends[0].world
                for held_ticks in range(1, decision.input_lease_ticks + 1):
                    active = truth
                    for _ in range(held_ticks):
                        active = self._step(active, decision.movement, world)
                    settled = None
                    for sample in self._coast(active, world):
                        self.assertGreaterEqual(sample.position[1], 64.)
                        self.assertLessEqual(abs(sample.position[0] - .5),
                                             controller.config.maximum_cross_track_blocks)
                        settled = sample
                    self.assertGreaterEqual(world.support(settled.body_box).support_fraction,
                                            controller.config.minimum_support_fraction)
                    releases.append((held_ticks, settled.position[1]))
            return decision

        def capture(row):
            observed.append((row, backends[0].state.sprinting))

        with (patch.object(FixedRouteController, "decide", record),
              patch.object(FixedRouteController, "_extend_ordinary_input_lease", verify_lease)):
            result = run_exploration(scene, start, goal, yaw_degrees=yaw, add_floor=False,
                                     max_ticks=240, backend_factory=Backend, trace_sink=capture)
        self.assertEqual(result.result, "arrived", (result.reason, result.final_position))
        self.assertTrue(result.trace[-1]["released"])
        self.assertFalse(result.trace[-1]["source_bound"])
        self.assertTrue(all(row["damage"] == 0. for row in result.trace))
        self.assertTrue(all(row["navigation_contract_violation"] is None for row in result.trace))
        self.assertFalse(any("ground_state_lost" in reason for reason in decisions), decisions)
        return result, observed, releases

    def test_formal_vision_sprints_over_real_snow_and_slab_height_changes(self):
        for name in ("t327-snow-transitions", "t287-half-step"):
            with self.subTest(scene=name):
                scene, start, goal, yaw, *_ = load_scene(name)
                result, observed, _ = self._formal_run(scene, start, goal, yaw=yaw)
                self.assertFalse(result.stalls)
                changes = [(row, sprinting) for row, sprinting in observed
                           if row["position"][1] != row["pre_position"][1]]
                ascent = [(row, sprinting) for row, sprinting in changes
                          if row["position"][1] > row["pre_position"][1]]
                descent = [(row, sprinting) for row, sprinting in changes if not row["on_ground"]]
                self.assertTrue(ascent)
                self.assertTrue(descent)
                self.assertTrue(all(sprinting and row["applied_movement"]["sprint"]
                                    for row, sprinting in (*ascent, *descent)))

    def test_formal_vision_pit_stays_on_the_half_slab(self):
        fixture = d169_scenes.pit_side_slab()
        result, _, _ = self._formal_run(fixture.scene, fixture.start, fixture.goal,
                                       velocity=fixture.start_velocity_blocks_per_tick)
        self.assertTrue(all(row["position"][1] >= 63.5 for row in result.trace))

    def test_formal_vision_avoids_the_low_ceiling_over_stairs(self):
        fixture = d169_scenes.diagonal_stairs_low_ceiling()
        result, _, _ = self._formal_run(fixture.scene, fixture.start, fixture.goal,
                                       yaw=fixture.yaw_degrees)
        stair_samples = [(x, y) for row in result.trace for x, y, z in (row["position"],)
                         if 1 <= z < 2 and y > 64.]
        self.assertTrue(any(2 <= x < 3 for x, _ in stair_samples))
        self.assertFalse(any(1 <= x < 2 for x, _ in stair_samples))

    def test_formal_vision_releases_sprint_safely_on_consecutive_snow_steps(self):
        fixture = d169_scenes.consecutive_down_steps_release()
        result, _, releases = self._formal_run(fixture.scene, fixture.start, fixture.goal,
                                               check_releases=True)
        self.assertTrue(releases)
        self.assertTrue(any(held_ticks == 2 for held_ticks, _ in releases))
        heights = {row["position"][1] for row in result.trace if row["on_ground"]}
        self.assertTrue({64.5, 64.375, 64.125, 64.} <= heights)
