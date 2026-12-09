"""D169 ordinary Walk geometry and release safety."""

from dataclasses import replace
import math
from pathlib import Path
import unittest
from unittest.mock import patch

from mc2p.contracts.action_v1 import MovementV1
from mc2p.motion_nav.action_route import JumpGapSegment, WalkSegment
from mc2p.motion_nav.actions.profiles import ActionProfiles
from mc2p.motion_nav.exploration_route import StrictAdviceLeg
from mc2p.motion_nav.fixed_route import FixedRoute, FixedRouteController, FixedRouteState, RoutePoint
from mc2p.motion_nav.geometry import QueryStatus, query_support
from mc2p.motion_nav.ground_navigation import GroundNavigation, GroundRouteAdvice
from mc2p.motion_nav.known_map_planner import (
    KnownMapBounds, SurfacePlanningRequest, SurfaceWalkEdge, build_surface_graph,
)
from mc2p.motion_nav.motion_risk import TaskDamageBudget, landing_damage_points
from mc2p.motion_nav.navigation_session import NavigationSessionProfiles
from mc2p.motion_nav.online_motion import project_movement_command
from mc2p.motion_nav.physics_1_21 import step
from mc2p.motion_nav.physics_types import JAVA_1_21_RULESET
from mc2p.motion_nav.route_admission import RouteAdmitter
from mc2p.motion_nav.route_validation import query_surface_walk_edge
from mc2p.motion_nav.runtime_adapter import NavigationFrame
from mc2p.motion_nav.step_transition import StepEdge
from mc2p.motion_nav.support_surfaces import SurfaceNodeId, query_support_surfaces
from mc2p.motion_nav.world_model import Aabb, BlockGeometry, ObservationStamp
from tests.motion_nav.exploration_fixtures import Fixture
from tests.motion_nav.test_b07_step_transition import profile as step_profile
from tests.motion_nav.test_b07_support_surfaces import surface_world
from tests.motion_nav.test_b07_surface_planning import mixed_height_world, ordinary_profile
from tests.motion_nav.test_continuous_height_execution import frame_from_state
from tests.sim import d169_scenes
from tests.sim.backend import CalculatorBackend, Scene
from tests.sim.continuity_courses import all_courses, course_scene
from tests.sim.explore_runner import run_exploration
from tests.sim.material_scenes import thin_snow_scene
from tests.sim.native_vision import NativeVisionBackend
from tests.sim.runner import _goal


_SLAB = BlockGeometry("minecraft:smooth_stone_slab", "boxes", (Aabb(0, 0, 0, 1, .5, 1),))
_STONE = BlockGeometry.full_cube("minecraft:stone")
_SNOW_STEP_POINTS = (RoutePoint(.5, 64.375, 20.5), RoutePoint(.5, 64.5, 21.5),
                     RoutePoint(.5, 64.5, 22.5))


class SubblockWalkPlanningTests(unittest.TestCase):
    def test_half_block_edge_is_ordinary_and_step_remains_available(self):
        graph = build_surface_graph(mixed_height_world().view(),
            KnownMapBounds(0, 1, 0, 1, 0, 0, True), ordinary_profile(),
            ActionProfiles({"step": step_profile()}))
        edges = [edge for edge in graph.edges
                 if edge.start.column_x == 0 and edge.end.column_x == 1]
        walk, = (edge for edge in edges if type(edge) is SurfaceWalkEdge)
        self.assertFalse(walk.requires_ground_traversal_proof)
        self.assertTrue(any(isinstance(edge, StepEdge) for edge in edges))

    def test_lift_and_drop_require_clearance_over_the_low_endpoint(self):
        world = surface_world({(0, 0, 0): _STONE, (1, 1, 0): _SLAB})
        start, = query_support_surfaces(world.view(), 0, 0, 1., 1.).surfaces
        end, = query_support_surfaces(world.view(), 1, 0, 1.5, 1.5).surfaces
        self.assertIs(query_surface_walk_edge(world.view(), start, end,
            ground_profile=ordinary_profile())[0], QueryStatus.FEASIBLE)

        overhead = (0, 3, 0)
        world.observe_blocks(ObservationStamp(world.session, 2, 2, "test-clock", 50_000_000),
                             {overhead: _STONE})
        for a, b in ((start, end), (end, start)):
            with self.subTest(start=a.position, end=b.position):
                status, dependencies = query_surface_walk_edge(world.view(), a, b,
                    ground_profile=ordinary_profile())
                self.assertIs(status, QueryStatus.BLOCKED)
                self.assertIn(overhead, dependencies)

    def test_covered_floor_is_not_required_but_an_open_gap_is_blocked(self):
        covered = (1, 0, 0)
        world = surface_world({(0, 0, 0): _STONE, (1, 1, 0): _SLAB},
                              unknown_cells=(covered,)).view()
        start, = query_support_surfaces(world, 0, 0, 1., 1.).surfaces
        end, = query_support_surfaces(world, 1, 0, 1.5, 1.5).surfaces
        status, dependencies = query_surface_walk_edge(world, start, end,
                                                       ground_profile=ordinary_profile())
        self.assertIs(status, QueryStatus.FEASIBLE)
        self.assertIn((1, 1, 0), dependencies)
        self.assertNotIn(covered, dependencies)

        material = _SLAB.material_key
        world = surface_world({
            (0, 0, 0): BlockGeometry(material, "boxes", (Aabb(0, 0, 0, .60, .5, 1),)),
            (1, 0, 0): BlockGeometry(material, "boxes", (Aabb(.40, 0, 0, 1, 1, 1),)),
        }).view()
        start, = query_support_surfaces(world, 0, 0, .5, .5).surfaces
        end, = query_support_surfaces(world, 1, 0, 1., 1.).surfaces
        self.assertIs(query_surface_walk_edge(world, start, end,
                     ground_profile=ordinary_profile())[0], QueryStatus.BLOCKED)

    def test_strict_gap_advice_continues_directly_into_ordinary_half_step(self):
        fixture = Fixture((x, z) for x in range(-2, 3) for z in range(-3, 12))
        fixture.air(*((x, y, 1) for x in range(-2, 3) for y in (-1, 0)))
        fixture.blocks({(x, 1, z): _SLAB for x in range(-1, 2) for z in range(3, 12)})
        frame = NavigationFrame(fixture.session, fixture.body(), fixture.world.view(), "test")
        profiles = NavigationSessionProfiles.load(Path("config/motion-navigation"))
        gap_profile, = profiles.action_profiles.profiles_for("jump_gap")
        strict = StrictAdviceLeg(0, "jump_gap", gap_profile.profile_id,
                                 SurfaceNodeId(0, 0, 1, 0), SurfaceNodeId(0, 2, 1, 0))
        points = ((.5, 1., .5), (.5, 1., 2.5), (.5, 1.5, 3.5), (.5, 1.5, 4.5))
        ground = GroundNavigation()
        ground.set_route_advice(GroundRouteAdvice(1, points, True, strict_legs=(strict,)))
        budget = TaskDamageBudget()
        proof = ground.prove_mixed_route_advice(frame, profiles=profiles,
                                               damage_budget=budget, state_anchor=None)
        self.assertIs(proof.status, QueryStatus.FEASIBLE)
        request = SurfacePlanningRequest(1, "half-step-advice", "goal", 1, frame.session.value,
            proof.path[0].node_id, proof.path[-1].node_id, goal_state=_goal(points[-1]))
        admitted = RouteAdmitter().admit_mixed_route_advice(
            proof, request, frame, ground_modes=profiles.ground_modes,
            remaining_damage_budget=budget, state_anchor=None)
        self.assertIsNotNone(admitted.route, admitted)
        gap, walk = admitted.route.action_route.actions
        self.assertIsInstance(gap, JumpGapSegment)
        self.assertIsInstance(walk, WalkSegment)
        self.assertIsNone(walk.traversal_plan)
        self.assertEqual({point.y for point in walk.fixed_route.points}, {1., 1.5})


class SubblockWalkExecutionTests(unittest.TestCase):
    def setUp(self):
        self.profiles = NavigationSessionProfiles.load(Path("config/motion-navigation"))

    def _pit_controller(self, position, velocity, *, on_ground=True):
        fixture = d169_scenes.pit_side_slab()
        backend = NativeVisionBackend([0], fixture.scene, position, full_view_air=True)
        self.addCleanup(backend.close)
        state = replace(backend.state, on_ground=on_ground, velocity_blocks_per_tick=velocity)
        frame = frame_from_state(state, backend.world, 1)
        route = FixedRoute("pit-slab", (
            RoutePoint(.5, 64., 1.5), RoutePoint(.5, 63.5, 2.5), RoutePoint(*fixture.goal),
        ))
        controller = FixedRouteController(self.profiles.ground)
        controller.start(route, frame)
        return controller, frame, state, backend.world

    def _step(self, state, movement, world):
        inputs = project_movement_command(state, movement).tick_input
        result = step(state, inputs, world, JAVA_1_21_RULESET)
        self.assertIsNotNone(result.next_state, result)
        self.assertEqual(landing_damage_points(state, result.next_state), 0.)
        return result.next_state

    def test_release_can_settle_across_snow_and_slab_treads(self):
        snow, _, _, _ = thin_snow_scene("t327-snow-transitions")
        slabs = course_scene(next(course for course in all_courses() if course.name == "slab-steps"))
        forward = MovementV1(forward=1)
        cases = (
            ("snow", snow, (.5087, 64.375, 20.52), 0., _SNOW_STEP_POINTS, 64.5, .05),
            ("slab", slabs, (.5083, 65.5, 8.312), .11774,
             (RoutePoint(.5, 65.5, 7.5), RoutePoint(.5, 65.5, 8.5),
              RoutePoint(.5, 66., 9.5), RoutePoint(.5, 66., 10.5)), 66., .14),
        )
        for name, scene, position, speed, points, height, contact in cases:
            with self.subTest(surface=name):
                backend = CalculatorBackend([0], scene, position)
                state = replace(backend.state, velocity_blocks_per_tick=(
                    0., backend.state.velocity_blocks_per_tick[1], speed))
                frame = frame_from_state(state, backend.world, 1)
                controller = FixedRouteController(self.profiles.ground)
                controller.start(FixedRoute(name, points), frame)
                controller.decide(frame, physics_state=state)

                settled = self._step(state, forward, backend.world)
                for _ in range(30):
                    if settled.on_ground and settled.velocity_blocks_per_tick[::2] == (0., 0.):
                        break
                    settled = self._step(settled, MovementV1(), backend.world)
                self.assertTrue(settled.on_ground)
                self.assertEqual(settled.velocity_blocks_per_tick[::2], (0., 0.))
                self.assertEqual(settled.position[1], height)
                support = backend.world.support(settled.body_box)
                self.assertAlmostEqual(support.support_fraction, contact, delta=.002)
                proof = controller._authorize_subblock_walk(forward, 1)
                self.assertIs(proof.status, QueryStatus.FEASIBLE, proof.reason)

    def test_narrow_ground_contact_above_ledge_or_east_pit_is_rejected(self):
        neutral = MovementV1()
        upper_tread = "minecraft:snow[layers=5]"
        for name, bottom_y in (("ledge", 63), ("east-pit", 58)):
            with self.subTest(edge=name):
                ledge = name == "ledge"
                position = (.5, 64.5, 20.7306) if ledge else (1.2694, 64.5, 21.5)
                lower_tread = ("minecraft:smooth_stone_slab[type=bottom]"
                               if ledge else "minecraft:stone")
                solids = {}
                for x in range(-1, 3):
                    for z in range(19, 24):
                        if (z >= 21 if ledge else x <= 0):
                            solids[x, 63, z] = "minecraft:stone"
                            solids[x, 64, z] = upper_tread
                        else:
                            solids[x, bottom_y, z] = lower_tread
                backend = CalculatorBackend([0], Scene(solids, ((-2, 3), (56, 69), (18, 24))),
                                            position)
                state = backend.state
                frame = frame_from_state(state, backend.world, 1)
                controller = FixedRouteController(self.profiles.ground)
                points = _SNOW_STEP_POINTS if ledge else (
                    RoutePoint(1.2694, 64.375, 20.5), RoutePoint(1.2694, 64.5, 21.5),
                    RoutePoint(1.2694, 64.5, 22.5),
                )
                controller.start(FixedRoute(name, points), frame)
                controller.decide(frame, physics_state=state)

                settled = self._step(state, neutral, backend.world)
                self.assertTrue(settled.on_ground)
                self.assertEqual(settled.position, position)
                self.assertAlmostEqual(backend.world.support(settled.body_box).support_fraction,
                                       .051, delta=.0001)
                proof = controller._authorize_subblock_walk(neutral, 1)
                self.assertIs(proof.status, QueryStatus.BLOCKED, proof.reason)

    def test_resumes_forward_from_rest_at_five_layer_snow_edge(self):
        scene, _, _, _ = thin_snow_scene("t327-snow-transitions")
        start = (.5087, 64.5, 20.7306)
        backend = CalculatorBackend([0], scene, start)
        controller = FixedRouteController(self.profiles.ground)
        frame = frame_from_state(backend.state, backend.world, 1)
        controller.start(FixedRoute("snow-edge", _SNOW_STEP_POINTS), frame)

        state = backend.state
        while state.position[2] < 21.1 and state.movement_tick_id < 10:
            frame = frame_from_state(state, backend.world, state.movement_tick_id)
            decision = controller.decide(frame, physics_state=state)
            self.assertIs(decision.state, FixedRouteState.RUNNING, decision)
            next_state = self._step(state, decision.movement, backend.world)
            self.assertGreater(next_state.position[2], state.position[2], decision)
            state = next_state
        self.assertGreaterEqual(state.position[2], 21.1)

    def test_eastward_residual_requires_westward_input_at_the_pit(self):
        controller, frame, state, world = self._pit_controller(
            (.75, 64., 2.35), (.06, -.0784, .16), on_ground=False)
        forward = MovementV1(forward=1)
        straight = self._step(state, forward, world)
        for _ in range(30):
            if straight.on_ground:
                break
            straight = self._step(straight, MovementV1(), world)
        self.assertTrue(straight.on_ground)
        self.assertGreater(straight.position[0] - .5, controller.config.maximum_cross_track_blocks)
        decision = controller.decide(frame, physics_state=state)
        self.assertIs(decision.state, FixedRouteState.RUNNING, decision)
        self.assertIs(controller._authorize_subblock_walk(forward, 1).status, QueryStatus.BLOCKED)
        self.assertEqual(decision.movement.strafe, -1)
        corrected = self._step(state, decision.movement, world)
        self.assertLessEqual(corrected.position[0] - .5, controller.config.maximum_cross_track_blocks)

    def test_unexpected_ascent_or_pit_exit_invokes_ground_recovery(self):
        for position, velocity in (
                ((.5, 63.9, 2.35), (0., .2, .12)),
                ((.90, 63.52, 2.35), (.22, -.23, .12))):
            with self.subTest(position=position, velocity=velocity):
                controller, frame, state, _ = self._pit_controller(position, velocity, on_ground=False)
                original = controller._ground_deviation
                with patch.object(controller, "_ground_deviation", wraps=original) as recovery:
                    controller.decide(frame, physics_state=state)
                recovery.assert_called_once()

    def _run_formal_vision(self, fixture, *, verify_release=False):
        starts, air, released_branches, backends = [], [], [], []
        start = FixedRouteController.start
        extend = FixedRouteController._extend_ordinary_input_lease

        class Backend(NativeVisionBackend):
            def __init__(self, *args, **kwargs):
                super().__init__(*args, full_view_air=True, **kwargs)
                if fixture.start_velocity_blocks_per_tick is not None:
                    self.state = replace(self.state, velocity_blocks_per_tick=
                                         fixture.start_velocity_blocks_per_tick)
                backends.append(self)

        def record_start(controller, route, frame, **kwargs):
            start(controller, route, frame, **kwargs)
            starts.append((route, kwargs.get("traversal_plan")))

        def verify_lease(controller, frame, decision, state, query_cache):
            decision = extend(controller, frame, decision, state, query_cache)
            points = controller._geometry.points
            if (state is None or controller._traversal_plan is not None
                    or len({point.y for point in points}) == 1
                    or decision.state not in {FixedRouteState.RUNNING, FixedRouteState.BRAKING,
                                              FixedRouteState.CANCELLING}):
                return decision
            if not state.on_ground:
                air.append((state.position, decision.reason, decision.movement))
            if verify_release:
                backend = backends[0]
                truth = replace(backend.state, yaw_radians=state.yaw_radians,
                                pitch_radians=state.pitch_radians)
                self.assertIn(decision.input_lease_ticks, (1, 2))
                for ticks in range(1, decision.input_lease_ticks + 1):
                    self._assert_safe_release(controller, truth, decision.movement, ticks,
                                              backend.world, fixture)
                    released_branches.append(ticks)
            return decision

        with (patch.object(FixedRouteController, "start", record_start),
              patch.object(FixedRouteController, "_extend_ordinary_input_lease", verify_lease)):
            result = run_exploration(fixture.scene, fixture.start, fixture.goal,
                yaw_degrees=fixture.yaw_degrees, add_floor=False, max_ticks=240,
                backend_factory=Backend)
        self.assertEqual(result.result, "arrived",
                         (result.reason, result.final_position, result.trace[-1]["session_reason"]))
        self.assertTrue(result.trace[-1]["released"])
        self.assertTrue(all(row["damage"] == 0. for row in result.trace))
        self.assertTrue(all(row["navigation_contract_violation"] is None for row in result.trace))
        self.assertTrue(any(len({p.y for p in route.points}) > 1 for route, _ in starts))
        self.assertTrue(all(plan is None for _, plan in starts))
        return result.trace, air, released_branches

    def _assert_safe_release(self, controller, state, movement, held_ticks, world, fixture):
        config = controller.config
        points = controller._geometry.points
        for offset in range(held_ticks + 40):
            previous = state
            command = movement if offset < held_ticks else MovementV1()
            state = self._step(state, command, world)
            x, y, z = state.position
            self.assertLessEqual(abs(x - fixture.start[0]), config.maximum_cross_track_blocks)
            lower_bounds = tuple(
                min(a.y, b.y) - .10 for a, b in zip(points, points[1:])
                if min(a.z, b.z) - config.maximum_cross_track_blocks <= z
                <= max(a.z, b.z) + config.maximum_cross_track_blocks
                and min(a.y, b.y) - .10 <= y <= max(a.y, b.y) + .10
            )
            self.assertTrue(lower_bounds, state.position)
            self.assertEqual(state.pose, "standing")
            self.assertLessEqual(state.fall_distance_blocks, .65)
            if state.on_ground:
                settled = math.hypot(*state.velocity_blocks_per_tick[::2]) <= 1e-9
                if settled or not previous.on_ground:
                    support = world.support(state.body_box)
                    self.assertIs(support.status, QueryStatus.FEASIBLE)
                    if 0. < support.support_fraction < config.minimum_support_fraction:
                        band_low = max(y - state.step_height_blocks - .05, min(lower_bounds))
                        support = query_support(state.body_box, world._world,
                                                support_height_range=(band_low, y + .05))
                        self.assertIs(support.status, QueryStatus.FEASIBLE)
                    self.assertGreaterEqual(support.support_fraction, config.minimum_support_fraction)
                if offset >= held_ticks - 1 and settled:
                    return
            else:
                self.assertLessEqual(state.velocity_blocks_per_tick[1], 1e-9)
        self.fail(("release did not settle", held_ticks, state.position))

    def test_empty_map_slab_descent_keeps_safe_control_next_to_pit(self):
        trace, air, _ = self._run_formal_vision(d169_scenes.pit_side_slab())
        self.assertTrue(air)
        self.assertTrue(all(row["position"][1] >= 63.5 for row in trace))
        self.assertFalse(any("ground_state_lost" in reason for _, reason, _ in air))

    def test_empty_map_takes_open_stair_around_the_low_ceiling(self):
        trace, _, _ = self._run_formal_vision(d169_scenes.diagonal_stairs_low_ceiling())
        samples = [row["position"] for row in trace if 1 <= row["position"][2] < 2]
        self.assertTrue(any(2 <= x < 3 and y > 64. for x, y, _ in samples))
        self.assertFalse(any(1 <= x < 2 and y > 64. for x, y, _ in samples))

    def test_empty_map_snow_steps_can_release_at_each_lease_tick(self):
        trace, air, released = self._run_formal_vision(
            d169_scenes.consecutive_down_steps_release(), verify_release=True)
        self.assertTrue(air)
        self.assertIn(2, released)
        observed = {row["position"][1] for row in trace if row["on_ground"]}
        self.assertTrue({64.5, 64.375, 64.125, 64.} <= observed)
