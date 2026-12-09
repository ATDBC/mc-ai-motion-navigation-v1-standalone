from __future__ import annotations

from mc2p.motion_nav.actions.profiles import ActionProfiles

from dataclasses import replace
from pathlib import Path
import time
import unittest
from unittest.mock import patch

import mc2p.motion_nav as motion_nav
from mc2p.motion_nav.air_motion import AirMotionProfile, load_air_motion_profiles, query_air_motion
from mc2p.motion_nav.block_motion_traits import BlockMotionCatalog
from mc2p.motion_nav.action_route import (
    ControlledDropSegment, JumpGapSegment, WalkSegment,
)
from mc2p.motion_nav.action_route_executor import ActionRouteExecutor
from mc2p.motion_nav.controlled_drop import ControlledDropEdge
from mc2p.motion_nav.geometry import QueryStatus
from mc2p.motion_nav.jump_gap import JumpGapEdge
from mc2p.motion_nav.known_map_planner import (
    KnownMapBounds, KnownMapSnapshotBuilder, SnapshotBuildStatus,
    SurfaceControlledDropEdge, SurfaceJumpGapEdge, SurfaceWalkEdge,
    SurfacePlanningRequest, SurfacePlanningStatus, astar_surface_plan,
    build_surface_graph, dijkstra_surface_reference,
    plan_known_surface_snapshot,
)
from mc2p.motion_nav.movement_transition import (
    GoalState, GoalSupport, MovementMode, ResourceState,
)
from mc2p.motion_nav.planner_worker import PlannerWorker
from mc2p.motion_nav.environment_identity import load_frozen_environment
from mc2p.motion_nav.runtime_adapter import BodyState, NavigationFrame
from mc2p.motion_nav.route_admission import AdmissionStatus, RouteAdmitter
from mc2p.motion_nav.segment_entry import body_fits_segment_entry
from mc2p.motion_nav.support_surfaces import SurfaceNodeId, query_support_surfaces
from mc2p.motion_nav.world_model import (
    Aabb, BlockGeometry, ObservationStamp, WorldKnowledge, WorldSessionId,
)
from tests.motion_nav.test_b07_step_transition import profile as step_profile
from tests.motion_nav.test_fixed_route_walk import profile as ground_profile
from tests.motion_nav.test_jump_up import jump_profile


def air_profile(mode: MovementMode) -> AirMotionProfile:
    if mode is MovementMode.JUMP_GAP:
        return AirMotionProfile(
            "test-jump-gap", "fabric-1_21-motion-v1", mode,
            horizontal_cells=2, target_height_delta_blocks=0.0,
            sprint_input=True,
            minimum_entry_speed_blocks_per_second=0.0,
            maximum_entry_speed_blocks_per_second=.1,
            entry_center_tolerance_blocks=.15,
            maximum_forward_offset_blocks=.12,
            maximum_backward_offset_blocks=.12,
            maximum_lateral_offset_blocks=.08,
            maximum_yaw_error_degrees=2.0,
            horizontal_safety_margin_blocks=0.01,
            reference_positions=(
                (0.0, 0.0, 0.0), (0.0, .42, .35),
                (0.0, .75, .8), (0.0, .85, 1.25),
                (0.0, .55, 1.7), (0.0, 0.0, 2.0),
            ),
            landing_horizontal_radius_blocks=.28,
            landing_level_tolerance_blocks=.1,
            maximum_exit_speed_blocks_per_second=.15,
            recovery_forward_blocks=.1,
            maximum_fall_distance_blocks=0.0, cost_seconds=.9,
            support_materials=frozenset({"minecraft:grass_block"}),
            minimum_food_points=7,
        )
    if mode is MovementMode.CONTROLLED_DROP:
        return AirMotionProfile(
            "test-controlled-drop", "fabric-1_21-motion-v1", mode,
            horizontal_cells=1, target_height_delta_blocks=-1.0,
            sprint_input=False,
            minimum_entry_speed_blocks_per_second=0.0,
            maximum_entry_speed_blocks_per_second=.1,
            entry_center_tolerance_blocks=.12,
            maximum_forward_offset_blocks=.08,
            maximum_backward_offset_blocks=.01,
            maximum_lateral_offset_blocks=.08,
            maximum_yaw_error_degrees=2.0,
            horizontal_safety_margin_blocks=0.01,
            reference_positions=(
                (0.0, 0.0, 0.0), (0.0, 0.0, .35),
                (0.0, 0.0, .75), (0.0, 0.0, .82),
                (0.0, -.08, .82), (0.0, -.35, .92),
                (0.0, -.72, 1.0),
                (0.0, -1.0, 1.0),
            ),
            landing_horizontal_radius_blocks=.34,
            landing_level_tolerance_blocks=.1,
            maximum_exit_speed_blocks_per_second=.15,
            recovery_forward_blocks=.1,
            maximum_fall_distance_blocks=1.0, cost_seconds=.7,
            support_materials=frozenset({"minecraft:grass_block"}),
        )
    raise AssertionError(mode)


def known_world(blocks: dict[tuple[int, int, int], BlockGeometry]) -> WorldKnowledge:
    session = WorldSessionId("b09-air")
    world = WorldKnowledge(session)
    stamp = ObservationStamp(session, 1, 1, "test-clock", 50_000_000)
    world.confirm_air(stamp, tuple(
        (x, y, z)
        for x in range(-2, 4)
        for y in range(-3, 6)
        for z in range(-2, 5)
        if (x, y, z) not in blocks
    ))
    world.observe_blocks(stamp, blocks)
    return world


def surface(world: WorldKnowledge, x: int, z: int, y: float):
    result = query_support_surfaces(world.view(), x, z, y - .1, y + .1)
    assert result.status is QueryStatus.FEASIBLE
    return min(result.surfaces, key=lambda item: abs(item.position[1] - y))


def frame(world: WorldKnowledge, sequence: int, position: tuple[float, float, float],
          velocity: tuple[float, float, float], *, on_ground: bool,
          yaw_radians: float = 0.0, food_points: int = 20,
          game_mode: str = "survival") -> NavigationFrame:
    stamp = ObservationStamp(
        world.session, sequence, sequence, "test-clock", sequence * 50_000_000,
    )
    x, y, z = position
    body = BodyState(
        world.session, sequence, stamp, position, velocity, yaw_radians, 0.0,
        "standing", Aabb(x - .3, y, z - .3, x + .3, y + 1.8, z + .3),
        on_ground, False, False, food_points=food_points, game_mode=game_mode,
    )
    return NavigationFrame(world.session, body, world.view(), "fabric")


class B09AirTransitionTests(unittest.TestCase):
    def test_formal_gap_route_keeps_the_calibrated_directional_entry_region(self):
        world = known_world({
            (0, 0, 0): BlockGeometry.full_cube("minecraft:grass_block"),
            (0, 0, 1): BlockGeometry.full_cube("minecraft:grass_block"),
            (0, 0, 3): BlockGeometry.full_cube("minecraft:grass_block"),
        })
        graph = build_surface_graph(world.view(), KnownMapBounds(0, 0, 0, 1, 0, 3, True), ground_profile(), ActionProfiles({'step': step_profile(), **{profile.mode.value: profile for profile in (air_profile(MovementMode.JUMP_GAP),)}}))
        start = next(node.node_id for node in graph.nodes
                     if node.node_id.column_z == 0)
        goal = next(node.node_id for node in graph.nodes
                    if node.node_id.column_z == 3)
        request = SurfacePlanningRequest(
            1, "walk-gap-entry", "goal", 1, graph.world_session,
            start, goal,
            initial_resources=ResourceState((("food_points", 20.0),)),
        )
        candidate = astar_surface_plan(graph, request)
        initial = frame(
            world, 1, candidate.path[0].position, (0, 0, 0), on_ground=True,
        )
        admitted = RouteAdmitter().admit_surface(
            candidate, initial, expected_request_id=request.request_id,
            goal_id=request.goal_id, goal_revision=request.goal_revision,
            changed_cells=(),
        )
        self.assertIs(admitted.status, AdmissionStatus.ACCEPTED)
        assert admitted.route is not None
        action = next(
            value for value in admitted.route.action_route.actions
            if type(value) is JumpGapSegment
        )
        self.assertIsNotNone(action.entry_window)
        body = frame(
            world, 2, (0.5, 1.0, 1.5 + .073),
            (0.0, 0.0, .059), on_ground=True,
        ).body

        self.assertTrue(body_fits_segment_entry(
            action.entry_window, body, MovementMode.WALK,
        ))
        self.assertAlmostEqual(
            action.entry_window.maximum_longitudinal_offset_blocks, .12,
        )

    def test_verified_gap_handoff_uses_the_solver_entry_speed_without_widening_b09(self):
        world = known_world({
            (0, 0, 0): BlockGeometry.full_cube("minecraft:grass_block"),
            (0, 0, 1): BlockGeometry.full_cube("minecraft:grass_block"),
            (0, 0, 3): BlockGeometry.full_cube("minecraft:grass_block"),
        })
        graph = build_surface_graph(world.view(), KnownMapBounds(0, 0, 0, 1, 0, 3, True), ground_profile(), ActionProfiles({'step': step_profile(), **{profile.mode.value: profile for profile in (air_profile(MovementMode.JUMP_GAP),)}}))
        start = next(node.node_id for node in graph.nodes
                     if node.node_id.column_z == 0)
        goal = next(node.node_id for node in graph.nodes
                    if node.node_id.column_z == 3)
        request = SurfacePlanningRequest(
            1, "verified-walk-gap-entry", "goal", 1, graph.world_session,
            start, goal,
            initial_resources=ResourceState((("food_points", 20.0),)),
        )
        candidate = astar_surface_plan(graph, request)
        initial = frame(
            world, 1, candidate.path[0].position, (0, 0, 0), on_ground=True,
        )
        admitted = RouteAdmitter().admit_surface(
            candidate, initial, expected_request_id=request.request_id,
            goal_id=request.goal_id, goal_revision=request.goal_revision,
            changed_cells=(),
        )
        self.assertIs(admitted.status, AdmissionStatus.ACCEPTED)
        assert admitted.route is not None
        actions = admitted.route.action_route.actions
        gap_index = next(
            index for index, value in enumerate(actions)
            if type(value) is JumpGapSegment
        )
        self.assertEqual(actions[gap_index].entry_window.maximum_speed_blocks_per_second,
                         .1)

        executor = ActionRouteExecutor(ground_profile(), ActionProfiles({'jump_up': jump_profile(), 'step': step_profile(), **{profile.mode.value: profile for profile in (air_profile(MovementMode.JUMP_GAP),)}}))
        executor.start(
            admitted.route.action_route, initial,
        )
        self.assertIsInstance(executor._controller, motion_nav.FixedRouteController)
        effective = executor._controller.config.handoff_entry_window
        self.assertIsNotNone(effective)
        self.assertAlmostEqual(effective.maximum_speed_blocks_per_second, 3.0)
        self.assertAlmostEqual(
            actions[gap_index].entry_window.maximum_speed_blocks_per_second,
            .1,
        )



    def test_public_motion_navigation_entry_exports_b09_contracts(self) -> None:
        expected = {
            "AirMotionProfile",
            "AirMotionQuery", "ControlledDropEdge",
            "JumpGapEdge", "SurfaceControlledDropEdge", "SurfaceJumpGapEdge",
            "load_air_motion_profiles", "query_air_motion",
            "query_controlled_drop", "query_jump_gap",
        }

        self.assertTrue(expected.issubset(set(motion_nav.__all__)))
        for name in expected:
            self.assertTrue(hasattr(motion_nav, name), name)

    def test_repository_profiles_are_bound_to_environment_and_ordinary_materials(self):
        root = Path(__file__).resolve().parents[2]
        environment = load_frozen_environment(
            root / "config/motion-navigation/environment-v1.json"
        )
        catalog = BlockMotionCatalog.load(
            root / "config/motion-navigation/block-motion-facts-1_21.json",
            root / "config/motion-navigation/vanilla-block-registry-1_21.json",
        )
        profiles = load_air_motion_profiles(
            root / "config/motion-navigation/air-motions-b09-v1.json",
            environment=environment, catalog=catalog,
        )

        self.assertEqual(
            {profile.mode for profile in profiles},
            {MovementMode.JUMP_GAP, MovementMode.CONTROLLED_DROP},
        )
        self.assertTrue(all(
            profile.environment_id == environment.environment_id
            and profile.support_materials == catalog.materials_for_ground_model(
                "ordinary-ground-v1"
            )
            for profile in profiles
        ))

    def test_query_accepts_only_the_profile_relation_and_known_safe_trajectory(self):
        world = known_world({
            (0, 0, 0): BlockGeometry.full_cube("minecraft:grass_block"),
            (0, 0, 2): BlockGeometry.full_cube("minecraft:grass_block"),
        })
        start, end = surface(world, 0, 0, 1.0), surface(world, 0, 2, 1.0)
        profile = air_profile(MovementMode.JUMP_GAP)

        result = query_air_motion(world.view(), start, end, profile)

        self.assertIs(result.status, QueryStatus.FEASIBLE)
        self.assertTrue(result.dependencies)
        wrong = surface(world, 0, 0, 1.0)
        self.assertIs(
            query_air_motion(world.view(), start, wrong, profile).status,
            QueryStatus.UNSUPPORTED,
        )

    def test_query_reports_blocked_and_unknown_without_treating_gap_as_floor(self):
        blocks = {
            (0, 0, 0): BlockGeometry.full_cube("minecraft:grass_block"),
            (0, 0, 2): BlockGeometry.full_cube("minecraft:grass_block"),
        }
        world = known_world(blocks)
        start, end = surface(world, 0, 0, 1.0), surface(world, 0, 2, 1.0)
        profile = air_profile(MovementMode.JUMP_GAP)
        stamp = ObservationStamp(world.session, 2, 2, "test-clock", 100_000_000)
        world.observe_blocks(stamp, {
            (0, 2, 1): BlockGeometry.full_cube("minecraft:stone"),
        })
        self.assertIs(query_air_motion(
            world.view(), start, end, profile,
        ).status, QueryStatus.BLOCKED)

        world = known_world(blocks)
        start, end = surface(world, 0, 0, 1.0), surface(world, 0, 2, 1.0)
        world.invalidate(stamp, ((0, 2, 1),))
        missing = query_air_motion(world.view(), start, end, profile)
        self.assertIs(missing.status, QueryStatus.NEEDS_INFORMATION)
        self.assertIn((0, 2, 1), missing.missing_cells)

    def test_controlled_drop_is_distinct_and_never_requests_jump(self):
        world = known_world({
            (0, 0, 0): BlockGeometry.full_cube("minecraft:grass_block"),
            (0, -1, 1): BlockGeometry.full_cube("minecraft:grass_block"),
        })
        start, end = surface(world, 0, 0, 1.0), surface(world, 0, 1, 0.0)
        profile = air_profile(MovementMode.CONTROLLED_DROP)
        self.assertIs(
            query_air_motion(world.view(), start, end, profile).status,
            QueryStatus.FEASIBLE,
        )
        from mc2p.motion_nav.motion_solver import SolveStatus, solve_air_transition
        from tests.motion_nav.test_continuous_descent import ContinuousDescentTests, world_and_anchor
        anchor, physics_world = world_and_anchor(direct_height=1)
        helper = ContinuousDescentTests()
        solved = solve_air_transition(anchor, physics_world, helper.request(anchor, 1))
        self.assertIs(solved.status, SolveStatus.SOLVED)
        self.assertTrue(all(not command.movement.jump for command in solved.proof.commands))







    def test_surface_planning_preserves_goal_and_rejects_a_hungry_sprint_gap(self):
        world = known_world({
            (0, 0, 0): BlockGeometry.full_cube("minecraft:grass_block"),
            (0, 0, 2): BlockGeometry.full_cube("minecraft:grass_block"),
        })
        graph = build_surface_graph(world.view(), KnownMapBounds(0, 0, 0, 1, 0, 2, True), ground_profile(), ActionProfiles({'step': step_profile(), **{profile.mode.value: profile for profile in (air_profile(MovementMode.JUMP_GAP),)}}))
        gap = next(edge for edge in graph.edges if type(edge) is SurfaceJumpGapEdge)
        end = next(node for node in graph.nodes if node.node_id == gap.end)
        goal = GoalState(
            Aabb(
                end.position[0] - .2, end.position[1] - .1, end.position[2] - .2,
                end.position[0] + .2, end.position[1] + .1, end.position[2] + .2,
            ),
            GoalSupport.SOLID, frozenset({MovementMode.WALK}),
            frozenset({"standing"}), .15,
            minimum_resources=ResourceState((("food_points", 7.0),)),
        )
        hungry = SurfacePlanningRequest(
            1, "hungry-gap", "goal", 1, graph.world_session,
            gap.start, gap.end, initial_resources=ResourceState((("food_points", 6.0),)),
        )
        rejected = astar_surface_plan(graph, hungry)
        self.assertIsNot(rejected.status, SurfacePlanningStatus.COMPLETE)

        request = SurfacePlanningRequest(
            2, "fed-gap", "goal", 1, graph.world_session,
            gap.start, gap.end,
            initial_resources=ResourceState((("food_points", 7.0),)),
            minimum_resources=ResourceState((("food_points", 7.0),)),
            goal_state=goal,
        )
        candidate = astar_surface_plan(graph, request)

        self.assertIs(candidate.status, SurfacePlanningStatus.COMPLETE)
        self.assertEqual(candidate.final_resources,
                         ResourceState((("food_points", 7.0),)))
        self.assertIs(candidate.goal_state, goal)
        self.assertEqual(
            candidate.segments[0].transition.minimum_entry_resources,
            ResourceState((("food_points", 7.0),)),
        )
        hungry_admission = RouteAdmitter().admit_surface(
            candidate,
            frame(
                world, 3, candidate.path[0].position, (0, 0, 0),
                on_ground=True, food_points=6,
            ),
            expected_request_id=request.request_id,
            goal_id=request.goal_id, goal_revision=request.goal_revision,
            changed_cells=(),
        )
        self.assertIs(hungry_admission.status, AdmissionStatus.REJECTED)
        self.assertEqual(hungry_admission.reason,
                         "route_resources_below_minimum")
        initial = frame(
            world, 4, candidate.path[0].position, (0, 0, 0),
            on_ground=True, food_points=7,
        )
        admitted = RouteAdmitter().admit_surface(
            candidate, initial, expected_request_id=request.request_id,
            goal_id=request.goal_id, goal_revision=request.goal_revision,
            changed_cells=(),
        )
        self.assertIs(admitted.status, AdmissionStatus.ACCEPTED)
        self.assertIs(admitted.route.goal_state, goal)
        self.assertIs(admitted.route.action_route.goal_state, goal)
        self.assertEqual(admitted.route.action_route.final_resources,
                         candidate.final_resources)

    def test_surface_graph_adds_typed_gap_and_drop_edges_and_astar_matches_dijkstra(self):
        world = known_world({
            (0, 0, 0): BlockGeometry.full_cube("minecraft:grass_block"),
            (0, 0, 2): BlockGeometry.full_cube("minecraft:grass_block"),
            (1, -1, 2): BlockGeometry.full_cube("minecraft:grass_block"),
        })
        graph = build_surface_graph(world.view(), KnownMapBounds(0, 1, 0, 1, 0, 2, True), ground_profile(), ActionProfiles({'step': step_profile(), **{profile.mode.value: profile for profile in (air_profile(MovementMode.JUMP_GAP),
                          air_profile(MovementMode.CONTROLLED_DROP))}}))
        gap = next(edge for edge in graph.edges if type(edge) is SurfaceJumpGapEdge)
        drop = next(edge for edge in graph.edges if type(edge) is SurfaceControlledDropEdge)
        self.assertIs(type(gap.air_edge), JumpGapEdge)
        self.assertIs(type(drop.air_edge), ControlledDropEdge)

        request = SurfacePlanningRequest(
            1, "b09-route", "goal", 1, graph.world_session,
            gap.start, drop.end,
            initial_resources=ResourceState((("food_points", 20.0),)),
        )
        candidate = astar_surface_plan(graph, request)
        self.assertIs(candidate.status, SurfacePlanningStatus.COMPLETE)
        self.assertAlmostEqual(
            candidate.total_cost_seconds,
            dijkstra_surface_reference(graph, request.start, request.goal),
        )
        self.assertEqual(
            tuple(type(edge) for edge in candidate.segments),
            (SurfaceJumpGapEdge, SurfaceControlledDropEdge),
        )

        start_frame = frame(
            world, 1, graph.nodes[[node.node_id for node in graph.nodes].index(
                request.start
            )].position, (0, 0, 0), on_ground=True,
        )
        admitted = RouteAdmitter().admit_surface(
            candidate, start_frame, expected_request_id=request.request_id,
            goal_id=request.goal_id, goal_revision=request.goal_revision,
            changed_cells=(),
        )
        self.assertIs(admitted.status, AdmissionStatus.ACCEPTED)
        assert admitted.route is not None
        self.assertEqual(
            tuple(type(action) for action in admitted.route.action_route.actions),
            (JumpGapSegment, ControlledDropSegment),
        )


    def test_formal_snapshot_planner_considers_step_and_drop_for_same_surfaces(self):
        world = known_world({
            (0, 0, 0): BlockGeometry.full_cube("minecraft:grass_block"),
            (1, -1, 0): BlockGeometry.full_cube("minecraft:grass_block"),
        })
        bounds = KnownMapBounds(0, 1, 0, 1, 0, 0, True)
        progress = KnownMapSnapshotBuilder(world.view(), bounds).advance(
            world.view(), 10_000,
        )
        self.assertIs(progress.status, SnapshotBuildStatus.COMPLETE)
        graph = build_surface_graph(world.view(), bounds, ground_profile(), ActionProfiles({'step': replace(
                step_profile(), maximum_down_height_blocks=1.0,
                cost_seconds=1.0,
            ), **{profile.mode.value: profile for profile in (air_profile(MovementMode.CONTROLLED_DROP),)}}))
        start = next(node.node_id for node in graph.nodes
                     if node.node_id.column_x == 0)
        goal = next(node.node_id for node in graph.nodes
                    if node.node_id.column_x == 1)
        request = SurfacePlanningRequest(
            9, "parallel-step-drop", "goal", 1, world.session.value,
            start, goal,
        )

        candidate = plan_known_surface_snapshot(progress.snapshot, ground_profile(), ActionProfiles({'step': replace(
                step_profile(), maximum_down_height_blocks=1.0,
                cost_seconds=1.0,
            ), **{profile.mode.value: profile for profile in (air_profile(MovementMode.CONTROLLED_DROP),)}}), request)

        self.assertIs(candidate.status, SurfacePlanningStatus.COMPLETE)
        self.assertIs(type(candidate.segments[0]), SurfaceControlledDropEdge)
        self.assertAlmostEqual(candidate.total_cost_seconds, .7)

    def test_flat_middle_support_rejects_gap_before_expensive_sweep(self):
        world = known_world({
            (0, 0, 0): BlockGeometry.full_cube("minecraft:grass_block"),
            (0, 0, 1): BlockGeometry.full_cube("minecraft:grass_block"),
            (0, 0, 2): BlockGeometry.full_cube("minecraft:grass_block"),
        })
        with patch(
            "mc2p.motion_nav.known_map_planner.query_jump_gap",
            side_effect=AssertionError("flat support must reject JumpGap early"),
        ):
            graph = build_surface_graph(world.view(), KnownMapBounds(0, 0, 1, 1, 0, 2, True), ground_profile(), ActionProfiles({'step': step_profile(), **{profile.mode.value: profile for profile in (air_profile(MovementMode.JUMP_GAP),)}}))

        self.assertFalse(any(type(edge) is SurfaceJumpGapEdge
                             for edge in graph.edges))

    def test_walkable_lower_middle_support_rejects_gap_before_expensive_sweep(self):
        world = known_world({
            (0, 0, 0): BlockGeometry.full_cube("minecraft:grass_block"),
            (0, 0, 1): BlockGeometry(
                "minecraft:dirt_path", "boxes",
                (Aabb(0, 0, 0, 1, 15 / 16, 1),),
            ),
            (0, 0, 2): BlockGeometry.full_cube("minecraft:grass_block"),
        })
        motion = replace(
            ground_profile(),
            support_materials=frozenset({
                "minecraft:grass_block", "minecraft:dirt_path",
            }),
        )

        with patch(
            "mc2p.motion_nav.known_map_planner.query_jump_gap",
            side_effect=AssertionError(
                "a walkable shallow depression must reject JumpGap early"
            ),
        ):
            graph = build_surface_graph(world.view(), KnownMapBounds(0, 0, 0, 1, 0, 2, True), motion, ActionProfiles({'step': step_profile(), **{profile.mode.value: profile for profile in (air_profile(MovementMode.JUMP_GAP),)}}))

        self.assertFalse(any(type(edge) is SurfaceJumpGapEdge
                             for edge in graph.edges))
        self.assertTrue(any(
            type(edge) is SurfaceWalkEdge
            and edge.start.column_z == 0
            and edge.end.column_z == 1
            for edge in graph.edges
        ))

    def test_formal_air_planning_reports_missing_top_clearance(self):
        world = known_world({
            (0, 0, 0): BlockGeometry.full_cube("minecraft:grass_block"),
            (0, 0, 2): BlockGeometry.full_cube("minecraft:grass_block"),
        })
        bounds = KnownMapBounds(0, 0, 1, 1, 0, 2, True)
        progress = KnownMapSnapshotBuilder(world.view(), bounds).advance(
            world.view(), 10_000,
        )
        request = SurfacePlanningRequest(
            10, "missing-air-clearance", "goal", 1, world.session.value,
            SurfaceNodeId(0, 0, 1, 0), SurfaceNodeId(0, 2, 1, 0),
        )

        candidate = plan_known_surface_snapshot(progress.snapshot, ground_profile(), ActionProfiles({'step': step_profile(), **{profile.mode.value: profile for profile in (air_profile(MovementMode.JUMP_GAP),)}}), request)

        self.assertIs(candidate.status, SurfacePlanningStatus.UNSUPPORTED)
        self.assertEqual(candidate.reasons,
                         ("insufficient_top_clearance",))

    def test_walk_gap_walk_route_is_built_and_can_be_planned_in_background(self):
        world = known_world({
            (0, 0, -1): BlockGeometry.full_cube("minecraft:grass_block"),
            (0, 0, 0): BlockGeometry.full_cube("minecraft:grass_block"),
            (0, 0, 2): BlockGeometry.full_cube("minecraft:grass_block"),
            (0, 0, 3): BlockGeometry.full_cube("minecraft:grass_block"),
        })
        bounds = KnownMapBounds(0, 0, 1, 1, -1, 3, True,
                                extra_top_clearance_cells=2)
        graph = build_surface_graph(world.view(), bounds, ground_profile(), ActionProfiles({'step': step_profile(), **{profile.mode.value: profile for profile in (air_profile(MovementMode.JUMP_GAP),)}}))
        start = next(node.node_id for node in graph.nodes
                     if node.node_id.column_z == -1)
        goal = next(node.node_id for node in graph.nodes
                    if node.node_id.column_z == 3)
        request = SurfacePlanningRequest(
            2, "b09-walk-gap-walk", "goal", 1, graph.world_session,
            start, goal,
            initial_resources=ResourceState((("food_points", 20.0),)),
        )
        candidate = astar_surface_plan(graph, request)
        self.assertEqual(
            tuple(type(edge) for edge in candidate.segments),
            (SurfaceWalkEdge, SurfaceJumpGapEdge, SurfaceWalkEdge),
        )
        admitted = RouteAdmitter().admit_surface(
            candidate,
            frame(world, 1, next(node.position for node in graph.nodes
                                 if node.node_id == start),
                  (0, 0, 0), on_ground=True),
            expected_request_id=request.request_id,
            goal_id=request.goal_id, goal_revision=request.goal_revision,
            changed_cells=(),
        )
        self.assertIs(admitted.status, AdmissionStatus.ACCEPTED)
        assert admitted.route is not None
        self.assertEqual(
            tuple(type(action) for action in admitted.route.action_route.actions),
            (WalkSegment, JumpGapSegment, WalkSegment),
        )

        builder = KnownMapSnapshotBuilder(world.view(), bounds)
        progress = builder.advance(world.view(), 10_000)
        self.assertIs(progress.status, SnapshotBuildStatus.COMPLETE)
        worker = PlannerWorker()
        try:
            worker.submit_surface_snapshot(progress.snapshot, ground_profile(), ActionProfiles({'step': step_profile(), **{profile.mode.value: profile for profile in (air_profile(MovementMode.JUMP_GAP),)}}), request)
            result = None
            deadline = time.perf_counter() + 3
            while result is None and time.perf_counter() < deadline:
                result = worker.poll_latest()
                time.sleep(.01)
            self.assertIsNotNone(result)
            self.assertIs(result.status, SurfacePlanningStatus.COMPLETE)
            self.assertEqual(
                tuple(type(edge) for edge in result.segments),
                (SurfaceWalkEdge, SurfaceJumpGapEdge, SurfaceWalkEdge),
            )
        finally:
            worker.close()


if __name__ == "__main__":
    unittest.main()
