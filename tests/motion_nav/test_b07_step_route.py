from __future__ import annotations

from mc2p.motion_nav.actions.profiles import ActionProfiles

import unittest
from types import SimpleNamespace

from mc2p.contracts.action_v1 import MovementV1
from mc2p.motion_nav.action_route import JumpUpSegment, StepSegment
from mc2p.motion_nav.action_route_executor import ActionRouteExecutor, ActionRouteState
from mc2p.motion_nav.actions.step import StepController
from mc2p.motion_nav.known_map_planner import (
    KnownMapBounds, SurfacePlanningRequest, astar_surface_plan,
    build_surface_graph,
)
from mc2p.motion_nav.online_motion import InputApplicationLedger
from mc2p.motion_nav.route_admission import (
    ActiveRouteTracker, AdmissionStatus, CorridorStatus, RouteAdmitter,
)
from mc2p.motion_nav.support_surfaces import query_support_surfaces
from tests.motion_nav.test_b07_step_transition import frame, profile as step_profile
from tests.motion_nav.test_b07_surface_planning import mixed_height_world, ordinary_profile
from tests.motion_nav.test_jump_up import jump_profile
from tests.motion_nav.test_fixed_route_walk import profile as grass_profile
from tests.motion_nav.test_b07_support_surfaces import surface_world
from mc2p.motion_nav.world_model import BlockGeometry, ObservationStamp, WorldKnowledge, WorldSessionId
from mc2p.motion_nav.world_model import Aabb


class B07StepRouteTests(unittest.TestCase):
    def test_step_up_binds_a_one_tick_material_proof_before_hidden_sample(self):
        from tests.motion_nav.test_navigation_session import _ground_anchor

        session = WorldSessionId("b07-step-hidden-material")
        world = WorldKnowledge(session)
        observed = ObservationStamp(session, 0, 0, "test-clock", 0)
        hidden = (1, 63, 0)
        world.confirm_air(observed, tuple(
            (x, y, z) for x in range(-2, 6) for y in range(61, 69)
            for z in range(-2, 3) if (x, y, z) != hidden
        ))
        stone = BlockGeometry.full_cube("minecraft:stone")
        slab = BlockGeometry("minecraft:smooth_stone_slab", "boxes",
                             (Aabb(0, 0, 0, 1, .5, 1),))
        world.observe_blocks(observed, {
            (x, 63 if x <= 0 else 64, z): stone if x <= 0 else slab
            for x in range(-2, 6) for z in range(-2, 3)
        })
        start = query_support_surfaces(world.view(), 0, 0, 64., 64.).surfaces[0]
        end = query_support_surfaces(world.view(), 1, 0, 64.5, 64.5).surfaces[0]
        controller = StepController(step_profile())
        initial = frame(world, 0, (.5, 64., .5))
        controller.start(start, end, initial)
        ledger = InputApplicationLedger()

        def tick(current, *, anchor):
            return controller.decide_tick(SimpleNamespace(
                frame=current, state_anchor=anchor, input_ledger=ledger,
                input_confirmed=True, cancel_requested=False,
                ground_profile=ordinary_profile(),
            ))

        self.assertIsNone(tick(initial, anchor=_ground_anchor(initial)).material_proof)
        lower = frame(world, 2, (.68, 64., .5), velocity=(1.1, 0., 0.))
        last_anchor = _ground_anchor(lower)
        rising = tick(lower, anchor=last_anchor)

        self.assertFalse(rising.movement.jump)
        self.assertIsNotNone(rising.material_proof)
        self.assertIn(hidden, rising.material_proof.material_cells)
        self.assertEqual(rising.material_proof.command, rising.movement)
        self.assertEqual(rising.material_proof.reference_state(3).position[1], 64.5)
        self.assertEqual(rising.look.yaw_delta_degrees, 0.)
        self.assertEqual(rising.expected_movement_tick, 3)
        self.assertEqual(rising.latest_movement_tick, 3)

        upper = 3 + controller.profile.maximum_ticks
        for sequence in range(3, upper + 1):
            delayed = frame(world, sequence, (1.2, 64.5, .5), velocity=(1.1, 0., 0.))
            waiting = tick(delayed, anchor=last_anchor if sequence % 2 else None)
            self.assertFalse(waiting.submit_input)
            self.assertEqual(waiting.movement, MovementV1())

        approaching_frame = frame(world, upper + 1, (1.4, 64.5, .5), velocity=(2.3, 0., 0.))
        approaching = tick(approaching_frame, anchor=_ground_anchor(approaching_frame))

        self.assertEqual(approaching.movement.forward, -1)
        self.assertEqual(approaching.movement, approaching.material_proof.command)
        landed = frame(world, upper + 2, (1.5, 64.5, .5))
        self.assertTrue(tick(landed, anchor=_ground_anchor(landed)).advance)

    def test_automatic_step_up_binds_the_actual_input_over_thin_snow(self):
        from dataclasses import replace

        from mc2p.motion_nav.geometry import QueryStatus
        from mc2p.motion_nav.step_transition import query_step
        from mc2p.motion_nav.world_model import CellKnowledge
        from tests.motion_nav.test_navigation_session import _ground_anchor

        for lowered in (False, True):
            with self.subTest(lowered=lowered):
                session = WorldSessionId("b07-step-thin-snow")
                world = WorldKnowledge(session)
                stamp = ObservationStamp(session, 0, 0, "test-clock", 0)
                first_hidden_x = -2 if lowered else 1
                unknown_floors = {(x, 63, z) for x in range(first_hidden_x, 6) for z in range(-2, 3)}
                world.confirm_air(stamp, tuple(
                    (x, y, z) for x in range(-2, 6) for y in range(61, 69)
                    for z in range(-2, 3) if (x, y, z) not in unknown_floors
                ))
                base_y = 64 if lowered else 63
                base = (BlockGeometry.empty("minecraft:snow") if lowered
                        else BlockGeometry.full_cube("minecraft:stone"))
                snow = BlockGeometry("minecraft:snow", "boxes", (Aabb(0, 0, 0, 1, .375, 1),))
                world.observe_blocks(stamp, {
                    (x, base_y if x <= 0 else 64, z): base if x <= 0 else snow
                    for x in range(-2, 6) for z in range(-2, 3)
                })
                view = world.view()
                start, = query_support_surfaces(
                    view, 0, 0, 64., 64., allow_thin_snow=True).surfaces
                end, = query_support_surfaces(
                    view, 1, 0, 64.375, 64.375, allow_thin_snow=True).surfaces
                self.assertIs(query_step(view, start, end, step_profile()).status,
                              QueryStatus.NEEDS_INFORMATION)
                geometry = query_step(view, start, end, step_profile(), allow_thin_snow=True)
                self.assertIs(geometry.status, QueryStatus.FEASIBLE)
                self.assertTrue({(1, 63, 0), (1, 64, 0)}.issubset(geometry.dependencies))
                self.assertIs(query_step(view, end, start, step_profile(), allow_thin_snow=True).status,
                              QueryStatus.NEEDS_INFORMATION)

                controller = StepController(step_profile())
                feet_y = 63.875 if lowered else 64.
                initial = frame(world, 0, (.68, feet_y, .5), velocity=(1.1, 0., 0.))
                controller.start(start, end, initial)
                ledger = InputApplicationLedger()
                ground = ordinary_profile()
                ground = replace(ground, support_materials=ground.support_materials | {"minecraft:snow"})

                def tick(current, anchor):
                    return controller.decide_tick(SimpleNamespace(
                        frame=current, state_anchor=anchor, input_ledger=ledger,
                        input_confirmed=True, cancel_requested=False, ground_profile=ground))

                self.assertFalse(tick(initial, None).submit_input)
                rising = tick(initial, _ground_anchor(initial))
                self.assertEqual(rising.movement, MovementV1(forward=1), rising.reason)
                self.assertEqual(rising.expected_movement_tick, 1)
                self.assertEqual(rising.latest_movement_tick, 1)
                self.assertEqual(rising.material_proof.command, rising.movement)
                self.assertEqual(rising.material_proof.reference_state(1).position[1], 64.375)
                sources = {item.floor_cell for item in rising.material_proof.thin_snow_foundations}
                self.assertIn((1, 63, 0), sources)
                if lowered:
                    self.assertIn((0, 63, 0), sources)
                self.assertIs(world.view().cell((1, 63, 0)).knowledge, CellKnowledge.UNKNOWN)

                landed = frame(world, 1, end.position)
                self.assertTrue(tick(landed, _ground_anchor(landed)).advance)

    def candidate(self):
        world = mixed_height_world()
        graph = build_surface_graph(world.view(), KnownMapBounds(0, 1, 0, 1, 0, 0, True), ordinary_profile(), ActionProfiles({'step': step_profile()}))
        start = next(node.node_id for node in graph.nodes
                     if node.position[0] == .5)
        goal = next(node.node_id for node in graph.nodes
                    if node.position[0] == 1.5)
        request = SurfacePlanningRequest(
            1, "surface-route", "surface-goal", 1,
            world.session.value, start, goal,
        )
        return world, astar_surface_plan(graph, request), request

    def test_admission_preserves_step_as_a_typed_action(self):
        world, candidate, request = self.candidate()
        initial = frame(world, 0, candidate.path[0].position)

        result = RouteAdmitter().admit_surface(
            candidate, initial, expected_request_id=request.request_id,
            goal_id=request.goal_id, goal_revision=request.goal_revision,
            changed_cells=(),
        )

        self.assertIs(result.status, AdmissionStatus.ACCEPTED)
        self.assertIsNotNone(result.route)
        self.assertEqual(len(result.route.action_route.actions), 1)
        self.assertIs(type(result.route.action_route.actions[0]), StepSegment)
        self.assertIsNotNone(result.route.action_route.actions[0].entry_window)

    def test_changed_step_dependency_is_rejected_before_execution(self):
        world, candidate, request = self.candidate()
        initial = frame(world, 0, candidate.path[0].position)

        result = RouteAdmitter().admit_surface(
            candidate, initial, expected_request_id=request.request_id,
            goal_id=request.goal_id, goal_revision=request.goal_revision,
            changed_cells=(candidate.dependencies[0],),
        )

        self.assertIs(result.status, AdmissionStatus.REJECTED)
        self.assertEqual(result.reason, "route_dependencies_changed")

    def test_active_surface_route_tracker_invalidates_a_changed_corridor(self):
        world, candidate, request = self.candidate()
        initial = frame(world, 0, candidate.path[0].position)
        admitted = RouteAdmitter().admit_surface(
            candidate, initial, expected_request_id=request.request_id,
            goal_id=request.goal_id, goal_revision=request.goal_revision,
            changed_cells=(),
        )
        self.assertIsNotNone(admitted.route)
        tracker = ActiveRouteTracker(admitted.route, candidate)
        changed = admitted.route.corridor.dependencies[0]

        tracker.apply_changes((changed,))
        update = tracker.update(0.0)

        self.assertIs(update.status, CorridorStatus.BLOCKED_BY_CHANGE)

    def test_executor_runs_step_controller_and_observes_endpoint(self):
        world, candidate, request = self.candidate()
        initial = frame(world, 0, candidate.path[0].position)
        admitted = RouteAdmitter().admit_surface(
            candidate, initial, expected_request_id=request.request_id,
            goal_id=request.goal_id, goal_revision=request.goal_revision,
            changed_cells=(),
        ).route
        self.assertIsNotNone(admitted)
        executor = ActionRouteExecutor(ordinary_profile(), ActionProfiles({'jump_up': jump_profile(), 'step': step_profile()}))
        executor.start(admitted.action_route, initial)

        moving = executor.decide(initial)
        landed = executor.decide(frame(world, 1, candidate.path[-1].position))

        self.assertIs(moving.state, ActionRouteState.RUNNING)
        self.assertFalse(moving.movement.jump)
        self.assertIs(landed.state, ActionRouteState.COMPLETE)

    def test_surface_route_preserves_existing_jump_up_action(self):
        world = surface_world({
            (0, 0, 0): BlockGeometry.full_cube("minecraft:grass_block"),
            (1, 1, 0): BlockGeometry.full_cube("minecraft:grass_block"),
        })
        graph = build_surface_graph(world.view(), KnownMapBounds(0, 1, 1, 2, 0, 0, True), grass_profile(), ActionProfiles({'jump_up': jump_profile(), 'step': step_profile()}))
        start = next(node.node_id for node in graph.nodes if node.position[1] == 1)
        goal = next(node.node_id for node in graph.nodes if node.position[1] == 2)
        request = SurfacePlanningRequest(
            3, "surface-jump-route", "surface-jump-goal", 1,
            world.session.value, start, goal,
        )
        candidate = astar_surface_plan(graph, request)
        initial = frame(world, 0, candidate.path[0].position)

        admitted = RouteAdmitter().admit_surface(
            candidate, initial, expected_request_id=request.request_id,
            goal_id=request.goal_id, goal_revision=request.goal_revision,
            changed_cells=(),
        )

        self.assertIs(admitted.status, AdmissionStatus.ACCEPTED)
        self.assertIs(type(admitted.route.action_route.actions[0]), JumpUpSegment)

    def test_two_step_actions_handoff_in_the_same_control_frame(self):
        world = surface_world({
            (0, 0, 0): BlockGeometry(
                "minecraft:smooth_stone_slab", "boxes",
                (Aabb(0, 0, 0, 1, .5, 1),),
            ),
            (1, 0, 0): BlockGeometry.full_cube("minecraft:stone"),
            (2, 0, 0): BlockGeometry.full_cube("minecraft:stone"),
            (2, 1, 0): BlockGeometry(
                "minecraft:smooth_stone_slab", "boxes",
                (Aabb(0, 0, 0, 1, .5, 1),),
            ),
        })
        world.confirm_air(
            ObservationStamp(world.session, 2, 2, "test-clock", 2),
            ((2, -2, 0), (2, -1, 0), (2, 2, 0), (2, 3, 0)),
        )
        graph = build_surface_graph(world.view(), KnownMapBounds(0, 2, 0, 2, 0, 0, True), ordinary_profile(), ActionProfiles({'step': step_profile()}))
        ordered = sorted(graph.nodes, key=lambda node: node.position[0])
        request = SurfacePlanningRequest(
            2, "two-step-route", "two-step-goal", 1,
            world.session.value, ordered[0].node_id, ordered[-1].node_id,
        )
        candidate = astar_surface_plan(graph, request)
        admitted = RouteAdmitter().admit_surface(
            candidate, frame(world, 0, ordered[0].position),
            expected_request_id=request.request_id,
            goal_id=request.goal_id, goal_revision=request.goal_revision,
            changed_cells=(),
        ).route
        self.assertIsNotNone(admitted)
        self.assertEqual(
            tuple(type(action) for action in admitted.action_route.actions),
            (StepSegment, StepSegment),
        )
        executor = ActionRouteExecutor(ordinary_profile(), ActionProfiles({'jump_up': jump_profile(), 'step': step_profile()}))
        initial = frame(world, 0, ordered[0].position)
        executor.start(admitted.action_route, initial)
        executor.decide(initial)

        handoff = executor.decide(frame(world, 1, ordered[1].position))

        self.assertIs(handoff.state, ActionRouteState.RUNNING)
        self.assertEqual(handoff.action_index, 1)
        self.assertNotEqual(handoff.reason_code, "action_route_complete")
        self.assertNotEqual(handoff.reason_code, "step_complete")


if __name__ == "__main__":
    unittest.main()
