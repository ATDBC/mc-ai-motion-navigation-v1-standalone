"""T327 terrain, formal observation, and trace evidence for thin snow."""
from dataclasses import replace
import math
import unittest

from mc2p.contracts.action_v1 import MovementV1
from mc2p.motion_nav.block_motion_traits import ORDINARY_GROUND_MODEL_ID, default_block_motion_catalog
from mc2p.motion_nav.fixed_route import FixedRoute, FixedRouteController, FixedRouteState, RoutePoint
from mc2p.motion_nav.ground_motion import GroundMotionProfile
from mc2p.motion_nav.ground_traversal import GroundTraversalStatus, verify_ground_traversal
from mc2p.motion_nav.physics_adapter import PhysicsWorldView, build_physics_state
from mc2p.motion_nav.physics_types import JAVA_1_21_RULESET
from mc2p.motion_nav.runtime_adapter import NavigationObservationAdapter
from mc2p.motion_nav.world_model import Aabb, BlockGeometry, CellFact, CellKnowledge, WorldView
from scripts.exploration_fabric_cli import SCENE_NAMES
from scripts.exploration_fabric_runtime import build_fixture, thin_cover_knowledge
from scripts.exploration_gauge import load_scene
from tests.sim.native_vision import NativeVisionBackend


class ThinSnowFixtureTests(unittest.TestCase):
    def _fixture(self, name):
        self.assertIn(name, SCENE_NAMES)
        fixture = build_fixture(name, offset=(0, 0, 0))
        self.assertEqual(load_scene(name)[:4],
                         (fixture.scene, fixture.start, fixture.goal, fixture.yaw_degrees))
        for x, y, z in (fixture.start, fixture.goal):
            column = (math.floor(x), math.floor(z))
            tops = [by + box.max_y for (bx, by, bz), block in fixture.scene.solids.items()
                    if (bx, bz) == column
                    for box in fixture.scene.geometry(block).world_boxes((0, 0, 0))]
            self.assertEqual(y, max(tops))
        return fixture

    def _observe_frame(self, fixture, *, position=None):
        backend = NativeVisionBackend([0], fixture.scene, position or fixture.start,
                                      yaw_degrees=fixture.yaw_degrees, full_view_air=True)
        self.addCleanup(backend.close)
        return NavigationObservationAdapter().ingest(backend.observation())

    def _observe(self, fixture, *, position=None):
        return self._observe_frame(fixture, position=position).world

    def _assert_goal_outside_initial_view(self, fixture, world):
        x, y, z = map(math.floor, fixture.goal)
        for dy in (-1, 0, 1):
            self.assertIs(world.cell((x, y + dy, z)).knowledge, CellKnowledge.UNKNOWN)

    def test_continuous_one_layer_keeps_its_floor_hidden_in_formal_vision(self):
        bare = self._fixture("t327-snow-bare")
        snow = self._fixture("t327-snow-one")
        self.assertEqual((bare.start, bare.goal), (snow.start, snow.goal))
        overlays = {point: material for point, material in snow.scene.solids.items()
                    if point not in bare.scene.solids}
        self.assertEqual({p: v for p, v in snow.scene.solids.items() if p not in overlays},
                         bare.scene.solids)
        self.assertEqual(set(overlays.values()), {"minecraft:snow[layers=1]"})
        for z in range(math.floor(snow.start[2]), math.floor(snow.goal[2]) + 1):
            self.assertIn((0, 64, z), overlays)
            self.assertEqual(snow.scene.solids[0, 63, z], "minecraft:dirt")
        bare_world, snow_world = self._observe(bare), self._observe(snow)
        self._assert_goal_outside_initial_view(bare, bare_world)
        self._assert_goal_outside_initial_view(snow, snow_world)
        trace = thin_cover_knowledge(snow.scene, snow_world, (.5, 64., 3.5))
        sample = next(row for row in trace if row["position"] == (0, 64, 3))
        self.assertEqual((sample["fixture_state"], sample["knowledge"], sample["collision_top"]),
                         ("minecraft:snow[layers=1]", "block", 0.))
        self.assertEqual((sample["support_knowledge"], sample["support_material"]), ("unknown", None))
        for z in (3, 5):
            with self.subTest(z=z):
                self.assertIs(bare_world.cell((0, 63, z)).knowledge, CellKnowledge.BLOCK)
                self.assertEqual(snow_world.cell((0, 64, z)).block.material_key, "minecraft:snow")
                self.assertEqual(snow_world.cell((0, 64, z)).block.boxes, ())
                self.assertIs(snow_world.cell((0, 63, z)).knowledge, CellKnowledge.UNKNOWN)

    def test_transitions_observe_collision_height_without_learning_the_floor(self):
        fixture = self._fixture("t327-snow-transitions")
        self._assert_goal_outside_initial_view(fixture, self._observe(fixture))
        for entry_z, layers, previous_height, height in (
                (5, 2, 0., .125), (13, 4, .125, .375), (21, 5, .375, .5)):
            with self.subTest(layers=layers):
                world = self._observe(fixture, position=(.5, 64. + previous_height, entry_z - 2.5))
                cover = (0, 64, entry_z + 1)
                floor = (0, 63, entry_z + 1)
                self.assertEqual(fixture.scene.solids[cover], f"minecraft:snow[layers={layers}]")
                self.assertEqual(world.cell(cover).block.material_key, "minecraft:snow")
                self.assertEqual(max(box.max_y for box in world.cell(cover).block.boxes), height)
                self.assertIs(world.cell(floor).knowledge, CellKnowledge.UNKNOWN)

    def test_known_fence_under_carpet_remains_in_the_upper_body_sweep(self):
        fixture = self._fixture("t327-carpet-fence")
        world = self._observe(fixture)
        self._assert_goal_outside_initial_view(fixture, world)
        fence, carpet = (0, 63, 6), (0, 64, 6)
        self.assertEqual(world.cell(carpet).block.material_key, "minecraft:white_carpet")
        self.assertEqual(world.cell(fence).block.material_key, "minecraft:oak_fence")
        fence_box = Aabb(.375, 63., 6.375, .625, 64.5, 6.625)
        self.assertEqual(world.cell(fence).block.world_boxes(fence), (fence_box,))
        body = Aabb(.2, 64.0625, 5., .8, 65.8625, 5.6)
        sweep = PhysicsWorldView(world, JAVA_1_21_RULESET).shapes_for_sweep(body, (0., 0., 1.5))
        self.assertIn(fence, sweep.dependencies)
        self.assertIn(fence_box, sweep.boxes)


    @staticmethod
    def _motion_profile():
        catalog = default_block_motion_catalog()
        return GroundMotionProfile(
            .05, 37., .546, 4.317,
            catalog.materials_for_ground_model(ORDINARY_GROUND_MODEL_ID, include_shape_materials=True),
            ground_model_id=ORDINARY_GROUND_MODEL_ID, motion_catalog=catalog,
        )
    @staticmethod
    def _physics_state(frame):
        state = build_physics_state(frame, JAVA_1_21_RULESET, dict(
            jumping_cooldown_ticks=0, movement_speed_attribute=.1,
            step_height_blocks=.6, gravity_attribute=.08, jump_strength_attribute=.42,
        )).require_state()
        return replace(state, movement_tick_id=frame.body.movement_tick_id)

    def test_live_walk_binds_observed_snow_foundations_to_the_input_lease(self):
        fixture = self._fixture("t327-snow-one")
        frame = self._observe_frame(fixture)
        motion = self._motion_profile()
        state = self._physics_state(frame)
        route = FixedRoute("one-layer-snow", (RoutePoint(*fixture.start), RoutePoint(.5, 64., 8.5)))
        controller = FixedRouteController(motion)
        controller.start(route, frame)

        decision = controller.decide(frame, physics_state=state)

        self.assertIs(decision.state, FixedRouteState.RUNNING)
        self.assertEqual(decision.movement, MovementV1(forward=1), decision)
        proof = decision.material_proof
        self.assertIsNotNone(proof)
        self.assertEqual((proof.command, proof.control_ticks),
                         (decision.movement, decision.input_lease_ticks))
        self.assertTrue(proof.thin_snow_foundations)
        self.assertTrue(proof.matches(frame.world))
        self.assertIs(frame.world.cell((0, 63, 3)).knowledge, CellKnowledge.UNKNOWN)

        controller = FixedRouteController(motion)
        controller.start(route, frame)
        self.assertEqual(controller.decide(frame).movement, MovementV1())


    def test_ordinary_traversal_plans_the_2_4_and_5_layer_auto_steps(self):
        fixture = self._fixture("t327-snow-transitions")
        motion = self._motion_profile()
        for entry_z, previous_height, height in ((5, 0., .125), (13, .125, .375), (21, .375, .5)):
            with self.subTest(entry_z=entry_z):
                start = (.5, 64. + previous_height, entry_z - 2.5)
                end = (.5, 64. + height, entry_z + 2.5)
                frame = self._observe_frame(fixture, position=start)
                state = self._physics_state(frame)
                route = FixedRoute("snow-step", (RoutePoint(*start), RoutePoint(*end)))

                result = verify_ground_traversal(
                    state, route, PhysicsWorldView(frame.world, JAVA_1_21_RULESET),
                    motion, maximum_ticks=65,
                )

                self.assertIs(result.status, GroundTraversalStatus.VERIFIED, result)
                self.assertAlmostEqual(result.plan.trajectory[-1].position[1], end[1])
                self.assertTrue(all(not command.jump for command in result.plan.inputs))
                self.assertIs(frame.world.cell((0, 63, entry_z + 1)).knowledge,
                              CellKnowledge.UNKNOWN)

                live_frame = self._observe_frame(
                    fixture, position=(.5, start[1], entry_z - .38))
                # The already-admitted route is tested with a settled observation.
                live_frame = replace(live_frame, changed_cells=())
                live = self._physics_state(live_frame)
                controller = FixedRouteController(motion)
                controller.start(route, live_frame, traversal_plan=result.plan)
                decision = controller.decide(live_frame, physics_state=live)

                self.assertEqual(decision.movement, MovementV1(forward=1), decision)
                self.assertIsNotNone(decision.material_proof)
                self.assertTrue(decision.material_proof.matches(live_frame.world))
                first = decision.material_proof.reference_state(live.movement_tick_id + 1)
                self.assertAlmostEqual(first.position[1], end[1])


    def test_traversal_retains_only_a_physically_equivalent_snow_foundation(self):
        fixture = self._fixture("t327-snow-transitions")
        motion = self._motion_profile()
        start = (.5, 64., 2.5)
        initial = self._observe_frame(fixture, position=start)
        route = FixedRoute("snow-step-promotion", (RoutePoint(*start), RoutePoint(.5, 64.125, 7.5)))
        planned = verify_ground_traversal(
            self._physics_state(initial), route, PhysicsWorldView(initial.world, JAVA_1_21_RULESET),
            motion, maximum_ticks=65,
        )
        self.assertIs(planned.status, GroundTraversalStatus.VERIFIED, planned)
        plan = planned.plan
        floor, cover = (0, 63, 5), (0, 64, 5)
        self.assertIn(floor, {source.floor_cell for source in plan.thin_snow_foundations})
        self.assertIs(initial.world.cell(floor).knowledge, CellKnowledge.UNKNOWN)
        self.assertFalse(plan.preserves_snow_foundation(initial.world, floor))

        observed = self._observe_frame(fixture, position=(.5, 64., 4.68))
        self.assertEqual(observed.world.cell(floor).block.material_key, "minecraft:dirt")
        self.assertTrue(plan.preserves_snow_foundation(observed.world, floor))
        self.assertFalse(plan.preserves_snow_foundation(observed.world, cover))
        promotion = replace(observed, changed_cells=(floor,))
        controller = FixedRouteController(motion)
        controller.start(route, initial, traversal_plan=plan)
        decision = controller.decide(promotion, physics_state=self._physics_state(promotion))
        self.assertIs(decision.state, FixedRouteState.RUNNING, decision)
        self.assertEqual(decision.movement, MovementV1(forward=1), decision)

        floor_fact, cover_fact = observed.world.cell(floor), observed.world.cell(cover)
        for floor_block, cover_block in (
                (BlockGeometry.full_cube("minecraft:blue_ice"), cover_fact.block),
                (BlockGeometry("minecraft:dirt_path", "boxes", (Aabb(0, 0, 0, 1, .9375, 1),)),
                 cover_fact.block),
                (floor_fact.block, BlockGeometry.empty("minecraft:snow"))):
            with self.subTest(floor=floor_block, cover=cover_block):
                altered = WorldView.detached(
                    observed.session, observed.world.geometry_revision,
                    observed.world.evidence_revision,
                    {floor: CellFact(CellKnowledge.BLOCK, floor_fact.stamp, floor_block),
                     cover: CellFact(CellKnowledge.BLOCK, cover_fact.stamp, cover_block)},
                )
                self.assertFalse(plan.preserves_snow_foundation(altered, floor))


    def test_five_layer_entry_proves_release_over_the_adjacent_four_layer_foundation(self):
        fixture = self._fixture("t327-snow-transitions")
        motion = self._motion_profile()
        start = (.5, 64.375, 18.5)
        initial = self._observe_frame(fixture, position=start)
        route = FixedRoute("snow-4-to-5", (RoutePoint(*start), RoutePoint(.5, 64.5, 26.5)))
        traversal = verify_ground_traversal(
            self._physics_state(initial), route, PhysicsWorldView(initial.world, JAVA_1_21_RULESET),
            motion, maximum_ticks=90,
        )
        self.assertIs(traversal.status, GroundTraversalStatus.VERIFIED, traversal)

        # The body has auto-stepped and still overlaps the trailing four-layer column.
        frame = self._observe_frame(fixture, position=(.476, 64.5, 20.774))
        frame = replace(frame, changed_cells=(), body=replace(
            frame.body, velocity_blocks_per_second=(.0047, -1.568, 2.357)))
        four_floor, five_floor = (0, 63, 20), (0, 63, 21)
        for position in (four_floor, five_floor):
            self.assertIs(frame.world.cell(position).knowledge, CellKnowledge.UNKNOWN)
        controller = FixedRouteController(motion)
        controller.start(route, initial, traversal_plan=traversal.plan)

        command = controller.decide(frame, physics_state=self._physics_state(frame))

        self.assertEqual(command.movement, MovementV1(forward=1), command)
        proof = command.material_proof
        self.assertIsNotNone(proof)
        self.assertIn(four_floor, {source.floor_cell for source in proof.thin_snow_foundations})
        self.assertIn(five_floor, proof.material_cells)
        self.assertTrue(proof.matches(frame.world))
