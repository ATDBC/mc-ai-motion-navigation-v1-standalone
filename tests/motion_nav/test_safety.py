"""Ground safety results expose failures without changing acceptance."""
from dataclasses import replace
from itertools import product
import unittest

from mc2p.contracts.action_v1 import MovementV1
from mc2p.motion_nav.geometry import QueryStatus
from mc2p.motion_nav.online_motion import project_movement_command
from mc2p.motion_nav.physics_1_21 import step
from mc2p.motion_nav.physics_adapter import PhysicsWorldView
from mc2p.motion_nav.physics_types import JAVA_1_21_RULESET
from mc2p.motion_nav.safety import evaluate_ground_rollout, released_ground_tail, verify_ground_material_window
from mc2p.motion_nav.thin_snow import thin_snow_foundation, thin_snow_ground_view
from mc2p.motion_nav.world_model import Aabb, BlockGeometry, CellKnowledge, ObservationStamp, WorldKnowledge
from tests.motion_nav.test_b07_step_route import frame
from tests.motion_nav.test_navigation_session import _ground_anchor, _known_world


class GroundSafetyTests(unittest.TestCase):
    def setUp(self):
        self.frame = frame(_known_world({(0, 0, 0): BlockGeometry.full_cube("minecraft:stone")}),
                           1, (.5, 1., .5))
        self.state = _ground_anchor(self.frame).physics_state

    def test_completed_tail_carries_all_ticks_and_support(self):
        result = released_ground_tail(self.frame, self.state)
        self.assertTrue(result.completed)
        self.assertIsNone(result.failure)
        self.assertEqual(len(result.trajectory), 9)
        self.assertEqual(result.final_state, result.trajectory[-1])
        self.assertEqual(result.minimum_support, 1.)

    def test_missing_or_mismatched_start_is_distinct(self):
        for state in (None, replace(self.state, on_ground=False),
                      replace(self.state, position=(.6, 1., .5))):
            with self.subTest(state=state):
                result = released_ground_tail(self.frame, state)
                self.assertFalse(result.completed)
                self.assertEqual(result.failure, "invalid_start_state")
                self.assertEqual(result.trajectory, ())

    def test_released_ground_tail_keeps_stationary_mixed_four_and_five_layer_support(self):
        floor_missing = {(0, 0, 0), (0, 0, 1)}
        position = (.5, 1.5, 1.029)
        for known_thin_cover in (True, False):
            with self.subTest(known_thin_cover=known_thin_cover):
                world = WorldKnowledge(self.frame.session)
                observed = ObservationStamp(world.session, 1, 1, "mixed-snow-rest", 1)
                missing = floor_missing if known_thin_cover else floor_missing | {(0, 1, 0)}
                world.confirm_air(observed, tuple((x, y, z) for x in range(-2, 3)
                    for y in range(-2, 5) for z in range(-2, 4) if (x, y, z) not in missing))
                world.observe_blocks(observed, {
                    (0, 1, z): BlockGeometry("minecraft:snow", "boxes", (
                        Aabb(0., 0., 0., 1., height, 1.),
                    )) for z, height in ((0, .375), (1, .5)) if known_thin_cover or z == 1
                })
                current = frame(world, 1, position)
                state = _ground_anchor(current).physics_state
                released = released_ground_tail(current, state)
                if known_thin_cover:
                    self.assertTrue(released.completed, released)
                    self.assertEqual(len(released.trajectory), 9)
                    self.assertEqual(released.final_state.position, position)
                else:
                    self.assertEqual(released.failure, "missing_world")

    def test_item_use_can_prove_a_neutral_release_tail(self):
        result = released_ground_tail(self.frame, replace(self.state, is_using_item=True))
        self.assertTrue(result.completed, result)
        self.assertTrue(result.final_state.is_using_item)

    def test_jump_loses_ground_without_inventing_collision(self):
        result = evaluate_ground_rollout(self.frame, self.state, MovementV1(jump=True),
                                        control_ticks=1, tail_ticks=0, minimum_support=.01)
        self.assertFalse(result.completed)
        self.assertEqual(result.failure, "lost_or_insufficient_support")
        self.assertFalse(result.final_state.on_ground)

    def test_unknown_world_preserves_missing_cells(self):
        current = replace(self.frame, world=WorldKnowledge(self.frame.session).view())
        result = released_ground_tail(current, self.state)
        self.assertFalse(result.completed)
        self.assertEqual(result.failure, "missing_world")
        self.assertTrue(result.missing_cells)

    def test_calculator_unsupported_body_is_distinct(self):
        result = released_ground_tail(self.frame, replace(self.state, climbing=True))
        self.assertFalse(result.completed)
        self.assertEqual(result.failure, "unsupported_physics")
        self.assertTrue(result.details)

    def test_insufficient_support_retains_calculated_state_and_fraction(self):
        result = evaluate_ground_rollout(self.frame, self.state, MovementV1(),
                                        control_ticks=1, tail_ticks=0, minimum_support=1.01)
        self.assertFalse(result.completed)
        self.assertEqual(result.failure, "lost_or_insufficient_support")
        self.assertEqual(result.minimum_support, 1.)
        self.assertTrue(result.final_state.on_ground)

    def test_known_collision_is_distinct_from_unknown_world(self):
        world = _known_world({
            (0, 0, 0): BlockGeometry.full_cube("minecraft:stone"),
            (1, 0, 0): BlockGeometry.full_cube("minecraft:stone"),
            (1, 1, 0): BlockGeometry.full_cube("minecraft:stone"),
        })
        current = frame(world, 1, (.8, 1., .5))
        result = released_ground_tail(current, _ground_anchor(current).physics_state)
        self.assertFalse(result.completed)
        self.assertEqual(result.failure, "collision")
        self.assertEqual(result.missing_cells, ())

    def _snow_window(self, *, x=.5, feet_y=.875, yaw=0., pit=False, unknown_head=False,
                     next_floor="minecraft:stone"):
        world = WorldKnowledge(self.frame.session)
        observed = ObservationStamp(world.session, 1, 1, "snow-safety", 1)
        foundation = (0, 0, 0)
        missing = {foundation}
        if unknown_head:
            missing.add((0, 2, 0))
        world.confirm_air(observed, tuple(
            (bx, y, z) for bx in range(-2, 4) for y in range(-2, 5)
            for z in range(-2, 4) if (bx, y, z) not in missing
        ))
        world.observe_blocks(observed, {
            **{(bx, 0, z): BlockGeometry.full_cube(next_floor if (bx, z) == (1, 0)
                                                  else "minecraft:stone")
               for bx in range(-2, 1 if pit else 4) for z in range(-2, 4)
               if (bx, 0, z) != foundation},
            (0, 1, 0): BlockGeometry.empty("minecraft:snow"),
        })
        facts = world.view()
        support = thin_snow_foundation(facts, foundation)
        self.assertIsNotNone(support)
        state = replace(self.state, position=(x, feet_y, .5), yaw_radians=yaw)
        result = verify_ground_material_window(
            state, MovementV1(forward=1), PhysicsWorldView(facts, JAVA_1_21_RULESET),
            control_ticks=1, profile=None, allows_transition=lambda *_: True,
            allows_bounds=lambda *_: True, thin_snow_foundations=(support,),
        )
        return world, result, foundation

    def test_thin_snow_window_preserves_low_observed_feet_and_real_facts(self):
        world, result, floor = self._snow_window()
        self.assertIs(result.status, QueryStatus.FEASIBLE)
        self.assertEqual(result.trajectory[-1].position[1], .875)
        proof = result.material_proof
        self.assertEqual(tuple(source.floor_cell for source in proof.thin_snow_foundations), (floor,))
        self.assertIs(world.view().cell(floor).knowledge, CellKnowledge.UNKNOWN)
        self.assertTrue(proof.matches(world.view()))

        revealed = ObservationStamp(world.session, 2, 2, "snow-safety", 2)
        world.observe_blocks(revealed, {floor: BlockGeometry("minecraft:snow", "boxes", (
            Aabb(0., 0., 0., 1., .875, 1.),
        ))})
        self.assertTrue(proof.matches(world.view()))
        changed = ObservationStamp(world.session, 3, 3, "snow-safety", 3)
        world.confirm_air(changed, (floor,))
        self.assertFalse(proof.matches(world.view()))

    def test_thin_snow_window_contains_a_grounded_path_height(self):
        _, result, _ = self._snow_window(feet_y=.9375)
        self.assertIs(result.status, QueryStatus.FEASIBLE)
        self.assertTrue(any(state.position[1] == .9375 and state.on_ground
                            for state in result.material_proof.states[0]))

    def test_releases_stopped_body_on_observed_two_layer_snow(self):
        for unknown_head in (False, True):
            with self.subTest(unknown_head=unknown_head):
                world, _, floor = self._snow_window(unknown_head=unknown_head)
                stamp = ObservationStamp(world.session, 2, 2, "snow-safety", 2)
                world.observe_blocks(stamp, {(0, 1, 0): BlockGeometry(
                    "minecraft:snow", "boxes", (Aabb(0., 0., 0., 1., .125, 1.),),
                )})
                current = frame(world, 2, (.5, 1.125, .5))
                state = _ground_anchor(current).physics_state
                result = released_ground_tail(current, state)

                self.assertEqual(result.completed, not unknown_head, result)
                self.assertIs(world.view().cell(floor).knowledge, CellKnowledge.UNKNOWN)
                if result.completed:
                    self.assertEqual(len(result.trajectory), 9)
                    self.assertEqual(result.final_state.position, state.position)

    def test_thin_snow_proof_covers_mixed_floor_heights_when_crossing_a_corner(self):
        world = WorldKnowledge(self.frame.session)
        stamp = ObservationStamp(world.session, 1, 1, "snow-corner", 1)
        floors = tuple((x, 0, z) for x in range(2) for z in range(2))
        world.confirm_air(stamp, tuple((x, y, z) for x in range(-3, 5)
            for y in range(-2, 5) for z in range(-3, 5) if (x, y, z) not in floors))
        world.observe_blocks(stamp, {
            **{(x, 0, z): BlockGeometry.full_cube("minecraft:stone")
               for x in range(-3, 5) for z in range(-3, 5) if (x, 0, z) not in floors},
            **{(x, 1, z): BlockGeometry.empty("minecraft:snow") for x, _, z in floors},
        })
        raw = world.view()
        sources = tuple(thin_snow_foundation(raw, floor) for floor in floors)
        command = MovementV1(forward=1, strafe=1)
        for centre in (.68, .72):
            state = replace(self.state, position=(centre, 1., centre),
                            velocity_blocks_per_tick=(.12, -.0784000015258789, .10))
            result = verify_ground_material_window(
                state, command, PhysicsWorldView(raw, JAVA_1_21_RULESET),
                control_ticks=1, profile=None, allows_transition=lambda *_: True,
                allows_bounds=lambda *_: True, thin_snow_foundations=sources,
            )
            proof = result.material_proof
            self.assertIsNotNone(proof)
            terminal = {replace(candidate, supporting_block_pos=None) for candidate in proof.states[0]}
            projected = project_movement_command(state, command).tick_input
            for mixture in product(range(3), repeat=len(floors)):
                lowered = frozenset(cell for cell, level in zip(floors, mixture) if level == 0)
                midlevel = frozenset(cell for cell, level in zip(floors, mixture) if level == 1)
                actual = PhysicsWorldView(thin_snow_ground_view(raw, sources, lowered=lowered,
                    midlevel=midlevel), JAVA_1_21_RULESET)
                observed = step(state, projected, actual, JAVA_1_21_RULESET).next_state
                self.assertIn(replace(observed, supporting_block_pos=None), terminal, (centre, mixture))

    def test_thin_snow_window_refuses_pits_hazards_and_unseen_body_clearance(self):
        from math import pi

        _, pit, _ = self._snow_window(x=.61, feet_y=1., yaw=-pi / 2, pit=True)
        self.assertIs(pit.status, QueryStatus.BLOCKED)
        self.assertIsNone(pit.material_proof)
        _, hazard, _ = self._snow_window(x=.61, feet_y=1., yaw=-pi / 2,
                                         next_floor="minecraft:magma_block")
        self.assertIn(hazard.status, (QueryStatus.BLOCKED, QueryStatus.UNSUPPORTED))
        self.assertIsNone(hazard.material_proof)
        _, unknown, _ = self._snow_window(unknown_head=True)
        self.assertIs(unknown.status, QueryStatus.NEEDS_INFORMATION)
        self.assertIn((0, 2, 0), unknown.missing_cells)
        self.assertIsNone(unknown.material_proof)


if __name__ == "__main__":
    unittest.main()
