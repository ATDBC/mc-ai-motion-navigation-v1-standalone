"""Consequence grades are offline observations, never control authorization."""
from dataclasses import replace
from itertools import product
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from mc2p.motion_nav import hazards
from mc2p.motion_nav.block_motion_traits import BlockMotionCatalog
from mc2p.motion_nav.hazards import (
    HazardAccumulator, HazardGrade, HazardPermission, hazard_severity, identify_void,
    is_hazard_acceptable, summarize_hazards,
)
from mc2p.motion_nav.safety import (
    GroundSafetyEvaluation, RecoveryPhysicsContext, released_ground_tail,
)
from mc2p.contracts.action_v1 import MovementV1
from mc2p.motion_nav.online_motion import project_movement_command
from mc2p.motion_nav.physics_1_21 import step as physics_step
from mc2p.motion_nav.physics_adapter import PhysicsWorldView
from mc2p.motion_nav.physics_types import JAVA_1_21_RULESET
from mc2p.motion_nav.world_model import BlockGeometry, ObservationStamp, WorldKnowledge
from tests.motion_nav.test_b07_step_route import frame
from tests.motion_nav.test_navigation_session import _ground_anchor, _known_world


ROOT = Path(__file__).resolve().parents[2]
FACTS = ROOT / "config/motion-navigation/block-motion-facts-1_21.json"
REGISTRY = ROOT / "config/motion-navigation/vanilla-block-registry-1_21.json"


class HazardTests(unittest.TestCase):
    def setUp(self):
        self.world = _known_world({(0, 0, 0): BlockGeometry.full_cube("minecraft:stone")})
        self.frame = frame(self.world, 1, (.5, 1., .5))
        self.state = _ground_anchor(self.frame).physics_state
        self.catalog = BlockMotionCatalog.load(FACTS, REGISTRY)

    def assess(self, trajectory=None, world=None, **kwargs):
        return summarize_hazards(
            (self.state,) if trajectory is None else trajectory,
            (world or self.world).view(),
            remaining_damage_points=kwargs.pop("remaining_damage_points", 0.),
            current_health_points=kwargs.pop("current_health_points", 20.),
            catalog=kwargs.pop("catalog", self.catalog), **kwargs)

    def hits(self, result, name):
        return [hit for hit in result.hits if hit.hazard_name == name]

    def landing(self, distance):
        airborne = replace(self.state, movement_tick_id=7, on_ground=False,
                           position=(.5, 1.5, .5), fall_distance_blocks=distance-.5)
        return airborne, replace(self.state, movement_tick_id=8)

    def block_world(self, material, *, position=(0, 1, 0), fluid=False):
        return _known_world({(0, 0, 0): BlockGeometry.full_cube("minecraft:stone"),
                             position: BlockGeometry.empty(material, fluid=fluid)})

    def test_acceptance_all_forty_combinations(self):
        self.assertEqual(HazardPermission(), HazardPermission(False, False, False))
        for flags in product((False, True), repeat=3):
            permission = HazardPermission(*flags)
            expected = {HazardGrade.UNKNOWN: flags[0],
                        HazardGrade.OVER_BUDGET: flags[1], HazardGrade.LETHAL: flags[2],
                        HazardGrade.SAFE: True, HazardGrade.WITHIN_BUDGET: True}
            for grade in HazardGrade:
                with self.subTest(grade=grade, flags=flags):
                    self.assertEqual(is_hazard_acceptable(grade, permission), expected[grade])

    def test_proven_survivable_consequences_precede_unknown(self):
        self.assertEqual(tuple(sorted(HazardGrade, key=hazard_severity)), (
            HazardGrade.SAFE, HazardGrade.WITHIN_BUDGET, HazardGrade.OVER_BUDGET,
            HazardGrade.UNKNOWN, HazardGrade.LETHAL,
        ))

    def test_mixed_prefix_keeps_the_most_severe_hit_and_never_improves(self):
        world = _known_world({
            (x, 0, 0): BlockGeometry.full_cube('minecraft:stone') for x in range(3)
        } | {
            (0, 1, 0): BlockGeometry.empty('minecraft:fire'),
            (1, 1, 0): BlockGeometry.empty('minecraft:water', fluid=True),
            (2, 1, 0): BlockGeometry.empty('minecraft:lava', fluid=True),
        })
        positions = (.5, 1.5, .5, 2.5, 1.5)
        expected = (HazardGrade.OVER_BUDGET, HazardGrade.UNKNOWN, HazardGrade.UNKNOWN,
                    HazardGrade.LETHAL, HazardGrade.LETHAL)
        accumulator = HazardAccumulator(world.view(), remaining_damage_points=0.,
                                        current_health_points=20., catalog=self.catalog)
        trajectory = ()
        previous = hazard_severity(HazardGrade.SAFE)
        for index, (x, grade) in enumerate(zip(positions, expected), start=1):
            state = replace(self.state, movement_tick_id=index, position=(x, 1., .5))
            trajectory += (state,)
            accumulator.append(state)
            actual = accumulator.finish()
            self.assertEqual(actual.grade, grade)
            self.assertEqual(actual, self.assess(trajectory, world=world))
            self.assertGreaterEqual(hazard_severity(actual.grade), previous)
            previous = hazard_severity(actual.grade)

    def test_plain_landing_grade_boundaries_and_last_descent(self):
        for distance, budget, health, grade in (
            (3., 0., 20., HazardGrade.SAFE),
            (3.1, 1., 20., HazardGrade.WITHIN_BUDGET),
            (4., 0., 20., HazardGrade.OVER_BUDGET),
            (5., 0., 2., HazardGrade.LETHAL),
            (5., 100., 2., HazardGrade.LETHAL),
        ):
            with self.subTest(distance=distance, budget=budget, health=health):
                result = self.assess(self.landing(distance), remaining_damage_points=budget,
                                     current_health_points=health)
                hit, = self.hits(result, "plain_fall")
                self.assertEqual(hit.grade, grade)
                self.assertEqual(hit.tick, 8)
                self.assertEqual(hit.position, (.5, 1., .5))
                self.assertEqual(result.grade, grade)
        self.assertFalse(self.hits(self.assess(), "plain_fall"))
        self.assertFalse(self.hits(self.assess(self.landing(4.)[:1]), "plain_fall"))

    def test_multiple_landings_consume_remaining_budget_and_health(self):
        first = self.landing(4.)
        second = tuple(replace(state, movement_tick_id=state.movement_tick_id+2)
                       for state in self.landing(4.))
        result = self.assess(first+second, remaining_damage_points=1., current_health_points=2.)
        self.assertEqual([hit.grade for hit in self.hits(result, "plain_fall")],
                         [HazardGrade.WITHIN_BUDGET, HazardGrade.LETHAL])
        result = self.assess(first+second, remaining_damage_points=1., current_health_points=20.)
        self.assertEqual([hit.grade for hit in self.hits(result, "plain_fall")],
                         [HazardGrade.WITHIN_BUDGET, HazardGrade.OVER_BUDGET])

    def test_recovery_candidates_share_body_scans_and_grade_landings_independently(self):
        world = self.world.view()
        recovery_world = RecoveryPhysicsContext(world)
        with patch.object(hazards, "_facts_in_cells", wraps=hazards._facts_in_cells) as scan:
            for distance, damage, grade in (
                (5., 2., HazardGrade.OVER_BUDGET),
                (4., 1., HazardGrade.WITHIN_BUDGET),
            ):
                with self.subTest(distance=distance):
                    accumulator = HazardAccumulator(
                        world, remaining_damage_points=1., current_health_points=20.,
                        catalog=self.catalog, recovery_world=recovery_world,
                    )
                    for state in self.landing(distance):
                        accumulator.append(state)
                    result = accumulator.finish()
                    hit, = self.hits(result, "plain_fall")
                    self.assertEqual(hit.expected_damage_points, damage)
                    self.assertEqual(hit.grade, grade)
                    self.assertEqual(result.grade, grade)
            self.assertEqual(scan.call_count, 2)  # One airborne box and one landing box.

    def test_recovery_context_for_another_world_view_does_not_share_body_scans(self):
        world = self.world.view()
        recovery_world = RecoveryPhysicsContext(world)
        other_view = self.world.view()
        self.assertEqual(other_view, world)
        self.assertIsNot(other_view, world)
        matching = HazardAccumulator(
            world, remaining_damage_points=0., current_health_points=20.,
            catalog=self.catalog, recovery_world=recovery_world,
        )
        matching.append(self.state)

        with patch.object(hazards, "_facts_in_cells", wraps=hazards._facts_in_cells) as scan:
            mismatched = HazardAccumulator(
                other_view, remaining_damage_points=0., current_health_points=20.,
                catalog=self.catalog, recovery_world=recovery_world,
            )
            mismatched.append(self.state)
            scan.assert_called_once()
            self.assertEqual(mismatched.finish().grade, HazardGrade.SAFE)

    def test_real_physics_landing_includes_final_clipped_descent(self):
        state = replace(self.state, movement_tick_id=10, on_ground=False,
                        position=(.5, 1.1, .5), velocity_blocks_per_tick=(0., -.2, 0.),
                        fall_distance_blocks=3.)
        projected = project_movement_command(state, MovementV1())
        calculated = physics_step(state, projected.tick_input,
                                  PhysicsWorldView(self.world.view(), JAVA_1_21_RULESET),
                                  JAVA_1_21_RULESET)
        landed = calculated.next_state
        self.assertIsNotNone(landed)
        self.assertTrue(landed.on_ground)
        self.assertEqual(landed.fall_distance_blocks, 0.)
        result = self.assess((state, landed), remaining_damage_points=1.)
        hit, = self.hits(result, "plain_fall")
        self.assertEqual(hit.expected_damage_points, 1.)
        self.assertEqual(hit.grade, HazardGrade.WITHIN_BUDGET)

    def test_lava_hits_empty_shape_and_excludes_contact_hazard(self):
        result = self.assess(world=self.block_world("minecraft:lava", fluid=True))
        hit, = self.hits(result, "lava")
        self.assertEqual(hit.grade, HazardGrade.LETHAL)
        self.assertEqual(hit.tick, self.state.movement_tick_id)
        self.assertFalse(self.hits(result, "contact_damage"))
        self.assertFalse(self.hits(self.assess(), "lava"))

    def test_body_cell_contact_uses_every_catalog_hazard_except_lava(self):
        blocks = json.loads(FACTS.read_text(encoding="utf-8"))["blocks"]
        for material, fact in blocks.items():
            if material == "minecraft:lava" or "hazard" not in fact.get("motion_effects", ()):
                continue
            with self.subTest(material=material):
                result = self.assess(world=self.block_world(material))
                hit, = self.hits(result, "contact_damage")
                self.assertEqual(hit.grade, HazardGrade.OVER_BUDGET)
        self.assertFalse(self.hits(self.assess(), "contact_damage"))

    def test_magma_support_is_contact_but_adjacent_block_is_not(self):
        world = _known_world({(0, 0, 0): BlockGeometry.full_cube("minecraft:magma_block")})
        self.assertEqual(self.assess(world=world).grade, HazardGrade.OVER_BUDGET)
        world = self.block_world("minecraft:magma_block", position=(1, 1, 0))
        self.assertFalse(self.hits(self.assess(world=world), "contact_damage"))
        airborne = replace(self.state, position=(.5, 1.1, .5), on_ground=False)
        self.assertFalse(self.hits(self.assess((airborne,), world=_known_world({
            (0, 0, 0): BlockGeometry.full_cube("minecraft:magma_block")})), "contact_damage"))

    def test_cell_face_touch_is_not_volume_overlap(self):
        state = replace(self.state, position=(.7, 1., .5))
        world = self.block_world("minecraft:lava", position=(1, 1, 0), fluid=True)
        self.assertFalse(self.hits(self.assess((state,), world=world), "lava"))
        state = replace(state, position=(.70001, 1., .5))
        self.assertTrue(self.hits(self.assess((state,), world=world), "lava"))

    def test_known_magma_support_survives_adjacent_unsupported_support(self):
        state = replace(self.state, position=(.9, 1., .5))
        for adjacent in (BlockGeometry.empty("minecraft:water", fluid=True),
                         BlockGeometry.unsupported("minecraft:bedrock")):
            with self.subTest(adjacent=adjacent):
                world = _known_world({
                    (0, 0, 0): BlockGeometry.full_cube("minecraft:magma_block"),
                    (1, 0, 0): adjacent,
                })
                result = self.assess((state,), world=world)
                hit, = self.hits(result, "contact_damage")
                self.assertEqual(hit.grade, HazardGrade.OVER_BUDGET)
                self.assertEqual(result.grade, HazardGrade.OVER_BUDGET)
                # Merely sharing a vertical face or hovering above the top
                # does not establish a known magma support contact.
                touching_edge = replace(state, position=(1.3, 1., .5))
                hovering = replace(state, position=(.9, 1.1, .5))
                for noncontact in (touching_edge, hovering):
                    self.assertFalse(self.hits(self.assess((noncontact,), world=world),
                                               "contact_damage"))

    def test_water_is_unknown_and_dry_body_has_no_water_hit(self):
        result = self.assess(world=self.block_world("minecraft:water", fluid=True))
        self.assertEqual(self.hits(result, "other_fluid")[0].grade, HazardGrade.UNKNOWN)
        self.assertFalse(self.hits(self.assess(), "other_fluid"))

    def test_void_requires_explicit_floor_and_strictly_lower_feet(self):
        result = self.assess(world_min_y=2)
        self.assertEqual(self.hits(result, "void")[0].grade, HazardGrade.LETHAL)
        self.assertFalse(self.hits(self.assess(world_min_y=1), "void"))
        self.assertFalse(self.hits(self.assess(world_min_y=None), "void"))
        self.assertEqual(identify_void((self.state,)), ())
        self.assertEqual(identify_void((self.state,), world_min_y=1), ())
        event, = identify_void((self.state,), world_min_y=2)
        self.assertEqual(event.tick, self.state.movement_tick_id)
        self.assertEqual(event.position, self.state.position)

    def test_no_floor_and_unknown_below_body_is_unknown_not_safe(self):
        world = WorldKnowledge(self.state.session)
        stamp = ObservationStamp(self.state.session, 1, 1, "test-clock", 1)
        world.confirm_air(stamp, ((0, 1, 0), (0, 2, 0)))
        result = self.assess(world=world, world_min_y=None)
        self.assertEqual(result.grade, HazardGrade.UNKNOWN)
        self.assertTrue(self.hits(result, "missing_world"))
        self.assertFalse(self.hits(result, "void"))

    def test_unsupported_evaluation_and_body_state_are_unknown(self):
        result = self.assess(GroundSafetyEvaluation(False, "unsupported_physics", (self.state,), None))
        self.assertEqual(self.hits(result, "unsupported_physics")[0].grade, HazardGrade.UNKNOWN)
        self.assertFalse(self.hits(self.assess(), "unsupported_physics"))
        result = self.assess((replace(self.state, climbing=True),))
        self.assertTrue(self.hits(result, "unsupported_physics"))

    def test_missing_world_failure_and_unknown_body_cell_are_unknown(self):
        evaluation = GroundSafetyEvaluation(False, "missing_world", (self.state,), None,
                                            ((9, 1, 0),))
        result = self.assess(evaluation)
        self.assertEqual(self.hits(result, "missing_world")[0].grade, HazardGrade.UNKNOWN)
        result = self.assess(world=WorldKnowledge(self.state.session))
        self.assertEqual(result.grade, HazardGrade.UNKNOWN)
        self.assertFalse(self.hits(self.assess(), "missing_world"))

    def test_completed_2b_evaluation_is_safe(self):
        result = self.assess(released_ground_tail(self.frame, self.state))
        self.assertEqual(result.grade, HazardGrade.SAFE)

    def test_absent_trajectory_is_unknown_without_fabricated_hits(self):
        for failure in (None, "invalid_start_state"):
            with self.subTest(failure=failure):
                result = self.assess(GroundSafetyEvaluation(failure is None, failure, (), None))
                self.assertEqual(result.grade, HazardGrade.UNKNOWN)
                self.assertEqual(result.hits, ())
        self.assertEqual(self.assess(()).grade, HazardGrade.UNKNOWN)

    def test_known_failure_without_trajectory_keeps_unlocated_hazard_hit(self):
        for failure in ("missing_world", "unsupported_physics"):
            with self.subTest(failure=failure):
                result = self.assess(GroundSafetyEvaluation(False, failure, (), None))
                self.assertEqual(result.grade, HazardGrade.UNKNOWN)
                hit, = result.hits
                self.assertEqual(hit.hazard_name, failure)
                self.assertEqual(hit.grade, HazardGrade.UNKNOWN)
                self.assertIsNone(hit.tick)
                self.assertIsNone(hit.position)

    def test_invalid_start_caps_safe_conclusion_but_preserves_lethal_hit(self):
        evaluation = GroundSafetyEvaluation(False, "invalid_start_state", (self.state,), None)
        result = self.assess(evaluation)
        self.assertEqual(result.grade, HazardGrade.UNKNOWN)
        self.assertEqual(result.hits, ())
        result = self.assess(evaluation, world_min_y=2)
        self.assertEqual(result.grade, HazardGrade.LETHAL)
        self.assertTrue(self.hits(result, "void"))

    def test_summary_severity_all_subsets(self):
        # One real detector for each grade: fall, contact, missing, within, safe.
        # Changing failure only adds UNKNOWN; spatial cases add lethal/contact.
        for fall_grade, distance, budget in (
            (HazardGrade.SAFE, 3., 0.), (HazardGrade.WITHIN_BUDGET, 4., 1.),
            (HazardGrade.OVER_BUDGET, 4., 0.), (HazardGrade.LETHAL, 24., 100.),
        ):
            for missing, contact, lethal in product((False, True), repeat=3):
                grades = [fall_grade]
                world = self.block_world("minecraft:fire") if contact else self.world
                if contact:
                    grades.append(HazardGrade.OVER_BUDGET)
                if lethal:
                    grades.append(HazardGrade.LETHAL)
                trajectory = self.landing(distance)
                evaluation = GroundSafetyEvaluation(not missing, "missing_world" if missing else None,
                                                     trajectory, None)
                if missing:
                    grades.append(HazardGrade.UNKNOWN)
                result = self.assess(evaluation, world=world, remaining_damage_points=budget,
                                     world_min_y=2 if lethal else None)
                with self.subTest(grades=grades):
                    self.assertEqual(result.grade, max(grades, key=hazard_severity))

    def test_catalog_file_edits_change_contact_detection(self):
        document = json.loads(FACTS.read_text(encoding="utf-8"))
        # Remove one overlap hazard and magma's support hazard, then add a
        # registered nonordinary material, without changing production config.
        blocks = document["blocks"]
        for material in ("minecraft:fire", "minecraft:magma_block"):
            blocks[material]["motion_effects"].remove("hazard")
        blocks["minecraft:wither_rose"]["motion_effects"] = ["hazard"]
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "facts.json"
            path.write_text(json.dumps(document), encoding="utf-8", newline="\n")
            modified = BlockMotionCatalog.load(path, REGISTRY)
        fire_world = self.block_world("minecraft:fire")
        self.assertTrue(self.hits(self.assess(world=fire_world), "contact_damage"))
        self.assertFalse(self.hits(self.assess(world=fire_world, catalog=modified), "contact_damage"))
        magma_world = _known_world({(0, 0, 0): BlockGeometry.full_cube("minecraft:magma_block")})
        self.assertFalse(self.hits(self.assess(world=magma_world, catalog=modified), "contact_damage"))
        added_world = self.block_world("minecraft:wither_rose")
        self.assertFalse(self.hits(self.assess(world=added_world), "contact_damage"))
        self.assertTrue(self.hits(self.assess(world=added_world, catalog=modified), "contact_damage"))

    def test_default_catalog_loads_existing_files(self):
        result = self.assess(world=self.block_world("minecraft:fire"), catalog=None)
        self.assertEqual(result.grade, HazardGrade.OVER_BUDGET)


if __name__ == "__main__":
    unittest.main()
