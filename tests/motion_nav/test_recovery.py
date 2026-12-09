"""Recovery queries prove complete programs without controlling a player."""
from dataclasses import replace
import math
import unittest
from unittest.mock import patch

from mc2p.contracts.action_v1 import MovementV1
from mc2p.motion_nav.body_state import BODY_STATE_DECLARATIONS, BodyStateKind
from mc2p.motion_nav.hazards import (
    HazardAccumulator, HazardGrade, HazardHit, HazardPermission, HazardSummary, hazard_severity,
    summarize_hazards,
)
from mc2p.motion_nav.online_motion import project_movement_command
from mc2p.motion_nav.physics_1_21 import step
from mc2p.motion_nav.physics_adapter import PhysicsWorldView
from mc2p.motion_nav.physics_types import JAVA_1_21_RULESET
from mc2p.motion_nav.recovery import choose_recovery, recovery_tick_input
from mc2p.motion_nav.safety import (
    GroundSafetyEvaluation, evaluate_body_release_state, evaluate_recovery_program,
)
from mc2p.motion_nav.world_model import BlockGeometry, ObservationStamp, WorldKnowledge
from tests.motion_nav.test_b07_step_route import frame
from tests.motion_nav.test_navigation_session import _ground_anchor, _known_world


class RecoveryTests(unittest.TestCase):
    def setUp(self):
        self.world = _known_world({(x, 0, z): BlockGeometry.full_cube("minecraft:stone")
                                   for x in range(-8, 9) for z in range(-8, 9)})
        self.frame = frame(self.world, 1, (.5, 1., .5))
        self.state = _ground_anchor(self.frame).physics_state
        self.confirm_upper_air()
        self.frame = replace(self.frame, world=self.world.view())

    def confirm_upper_air(self):
        stamp = ObservationStamp(self.world.session, 2, 2, "test-clock", 2)
        self.world.confirm_air(stamp, tuple((x, y, z) for x in range(-10, 11)
                                           for y in range(7, 20) for z in range(-10, 11)))

    def choose(self, state=None, **kwargs):
        return choose_recovery(state or self.state, self.world.view(),
                               remaining_damage_points=kwargs.pop("budget", 0),
                               current_health_points=20, **kwargs)

    def test_safe_neutral_is_selected_and_releases_standing(self):
        result = self.choose()
        self.assertTrue(result.acceptable)
        self.assertEqual(result.selected.name, "neutral")
        self.assertEqual(result.selected.grade, HazardGrade.SAFE)
        end = result.selected.final_state
        self.assertEqual(end.pose, "standing")
        self.assertFalse(end.sneaking)
        current = replace(self.frame, body=replace(
            self.frame.body, position=end.position, body_box=end.body_box,
            velocity_blocks_per_second=tuple(v*20 for v in end.velocity_blocks_per_tick)))
        self.assertTrue(evaluate_body_release_state(current, end).can_release)
        self.assertEqual(len(result.selected.program)+1, len(result.selected.trajectory))

    def test_safe_neutral_stops_after_one_full_evaluation(self):
        with patch("mc2p.motion_nav.recovery.evaluate_recovery_program",
                   wraps=evaluate_recovery_program) as evaluate:
            result = self.choose()
        self.assertTrue(result.candidates[0].grade_is_final)
        self.assertEqual(len(result.candidates), 1)
        self.assertEqual(result.selected.name, "neutral")
        self.assertEqual(evaluate.call_count, 1)

    def test_tick_input_requeries_even_when_previous_prediction_matches(self):
        state = replace(self.state, velocity_blocks_per_tick=(.12, -.0784, .03))
        with patch('mc2p.motion_nav.recovery.choose_recovery', wraps=choose_recovery) as choose:
            first = recovery_tick_input(state, self.world.view(),
                                        remaining_damage_points=0., current_health_points=20.)
            expected = first[2].selected.trajectory[1]
            movement, _, current = recovery_tick_input(
                expected, self.world.view(), remaining_damage_points=0., current_health_points=20.)
            self.assertEqual(choose.call_count, 2)
            self.assertIsNot(current, first[2])
            self.assertEqual(current.selected.trajectory[0], expected)
            self.assertEqual(movement, current.selected.program[0].movement)

    def test_incremental_hazards_match_every_nonempty_prefix(self):
        base = self.state
        landing1 = replace(base, movement_tick_id=2)
        landing2 = replace(base, movement_tick_id=4)
        scenarios = [
            (self.world.view(), (replace(base, movement_tick_id=1, on_ground=False,
                                         position=(.5, 1.5, .5), fall_distance_blocks=3.5),
                                 landing1, replace(base, movement_tick_id=3, on_ground=False,
                                                   position=(.5, 1.5, .5), fall_distance_blocks=3.5),
                                 landing2), None),
            (self.world.view(), (base, replace(base, movement_tick_id=2, climbing=True),
                                 replace(base, movement_tick_id=3)), None),
            (self.world.view(), (base, replace(base, movement_tick_id=2)), 2),
            (WorldKnowledge(base.session).view(), (base, replace(base, movement_tick_id=2)), None),
        ]
        for material in ("minecraft:lava", "minecraft:water", "minecraft:cactus"):
            world = _known_world({(0, 0, 0): BlockGeometry.full_cube("minecraft:stone"),
                                  (0, 1, 0): BlockGeometry.empty(material, fluid=material != "minecraft:cactus")})
            scenarios.append((world.view(), (base, replace(base, movement_tick_id=2)), None))
        identified = set()
        for world, trajectory, minimum in scenarios:
            accumulator = HazardAccumulator(world, remaining_damage_points=1,
                                            current_health_points=20, world_min_y=minimum)
            previous = -1
            for index, state in enumerate(trajectory):
                accumulator.append(state)
                expected = summarize_hazards(trajectory[:index+1], world,
                                             remaining_damage_points=1,
                                             current_health_points=20, world_min_y=minimum)
                actual = accumulator.finish()
                self.assertEqual(actual, expected)
                self.assertGreaterEqual(hazard_severity(actual.grade), previous)
                previous = hazard_severity(actual.grade)
                identified.update(hit.hazard_name for hit in actual.hits)
        self.assertEqual(identified, {"plain_fall", "lava", "contact_damage", "other_fluid",
                                      "void", "unsupported_physics", "missing_world"})

    def test_pruning_matches_unpruned_same_rule_reference(self):
        cases = [
            (self.state, self.world.view(), 0, None),
            (replace(self.state, velocity_blocks_per_tick=(.4, .36, 0)),
             self.world.view(), 0, None),
            (replace(self.state, position=(.5, 6., .5), on_ground=False,
                     fall_distance_blocks=1.), self.world.view(), 1, None),
            (replace(self.state, position=(.5, 6., .5), on_ground=False,
                     fall_distance_blocks=6.), self.world.view(), 0, None),
            (self.state, self.world.view(), 0, 2),
            (self.state, WorldKnowledge(self.state.session).view(), 0, None),
        ]
        preferred = frozenset({(0, 0, 0)})
        for state, world, budget, minimum in cases:
            with self.subTest(state=state.position, budget=budget, minimum=minimum,
                              unknown=world is not self.world.view()):
                declaration = BODY_STATE_DECLARATIONS[
                    BodyStateKind.GROUND if state.on_ground else BodyStateKind.AIR]
                vx, _, vz = state.velocity_blocks_per_tick
                directions = [c for c in declaration.recovery_candidates if c.group == "air16"]
                directions.sort(key=lambda c: -(vx * math.sin(c.yaw_radians)
                                                 - vz * math.cos(c.yaw_radians)))
                ordered = [c for c in declaration.recovery_candidates if c.name == "neutral"]
                ordered += directions
                ordered += [c for c in declaration.recovery_candidates
                            if c.name != "neutral" and c.group != "air16"]
                reference = []
                for index, candidate in enumerate(ordered):
                    evaluation = evaluate_recovery_program(state, world, candidate)
                    trajectory = evaluation.trajectory
                    failure = evaluation.failure
                    if evaluation.release is not None and evaluation.release.rollout is not None:
                        tail = evaluation.release.rollout
                        trajectory += tail.trajectory[1:]
                        failure = tail.failure or failure
                    hazard_evaluation = GroundSafetyEvaluation(
                        evaluation.completed, failure if failure in {
                            "missing_world", "unsupported_physics", "invalid_start_state"}
                        else None, trajectory, None)
                    hazards = summarize_hazards(
                        hazard_evaluation, world, remaining_damage_points=budget,
                        current_health_points=20, world_min_y=minimum)
                    grade = hazards.grade
                    if not evaluation.completed:
                        grade = max((grade, HazardGrade.UNKNOWN), key=hazard_severity)
                    if grade is not HazardGrade.LETHAL:
                        body = evaluation.final_state.body_box
                        on_preferred = False
                        for position in preferred:
                            fact = world.cell(position)
                            if fact.block is not None and any(
                                    abs(box.max_y-body.min_y) <= .05
                                    and min(box.max_x, body.max_x) > max(box.min_x, body.min_x)
                                    and min(box.max_z, body.max_z) > max(box.min_z, body.min_z)
                                    for box in fact.block.world_boxes(position)):
                                on_preferred = True
                        damage = sum(hit.expected_damage_points for hit in hazards.hits
                                     if hit.expected_damage_points is not None)
                        reference.append(((hazard_severity(grade),
                                           damage if grade is HazardGrade.OVER_BUDGET else 0.,
                                           candidate.name != "neutral",
                                           not on_preferred, index),
                                          candidate.name, evaluation.program, grade))
                        if grade is HazardGrade.SAFE:
                            # Same policy as production: first SAFE ends the query,
                            # including when a later direction could hit a preference.
                            reference = [reference[-1]]
                            break
                actual = choose_recovery(state, world, remaining_damage_points=budget,
                                         current_health_points=20, preferred_supports=preferred,
                                         world_min_y=minimum)
                if reference:
                    expected = min(reference)
                    self.assertEqual((actual.selected.name, actual.selected.program, actual.selected.grade),
                                     expected[1:])
                else:
                    self.assertIsNone(actual.selected)

    def test_release_tail_runs_only_for_potential_winner(self):
        with patch("mc2p.motion_nav.safety.evaluate_body_release_state",
                   wraps=evaluate_body_release_state) as release:
            result = self.choose()
        self.assertEqual(result.selected.name, "neutral")
        self.assertEqual(release.call_count, 1)

    def test_direction_avoids_neutral_over_budget_fall(self):
        blocks = {(x, 0, z): BlockGeometry.full_cube("minecraft:stone")
                  for x in range(-8, 9) for z in range(-8, 9)}
        blocks.update({(x, 5, z): BlockGeometry.full_cube("minecraft:stone")
                       for x in range(-1, 2) for z in range(-1, 2)})
        self.world = _known_world(blocks)
        self.confirm_upper_air()
        state = replace(self.state, position=(1.1, 6., .5),
                        velocity_blocks_per_tick=(.4, .36, 0))
        result = self.choose(state)
        neutral = next(c for c in result.candidates if c.name == "neutral")
        self.assertEqual(neutral.grade, HazardGrade.OVER_BUDGET)
        self.assertTrue(result.acceptable)
        self.assertEqual(result.selected.group, "air16")

    def test_unfinished_unknown_is_not_safe(self):
        unknown = WorldKnowledge(self.state.session).view()
        result = choose_recovery(self.state, unknown, remaining_damage_points=0,
                                 current_health_points=20)
        self.assertFalse(result.acceptable)
        self.assertTrue(result.candidates)
        self.assertTrue(all(c.grade is HazardGrade.UNKNOWN for c in result.candidates))
        self.assertFalse(result.selected.evaluation.completed)

    def test_incomplete_prefix_cannot_outrank_within_budget(self):
        declarations = BODY_STATE_DECLARATIONS[BodyStateKind.AIR].recovery_candidates
        incomplete = evaluate_recovery_program(
            self.state, WorldKnowledge(self.state.session).view(), declarations[0])
        complete = evaluate_recovery_program(self.state, self.world.view(), declarations[1])
        with patch("mc2p.motion_nav.recovery.evaluate_recovery_program",
                   side_effect=[incomplete] + [complete]*26), patch(
                "mc2p.motion_nav.recovery.summarize_hazards",
                side_effect=[HazardSummary((), HazardGrade.SAFE)] +
                            [HazardSummary((), HazardGrade.WITHIN_BUDGET)]*26):
            result = self.choose()
        self.assertEqual(result.candidates[0].grade, HazardGrade.UNKNOWN)
        self.assertEqual(result.selected.grade, HazardGrade.WITHIN_BUDGET)
        self.assertNotEqual(result.selected.name, "neutral")

    def test_incomplete_prefix_cannot_outrank_proven_over_budget(self):
        declarations = BODY_STATE_DECLARATIONS[BodyStateKind.AIR].recovery_candidates
        incomplete = evaluate_recovery_program(
            self.state, WorldKnowledge(self.state.session).view(), declarations[0])
        complete = evaluate_recovery_program(self.state, self.world.view(), declarations[1])
        with patch('mc2p.motion_nav.recovery.evaluate_recovery_program',
                   side_effect=[incomplete] + [complete]*26), patch(
                'mc2p.motion_nav.recovery.summarize_hazards',
                side_effect=[HazardSummary((), HazardGrade.SAFE)] +
                            [HazardSummary((), HazardGrade.OVER_BUDGET)]*26):
            result = self.choose()
        self.assertEqual(result.candidates[0].grade, HazardGrade.UNKNOWN)
        self.assertEqual(result.selected.grade, HazardGrade.OVER_BUDGET)
        self.assertTrue(result.selected.evaluation.completed)
        self.assertNotEqual(result.selected.name, 'neutral')
        self.assertFalse(result.acceptable)

    def mock_candidates(self, grades, *, positions=None, state=None, preferred=frozenset(),
                        expected_damage=None, budget=0):
        """Keep policy tests independent of the rollout's trajectory geometry."""
        base = evaluate_recovery_program(self.state, self.world.view(),
            BODY_STATE_DECLARATIONS[BodyStateKind.GROUND].recovery_candidates[0])
        names = []
        positions = positions or {}
        def evaluate(start, world, candidate, **kwargs):
            names.append(candidate.name)
            end = replace(self.state, position=positions.get(candidate.name, (.5, 1., .5)))
            return replace(base, trajectory=(start, end))
        def summarize(*args, **kwargs):
            grade = grades.get(names[-1], HazardGrade.OVER_BUDGET)
            hits = () if expected_damage is None else (
                HazardHit("plain_fall", 2, (.5, 1., .5), grade,
                          expected_damage.get(names[-1], 5.)),
            )
            return HazardSummary(hits, grade)
        with patch("mc2p.motion_nav.recovery.evaluate_recovery_program", side_effect=evaluate), patch(
                "mc2p.motion_nav.recovery.summarize_hazards", side_effect=summarize):
            result = self.choose(state, preferred_supports=preferred, budget=budget)
        return result, names

    def test_over_budget_selects_the_least_expected_damage(self):
        result, _ = self.mock_candidates({}, expected_damage={"air_0": 1., "air_8": 2.})
        self.assertFalse(result.acceptable)
        self.assertEqual(result.selected.name, "air_0")

    def test_equal_over_budget_damage_favors_neutral(self):
        result, _ = self.mock_candidates(
            {}, expected_damage={"neutral": 1., "air_0": 1.},
            positions={"neutral": (2.5, 1., .5)}, preferred=frozenset({(0, 0, 0)}),
        )
        self.assertEqual(result.selected.name, "neutral")

    def test_within_budget_keeps_neutral_priority_over_lower_damage(self):
        result, _ = self.mock_candidates(
            {"neutral": HazardGrade.WITHIN_BUDGET, "air_0": HazardGrade.WITHIN_BUDGET},
            expected_damage={"neutral": 2., "air_0": 1.}, budget=2.,
        )
        self.assertTrue(result.acceptable)
        self.assertEqual(result.selected.name, "neutral")

    def test_first_safe_in_opposite_velocity_order_even_when_farther(self):
        state = replace(self.state, velocity_blocks_per_tick=(.4, .36, 0))
        result, names = self.mock_candidates(
            {"air_4": HazardGrade.SAFE, "air_0": HazardGrade.SAFE},
            positions={"air_4": (3.5, 1., .5), "air_0": (.6, 1., .5)}, state=state)
        self.assertEqual(result.selected.name, "air_4")
        self.assertEqual(names, ["neutral", "air_4"])

    def test_no_safe_uses_consequence_then_preference_then_heuristic_order(self):
        state = replace(self.state, velocity_blocks_per_tick=(.4, .36, 0))
        grades = {"air_4": HazardGrade.WITHIN_BUDGET,
                  "air_0": HazardGrade.WITHIN_BUDGET, "air_1": HazardGrade.UNKNOWN}
        for preferred, expected in ((frozenset(), "air_4"),
                                     (frozenset({(1, 0, 0)}), "air_0")):
            with self.subTest(preferred=preferred):
                result, names = self.mock_candidates(grades,
                    positions={"air_4": (3.5, 1., .5), "air_0": (1.5, 1., .5)},
                    state=state, preferred=preferred)
                self.assertEqual(result.selected.name, expected)
                self.assertEqual(result.selected.grade, HazardGrade.WITHIN_BUDGET)
                self.assertEqual(len(names), 27)

    def test_zero_velocity_keeps_declaration_direction_order(self):
        result, names = self.mock_candidates(
            {"air_0": HazardGrade.SAFE, "air_1": HazardGrade.SAFE})
        self.assertEqual(result.selected.name, "air_0")
        self.assertEqual(names, ["neutral", "air_0"])

    def test_ground_candidates_follow_all_air_directions(self):
        state = replace(self.state, velocity_blocks_per_tick=(.4, .36, 0))
        _, names = self.mock_candidates({}, state=state)
        declaration = BODY_STATE_DECLARATIONS[BodyStateKind.GROUND].recovery_candidates
        self.assertEqual(names[0], "neutral")
        self.assertEqual(names[1], "air_4")
        self.assertEqual(set(names[1:17]), {f"air_{index}" for index in range(16)})
        self.assertEqual(names[17:], [c.name for c in declaration
                                     if c.name != "neutral" and c.group != "air16"])

    def test_neutral_precedes_preferred_support(self):
        declaration = BODY_STATE_DECLARATIONS[BodyStateKind.GROUND]
        complete = evaluate_recovery_program(self.state, self.world.view(),
                                             declaration.recovery_candidates[0])
        evaluations = [replace(complete, trajectory=(self.state, replace(
            self.state, position=(2.5, 1., .5) if c.name == "neutral" else (.5, 1., .5))))
            for c in declaration.recovery_candidates]
        summaries = [HazardSummary((), HazardGrade.SAFE
                                   if c.name in {"neutral", "air_0"}
                                   else HazardGrade.OVER_BUDGET)
                     for c in declaration.recovery_candidates]
        with patch("mc2p.motion_nav.recovery.evaluate_recovery_program",
                   side_effect=evaluations), patch(
                "mc2p.motion_nav.recovery.summarize_hazards", side_effect=summaries):
            result = self.choose(preferred_supports=frozenset({(0, 0, 0)}))
        self.assertEqual(result.selected.name, "neutral")

    def test_ground_neutral_does_not_share_canonical_neutral_priority(self):
        declaration = BODY_STATE_DECLARATIONS[BodyStateKind.GROUND]
        complete = evaluate_recovery_program(self.state, self.world.view(),
                                             declaration.recovery_candidates[0])
        evaluations = [replace(complete, trajectory=(self.state, replace(
            self.state, position=(2.5, 1., .5) if c.name == "neutral" else (.5, 1., .5))))
            for c in declaration.recovery_candidates]
        summaries = [HazardSummary((), HazardGrade.SAFE
                                   if c.name in {"neutral", "ground_neutral"}
                                   else HazardGrade.OVER_BUDGET)
                     for c in declaration.recovery_candidates]
        with patch("mc2p.motion_nav.recovery.evaluate_recovery_program",
                   side_effect=evaluations), patch(
                "mc2p.motion_nav.recovery.summarize_hazards", side_effect=summaries):
            result = self.choose(preferred_supports=frozenset({(0, 0, 0)}))
        self.assertEqual(result.selected.name, "neutral")

    def test_unknown_permission_changes_acceptance_without_ranking(self):
        unknown = WorldKnowledge(self.state.session).view()
        outcomes = [choose_recovery(self.state, unknown, remaining_damage_points=0,
                                    current_health_points=20, permission=permission)
                    for permission in (HazardPermission(), HazardPermission(allow_unknown=True))]
        self.assertFalse(outcomes[0].acceptable)
        self.assertTrue(outcomes[1].acceptable)
        self.assertEqual(outcomes[0].selected, outcomes[1].selected)

    def test_lethal_never_selected_even_with_permission(self):
        result = self.choose(world_min_y=2, permission=HazardPermission(allow_lethal=True))
        self.assertIsNone(result.selected)
        self.assertFalse(result.acceptable)
        self.assertEqual(result.reason, "no_nonlethal_candidate")
        self.assertTrue(all(c.grade is HazardGrade.LETHAL for c in result.candidates))

    def test_canonical_neutral_is_fully_evaluated_even_when_lethal(self):
        result = self.choose(world_min_y=2)
        neutral = result.candidates[0]
        self.assertEqual(neutral.name, "neutral")
        self.assertFalse(neutral.pruned)
        self.assertTrue(neutral.grade_is_final)
        self.assertTrue(neutral.completed)

    def test_invalid_start_retains_known_lethal_body_contact(self):
        world = _known_world({(0, 0, 0): BlockGeometry.full_cube("minecraft:stone"),
                              (0, 1, 0): BlockGeometry.empty("minecraft:lava", fluid=True)})
        result = choose_recovery(replace(self.state, ruleset_id="invalid-ruleset"),
                                 world.view(), remaining_damage_points=0,
                                 current_health_points=20)
        self.assertIsNone(result.selected)
        self.assertEqual(result.candidates[0].grade, HazardGrade.LETHAL)

    def test_only_over_budget_returns_explicit_unacceptable(self):
        state = replace(self.state, position=(.5, 6., .5), on_ground=False,
                        fall_distance_blocks=6.)
        result = self.choose(state)
        self.assertIsNotNone(result.selected)
        self.assertEqual(result.selected.grade, HazardGrade.OVER_BUDGET)
        self.assertFalse(result.acceptable)

    def test_unsupported_states_have_no_candidates(self):
        for flag in ("swimming", "submerged_in_water", "climbing", "fall_flying", "flying"):
            with self.subTest(flag=flag):
                result = self.choose(replace(self.state, **{flag: True}))
                self.assertEqual(result.candidates, ())
                self.assertIsNone(result.selected)
                self.assertEqual(result.reason, "unsupported_body_state")

    def test_ground_candidate_plays_first_input_before_braking(self):
        candidate = next(c for c in BODY_STATE_DECLARATIONS[BodyStateKind.GROUND].recovery_candidates
                         if c.name == "ground_sneak_1_0")
        result = evaluate_recovery_program(self.state, self.world.view(), candidate)
        self.assertTrue(result.completed)
        self.assertEqual(result.program[0].movement, MovementV1(forward=1, sneak=True))
        self.assertEqual(result.phase_ticks[0], 1)

    def test_standing_requires_a_real_second_neutral_tick(self):
        candidate = BODY_STATE_DECLARATIONS[BodyStateKind.AIR].recovery_candidates[0]
        result = evaluate_recovery_program(
            replace(self.state, velocity_blocks_per_tick=(.1, .36, 0)),
            self.world.view(), candidate)
        self.assertTrue(result.completed)
        self.assertGreater(result.phase_ticks[0], 1)
        self.assertGreaterEqual(result.phase_ticks[2], 2)
        self.assertEqual(result.final_state.pose, "standing")
        self.assertFalse(result.final_state.sneaking)
        current = result.trajectory[0]
        physics_world = PhysicsWorldView(self.world.view(), JAVA_1_21_RULESET)
        for tick in result.program:
            projection = project_movement_command(current, tick.movement,
                                                  movement_yaw_radians=tick.yaw_radians)
            current = step(current, projection.tick_input, physics_world,
                           JAVA_1_21_RULESET).next_state
        self.assertEqual(current, result.final_state)


if __name__ == "__main__":
    unittest.main()
