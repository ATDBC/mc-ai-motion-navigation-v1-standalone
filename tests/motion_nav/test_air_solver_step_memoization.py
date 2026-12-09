"""A solver call shares complete physics results, never recovery proofs."""
from dataclasses import fields, replace
import unittest
from unittest.mock import patch

from mc2p.motion_nav import motion_solver as solver
from mc2p.motion_nav.physics_types import (
    CalculationStatus, JAVA_1_21_RULESET, PhysicsEffect, StepResult, TickInput,
)
from mc2p.motion_nav.world_model import WorldSessionId
from tests.motion_nav.test_b10_gap_solver import fixture
from tests.motion_nav.test_d143_long_jump_solver import long_jump_fixture


def _uncached_step_with_reads():
    dependencies = set()

    def calculate(*args):
        result = solver.step(*args)
        dependencies.update(result.dependencies)
        return result

    return calculate, lambda: tuple(sorted(dependencies))


class StepMemoizationTests(unittest.TestCase):
    def test_hit_returns_complete_original_result(self):
        anchor, world, _, _ = fixture()
        command = TickInput(0., 0., False, False, False, 0.)
        result = StepResult(
            CalculationStatus.NEEDS_WORLD, dependencies=((0, 63, 0),),
            missing_cells=((0, 64, 0),), events=('evidence',),
        )
        with patch.object(solver, 'step', return_value=result) as physical:
            cached, read_cells = solver._memoized_step()
            self.assertIs(cached(anchor.physics_state, command, world,
                                 JAVA_1_21_RULESET), result)
            self.assertIs(cached(replace(anchor.physics_state), replace(command),
                                 world, replace(JAVA_1_21_RULESET)), result)
            self.assertEqual(physical.call_count, 1)
            self.assertEqual(read_cells(), result.dependencies)

    def test_every_state_field_participates_in_key(self):
        anchor, world, _, _ = fixture()
        state = anchor.physics_state
        command = TickInput(0., 0., False, False, False, 0.)
        with patch.object(solver, 'step', return_value=object()) as physical:
            cached, _ = solver._memoized_step()
            cached(state, command, world, JAVA_1_21_RULESET)
            for item in fields(state):
                value = getattr(state, item.name)
                if item.name == 'session':
                    changed = WorldSessionId(value.value + '-other')
                elif item.name == 'status_effects':
                    changed = (PhysicsEffect('minecraft:speed', 0, 10),)
                elif item.name == 'supporting_block_pos':
                    changed = (0, 63, 0)
                elif isinstance(value, bool):
                    changed = not value
                elif isinstance(value, str):
                    changed = value + '-other'
                elif isinstance(value, tuple):
                    changed = (value[0] + .125, *value[1:])
                elif item.name == 'food_points':
                    changed = value - 1 if value else 1
                else:
                    changed = value + 1
                before = physical.call_count
                with self.subTest(field=item.name):
                    cached(replace(state, **{item.name: changed}), command,
                           world, JAVA_1_21_RULESET)
                    self.assertEqual(physical.call_count, before + 1)
            effect_state = replace(state, status_effects=(
                PhysicsEffect('minecraft:speed', 0, 10),))
            before = physical.call_count
            cached(replace(effect_state, status_effects=(
                PhysicsEffect('minecraft:speed', 0, 9),)), command,
                world, JAVA_1_21_RULESET)
            self.assertEqual(physical.call_count, before + 1)

    def test_every_input_field_world_and_ruleset_participate_in_key(self):
        anchor, world, _, _ = fixture()
        _, other_world, _, _ = fixture()
        state = anchor.physics_state
        command = TickInput(0., 0., False, False, False, 0.)
        with patch.object(solver, 'step', return_value=object()) as physical:
            cached, _ = solver._memoized_step()
            cached(state, command, world, JAVA_1_21_RULESET)
            for item in fields(command):
                value = getattr(command, item.name)
                changed = not value if isinstance(value, bool) else value + .25
                before = physical.call_count
                with self.subTest(field=item.name):
                    cached(state, replace(command, **{item.name: changed}),
                           world, JAVA_1_21_RULESET)
                    self.assertEqual(physical.call_count, before + 1)
            before = physical.call_count
            cached(state, command, other_world, JAVA_1_21_RULESET)
            cached(state, command, world, replace(
                JAVA_1_21_RULESET, ruleset_id='other-ruleset'))
            self.assertEqual(physical.call_count, before + 2)

    def test_solves_keep_all_fields_and_build_independent_boundary_proofs(self):
        _, anchor, world, request = long_jump_fixture(3)
        physical_step = solver.step
        with patch.object(solver, '_memoized_step', side_effect=_uncached_step_with_reads):
            with patch.object(solver, 'step', wraps=physical_step) as physical:
                expected = solver.solve_air_transition(anchor, world, request)
                original_calls = physical.call_count
        with patch.object(solver, 'step', wraps=physical_step) as physical:
            actual = solver.solve_air_transition(anchor, world, request)
            memoized_calls = physical.call_count
            again = solver.solve_air_transition(anchor, world, request)
            self.assertEqual(physical.call_count, 2 * memoized_calls)
        self.assertEqual(expected.status, solver.SolveStatus.SOLVED)
        self.assertEqual(actual, expected)
        self.assertEqual(again, expected)
        self.assertLess(memoized_calls, original_calls)
        proof = actual.proof
        tails = (*proof.fallback_tails, *(tail for variant in proof.delayed_start_variants
                                        for tail in variant.fallback_tails))
        self.assertEqual(len({id(tail) for tail in tails}), len(tails))

    def test_revalidation_keeps_all_fields_and_cache_is_per_call(self):
        _, anchor, world, request = long_jump_fixture(3)
        proof = solver.solve_air_transition(anchor, world, request).proof
        physical_step = solver.step
        with patch.object(solver, '_memoized_step', side_effect=_uncached_step_with_reads):
            with patch.object(solver, 'step', wraps=physical_step) as physical:
                expected = solver.revalidate_air_transition(
                    proof, anchor, world, request.execution_window)
                original_calls = physical.call_count
        with patch.object(solver, 'step', wraps=physical_step) as physical:
            actual = solver.revalidate_air_transition(
                proof, anchor, world, request.execution_window)
            memoized_calls = physical.call_count
            again = solver.revalidate_air_transition(
                proof, anchor, world, request.execution_window)
            self.assertEqual(physical.call_count, 2 * memoized_calls)
        self.assertEqual(actual, expected)
        self.assertEqual(again, expected)
        self.assertLess(memoized_calls, original_calls)


if __name__ == '__main__':
    unittest.main()
