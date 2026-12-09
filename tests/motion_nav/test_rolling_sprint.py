"""Rolling ground shortcuts retain Sprint and reserve a new Walk brake tail."""
from dataclasses import replace
import math
import unittest

from mc2p.motion_nav.ground_modes import NavigationUrgency
from mc2p.motion_nav.movement_transition import MovementMode
from mc2p.motion_nav.rolling_ground_route import supports_rolling_refinement
from mc2p.motion_nav.flat_sprint import (
    _annotate_sprint_steps, _sprint_geometry_key, annotate_sprint_candidate,
)
from tests.motion_nav import test_d147_sprint_annotation as annotation_tests
from tests.motion_nav.test_rolling_ground_route import observed_run, behavior_rows


class RollingSprintTests(unittest.TestCase):
    def test_mixed_ground_candidate_is_eligible(self):
        fixture = annotation_tests.SprintAnnotationTests()
        fixture.setUpClass()
        candidate = fixture.annotate(NavigationUrgency.DEFAULT, 20)
        modes = {edge.transition.mode for edge in candidate.segments}
        self.assertEqual(modes, {MovementMode.WALK, MovementMode.SPRINT})
        self.assertTrue(supports_rolling_refinement(candidate))

    def test_sprint_requires_both_approved_mode_profiles(self):
        fixture = annotation_tests.SprintAnnotationTests()
        fixture.setUpClass()
        candidate = fixture.annotate(NavigationUrgency.DEFAULT, 20)
        candidate = replace(candidate, ground_mode_profiles=tuple(
            p for p in candidate.ground_mode_profiles if p.mode is MovementMode.SPRINT))
        self.assertFalse(supports_rolling_refinement(candidate))

    def test_split_annotation_matches_planning_and_counts_every_query(self):
        from unittest.mock import patch
        from mc2p.motion_nav import physics_1_21, route_validation
        fixture = annotation_tests.SprintAnnotationTests()
        fixture.setUpClass()
        current = fixture.frame
        state = annotation_tests.handoff_tests.ContinuousSprintHandoffTests.physics(current)
        modes = fixture.profiles.ground_modes
        walk = modes.require(MovementMode.WALK)
        sprint = replace(modes.require(MovementMode.SPRINT), minimum_food_points=10)
        counts = [0, 0]
        original_step, original_query = physics_1_21.step, route_validation.query_surface_walk_edge
        def step(*args, **kwargs):
            counts[0] += 1
            return original_step(*args, **kwargs)
        def query(*args, **kwargs):
            counts[1] += 1
            return original_query(*args, **kwargs)
        dependencies = set()
        kinds = []
        steps = _annotate_sprint_steps(fixture.candidate, current, walk, sprint,
            physics_state=state, dependencies=dependencies)
        with patch.object(physics_1_21, 'step', step), \
                patch.object(route_validation, 'query_surface_walk_edge', query):
            while True:
                before = tuple(counts)
                try:
                    kinds.append(next(steps))
                except StopIteration as done:
                    actual = done.value
                    break
                physics_work = counts[0]-before[0]
                geometry_work = counts[1]-before[1]
                self.assertLessEqual(physics_work, 4)
                self.assertLessEqual(counts[1]-before[1], 1)
                self.assertFalse(physics_work and geometry_work)
        expected = annotate_sprint_candidate(fixture.candidate, fixture.request,
            current, modes, physics_state=state)
        self.assertEqual(actual, expected)
        self.assertIn('braking_sample', kinds)
        self.assertIn('mode_edge', kinds)
        self.assertTrue(dependencies)
        tail = 0.
        for a, b, edge in reversed(tuple(zip(actual.path, actual.path[1:], actual.segments))):
            if edge.transition.mode is MovementMode.SPRINT:
                break
            tail += math.dist(a.position, b.position)
        self.assertGreaterEqual(tail, 1.9)

    def test_reannotation_preserves_source_food_threshold(self):
        fixture = annotation_tests.SprintAnnotationTests()
        fixture.setUpClass()
        walk = fixture.profiles.ground_modes.require(MovementMode.WALK)
        sprint = replace(fixture.profiles.ground_modes.require(MovementMode.SPRINT),
                         minimum_food_points=10)
        current = replace(fixture.frame, body=replace(fixture.frame.body, food_points=9))
        steps = _annotate_sprint_steps(fixture.candidate, current, walk, sprint)
        with self.assertRaises(StopIteration) as done:
            next(steps)
        self.assertIs(done.exception.value, fixture.candidate)

    def test_reused_geometry_matches_full_query_and_changed_position_is_rechecked(self):
        from unittest.mock import patch
        from mc2p.motion_nav import route_validation
        from mc2p.motion_nav.geometry import QueryStatus
        fixture = annotation_tests.SprintAnnotationTests()
        fixture.setUpClass()
        candidate = fixture.candidate
        checked = {}
        for a, b, edge in zip(candidate.path, candidate.path[1:], candidate.segments):
            status, deps = route_validation.query_surface_walk_edge(
                fixture.frame.world, a.surface, b.surface, body_height_blocks=edge.body_height_blocks)
            self.assertIs(status, QueryStatus.FEASIBLE)
            checked[_sprint_geometry_key(a, b, edge)] = deps
        walk = fixture.profiles.ground_modes.require(MovementMode.WALK)
        sprint = replace(fixture.profiles.ground_modes.require(MovementMode.SPRINT), minimum_food_points=10)
        for shifted in (False, True):
            with self.subTest(shifted=shifted):
                actual_candidate = candidate
                if shifted:
                    first = candidate.path[0]
                    position = (first.position[0]+.05, *first.position[1:])
                    actual_candidate = replace(candidate, path=(
                        replace(first, surface=replace(first.surface, position=position)), *candidate.path[1:]))
                steps = _annotate_sprint_steps(actual_candidate, fixture.frame, walk, sprint,
                                              checked_geometry=checked)
                with patch.object(route_validation, 'query_surface_walk_edge',
                                  wraps=route_validation.query_surface_walk_edge) as query:
                    while True:
                        try:
                            next(steps)
                        except StopIteration as done:
                            actual = done.value
                            break
                self.assertEqual(query.call_count, 1 if shifted else 0)
                expected = annotate_sprint_candidate(actual_candidate, fixture.request,
                    fixture.frame, fixture.profiles.ground_modes)
                self.assertEqual(actual, expected)

    def test_changed_dependencies_retire_sprint_reannotation(self):
        from mc2p.motion_nav.runtime_adapter import TEST_ORACLE
        from mc2p.motion_nav.world_model import BlockGeometry
        selected = []
        def change(context, audit):
            control = context.session._supervisor.incumbent_route
            if (selected or control is None or control.refinement is None
                    or control.refinement.units < 30):
                return
            work = control.refinement
            selected.append(work)
            cell = next(p for p in sorted(work.dependencies) if p[1] == 63)
            context.driver.runtime.navigation_observation_adapter.seed_test_oracle_memory(
                TEST_ORACLE, {cell: BlockGeometry.full_cube('minecraft:dirt')}, ())
        result, _ = observed_run(enabled=True, name='open', hook=change,
                                 urgency=NavigationUrgency.DEFAULT)
        self.assertEqual(result.outcome, 'success', result.reason)
        self.assertTrue(selected)
        self.assertEqual(selected[0].reason, 'dependencies_changed')

    def test_sprinting_body_adopts_a_shorter_diagonal(self):
        audit = {}
        baseline, _ = observed_run(enabled=False, name='open',
                                   urgency=NavigationUrgency.DEFAULT)
        result, handoffs = observed_run(enabled=True, name='open', audit=audit,
                                       urgency=NavigationUrgency.DEFAULT)
        self.assertEqual(result.outcome, 'success', result.reason)
        self.assertEqual(result.damage, 0.)
        self.assertFalse(result.violations)
        self.assertTrue(handoffs)
        def distance(rows):
            return sum(math.dist(a['position'], b['position'])
                       for a, b in zip(rows, rows[1:]))
        self.assertLess(distance(result.trace), distance(baseline.trace))
        self.assertLessEqual(result.ticks, baseline.ticks)
        self.assertTrue(any(
            any(edge.transition.mode is MovementMode.SPRINT
                and abs(b.position[0]-a.position[0]) > .01
                and abs(b.position[2]-a.position[2]) > .01
                for a, b, edge in zip(event['after'].route.refinement_source.path,
                                     event['after'].route.refinement_source.path[1:],
                                     event['after'].route.refinement_source.segments))
            for event in handoffs))
        self.assertTrue(any(row['sampled_input']['sprint'] for row in result.trace))
        handoff_tick = handoffs[0]['tick']
        self.assertGreaterEqual(sum(
            row['loop_tick'] >= handoff_tick and row['sampled_input']['sprint']
            and abs(row['position'][0]-before['position'][0]) > .03
            and abs(row['position'][2]-before['position'][2]) > .03
            for before, row in zip(result.trace, result.trace[1:])), 5)


class RollingSprintAcceptanceTests(unittest.TestCase):
    def test_late_candidate_cannot_replace_a_shorter_remaining_route(self):
        self.check_delayed_offer(140, 'no_remaining_saving')

    def test_late_candidate_cannot_turn_back_against_current_motion(self):
        self.check_delayed_offer(100, 'reverse_connection', opposed_velocity=True)

    def check_delayed_offer(self, tick, expected_reason, *, opposed_velocity=False):
        from unittest.mock import patch
        from mc2p.motion_nav.execution_supervisor import ExecutionSupervisor
        from mc2p.motion_nav.rolling_ground_route import RollingGroundRefinement
        can_offer = RollingGroundRefinement.can_offer
        offer = ExecutionSupervisor._offer_rolling_refinement

        def delayed(work, frame, scope):
            return frame.body.movement_tick_id >= tick and can_offer(work, frame, scope)

        def observe_offer(supervisor, frame, ledger, anchor, current_scope):
            if opposed_velocity and frame.body.movement_tick_id == tick:
                # Present an opposing observed velocity for this offer only.
                body = frame.body
                vx, vy, vz = body.velocity_blocks_per_second
                frame = replace(frame, body=replace(body, velocity_blocks_per_second=(-vx, vy, -vz)))
            return offer(supervisor, frame, ledger, anchor, current_scope)

        baseline, _ = observed_run(enabled=False, name='open', urgency=NavigationUrgency.DEFAULT)
        audit = {}
        with patch.object(RollingGroundRefinement, 'can_offer', delayed), patch.object(
                ExecutionSupervisor, '_offer_rolling_refinement', observe_offer):
            result, handoffs = observed_run(enabled=True, name='open', audit=audit,
                                           urgency=NavigationUrgency.DEFAULT)
        self.assertEqual(result.outcome, 'success', result.reason)
        self.assertFalse(handoffs)
        self.assertEqual(audit['works'][0].refinement.reason, expected_reason)
        self.assertEqual(behavior_rows(result), behavior_rows(baseline))

    def test_remaining_length_query_uses_current_position_without_advancing_progress(self):
        from mc2p.motion_nav.action_route import ActionRoute, WalkSegment
        from mc2p.motion_nav.fixed_route import FixedRoute, RoutePoint
        from mc2p.motion_nav.ground_motion import PlanarBodyState
        from tests.motion_nav.test_fixed_route_walk import FlatFixture
        helper = annotation_tests.handoff_tests.ContinuousSprintHandoffTests()
        helper.setUpClass()
        fixture = FlatFixture()
        start = fixture.frame(0, PlanarBodyState(.5, .5, 0., 0., 0.))
        route = ActionRoute('remaining-query', (
            WalkSegment(FixedRoute('remaining-first', (
                RoutePoint(.5, 1., .5), RoutePoint(.5, 1., 3.5))),
                ((0, 1, 0), (0, 1, 3)), (), helper.transition(MovementMode.WALK)),
            WalkSegment(FixedRoute('remaining-second', (
                RoutePoint(.5, 1., 3.5), RoutePoint(3.5, 1., 3.5))),
                ((0, 1, 3), (3, 1, 3)), (), helper.transition(MovementMode.WALK)),
        ))
        executor = helper.executor()
        executor.start(route, start)
        later = fixture.frame(1, PlanarBodyState(.5, 2.5, 0., 0., 0.))
        earlier = fixture.frame(2, PlanarBodyState(.5, 1.5, 0., 0., 0.))
        self.assertAlmostEqual(executor.remaining_ground_length(later), 4.)
        self.assertAlmostEqual(executor.remaining_ground_length(earlier), 5.)


if __name__ == '__main__':
    unittest.main()
