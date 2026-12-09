"""Known-map drops skip landing acquisition and keep unknown geometry blocked."""
import unittest
from unittest.mock import patch

from mc2p.motion_nav.action_preconditions import ActionPreconditionStatus, check_action_precondition
from mc2p.motion_nav.landing_edge_probe import LandingEdgeProbe
from mc2p.motion_nav.action_route import WalkSegment
from mc2p.motion_nav.navigation_session import NavigationSession
from mc2p.motion_nav.world_model import WorldKnowledge
from tests.motion_nav.test_action_preconditions import _drop_route
from tests.motion_nav import test_b10_motion_candidate as candidate_tests
from tests.motion_nav.test_continuous_descent import SESSION, world_and_anchor
from tests.sim.continuity_courses import all_courses, course_scene
from tests.sim.runner import LatencyMotionWorker, Scenario, run


class DropKnownMapTests(unittest.TestCase):
    def run_course(self, name, **options):
        course = next(course for course in all_courses() if course.name == name)
        probes = []
        initialize = LandingEdgeProbe.__post_init__

        def capture(probe):
            initialize(probe)
            probes.append(probe.landing_cell)

        with patch.object(LandingEdgeProbe, '__post_init__', capture):
            result = run(Scenario(
                name, course_scene(course), course.start, course.goal,
                yaw_degrees=course.yaw_degrees, max_ticks=600,
                damage_points=course.damage_budget, **options,
            ), motion_factory=LatencyMotionWorker)
        return course, result, probes

    def test_default_two_and_four_block_drops_succeed_without_edge_probe(self):
        for name in ('drop-2', 'drop-4-budget'):
            with self.subTest(course=name):
                course, result, probes = self.run_course(name)
                self.assertEqual(result.outcome, 'success', result.reason)
                self.assertEqual(result.violations, [])
                self.assertLessEqual(result.damage, course.damage_budget)
                self.assertEqual(probes, [])

    def test_unknown_landing_and_support_still_require_information(self):
        anchor, world = world_and_anchor(direct_height=6, speed=0.)
        original = world._world
        for missing in ((0, 58, 1), (0, 57, 1)):
            with self.subTest(missing=missing):
                owner = WorldKnowledge(SESSION)
                stamp = original.cell((0, 57, 1)).stamp
                owner.confirm_air(stamp, tuple(
                    (x, y, z) for x in range(-4, 5) for y in range(20, 71)
                    for z in range(-4, 10) if (x, y, z) != missing
                ))
                owner.observe_blocks(stamp, {
                    p: original.cell(p).block for p in ((0, 63, 0), (0, 57, 1)) if p != missing
                })
                frame = candidate_tests.VerifiedMotionRouteIntegrationTests.frame(owner.view(), anchor.physics_state, 10)
                result = check_action_precondition(_drop_route(), 0, frame, task_id='known-map')
                self.assertIs(result.status, ActionPreconditionStatus.NEEDS_INFORMATION)
                self.assertIn(missing, result.missing_cells)

    def test_old_known_support_and_air_need_no_visual_evidence(self):
        anchor, world = world_and_anchor(direct_height=6, speed=0.)
        frame = candidate_tests.VerifiedMotionRouteIntegrationTests.frame(world._world, anchor.physics_state, 100)
        result = check_action_precondition(_drop_route(), 0, frame, task_id='known-map')
        self.assertIs(result.status, ActionPreconditionStatus.READY)

    def test_drop_is_submitted_while_approaching(self):
        submitted = []
        original_submit = LatencyMotionWorker.submit
        current = []
        original_observe = NavigationSession.observe

        def observe(session, frame, *args, **kwargs):
            current[:] = [session, frame]
            return original_observe(session, frame, *args, **kwargs)

        def submit(worker, job):
            session, frame = current
            if getattr(getattr(job, 'request', None), 'kind', None) == 'controlled_drop':
                submitted.append(isinstance(session._executor.route.actions[session._executor.action_index], WalkSegment))
            return original_submit(worker, job)

        with patch.object(NavigationSession, 'observe', observe), patch.object(LatencyMotionWorker, 'submit', submit):
            _, result, _ = self.run_course('drop-4-budget')
        self.assertEqual(result.outcome, 'success', result.reason)
        self.assertTrue(any(submitted), submitted)

    def test_sight_switch_preserves_edge_probe(self):
        _, result, probes = self.run_course('drop-4-budget', require_landing_sight=True)
        self.assertEqual(result.outcome, 'success', result.reason)
        self.assertTrue(probes)


if __name__ == '__main__':
    unittest.main()
