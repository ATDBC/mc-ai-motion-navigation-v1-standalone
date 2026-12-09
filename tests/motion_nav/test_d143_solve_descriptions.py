from dataclasses import replace
import unittest
from unittest.mock import Mock, patch

from mc2p.motion_nav.actions import registry
from mc2p.motion_nav.motion_solver import maximum_start_ticks
from mc2p.motion_nav.motion_risk import TaskDamageBudget


class SolveDescriptionTests(unittest.TestCase):
    def test_start_window_follows_registered_capability(self):
        specs = tuple(
            replace(spec, maximum_start_ticks=4)
            if spec.solve_kind == 'jump_up' else spec
            for spec in registry.ACTION_REGISTRY.specs
        )
        with patch.object(registry, 'ACTION_REGISTRY', registry.ActionRegistry(specs)):
            self.assertEqual(maximum_start_ticks('jump_up'), 4)
            self.assertEqual(maximum_start_ticks('jump_gap'), 2)

    def test_gap_keeps_its_zero_damage_search_under_a_larger_task_budget(self):
        from tests.motion_nav.test_r27_async_admission import DeferredMotionWorker, gap_owner
        from mc2p.motion_nav.motion_coordination import _planned_air_transition_request
        from mc2p.motion_nav.online_motion import CandidateExecutionWindow

        owner, _, anchor, _, _ = gap_owner(DeferredMotionWorker())
        self.addCleanup(owner.result_inbox.close)
        request, reason = _planned_air_transition_request(
            owner.route, 0, anchor, CandidateExecutionWindow(11, 12),
            TaskDamageBudget('task_allows_small_drop', 2),
            owner.air_transition_policies,
        )
        self.assertEqual(reason, 'ready')
        self.assertEqual(request.damage_budget, TaskDamageBudget())

    def test_gap_preparation_leaves_budget_identity_to_the_original_admitter(self):
        from tests.motion_nav.test_r27_async_admission import DeferredMotionWorker, gap_owner
        from mc2p.motion_nav.motion_coordination import prepare_planned_air_transition
        from tests.motion_nav.test_b10_motion_candidate import solve_planned_gap

        owner, _, anchor, world, _ = gap_owner(DeferredMotionWorker())
        self.addCleanup(owner.result_inbox.close)
        solved = solve_planned_gap(owner.route, 0, anchor, world, 11)
        altered = replace(solved, proof=replace(
            solved.proof, damage_budget=TaskDamageBudget('different_proof_budget', 1),
        ))
        admitter = Mock()
        admitter.bind_verified_motion.side_effect = LookupError('admitter_reached')
        with self.assertRaisesRegex(LookupError, 'admitter_reached'):
            prepare_planned_air_transition(
                owner.route, 0, anchor, world,
                candidate_revision=1, intended_start_tick=11,
                precomputed=altered, admitter=admitter,
            )


if __name__ == '__main__':
    unittest.main()
