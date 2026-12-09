"""Admission failures preserve their typed connection fact across planning."""
from dataclasses import replace
import unittest

from mc2p.motion_nav.planning_coordinator import PlanningUpdateKind
from mc2p.motion_nav.route_admission import AdmissionReason
from tests.motion_nav.test_b07_step_route import frame
from tests.motion_nav import test_planning_coordinator as fixtures


class AdmissionFailureTests(unittest.TestCase):
    def test_connection_rejection_keeps_typed_cause_without_local_retry(self):
        world = fixtures._world()
        request = fixtures._request(world)
        owner = fixtures.PlanningCoordinatorTests().coordinator()
        current = frame(world, 0, (-.5, 1., .5))
        owner.begin(request, current, permit=fixtures._permit(), state_anchor=None,
                    remaining_damage_budget=request.damage_budget)
        current = frame(world, 1, (-.5, 1.5, .5))
        current = replace(current, body=replace(current.body, is_on_ground=False))
        update = owner.advance(current, state_anchor=None, edge_probe=None,
            remaining_damage_budget=request.damage_budget,
            current_scope=owner._request_ledger.current_computation_scope)
        self.assertIs(update.kind, PlanningUpdateKind.FAILED)
        self.assertIs(update.failure.admission_reason, AdmissionReason.CURRENT_BODY_CANNOT_CONNECT)
        self.assertTrue(owner.failure_matches_retired_work(update.failure))
        self.assertEqual(owner.local_attempt_failures, 0)


if __name__ == "__main__":
    unittest.main()
