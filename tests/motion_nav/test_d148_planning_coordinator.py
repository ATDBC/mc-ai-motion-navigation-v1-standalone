"""D148: waiting transport receipts and local-goal planner results."""
from dataclasses import replace
import unittest

from mc2p.contracts.common import ContractViolation
from mc2p.motion_nav.known_map_planner import SurfacePlanningStatus
from mc2p.motion_nav.planning_coordinator import PlanningFailure, PlanningUpdateKind
from tests.motion_nav.test_b07_step_route import frame
from tests.motion_nav.test_navigation_session import _InlinePlanner, _goal
from tests.motion_nav import test_planning_coordinator as planning_fixtures
from tests.motion_nav.test_planning_coordinator import _permit, _request, _world
from tests.motion_nav.test_r28_dual_planning import HeldPlanner


class DelayedPlanningLifecycleTests(unittest.TestCase):
    def advance(self, owner, world, tick):
        return owner.advance(
            frame(world, tick, (-.5, 1., .5)),
            current_scope=owner._request_ledger.current_computation_scope,
            state_anchor=None, edge_probe=None,
            remaining_damage_budget=owner.request.damage_budget,
        )

    def test_cancelled_receipts_wait_without_fabricating_an_attempt(self):
        world, planner = _world(), HeldPlanner()
        owner = planning_fixtures.PlanningCoordinatorTests().coordinator(planner)
        request = _request(world)
        for revision in (1, 2, 3):
            if revision > 1:
                owner.cancel_work("goal_revision_replaced")
            request = replace(
                request, sequence=revision, goal_revision=revision,
                request_id=f"d148-capacity-{revision}",
                work_identity=(None if revision < 3 else planner.requests[-1].work_identity),
            )
            owner.begin(
                request, frame(world, revision, (-.5, 1., .5)),
                permit=replace(_permit(), permit_id=f"d148-permit-{revision}",
                               goal_revision=revision),
                state_anchor=None, remaining_damage_budget=request.damage_budget,
            )
            update = self.advance(owner, world, revision)
        self.assertIs(update.kind, PlanningUpdateKind.RUNNING)
        self.assertEqual(update.reason, "planning_capacity_wait")
        self.assertIsNone(update.attempt_id)
        self.assertIsNone(owner.request.work_identity)
        with self.assertRaisesRegex(ContractViolation, "planning update attempt"):
            replace(update, reason="planning_submitted")
        self.assertEqual([item.goal_revision for item in planner.requests], [1, 2])
        self.assertEqual(len(owner.async_diagnostics.pending_planning_receipts), 2)
        planner.deliveries = list(planner.results)
        self.advance(owner, world, 4)
        self.assertEqual([item.goal_revision for item in planner.requests], [1, 2, 3])
        planner.deliveries = [planner.results[-1]]
        ready = self.advance(owner, world, 5)
        self.assertIs(ready.kind, PlanningUpdateKind.ROUTE_READY)
        self.assertEqual(ready.goal_revision, 3)
        self.assertEqual(ready.attempt_id, planner.requests[-1].work_identity.key)
        self.assertFalse(owner.has_owned_work)
        failure = PlanningFailure(
            "no_route", ready.world_session_id, ready.attempt_id,
            ready.request_id, ready.goal_revision,
        )
        failed = replace(ready, kind=PlanningUpdateKind.FAILED,
                         route=None, failure=failure)
        for result in (ready, failed):
            with self.subTest(kind=result.kind):
                with self.assertRaisesRegex(ContractViolation, "planning update attempt"):
                    replace(result, attempt_id=None)

    def test_advance_without_a_registered_request_still_raises(self):
        world = _world()
        owner = planning_fixtures.PlanningCoordinatorTests().coordinator()
        scope = owner._request_ledger.bind_computation_scope(owner.task_id, world.session.value)
        with self.assertRaisesRegex(ContractViolation, "no active attempt"):
            owner.advance(
                frame(world, 0, (-.5, 1., .5)),
                current_scope=scope,
                state_anchor=None, edge_probe=None,
                remaining_damage_budget=_request(world).damage_budget,
            )

    def test_no_graph_result_requests_local_processing_not_completion(self):
        world = _world()
        request = _request(world)
        request = replace(request, goal=request.start, goal_state=_goal((-.4, 1., .5)))
        owner = planning_fixtures.PlanningCoordinatorTests().coordinator(_InlinePlanner())
        owner.begin(
            request, frame(world, 0, (-.5, 1., .5)), permit=_permit(),
            state_anchor=None, remaining_damage_budget=request.damage_budget,
        )
        for tick in range(10):
            update = self.advance(owner, world, tick)
            if update.candidate is not None and not owner.has_owned_work:
                break
        self.assertIs(update.kind, PlanningUpdateKind.SAME_SUPPORT_GOAL)
        self.assertEqual(update.reason, "same_support_local_goal")
        self.assertIs(update.candidate.status, SurfacePlanningStatus.NO_GRAPH_SEARCH_NEEDED)
        self.assertEqual(update.request_id, request.request_id)
        self.assertEqual(update.goal_revision, request.goal_revision)
        self.assertEqual(update.candidate.request_id, request.request_id)
        self.assertIsNone(update.route)
        self.assertIsNone(update.failure)
        self.assertIsNotNone(update.attempt_id)
        self.assertFalse(owner.has_owned_work)
        with self.assertRaisesRegex(ContractViolation, "planning update attempt"):
            replace(update, attempt_id=None)
        cached = self.advance(owner, world, tick + 1)
        self.assertIs(cached, update)
        self.assertEqual(cached.attempt_id, update.attempt_id)
        self.assertIs(cached.candidate, update.candidate)
        self.assertFalse(owner.has_owned_work)

    def test_old_local_result_cannot_replace_a_revised_graph_goal(self):
        world, planner = _world(), HeldPlanner()
        original = _request(world)
        request = replace(original, goal=original.start,
                          goal_state=_goal((-.4, 1., .5)))
        owner = planning_fixtures.PlanningCoordinatorTests().coordinator(planner)
        owner.begin(request, frame(world, 0, (-.5, 1., .5)), permit=_permit(),
                    state_anchor=None, remaining_damage_budget=request.damage_budget)
        self.advance(owner, world, 0)
        owner.revise_request(replace(
            original, sequence=2, request_id="d148-revised-graph", goal_revision=2,
            goal_state=_goal((1.5, 1., .5)), work_identity=None,
        ))
        planner.deliveries = [planner.results[0]]
        for tick in range(1, 5):
            update = self.advance(owner, world, tick)
            self.assertIs(update.kind, PlanningUpdateKind.RUNNING)
            if len(planner.requests) == 2:
                break
        self.assertEqual([item.goal_revision for item in planner.requests], [1, 2])
        planner.deliveries = [planner.results[1]]
        ready = self.advance(owner, world, 5)
        self.assertIs(ready.kind, PlanningUpdateKind.ROUTE_READY)
        self.assertEqual(ready.request_id, "d148-revised-graph")


if __name__ == "__main__":
    unittest.main()
