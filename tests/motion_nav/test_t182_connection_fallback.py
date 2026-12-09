"""T182: rejected task-update routes may connect to another ground-prefix node."""
from dataclasses import replace
from types import SimpleNamespace
import time
import unittest
from unittest.mock import PropertyMock, patch

from mc2p.motion_nav import route_docking
from mc2p.motion_nav.geometry import QueryStatus
from mc2p.motion_nav.action_route_executor import ActionRouteExecutor
from mc2p.motion_nav.movement_transition import MovementMode
from mc2p.motion_nav.navigation_handoff import NavigationStopRequest
from mc2p.motion_nav.body_control import StopCause
from mc2p.motion_nav.navigation_session import NavigationSession
from mc2p.motion_nav.planning_coordinator import PlanningAttemptPermitKind, PlanningUpdateKind
from mc2p.motion_nav.retry_ledger import RecoveryIdentity, RetryCause
from mc2p.motion_nav.route_admission import AdmissionStatus, RouteAdmitter
from mc2p.motion_nav.step_transition import StepEdge
from mc2p.motion_nav.support_surfaces import HorizontalRegion, SurfaceNodeId
from tests.motion_nav import test_planning_coordinator as planning
from tests.motion_nav import test_d147_continuous_handoff as inertia_fixture
from tests.motion_nav import test_t151b_sprint_forward_entry as fixture
from tests.motion_nav.test_b07_step_route import frame
from tests.motion_nav import test_navigation_session as session_fixture
from tests.motion_nav.test_navigation_session import _InlinePlanner, _goal, _source
from tests.motion_nav.test_route_cost_recipe_worker import RecipeDeferredPlanner, TestRecipe
from tests.motion_nav.test_route_costs import costs


class ConnectionFallbackTests(unittest.TestCase):
    setUpClass = classmethod(fixture.SprintForwardEntryTests.setUpClass.__func__)
    observation = fixture.SprintForwardEntryTests.observation

    def dock(self, candidate, observed, **changes):
        options = dict(starts_at_first_action=False, relaxed_admission=False,
                       connection_fallback_allowed=True)
        options.update(changes)
        return route_docking.dock_route_entry(candidate, observed, **options)

    def test_existing_forward_and_connected_results_are_unchanged(self):
        for position, kind in (((4.2, 1., 1.5), route_docking.RouteEntryKind.FORWARD),
                               ((1.5, 1., 1.5), route_docking.RouteEntryKind.CONNECTED)):
            with self.subTest(kind=kind):
                observed = self.observation(position, sprint=False)
                before = self.dock(self.candidate, observed, connection_fallback_allowed=False)
                self.assertIs(before.kind, kind)
                with patch.object(route_docking, 'select_connection_fallback_entry',
                                  side_effect=AssertionError('existing entry must keep priority')):
                    self.assertEqual(self.dock(self.candidate, observed), before)

    def test_existing_relaxed_pending_result_is_unchanged(self):
        observed = self.observation((.5, 1., 1.5), sprint=False)
        before = self.dock(self.candidate, observed, relaxed_admission=True,
                           connection_fallback_allowed=False)
        self.assertIs(before.kind, route_docking.RouteEntryKind.RELAXED_PENDING)
        with patch.object(route_docking, 'select_connection_fallback_entry',
                          side_effect=AssertionError('relaxed entry must keep priority')):
            self.assertEqual(self.dock(self.candidate, observed, relaxed_admission=True), before)

    def test_default_permission_keeps_rejection(self):
        observed = self.observation((.5, 1., 1.5), sprint=False)
        entry = route_docking.dock_route_entry(self.candidate, observed,
            starts_at_first_action=False, relaxed_admission=False)
        self.assertIs(entry.kind, route_docking.RouteEntryKind.REJECTED)
        result = RouteAdmitter().admit_surface(self.candidate, observed,
            expected_request_id=self.request.request_id, goal_id=self.request.goal_id,
            goal_revision=self.request.goal_revision, changed_cells=())
        self.assertIs(result.status, AdmissionStatus.REJECTED)

    def test_path_zero_connection_starts_at_body_and_keeps_resources_and_dependencies(self):
        observed = self.observation((.5, 1., 1.5), sprint=False)
        candidate = self.candidate
        entry = self.dock(candidate, observed)
        self.assertIs(entry.kind, route_docking.RouteEntryKind.CONNECTED)
        self.assertEqual(entry.entry_index, 0)
        self.assertIsNone(entry.forward)
        self.assertAlmostEqual(entry.connection_length, 1.)
        with patch.object(RouteAdmitter, '_replay_resources', wraps=RouteAdmitter._replay_resources) as replay:
            result = RouteAdmitter().admit_surface(candidate, observed,
                expected_request_id=self.request.request_id, goal_id=self.request.goal_id,
                goal_revision=self.request.goal_revision, changed_cells=(),
                connection_fallback_allowed=True)
        self.assertIs(result.status, AdmissionStatus.ACCEPTED, result)
        route = result.route
        points = route.action_route.actions[0].fixed_route.points
        self.assertEqual((points[0].x, points[0].y, points[0].z), observed.body.position)
        self.assertEqual((points[1].x, points[1].y, points[1].z), candidate.path[0].position)
        replay.assert_called_once()
        self.assertEqual(replay.call_args.args[0].segments, candidate.segments)
        self.assertEqual(route.action_route.final_resources.as_dict()['food_points'], 20.)
        initial = route.validation_plan.initial_connection
        owner = route.validation_plan.owner(initial.owner_ref)
        self.assertEqual(set(route.validation_plan.dependencies_for_owner(owner.owner_id)),
                         set(entry.connection_dependencies))
        self.assertIsNone(owner.recipe_ref)
        self.assertTrue(set(entry.connection_dependencies).issubset(route.action_route.actions[0].dependencies))

    def test_airborne_body_never_uses_fallback(self):
        observed = self.observation((.5, 1., 1.5), sprint=False)
        observed = replace(observed, body=replace(observed.body, is_on_ground=False))
        with patch.object(route_docking, 'select_connection_fallback_entry',
                          side_effect=AssertionError('airborne fallback is forbidden')):
            self.assertIs(self.dock(self.candidate, observed).kind, route_docking.RouteEntryKind.REJECTED)

    def test_sprint_body_can_connect_to_walk_but_other_mode_mismatches_still_reject(self):
        observed = self.observation((.5, 1., 1.5), sprint=True)
        entry = self.dock(self.candidate, observed)
        self.assertIs(entry.kind, route_docking.RouteEntryKind.CONNECTED)
        self.assertTrue(entry.connection_fallback_used)
        crouching = replace(observed, body=replace(observed.body,
            pose='crouching', is_sneaking=True, is_sprinting=False))
        self.assertIs(self.dock(self.candidate, crouching).kind, route_docking.RouteEntryKind.REJECTED)

    def test_only_new_sprint_fallback_marks_first_walk_and_runs_deceleration_physics(self):
        cases = (((.5, 1., 1.5), True, True),
                 ((1.5, 1., 3.5), True, True),
                 ((1.5, 1., 1.5), True, False),
                 ((.5, 1., 1.5), False, False),
                 ((4.2, 1., 1.5), False, False))
        for position, sprint, marked in cases:
            with self.subTest(position=position, sprint=sprint):
                observed = self.observation(position, sprint=sprint)
                result = RouteAdmitter().admit_surface(self.candidate, observed,
                    expected_request_id=self.request.request_id, goal_id=self.request.goal_id,
                    goal_revision=self.request.goal_revision, changed_cells=(),
                    connection_fallback_allowed=True)
                self.assertIs(result.status, AdmissionStatus.ACCEPTED, result)
                actions = result.route.action_route.actions
                self.assertEqual(actions[0].fixed_route.sprint_entry_inertia, marked)
                self.assertTrue(all(not action.fixed_route.sprint_entry_inertia for action in actions[1:]))
                executor = ActionRouteExecutor(self.profiles.ground, self.profiles.action_profiles,
                                               ground_modes=self.profiles.ground_modes)
                executor.start(result.route.action_route, observed)
                controller = executor._controller
                if marked:
                    self.assertIs(controller._entry_mode_profile.mode, MovementMode.SPRINT)
                    state = inertia_fixture.ContinuousSprintHandoffTests.physics(observed)
                    decision = controller.decide(observed, physics_state=state)
                    self.assertGreater(decision.physics_steps, 0)
                else:
                    self.assertIsNone(controller._entry_mode_profile)

    def test_sprint_fallback_to_a_sprint_route_keeps_its_own_controller(self):
        candidate = fixture.SprintForwardEntryTests.annotate(
            self, self.observation(self.candidate.path[0].position))
        observed = self.observation((.5, 1., 1.5), sprint=True)
        entry = self.dock(candidate, observed)
        self.assertTrue(entry.connection_fallback_used)
        result = RouteAdmitter().admit_surface(candidate, observed,
            expected_request_id=self.request.request_id, goal_id=self.request.goal_id,
            goal_revision=self.request.goal_revision, changed_cells=(),
            connection_fallback_allowed=True)
        self.assertIs(result.status, AdmissionStatus.ACCEPTED, result)
        first = result.route.action_route.actions[0]
        self.assertIs(first.transition.mode, MovementMode.SPRINT)
        self.assertFalse(first.fixed_route.sprint_entry_inertia)

    def test_connections_beyond_eight_blocks_are_not_queried(self):
        observed = self.observation((1.5, 1., 12.5), sprint=False)
        with patch.object(route_docking, 'query_standable_connection',
                          side_effect=AssertionError('over-limit nodes must not be queried')):
            self.assertIsNone(route_docking.select_connection_fallback_entry(self.candidate, observed))

    def test_unreachable_best_node_is_rejected_without_trying_a_second_node(self):
        observed = self.observation((.5, 1., 1.5), sprint=False)
        blocked = SimpleNamespace(status=QueryStatus.BLOCKED, dependencies=())
        feasible = SimpleNamespace(status=QueryStatus.FEASIBLE, dependencies=())
        with patch.object(route_docking, 'query_standable_connection', side_effect=(blocked, feasible)) as query:
            self.assertIsNone(route_docking.select_connection_fallback_entry(self.candidate, observed))
        query.assert_called_once()
        self.assertEqual(query.call_args.args[2], self.candidate.path[0].position)

    def test_shorter_connection_breaks_equal_total_route_length(self):
        selected = route_docking.select_connection_fallback_entry(
            self.candidate, self.observation((.5, 1., 1.5), sprint=False))
        self.assertIsNotNone(selected)
        self.assertEqual(selected.path_index, 0)
        self.assertAlmostEqual(selected.length_blocks, 1.)

    def test_shorter_total_route_wins_before_connection_length(self):
        nodes = []
        for original, (x, z) in zip(self.candidate.path, ((1, 1), (2, 1), (2, 2), (3, 2))):
            nodes.append(replace(original, surface=replace(original.surface,
                node_id=SurfaceNodeId(x, z, 1, 0), position=(x+.5, 1., z+.5),
                region=HorizontalRegion(x, z, x+1., z+1.))))
        edges = tuple(replace(edge, start=a.node_id, end=b.node_id)
                      for edge, a, b in zip(self.candidate.segments, nodes, nodes[1:]))
        candidate = replace(self.candidate, path=tuple(nodes), segments=edges)
        selected = route_docking.select_connection_fallback_entry(
            candidate, self.observation((.5, 1., 2.5), sprint=False))
        self.assertIsNotNone(selected)
        self.assertEqual(selected.path_index, 2)

    def test_prefix_last_node_before_strict_action_is_allowed_but_never_crossed(self):
        edges = list(self.candidate.segments)
        edge = edges[2]
        edges[2] = StepEdge(edge.start, edge.end, 'test-step-profile', 'up',
                            edge.cost_seconds, edge.dependencies, edge.transition)
        candidate = replace(self.candidate, segments=tuple(edges))
        observed = self.observation((4.5, 1., 1.5), sprint=False)
        selected = route_docking.select_connection_fallback_entry(candidate, observed)
        self.assertIsNotNone(selected)
        self.assertEqual(selected.path_index, 2)
        blocked = SimpleNamespace(status=QueryStatus.BLOCKED, dependencies=())
        with patch.object(route_docking, 'query_standable_connection', return_value=blocked) as query:
            self.assertIsNone(route_docking.select_connection_fallback_entry(candidate, observed))
        query.assert_called_once()
        self.assertEqual(query.call_args.args[2], candidate.path[2].position)
        candidate = replace(candidate, segments=(edges[2], *edges[1:]))
        with patch.object(route_docking, 'query_standable_connection') as query:
            self.assertIsNone(route_docking.select_connection_fallback_entry(candidate, observed))
        query.assert_not_called()


class ConnectionFallbackPermissionTests(unittest.TestCase):
    def test_coordinator_limits_permission_to_task_updates_without_route_costs(self):
        cases = [('task_update', PlanningAttemptPermitKind.TASK_UPDATE, None, None, True),
                 ('retry', PlanningAttemptPermitKind.RETRY, None, None, False),
                 ('snapshot', PlanningAttemptPermitKind.TASK_UPDATE, costs(), None, False),
                 ('recipe', PlanningAttemptPermitKind.TASK_UPDATE, None, TestRecipe(), False)]
        for name, kind, snapshot, recipe, allowed in cases:
            with self.subTest(name=name):
                world = planning._world()
                request = replace(planning._request(world), route_costs=snapshot, cost_recipe=recipe)
                owner = planning.PlanningCoordinatorTests().coordinator(
                    RecipeDeferredPlanner(), clock_ns=time.monotonic_ns)
                current = frame(world, 0, (-.5, 1., .5))
                owner.begin(request, current, permit=replace(planning._permit(), kind=kind),
                            state_anchor=None, remaining_damage_budget=request.damage_budget)
                original = route_docking.dock_route_entry
                with patch('mc2p.motion_nav.route_admission.dock_route_entry', wraps=original) as dock:
                    for tick in range(1, 10):
                        update = owner.advance(frame(world, tick, current.body.position),
                            state_anchor=None, edge_probe=None,
                            current_scope=owner._request_ledger.current_computation_scope,
                            remaining_damage_budget=request.damage_budget,
                            connection_fallback_allowed=True)
                        if update.kind is not PlanningUpdateKind.RUNNING:
                            break
                self.assertIs(update.kind, PlanningUpdateKind.ROUTE_READY, update.reason)
                self.assertTrue(dock.called)
                self.assertEqual([call.kwargs['connection_fallback_allowed'] for call in dock.call_args_list],
                                 [allowed] * dock.call_count)

    def test_session_permission_reaches_docking_and_all_active_recoveries_disable_it(self):
        for recovery in ('none', 'stop', 'ledger', 'ground_entry'):
            with self.subTest(recovery=recovery):
                world = planning._world()
                current = frame(world, 0, (-.5, 1., .5))
                session = NavigationSession('t182-'+recovery, session_fixture.NavigationSessionTests().profiles(),
                    planner_worker=_InlinePlanner(), clock_ns=lambda: 1_000_000_000)
                self.addCleanup(session.close_resources_only)
                session.bind_source(_source())
                session.start_goal('goal', 1, _goal((1.5, 1., .5)), current)
                if recovery == 'stop':
                    session._handoff._stop_request = NavigationStopRequest(StopCause.ROUTE_REPLACED, 'test-stop')
                elif recovery == 'ledger':
                    session._retry_ledger.begin_recovery(RecoveryIdentity(1), RetryCause.EXECUTION)
                coordinator = (SimpleNamespace(recovering_grounded_entry=True)
                               if recovery == 'ground_entry' else None)
                original = route_docking.dock_route_entry
                with patch.object(NavigationSession, '_coordinator', new_callable=PropertyMock,
                                  return_value=coordinator), \
                     patch.object(session, '_activate_planning_route'), \
                     patch('mc2p.motion_nav.route_admission.dock_route_entry', wraps=original) as dock:
                    for tick in range(5):
                        session._advance_planning(frame(world, tick, current.body.position), None, None)
                        if dock.called:
                            break
                self.assertTrue(dock.called)
                self.assertEqual([call.kwargs.get('connection_fallback_allowed', False)
                                  for call in dock.call_args_list], [recovery == 'none'] * dock.call_count)


if __name__ == '__main__':
    unittest.main()
