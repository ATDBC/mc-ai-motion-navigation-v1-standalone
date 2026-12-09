"""Multi-frame exploration decisions consume the public search certificate view."""
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock
import unittest
import math

from mc2p.motion_nav import exploration_search as search
from mc2p.motion_nav.ground_navigation import merge_collinear_ground_runs
from mc2p.motion_nav.navigation_session import NavigationSessionProfiles, NavigationSessionState
from mc2p.motion_nav.runtime_adapter import NavigationFrame
from mc2p.skills.exploration_decisions import ExplorationDecisions, ExplorationState, ExplorationDecision
from mc2p.skills.exploration_step import ExplorationStep
from mc2p.motion_nav.world_model import BlockGeometry, CellFact, CellKnowledge, WorldView
from tests.motion_nav.test_exploration_search_worker import maze_07_airborne_request, worker_fixture
from tests.motion_nav.test_exploration_search_client import FakeWorker
from tests.sim.exploration_search_worker import DeterministicExplorationSearchWorker
from tests.sim.explore_runner import run_exploration
from tests.sim.native_vision import NativeVisionBackend
from tests.sim.runner import _goal


def fixture(*, ready=True):
    world, task = worker_fixture(length=40)
    frame = NavigationFrame(world.session, task.body, world, 'integration')
    worker = FakeWorker(ready=ready)
    profiles = NavigationSessionProfiles.load(Path('config/motion-navigation'))
    decisions = ExplorationDecisions(goal=_goal(task.goal_position), profiles=profiles, search_worker=worker)
    session = SimpleNamespace(planning_in_progress=False, active_route=None,
        ground_progress=SimpleNamespace(local_missing=()), route_advice_progress=None,
        checkpoint_snapshot=None,
        report=SimpleNamespace(state=NavigationSessionState.EXECUTING))
    return decisions, worker, frame, session


def deliver(worker, status, **kwargs):
    task = worker.submitted[-1]
    result = search.SearchResult(task.identity, task.sequence, task.version, status, **kwargs)
    worker.deliver(result)
    return result


def route_feedback(session, *, version=1, reason='route_advice_not_attachable', need=None,
                   deviation_observation_sequence=None):
    session.route_advice_progress = SimpleNamespace(
        goal_revision=1, version=version, reason=reason, need=need,
        deviation_observation_sequence=deviation_observation_sequence)


class ExplorationSearchIntegrationTests(unittest.TestCase):
    def test_maze_07_airborne_reply_waits_for_landing_and_arrives(self):
        from scripts.exploration_gauge import load_scene

        world, frozen = maze_07_airborne_request()
        airborne_result = search.ExplorationSearchEngine().search(world, frozen)
        self.assertEqual((airborne_result.status, airborne_result.reasons),
                         ('no_route_within_complete_scope', ('start_surface_missing',)))

        class AirborneBackend(NativeVisionBackend):
            def _initial_state(self, position, yaw_degrees):
                initial = super()._initial_state(position, yaw_degrees)
                return replace(frozen.request_template.entry_physics_state,
                               session=initial.session, movement_tick_id=initial.movement_tick_id)

        class Worker(DeterministicExplorationSearchWorker):
            def submit(self, task, observed, changed_cells=None):
                accepted = super().submit(task, observed, changed_cells)
                if accepted and len(self.requests) == 1:
                    self._result = replace(airborne_result, identity=task.identity,
                                           sequence=task.sequence, version=task.version)
                    self._due_tick -= 1
                return accepted

        worker = Worker()
        scene, _, goal, *_ = load_scene('maze_07')
        frames = []
        outcome = run_exploration(
            scene, frozen.body.position, goal, add_floor=False, search_worker=worker,
            backend_factory=AirborneBackend, trace_sink=frames.append)

        self.assertEqual(outcome.result, 'arrived', outcome.reason)
        first, second, *_ = worker.requests
        self.assertFalse(first.body.is_on_ground)
        self.assertTrue(second.body.is_on_ground)
        self.assertFalse(frames[0]['on_ground'])

    def test_maze_07_airborne_reply_survives_released_route_without_forward_gaps(self):
        world, frozen = maze_07_airborne_request()
        decisions, worker, _, session = fixture()
        self.addCleanup(decisions.close)
        decisions.replace_destination(frozen.goal_state)
        frame = NavigationFrame(world.session, frozen.body, world, 'integration')
        session.active_route = object()
        decisions.decide(frame, 124, session=session)
        session.active_route = None
        reply = search.ExplorationSearchEngine().search(world, worker.submitted[-1])
        self.assertEqual(reply.reasons, ('start_surface_missing',))
        worker.deliver(reply)

        waiting = decisions.decide(frame, 125, session=session)
        self.assertEqual(waiting.forward_missing, ())
        self.assertIsNone(waiting.terminal)
        self.assertEqual(len(worker.submitted), 1)

    def test_grounded_no_route_still_terminates(self):
        decisions, worker, frame, session = fixture()
        self.addCleanup(decisions.close)
        blocked = (math.floor(decisions.goal.region.min_x + .2), 1, 0)
        facts = dict(frame.world._snapshot_facts)
        facts[blocked] = CellFact(CellKnowledge.BLOCK, frame.body.stamp,
                                  BlockGeometry.full_cube('minecraft:stone'))
        world = WorldView.detached(frame.world.session, 2, 2, facts)
        frame = replace(frame, world=world)
        decisions.decide(frame, 0, session=session)
        task = worker.submitted[-1]
        self.assertTrue(task.body.is_on_ground)
        reply = search.ExplorationSearchEngine().search(world, task)
        self.assertEqual(reply.reasons, ('goal_surface_blocked',))
        worker.deliver(reply)
        terminal = decisions.decide(frame, 1, session=session).terminal
        self.assertEqual((terminal.state, terminal.reason),
                         (ExplorationState.NO_ROUTE, 'no_route_within_complete_scope'))

    def test_initial_pending_publishes_no_executable_geometry(self):
        decisions, worker, frame, session = fixture(ready=False)
        self.addCleanup(decisions.close)
        initial = decisions.decide(frame, 0, session=session)
        self.assertIsNone(initial.terminal)
        self.assertIsNone(initial.submission)
        for tick in range(1, 3):
            advice = decisions.decide(frame, tick, session=session)
            self.assertIsNone(advice.submission)
            self.assertIsNone(advice.terminal)
        self.assertEqual(worker.submitted, [])

    def test_no_route_statuses_keep_distinct_reasons(self):
        for status in ('scope_too_small', 'no_route_within_complete_scope'):
            with self.subTest(status=status):
                decisions, worker, frame, session = fixture()
                decisions.decide(frame, 0, session=session)
                deliver(worker, status)
                result = decisions.decide(frame, 1, session=session)
                self.assertEqual(result.terminal.state, ExplorationState.NO_ROUTE)
                self.assertEqual(result.terminal.reason, status)
                decisions.close()

    def test_missing_information_is_looked_at_for_40_frames_before_failure(self):
        decisions, worker, frame, session = fixture()
        self.addCleanup(decisions.close)
        decisions.decide(frame, 0, session=session)
        missing = (100, 2, 0)
        deliver(worker, 'no_known_route', missing=(missing,))
        for tick in range(1, 41):
            advice = decisions.decide(frame, tick, session=session)
            self.assertIsNone(advice.terminal)
            self.assertEqual(decisions.look_request(frame, (), ())[0], (missing,))
        advice = decisions.decide(frame, 41, session=session)
        self.assertEqual((advice.terminal.state, advice.terminal.reason),
                         (ExplorationState.NO_ROUTE, 'no_known_route'))

    def test_no_known_route_without_missing_information_stops_immediately(self):
        decisions, worker, frame, session = fixture()
        self.addCleanup(decisions.close)
        decisions.decide(frame, 0, session=session)
        deliver(worker, 'no_known_route')
        advice = decisions.decide(frame, 1, session=session)
        self.assertEqual(advice.terminal.reason, 'no_known_route')

    def test_unsupported_preserves_the_worker_reason(self):
        decisions, worker, frame, session = fixture()
        self.addCleanup(decisions.close)
        decisions.decide(frame, 0, session=session)
        deliver(worker, 'unsupported', reasons=('unsupported_fixture',))
        advice = decisions.decide(frame, 1, session=session)
        self.assertEqual(advice.terminal.state, ExplorationState.FAILED)
        self.assertIn('unsupported_fixture', advice.terminal.reason)

    def test_all_known_certificate_publishes_a_route_to_the_same_destination(self):
        decisions, worker, frame, session = fixture()
        self.addCleanup(decisions.close)
        self.assertIsNone(decisions.decide(frame, 0, session=session).submission)
        task = worker.submitted[-1]
        worker.deliver(search.ExplorationSearchEngine().search(frame.world, task))
        advice = decisions.decide(frame, 1, session=session)
        self.assertTrue(decisions.view.all_known)
        self.assertEqual(advice.submission.goal, decisions.goal)
        self.assertTrue(advice.submission.reaches_destination)
        self.assertEqual(advice.submission.suggested_points[-1], task.goal_position)
        self.assertEqual(advice.submission.search_sequence, task.sequence)
        self.assertEqual(advice.submission.scope_columns,
            tuple(math.floor(v) for v in decisions.view.route_bounds))


    def test_answered_missing_information_waits_for_the_new_result(self):
        decisions, worker, frame, session = fixture()
        self.addCleanup(decisions.close)
        decisions.decide(frame, 0, session=session)
        missing = (10, 2, 10)
        deliver(worker, 'no_known_route', missing=(missing,))
        self.assertIsNone(decisions.decide(frame, 1, session=session).terminal)
        facts = dict(frame.world.known_cells((-100, 100, -20, 20, -100, 100)))
        facts[missing] = CellFact(CellKnowledge.AIR, frame.body.stamp)
        world = WorldView.detached(frame.world.session, 2, 2, facts)
        frame = replace(frame, world=world)
        advice = decisions.decide(frame, 2, session=session)
        self.assertIsNone(advice.terminal)
        self.assertEqual(len(worker.submitted), 2)

    def test_target_or_missing_set_change_starts_a_new_information_window(self):
        decisions, worker, frame, session = fixture()
        self.addCleanup(decisions.close)
        decisions.decide(frame, 0, session=session)
        deliver(worker, 'no_known_route', missing=((100, 2, 0),))
        for tick in (1, 39):
            self.assertIsNone(decisions.decide(frame, tick, session=session).terminal)
        decisions.replace_destination(_goal((30.5, 1., .5)))
        self.assertIsNone(decisions.decide(frame, 40, session=session).terminal)
        deliver(worker, 'no_known_route', missing=((101, 2, 0),))
        for tick in (41, 80):
            self.assertIsNone(decisions.decide(frame, tick, session=session).terminal)
        self.assertEqual(decisions.decide(frame, 81, session=session).terminal.reason, 'no_known_route')

    def test_timeout_exhaustion_stops_only_without_a_route(self):
        for has_route in (False, True):
            with self.subTest(has_route=has_route):
                decisions, worker, frame, session = fixture()
                session.active_route = object() if has_route else None
                decisions.decide(frame, 0, session=session)
                for tick in range(1, 4):
                    deliver(worker, 'timeout')
                    advice = decisions.decide(frame, tick, session=session)
                    if tick < 3 or has_route:
                        self.assertIsNone(advice.terminal)
                if not has_route:
                    self.assertEqual((advice.terminal.state, advice.terminal.reason),
                                     (ExplorationState.FAILED, 'search_timeout'))
                self.assertEqual(len(worker.submitted), 3)
                decisions.close()

    def partial_result(self, decisions, worker, frame, session, *, missing=(20, 2, 0), direct=None):
        facts = dict(frame.world.known_cells((-100, 100, -20, 20, -100, 100)))
        facts.pop(missing, None)
        frame = replace(frame, world=WorldView.detached(frame.world.session, 2, 2, facts))
        decisions.decide(frame, 0, session=session)
        result = search.ExplorationSearchEngine().search(frame.world, worker.submitted[-1])
        if direct is not None:
            metrics = dict(result.metrics, normal_path="direct" if direct else "astar")
            result = replace(result, metrics=tuple(metrics.items()))
        worker.deliver(result)
        advice = decisions.decide(frame, 1, session=session)
        self.assertFalse(decisions.view.all_known)
        return frame, advice, facts

    def test_pending_search_keeps_a_valid_prefix_after_timeout_exhaustion(self):
        decisions, worker, frame, session = fixture()
        self.addCleanup(decisions.close)
        frame, advice, _ = self.partial_result(decisions, worker, frame, session)
        self.assertIsNotNone(advice.submission)
        self.assertGreater(decisions.view.remaining_prefix_blocks, .5)
        route_feedback(session)
        decisions.decide(frame, 2, session=session)
        for tick in range(3, 6):
            deliver(worker, 'timeout')
            advice = decisions.decide(frame, tick, session=session)
            self.assertIsNone(advice.terminal)
        self.assertEqual(decisions.view.status, 'timeout_exhausted')

    def test_partial_advice_is_the_complete_known_prefix(self):
        decisions, worker, frame, session = fixture()
        self.addCleanup(decisions.close)
        frame, advice, _ = self.partial_result(decisions, worker, frame, session)
        submission = advice.submission
        self.assertEqual(submission.goal, decisions.goal)
        self.assertFalse(submission.reaches_destination)
        self.assertEqual(submission.suggested_points[0], frame.body.position)
        self.assertEqual(submission.suggested_points[-1], decisions.view.prefix_points[-1].position)
        self.assertGreater(math.dist(submission.suggested_points[0], submission.suggested_points[-1]), 8.)
        self.assertEqual(submission.suggested_points[-1], decisions.view.route[-1].position)
        self.assertTrue(decisions.view.questions)
        self.assertTrue(all(not leg.synthetic_dependencies for leg in decisions._search._route.legs))
        decisions.submitted(frame, 1, submission)
        self.assertIsNone(decisions.decide(frame, 2, session=session).submission)

    def test_advice_can_extend_within_the_destination_revision_interval(self):
        decisions, worker, frame, session = fixture()
        self.addCleanup(decisions.close)
        missing = (20, 2, 0)
        frame, first, facts = self.partial_result(decisions, worker, frame, session, missing=missing)
        decisions.destination_submitted(frame, 1)
        decisions.submitted(frame, 1, first.submission)
        facts[missing] = CellFact(CellKnowledge.AIR, frame.body.stamp)
        frame = replace(frame, world=WorldView.detached(frame.world.session, 3, 3, facts))
        self.assertFalse(decisions.destination_ready(2))
        self.assertFalse(decisions.destination_ready(5))
        self.assertTrue(decisions.destination_ready(6))
        pending = decisions.decide(frame, 2, session=session).submission
        if pending is not None:
            self.assertFalse(pending.reaches_destination)
            self.assertEqual(pending.suggested_points, first.submission.suggested_points)
        worker.deliver(search.ExplorationSearchEngine().search(frame.world, worker.submitted[-1]))
        next_advice = decisions.decide(frame, 3, session=session).submission
        self.assertIsNotNone(next_advice)
        self.assertEqual(next_advice.goal, first.submission.goal)
        self.assertNotEqual(next_advice.suggested_points[-1], first.submission.suggested_points[-1])
        self.assertTrue(next_advice.reaches_destination)

    def test_advice_geometry_merges_flat_samples_and_keeps_turns_and_heights(self):
        line = ((.5, 1., .5), (1.5, 1., 1.5), (2.5, 1., 2.5))
        turn = ((2.5, 1., 3.5), (2.5, 1., 4.5))
        steps = ((2.5, 1.25, 5.5), (2.5, 1.5, 6.5), (2.5, 1.5, 7.5), (2.5, 1.5, 8.5))
        points = (*line, *turn, *steps)
        self.assertEqual(merge_collinear_ground_runs(points),
                         (line[0], line[-1], turn[-1], steps[0], steps[1], steps[-1]))

    def test_navigation_rejection_researches_from_the_current_body_once_per_version(self):
        decisions, worker, frame, session = fixture()
        self.addCleanup(decisions.close)
        frame, advice, _ = self.partial_result(decisions, worker, frame, session, missing=(32, 2, 0))
        decisions.submitted(frame, 1, advice.submission)
        stopped = replace(frame, body=replace(frame.body, position=(4.25, 1., .5), movement_tick_id=2))
        before = len(worker.submitted)
        route_feedback(session, version=1)
        decisions.decide(stopped, 2, session=session)
        self.assertEqual(len(worker.submitted), before + 1)
        self.assertEqual(worker.submitted[-1].body.position, stopped.body.position)
        self.assertIn('route_advice_not_attachable',
                      decisions.search_diagnostics['requests'][-1]['triggers'])
        result = search.ExplorationSearchEngine().search(stopped.world, worker.submitted[-1])
        worker.deliver(result)
        for tick in range(3, 6):
            decisions.decide(stopped, tick, session=session)
        self.assertEqual(len(worker.submitted), before + 1)

    def test_lost_support_withdraws_advice_even_during_navigation_planning(self):
        decisions, worker, frame, session = fixture()
        self.addCleanup(decisions.close)
        frame, advice, facts = self.partial_result(decisions, worker, frame, session)
        decisions.submitted(frame, 1, advice.submission)
        floor = (8, 0, 0)
        facts[floor] = CellFact(CellKnowledge.AIR, frame.body.stamp)
        frame = replace(frame, world=WorldView.detached(frame.world.session, 3, 3, facts))
        session.planning_in_progress = True
        shorter = decisions.decide(frame, 2, session=session).submission
        self.assertIsNotNone(shorter)
        self.assertEqual(shorter.goal, advice.submission.goal)
        self.assertFalse(shorter.reaches_destination)
        self.assertTrue(all(p[0] < 8. for p in shorter.suggested_points))

    def test_invalidated_origin_withdraws_the_published_prefix_once(self):
        decisions, worker, frame, session = fixture()
        self.addCleanup(decisions.close)
        frame, advice, facts = self.partial_result(decisions, worker, frame, session)
        decisions.submitted(frame, 1, advice.submission)
        facts[(0, 0, 0)] = CellFact(CellKnowledge.AIR, frame.body.stamp)
        frame = replace(frame, world=WorldView.detached(frame.world.session, 3, 3, facts))

        withdrawn = decisions.decide(frame, 2, session=session).submission

        self.assertIsNotNone(withdrawn)
        self.assertEqual(withdrawn.suggested_points, ())
        self.assertFalse(withdrawn.reaches_destination)
        decisions.submitted(frame, 2, withdrawn)
        self.assertIsNone(decisions.decide(frame, 3, session=session).submission)

    def test_excluding_the_published_source_withdraws_its_prefix(self):
        decisions, worker, frame, session = fixture()
        self.addCleanup(decisions.close)
        frame, advice, _ = self.partial_result(decisions, worker, frame, session)
        decisions.submitted(frame, 1, advice.submission)
        source = decisions._route_source
        self.assertIsNotNone(source)
        decisions._watch[source] = (1, decisions._unknowns(frame.world, source))

        withdrawn = decisions.decide(frame, 11, session=session).submission

        self.assertIn(source, decisions._excluded)
        self.assertIsNone(decisions._search._route)
        self.assertIsNotNone(withdrawn)
        self.assertEqual(withdrawn.suggested_points, ())

    def test_retarget_publishes_no_geometry_from_the_old_certificate(self):
        decisions, worker, frame, session = fixture()
        self.addCleanup(decisions.close)
        frame, advice, _ = self.partial_result(decisions, worker, frame, session)
        decisions.submitted(frame, 1, advice.submission)
        new_goal = _goal((25.5, 1., .5))
        decisions.replace_destination(new_goal)
        next_advice = decisions.decide(frame, 2, session=session).submission
        self.assertIsNone(next_advice)

    def test_confirmation_requires_worker_proof_before_advancing_to_g(self):
        decisions, worker, frame, session = fixture()
        self.addCleanup(decisions.close)
        missing = (20, 2, 0)
        frame, advice, facts = self.partial_result(decisions, worker, frame, session, missing=missing, direct=False)
        decisions.submitted(frame, 1, advice.submission)
        submitted = len(worker.submitted)
        facts[missing] = CellFact(CellKnowledge.AIR, frame.body.stamp)
        frame = replace(frame, world=WorldView.detached(frame.world.session, 3, 3, facts))
        advice = decisions.decide(frame, 6, session=session)
        self.assertFalse(decisions.view.all_known)
        if advice.submission is not None:
            self.assertFalse(advice.submission.reaches_destination)
            self.assertEqual(advice.submission.suggested_points[-1], (19.5, 1., .5))
        self.assertEqual(len(worker.submitted), submitted + 1)
        self.assertIn('missing_information_known', decisions.search_diagnostics['requests'][-1]['triggers'])
        worker.deliver(search.ExplorationSearchEngine().search(frame.world, worker.submitted[-1]))
        advice = decisions.decide(frame, 7, session=session)
        self.assertTrue(decisions.view.all_known)
        self.assertEqual(advice.submission.goal, decisions.goal)
        self.assertTrue(advice.submission.reaches_destination)
        self.assertEqual(advice.submission.suggested_points[-1], (40.5, 1., .5))
        self.assertEqual(len(worker.submitted), submitted + 1)

    def test_direct_result_looks_at_questions_and_keeps_g_as_fallback(self):
        decisions, worker, frame, session = fixture()
        self.addCleanup(decisions.close)
        frame, _, _ = self.partial_result(decisions, worker, frame, session)
        self.assertTrue(decisions.view.direct)
        self.assertTrue(decisions.view.questions)
        self.assertEqual(decisions.look_request(frame, (), ()),
            (tuple(p for p, _ in decisions.view.questions), decisions._goal_position))

    def test_no_gain_excludes_at_ten_ticks_and_any_answer_restores_source(self):
        decisions, worker, frame, session = fixture()
        self.addCleanup(decisions.close)
        missing = (1, 2, 0)
        frame, _, facts = self.partial_result(decisions, worker, frame, session, missing=missing, direct=False)
        for tick in range(2, 11):
            self.assertIsNone(decisions.decide(frame, tick, session=session).terminal)
        self.assertEqual(decisions.exclusion_events, [])
        decisions.decide(frame, 11, session=session)
        self.assertEqual([e['kind'] for e in decisions.exclusion_events], ['excluded'])
        deliver(worker, 'no_known_route', missing=(missing,))
        decisions.decide(frame, 12, session=session)
        self.assertTrue(worker.submitted[-1].identity.excluded)
        facts[missing] = CellFact(CellKnowledge.AIR, frame.body.stamp)
        frame = replace(frame, world=WorldView.detached(frame.world.session, 3, 3, facts))
        decisions.decide(frame, 13, session=session)
        self.assertEqual([e['kind'] for e in decisions.exclusion_events], ['excluded', 'restored'])

    def test_direct_result_never_starts_a_no_gain_watch(self):
        decisions, worker, frame, session = fixture()
        self.addCleanup(decisions.close)
        frame, _, _ = self.partial_result(decisions, worker, frame, session, missing=(1, 2, 0))
        self.assertTrue(decisions.view.direct)
        for tick in range(2, 12):
            decisions.decide(frame, tick, session=session)
        self.assertEqual(decisions._watch, {})
        self.assertEqual(decisions.exclusion_events, [])

    def test_changing_information_source_retires_the_previous_watch(self):
        decisions, worker, frame, session = fixture()
        self.addCleanup(decisions.close)
        frame, _, _ = self.partial_result(decisions, worker, frame, session,
                                         missing=(1, 2, 0), direct=False)
        previous = decisions._route_source
        self.assertIn(previous, decisions._watch)
        source = (1, 0, 1, 0)
        view = replace(decisions.view, sequence=2,
            questions=(((100, 2, 0), source),), direct=False,
            question_action=('walk', 'fixture', source, (2, 0, 1, 0)))
        decisions._search = SimpleNamespace(observe=Mock(return_value=view),
            last_parts_ns={}, body_displaced=Mock(),
            close=worker.close)
        decisions.decide(frame, 2, session=session)
        self.assertNotIn(previous, decisions._watch)
        decisions.decide(frame, 11, session=session)
        self.assertNotIn(previous, decisions._excluded)

    def test_step_preserves_forward_missing_before_start_and_route_questions(self):
        decisions, worker, frame, session = fixture()
        self.addCleanup(decisions.close)
        cells = tuple((0, 1, z) for z in (4, 5, 6, 7))
        source = (0, 0, 1, 0)
        decisions._view = search.ExplorationSearchView(start_missing=(cells[1],),
            missing=(cells[2],), questions=((cells[3], source),))
        session.ground_progress.local_missing = (cells[0],)
        observation = SimpleNamespace(self_state=SimpleNamespace(value=SimpleNamespace(
            position=SimpleNamespace(x=.5, y=1., z=.5), eye_height_blocks=1.62)))
        recorded = []
        adapter = SimpleNamespace(air_request=lambda positions, **kwargs:
            (SimpleNamespace(air_positions=positions), None))
        navigation = SimpleNamespace(session=session, goal=decisions.goal,
            runtime=SimpleNamespace(observation=observation, navigation_observation_adapter=adapter),
            set_parent_air_positions=lambda positions: recorded.extend(positions))
        step = ExplorationStep(task_id='air-task', goal_id='air-goal')
        step.tick(navigation, decisions, ExplorationDecision(), frame, 1, None, 10**18,
            next_revision=lambda: 2, look_target=lambda *a, **k: None,
            control=lambda *a: None)
        self.assertEqual(tuple(recorded), cells)

    def test_air_requests_use_forward_start_missing_then_route_order(self):
        decisions, worker, frame, session = fixture()
        self.addCleanup(decisions.close)
        cells = tuple((0, 1, z) for z in (4, 5, 6, 7))
        source = (0, 0, 1, 0)
        view = search.ExplorationSearchView(start_missing=(cells[1],), missing=(cells[2],),
                                           questions=((cells[3], source), (cells[0], source)))
        observation = SimpleNamespace(self_state=SimpleNamespace(value=SimpleNamespace(
            position=SimpleNamespace(x=.5, y=1., z=.5), eye_height_blocks=1.62)))
        requests = []
        def air(positions, **kwargs):
            requests.extend(positions)
            return SimpleNamespace(air_positions=positions), None
        actual = decisions.request_air(frame, view, (cells[0],), observation=observation, air_request=air)
        self.assertEqual(actual, cells)
        self.assertEqual(tuple(requests), cells)

    def test_rejected_destination_revision_does_not_send_its_advice_to_the_old_goal(self):
        step = ExplorationStep(task_id='exploration-task', goal_id='exploration-goal')
        decisions, worker, frame, session = fixture()
        self.addCleanup(decisions.close)
        frame, advice, _ = self.partial_result(decisions, worker, frame, session)
        navigation = SimpleNamespace(session=session, goal=_goal((12.5, 1., .5)),
                                     goal_revision=1, replace_goal=Mock(return_value=False),
                                     update_route_advice=Mock(return_value=True))
        callbacks = dict(next_revision=lambda: 2, request_air=lambda *a: None,
                         look_target=lambda *a, **k: None, control=Mock())
        step.tick(navigation, decisions, advice, frame, 1, None, 10**18, **callbacks)
        navigation.replace_goal.assert_called_once()
        navigation.update_route_advice.assert_not_called()
        self.assertIsNotNone(decisions.decide(frame, 2, session=session).submission)
        callbacks['control'].assert_called_once()

    def test_navigation_reports_body_displacement_and_requeues_once(self):
        decisions, worker, frame, session = fixture()
        self.addCleanup(decisions.close)
        decisions.decide(frame, 20, session=session)
        worker.deliver(search.ExplorationSearchEngine().search(frame.world, worker.submitted[-1]))
        decisions.decide(frame, 21, session=session)
        moved = replace(frame, body=replace(frame.body, position=(2.5, 1., .5)))
        before = len(worker.submitted)
        route_feedback(session, reason=None, deviation_observation_sequence=22)
        decisions.decide(moved, 22, session=session)
        reasons = decisions.search_diagnostics['requests'][-1]['triggers']
        self.assertIn('body_displaced', reasons)
        result = search.ExplorationSearchEngine().search(moved.world, worker.submitted[-1])
        worker.deliver(result)
        decisions.decide(moved, 23, session=session)
        self.assertEqual(len(worker.submitted), before + 1)

    def test_final_scope_failure_has_the_existing_retry_exception(self):
        decisions, worker, frame, session = fixture()
        self.addCleanup(decisions.close)
        decisions.destination_submitted(frame, 19)
        self.assertIsNone(decisions.failed_subgoal(frame, 20, 'planning_scope_too_small'))
        terminal = decisions.failed_subgoal(frame, 21, 'no_route_within_complete_scope')
        self.assertEqual(terminal.reason, 'no_route_within_complete_scope')


if __name__ == '__main__':
    unittest.main()
