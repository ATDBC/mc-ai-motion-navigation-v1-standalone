"""T190b：探索的换点、视角、接续与释放行为。"""
from __future__ import annotations

from dataclasses import replace
import math
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from mc2p.contracts.action import ActionPriorityV0
from mc2p.contracts.action_v1 import ActionIntentV1, MovementV1
from mc2p.contracts.behavior import BehaviorProfileV0
from mc2p.contracts.intent_source import (
    ControlFrameProposalV1, IntentSourceV1, OrderedIntentV1, ordered_intent_id,
)
from mc2p.contracts.observation import Vec3V0
from mc2p.contracts.observation_request_v3 import ObservationRequestV3
from mc2p.contracts.observation_v3 import AirQueryResultV3
from mc2p.contracts.reset import ResetRequestV0
from mc2p.motion_nav.known_map_planner import SurfacePlanningRequest
from mc2p.motion_nav.navigation_session import (
    NavigationSession, NavigationSessionProfiles, NavigationSessionState,
)
from mc2p.motion_nav.goal_observation import ObservedGoalStatus
from mc2p.motion_nav.goal_planning_policy import GoalPlanningPolicy
from mc2p.motion_nav.retry_ledger import TaskDemandState
from mc2p.motion_nav.support_surfaces import SurfaceNodeId
from mc2p.motion_nav.world_model import CellKnowledge
from mc2p.skills.exploration_driver import ExplorationDriver
from mc2p.runtime.player_runtime_v1 import PlayerRuntimeV1
from mc2p.skills.navigation_session_driver import RuntimeNavigationDriver
from tests.motion_nav.delayed_planner import DelayedPlanner
from tests.sim.backend import Perturbations, Scene
from tests.sim.explore_runner import complete_truth_halo, run_exploration
from tests.sim.exploration_search_worker import DeterministicExplorationSearchWorker
from tests.sim.maze_scenes import maze_scene, open_yard_scene
from tests.sim.native_vision import NativeVisionBackend
from tests.sim.planning_clock import deterministic_planning_clock
from tests.sim.runner import CONFIG, InlinePlannerWorker, LatencyMotionWorker, _goal, seed_memory
from tests.test_player_runtime import _RecordingTrace
from tests.motion_nav.test_exploration_driver import _corner, _passage
from tests.motion_nav.test_navigation_session import (
    _InlinePlanner, _known_endpoints_with_unknown_gap, _nodes, _source, frame,
)



class ExplorationHoldTests(unittest.TestCase):
    def explorer(self, *, position=(.5, 64., .5), reachable=True,
                 goal_reachable=False, planning=False):
        from mc2p.motion_nav.exploration_search import ExplorationSearchView, SearchPoint, SearchFace
        from mc2p.motion_nav.world_model import CellFact, WorldSessionId, ObservationStamp
        session_id = WorldSessionId('hold-test-world')
        stamp = ObservationStamp(session_id, 1, 1, 'hold-test', 0)
        current, best = (9, 0, 64, 0), (4, 1, 64, 0)
        body = SimpleNamespace(position=position, movement_tick_id=20, food_points=20.,
                               pitch_radians=0.)
        world = SimpleNamespace(session=session_id, geometry_revision=1, evidence_revision=1,
            cell=lambda p: CellFact(CellKnowledge.AIR, stamp))
        frame = SimpleNamespace(body=body, world=world)
        points = tuple(SearchPoint((x+.5, 64., .5), (x, 0, 64, 0)) for x in range(16))
        known = points if goal_reachable else points[:10]
        faces = tuple(SearchFace(point, ()) for point in known)
        view = ExplorationSearchView(status='complete', route=points, prefix_points=known,
            prefix_faces=faces, all_known=goal_reachable, direct=goal_reachable, sequence=1,
            route_bounds=(.5, 15.5, .5, .5), prefix_boundary=len(known)-1, valid_boundary=15)
        client = SimpleNamespace(view=view, pending=False, diagnostics={'requests':[], 'submitted':0},
            last_parts_ns={}, observe=Mock(return_value=view), close=Mock(), body_displaced=Mock(),
            route_rejected=Mock(), needs_route_extension=Mock())
        session = SimpleNamespace(
            report=SimpleNamespace(session_id='hold-test', terminal=False,
                planning_policy=GoalPlanningPolicy.BACKGROUND_PLANNER,
                observed_goal_status=None, state=NavigationSessionState.EXECUTING),
            ingest=Mock(return_value=frame), planning_in_progress=planning, active_route=object(),
            enable_ground_route_optimization=Mock(), ground_progress=SimpleNamespace(local_missing=()),
            task_demand_state=TaskDemandState.UNMET,
            checkpoint_snapshot=SimpleNamespace(events=()))
        navigation = SimpleNamespace(runtime=SimpleNamespace(observation=SimpleNamespace(
            sequence_id=20, self_state=SimpleNamespace(value=None))), session=session,
            replace_goal=Mock(return_value=True), update_route_advice=Mock(return_value=True),
            goal_revision=1)
        profiles = SimpleNamespace(ground_modes=None, ground=None, action_profiles=None)
        explorer = ExplorationDriver(navigation, task_id='hold-task', goal_id='hold-goal',
            goal=_goal((15.5, 64., .5)), profiles=profiles, clock_ns=lambda: 1_000_000_000)
        navigation.goal = explorer.goal
        explorer._decisions._search = client
        explorer._request_air = Mock()
        explorer._control = Mock(return_value=None)
        return explorer, navigation, current, best

    def test_partial_route_keeps_the_destination_and_publishes_the_known_prefix(self):
        explorer, navigation, _, _ = self.explorer(position=(6.5, 64., .5))
        explorer.tick(None, 2_000_000_000)
        navigation.replace_goal.assert_not_called()
        advice = navigation.update_route_advice.call_args.kwargs
        self.assertFalse(advice["reaches_destination"])
        self.assertEqual(advice["points"][-1], (9.5, 64., .5))

    def test_complete_goal_route_is_published_under_the_same_destination(self):
        explorer, navigation, _, _ = self.explorer(goal_reachable=True)
        explorer.tick(None, 2_000_000_000)
        self.assertEqual(explorer._decisions._current, 'G')
        navigation.replace_goal.assert_not_called()
        advice = navigation.update_route_advice.call_args.kwargs
        self.assertTrue(advice["reaches_destination"])
        self.assertEqual(advice["points"][-1], (15.5, 64., .5))


def _look_runtime(position, *, yaw=0., pitch=0., episode="look-episode", sequence=20):
    scope = "0" * 32
    source = IntentSourceV1(scope, episode, 0, 1, f"ordered/{scope}/0/1")
    own = SimpleNamespace(position=Vec3V0(*position), yaw_degrees=yaw,
                          pitch_degrees=pitch, eye_height_blocks=1.62)
    return SimpleNamespace(
        observation=SimpleNamespace(episode_id=episode, sequence_id=sequence,
                                    self_state=SimpleNamespace(value=own)),
        register_ordered_source=Mock(return_value=source), cancel_source=Mock(),
        unregister_ordered_source=Mock(), control_frame=Mock(return_value=None),
    )


class ExplorationLookTests(unittest.TestCase):
    def moving_explorer(self, *, position=(.5, 64., .5), yaw=0., pitch=0.,
                        goal_reachable=False):
        explorer, navigation, current, _ = ExplorationHoldTests().explorer(
            position=position, goal_reachable=goal_reachable)
        navigation.session.ingest.return_value.body.pitch_radians = math.radians(pitch)
        navigation.runtime = _look_runtime(position, yaw=yaw, pitch=pitch)
        navigation.session.current_action_requires_route_look = Mock(return_value=False)
        navigation.prepare_proposals = Mock(return_value=())
        navigation.prepared_proposal = SimpleNamespace(caller_look_accepted=True)
        navigation.adopt_result = Mock()
        navigation.tick = Mock()
        explorer._control = ExplorationDriver._control.__get__(explorer)
        return explorer, navigation, current

    def test_answered_point_looks_level_instead_of_at_its_feet(self):
        explorer, navigation, _ = self.moving_explorer(goal_reachable=True)
        explorer.tick(None, 2_000_000_000)
        look = navigation.runtime.control_frame.call_args.kwargs["proposals"][0].intents[0].intent.look
        self.assertLessEqual(abs(look.pitch_delta_degrees), 5.)

    def test_within_one_block_keeps_yaw_and_levels_pitch(self):
        explorer, navigation, current = self.moving_explorer(
            position=(9.1, 64., .5), yaw=90., pitch=25.)
        aim = explorer._look_target((), target=(9.5, 64., .5))
        explorer._control(None, 2_000_000_000, aim)
        look = navigation.runtime.control_frame.call_args.kwargs["proposals"][0].intents[0].intent.look
        self.assertAlmostEqual(look.yaw_delta_degrees, 0.)
        self.assertAlmostEqual(look.pitch_delta_degrees, -25.)

    def information_explorer(self, *, already_waiting):
        world, missing = _known_endpoints_with_unknown_gap()
        start, goal = _nodes(world, (-1, 1))
        initial = frame(world, 0, start.position)
        initial = replace(initial,
            body=replace(initial.body, yaw_radians=math.radians(90.)),
            air_query_results=(AirQueryResultV3(missing, "outside_view"),))
        profiles = NavigationSessionProfiles.load(CONFIG)
        session = NavigationSession("exploration-information-test", profiles,
                                    planner_worker=_InlinePlanner(),
                                    clock_ns=lambda: 1_000_000_000)
        self.addCleanup(session.close_resources_only)
        source = _source()
        session.bind_source(source)
        session.start(SurfacePlanningRequest(
            1, "information-request", "information-goal", 1, world.session.value,
            start.node_id, goal.node_id, goal_state=_goal(goal.position)), initial)
        if already_waiting:
            session.propose(initial, None, 2_000_000_000)
        runtime = _look_runtime(start.position, yaw=90., episode=source.episode_id,
                                sequence=initial.body.sequence_id)

        class Navigation:
            goal_revision = 1
            has_prepared_frame = False

            def __init__(self):
                self.goal = _goal(goal.position)
                self.runtime = runtime
                self.session = session
                self.conditioned = []
                self.proposal = None

            @property
            def prepared_proposal(self):
                return self.proposal

            def prepare_proposals(self, deadline, *, conditioned_look=None,
                                  conditioned_look_priority="required"):
                self.conditioned.append(conditioned_look)
                self.proposal = session.propose(
                    initial, None, deadline,
                    conditioned_yaw_delta_degrees=(None if conditioned_look is None
                                                   else conditioned_look.intent.look.yaw_delta_degrees),
                    conditioned_look_intent_id=(None if conditioned_look is None
                                               else conditioned_look.intent.intent_id),
                    conditioned_look_priority=conditioned_look_priority)
                self.has_prepared_frame = True
                return (self.proposal.control_frame,)

            def discard_prepared(self):
                session.discard_prepared_proposal(self.proposal, initial)
                self.has_prepared_frame = False

            def adopt_result(self, result):
                self.has_prepared_frame = False

            def tick(self, profile, deadline):
                proposals = self.prepare_proposals(deadline)
                self.adopt_result(None)
                return proposals

            def advance_prepared(self, profile, *, proposals):
                self.adopt_result(None)
                return proposals

        navigation = Navigation()
        explorer = ExplorationDriver(navigation, task_id="information-task",
                                     goal_id="information-goal", goal=_goal(goal.position),
                                     profiles=profiles, clock_ns=lambda: 1_000_000_000)
        return explorer, navigation

    def assertInformationLook(self, navigation):
        looks = [envelope.intent for envelope in navigation.proposal.control_frame.intents
                 if envelope.intent.look is not None]
        self.assertTrue(looks, "导航的实际补看被conditioned look抑制")
        self.assertTrue(all(intent.priority is ActionPriorityV0.BEHAVIOR for intent in looks))

    def test_information_wait_yields_to_navigation_information_look(self):
        explorer, navigation = self.information_explorer(already_waiting=True)
        explorer._control(None, 2_000_000_000, (2.5, 1., .5))
        self.assertIsNone(navigation.conditioned[-1])
        navigation.runtime.control_frame.assert_not_called()
        self.assertInformationLook(navigation)

    def test_wait_entered_during_prepare_uses_that_single_prepared_information_look(self):
        explorer, navigation = self.information_explorer(already_waiting=False)
        explorer._control(None, 2_000_000_000, (2.5, 1., .5))
        self.assertEqual(len(navigation.conditioned), 1)
        self.assertIsNotNone(navigation.conditioned[0])
        self.assertFalse(navigation.prepared_proposal.caller_look_accepted)
        self.assertIsNone(explorer._look_source)
        navigation.runtime.control_frame.assert_not_called()
        self.assertInformationLook(navigation)


class ExplorationReentryTests(unittest.TestCase):
    def test_missing_start_cells_are_requested_even_without_a_frontier_node(self):
        explorer, navigation, _, _ = ExplorationHoldTests().explorer()
        navigation.runtime = _look_runtime((.5, 64., .5))
        adapter = SimpleNamespace(air_request=Mock(side_effect=lambda cells, **kw:
            (ObservationRequestV3("navigation_v1", tuple(cells)), ())))
        navigation.runtime.navigation_observation_adapter = adapter
        navigation.set_parent_air_positions = Mock()
        view = SimpleNamespace(questions=(), start_missing=((0, 64, 1),), missing=())
        current = navigation.session.ingest.return_value
        current.world.cell = lambda p: SimpleNamespace(knowledge=CellKnowledge.UNKNOWN)
        explorer._decisions._view = view
        ExplorationDriver._request_air(explorer, current, view)
        self.assertIn((0, 64, 1), navigation.set_parent_air_positions.call_args.args[0])

    def goal_failure(self, change):
        explorer, navigation, _, _ = ExplorationHoldTests().explorer(goal_reachable=True)
        explorer.tick(None, 2_000_000_000)
        self.assertTrue(navigation.update_route_advice.call_args.kwargs["reaches_destination"])
        current = navigation.session.ingest.return_value
        navigation.session.report.terminal = True
        navigation.session.report.reason = "fixture_goal_failure"
        if change == "world":
            current.world.geometry_revision += 1
        elif change == "body":
            current.body.position = (1.5, 64., .5)
        navigation.source = object()

        def release(reason):
            navigation.source = None
            return True

        navigation.release = Mock(side_effect=release)
        navigation.session.same_task_continuation_evidence = Mock(return_value=object())
        successor_session = SimpleNamespace(
            ingest=Mock(return_value=current),
            report=SimpleNamespace(session_id="reentry-successor", terminal=False,
                                   observed_goal_status=None, state=NavigationSessionState.EXECUTING))
        navigation.session.rebuild_same_task = Mock(return_value=successor_session)
        successor = SimpleNamespace(runtime=navigation.runtime, session=successor_session,
                                    start=Mock(), source=object())
        return explorer, navigation, successor, current

    def test_goal_failure_with_new_geometry_can_resume_same_task(self):
        explorer, navigation, successor, current = self.goal_failure("world")
        with patch("mc2p.skills.exploration_driver.RuntimeNavigationDriver", return_value=successor):
            explorer._continue_failed_subgoal(current, None, 2_000_000_000)
        self.assertIs(explorer.navigation, successor)
        self.assertEqual(explorer._generation, 1)
        navigation.session.rebuild_same_task.assert_called_once()
        successor.start.assert_called_once()

    def test_goal_failure_in_a_different_body_cell_can_resume_same_task(self):
        explorer, navigation, successor, current = self.goal_failure("body")
        with patch("mc2p.skills.exploration_driver.RuntimeNavigationDriver", return_value=successor):
            explorer._continue_failed_subgoal(current, None, 2_000_000_000)
        self.assertIs(explorer.navigation, successor)
        self.assertEqual(explorer._generation, 1)

    def test_successor_failure_in_unchanged_context_does_not_issue_another_successor(self):
        explorer, navigation, successor, current = self.goal_failure("body")
        deadline = 2_000_000_000
        with patch("mc2p.skills.exploration_driver.RuntimeNavigationDriver", return_value=successor):
            explorer._continue_failed_subgoal(current, None, deadline)
        successor.session.report.terminal = True
        successor.session.report.reason = "navigation_internal_contract_failure"
        successor.session.same_task_continuation_evidence = Mock(return_value=None)
        successor.source = None
        successor.release = Mock(return_value=True)
        explorer.tick(None, deadline)
        self.assertEqual((explorer.state.value, explorer.reason),
                         ("failed", "navigation_internal_contract_failure"))
        self.assertEqual(explorer._generation, 1)
        successor.session.same_task_continuation_evidence.assert_not_called()

    def test_goal_failure_without_new_geometry_or_body_cell_does_not_retry(self):
        explorer, navigation, _, _ = self.goal_failure(None)
        for _ in range(5):
            explorer.tick(None, 2_000_000_000)
        self.assertEqual((explorer.state.value, explorer.reason),
                         ("failed", "fixture_goal_failure"))
        navigation.session.same_task_continuation_evidence.assert_not_called()
        navigation.session.rebuild_same_task.assert_not_called()


class _TestDelayedPlanner(DelayedPlanner):
    def submit_surface_snapshot(self, *args, **kwargs):
        with deterministic_planning_clock():
            return super().submit_surface_snapshot(*args, **kwargs)


class _LiveExploration:
    """真实 Runtime；同一实例在探索释放后接普通导航，不预装地图。"""
    def __init__(self, scene, start, goal, *, planner_factory=InlinePlannerWorker):
        class Halo(NativeVisionBackend):
            def _build_truth(self):
                super()._build_truth()
                complete_truth_halo(self)

        self.clock = [100_000_000]
        self.backend = Halo(self.clock, Scene(dict(scene.solids), scene.volume).with_floor(), start)
        self.runtime = PlayerRuntimeV1(self.backend, _RecordingTrace(), lambda: self.clock[0])
        reset = self.runtime.reset(ResetRequestV0("reset-reuse", self.backend.episode, "test", 1,
                                                 10_000_000_000))
        if not reset.succeeded:
            raise AssertionError("native runtime reset failed")
        self.profiles = NavigationSessionProfiles.load(CONFIG)
        self.sessions = []
        self.planner, self.motion, session = self.new_session("exploration-reuse", planner_factory)
        navigation = RuntimeNavigationDriver(self.runtime, session, clock_ns=lambda: self.clock[0])
        self.explorer = ExplorationDriver(navigation, task_id="reuse-exploration-task", goal_id="goal",
                                          goal=_goal(goal), profiles=self.profiles,
                                          search_worker=DeterministicExplorationSearchWorker(),
                                          clock_ns=lambda: self.clock[0])
        self.explorer.start(self.clock[0])

    def new_session(self, name, planner_factory=InlinePlannerWorker):
        planner, motion = planner_factory(), LatencyMotionWorker()
        session = NavigationSession(name, self.profiles, planner_worker=planner,
                                    motion_worker=motion, planning_margin_cells=1,
                                    clock_ns=lambda: self.clock[0])
        inbox = session._motion_result_inbox
        drain = inbox.drain_once

        def fixture_drain(worker, sequence):
            inbox.attach_worker(worker)
            if not inbox.wait_for_receiver(timeout=10.):
                raise AssertionError("motion receiver failed fixture delivery barrier")
            return drain(worker, sequence)

        inbox.drain_once = fixture_drain
        self.sessions.append(session)
        return planner, motion, session

    def step(self, controller, *, planner=None, motion=None):
        planner = self.planner if planner is None else planner
        motion = self.motion if motion is None else motion
        before = self.backend.movement_tick
        motion.observe_simulated_movement_tick(before)
        if hasattr(planner, "begin_propose"):
            planner.begin_propose()
        result = controller.tick(BehaviorProfileV0(), self.clock[0] + 500_000_000)
        if self.backend.movement_tick == before:
            self.backend.free_tick()
        return result

    def close(self):
        self.explorer.close()
        latest = self.explorer.navigation.session
        if latest not in self.sessions:
            self.sessions.append(latest)
        for session in self.sessions:
            session.close()
        self.runtime.close()


class ExplorationReleaseTests(unittest.TestCase):
    def test_satisfied_observation_without_stable_task_demand_does_not_arrive(self):
        explorer, navigation, _ = ExplorationLookTests().moving_explorer(goal_reachable=True)
        navigation.goal_revision = 2
        navigation.session.diagnostics = SimpleNamespace(goal_revision=2)
        navigation.session.report.observed_goal_status = ObservedGoalStatus.SATISFIED
        navigation.session.goal_stably_satisfied = False
        explorer.tick(None, 2_000_000_000)
        self.assertNotEqual(explorer.state.value, "arrived")

    def fixture(self, geometry, **kwargs):
        live = _LiveExploration(*geometry, **kwargs)
        self.addCleanup(live.close)
        return live

    def finish_exploration(self, live, *, limit=1000):
        for _ in range(limit):
            live.step(live.explorer)
            if live.explorer.state.value not in {"ready", "exploring"}:
                break
        self.assertNotIn(live.explorer.state.value, {"ready", "exploring"})
        for _ in range(100):
            if live.explorer.released:
                break
            live.step(live.explorer)
        self.assertTrue(live.explorer.released)

    def ordinary_navigation_after_release(self, live, target):
        self.assertTrue(live.explorer.released)
        self.assertIsNone(live.explorer.navigation.source)
        self.assertEqual(live.runtime.ordered_source_stats["active_sources"], 0)
        live.explorer.navigation.session.close()
        planner, motion, session = live.new_session("normal-after-exploration")
        navigation = RuntimeNavigationDriver(live.runtime, session, clock_ns=lambda: live.clock[0])
        navigation.start("normal-goal", 1, _goal(target), live.clock[0], task_id="normal-task")
        self.assertNotIn(navigation.state.value, {"failed", "cancelled"}, navigation.reason)
        for _ in range(800):
            if session.report.terminal and navigation.release("normal_task_complete"):
                break
            live.step(navigation, planner=planner, motion=motion)
            if navigation.source is None:
                break
        self.assertEqual(navigation.state.value, "success")
        self.assertIsNone(navigation.source)
        self.assertEqual(live.runtime.ordered_source_stats["active_sources"], 0)

    def test_arrived_releases_sources_and_same_runtime_runs_normal_navigation(self):
        geometry = _corner()
        live = self.fixture(geometry)
        self.finish_exploration(live)
        self.assertEqual(live.explorer.state.value, "arrived")
        self.ordinary_navigation_after_release(live, geometry[1])

    def test_no_route_releases_sources_and_same_runtime_runs_normal_navigation(self):
        geometry = _passage({(x, z) for x in range(4) for z in range(4)},
                            (1.5, 64., 1.5), (7.5, 64., 1.5))
        live = self.fixture(geometry)
        self.finish_exploration(live)
        self.assertEqual((live.explorer.state.value, live.explorer.reason),
                         ("no_route", "no_route_within_complete_scope"))
        seed_memory(live.runtime, live.backend.scene)
        self.ordinary_navigation_after_release(live, geometry[1])

    def test_mid_route_stop_is_idempotent_and_same_runtime_runs_normal_navigation(self):
        geometry = _corner()
        live = self.fixture(geometry)
        for _ in range(35):
            live.step(live.explorer)
        live.explorer.stop("caller_stopped")
        live.explorer.stop("caller_stopped")
        for _ in range(100):
            if live.explorer.released:
                break
            live.step(live.explorer)
        self.assertTrue(live.explorer.released)
        self.assertEqual(live.explorer.reason, "caller_stopped")
        self.ordinary_navigation_after_release(live, geometry[1])

    def test_withdraw_after_first_and_successor_lose_arbitration_keeps_moving(self):
        live = self.fixture(open_yard_scene(16))
        nav = live.explorer.navigation
        session = nav.session
        seed_memory(live.runtime, live.backend.scene)
        deadline = live.clock[0] + 500_000_000
        live.runtime.control_frame(nav._task(deadline), BehaviorProfileV0(), deadline)
        source = live.runtime.register_ordered_source("competing-movement")

        def lose_movement(sequence, *, successor):
            live.motion.observe_simulated_movement_tick(live.backend.movement_tick)
            deadline = live.clock[0] + 500_000_000
            proposals = nav.prepare_proposals(deadline)
            self.assertEqual(session._supervisor.has_pending_route, successor)
            proposal = nav._prepared_proposal
            self.assertTrue(proposal.route_decision.movement.forward)
            observation = live.runtime.observation
            intent_id = ordered_intent_id(source, sequence)
            competitor = ControlFrameProposalV1((OrderedIntentV1(
                source, sequence, ActionIntentV1(
                    intent_id, source.source_id, observation.episode_id,
                    observation.sequence_id, ActionPriorityV0.SAFETY,
                    live.clock[0], deadline, movement=MovementV1(), valid_for_ticks=1,
                ),
            ),))
            result = live.runtime.control_frame(nav._task(deadline), BehaviorProfileV0(),
                                               deadline, proposals=(*proposals, competitor))
            self.assertIn(("movement", intent_id), result.decision.selected_intents)
            nav.adopt_result(result)
            live.runtime.cancel_source(source.source_id)

        def withdraw_and_advance(version):
            self.assertTrue(nav.update_route_advice("goal", 1, route_version=version,
                                                   points=(), reaches_destination=False))
            before = live.backend.state.position[2]
            next_tick = live.backend.movement_tick + 1
            result = live.step(nav)
            self.assertEqual(live.backend.movement_tick, next_tick)
            self.assertTrue(result.decision.action.movement.forward,
                            (session.report.state, session.report.reason,
                             result.report.phase, result.decision.selected_intents,
                             result.decision.action.movement))
            self.assertGreater(live.backend.state.position[2], before)
            self.assertFalse(session.report.terminal)

        start = live.backend.state.position
        first = (start, (start[0], start[1], start[2] + 2.))
        self.assertTrue(nav.update_route_advice("goal", 1, route_version=1,
                                               points=first, reaches_destination=False))
        lose_movement(1, successor=False)
        self.assertEqual(live.backend.state.position, start)
        withdraw_and_advance(2)

        current = live.backend.state.position
        second = (current, (current[0] + .8, current[1], current[2] + 1.5))
        self.assertTrue(nav.update_route_advice("goal", 1, route_version=3,
                                               points=second, reaches_destination=False))
        lose_movement(2, successor=True)
        self.assertFalse(session._supervisor.has_pending_route)
        withdraw_and_advance(4)

    def test_restoring_an_unrelated_source_keeps_advice_and_incumbent_without_planning(self):
        from scripts.exploration_gauge import load_scene

        scene, start, goal, *_ = load_scene("maze_03_pits")
        live = self.fixture((scene, start, goal),
                            planner_factory=lambda: _TestDelayedPlanner(default_delay=12))
        explorer = live.explorer
        decisions = explorer._decisions
        session = explorer.navigation.session
        source = (1000, 1000, 64, 0)
        decisions._excluded[source] = ((1000, 64, 1000),)
        for _ in range(400):
            live.step(explorer)
            progress = session.route_advice_progress
            if (progress is not None and progress.accepted_version
                    and decisions._last_submission is not None
                    and decisions._last_submission.reaches_destination and session.active_route is not None):
                break
        else:
            self.fail("complete advice never kept a proved prefix")
        version = progress.version
        route = session.active_route
        self.assertTrue(decisions._last_submission.reaches_destination)
        self.assertNotEqual(decisions._route_source, source)
        x, y, z = live.backend.state.position
        support = (math.floor(x), math.floor(y) - 1, math.floor(z))
        observed = live.runtime.navigation_observation_adapter.latest_frame
        self.assertIs(observed.world.cell(support).knowledge, CellKnowledge.BLOCK)
        decisions._excluded[source] = (support,)
        with patch.object(decisions._search.worker, "poll", return_value=None):
            live.step(explorer)

        self.assertEqual(decisions.exclusion_events[-1]["kind"], "restored")
        self.assertIsNone(decisions._search._route)
        self.assertEqual(session.route_advice_progress.version, version)
        self.assertFalse(session.planning_in_progress)
        self.assertIs(session.active_route, route)
        self.assertGreater(math.dist((x, z), (live.backend.state.position[0],
                                              live.backend.state.position[2])), .01)

    def test_maze_three_arrival_remains_satisfied_through_release(self):
        live = self.fixture(maze_scene("maze_03"),
                            planner_factory=lambda: _TestDelayedPlanner(default_delay=1))
        for _ in range(1000):
            live.step(live.explorer)
            if live.explorer.state.value == "arrived":
                break
        self.assertEqual(live.explorer.state.value, "arrived")
        for _ in range(10):
            speed = math.hypot(live.backend.state.velocity_blocks_per_tick[0],
                               live.backend.state.velocity_blocks_per_tick[2]) * 20.
            self.assertLessEqual(speed, live.explorer.goal.maximum_terminal_speed_blocks_per_second)
            self.assertEqual(live.explorer.navigation.session.report.observed_goal_status.value,
                             "satisfied")
            live.step(live.explorer)
        self.assertTrue(live.explorer.released)


def _pushed_exploration_case(*, known_landing):
    """在新观测写入 actor 前检查推后所在格，避免靠场景名称猜是否已知。"""
    push_tick = 35 if known_landing else 30
    # The unknown landing must stay beyond the cells seen before this push.
    impulse = (0., 0., -1.) if known_landing else (24., 0., 0.)
    actors, diagnostics = [], []
    start_explorer = ExplorationDriver.start

    def capture_explorer(explorer, now):
        start_explorer(explorer, now)
        actors.append(explorer)

    class RecordingNative(NativeVisionBackend):
        def observation(self, **kwargs):
            if actors and not diagnostics and self.movement_tick == push_tick + 1:
                world = actors[0].navigation.runtime.navigation_observation_adapter.latest_frame.world
                x, y, z = (math.floor(value) for value in self.state.position)
                cells = ((x, y - 1, z), (x, y, z), (x, y + 1, z))
                diagnostics.append(dict(tick=self.movement_tick, position=self.state.position,
                                        on_ground=self.state.on_ground, cells=cells,
                                        before_observation=[world.cell(cell).knowledge.value
                                                            for cell in cells]))
            return super().observation(**kwargs)

    if known_landing:
        inside = {(x, z) for x in (0, 1) for z in range(40)}
        geometry = _passage(inside, (.5, 64., 1.5), (.5, 64., 38.5))
    else:
        geometry = open_yard_scene(64)
    with patch.object(ExplorationDriver, "start", capture_explorer):
        result = run_exploration(*geometry,
                                 backend_factory=RecordingNative,
                                 perturbations=Perturbations(impulses={push_tick: impulse}))
    return result, diagnostics


class ExplorationPushTests(unittest.TestCase):
    def check_push(self, known_landing):
        result, diagnostics = _pushed_exploration_case(known_landing=known_landing)
        self.assertTrue(diagnostics, "未记录推后观测进入导航世界前的格子状态")
        sample = diagnostics[0]
        self.assertTrue(sample["on_ground"])
        if known_landing:
            self.assertNotIn("unknown", sample["before_observation"])
        else:
            self.assertIn("unknown", sample["before_observation"])
        self.assertTrue(any(row.get("applied_impulses") for row in result.trace),
                        "推力必须实际进入模拟运动")
        self.assertIn(result.result, {"arrived", "failed", "no_route"}, result.reason)
        self.assertNotEqual(result.reason, "max_ticks_reached")
        self.assertTrue(result.trace[-1]["released"])
        return result, sample

    def test_push_to_previously_known_cells_has_an_explicit_result(self):
        self.check_push(True)

    def test_push_to_previously_unknown_cells_has_an_explicit_result(self):
        self.check_push(False)


if __name__ == "__main__":
    unittest.main()
