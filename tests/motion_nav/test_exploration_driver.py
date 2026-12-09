"""T190：真实视觉和正式控制帧下的探索行为、接续与边界。"""
from __future__ import annotations

from collections import deque
import math
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from mc2p.contracts import observation_v3
from mc2p.contracts.observation_request_v3 import ObservationRequestV3
from mc2p.motion_nav.body_control import StopCause
from mc2p.motion_nav.navigation_handoff import HandoffDestination
from mc2p.motion_nav.navigation_session import NavigationSession, NavigationSessionProfiles
from mc2p.motion_nav.planning_coordinator import PlanningCoordinator
from mc2p.motion_nav.retry_ledger import (
    RecoveryFinishEvidence, RecoveryFinishKind, RecoveryIdentity,
    RecoveryLimitStatus, RetryCause,
)
from mc2p.motion_nav.runtime_adapter import NavigationObservationAdapter
from mc2p.motion_nav.support_surfaces import SurfaceNodeId
from mc2p.skills.exploration_driver import ExplorationDriver
from mc2p.skills.navigation_session_driver import RuntimeNavigationDriver
from tests.sim.backend import Scene
from tests.sim.explore_runner import run_exploration
from tests.sim.exploration_search_worker import DeterministicExplorationSearchWorker
from tests.sim.maze_scenes import (
    DEAD_END_EXIT_CANDIDATE, DEAD_END_FORWARD_CANDIDATE,
    dead_end_scene, maze_scene,
)
from tests.sim.native_vision import NativeVisionBackend
from tests.sim.runner import InlinePlannerWorker



STONE = "minecraft:stone"


def _passage(inside, start, goal):
    walls = {(x + dx, z + dz) for x, z in inside
             for dx in (-1, 0, 1) for dz in (-1, 0, 1)} - inside
    solids = {(x, y, z): STONE for x, z in walls for y in range(64, 67)}
    cells = inside | walls
    scene = Scene(solids, ((min(x for x, _ in cells), max(x for x, _ in cells)),
                           (63, 70),
                           (min(z for _, z in cells), max(z for _, z in cells))))
    return scene, start, goal


def _corner():
    inside = ({(x, z) for x in (0, 1) for z in range(20)}
              | {(x, z) for x in range(22) for z in (18, 19)})
    return _passage(inside, (.5, 64., 1.5), (20.5, 64., 18.5))


def _fail_once_with_active_route(before_failure=lambda _: None):
    """Inject the planner's terminal outcome after actual route advice takes control."""
    original = ExplorationDriver.tick
    injected = []

    def tick(driver, *args, **kwargs):
        session = driver.navigation.session
        if not injected and session.active_route is not None:
            injected.append(session)
            before_failure(session)
            session._request_ending(HandoffDestination.FAIL, StopCause.MOTION_UNSOLVABLE,
                                    "planning_scope_too_small")
        return original(driver, *args, **kwargs)

    return tick, injected


class ExplorationDriverTests(unittest.TestCase):
    def assertArrived(self, result):
        self.assertEqual((result.result, result.reason), ("arrived", "arrived"))
        self.assertIsNotNone(result.arrival_tick)
        self.assertIsNotNone(result.driver_arrival_tick)

    def assertNoRepeatedQuestionSignature(self, result):
        signatures = set()
        previous_target = None
        for event in result.exploration_targets:
            if event["status"] != "selected" or not event["missing"]:
                continue
            target = event["source"]
            questions = tuple(sorted(event["missing"]))
            signature = (target, questions)
            # Advice versions retain the same frontier visit. Leaving it and
            # returning must still provide a changed question signature.
            if target != previous_target:
                self.assertNotIn(signature, signatures, event)
            signatures.add(signature)
            previous_target = target
        self.assertTrue(signatures)

    def test_corner_arrives_without_pause_or_oracle_map(self):
        # Formal vision enters every visible air cell into the map each frame
        # (gauges and Fabric T214). Without it the corner's forward candidate
        # waits on four visible but unrequested air cells (D168, T321).
        with patch.object(observation_v3, "SIM_FULL_VIEW_AIR", True), \
                patch.object(NavigationObservationAdapter, "seed_test_oracle_memory",
                             side_effect=AssertionError("exploration used TEST_ORACLE")):
            result = run_exploration(*_corner(), backend_factory=NativeVisionBackend)
        self.assertArrived(result)
        self.assertEqual(result.stalls, [])
        self.assertTrue(all("test_oracle" not in str(row.get("world_sources", ())).lower()
                            for row in result.trace))

    def test_dead_end_enters_twelve_blocks_returns_and_arrives(self):
        scene, start, goal = dead_end_scene()
        # 从实际完整石块布局计算两支候选的最短路程，保证不是编号平局。
        origin = (math.floor(start[0]), math.floor(start[2]))
        distances, pending = {origin: 0}, deque([origin])
        while pending:
            x, z = pending.popleft()
            for dx, dz in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                cell = x + dx, z + dz
                if (cell in distances or (cell[0], 63, cell[1]) not in scene.solids
                        or any((cell[0], y, cell[1]) in scene.solids for y in (64, 65))):
                    continue
                distances[cell] = distances[(x, z)] + 1
                pending.append(cell)
        scores = [distances[(math.floor(p[0]), math.floor(p[2]))]
                  + math.hypot(p[0] - goal[0], p[2] - goal[2])
                  for p in (DEAD_END_FORWARD_CANDIDATE, DEAD_END_EXIT_CANDIDATE)]
        self.assertLess(scores[0], scores[1])
        result = run_exploration(scene, start, goal, backend_factory=NativeVisionBackend)
        self.assertArrived(result)
        # 岔口占 z=6..8；死路在 z<26，终点走廊在 z=30..32。
        deep = [row for row in result.trace
                if 20. <= row["position"][2] < 26. and row["position"][0] >= 0.]
        self.assertTrue(deep, "没有沿死路走进岔口后至少12格")
        deepest_tick = max(deep, key=lambda row: row["position"][2])["movement_tick"]
        returned = [row for row in result.trace if row["movement_tick"] > deepest_tick
                    and row["position"][2] < 8. and 0. <= row["position"][0] <= 2.]
        self.assertTrue(returned, "没有反向越过岔口")
        self.assertNoRepeatedQuestionSignature(result)

    def test_fully_sealed_goal_reports_no_route_without_wall_loop(self):
        scene, start, _ = _passage({(x, z) for x in range(4) for z in range(4)},
                                   (1.5, 64., 1.5), (1.5, 64., 1.5))
        result = run_exploration(scene, start, (7.5, 64., 1.5),
                                 backend_factory=NativeVisionBackend, max_ticks=200)
        self.assertEqual((result.result, result.reason), ("no_route", "no_route_within_complete_scope"))
        self.assertEqual(result.collision_frames, 0)
        self.assertLess(result.total_ticks, 200)

    def test_maze_01_inline_planner_arrives_and_never_repeats_signature(self):
        result = run_exploration(*maze_scene("maze_01"),
                                 planner_factory=InlinePlannerWorker,
                                 backend_factory=NativeVisionBackend)
        self.assertArrived(result)
        self.assertNoRepeatedQuestionSignature(result)

    def test_delayed_planning_preserves_destination_across_advice_versions(self):
        class DelayedSearch(DeterministicExplorationSearchWorker):
            def submit(self, task, world, changed_cells=None):
                submitted = super().submit(task, world, changed_cells)
                if submitted:
                    self._due_tick = task.body.movement_tick_id + 5
                return submitted

        search = DelayedSearch()
        self.addCleanup(search.close)
        result = run_exploration(*maze_scene("maze_06"), search_worker=search,
                                 backend_factory=NativeVisionBackend)
        self.assertArrived(result)
        self.assertTrue(search.delivery_ages)
        self.assertEqual(set(search.delivery_ages), {5})
        pending_frames = [row for row in result.trace if row["search_pending"]]
        self.assertTrue(pending_frames)
        self.assertEqual({row["goal_revision"] for row in pending_frames}, {1})
        versions = {row["route_advice_version"] for row in pending_frames
                    if row["route_advice_version"] is not None}
        self.assertGreater(len(versions), 1)
        self.assertEqual(result.submissions, [])

    def test_route_bounds_without_hint_keeps_old_extents_and_hint_expands_both_branches(self):
        profiles = NavigationSessionProfiles.load(Path("config/motion-navigation"))
        owner = SimpleNamespace(capabilities=profiles, _planning_scope_expanded=False,
                                _planning_margin=1)
        request = SimpleNamespace(start=SurfaceNodeId(-2, 0, 64, 0),
                                  goal=SurfaceNodeId(3, 8, 67, 0), scope_columns=None)
        bounds = PlanningCoordinator._route_bounds(owner, request)
        self.assertEqual((bounds.min_x, bounds.max_x, bounds.min_z, bounds.max_z),
                         (-3, 4, -1, 9))
        request.scope_columns = (-12, 18, -15, 25)
        hinted = PlanningCoordinator._route_bounds(owner, request)
        self.assertEqual((hinted.min_x, hinted.max_x, hinted.min_z, hinted.max_z),
                         (-13, 19, -16, 26))
        self.assertEqual((hinted.min_feet_y, hinted.max_feet_y), (64, 67))
        owner._planning_scope_expanded = True
        request.scope_columns = None
        expanded = PlanningCoordinator._route_bounds(owner, request)
        self.assertEqual((expanded.min_x, expanded.max_x, expanded.min_z, expanded.max_z),
                         (-10, 11, -8, 16))
        margin = -2 - expanded.min_x
        request.scope_columns = (-12, 18, -15, 25)
        hinted = PlanningCoordinator._route_bounds(owner, request)
        self.assertEqual((hinted.min_x, hinted.max_x, hinted.min_z, hinted.max_z),
                         (-12-margin, 18+margin, -15-margin, 25+margin))
        self.assertEqual((hinted.min_feet_y, hinted.max_feet_y),
                         (expanded.min_feet_y, expanded.max_feet_y))

    def test_parent_air_preserves_all_session_cells_and_caps_total(self):
        session_cells = tuple((i, 64, 0) for i in range(110))
        parent_cells = tuple((i, 64, 1) for i in reversed(range(128)))
        driver = RuntimeNavigationDriver.__new__(RuntimeNavigationDriver)
        driver.session = SimpleNamespace(observation_request=lambda: ObservationRequestV3(
            "navigation_v1", session_cells))
        driver._observation_request = ObservationRequestV3("navigation_v1")
        driver._parent_air_positions = None
        before = driver._current_observation_request()
        self.assertEqual(before.air_positions, session_cells)
        driver.set_parent_air_positions(parent_cells)
        request = driver._current_observation_request()
        self.assertEqual(len(request.air_positions), 128)
        self.assertTrue(set(session_cells).issubset(request.air_positions))
        self.assertEqual(set(request.air_positions) - set(session_cells), set(parent_cells[:18]))

    def test_parent_air_without_setter_keeps_existing_request(self):
        driver = RuntimeNavigationDriver.__new__(RuntimeNavigationDriver)
        driver.session = SimpleNamespace(observation_request=lambda: ObservationRequestV3(
            "navigation_v1", ((2, 64, 0),)))
        driver._observation_request = ObservationRequestV3("navigation_v1", ((1, 64, 0),))
        driver._parent_air_positions = None
        self.assertEqual(driver._current_observation_request().air_positions,
                         ((1, 64, 0), (2, 64, 0)))

    def test_failed_plan_rebuilds_same_task_and_arrives_after_body_release(self):
        tick, injected = _fail_once_with_active_route()
        continuations = []
        rebuild = NavigationSession.rebuild_same_task

        def record_rebuild(session, session_id, evidence):
            self.assertIsNone(session._source, "身体责任释放前发生接续")
            successor = rebuild(session, session_id, evidence)
            self.assertIs(successor._retry_ledger, evidence.retry_ledger)
            self.assertIs(successor._risk_ledger, evidence.risk_ledger)
            continuations.append((session, successor))
            return successor

        with patch.object(NavigationSession, "rebuild_same_task", record_rebuild), \
                patch.object(ExplorationDriver, "tick", tick):
            result = run_exploration(*_corner(), backend_factory=NativeVisionBackend)
        self.assertEqual(len(injected), 1)
        self.assertEqual([session for session, _ in continuations], injected)
        self.assertArrived(result)
        self.assertEqual({row["goal_revision"] for row in result.trace
                          if row["goal_revision"] is not None}, {1})

    def test_exhausted_task_cannot_issue_continuation_and_exploration_fails(self):
        original = NavigationSession.same_task_continuation_evidence
        checks = []

        def exhaust(session):
            ledger = session._retry_ledger
            # 正式 begin/finish 接口耗尽共享任务额度，不伪造 evidence=None。
            for generation in range(1000, 1014):
                identity = RecoveryIdentity(generation, f"fixture-budget-{generation}")
                verdict = ledger.begin_recovery(identity, RetryCause.PLANNING).status
                if verdict is not RecoveryLimitStatus.ALLOWED:
                    break
                ledger.finish_recovery(identity, RecoveryFinishEvidence(
                    RecoveryFinishKind.SAFE_RELEASE))
            self.assertIsNot(ledger.current_limit_status(), RecoveryLimitStatus.ALLOWED)

        def check(session):
            evidence = original(session)
            checks.append((session._retry_ledger.current_limit_status(), evidence))
            return evidence

        tick, injected = _fail_once_with_active_route(exhaust)
        with patch.object(ExplorationDriver, "tick", tick), \
                patch.object(NavigationSession, "same_task_continuation_evidence", check):
            result = run_exploration(*_corner(), backend_factory=NativeVisionBackend)
        self.assertEqual(len(injected), 1)
        self.assertTrue(checks)
        self.assertTrue(all(status is not RecoveryLimitStatus.ALLOWED and token is None
                            for status, token in checks))
        self.assertEqual((result.result, result.reason),
                         ("failed", "navigation_task_continuation_unavailable"))



if __name__ == "__main__":
    unittest.main()
