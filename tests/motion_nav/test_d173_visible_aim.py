"""Tests for T377 visible aim point selection and occluded-aim handoff."""
from __future__ import annotations

import math
from types import SimpleNamespace
import unittest
from unittest.mock import patch
from uuid import UUID

from mc2p.contracts.action_v1 import AttackEntityV1
from mc2p.contracts.behavior import BehaviorProfileV0
from mc2p.contracts.observation import Vec3V0
from mc2p.contracts.reset import ResetRequestV0
from mc2p.motion_nav.navigation_session import NavigationSession, NavigationSessionProfiles
from mc2p.motion_nav.world_model import (
    Aabb, BlockGeometry, CellFact, CellKnowledge, ObservationStamp,
    WorldSessionId, WorldView,
)
from mc2p.runtime.player_runtime_v1 import PlayerRuntimeV1
from mc2p.skills.combat_aim import (
    aim_candidate_offsets,
    combat_aim_angles,
    has_visible_aim_point,
    select_visible_aim_angles,
    select_visible_aim_point,
)
from mc2p.skills.fixed_melee import CombatTargetV1
from mc2p.skills.interaction_selection import (
    InteractionDependencies, InteractionRequest, InteractionTask, select_interaction,
)
from mc2p.skills.melee_strike_driver import MeleeStrikeDriver, MeleeStrikeOutcome
from mc2p.skills.navigation_session_driver import RuntimeNavigationDriver
from mc2p.skills.reach import Reach, segment_sight_clear
from tests.melee_backend_fixtures import MeleeBackend, TRACK as STRIKE_TRACK
from tests.sim.backend import Perturbations, Scene
from tests.sim.exploration_search_worker import DeterministicExplorationSearchWorker
from tests.sim.melee_gauge import (
    MeleeGaugeBackend, TRACK as GAUGE_TRACK, entity_in_formal_view, run_scenario,
)
from tests.sim.runner import CONFIG, InlineMotionWorker, InlinePlannerWorker, seed_memory
from tests.test_player_runtime import _RecordingTrace


STAMP = ObservationStamp(WorldSessionId("d173-aim"), 1, 1, "test-clock", 100_000_000)
SOLID = CellFact(CellKnowledge.BLOCK, STAMP, BlockGeometry.full_cube("minecraft:stone"))
BOTTOM_SLAB = CellFact(
    CellKnowledge.BLOCK,
    STAMP,
    BlockGeometry("minecraft:stone_slab", "boxes", (Aabb(0.0, 0.0, 0.0, 1.0, 0.5, 1.0),)),
)
EMPTY_GRASS = CellFact(
    CellKnowledge.BLOCK,
    STAMP,
    BlockGeometry("minecraft:short_grass", "empty", ()),
)
AIR = CellFact(CellKnowledge.AIR, STAMP)


def _world(cells: dict[tuple[int, int, int], CellFact]) -> WorldView:
    return WorldView.detached(WorldSessionId("d173-aim"), 1, 1, cells)


class _SightNavigationStub(RuntimeNavigationDriver):
    def __init__(self, world: WorldView) -> None:
        self._world = world
        self.runtime = SimpleNamespace(
            observation=SimpleNamespace(episode_id="ep-1", sequence_id=1),
        )
        self.session = SimpleNamespace(
            report=SimpleNamespace(session_id="aim-sight-test"),
            ingest=lambda _obs: SimpleNamespace(world=self._world),
        )


def _reach_for(cells: dict[tuple[int, int, int], CellFact]) -> Reach:
    return Reach(_SightNavigationStub(_world(cells)), task_id="aim-task", goal_id="aim-goal")


class VisibleAimPureFunctionTests(unittest.TestCase):
    def test_unobstructed_selects_box_center_with_identical_angles(self):
        own = Vec3V0(0.5, 64.0, 0.5)
        rel = Vec3V0(0.8, 0.0, 2.1)
        size = Vec3V0(0.9, 1.4, 0.9)
        world = _world({})
        sight = lambda eye, pt: segment_sight_clear(world, eye, pt)

        point = select_visible_aim_point(own, rel, size, 1.62, sight)
        expected_center = Vec3V0(rel.x, rel.y + size.y / 2, rel.z)
        self.assertEqual(point, expected_center)
        self.assertEqual(
            select_visible_aim_angles(own, rel, size, 1.62, sight),
            combat_aim_angles(rel, size, 1.62),
        )

    def test_center_occluded_by_step_block_selects_upper_point_while_sight_clear_keeps_head_semantics(self):
        # Live cow_hill geometry: robot at (0.70, 64, 3.27), cow at (1.5, 64, 5.55),
        # 1-block solid step corner at (1, 64, 4).
        own = Vec3V0(0.70, 64.0, 3.27)
        target = Vec3V0(1.50, 64.0, 5.55)
        rel = Vec3V0(target.x - own.x, target.y - own.y, target.z - own.z)
        size = Vec3V0(0.9, 1.4, 0.9)
        reach = _reach_for({(1, 64, 4): SOLID})

        # Reach.sight_clear keeps its "visible head counts" semantics.
        self.assertTrue(reach.sight_clear(own, target, size.y))

        candidates = aim_candidate_offsets(rel, size)
        self.assertEqual(len(candidates), 3)
        eye = Vec3V0(own.x, own.y + 1.62, own.z)
        center_world = Vec3V0(own.x + candidates[0].x, own.y + candidates[0].y, own.z + candidates[0].z)
        self.assertFalse(reach.point_sight_clear(eye, center_world))

        selected = select_visible_aim_point(own, rel, size, 1.62, reach.point_sight_clear)
        self.assertEqual(selected, candidates[1])

        center_yaw, center_pitch = combat_aim_angles(rel, size, 1.62)
        vis_yaw, vis_pitch = select_visible_aim_angles(own, rel, size, 1.62, reach.point_sight_clear)
        self.assertAlmostEqual(vis_yaw, center_yaw, places=6)
        self.assertLess(vis_pitch, center_pitch)

    def test_near_upper_candidate_selected_when_center_and_upper_center_occluded(self):
        own = Vec3V0(0.5, 64.0, 0.5)
        rel = Vec3V0(0.0, 0.0, 2.5)
        size = Vec3V0(0.9, 1.4, 0.9)
        candidates = aim_candidate_offsets(rel, size)
        seen: list[Vec3V0] = []

        def third_only(_eye: Vec3V0, point: Vec3V0) -> bool:
            seen.append(point)
            return len(seen) == 3

        selected = select_visible_aim_point(own, rel, size, 1.62, third_only)
        self.assertEqual(selected, candidates[2])
        # Near-upper candidate shifts toward the robot and stays strictly inside target bbox.
        self.assertLess(candidates[2].z, rel.z)
        self.assertGreater(candidates[2].z, rel.z - size.z / 2)
        self.assertGreater(candidates[2].y, candidates[1].y)
        self.assertLess(candidates[2].y, rel.y + size.y)

    def test_all_candidates_occluded_returns_none(self):
        own = Vec3V0(0.5, 64.0, 0.5)
        target = Vec3V0(0.5, 64.0, 3.5)
        rel = Vec3V0(0.0, 0.0, 3.0)
        size = Vec3V0(0.9, 1.4, 0.9)
        reach = _reach_for({(0, 64, 2): SOLID, (0, 65, 2): SOLID})

        self.assertIsNone(select_visible_aim_point(own, rel, size, 1.62, reach.point_sight_clear))
        self.assertIsNone(select_visible_aim_angles(own, rel, size, 1.62, reach.point_sight_clear))
        self.assertFalse(has_visible_aim_point(own, target, size, reach.point_sight_clear))

    def test_segment_sight_clear_respects_boxes_air_unknown_and_empty(self):
        eye = Vec3V0(0.5, 1.62, 0.5)
        low_target = Vec3V0(0.5, 0.8, 4.5)
        high_target = Vec3V0(0.5, 1.62, 4.5)

        slab_world = _world({(0, 1, 2): BOTTOM_SLAB})
        self.assertFalse(segment_sight_clear(slab_world, eye, low_target))
        self.assertTrue(segment_sight_clear(slab_world, eye, high_target))

        self.assertTrue(segment_sight_clear(_world({(0, 1, 2): AIR}), eye, low_target))
        self.assertTrue(segment_sight_clear(_world({}), eye, low_target))
        self.assertTrue(segment_sight_clear(_world({(0, 1, 2): EMPTY_GRASS}), eye, low_target))


class MeleeStrikeOccludedAimTests(unittest.TestCase):
    def _setup_strike(self, *, targeted: bool, point_sight_clear):
        clock = [100_000_000]
        backend = MeleeBackend(clock, distance=2.5)
        backend.targeted = targeted
        trace = _RecordingTrace()
        runtime = PlayerRuntimeV1(backend, trace, clock_ns=lambda: clock[0])
        self.addCleanup(runtime.close)
        reset = runtime.reset(ResetRequestV0("reset-aim", "episode-1", "test", 1, 10_000_000_000))
        self.assertTrue(reset.succeeded)
        driver = MeleeStrikeDriver(
            runtime,
            clock_ns=lambda: clock[0],
            point_sight_clear=point_sight_clear,
        )
        target = CombatTargetV1("task-aim", "goal-aim", 1, "episode-1", STRIKE_TRACK)
        driver.start(target, clock[0])
        # First tick switches to interaction_v1.
        first = driver.tick(BehaviorProfileV0(), clock[0] + 1_000_000_000)
        self.assertIsNotNone(first)
        return clock, backend, runtime, driver

    def test_aim_branch_all_occluded_hands_back_without_consuming_aim_attempts_or_looking(self):
        clock, backend, runtime, driver = self._setup_strike(
            targeted=False,
            point_sight_clear=lambda _eye, _pt: False,
        )
        actions_before = len(backend.actions)
        result = driver.tick(BehaviorProfileV0(), clock[0] + 1_000_000_000)

        self.assertIsNone(result)
        self.assertEqual(len(backend.actions), actions_before)
        self.assertEqual(driver._aim_attempts, 0)
        self.assertIsNone(driver.control_source_id)
        self.assertEqual(driver.report.outcome, MeleeStrikeOutcome.NEEDS_APPROACH)
        self.assertEqual(driver.report.reason, "aim_line_of_sight_blocked")
        self.assertFalse(driver.report.terminal)
        self.assertEqual(runtime.ordered_source_stats["active_sources"], 0)

    def test_attack_branch_all_occluded_hands_back_without_attacking(self):
        clock, backend, runtime, driver = self._setup_strike(
            targeted=True,
            point_sight_clear=lambda _eye, _pt: False,
        )
        actions_before = len(backend.actions)
        result = driver.tick(BehaviorProfileV0(), clock[0] + 1_000_000_000)

        self.assertIsNone(result)
        self.assertEqual(len(backend.actions), actions_before)
        self.assertFalse(any(isinstance(a.operation, AttackEntityV1) for a in backend.actions))
        self.assertEqual(driver.report.outcome, MeleeStrikeOutcome.NEEDS_APPROACH)
        self.assertEqual(driver.report.reason, "aim_line_of_sight_blocked")
        self.assertEqual(runtime.ordered_source_stats["active_sources"], 0)

    def test_aim_branch_aims_at_visible_upper_candidate_when_center_occluded(self):
        calls = [0]

        def upper_only(_eye: Vec3V0, _pt: Vec3V0) -> bool:
            calls[0] += 1
            return calls[0] == 2

        clock, backend, _runtime, driver = self._setup_strike(
            targeted=False,
            point_sight_clear=upper_only,
        )
        result = driver.tick(BehaviorProfileV0(), clock[0] + 1_000_000_000)
        self.assertIsNotNone(result)
        self.assertEqual(driver._aim_attempts, 1)
        look = backend.actions[-1].look
        self.assertIsNotNone(look)
        # MeleeBackend visible entity height=1.8 at dz=2.5, eye=1.62:
        # center y=0.90 -> pitch=+16.07 deg; upper y=1.35 -> pitch=+6.164 deg.
        expected_upper_pitch = math.degrees(math.atan2(1.62 - 0.75 * 1.8, 2.5))
        self.assertAlmostEqual(look.pitch_delta_degrees, expected_upper_pitch, places=2)


class AimOccludedSimulationTests(unittest.TestCase):
    def test_aim_occluded_gauge_kills_after_fix_and_fails_aim_not_confirmed_with_center_only(self):
        # Post-fix: visible upper point clears the 1-block step corner and kills the cow.
        fixed = run_scenario("aim_occluded")
        self.assertTrue(fixed["summary"]["passed"], fixed["summary"])
        self.assertEqual(fixed["summary"]["reason"], "target_dead")
        self.assertEqual(len(fixed["hits"]), 2)
        self.assertEqual(sum(a["outcome"] == "miss" for a in fixed["attacks"]), 0)

        # Counterfactual pre-fix behavior: fixed box-center aim hits the 1-block step corner
        # until MAX_AIM_ATTEMPTS=20 -> aim_not_confirmed.
        def center_only_angles(rel, bbox, eye_h, **_kwargs):
            return combat_aim_angles(rel, bbox, eye_h)

        with patch("mc2p.skills.melee_strike_driver.combat_aim_angles", side_effect=center_only_angles), \
                patch("mc2p.skills.moving_melee_driver.has_visible_aim_point", return_value=True), \
                patch("mc2p.skills.moving_melee_driver.select_visible_aim_point", return_value=Vec3V0(0.0, 0.7, 0.0)):
            unfixed = run_scenario("aim_occluded")
        self.assertFalse(unfixed["summary"]["passed"])
        self.assertEqual(unfixed["summary"]["reason"], "aim_not_confirmed")
        self.assertEqual(len(unfixed["hits"]), 0)

    def test_full_aim_occlusion_repositions_via_stand_policy_and_kills(self):
        # A 2-block-high pillar at (0, 64..65, 2) blocks all 3 aim candidates from the initial
        # stand (0.5, 64, 0.5) to the stationary cow at (0.5, 64, 3.4). Even if the target
        # remains visually reported (e.g. edge peeking), MovingMeleeDriver must not burn aim
        # attempts behind the pillar; StandPolicy must pick a clear stand and kill.
        solids = {(x, 63, z): "minecraft:stone" for x in range(-5, 6) for z in range(-4, 9)}
        solids[(0, 64, 2)] = "minecraft:stone"
        solids[(0, 65, 2)] = "minecraft:stone"
        scene = Scene(solids, ((-5, 5), (63, 68), (-4, 8)))

        class _PeekVisibleBackend(MeleeGaugeBackend):
            def target_visible(self, *, position=None):
                pos = self._observed_target_position() if position is None else position
                return entity_in_formal_view(
                    self._eye(), pos, self.state.yaw_radians, self.state.pitch_radians,
                    size=self.target_size,
                )

        clock = [100_000_000]
        backend = _PeekVisibleBackend(
            clock, scene, (0.5, 64.0, 0.5), yaw_degrees=0.0, scenario="still",
            perturbations=Perturbations(report_hurt_animation=True),
            action_timing_v3=True,
            hotbar={0: ("minecraft:stone_sword", 1)}, selected_hotbar_slot=0,
            target_entity_type="minecraft:cow", target_health=10.0,
        )
        target_pos = (0.5, 64.0, 3.4)
        backend.target = target_pos
        orig_advance = backend.advance

        def advance_frozen(movement, look_yaw=0.0, look_pitch=0.0):
            orig_advance(movement, look_yaw, look_pitch)
            backend.target = target_pos

        backend.advance = advance_frozen

        trace = _RecordingTrace()
        with patch("mc2p.runtime.intent_sources.uuid4", return_value=UUID(int=377)):
            runtime = PlayerRuntimeV1(backend, trace, lambda: clock[0])
            self.addCleanup(runtime.close)
            self.assertTrue(
                runtime.reset(ResetRequestV0("reset-pillar", backend.episode, "test", 1, 10_000_000_000)).succeeded,
            )
        seed_memory(runtime, backend.scene)
        profiles = NavigationSessionProfiles.load(CONFIG)
        session = NavigationSession(
            "pillar-aim", profiles,
            planner_worker=InlinePlannerWorker(), motion_worker=InlineMotionWorker(),
            observation_adapter=runtime.navigation_observation_adapter, clock_ns=lambda: clock[0],
        )
        inbox = session._motion_result_inbox
        orig_drain = inbox.drain_once

        def drain(worker, sequence):
            inbox.attach_worker(worker)
            if not inbox.wait_for_receiver(timeout=10.0):
                raise AssertionError("motion inbox did not deliver")
            return orig_drain(worker, sequence)

        inbox.drain_once = drain

        selection = select_interaction(
            InteractionRequest(
                task=InteractionTask.ATTACK, target_track_id=GAUGE_TRACK,
                target_entity_type="minecraft:cow",
                task_id="pillar-task", goal_id="pillar-goal",
            ),
            InteractionDependencies(
                runtime=runtime, navigation_session=session,
                profiles=profiles, clock_ns=lambda: clock[0],
                search_worker=DeterministicExplorationSearchWorker(),
            ),
        )
        driver = selection.skill
        self.addCleanup(driver.close_resources_only)
        driver.start(CombatTargetV1("pillar-task", "pillar-goal", 1, backend.episode, GAUGE_TRACK), clock[0])

        saw_blocked_reposition = False
        max_lateral_offset = 0.0
        for _ in range(180):
            if driver.report.terminal:
                break
            old_seq = runtime.observation.sequence_id
            driver.tick(BehaviorProfileV0(), clock[0] + 3_000_000_000)
            if not driver.report.terminal and runtime.observation.sequence_id == old_seq:
                backend.free_tick()
            if driver.report.reason == "aim_line_of_sight_blocked":
                saw_blocked_reposition = True
            max_lateral_offset = max(max_lateral_offset, abs(backend.state.position[0] - 0.5))

        self.assertEqual(driver.report.state, "complete")
        self.assertEqual(driver.report.reason, "target_dead")
        self.assertGreater(max_lateral_offset, 0.5)
        self.assertEqual(len(backend.hit_rows), 2)
        # Never stalled behind the pillar or hit aim_not_confirmed.
        self.assertTrue(saw_blocked_reposition or driver.stand.last_source == "ring")


if __name__ == "__main__":
    unittest.main()
