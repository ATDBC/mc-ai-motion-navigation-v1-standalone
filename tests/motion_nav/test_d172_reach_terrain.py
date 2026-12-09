"""D172 step 3-4 unit tests: Reach terrain-change authorization, handoff, knockback, end and wake."""
from __future__ import annotations

from dataclasses import replace
from pathlib import Path
import unittest
from unittest.mock import patch

from mc2p.contracts.behavior import BehaviorProfileV0
from mc2p.contracts.common import ContractViolation
from mc2p.contracts.observation import Vec3V0
from mc2p.contracts.observation_v2 import ItemStackV2
from mc2p.contracts.observation_v3 import DamageEventV3
from mc2p.contracts.reset import ResetRequestV0
from mc2p.motion_nav.movement_transition import GoalState, GoalSupport, MovementMode
from mc2p.motion_nav.navigation_session import NavigationSession, NavigationSessionProfiles
from mc2p.motion_nav.terrain_change_planner import (
    ENTITY_TERRAIN_CHANGE_MODES,
    entity_terrain_change_policy,
    terrain_change_preset,
)
from mc2p.motion_nav.world_model import Aabb
from mc2p.runtime.player_runtime_v1 import PlayerRuntimeV1
from mc2p.skills.entity_frame import EntityFrame
from mc2p.skills.exploration_decisions import ExplorationDecisions
from mc2p.skills.gaze_arbiter import GazeArbiter
from mc2p.skills.interaction_selection import (
    InteractionDependencies,
    InteractionRequest,
    InteractionTask,
    select_interaction,
)
from mc2p.skills.known_world_follow_driver import KnownWorldFollowDriver
from mc2p.skills.moving_melee_driver import MovingMeleeDriver
from mc2p.skills.navigation_session_driver import RuntimeNavigationDriver
from mc2p.skills.reach import Destination, Reach, ReachStatus
from tests.motion_nav.test_known_world_follow_driver import NavigationSpy, observation as follow_obs
from tests.motion_nav.test_navigation_session import _InlinePlanner
from tests.navigation_session_fixtures import FakeNavigationSession
from tests.sim.backend import Perturbations, Scene
from tests.sim.exploration_search_worker import DeterministicExplorationSearchWorker
from tests.sim.placement_backend import PlacementCalculatorBackend, _EMPTY_STACK
from tests.sim.runner import InlineMotionWorker, seed_memory
from tests.test_player_runtime import _RecordingTrace


CONFIG = Path(__file__).resolve().parents[2] / "config/motion-navigation"
TRACK = "entity-track-d172"


def _gap_scene(*, gap_width: int = 4, wall_height: int = 5) -> Scene:
    """Bounded corridor with a deep gap at x=1..gap_width and no detour."""
    solids = {}
    x_lo, x_hi = -2, gap_width + 4
    z_lo, z_hi = -1, 1
    for x in range(x_lo, x_hi + 1):
        for z in range(z_lo, z_hi + 1):
            solids[(x, 58, z)] = "minecraft:stone"
            solids[(x, 64 + wall_height, z)] = "minecraft:stone"
            if not (1 <= x <= gap_width):
                solids[(x, 63, z)] = "minecraft:stone"
            for y in range(64, 64 + wall_height):
                if z in (z_lo, z_hi) or x in (x_lo, x_hi):
                    solids[(x, y, z)] = "minecraft:stone"
    return Scene(solids, ((x_lo, x_hi), (58, 64 + wall_height), (z_lo, z_hi)))


def _goal(x: float, y: float, z: float, half: float = 0.45) -> GoalState:
    return GoalState(
        Aabb(x - half, y - 0.08, z - half, x + half, y + 0.08, z + half),
        GoalSupport.SOLID,
        frozenset({MovementMode.WALK, MovementMode.SPRINT}),
        frozenset({"standing"}),
        0.6,
    )


def _destination(x: float, y: float, z: float, *, kind: str = "stand", reason: str = "test") -> Destination:
    return Destination(_goal(x, y, z), Vec3V0(x, y, z), kind, reason, urgent=True)


class _KnockbackPlacementBackend(PlacementCalculatorBackend):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self._damage_events: list[DamageEventV3] = []

    def inject_knockback(self, velocity=(0.0, 0.36, 0.0), damage: float = 2.0) -> None:
        self.apply_damage(damage)
        self.state = replace(
            self.state,
            velocity_blocks_per_tick=velocity,
            on_ground=False,
        )
        self._damage_events.append(DamageEventV3(
            len(self._damage_events) + 1,
            100 + self.sequence,
            True,
            None,
            "minecraft:mob_attack",
            True,
            False,
            "attacker-1",
            True,
            False,
            "attacker-1",
        ))

    def observation(self, **kwargs):
        snapshot = super().observation(**kwargs)
        if self._damage_events:
            events = tuple(self._damage_events)
            self._damage_events.clear()
            snapshot = replace(snapshot, damage_events=events)
        return snapshot


class TerrainAuthorizationAndSelectionTests(unittest.TestCase):
    def test_entity_terrain_change_policy_resolution_and_validation(self):
        self.assertEqual(ENTITY_TERRAIN_CHANGE_MODES, ("off", "place", "place_dig"))
        self.assertIsNone(entity_terrain_change_policy("off"))
        self.assertEqual(
            entity_terrain_change_policy("place"),
            terrain_change_preset("conservative", allow_place=True, allow_dig=False, placement_budget=32),
        )
        self.assertEqual(
            entity_terrain_change_policy("place_dig"),
            terrain_change_preset(
                "conservative",
                allow_place=True,
                allow_dig=True,
                placement_budget=32,
                mining_budget=32,
            ),
        )
        for bad in ("", "conservative", "dig", "on", None, 1, True):
            with self.subTest(bad=bad), self.assertRaises(ContractViolation):
                entity_terrain_change_policy(bad)

    def test_defaults_and_selection_validation_for_follow_and_melee(self):
        clock = [100_000_000]
        backend = PlacementCalculatorBackend(
            clock, _gap_scene(), (0.5, 64.0, 0.5), yaw_degrees=-90.0, episode="ep-sel",
        )
        runtime = PlayerRuntimeV1(backend, _RecordingTrace(), lambda: clock[0])
        self.addCleanup(runtime.close)
        self.assertTrue(runtime.reset(ResetRequestV0("r-sel", "ep-sel", "test", 1, 5_000_000_000)).succeeded)
        nav_spy = NavigationSpy(follow_obs(1))
        fake_session = FakeNavigationSession()
        deps = InteractionDependencies(
            runtime=runtime,
            navigation_session=fake_session,
            navigation=nav_spy,
            profiles=object(),
            clock_ns=lambda: clock[0],
        )

        # Direct constructor defaults.
        follow_default = KnownWorldFollowDriver(
            nav_spy, task_id="t-f", goal_id="g-f",
            target_track_id=TRACK, target_entity_type="minecraft:player",
        )
        self.assertEqual(follow_default.terrain_change, "place")
        self.assertEqual(follow_default.reach.terrain_change_policy, entity_terrain_change_policy("place"))

        melee_default = MovingMeleeDriver(runtime, fake_session, clock_ns=lambda: clock[0])
        self.assertEqual(melee_default.terrain_change, "off")
        self.assertIsNone(melee_default._terrain_change_policy)

        # Selection defaults and overrides.
        follow_sel = select_interaction(
            InteractionRequest(InteractionTask.FOLLOW, TRACK, "minecraft:player", "t1", "g1"),
            deps,
        )
        self.assertEqual(follow_sel.params["terrain_change"], "place")
        self.assertEqual(follow_sel.skill.terrain_change, "place")

        melee_sel = select_interaction(
            InteractionRequest(InteractionTask.ATTACK, TRACK, "minecraft:zombie", "t2", "g2"),
            deps,
        )
        self.assertEqual(melee_sel.params["terrain_change"], "off")
        self.assertEqual(melee_sel.skill.terrain_change, "off")

        for mode in ENTITY_TERRAIN_CHANGE_MODES:
            f_sel = select_interaction(
                InteractionRequest(
                    InteractionTask.FOLLOW, TRACK, "minecraft:player", "t3", "g3",
                    overrides={"terrain_change": mode},
                ),
                deps,
            )
            self.assertEqual(f_sel.skill.terrain_change, mode)
            self.assertEqual(f_sel.skill.reach.terrain_change_policy, entity_terrain_change_policy(mode))
            m_sel = select_interaction(
                InteractionRequest(
                    InteractionTask.ATTACK, TRACK, "minecraft:zombie", "t4", "g4",
                    overrides={"terrain_change": mode},
                ),
                deps,
            )
            self.assertEqual(m_sel.skill.terrain_change, mode)
            self.assertEqual(m_sel.skill._terrain_change_policy, entity_terrain_change_policy(mode))

        for bad in ("dig", "", None, 1, True):
            with self.subTest(bad=bad):
                with self.assertRaises(ContractViolation):
                    select_interaction(
                        InteractionRequest(
                            InteractionTask.FOLLOW, TRACK, "minecraft:player", "t5", "g5",
                            overrides={"terrain_change": bad},
                        ),
                        deps,
                    )
                with self.assertRaises(ContractViolation):
                    select_interaction(
                        InteractionRequest(
                            InteractionTask.ATTACK, TRACK, "minecraft:zombie", "t6", "g6",
                            overrides={"terrain_change": bad},
                        ),
                        deps,
                    )


class ReachTerrainBehaviorTests(unittest.TestCase):
    def _setup_reach(
        self,
        scene: Scene,
        *,
        cobble: int = 16,
        policy_mode: str = "place",
        backend_cls=PlacementCalculatorBackend,
        start=(0.5, 64.0, 0.5),
        yaw: float = -90.0,
    ):
        clock = [100_000_000]
        hotbar = {0: ("minecraft:cobblestone", cobble)} if cobble > 0 else {}
        backend = backend_cls(
            clock, scene, start, yaw_degrees=yaw, episode="ep-reach",
            hotbar=hotbar, selected_hotbar_slot=0,
        )
        runtime = PlayerRuntimeV1(backend, _RecordingTrace(), lambda: clock[0])
        self.addCleanup(runtime.close)
        reset = runtime.reset(ResetRequestV0("r-reach", "ep-reach", "test", 1, 10_000_000_000))
        self.assertTrue(reset.succeeded, reset.failure)
        seed_memory(runtime, scene)
        profiles = NavigationSessionProfiles.load(CONFIG)
        session = NavigationSession(
            "reach-terrain",
            profiles,
            planner_worker=_InlinePlanner(),
            motion_worker=InlineMotionWorker(),
            planning_margin_cells=6,
            clock_ns=lambda: clock[0],
        )
        self.addCleanup(session.close)
        nav = RuntimeNavigationDriver(runtime, session, clock_ns=lambda: clock[0])
        reach = Reach(
            nav,
            task_id="task-reach",
            goal_id="goal-reach",
            profiles=profiles,
            search_worker=DeterministicExplorationSearchWorker(),
            clock_ns=lambda: clock[0],
            terrain_change_policy=entity_terrain_change_policy(policy_mode),
        )
        gaze = GazeArbiter("reach-gaze")
        frame = EntityFrame(reach, gaze)
        return clock, backend, runtime, reach, gaze, frame

    def _advance_until_interaction(self, clock, reach, frame, dest, max_ticks: int = 120):
        for _ in range(max_ticks):
            clock[0] += 50_000_000
            reach.set_destination(dest, clock[0])
            frame.step(BehaviorProfileV0(), clock[0] + 500_000_000)
            if reach.interaction_active:
                return True
        return False

    def test_may_continue_turns_false_and_stops_on_destination_change(self):
        scene = _gap_scene(gap_width=4)
        clock, backend, runtime, reach, gaze, frame = self._setup_reach(scene, cobble=16)
        dest_far = _destination(6.5, 64.0, 0.5, reason="across_gap")
        self.assertTrue(self._advance_until_interaction(clock, reach, frame, dest_far))
        self.assertTrue(reach._may_continue_terrain_work())

        dispatches_before = len(reach.terrain_dispatches)
        dest_back = _destination(-0.5, 64.0, 0.5, reason="leader_returned")
        clock[0] += 50_000_000
        reach.set_destination(dest_back, clock[0])
        self.assertFalse(reach._may_continue_terrain_work())

        for _ in range(80):
            clock[0] += 50_000_000
            reach.set_destination(dest_back, clock[0])
            frame.step(BehaviorProfileV0(), clock[0] + 500_000_000)
            if reach.status is ReachStatus.ARRIVED and not reach.interaction_active:
                break

        self.assertEqual(len(reach.terrain_dispatches), dispatches_before)
        self.assertEqual(reach.status, ReachStatus.ARRIVED)
        self.assertLess(backend.state.position[0], 0.2)

    def test_knockback_during_interaction_hands_body_to_recovery_with_single_source_per_frame(self):
        scene = _gap_scene(gap_width=4)
        clock, backend, runtime, reach, gaze, frame = self._setup_reach(
            scene, cobble=16, backend_cls=_KnockbackPlacementBackend,
        )
        dest_far = _destination(6.5, 64.0, 0.5, reason="across_gap")
        self.assertTrue(self._advance_until_interaction(clock, reach, frame, dest_far))

        # Record every control_frame call: active sources and calls per step.
        step_calls: list[list[int]] = []
        orig_control = runtime.control_frame

        def wrapped_control(*args, **kwargs):
            stats = runtime.ordered_source_stats
            step_calls[-1].append(stats["active_sources"])
            return orig_control(*args, **kwargs)

        backend.inject_knockback(velocity=(-0.15, 0.36, 0.0), damage=2.0)
        recovered = False
        saw_recovery = False
        with patch.object(runtime, "control_frame", side_effect=wrapped_control):
            for _ in range(120):
                clock[0] += 50_000_000
                reach.set_destination(dest_far, clock[0])
                step_calls.append([])
                frame.step(BehaviorProfileV0(), clock[0] + 500_000_000)
                self.assertLessEqual(len(step_calls[-1]), 1)
                for active_count in step_calls[-1]:
                    self.assertLessEqual(active_count, 1)
                if reach.recovery_driver is not None:
                    saw_recovery = True
                    self.assertFalse(reach.interaction_active)
                if saw_recovery and reach.external_recoveries_completed >= 1 and reach.recovery_driver is None:
                    recovered = True
                    break

        self.assertTrue(saw_recovery)
        self.assertTrue(recovered)
        clock[0] += 50_000_000
        reach.set_destination(dest_far, clock[0])
        self.assertIn(reach.status, (ReachStatus.MOVING, ReachStatus.EXPLORING))

    def test_end_cancels_active_interaction_and_releases_all_sources(self):
        scene = _gap_scene(gap_width=4)
        clock, backend, runtime, reach, gaze, frame = self._setup_reach(scene, cobble=16)
        dest_far = _destination(6.5, 64.0, 0.5, reason="across_gap")
        self.assertTrue(self._advance_until_interaction(clock, reach, frame, dest_far))

        reach.end("task_cancelled")
        for _ in range(10):
            if reach.status is ReachStatus.ENDED:
                break
            clock[0] += 50_000_000
            frame.step(BehaviorProfileV0(), clock[0] + 500_000_000)

        self.assertEqual(reach.status, ReachStatus.ENDED)
        self.assertFalse(reach.interaction_active)
        self.assertTrue(reach.released)
        self.assertEqual(runtime.ordered_source_stats["active_sources"], 0)

    def test_wait_wakes_on_solid_block_placed_in_box(self):
        scene = _gap_scene(gap_width=4)
        clock, backend, runtime, reach, gaze, frame = self._setup_reach(
            scene, cobble=0, policy_mode="off",
        )
        dest_far = _destination(6.5, 64.0, 0.5, reason="across_gap")
        for _ in range(30):
            clock[0] += 50_000_000
            reach.set_destination(dest_far, clock[0])
            frame.step(BehaviorProfileV0(), clock[0] + 500_000_000)
            if reach.status is ReachStatus.UNREACHABLE:
                break
        self.assertEqual(reach.status, ReachStatus.UNREACHABLE)
        gen_before = reach.diagnostics()["generation"]

        # Someone builds a solid bridge across the gap (solid blocks, NOT air).
        new_solids = dict(backend.scene.solids)
        for x in (1, 2, 3, 4):
            new_solids[(x, 63, 0)] = "minecraft:stone"
        backend.scene = Scene(new_solids, backend.scene.volume)
        backend._build_truth()
        seed_memory(runtime, backend.scene)

        woke = False
        for _ in range(20):
            clock[0] += 50_000_000
            reach.set_destination(dest_far, clock[0])
            frame.step(BehaviorProfileV0(), clock[0] + 500_000_000)
            if reach.diagnostics()["generation"] > gen_before and reach.status in (
                ReachStatus.MOVING, ReachStatus.EXPLORING, ReachStatus.ARRIVED,
            ):
                woke = True
                break
        self.assertTrue(woke)

    def test_wait_wakes_on_materials_increased_and_exploration_disables_temporarily(self):
        scene = _gap_scene(gap_width=5)
        clock, backend, runtime, reach, gaze, frame = self._setup_reach(
            scene, cobble=1, policy_mode="place",
        )
        dest_far = _destination(7.5, 64.0, 0.5, reason="across_gap")
        for _ in range(40):
            clock[0] += 50_000_000
            reach.set_destination(dest_far, clock[0])
            frame.step(BehaviorProfileV0(), clock[0] + 500_000_000)
            if reach.status in (ReachStatus.UNREACHABLE, ReachStatus.BLOCKED):
                break
        self.assertIn(reach.status, (ReachStatus.UNREACHABLE, ReachStatus.BLOCKED))
        gen_before = reach.diagnostics()["generation"]

        # Give the robot 8 cobblestone blocks.
        backend.hotbar[0] = ItemStackV2(False, "minecraft:cobblestone", 8, 0, 0, False, None)
        woke = False
        for _ in range(20):
            clock[0] += 50_000_000
            reach.set_destination(dest_far, clock[0])
            frame.step(BehaviorProfileV0(), clock[0] + 500_000_000)
            if reach.diagnostics()["generation"] > gen_before and reach.status in (
                ReachStatus.MOVING, ReachStatus.EXPLORING, ReachStatus.ARRIVED,
            ):
                woke = True
                break
        self.assertTrue(woke)

        # ExplorationDecisions.disable_placement() keeps ledger budget and auto-clears on more blocks.
        profiles = NavigationSessionProfiles.load(CONFIG)
        session = reach.navigation.session
        decisions = ExplorationDecisions(
            goal=dest_far.goal,
            profiles=profiles,
            terrain_change_policy=entity_terrain_change_policy("place"),
            ledger=lambda: session.terrain_ledger,
        )
        self.addCleanup(decisions.close)
        before_budget = decisions.remaining_placement_budget
        decisions._observe_placement_blocks(2)
        decisions.disable_placement()
        self.assertTrue(decisions.placement_temporarily_unavailable)
        self.assertEqual(decisions.remaining_placement_budget, before_budget)
        self.assertEqual(decisions.effective_placement_budget, 0)
        decisions._observe_placement_blocks(2)
        self.assertTrue(decisions.placement_temporarily_unavailable)
        decisions._observe_placement_blocks(6)
        self.assertFalse(decisions.placement_temporarily_unavailable)
        self.assertGreater(decisions.effective_placement_budget, 0)


class TerrainSimulationScenarioTests(unittest.TestCase):
    def test_all_seven_terrain_follow_scenarios_pass(self):
        from tests.sim.known_world_following import TERRAIN_SCENARIOS, run_terrain_scenario

        for scenario in TERRAIN_SCENARIOS:
            with self.subTest(scenario=scenario.name):
                result = run_terrain_scenario(scenario)
                self.assertTrue(result["passed"], f"{scenario.name} failed: {result['failed_checks']}")

    def test_melee_terrain_ledge_place_and_off(self):
        from tests.sim.melee_gauge import run_scenario

        place = run_scenario("terrain_ledge", terrain_change="place")["summary"]
        self.assertTrue(place["passed"], place)
        self.assertEqual(place["state"], "complete")
        self.assertEqual(place["reason"], "target_dead")
        self.assertGreaterEqual(place["placements"], 1)
        self.assertLessEqual(place["placements"], 4)
        self.assertEqual(place["placements"], place["confirmed_placements"])
        self.assertTrue(place["sources_released"])

        off = run_scenario("terrain_ledge", terrain_change="off")["summary"]
        self.assertFalse(off["passed"])
        self.assertEqual(off["state"], "needs_task_decision")
        self.assertEqual(off["reason"], "reach_unreachable")
        self.assertEqual(off["placements"], 0)
        self.assertEqual(off["confirmed_placements"], 0)
        self.assertTrue(off["sources_released"])


if __name__ == "__main__":
    unittest.main()
