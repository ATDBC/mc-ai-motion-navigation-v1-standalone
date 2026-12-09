"""Replay tests for D174 T389: strike aim-look preemption and airborne hold height."""
from __future__ import annotations

from dataclasses import replace
import unittest
from unittest.mock import patch
from uuid import UUID

from mc2p.contracts.action import ActionPriorityV0
from mc2p.contracts.action_v1 import ActionIntentV1, AttackEntityV1, LookV1
from mc2p.contracts.behavior import BehaviorProfileV0
from mc2p.contracts.common import FieldValueV0
from mc2p.contracts.intent_source import OrderedIntentV1, ordered_intent_id
from mc2p.contracts.observation import Vec3V0
from mc2p.contracts.observation_v2 import ItemStackV2
from mc2p.contracts.reset import ResetRequestV0
from mc2p.motion_nav.navigation_session import NavigationSession, NavigationSessionProfiles
from mc2p.runtime.player_runtime_v1 import PlayerRuntimeV1
from mc2p.skills.attack_evidence import AttackRetryLedgerV1
from mc2p.skills.fixed_melee import CombatTargetV1, MeleeEncounterV1
from mc2p.skills.gaze_arbiter import GazeArbiter
from mc2p.skills.known_world_follow_driver import KnownWorldFollowDriver
from mc2p.skills.melee_strike_driver import TASK_LIMIT_NS
from mc2p.skills.moving_melee import MovingMeleePhase
from mc2p.skills.moving_melee_driver import MovingMeleeDriver
from mc2p.skills.navigation_session_driver import RuntimeNavigationDriver
from mc2p.skills.reach import Reach, ReachStatus
from tests.sim.approach_follow_scenes import TRACK_ID, FollowingVisionBackend, FollowScene
from tests.sim.backend import CalculatorBackend, Scene
from tests.sim.exploration_search_worker import DeterministicExplorationSearchWorker
from tests.sim.hostile_mobs import HostileMobBackend, ZombieParameters, ZombieSpawn
from tests.sim.runner import CONFIG, InlineMotionWorker, InlinePlannerWorker, Scenario, seed_memory
from tests.test_player_runtime import _RecordingTrace


def _flat_scene(lo: int = -10, hi: int = 10) -> Scene:
    solids = {(x, 63, z): "minecraft:stone" for x in range(lo, hi + 1) for z in range(lo, hi + 1)}
    return Scene(solids, ((lo, hi), (63, 70), (lo, hi)))


def _make_melee_harness(
    mobs: tuple[ZombieSpawn, ...],
    *,
    yaw: float = 28.0,
    seed: int = 1,
    attack_damage: float = 5.0,
):
    scene = _flat_scene()
    start = (0.5, 64.0, 0.5)
    clock = [100_000_000]
    backend = HostileMobBackend(
        clock, scene, start, yaw,
        mobs=mobs,
        parameters=ZombieParameters(),
        player_attack_speed=1.6,
        player_attack_damage=attack_damage,
        hotbar=(ItemStackV2(False, "minecraft:stone_sword", 1, 0, 0, False, None),),
        selected_hotbar_slot=0,
    )
    trace = _RecordingTrace()
    with patch("mc2p.runtime.intent_sources.uuid4", return_value=UUID(int=3890 + seed)):
        runtime = PlayerRuntimeV1(backend, trace, lambda: clock[0])
        assert runtime.reset(ResetRequestV0(
            f"reset-t389-{seed}", backend.episode, "test", 1, 10_000_000_000,
        )).succeeded
    seed_memory(runtime, scene)
    profiles = NavigationSessionProfiles.load(CONFIG)
    session = NavigationSession(
        f"t389-melee-{seed}", profiles,
        planner_worker=InlinePlannerWorker(),
        motion_worker=InlineMotionWorker(),
        observation_adapter=runtime.navigation_observation_adapter,
        clock_ns=lambda: clock[0],
    )
    driver = MovingMeleeDriver(
        runtime, session,
        profiles=profiles,
        clock_ns=lambda: clock[0],
        search_worker=DeterministicExplorationSearchWorker(),
    )
    return clock, backend, runtime, session, driver


def _make_airborne_reach(
    *,
    airborne_pos: tuple[float, float, float] = (1.72, 64.2751, 1.90),
    on_ground: bool = False,
    seed_world: bool = True,
    seed: int = 1,
):
    scene = _flat_scene(-4, 6)
    clock = [100_000_000]
    backend = CalculatorBackend(clock, scene, (1.72, 64.0, 1.90), 0.0)
    trace = _RecordingTrace()
    with patch("mc2p.runtime.intent_sources.uuid4", return_value=UUID(int=3990 + seed)):
        runtime = PlayerRuntimeV1(backend, trace, lambda: clock[0])
        assert runtime.reset(ResetRequestV0(
            f"reset-t389-reach-{seed}", backend.episode, "test", 1, 10_000_000_000,
        )).succeeded
    if seed_world:
        seed_memory(runtime, scene)
    # Place the body at the requested airborne/ground state without disturbing known blocks.
    obs = runtime.observation
    p = Vec3V0(*airborne_pos)
    vy = 0.19 if not on_ground else -0.0784
    v = Vec3V0(0.0, vy, 0.0)
    own = replace(obs.self_state.value, position=p, velocity=v, is_on_ground=on_ground)
    runtime._observation = replace(
        obs,
        self_state=replace(obs.self_state, value=own),
        position=FieldValueV0.valid(p),
        is_on_ground=FieldValueV0.valid(on_ground),
    )
    backend.state = replace(
        backend.state,
        position=airborne_pos,
        velocity_blocks_per_tick=(0.0, vy, 0.0),
        on_ground=on_ground,
    )
    profiles = NavigationSessionProfiles.load(CONFIG)
    session = NavigationSession(
        f"t389-reach-{seed}", profiles,
        planner_worker=InlinePlannerWorker(),
        motion_worker=InlineMotionWorker(),
        observation_adapter=runtime.navigation_observation_adapter,
        clock_ns=lambda: clock[0],
    )
    nav = RuntimeNavigationDriver(runtime, session, clock_ns=lambda: clock[0])
    reach = Reach(
        nav,
        task_id=f"t389-task-{seed}",
        goal_id=f"t389-goal-{seed}",
        profiles=profiles,
    )
    return clock, backend, runtime, session, reach


class StrikeLookPreemptionTests(unittest.TestCase):
    def test_strike_look_preempted_by_recovery_returns_to_pursuing_and_still_hits(self):
        # Single-target fight: zombie within reach (1.8 blocks), off-axis so strike proposes "aim".
        clock, backend, runtime, session, driver = _make_melee_harness(
            (ZombieSpawn("zombie-a", (0.5, 64.0, 2.3)),),
            yaw=28.0,
            seed=1,
        )
        self.addCleanup(session.close)
        self.addCleanup(runtime.close)
        target = CombatTargetV1(
            "t389-single", "t389-goal", 1, runtime.observation.episode_id, "zombie-a",
        )
        driver.start(target, clock[0])
        profile = BehaviorProfileV0()

        # Advance until strike_driver is active and ready to propose an "aim" look.
        for _ in range(15):
            if (driver.strike_driver is not None
                    and runtime.observation.field_profile == "interaction_v1"):
                break
            driver.tick(profile, clock[0] + TASK_LIMIT_NS)
        self.assertIsNotNone(driver.strike_driver)
        self.assertEqual(runtime.observation.field_profile, "interaction_v1")
        self.assertFalse(driver.strike_driver.report.attack_submitted)

        # Inject a one-frame SAFETY-priority look (as recovery look preemption does).
        competing = runtime.register_ordered_source("recovery-look-preempt")
        obs = runtime.observation
        runtime.submit_ordered_intent(OrderedIntentV1(
            competing, 1,
            ActionIntentV1(
                ordered_intent_id(competing, 1), competing.source_id, competing.episode_id,
                obs.sequence_id, ActionPriorityV0.SAFETY,
                clock[0], clock[0] + 250_000_000,
                look=LookV1(yaw_delta_degrees=5.0, pitch_delta_degrees=0.0),
            ),
        ))
        driver.tick(profile, clock[0] + TASK_LIMIT_NS)
        runtime.cancel_source(competing.source_id)
        runtime.unregister_ordered_source(competing)

        # Must return to PURSUING with strike_look_preempted, not fail or count a retry.
        self.assertEqual(driver.report.state, MovingMeleePhase.PURSUING.value)
        self.assertEqual(driver.report.reason, "strike_look_preempted")
        self.assertFalse(driver.report.terminal)
        self.assertEqual(driver.report.attack_retry, AttackRetryLedgerV1())

        # Fight continues and still lands a confirmed hit afterwards.
        for _ in range(60):
            if driver.report.confirmed_hits >= 1 or driver.report.terminal:
                break
            driver.tick(profile, clock[0] + TASK_LIMIT_NS)
        self.assertGreaterEqual(driver.report.confirmed_hits, 1)
        self.assertNotEqual(driver.report.state, MovingMeleePhase.FAILED.value)

    def test_strike_look_preempted_in_two_zombie_encounter_continues_and_hits(self):
        # Multi-zombie encounter mirroring 9eac8d/melee_pair_corner-r1.
        clock, backend, runtime, session, driver = _make_melee_harness(
            (
                ZombieSpawn("zombie-a", (0.5, 64.0, 2.3)),
                ZombieSpawn("zombie-b", (-1.0, 64.0, 4.5)),
            ),
            yaw=28.0,
            seed=2,
        )
        self.addCleanup(session.close)
        self.addCleanup(runtime.close)
        encounter = MeleeEncounterV1(frozenset({"minecraft:zombie"}), (0.5, 64.0, 0.5), 16.0)
        driver.start_encounter(encounter, clock[0])
        profile = BehaviorProfileV0()

        for _ in range(15):
            if (driver.strike_driver is not None
                    and runtime.observation.field_profile == "interaction_v1"):
                break
            driver.tick(profile, clock[0] + TASK_LIMIT_NS)
        self.assertIsNotNone(driver.strike_driver)

        competing = runtime.register_ordered_source("recovery-look-preempt-enc")
        obs = runtime.observation
        runtime.submit_ordered_intent(OrderedIntentV1(
            competing, 1,
            ActionIntentV1(
                ordered_intent_id(competing, 1), competing.source_id, competing.episode_id,
                obs.sequence_id, ActionPriorityV0.SAFETY,
                clock[0], clock[0] + 250_000_000,
                look=LookV1(yaw_delta_degrees=5.0, pitch_delta_degrees=0.0),
            ),
        ))
        driver.tick(profile, clock[0] + TASK_LIMIT_NS)
        runtime.cancel_source(competing.source_id)
        runtime.unregister_ordered_source(competing)

        self.assertEqual(driver.report.state, MovingMeleePhase.PURSUING.value)
        self.assertEqual(driver.report.reason, "strike_look_preempted")
        self.assertFalse(driver.report.terminal)

        for _ in range(60):
            if driver.report.confirmed_hits >= 1 or driver.report.terminal:
                break
            driver.tick(profile, clock[0] + TASK_LIMIT_NS)
        self.assertGreaterEqual(driver.report.confirmed_hits, 1)
        self.assertNotEqual(driver.report.state, MovingMeleePhase.FAILED.value)

    def test_attack_losing_arbitration_remains_deferred_not_look_preempted(self):
        # Aligned directly on zombie so strike proposes "attack", not "aim".
        clock, backend, runtime, session, driver = _make_melee_harness(
            (ZombieSpawn("zombie-a", (0.5, 64.0, 2.3)),),
            yaw=0.0,
            seed=3,
        )
        self.addCleanup(session.close)
        self.addCleanup(runtime.close)
        target = CombatTargetV1(
            "t389-attack-arb", "t389-goal", 1, runtime.observation.episode_id, "zombie-a",
        )
        driver.start(target, clock[0])
        profile = BehaviorProfileV0()

        # Advance until interaction_v1 and aligned on target so the next tick submits "attack".
        for _ in range(15):
            obs = runtime.observation
            targeting = obs.targeting.value
            if (driver.strike_driver is not None
                    and obs.field_profile == "interaction_v1"
                    and targeting is not None
                    and targeting.entity_ref == "zombie-a"):
                break
            driver.tick(profile, clock[0] + TASK_LIMIT_NS)
        self.assertIsNotNone(driver.strike_driver)
        self.assertEqual(runtime.observation.targeting.value.entity_ref, "zombie-a")

        # Compete on the "operation" group so the attack itself loses arbitration.
        competing = runtime.register_ordered_source("competing-operation")
        obs = runtime.observation
        runtime.submit_ordered_intent(OrderedIntentV1(
            competing, 1,
            ActionIntentV1(
                ordered_intent_id(competing, 1), competing.source_id, competing.episode_id,
                obs.sequence_id, ActionPriorityV0.PLAYER,
                clock[0], clock[0] + 250_000_000,
                operation=AttackEntityV1("zombie-other"),
            ),
        ))
        driver.tick(profile, clock[0] + TASK_LIMIT_NS)
        runtime.cancel_source(competing.source_id)
        runtime.unregister_ordered_source(competing)

        self.assertEqual(driver.report.state, MovingMeleePhase.RECOVERING_CADENCE.value)
        self.assertEqual(driver.report.reason, "attack_deferred_by_arbitration")

    def test_strike_look_preempted_fails_if_single_engagement_revoked(self):
        clock, backend, runtime, session, driver = _make_melee_harness(
            (ZombieSpawn("zombie-a", (0.5, 64.0, 2.3)),),
            yaw=28.0,
            seed=4,
        )
        self.addCleanup(session.close)
        self.addCleanup(runtime.close)
        target = CombatTargetV1(
            "t389-revoked", "t389-goal", 1, runtime.observation.episode_id, "zombie-a",
        )
        driver.start(target, clock[0])
        profile = BehaviorProfileV0()

        for _ in range(15):
            if (driver.strike_driver is not None
                    and runtime.observation.field_profile == "interaction_v1"):
                break
            driver.tick(profile, clock[0] + TASK_LIMIT_NS)
        self.assertIsNotNone(driver.strike_driver)

        # Revoke single-identity engagement before adopting a preempted look report.
        rec = driver._current_record()
        rec.engagement = replace(
            rec.engagement, active=False, revocation_reason="authorization_revoked",
        )
        competing = runtime.register_ordered_source("recovery-look-revoked")
        obs = runtime.observation
        runtime.submit_ordered_intent(OrderedIntentV1(
            competing, 1,
            ActionIntentV1(
                ordered_intent_id(competing, 1), competing.source_id, competing.episode_id,
                obs.sequence_id, ActionPriorityV0.SAFETY,
                clock[0], clock[0] + 250_000_000,
                look=LookV1(yaw_delta_degrees=5.0, pitch_delta_degrees=0.0),
            ),
        ))
        driver.tick(profile, clock[0] + TASK_LIMIT_NS)
        runtime.cancel_source(competing.source_id)
        runtime.unregister_ordered_source(competing)

        self.assertIn(
            driver.report.state,
            {MovingMeleePhase.CANCELLING.value, MovingMeleePhase.FAILED.value},
        )
        self.assertNotEqual(driver.report.reason, "strike_look_preempted")


class AirborneHoldHeightTests(unittest.TestCase):
    def test_airborne_hold_uses_known_ground_support_and_nav_admits(self):
        # Mirrors 3cd319/melee_pair_corner-r1: robot airborne +0.2751 above floor at y=64.0.
        clock, backend, runtime, session, reach = _make_airborne_reach(
            airborne_pos=(1.72, 64.2751, 1.90), on_ground=False, seed_world=True, seed=1,
        )
        self.addCleanup(session.close)
        self.addCleanup(runtime.close)

        own = runtime.observation.self_state.value
        dest = reach.hold_destination(own.position, "hold_strike_ready")
        self.assertAlmostEqual(dest.anchor.y, 64.0, places=6)
        self.assertLessEqual(dest.goal.region.min_y, 64.0)
        self.assertGreaterEqual(dest.goal.region.max_y, 64.0)
        self.assertEqual(reach.goal_surface_status(dest.goal), "available")

        reach.set_destination(dest, clock[0])
        gaze = GazeArbiter()
        profile = BehaviorProfileV0()
        for _ in range(6):
            prepared = reach.prepare(profile, clock[0] + 2_000_000_000, gaze)
            result = runtime.control_frame(
                reach.task(prepared.deadline_ns), profile, prepared.deadline_ns,
                proposals=prepared.proposals,
            )
            reach.adopt(result)
            self.assertNotEqual(reach.report.reason, "goal_surface_unavailable")
            self.assertNotIn(reach.status, {ReachStatus.UNREACHABLE, ReachStatus.ENDED})

    def test_airborne_hold_in_moving_melee_does_not_fail_goal_surface_unavailable(self):
        clock, backend, runtime, session, driver = _make_melee_harness(
            (ZombieSpawn("zombie-a", (0.5, 64.0, 2.3)),),
            yaw=0.0,
            seed=10,
        )
        self.addCleanup(session.close)
        self.addCleanup(runtime.close)
        target = CombatTargetV1(
            "t389-air-hold", "t389-goal", 1, runtime.observation.episode_id, "zombie-a",
        )
        driver.start(target, clock[0])
        profile = BehaviorProfileV0()
        driver.tick(profile, clock[0] + TASK_LIMIT_NS)

        # Put robot airborne and displaced (> _HOLD_REFRESH_BLOCKS from any prior hold)
        # so _hold builds a fresh hold destination from the airborne position, mirroring 3cd319.
        obs = runtime.observation
        air_pos = Vec3V0(obs.self_state.value.position.x + 1.0, 64.2751, obs.self_state.value.position.z)
        own = replace(
            obs.self_state.value,
            position=air_pos,
            velocity=Vec3V0(0.0, 0.19, 0.0),
            is_on_ground=False,
        )
        runtime._observation = replace(
            obs,
            self_state=replace(obs.self_state, value=own),
            position=FieldValueV0.valid(air_pos),
            is_on_ground=FieldValueV0.valid(False),
        )
        backend.state = replace(
            backend.state,
            position=(air_pos.x, air_pos.y, air_pos.z),
            velocity_blocks_per_tick=(0.0, 0.19, 0.0),
            on_ground=False,
        )

        driver._hold(air_pos, "hold_strike_ready", clock[0])
        dest = driver.reach.destination
        self.assertIsNotNone(dest)
        self.assertEqual(dest.kind, "hold")
        self.assertAlmostEqual(dest.anchor.y, 64.0, places=6)
        self.assertLessEqual(dest.goal.region.min_y, 64.0)
        self.assertGreaterEqual(dest.goal.region.max_y, 64.0)

        for _ in range(6):
            driver.tick(profile, clock[0] + TASK_LIMIT_NS)
            self.assertNotEqual(driver.reach.report.reason, "goal_surface_unavailable")
            self.assertNotEqual(driver.report.reason, "navigation_task_continuation_unavailable")
            self.assertNotEqual(driver.report.state, MovingMeleePhase.FAILED.value)

    def test_airborne_hold_with_unknown_support_preserves_existing_behavior(self):
        clock, backend, runtime, session, reach = _make_airborne_reach(
            airborne_pos=(1.72, 64.45, 1.90), on_ground=False, seed_world=False, seed=2,
        )
        self.addCleanup(session.close)
        self.addCleanup(runtime.close)

        own = runtime.observation.self_state.value
        dest = reach.hold_destination(own.position, "hold_strike_ready")
        self.assertEqual(dest.anchor, own.position)
        self.assertAlmostEqual(dest.goal.region.min_y, own.position.y - 0.1, places=6)
        self.assertAlmostEqual(dest.goal.region.max_y, own.position.y + 0.1, places=6)

    def test_on_ground_hold_unchanged(self):
        clock, backend, runtime, session, reach = _make_airborne_reach(
            airborne_pos=(1.72, 64.0, 1.90), on_ground=True, seed_world=True, seed=3,
        )
        self.addCleanup(session.close)
        self.addCleanup(runtime.close)

        own = runtime.observation.self_state.value
        dest = reach.hold_destination(own.position, "hold_strike_ready")
        self.assertEqual(dest.anchor, own.position)
        self.assertAlmostEqual(dest.goal.region.min_y, 63.9, places=6)
        self.assertAlmostEqual(dest.goal.region.max_y, 64.1, places=6)

    def test_follow_airborne_hold_uses_known_ground_support(self):
        scene = _flat_scene(-4, 6)
        scenario = Scenario(
            "t389_follow_airborne_hold", scene, (0.5, 64.0, 0.5), 0.0,
            (0.5, 64.0, 3.0), 0.5, 60,
        )
        follow_scene = FollowScene(
            name="t389_follow_airborne_hold",
            scenario=scenario,
            player_path=((0.5, 64.0, 3.0), (0.5, 64.0, 3.0)),
            player_speed=0.0,
        )
        clock = [100_000_000]
        backend = FollowingVisionBackend(
            clock, scene, scenario.start, 0.0, follow_scene=follow_scene,
        )
        trace = _RecordingTrace()
        with patch("mc2p.runtime.intent_sources.uuid4", return_value=UUID(int=4090)):
            runtime = PlayerRuntimeV1(backend, trace, lambda: clock[0])
            assert runtime.reset(ResetRequestV0(
                "reset-t389-follow", backend.episode, "test", 1, 10_000_000_000,
            )).succeeded
        seed_memory(runtime, scene)
        profiles = NavigationSessionProfiles.load(CONFIG)
        session = NavigationSession(
            "t389-follow", profiles,
            planner_worker=InlinePlannerWorker(),
            motion_worker=InlineMotionWorker(),
            observation_adapter=runtime.navigation_observation_adapter,
            clock_ns=lambda: clock[0],
        )
        self.addCleanup(session.close)
        self.addCleanup(runtime.close)
        nav = RuntimeNavigationDriver(runtime, session, clock_ns=lambda: clock[0])
        driver = KnownWorldFollowDriver(
            nav,
            task_id="t389-f-task",
            goal_id="t389-f-goal",
            target_track_id=TRACK_ID,
            target_entity_type="minecraft:player",
            profiles=profiles,
        )
        driver.start(clock[0])
        profile = BehaviorProfileV0()
        driver.tick(profile, clock[0] + 2_000_000_000)

        # Knock the follower airborne via backend state so the next observation is genuinely airborne.
        backend.state = replace(
            backend.state,
            position=(1.5, 64.45, 0.5),
            velocity_blocks_per_tick=(0.0, 0.19, 0.0),
            on_ground=False,
        )
        driver.tick(profile, clock[0] + 2_000_000_000)
        own = runtime.observation.self_state.value
        self.assertFalse(own.is_on_ground)
        self.assertGreater(own.position.y, 64.2)

        driver._hold(own.position, "target_lost_waiting", clock[0])
        dest = driver.reach.destination
        self.assertIsNotNone(dest)
        self.assertEqual(dest.kind, "hold")
        self.assertAlmostEqual(dest.anchor.y, 64.0, places=6)
        self.assertLessEqual(dest.goal.region.min_y, 64.0)
        self.assertGreaterEqual(dest.goal.region.max_y, 64.0)
        self.assertEqual(driver.reach.goal_surface_status(dest.goal), "available")


if __name__ == "__main__":
    unittest.main()
