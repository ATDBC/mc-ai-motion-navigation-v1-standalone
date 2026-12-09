"""D174 T390 tests: observing death of non-current and current authorised targets."""
from __future__ import annotations

from dataclasses import replace
import unittest
from unittest.mock import patch
from uuid import UUID

from mc2p.contracts.behavior import BehaviorProfileV0
from mc2p.contracts.observation import Vec3V0
from mc2p.contracts.observation_v2 import ItemStackV2, ObservationGroupV2, VisibleEntityV2
from mc2p.contracts.reset import ResetRequestV0
from mc2p.motion_nav.navigation_session import NavigationSession, NavigationSessionProfiles
from mc2p.runtime.player_runtime_v1 import PlayerRuntimeV1
from mc2p.skills.fixed_melee import MeleeEncounterV1
from mc2p.skills.moving_melee_driver import MovingMeleeDriver
from tests.sim import two_zombie_gauge as tzg
from tests.sim.backend import Scene
from tests.sim.exploration_search_worker import DeterministicExplorationSearchWorker
from tests.sim.hostile_mobs import HostileMobBackend, ZombieParameters, ZombieSpawn
from tests.sim.runner import CONFIG, InlineMotionWorker, InlinePlannerWorker, seed_memory
from tests.test_player_runtime import _RecordingTrace


def _make_harness(
    mobs: tuple[ZombieSpawn, ...],
    *,
    sword_sweep: bool = False,
    death_animation_ticks: int = 20,
    seed: int = 90,
):
    solids = {(x, 63, z): "minecraft:stone" for x in range(-14, 15) for z in range(-14, 18)}
    scene = Scene(solids, ((-14, 14), (63, 70), (-14, 17)))
    start = (0.5, 64.0, 0.5)
    clock = [100_000_000]
    backend = HostileMobBackend(
        clock, scene, start, 0.0,
        mobs=mobs,
        parameters=ZombieParameters(),
        player_attack_speed=tzg.STONE_SWORD_SPEED,
        player_attack_damage=tzg.STONE_SWORD_DAMAGE,
        hotbar=(tzg.STONE_SWORD_STACK,),
        selected_hotbar_slot=0,
        sword_sweep=sword_sweep,
        death_animation_ticks=death_animation_ticks,
    )
    trace = _RecordingTrace()
    with patch("mc2p.runtime.intent_sources.uuid4", return_value=UUID(int=3900 + seed)):
        runtime = PlayerRuntimeV1(backend, trace, lambda: clock[0])
        assert runtime.reset(ResetRequestV0(
            f"reset-t390-{seed}", backend.episode, "test", 1, 10_000_000_000,
        )).succeeded
    seed_memory(runtime, scene)
    profiles = NavigationSessionProfiles.load(CONFIG)
    session = NavigationSession(
        f"t390-{seed}", profiles,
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
    return clock, backend, runtime, session, driver, start


class NonCurrentDeathObservationTests(unittest.TestCase):
    def test_noncurrent_dying_pose_marks_dead_without_switching_or_searching(self):
        clock, backend, runtime, session, driver, start = _make_harness(
            (
                ZombieSpawn("zombie-a", (0.2, 64.0, 2.7), aggro=False, initial_health=15.0),
                ZombieSpawn("zombie-b", (1.2, 64.0, 3.2), aggro=False, initial_health=15.0),
            ),
            death_animation_ticks=20,
            seed=1,
        )
        try:
            driver.start_encounter(
                MeleeEncounterV1(frozenset({"minecraft:zombie"}), start, 24.0), clock[0],
            )
            self.assertEqual(driver.current_target_track_id, "zombie-a")
            self.assertEqual(driver.killed_track_ids, ())

            # Kill non-current zombie-b directly (simulating external / sweep death);
            # backend keeps it visible with pose="dying" for 20 ticks.
            mob_b = next(m for m in backend._mobs if m.track_id == "zombie-b")
            mob_b.health = 0.0
            driver.tick(BehaviorProfileV0(), clock[0] + 3_000_000_000)

            rec_b = driver._record_by_track_id("zombie-b")
            self.assertIsNotNone(rec_b)
            self.assertTrue(rec_b.dead)
            self.assertEqual(rec_b.dead_reason, "observed_dead")
            self.assertIn("zombie-b", driver.killed_track_ids)
            self.assertEqual(driver.killed_reasons.get("zombie-b"), "observed_dead")
            # Current target remains zombie-a; dead B is excluded from candidates.
            self.assertEqual(driver.current_target_track_id, "zombie-a")
            cand_ids = {
                c.track_id
                for c in driver._encounter_candidates(runtime.observation, clock[0])
            }
            self.assertNotIn("zombie-b", cand_ids)

            # Finish A: must complete promptly without switching to or searching for B.
            search_ticks = 0
            for _ in range(150):
                if driver.report.terminal:
                    break
                seq = runtime.observation.sequence_id
                driver.tick(BehaviorProfileV0(), clock[0] + 3_000_000_000)
                if driver.report.reason == "searching_last_seen":
                    search_ticks += 1
                if not driver.report.terminal and runtime.observation.sequence_id == seq:
                    backend.free_tick()
            self.assertTrue(driver.report.terminal)
            self.assertEqual(driver.report.state, "complete")
            self.assertEqual(driver.report.reason, "encounter_complete")
            self.assertEqual(set(driver.killed_track_ids), {"zombie-a", "zombie-b"})
            self.assertEqual(driver.lost_track_ids, ())
            self.assertEqual(search_ticks, 0)
            self.assertFalse(any(dst == "zombie-b" for _, _, dst, _ in driver.target_switches))
        finally:
            driver.close_resources_only()
            session.close()
            runtime.close()

    def test_disappearing_without_death_evidence_still_searches_and_does_not_credit_kill(self):
        clock, backend, runtime, session, driver, start = _make_harness(
            (
                ZombieSpawn("zombie-a", (0.2, 64.0, 2.7), aggro=False, initial_health=10.0),
                ZombieSpawn("zombie-b", (1.1, 64.0, 3.0), aggro=False, initial_health=0.32),
            ),
            sword_sweep=False,
            death_animation_ticks=20,
            seed=2,
        )
        try:
            driver.start_encounter(
                MeleeEncounterV1(frozenset({"minecraft:zombie"}), start, 24.0), clock[0],
            )
            self.assertEqual(driver.current_target_track_id, "zombie-a")
            driver.tick(BehaviorProfileV0(), clock[0] + 3_000_000_000)

            # B vanishes cleanly without any dead observation (e.g. walked away / unloaded).
            backend.client_unloaded_mobs.add("zombie-b")
            saw_search = False
            for _ in range(300):
                if driver.report.terminal:
                    break
                seq = runtime.observation.sequence_id
                driver.tick(BehaviorProfileV0(), clock[0] + 3_000_000_000)
                if driver.report.reason == "searching_last_seen":
                    saw_search = True
                if not driver.report.terminal and runtime.observation.sequence_id == seq:
                    backend.free_tick()
            self.assertTrue(driver.report.terminal)
            self.assertEqual(driver.killed_track_ids, ("zombie-a",))
            self.assertEqual(driver.lost_track_ids, ("zombie-b",))
            self.assertTrue(saw_search)
        finally:
            driver.close_resources_only()
            session.close()
            runtime.close()

    def test_unauthorised_dying_entity_is_ignored(self):
        clock, backend, runtime, session, driver, start = _make_harness(
            (ZombieSpawn("zombie-a", (0.5, 64.0, 4.5), aggro=False, initial_health=15.0),),
            death_animation_ticks=20,
            seed=3,
        )
        try:
            driver.start_encounter(
                MeleeEncounterV1(frozenset({"minecraft:zombie"}), start, 10.0), clock[0],
            )
            obs = runtime.observation
            perc = obs.perception.value
            assert perc is not None
            dying_cow = VisibleEntityV2(
                "cow-1", "minecraft:cow", None,
                Vec3V0(1.0, 0.0, 3.0), Vec3V0(0.0, 0.0, 0.0),
                0.0, 0.0, Vec3V0(0.9, 1.4, 0.9), "dying", True, (), 9,
            )
            far_zombie = VisibleEntityV2(
                "zombie-far", "minecraft:zombie", None,
                Vec3V0(0.0, 0.0, 15.0), Vec3V0(0.0, 0.0, 0.0),
                0.0, 0.0, Vec3V0(0.6, 1.95, 0.6), "dying", True, (), 9,
            )
            combined = tuple(sorted(
                perc.visible_entities + (dying_cow, far_zombie),
                key=lambda e: (
                    e.relative_position.x ** 2
                    + e.relative_position.y ** 2
                    + e.relative_position.z ** 2,
                    e.entity_type,
                    e.track_id,
                ),
            ))
            injected = replace(
                obs,
                sequence_id=obs.sequence_id + 1,
                perception=replace(
                    obs.perception,
                    value=replace(perc, visible_entities=combined),
                ),
            )
            runtime._observation = injected
            driver._observe(update_distance=False)
            self.assertNotIn("cow-1", driver.killed_track_ids)
            self.assertNotIn("zombie-far", driver.killed_track_ids)
            self.assertIsNone(driver._record_by_track_id("cow-1"))
            self.assertIsNone(driver._record_by_track_id("zombie-far"))
        finally:
            driver.close_resources_only()
            session.close()
            runtime.close()

    def test_current_target_dying_pose_without_tracked_entity_follows_target_dead_switch(self):
        clock, backend, runtime, session, driver, start = _make_harness(
            (
                ZombieSpawn("zombie-a", (0.2, 64.0, 4.5), aggro=False, initial_health=15.0),
                ZombieSpawn("zombie-b", (2.0, 64.0, 5.5), aggro=False, initial_health=15.0),
            ),
            death_animation_ticks=20,
            seed=4,
        )
        try:
            driver.start_encounter(
                MeleeEncounterV1(frozenset({"minecraft:zombie"}), start, 24.0), clock[0],
            )
            self.assertEqual(driver.current_target_track_id, "zombie-a")
            obs = runtime.observation
            perc = obs.perception.value
            assert perc is not None
            updated_vis = tuple(
                replace(e, pose="dying") if e.track_id == "zombie-a" else e
                for e in perc.visible_entities
            )
            injected = replace(
                obs,
                sequence_id=obs.sequence_id + 1,
                perception=replace(obs.perception, value=replace(perc, visible_entities=updated_vis)),
                tracked_entity=ObservationGroupV2.missing(
                    obs.world_time_ticks.value, "client_registered_entity", "not_requested",
                ),
            )
            runtime._observation = injected
            driver._observe(update_distance=False)
            rec_a = driver._record_by_track_id("zombie-a")
            self.assertIsNotNone(rec_a)
            self.assertTrue(rec_a.dead)
            self.assertEqual(rec_a.dead_reason, "observed_dead")
            self.assertIn("zombie-a", driver.killed_track_ids)
            # Existing target_dead switch path moves current target to zombie-b.
            driver._handle_target_dead(rec_a)
            self.assertEqual(driver.current_target_track_id, "zombie-b")
            self.assertTrue(
                any(src == "zombie-a" and dst == "zombie-b" and reason == "target_dead"
                    for _, src, dst, reason in driver.target_switches)
            )
        finally:
            driver.close_resources_only()
            session.close()
            runtime.close()

    def test_sweep_kill_gauge_scene_acceptance(self):
        row = tzg.run_two_zombie_trial("sweep_kill", 101)
        self.assertIsNone(row["exception"])
        self.assertTrue(row["terminal"])
        self.assertEqual(row["state"], "complete")
        self.assertEqual(row["reason"], "encounter_complete")
        self.assertTrue(row["both_killed"])
        self.assertEqual(row["sweep_kills"], ["zombie-b"])
        self.assertEqual(set(row["killed_track_ids"]), {"zombie-a", "zombie-b"})
        self.assertEqual(row["killed_reasons"].get("zombie-b"), "observed_dead")
        self.assertEqual(row["lost_track_ids"], [])
        self.assertEqual(row["search_last_seen_ticks"], 0)
        self.assertEqual(row["switches_after_kill"], 0)
        self.assertIsNotNone(row["post_last_kill_ticks"])
        self.assertLessEqual(row["post_last_kill_ticks"], 20)


if __name__ == "__main__":
    unittest.main()
