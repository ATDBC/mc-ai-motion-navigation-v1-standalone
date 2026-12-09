"""Fixture-only unit tests for D173 melee gauge (no production driver calls)."""
from __future__ import annotations

import math
import random
import unittest

from mc2p.contracts.action_v1 import ActionSnapshotV1, MovementV1, SelectHotbarV1
from tests.sim.cow_mob import (
    COW_PANIC_DURATION_TICKS, COW_PANIC_RADIUS_BLOCKS, COW_SIZE,
    CowState, hurt_cow, step_cow,
)
from tests.sim.hostile_mobs import NOMINAL as ZOMBIE_NOMINAL, ZOMBIE_SIZE, _Zombie, step_zombie
from tests.sim.melee_gauge import (
    MeleeGaugeBackend, START, _scenario_start, armor_reduced_damage, gauge_scene,
)


class D173MeleeFixtureTests(unittest.TestCase):
    def _make_backend(self, scenario="duel_flat", *, hotbar=None, slot=0,
                      target_health=None, target_armor=None, cow_seed=173):
        backend = MeleeGaugeBackend(
            [100_000_000], gauge_scene(scenario), _scenario_start(scenario),
            scenario=scenario, action_timing_v3=True,
            hotbar=hotbar, selected_hotbar_slot=slot,
            target_health=target_health, target_armor=target_armor,
            cow_seed=cow_seed,
        )
        self.addCleanup(backend.close)
        return backend

    def test_zombie_attacks_only_when_attack_box_overlaps_and_uses_20_tick_cooldown(self):
        scene = gauge_scene("duel_flat")
        backend = self._make_backend("duel_flat", hotbar={0: ("minecraft:stone_sword", 1)})
        # Place zombie outside attack box (player half-width 0.3 + zombie half-width 0.3 + 0.8283 = 1.4283).
        backend._zombie.position = (START[0], START[1], START[2] + 2.2)
        backend.target = backend._zombie.position
        backend.advance(MovementV1())
        self.assertEqual(backend.robot_hits_taken, 0)
        self.assertEqual(backend.zombie_attack_range_ticks, 0)

        # Place zombie directly inside attack box; first attack should happen immediately (cooldown 0 -> 20).
        backend._zombie.position = (START[0], START[1], START[2] + 1.0)
        backend.target = backend._zombie.position
        backend.advance(MovementV1())
        self.assertEqual(backend.robot_hits_taken, 1)
        self.assertEqual(backend.zombie_attack_range_ticks, 1)
        self.assertEqual(backend._zombie.cooldown, ZOMBIE_NOMINAL.attack_cooldown_ticks)

        # Keep zombie in range for the next 19 ticks: cooldown blocks any second attack.
        for _ in range(19):
            backend._zombie.position = (
                backend.state.position[0], backend.state.position[1],
                backend.state.position[2] + 1.0,
            )
            backend.advance(MovementV1())
        self.assertEqual(backend.robot_hits_taken, 1)
        self.assertEqual(backend._zombie.cooldown, 1)

        # On the 20th tick after the first hit, cooldown reaches 0 and zombie attacks again.
        backend._zombie.position = (
            backend.state.position[0], backend.state.position[1],
            backend.state.position[2] + 1.0,
        )
        backend.advance(MovementV1())
        self.assertEqual(backend.robot_hits_taken, 2)
        self.assertEqual(backend._zombie.cooldown, 20)

    def test_zombie_knockback_applies_before_movement_and_robot_continues_below_zero_hp(self):
        backend = self._make_backend("duel_flat", hotbar={0: ("minecraft:stone_sword", 1)})
        # Put zombie at +z so knockback pushes robot toward -z on the exact hit tick.
        z_before = backend.state.position[2]
        backend._zombie.position = (START[0], START[1], START[2] + 1.0)
        backend.target = backend._zombie.position
        backend.advance(MovementV1())

        self.assertEqual(backend.robot_hits_taken, 1)
        self.assertEqual(backend.damage_taken, 3.0)
        # Because knockback executes before physics_step on the hit tick, robot already moved -z and lifted +y.
        self.assertLess(backend.state.position[2], z_before - 0.1)
        self.assertGreater(backend.state.position[1], START[1] + 0.1)
        self.assertFalse(backend.state.on_ground)
        events = backend.observation().damage_events
        self.assertTrue(events and events[-1].target_is_self and events[-1].damage_type == "minecraft:mob_attack")

        # Sustain 6 more hits (total 21 damage > 20 HP): robot_died flips True, observation stays alive & valid.
        # Put zombie behind robot (-z) so knockback pushes along the long +z floor.
        for _ in range(6):
            for _ in range(20):
                backend._zombie.position = (
                    backend.state.position[0], backend.state.position[1],
                    backend.state.position[2] - 1.0,
                )
                backend.advance(MovementV1())
        self.assertEqual(backend.robot_hits_taken, 7)
        self.assertEqual(backend.damage_taken, 21.0)
        self.assertAlmostEqual(backend.robot_raw_health, -1.0)
        self.assertTrue(backend.robot_died)
        obs = backend.observation()
        self.assertEqual(obs.self_state.value.health_points, 0.0)
        self.assertFalse(obs.is_dead.value)

    def test_held_weapon_sets_damage_and_cooldown_and_records_attack_details(self):
        hotbar = {
            0: ("minecraft:stone_sword", 1),
            1: ("minecraft:stone_axe", 1),
            2: ("minecraft:cobblestone", 64),
        }
        # Unarmored stationary target for exact damage + cooldown verification.
        for slot, expected_item, expected_dmg, full_ticks in (
            (0, "minecraft:stone_sword", 5.0, 13),
            (1, "minecraft:stone_axe", 9.0, 25),
            (2, "minecraft:cobblestone", 1.0, 5),
            (3, None, 1.0, 5),
        ):
            with self.subTest(slot=slot, item=expected_item):
                backend = self._make_backend("still", hotbar=hotbar, slot=slot, target_armor=0.0)
                backend.target = (START[0], START[1], START[2] + 2.0)
                row = backend.attack_target()
                self.assertEqual(row["outcome"], "hit")
                self.assertEqual(row["held_item"], expected_item)
                self.assertAlmostEqual(row["cooldown"], 1.0)
                self.assertAlmostEqual(row["damage"], expected_dmg)
                self.assertEqual(backend.cooldown, 0.0)
                for _ in range(full_ticks - 1):
                    backend.advance(MovementV1())
                self.assertLess(backend.cooldown, 1.0)
                backend.advance(MovementV1())
                self.assertEqual(backend.cooldown, 1.0)

        # Armor 3 (zombie natural 2 + leather helmet 1) matches vanilla-facts.md.
        self.assertAlmostEqual(armor_reduced_damage(5.0, 3.0), 4.88, places=6)
        self.assertAlmostEqual(armor_reduced_damage(9.0, 3.0), 8.784, places=6)

        # Legacy scene without hotbar keeps stone sword (5.0 damage, 1.6 attack speed).
        legacy = self._make_backend("still", hotbar=None)
        legacy.target = (START[0], START[1], START[2] + 2.0)
        row = legacy.attack_target()
        self.assertEqual(row["held_item"], "minecraft:stone_sword")
        self.assertAlmostEqual(row["damage"], 5.0)

    def test_select_hotbar_resets_cooldown_only_when_slot_changes(self):
        hotbar = {0: ("minecraft:cobblestone", 64), 1: ("minecraft:stone_axe", 1), 2: ("minecraft:stone_sword", 1)}
        backend = self._make_backend("weapon_choice", hotbar=hotbar, slot=0)
        self.assertEqual(backend.cooldown, 1.0)

        # Selecting the already-selected slot does NOT reset cooldown or count a switch.
        same_action = ActionSnapshotV1(
            backend.episode, 1, backend.sequence, backend.clock[0] + 500_000_000,
            operation=SelectHotbarV1(0),
        )
        backend.step(same_action, backend.clock[0] + 1_000_000_000)
        self.assertEqual(backend.hotbar_switches, 0)
        self.assertEqual(backend.cooldown, 1.0)

        # Switching to slot 2 (stone_sword, speed 1.6 -> 0.08/tick) resets cooldown to 0 before the tick advances.
        switch_action = ActionSnapshotV1(
            backend.episode, 2, backend.sequence, backend.clock[0] + 500_000_000,
            operation=SelectHotbarV1(2),
        )
        res = backend.step(switch_action, backend.clock[0] + 1_000_000_000)
        self.assertEqual(backend.selected_hotbar_slot, 2)
        self.assertEqual(backend.hotbar_switches, 1)
        self.assertAlmostEqual(backend.cooldown, 1.6 / 20.0)
        self.assertAlmostEqual(res.observation.self_state.value.attack_cooldown, 1.6 / 20.0)

    def test_cow_40_tick_panic_window_5_block_destination_and_seed_replay(self):
        scene = gauge_scene("cow_flee")
        obstacles = [box for cell, blk in scene.solids.items() for box in scene.geometry(blk).world_boxes(cell)]
        cow = CowState((0.5, 64.0, 6.5))
        rng = random.Random(173)

        # Unhurt cow remains stationary.
        for tick in range(1, 15):
            disp = step_cow(cow, tick, obstacles, scene, rng)
            self.assertEqual(disp, (0.0, 0.0, 0.0))
            self.assertIsNone(cow.destination)

        # Hurt at tick 15 -> panic window lasts through tick 15 + 40 = 55.
        hurt_tick = 15
        hurt_cow(cow, (0.5, 64.0, 4.5), hurt_tick)
        self.assertEqual(cow.panic_until_tick, hurt_tick + COW_PANIC_DURATION_TICKS)

        seen_destinations = []
        peak_speed = 0.0
        choices_at_window_end = None
        for tick in range(hurt_tick + 1, hurt_tick + 120):
            pos_before = cow.position
            prev_dest = cow.destination
            step_cow(cow, tick, obstacles, scene, rng)
            if cow.destination is not None and cow.destination != prev_dest:
                # Destination must be chosen within horizontal 5 blocks of cow position.
                dist = math.hypot(cow.destination[0] - pos_before[0], cow.destination[2] - pos_before[2])
                self.assertLessEqual(dist, COW_PANIC_RADIUS_BLOCKS + 1e-6)
                seen_destinations.append((tick, cow.destination))
            if tick > hurt_tick + 12:
                peak_speed = max(peak_speed, math.hypot(cow.velocity[0], cow.velocity[2]))
            if tick == hurt_tick + COW_PANIC_DURATION_TICKS:
                choices_at_window_end = cow.destinations_chosen

        self.assertGreaterEqual(len(seen_destinations), 2)
        self.assertTrue(all(t <= hurt_tick + COW_PANIC_DURATION_TICKS for t, _ in seen_destinations))
        self.assertEqual(cow.destinations_chosen, choices_at_window_end)
        # Panicked cow accelerates toward ~0.352 b/t.
        self.assertGreater(peak_speed, 0.30)
        self.assertLess(peak_speed, 0.37)
        # After finishing its last in-window leg, cow settles to rest.
        self.assertIsNone(cow.destination)
        self.assertEqual(cow.move_velocity, (0.0, 0.0))

        # Determinism & wall containment inside cow_pen with identical seed.
        def run_pen(seed):
            b = self._make_backend("cow_pen", hotbar={0: ("minecraft:stone_sword", 1)}, cow_seed=seed)
            b._cow.position = (1.5, 64.0, 5.5)
            b.target = b._cow.position
            hurt_cow(b._cow, b.state.position, b.movement_tick + 1)
            traj = []
            for _ in range(50):
                b.advance(MovementV1())
                x, y, z = b._cow.position
                # Interior of 7x7 pen is x in [-2, 5), z in [2, 9); cow half-width 0.45 keeps it strictly inside.
                self.assertGreaterEqual(x - COW_SIZE[0] / 2, -2.0 - 1e-6)
                self.assertLessEqual(x + COW_SIZE[0] / 2, 5.0 + 1e-6)
                self.assertGreaterEqual(z - COW_SIZE[2] / 2, 2.0 - 1e-6)
                self.assertLessEqual(z + COW_SIZE[2] / 2, 9.0 + 1e-6)
                traj.append(b._cow.position)
            return traj

        self.assertEqual(run_pen(173), run_pen(173))
        self.assertNotEqual(run_pen(173), run_pen(999))

    def test_zombie_airborne_knockback_uses_vanilla_arc_without_ground_chase(self):
        from tests.sim.hostile_mobs import _box, knock_back_zombie

        scene = gauge_scene("duel_flat")
        obstacles = [box for cell, blk in scene.solids.items() for box in scene.geometry(blk).world_boxes(cell)]
        player_pos = (0.5, 64.0, 0.5)
        player_box = _box(player_pos, (0.6, 1.8, 0.6))
        mob = _Zombie("z1", (0.5, 64.0, 4.0))
        step_zombie(mob, player_box, player_pos, True, ZOMBIE_NOMINAL, obstacles, 1, pursuing=True)
        z0, y0 = mob.position[2], mob.position[1]

        knock_back_zombie(mob, player_pos, ZOMBIE_NOMINAL)
        max_lift = 0.0
        land_tick = None
        for t in range(1, 16):
            step_zombie(mob, player_box, player_pos, True, ZOMBIE_NOMINAL, obstacles, 1 + t, pursuing=True)
            max_lift = max(max_lift, mob.position[1] - y0)
            if mob.on_ground:
                land_tick = t
                break
        # Vanilla 1.21 non-sprint pursuing knockback: ~1.13 blocks back, ~0.965 lift, 10 ticks airborne.
        self.assertEqual(land_tick, 10)
        self.assertAlmostEqual(mob.position[2] - z0, 1.130, places=2)
        self.assertAlmostEqual(max_lift, 0.965, places=2)

    def test_client_position_tracking_lags_observations_only_and_is_off_for_legacy(self):
        from tests.sim.melee_gauge import (
            ClientEntityTracker, DUEL_SCENARIOS, SCENARIOS, scenario_definition,
        )

        # Scenario flag: enabled only for D173 new scenarios; disabled for legacy 14 + terrain_ledge.
        for name in SCENARIOS + ("terrain_ledge",):
            self.assertFalse(scenario_definition(name)["client_position_tracking"])
        for name in DUEL_SCENARIOS:
            self.assertTrue(scenario_definition(name)["client_position_tracking"])

        # Pure tracker: constant -0.115 b/t motion -> exact 3-tick steady-state lag (0.345 blocks).
        tracker = ClientEntityTracker((0.5, 64.0, 6.5))
        truth_z = 6.5
        lags = []
        for _ in range(12):
            tracker.step_client_tick()
            truth_z -= 0.115
            tracker.step_server_tracker((0.5, 64.0, truth_z), (0.0, 0.0, -0.115), True)
            lags.append(tracker.client_pos[2] - truth_z)
        for lag in lags[3:]:
            self.assertAlmostEqual(lag, 3 * 0.115, places=2)

        # Observation uses client position while hit detection checks server truth.
        backend = self._make_backend("duel_flat", hotbar={0: ("minecraft:stone_sword", 1)})
        backend._zombie.position = (0.5, 64.0, 4.5)  # server truth: 4.0 blocks away (> 3.0 reach)
        backend.target = backend._zombie.position
        backend._client_tracker.client_pos = (0.5, 64.0, 2.5)  # client sees target 2.0 blocks away
        obs = backend.observation()
        # Observation reports lagged client position (~2.0 blocks away), not server 4.0.
        self.assertAlmostEqual(obs.tracked_entity.value.relative_position.z, 2.0, places=3)
        # Server hit detection rejects attack because server truth is 4.0 > 3.0 blocks away.
        row = backend.attack_target()
        self.assertEqual(row["outcome"], "miss")
        self.assertEqual(backend.target_health, 40.0)


if __name__ == "__main__":
    unittest.main()
