"""D173 step 2 tests: species/weapon profiles, hand selection, melee switching, and occlusion reacquire."""
from __future__ import annotations

from dataclasses import replace
import math
import unittest
from unittest.mock import patch
from uuid import UUID

from mc2p.contracts.action_v1 import ActionSnapshotV1, AttackEntityV1, SelectHotbarV1
from mc2p.contracts.behavior import BehaviorProfileV0
from mc2p.contracts.observation_v2 import InventoryStateV2, ItemStackV2
from mc2p.contracts.reset import ResetRequestV0
from mc2p.motion_nav import hand
from mc2p.motion_nav.navigation_session import NavigationSession, NavigationSessionProfiles
from mc2p.runtime.player_runtime_v1 import PlayerRuntimeV1
from mc2p.skills.fixed_melee import CombatTargetV1
from mc2p.skills.gaze_arbiter import GazeKind
from mc2p.skills.interaction_selection import (
    InteractionDependencies,
    InteractionRequest,
    InteractionTask,
    select_interaction,
)
from mc2p.skills.melee_strike_driver import TASK_LIMIT_NS
from mc2p.skills.threat_assessment import MobSpecies, load_species, load_species_profiles
from tests.follow_v3_fixtures import follow_snapshot
from tests.sim.backend import Perturbations, Scene
from tests.sim.exploration_search_worker import DeterministicExplorationSearchWorker
from tests.sim.melee_gauge import MeleeGaugeBackend, START, gauge_scene
from tests.sim.runner import CONFIG, InlineMotionWorker, InlinePlannerWorker, seed_memory
from tests.sim.runtime_faults import TRACK
from tests.test_player_runtime import _RecordingTrace


_EMPTY = ItemStackV2(True, None, 0, 0, 0, False, None)


def _stack(item_id: str, count: int = 1) -> ItemStackV2:
    return ItemStackV2(False, item_id, count, 0, 0, False, None)


def _inventory(slots: dict[int, tuple[str, int]], *, selected_slot: int = 0) -> InventoryStateV2:
    main = [_EMPTY] * 36
    for slot, (item_id, count) in slots.items():
        main[slot] = _stack(item_id, count)
    return InventoryStateV2(
        main=tuple(main),
        selected_hotbar_slot=selected_slot,
        head=_EMPTY,
        chest=_EMPTY,
        legs=_EMPTY,
        feet=_EMPTY,
        offhand=_EMPTY,
        main_hand=main[selected_slot],
    )


class RangedHandQueriesTests(unittest.TestCase):
    def test_bow_pull_matches_vanilla_release_threshold_and_cap(self):
        for ticks, strength in ((0, 0), (2, .07), (3, .1075), (20, 1), (22, 1)):
            with self.subTest(ticks=ticks):
                self.assertAlmostEqual(hand.pull(ticks), strength)

    def test_arrows_include_both_hands_without_counting_the_selected_slot_twice(self):
        inventory = replace(
            _inventory({0: ("minecraft:arrow", 2), 8: ("minecraft:spectral_arrow", 3),
                        30: ("minecraft:tipped_arrow", 4)}),
            offhand=_stack("minecraft:tipped_arrow", 5),
        )
        self.assertEqual(hand.arrow_count(inventory), 14)
        self.assertFalse(hand.can_fire_bow(inventory, game_mode="creative"))
        inventory = replace(inventory, offhand=_stack("minecraft:bow"))
        self.assertTrue(hand.can_fire_bow(inventory))

    def test_bow_needs_a_loose_arrow_in_survival_and_creative_can_supply_one(self):
        inventory = _inventory({11: ("minecraft:bow", 1), 12: ("minecraft:firework_rocket", 1)})
        self.assertFalse(hand.can_fire_bow(inventory))
        self.assertTrue(hand.can_fire_bow(inventory, game_mode="creative"))

    def test_loaded_crossbow_uses_its_own_projectiles_even_with_no_loose_arrows(self):
        crossbow = _stack("minecraft:crossbow")
        loaded = replace(crossbow, charged_projectile_count=3)
        self.assertFalse(hand.crossbow_loaded(crossbow))
        self.assertFalse(hand.crossbow_loaded(_stack("minecraft:bow")))
        self.assertTrue(hand.crossbow_loaded(loaded))
        self.assertEqual(hand.arrow_count(replace(_inventory({}), offhand=loaded)), 0)


def _build_melee_case(
    *,
    scenario: str = "still",
    hotbar: dict[int, tuple[str, int]] | None = None,
    selected_hotbar_slot: int = 0,
    scene: Scene | None = None,
    initial_target: tuple[float, float, float] | None = None,
):
    clock = [100_000_000]
    perturbations = Perturbations()
    perturbations.report_hurt_animation = True
    backend = MeleeGaugeBackend(
        clock,
        gauge_scene(scenario) if scene is None else scene,
        START,
        scenario=scenario,
        perturbations=perturbations,
        action_timing_v3=True,
        target_damage_event_source="self",
        hotbar=hotbar,
        selected_hotbar_slot=selected_hotbar_slot,
    )
    if initial_target is not None:
        backend.target = initial_target
    trace = _RecordingTrace()
    with patch("mc2p.runtime.intent_sources.uuid4", return_value=UUID(int=370)):
        runtime = PlayerRuntimeV1(backend, trace, lambda: clock[0])
        reset = runtime.reset(
            ResetRequestV0("reset-t370-" + scenario, backend.episode, "test", 1, 10_000_000_000)
        )
        assert reset.succeeded, reset.failure
    seed_memory(runtime, backend.scene)
    profiles = NavigationSessionProfiles.load(CONFIG)
    session = NavigationSession(
        "t370-" + scenario,
        profiles,
        planner_worker=InlinePlannerWorker(),
        motion_worker=InlineMotionWorker(),
        observation_adapter=runtime.navigation_observation_adapter,
        clock_ns=lambda: clock[0],
    )
    inbox = session._motion_result_inbox
    original = inbox.drain_once

    def drain(worker, sequence):
        inbox.attach_worker(worker)
        if not inbox.wait_for_receiver(timeout=10.0):
            raise AssertionError("motion inbox did not deliver")
        return original(worker, sequence)

    inbox.drain_once = drain
    selection = select_interaction(
        InteractionRequest(
            task=InteractionTask.ATTACK,
            target_track_id=TRACK,
            target_entity_type="minecraft:zombie",
            task_id="t370-task",
            goal_id="t370-goal",
        ),
        InteractionDependencies(
            runtime=runtime,
            navigation_session=session,
            profiles=profiles,
            clock_ns=lambda: clock[0],
            search_worker=DeterministicExplorationSearchWorker(),
        ),
    )
    driver = selection.skill
    return clock, backend, runtime, session, driver, trace


class HandAndProfilesTests(unittest.TestCase):
    def test_weapon_selection_rules_and_holding(self):
        profiles = hand.load_weapon_profiles()
        self.assertEqual(profiles.default.attack_damage, 1.0)
        self.assertEqual(profiles.default.attack_speed, 4.0)
        self.assertEqual(sum(profile.blocking is None for profile in profiles.weapons.values()), 12)

        # Stone sword (8.0 DPS) beats stone axe (7.2 DPS).
        inv_stone = _inventory(
            {0: ("minecraft:cobblestone", 16), 1: ("minecraft:stone_axe", 1), 2: ("minecraft:stone_sword", 1)},
            selected_slot=0,
        )
        choice = hand.choose_weapon(inv_stone, profiles)
        self.assertEqual(choice, hand.HandChoice(slot=2, item_id="minecraft:stone_sword"))
        self.assertFalse(hand.holding(inv_stone, choice))
        self.assertEqual(hand.select_slot(choice.slot), SelectHotbarV1(2))

        # Golden axe (7.0 DPS) beats golden sword (6.4 DPS).
        inv_gold = _inventory(
            {0: ("minecraft:golden_sword", 1), 4: ("minecraft:golden_axe", 1)},
            selected_slot=0,
        )
        self.assertEqual(
            hand.choose_weapon(inv_gold, profiles),
            hand.HandChoice(slot=4, item_id="minecraft:golden_axe"),
        )

        # Tie keeps currently selected hotbar slot.
        inv_tie_wood = _inventory(
            {0: ("minecraft:wooden_sword", 1), 3: ("minecraft:golden_sword", 1)},
            selected_slot=3,
        )
        tie_choice = hand.choose_weapon(inv_tie_wood, profiles)
        self.assertEqual(tie_choice, hand.HandChoice(slot=3, item_id="minecraft:golden_sword"))
        self.assertTrue(hand.holding(inv_tie_wood, tie_choice))

        inv_tie_same = _inventory(
            {1: ("minecraft:stone_sword", 1), 5: ("minecraft:stone_sword", 1)},
            selected_slot=5,
        )
        self.assertEqual(
            hand.choose_weapon(inv_tie_same, profiles),
            hand.HandChoice(slot=5, item_id="minecraft:stone_sword"),
        )

        # No weapon in hotbar returns None (items outside hotbar slots 0..8 are ignored).
        inv_none = _inventory(
            {0: ("minecraft:cobblestone", 64), 1: ("minecraft:iron_pickaxe", 1), 12: ("minecraft:diamond_sword", 1)},
            selected_slot=0,
        )
        self.assertIsNone(hand.choose_weapon(inv_none, profiles))

    def test_offhand_blocking_requires_observed_warmup_and_equipment(self):
        _, defensive_item = hand.shield_probe_equipment()
        inventory = replace(_inventory({}), offhand=_stack(defensive_item))

        def observation(sequence, remaining=72_000, active_hand="off_hand", episode="episode-1",
                        equipped=True):
            obs = follow_snapshot(sequence=sequence, episode=episode, self_changes=dict(
                is_using_item=active_hand is not None, active_hand=active_hand,
                item_use_ticks_remaining=remaining,
            ))
            return replace(obs, inventory=replace(
                obs.inventory, value=inventory if equipped else _inventory({}),
            ))

        first = observation(1)
        warm = observation(2, 71_996)
        ready = observation(3, 71_995)
        state = hand.use_state(first)
        self.assertEqual(state.ticks_in_use, 0)
        state = hand.use_state(warm, state)
        self.assertFalse(hand.blocking_effective(warm, state))
        state = hand.use_state(ready, state)
        self.assertEqual(state.ticks_in_use, 5)
        self.assertTrue(hand.blocking_effective(ready, state))
        self.assertEqual(hand.use_state(ready, state), state)
        self.assertFalse(hand.blocking_effective(observation(3, 71_995, equipped=False), state))
        for next_obs in (observation(4), observation(4, 71_994, "main_hand"),
                         observation(4, 0, None), observation(4, 71_994, episode="new")):
            self.assertEqual(hand.use_state(next_obs, state).ticks_in_use, 0)
        self.assertEqual(hand.movement_restriction(), hand.BlockingProfile(5, .2, False, 90.0))
        self.assertIsNone(hand.choose_weapon(_inventory({0: (defensive_item, 1)})))

    def test_cancel_use_references_the_hold_snapshot(self):
        owner = ActionSnapshotV1("episode", 6, 10, 100, operation=hand.hold_use("off_hand"),
                                 valid_for_ticks=20)
        cancel = hand.cancel_use(owner, observation_sequence_id=12,
                                 request_sequence_id=8, deadline_monotonic_ns=200)
        self.assertEqual(cancel, ActionSnapshotV1(
            "episode", 8, 12, 200, cancel_request_sequence_id=6,
        ))

    def test_species_profiles_single_source_of_truth(self):
        species = load_species()
        self.assertEqual(
            species,
            (
                MobSpecies(
                    entity_type="minecraft:zombie",
                    adult_min_height_blocks=1.8,
                    movement_speed_blocks_per_tick=0.115,
                    melee_box_expansion_blocks=0.8282856485126004,
                    ranged=False,
                    explodes=False,
                    aggro_range_blocks=35.0,
                ),
            ),
        )

        all_profiles = {profile.entity_type: profile for profile in load_species_profiles()}
        self.assertIn("minecraft:zombie", all_profiles)
        self.assertIn("minecraft:cow", all_profiles)

        zombie = all_profiles["minecraft:zombie"]
        self.assertEqual(zombie.engagement, "melee")
        self.assertEqual(zombie.attack_interval_ticks, 20)
        self.assertEqual(zombie.max_health_points, 20.0)
        self.assertEqual(zombie.natural_armor_points, 2.0)

        cow = all_profiles["minecraft:cow"]
        self.assertEqual(cow.engagement, "flee_when_hurt")
        self.assertEqual(cow.max_health_points, 10.0)
        self.assertEqual(cow.movement_speed_attribute, 0.2)
        self.assertEqual(cow.panic_window_ticks, 40)
        self.assertEqual(cow.panic_destination_radius_blocks, 5)
        self.assertEqual(cow.panic_speed_multiplier, 2.0)

    def test_melee_switches_to_best_weapon_once_before_first_attack(self):
        clock, backend, runtime, session, driver, trace = _build_melee_case(
            scenario="still",
            hotbar={
                0: ("minecraft:cobblestone", 16),
                1: ("minecraft:stone_axe", 1),
                2: ("minecraft:stone_sword", 1),
            },
            selected_hotbar_slot=0,
        )
        self.addCleanup(driver.close_resources_only)
        self.addCleanup(session.close)
        self.addCleanup(runtime.close)

        started = clock[0]
        driver.start(
            CombatTargetV1("t370-task", "t370-goal", 1, backend.episode, TRACK),
            started,
        )
        for _ in range(400):
            if driver.report.terminal:
                break
            old_seq = runtime.observation.sequence_id
            driver.tick(BehaviorProfileV0(), min(started + TASK_LIMIT_NS, clock[0] + 3_000_000_000))
            if not driver.report.terminal and runtime.observation.sequence_id == old_seq:
                backend.free_tick()

        self.assertTrue(driver.report.terminal)
        self.assertEqual(driver.report.reason, "target_dead")
        self.assertEqual(driver.report.weapon_switches, 1)
        self.assertEqual(backend.selected_hotbar_slot, 2)
        self.assertEqual(runtime.ordered_source_stats["active_sources"], 0)

        dispatched_ops = [
            payload["decision"].action.operation
            for kind, payload in trace.records
            if kind == "step"
            and payload.get("decision") is not None
            and payload["decision"].action.operation is not None
        ]
        switches = [i for i, op in enumerate(dispatched_ops) if type(op) is SelectHotbarV1]
        attacks = [i for i, op in enumerate(dispatched_ops) if type(op) is AttackEntityV1]
        self.assertEqual(len(switches), 1)
        self.assertEqual(dispatched_ops[switches[0]], SelectHotbarV1(2))
        self.assertTrue(attacks)
        self.assertLess(switches[0], attacks[0])

    def test_reacquire_vision_does_not_exhaust_when_occluded_by_known_solid_block(self):
        base = gauge_scene("still")
        walled = dict(base.solids)
        for x in range(-8, 10):
            for y in range(64, 68):
                walled[(x, y, 5)] = "minecraft:stone"
        scene = Scene(walled, base.volume)

        clock, backend, runtime, session, driver, _ = _build_melee_case(
            scenario="still", scene=scene, initial_target=(0.5, 64.0, 4.2),
        )
        self.addCleanup(driver.close_resources_only)
        self.addCleanup(session.close)
        self.addCleanup(runtime.close)

        started = clock[0]
        driver.start(
            CombatTargetV1("t370-task", "t370-goal", 1, backend.episode, TRACK),
            started,
        )
        self.assertIsNotNone(driver._last_direct_sighting)

        # Next tick advances the scripted "still" target to (0.5, 64.0, 6.5) behind the known z=5 wall.
        occluded_target_look_frames = 0
        for _ in range(45):
            if occluded_target_look_frames >= 30:
                break
            self.assertFalse(driver.report.terminal)
            before_yields = driver.report.reacquire_yield_frames
            gaze_yields_before = driver.gaze.yields
            old_seq = runtime.observation.sequence_id
            driver.tick(BehaviorProfileV0(), min(started + TASK_LIMIT_NS, clock[0] + 3_000_000_000))
            if (driver.report.reacquire_yield_frames > before_yields
                    and driver.gaze.last_kind is GazeKind.TARGET
                    and driver.gaze.yields == gaze_yields_before):
                occluded_target_look_frames += 1
            if not driver.report.terminal and runtime.observation.sequence_id == old_seq:
                backend.free_tick()

        self.assertFalse(driver.report.terminal)
        self.assertGreaterEqual(occluded_target_look_frames, 30)
        self.assertEqual(driver._reacquire_attempts, 0)
        self.assertGreaterEqual(driver.report.reacquire_yield_frames, 30)


if __name__ == "__main__":
    unittest.main()
