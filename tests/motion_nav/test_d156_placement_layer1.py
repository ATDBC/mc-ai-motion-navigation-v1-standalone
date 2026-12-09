from __future__ import annotations

from dataclasses import replace
from pathlib import Path
import unittest

from mc2p.contracts.action_receipt import behavior_receipt_from_mapping
from mc2p.contracts.action_v1 import (
    InteractBlockV1, LookV1, MovementV1, SelectHotbarV1,
)
from mc2p.contracts.behavior import BehaviorProfileV0
from mc2p.contracts.common import ContractViolation
from mc2p.contracts.observation_v2 import InventoryStateV2, ItemStackV2
from mc2p.contracts.reset import ResetRequestV0, ResetResultV0
from mc2p.motion_nav.actions.profiles import ActionProfiles
from mc2p.motion_nav.air_motion import AirMotionProfile
from mc2p.motion_nav.block_motion_traits import default_block_motion_catalog
from mc2p.motion_nav.bridge_planner import BridgePlacementPolicy
from mc2p.motion_nav.movement_transition import GoalState, GoalSupport, MovementMode
from mc2p.motion_nav.navigation_owners import GoalRequestLedger
from mc2p.motion_nav.navigation_session import NavigationSession, NavigationSessionProfiles
from mc2p.motion_nav.runtime_adapter import NavigationObservationAdapter
from mc2p.motion_nav.hand import select_placement_material
from mc2p.motion_nav.world_interaction import (
    BlockPlacementTransaction,
    InteractionKind,
    PlacementMaterialPolicy,
    PlacementPosture,
    PlacementState,
    RequiredInteraction,
)
from mc2p.motion_nav.world_model import Aabb
from mc2p.runtime.backend_v1 import BackendStepResultV1
from mc2p.runtime.player_runtime_v1 import PlayerRuntimeV1
from mc2p.skills.block_placement_driver import RuntimeBlockPlacementDriver
from mc2p.skills.world_change_navigation_driver import RuntimeWorldChangeNavigationDriver
from tests.motion_nav.test_b11_block_placement import (
    DESTINATION, SUPPORT, WORK_POSITION, observation, placement_scope, requirement,
)
from tests.motion_nav.test_b11_world_change_navigation import _WorldChangeBackend
from tests.motion_nav.test_navigation_session import _InlinePlanner
from tests.sim.backend import Scene
from tests.sim.runner import seed_memory
from tests.test_action_receipt import receipt_value
from tests.test_player_runtime import _RecordingTrace


_EMPTY = ItemStackV2(True, None, 0, 0, 0, False, None)


def _stack(item_id: str, count: int) -> ItemStackV2:
    return ItemStackV2(False, item_id, count, 0, 0, False, None)


def _inventory(
    slots: dict[int, tuple[str, int]],
    *,
    selected_slot: int = 0,
) -> InventoryStateV2:
    main = [_EMPTY] * 36
    for index, (item_id, count) in slots.items():
        if count > 0:
            main[index] = _stack(item_id, count)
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


class PlacementCatalogAndMaterialPolicyTests(unittest.TestCase):
    def test_catalog_accepts_stable_full_cubes_and_rejects_unsafe_blocks(self):
        catalog = default_block_motion_catalog()
        for allowed in (
            "minecraft:dirt",
            "minecraft:cobblestone",
            "minecraft:cobbled_deepslate",
            "minecraft:stone",
            "minecraft:netherrack",
            "minecraft:oak_planks",
        ):
            with self.subTest(allowed=allowed):
                self.assertTrue(catalog.allows_full_cube_placement(allowed))
        for rejected in (
            "minecraft:sand",
            "minecraft:gravel",
            "minecraft:white_concrete_powder",
            "minecraft:oak_slab",
            "minecraft:oak_stairs",
            "minecraft:oak_leaves",
            "minecraft:ice",
            "minecraft:slime_block",
            "minecraft:magma_block",
            "minecraft:tnt",
            "minecraft:barrel",
            "minecraft:crafting_table",
            "minecraft:note_block",
            "minecraft:bedrock",
            "minecraft:barrier",
            "minecraft:infested_stone",
        ):
            with self.subTest(rejected=rejected):
                self.assertFalse(catalog.allows_full_cube_placement(rejected))

    def test_material_policy_validates_against_catalog_and_selects_hotbar_slot(self):
        with self.assertRaises(ContractViolation):
            PlacementMaterialPolicy(("minecraft:sand",))
        with self.assertRaises(ContractViolation):
            PlacementMaterialPolicy(("minecraft:oak_slab",))
        with self.assertRaises(ContractViolation):
            PlacementMaterialPolicy(("minecraft:crafting_table",))
        with self.assertRaises(ContractViolation):
            PlacementMaterialPolicy(("minecraft:dirt", "minecraft:dirt"))

        policy = PlacementMaterialPolicy(
            ("minecraft:dirt", "minecraft:cobblestone"),
            reserve_count=2,
        )
        # Main hand already holds an allowed material -> no hotbar switch.
        inv_held = _inventory(
            {0: ("minecraft:cobblestone", 2), 3: ("minecraft:dirt", 2)},
            selected_slot=0,
        )
        check = select_placement_material(inv_held, policy, required_count=2)
        self.assertIsNone(check.failure_reason)
        assert check.selection is not None
        self.assertEqual(check.selection.slot, 0)
        self.assertEqual(check.selection.item_id, "minecraft:cobblestone")
        self.assertFalse(check.selection.requires_hotbar_switch)
        self.assertEqual(check.total_available, 4)
        self.assertEqual(check.spendable, 2)

        # Main hand holds pickaxe -> selects highest-priority allowed hotbar slot.
        inv_switch = _inventory(
            {
                0: ("minecraft:iron_pickaxe", 1),
                2: ("minecraft:cobblestone", 3),
                5: ("minecraft:dirt", 2),
                12: ("minecraft:dirt", 64),  # backpack ignored
            },
            selected_slot=0,
        )
        switched = select_placement_material(inv_switch, policy, required_count=1)
        self.assertIsNone(switched.failure_reason)
        assert switched.selection is not None
        self.assertEqual(switched.selection.slot, 5)
        self.assertEqual(switched.selection.item_id, "minecraft:dirt")
        self.assertTrue(switched.selection.requires_hotbar_switch)
        self.assertEqual(switched.total_available, 5)
        self.assertEqual(switched.spendable, 3)

        # Reserve prevents spending the last two blocks.
        inv_reserved = _inventory({4: ("minecraft:cobblestone", 2)}, selected_slot=0)
        reserved = select_placement_material(inv_reserved, policy, required_count=1)
        self.assertIsNone(reserved.selection)
        self.assertEqual(reserved.failure_reason, "insufficient_placement_materials")
        self.assertEqual(reserved.total_available, 2)
        self.assertEqual(reserved.spendable, 0)

    def test_required_interaction_posture_and_policy_invariants(self):
        standing = requirement()
        self.assertIs(standing.posture, PlacementPosture.STANDING)
        self.assertFalse(standing.requires_sneak)

        sneak_legacy = requirement(requires_sneak=True)
        self.assertIs(sneak_legacy.posture, PlacementPosture.SNEAK_EDGE)
        self.assertTrue(sneak_legacy.requires_sneak)

        sneak_typed = requirement(posture=PlacementPosture.SNEAK_EDGE)
        self.assertIs(sneak_typed.posture, PlacementPosture.SNEAK_EDGE)
        self.assertTrue(sneak_typed.requires_sneak)

        with self.assertRaises(ContractViolation):
            requirement(posture=PlacementPosture.STANDING, requires_sneak=True)

        policy = PlacementMaterialPolicy(("minecraft:cobblestone",))
        with self.assertRaises(ContractViolation):
            requirement(expected_item_id="minecraft:dirt", material_policy=policy)


class _HotbarPlacementBackend:
    action_schema_version = "mc2p.action-snapshot.v1"
    observation_schema_version = "mc2p.client_observation.v3"

    def __init__(self, clock, *, hotbar: dict[int, tuple[str, int]], selected_slot: int = 0):
        self.clock = clock
        self.hotbar = dict(hotbar)
        self.selected_slot = selected_slot
        self.placed_block: str | None = None
        self.actions = []
        self.sequence = 0

    def _observation(self, *, request_sequence_id, profile="interaction_v1"):
        base = observation(
            self.sequence,
            destination=self.placed_block or "air",
            targeted=profile == "interaction_v1",
            profile=profile,
        )
        inv = _inventory(self.hotbar, selected_slot=self.selected_slot)
        return replace(
            base,
            episode_id="episode-1",
            request_sequence_id=request_sequence_id,
            received_at_monotonic_ns=self.clock[0],
            inventory=replace(base.inventory, value=inv),
        )

    def reset(self, request):
        return ResetResultV0(
            request.request_id,
            request.episode_id,
            True,
            self._observation(request_sequence_id=None, profile="navigation_v1"),
        )

    def step(self, action, deadline, *, observation_request=None):
        self.actions.append(action)
        self.sequence += 1
        self.clock[0] += 50_000_000
        status = "executed"
        reason = "neutral"
        op = action.operation
        if type(op) is SelectHotbarV1:
            self.selected_slot = op.slot
            status = "pending_confirmation"
            reason = "selected_locally"
        elif op == InteractBlockV1(*SUPPORT, "east"):
            held = self.hotbar.get(self.selected_slot)
            if held is not None and held[1] > 0:
                item_id, count = held
                self.placed_block = item_id
                if count > 1:
                    self.hotbar[self.selected_slot] = (item_id, count - 1)
                else:
                    del self.hotbar[self.selected_slot]
                status = "pending_confirmation"
                reason = "block_use_dispatched"
        observed = self._observation(
            request_sequence_id=action.request_sequence_id,
            profile="interaction_v1" if observation_request is not None else "navigation_v1",
        )
        receipt = behavior_receipt_from_mapping({
            **receipt_value(
                episode_id=action.episode_id,
                generation_id=self.sequence,
                request_sequence_id=action.request_sequence_id,
                world_tick=observed.world_time_ticks.value,
                input_samples=self.sequence + 1,
                status=status,
                reason=reason,
            ),
            "schema_version": "mc2p.client_action_receipt.v3",
            "dropped_input_samples": 0,
            "oldest_retained_input_tick": self.sequence + 1,
            "input_applications": [{
                "schema_version": "mc2p.input-application.v1",
                "movement_tick_id": self.sequence + 1,
                "episode_id": action.episode_id,
                "request_sequence_id": action.request_sequence_id,
                "sampled_at_jvm_ns": self.sequence + 1,
                "state": "leased",
                "forward": float(action.movement.forward),
                "strafe": float(action.movement.strafe),
                "jump": action.movement.jump,
                "sneak": action.movement.sneak,
                "sprint": action.movement.sprint,
            }],
        })
        return BackendStepResultV1(observed, 0.0, False, False, receipt)

    def close(self):
        pass


class HotbarAutoSelectPlacementTests(unittest.TestCase):
    def test_driver_selects_allowed_hotbar_slot_then_places_and_confirms(self):
        clock = [200_000_000]
        backend = _HotbarPlacementBackend(
            clock,
            hotbar={0: ("minecraft:iron_pickaxe", 1), 3: ("minecraft:cobblestone", 4)},
            selected_slot=0,
        )
        runtime = PlayerRuntimeV1(backend, _RecordingTrace(), lambda: clock[0])
        reset = runtime.reset(ResetRequestV0(
            "reset-hotbar", "episode-1", "test", 1, 5_000_000_000,
        ))
        self.assertTrue(reset.succeeded)
        self.addCleanup(runtime.close)

        policy = PlacementMaterialPolicy(("minecraft:dirt", "minecraft:cobblestone"))
        req = requirement(
            expected_item_id="minecraft:dirt",
            expected_block_id="minecraft:dirt",
            material_policy=policy,
        )
        tx = BlockPlacementTransaction(req, computation_scope=placement_scope(req))
        driver = RuntimeBlockPlacementDriver(runtime, tx, clock_ns=lambda: clock[0])
        driver.start()

        for _ in range(8):
            driver.tick(BehaviorProfileV0(), clock[0] + 500_000_000)
            if tx.report.terminal and driver.source is None:
                break

        self.assertEqual(tx.report.state, PlacementState.COMPLETE, tx.report)
        self.assertEqual(tx.report.attempts, 1)
        self.assertEqual(backend.placed_block, "minecraft:cobblestone")
        self.assertEqual(backend.hotbar[3], ("minecraft:cobblestone", 3))
        self.assertIsNone(driver.source)

        ops = [action.operation for action in backend.actions if action.operation is not None]
        self.assertEqual(ops, [SelectHotbarV1(3), InteractBlockV1(*SUPPORT, "east")])
        switch_action = next(a for a in backend.actions if type(a.operation) is SelectHotbarV1)
        self.assertEqual(switch_action.movement, MovementV1())
        self.assertEqual(switch_action.look, LookV1())

    def test_reserve_count_blocks_placement_without_dispatching_operations(self):
        clock = [200_000_000]
        backend = _HotbarPlacementBackend(
            clock,
            hotbar={3: ("minecraft:cobblestone", 2)},
            selected_slot=3,
        )
        runtime = PlayerRuntimeV1(backend, _RecordingTrace(), lambda: clock[0])
        reset = runtime.reset(ResetRequestV0(
            "reset-reserve", "episode-1", "test", 1, 5_000_000_000,
        ))
        self.assertTrue(reset.succeeded)
        self.addCleanup(runtime.close)

        policy = PlacementMaterialPolicy(
            ("minecraft:cobblestone",), reserve_count=2,
        )
        req = requirement(
            expected_item_id="minecraft:cobblestone",
            expected_block_id="minecraft:cobblestone",
            material_policy=policy,
        )
        tx = BlockPlacementTransaction(req, computation_scope=placement_scope(req))
        driver = RuntimeBlockPlacementDriver(runtime, tx, clock_ns=lambda: clock[0])
        driver.start()

        driver.tick(BehaviorProfileV0(), clock[0] + 500_000_000)
        self.assertEqual(tx.report.state, PlacementState.FAILED)
        self.assertEqual(tx.report.reason, "placement_material_reserved")
        self.assertEqual(backend.actions, [])

    def test_world_change_driver_switches_hotbar_before_bridging(self):
        class _OffSlotBridgeBackend(_WorldChangeBackend):
            def __init__(self, clock):
                super().__init__(clock, gap_count=1, item_count=2)
                self.selected_slot = 0
                self.dirt_slot = 4

            def observation(self, *, request_sequence_id, interaction: bool):
                snap = super().observation(
                    request_sequence_id=request_sequence_id,
                    interaction=interaction,
                )
                slots = {}
                if self.item_count > 0:
                    slots[self.dirt_slot] = ("minecraft:dirt", self.item_count)
                inv = _inventory(slots, selected_slot=self.selected_slot)
                return replace(snap, inventory=replace(snap.inventory, value=inv))

            def step(self, action, deadline, *, observation_request=None):
                if type(action.operation) is SelectHotbarV1:
                    self.selected_slot = action.operation.slot
                return super().step(action, deadline, observation_request=observation_request)

        clock = [100_000_000]
        backend = _OffSlotBridgeBackend(clock)
        runtime = PlayerRuntimeV1(backend, _RecordingTrace(), lambda: clock[0])
        reset = runtime.reset(ResetRequestV0(
            "reset-offslot", "episode-b11-runtime", "test", 1, 10_000_000_000,
        ))
        self.assertTrue(reset.succeeded)
        self.addCleanup(runtime.close)
        seed_memory(runtime, Scene(
            {block.position: block.block_id for block in backend._blocks(False)
             if block.block_id != "minecraft:air"},
            ((-9, backend.goal_x + 9), (58, 72), (-9, 9)),
        ))
        profiles = NavigationSessionProfiles.load(
            Path(__file__).resolve().parents[2] / "config/motion-navigation",
        )
        profiles = replace(profiles, action_profiles=ActionProfiles({
            name: tuple(profile for profile in profiles.action_profiles.profiles_for(name)
                        if not isinstance(profile, AirMotionProfile))
            for name in profiles.action_profiles
        }))
        session = NavigationSession(
            "d156-hotbar-bridge",
            profiles,
            planner_worker=_InlinePlanner(),
            bridge_policy=BridgePlacementPolicy(maximum_blocks=1),
            clock_ns=lambda: clock[0],
        )
        self.addCleanup(session.close)
        driver = RuntimeWorldChangeNavigationDriver(runtime, session, clock_ns=lambda: clock[0])
        goal = GoalState(
            Aabb(backend.goal_x + 0.4, 63.95, 0.4, backend.goal_x + 0.6, 64.05, 0.6),
            GoalSupport.SOLID,
            frozenset({MovementMode.WALK}),
            frozenset({"standing"}),
            0.6,
        )
        driver.start("goal-offslot", 1, goal, clock[0])
        for _ in range(160):
            driver.tick(BehaviorProfileV0(), clock[0] + 500_000_000)
            if driver.report.terminal:
                break

        self.assertEqual(driver.report.state, "success", driver.report)
        self.assertEqual(driver.report.confirmed_placements, 1)
        ops = [a.operation for a in backend.actions if a.operation is not None]
        self.assertEqual(ops, [SelectHotbarV1(4), InteractBlockV1(0, 63, 0, "east")])
        driver.release()


if __name__ == "__main__":
    unittest.main()
