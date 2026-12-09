"""Hand operations, observed item use, and hotbar selection (D173 and D175)."""
from __future__ import annotations

from collections.abc import Iterator, Mapping
from dataclasses import dataclass
from functools import lru_cache
import json
import math
from pathlib import Path
from types import MappingProxyType

from mc2p.contracts.action_v1 import ActionSnapshotV1, ReleaseUseItemV1, SelectHotbarV1, UseItemV1
from mc2p.contracts.common import ContractViolation, FieldStatusV0
from mc2p.contracts.observation_v2 import InventoryStateV2, ItemStackV2, ObservationSnapshotV2
from mc2p.contracts.observation_v3 import ObservationSnapshotV3
from mc2p.motion_nav.block_mining_traits import (
    BlockMiningCatalog,
    default_block_mining_catalog,
    estimate_break_ticks,
    tool_kind_for_item,
)
from mc2p.motion_nav.world_interaction import (
    MiningToolCheck,
    MiningToolPolicy,
    MiningToolSelection,
    PlacementMaterialCheck,
    PlacementMaterialPolicy,
    PlacementMaterialSelection,
)


_WEAPONS_CONFIG = Path(__file__).resolve().parents[2] / "config/combat/weapons-v1.json"
_SHIELD_ITEM = "minecraft:shield"
_DRAW_ITEM = "minecraft:bow"
CROSSBOW_ITEM = "minecraft:crossbow"
CROSSBOW_USE_GRACE_TICKS = 3
_RANGED_ITEMS = frozenset((_DRAW_ITEM, CROSSBOW_ITEM, "minecraft:trident"))
_BOW_USE_DURATION = 72_000
_BOW_FULL_DRAW_TICKS = 20
_ARROW_ITEMS = frozenset({"minecraft:arrow", "minecraft:spectral_arrow", "minecraft:tipped_arrow"})


@dataclass(frozen=True, slots=True)
class BlockingProfile:
    warmup_ticks: int
    movement_multiplier: float
    sprint_allowed: bool
    facing_half_angle_degrees: float


@dataclass(frozen=True, slots=True)
class WeaponProfile:
    item_id: str | None
    attack_damage: float
    attack_speed: float
    blocking: BlockingProfile | None = None

    @property
    def effective_dps(self) -> float:
        return self.attack_damage * 20.0 / max(20.0 / self.attack_speed, 10.0)


@dataclass(frozen=True, slots=True)
class WeaponProfiles:
    weapons: Mapping[str, WeaponProfile]
    default: WeaponProfile

    def profile_for(self, item_id: str | None) -> WeaponProfile:
        if item_id is None:
            return self.default
        return self.weapons.get(item_id, self.default)


@dataclass(frozen=True, slots=True)
class HandChoice:
    slot: int
    item_id: str


@dataclass(frozen=True, slots=True)
class UseState:
    is_using_item: bool
    active_hand: str | None
    item_use_ticks_remaining: int
    ticks_in_use: int
    episode_id: str
    sequence_id: int


def load_weapon_profiles(path: Path = _WEAPONS_CONFIG) -> WeaponProfiles:
    data = json.loads(Path(path).read_text(encoding="utf-8"))
    if data["schema_version"] != "mc2p.weapons.v1":
        raise ValueError("unsupported weapon configuration")
    raw_default = data["default"]
    default = WeaponProfile(
        item_id=None,
        attack_damage=float(raw_default["attack_damage"]),
        attack_speed=float(raw_default["attack_speed"]),
    )
    weapons: dict[str, WeaponProfile] = {}
    for entry in data["weapons"]:
        item_id = entry["item_id"]
        if item_id in weapons:
            raise ValueError(f"duplicate weapon profile: {item_id}")
        weapons[item_id] = WeaponProfile(
            item_id=item_id,
            attack_damage=float(entry.get("attack_damage", default.attack_damage)),
            attack_speed=float(entry.get("attack_speed", default.attack_speed)),
            blocking=BlockingProfile(**entry["blocking"]) if "blocking" in entry else None,
        )
    return WeaponProfiles(MappingProxyType(weapons), default)


@lru_cache(maxsize=1)
def default_weapon_profiles() -> WeaponProfiles:
    return load_weapon_profiles()


def choose_weapon(
    inventory: InventoryStateV2,
    profiles: WeaponProfiles | None = None,
) -> HandChoice | None:
    if type(inventory) is not InventoryStateV2:
        raise ContractViolation("weapon selection requires formal inventory state")
    catalog = default_weapon_profiles() if profiles is None else profiles
    selected_slot = inventory.selected_hotbar_slot
    best_key: tuple[float, bool, float, int] | None = None
    best_choice: HandChoice | None = None
    for slot, stack in enumerate(inventory.main[:9]):
        if stack.empty or stack.item_id is None or stack.item_id in _RANGED_ITEMS:
            continue
        profile = catalog.weapons.get(stack.item_id)
        if profile is None or profile.blocking is not None:
            continue
        key = (
            round(profile.effective_dps, 9),
            slot == selected_slot,
            profile.attack_speed,
            -slot,
        )
        if best_key is None or key > best_key:
            best_key = key
            best_choice = HandChoice(slot=slot, item_id=stack.item_id)
    return best_choice


def select_slot(slot: int) -> SelectHotbarV1:
    return SelectHotbarV1(slot)


def hold_use(hand: str) -> UseItemV1:
    return UseItemV1(hand)


def release_use() -> ReleaseUseItemV1:
    return ReleaseUseItemV1()


def begin_draw(choice: HandChoice, inventory: InventoryStateV2) -> SelectHotbarV1 | UseItemV1:
    """Select the bow first, then start or renew use once selection is observed."""
    selection = select_slot(choice.slot)
    if choice.item_id != _DRAW_ITEM or inventory.main[selection.slot].item_id != _DRAW_ITEM:
        raise ContractViolation("draw requires a bow in the chosen hotbar slot")
    if holding(inventory, choice):
        return hold_use("main_hand")
    return selection


def bow_choice(inventory: InventoryStateV2) -> HandChoice | None:
    if inventory.main_hand.item_id == _DRAW_ITEM:
        return HandChoice(inventory.selected_hotbar_slot, _DRAW_ITEM)
    for slot, stack in enumerate(inventory.main[:9]):
        if stack.item_id == _DRAW_ITEM:
            return HandChoice(slot, _DRAW_ITEM)
    return None


def melee_slot(inventory: InventoryStateV2, profiles: WeaponProfiles) -> int | None:
    """Choose a melee weapon, or put away a ranged weapon to fight bare-handed."""
    choice = choose_weapon(inventory, profiles)
    if choice is not None:
        return choice.slot
    if inventory.main_hand.item_id not in _RANGED_ITEMS:
        return None
    slots = (slot for slot in range(9) if inventory.main[slot].item_id not in _RANGED_ITEMS)
    return min(slots, key=lambda slot: not inventory.main[slot].empty, default=None)


def bow_abort_slot(inventory: InventoryStateV2, profiles: WeaponProfiles) -> int:
    slot = melee_slot(inventory, profiles)
    return (inventory.selected_hotbar_slot + 1) % 9 if slot is None else slot


def release_shot() -> ReleaseUseItemV1:
    """Release after the preceding frame has applied the shot's aim."""
    return release_use()


def abort_draw(fallback_slot: int) -> SelectHotbarV1:
    """Abort main-hand use by selecting a slot different from the drawing slot."""
    return select_slot(fallback_slot)


def cancel_use(
    owner: ActionSnapshotV1, *, observation_sequence_id: int, request_sequence_id: int,
    deadline_monotonic_ns: int,
) -> ActionSnapshotV1:
    if type(owner.operation) is not UseItemV1:
        raise ContractViolation("use cancellation requires a hold request")
    return ActionSnapshotV1(
        owner.episode_id, request_sequence_id, observation_sequence_id, deadline_monotonic_ns,
        cancel_request_sequence_id=owner.request_sequence_id,
    )


def pull(use_ticks: int) -> float:
    """Return vanilla bow pull strength for elapsed use ticks."""
    x = use_ticks / _BOW_FULL_DRAW_TICKS
    return min(1.0, (x * x + 2 * x) / 3)


def bow_draw_ticks(observation: ObservationSnapshotV2 | ObservationSnapshotV3) -> int:
    """Read elapsed main-hand bow use from the observed vanilla countdown."""
    own = observation.self_state.value
    inventory = observation.inventory.value
    if (own is None or inventory is None or not own.is_using_item or own.active_hand != "main_hand"
            or inventory.main_hand.item_id != _DRAW_ITEM):
        return 0
    return max(0, _BOW_USE_DURATION - own.item_use_ticks_remaining)


def current_pull(observation: ObservationSnapshotV2 | ObservationSnapshotV3) -> float:
    return pull(bow_draw_ticks(observation))


def full_draw_ready(observation: ObservationSnapshotV2 | ObservationSnapshotV3) -> bool:
    return current_pull(observation) == 1.0


def arrow_count(inventory: InventoryStateV2) -> int:
    """Count loose bow-compatible arrows across the main inventory and offhand."""
    return sum(stack.count for stack in (*inventory.main, inventory.offhand)
               if stack.item_id in _ARROW_ITEMS)


def can_fire_bow(inventory: InventoryStateV2, *, game_mode: str = "survival") -> bool:
    """Creative supplies an arrow. Infinity requires one and spares only ordinary arrows."""
    has_bow = any(stack.item_id == _DRAW_ITEM for stack in (*inventory.main, inventory.offhand))
    return has_bow and (game_mode == "creative" or arrow_count(inventory) > 0)


def crossbow_loaded(stack: ItemStackV2) -> bool:
    return stack.charged_projectile_count > 0


def crossbow_choice(inventory: InventoryStateV2) -> HandChoice | None:
    """Prefer a charged hotbar crossbow, then the one already selected."""
    slots = (slot for slot in range(9) if inventory.main[slot].item_id == CROSSBOW_ITEM)
    slot = min(slots, key=lambda slot: (not crossbow_loaded(inventory.main[slot]),
                                       slot != inventory.selected_hotbar_slot, slot), default=None)
    return None if slot is None else HandChoice(slot, CROSSBOW_ITEM)


def begin_load(choice: HandChoice, inventory: InventoryStateV2) -> SelectHotbarV1 | UseItemV1:
    """Select an empty crossbow, then hold use once selection is observed."""
    selection = select_slot(choice.slot)
    stack = inventory.main[selection.slot]
    if choice.item_id != CROSSBOW_ITEM or stack.item_id != CROSSBOW_ITEM or crossbow_loaded(stack):
        raise ContractViolation("loading requires an empty crossbow in the chosen hotbar slot")
    if holding(inventory, choice):
        return hold_use("main_hand")
    return selection


def load_progress(observation: ObservationSnapshotV2 | ObservationSnapshotV3) -> float:
    """Read unenchanted main-hand crossbow progress from the observed countdown."""
    own = observation.self_state.value
    inventory = observation.inventory.value
    if (own is None or inventory is None or not own.is_using_item or own.active_hand != "main_hand"
            or inventory.main_hand.item_id != CROSSBOW_ITEM or crossbow_loaded(inventory.main_hand)):
        return 0.
    # The trajectory module imports threat facts, which also read the hand.
    from mc2p.skills.ballistics import ranged_profile_for

    profile = ranged_profile_for(CROSSBOW_ITEM)
    assert profile is not None
    full_ticks = profile.full_draw_ticks
    ticks = full_ticks + CROSSBOW_USE_GRACE_TICKS - own.item_use_ticks_remaining
    return min(1., max(0., ticks / full_ticks))


def load_ready(observation: ObservationSnapshotV2 | ObservationSnapshotV3) -> bool:
    return load_progress(observation) == 1.


def finish_load() -> ReleaseUseItemV1:
    """Release once load_ready is observed, then wait for the charged component."""
    return release_use()


def fire_loaded() -> UseItemV1:
    """Press use once with the observed loaded crossbow selected."""
    return hold_use("main_hand")


def abort_load(fallback_slot: int) -> SelectHotbarV1:
    """Switch to a different slot to clear active use without loading."""
    return select_slot(fallback_slot)


def use_state(
    observation: ObservationSnapshotV2 | ObservationSnapshotV3, previous: UseState | None = None,
) -> UseState | None:
    """Count verified active ticks from the vanilla remaining-use countdown."""
    group = observation.self_state
    own = group.value if group.status is FieldStatusV0.VALID else None
    if own is None:
        return None
    using = own.is_using_item
    active_hand = own.active_hand if using else None
    remaining = own.item_use_ticks_remaining if using else 0
    ticks = 0
    if (using and active_hand is not None and previous is not None and previous.is_using_item
            and active_hand == previous.active_hand
            and observation.episode_id == previous.episode_id):
        delta = previous.item_use_ticks_remaining - remaining
        if observation.sequence_id == previous.sequence_id and delta == 0:
            return previous
        if observation.sequence_id == previous.sequence_id + 1 and delta >= 0:
            ticks = previous.ticks_in_use + delta
    return UseState(using, active_hand, remaining, ticks, observation.episode_id, observation.sequence_id)


def movement_restriction() -> BlockingProfile:
    """Return the shield profile, whose movement fields are vanilla item-use rules."""
    profile = default_weapon_profiles().weapons[_SHIELD_ITEM].blocking
    assert profile is not None
    return profile


def offhand_blocking_profile(inventory: InventoryStateV2 | None) -> BlockingProfile | None:
    if inventory is None or inventory.offhand.empty:
        return None
    return blocking_profile_for(inventory.offhand.item_id)


def blocking_profile_for(item_id: str | None) -> BlockingProfile | None:
    return default_weapon_profiles().profile_for(item_id).blocking


def draw_item_id() -> str:
    return _DRAW_ITEM


def is_drawing(entity) -> bool:
    return entity.using_item and any(
        slot == entity.active_hand and item.item_id == _DRAW_ITEM
        for slot, item in entity.equipment
    )


def faces_damage(yaw_radians: float, dx: float, dz: float) -> bool:
    # LivingEntity.blockedByShield uses the horizontal source vector and a strict half-plane.
    return -math.sin(yaw_radians) * dx + math.cos(yaw_radians) * dz > 1e-12


def blocking_effective(
    observation: ObservationSnapshotV2 | ObservationSnapshotV3, state: UseState | None,
) -> bool:
    inventory = observation.inventory
    return (
        state is not None
        and state.episode_id == observation.episode_id
        and state.sequence_id == observation.sequence_id
        and state.is_using_item
        and state.active_hand == "off_hand"
        and inventory.status is FieldStatusV0.VALID
        and inventory.value.offhand.item_id == _SHIELD_ITEM
        and state.ticks_in_use >= movement_restriction().warmup_ticks
    )


def shield_probe_equipment() -> tuple[str, str]:
    """Main-hand and offhand item IDs for the stationary Fabric fixture."""
    return "minecraft:stone_sword", _SHIELD_ITEM


def holding(inventory: InventoryStateV2, choice: HandChoice) -> bool:
    if type(inventory) is not InventoryStateV2:
        raise ContractViolation("holding check requires formal inventory state")
    if type(choice) is not HandChoice:
        raise ContractViolation("holding check requires a typed hand choice")
    held = inventory.main_hand
    return (
        inventory.selected_hotbar_slot == choice.slot
        and not held.empty
        and held.item_id == choice.item_id
    )


def select_placement_material(
    inventory: InventoryStateV2,
    policy: PlacementMaterialPolicy,
    *,
    required_count: int = 1,
) -> PlacementMaterialCheck:
    """Single source of truth for hotbar placement material availability and slot selection."""
    if type(inventory) is not InventoryStateV2:
        raise ContractViolation("material selection requires formal inventory state")
    if type(policy) is not PlacementMaterialPolicy:
        raise ContractViolation("material selection requires a typed material policy")
    if type(required_count) is not int or required_count < 1:
        raise ContractViolation("material selection requires a positive block count")
    hotbar = inventory.main[:9]
    allowed = set(policy.allowed_block_ids)
    total_available = sum(
        stack.count for stack in hotbar
        if not stack.empty and stack.item_id in allowed
    )
    spendable = max(0, total_available - policy.reserve_count)
    if total_available == 0:
        return PlacementMaterialCheck(None, "no_allowed_placement_material", 0, 0)
    if spendable < required_count:
        return PlacementMaterialCheck(
            None, "insufficient_placement_materials", total_available, spendable,
        )
    selected_slot = inventory.selected_hotbar_slot
    held = inventory.main_hand
    if not held.empty and held.item_id in allowed:
        assert held.item_id is not None
        return PlacementMaterialCheck(
            PlacementMaterialSelection(
                slot=selected_slot,
                item_id=held.item_id,
                block_id=held.item_id,
                slot_count=held.count,
                total_available=total_available,
                spendable=spendable,
                requires_hotbar_switch=False,
            ),
            None,
            total_available,
            spendable,
        )
    for block_id in policy.allowed_block_ids:
        for slot, stack in enumerate(hotbar):
            if not stack.empty and stack.item_id == block_id:
                return PlacementMaterialCheck(
                    PlacementMaterialSelection(
                        slot=slot,
                        item_id=block_id,
                        block_id=block_id,
                        slot_count=stack.count,
                        total_available=total_available,
                        spendable=spendable,
                        requires_hotbar_switch=(slot != selected_slot),
                    ),
                    None,
                    total_available,
                    spendable,
                )
    return PlacementMaterialCheck(None, "no_allowed_placement_material", 0, 0)


def _hotbar_mining_candidates(
    inventory: InventoryStateV2, policy: MiningToolPolicy,
) -> Iterator[tuple[int, str | None, str, bool]]:
    if type(inventory) is not InventoryStateV2 or type(policy) is not MiningToolPolicy:
        raise ContractViolation("mining tool selection requires formal inventory and policy")
    for slot, stack in enumerate(inventory.main[:9]):
        if stack.damageable and stack.max_damage - stack.damage <= policy.min_durability_reserve:
            continue
        kind = tool_kind_for_item(stack.item_id)
        if kind is not None and kind in policy.allowed_tool_kinds:
            yield slot, stack.item_id, kind, stack.damageable
        elif not stack.damageable and "hand" in policy.allowed_tool_kinds:
            yield slot, None, "hand", False


def select_mining_tool(
    inventory: InventoryStateV2,
    target_block_id: str,
    policy: MiningToolPolicy,
    mining_catalog: BlockMiningCatalog | None = None,
) -> MiningToolCheck:
    catalog = mining_catalog if mining_catalog is not None else default_block_mining_catalog()
    fact = catalog.fact(target_block_id)
    if fact is None or fact.destroy_time < 0:
        return MiningToolCheck(None, "target_unbreakable")
    selected_slot = inventory.selected_hotbar_slot
    ranked = []
    for slot, item_id, kind, damageable in _hotbar_mining_candidates(inventory, policy):
        ticks = estimate_break_ticks(target_block_id, item_id, catalog)
        assert ticks is not None
        ranked.append((ticks, damageable, slot != selected_slot, slot, item_id, kind))
    if not ranked:
        return MiningToolCheck(None, "no_usable_mining_tool")
    ticks, _, switch, slot, item_id, kind = min(ranked)
    if ticks > policy.max_expected_break_ticks:
        return MiningToolCheck(None, "target_too_hard_for_tools")
    return MiningToolCheck(MiningToolSelection(slot, item_id, kind, ticks, switch), None)
