"""Mining capabilities from the frozen vanilla Minecraft 1.21 client jar."""
from __future__ import annotations

from dataclasses import dataclass, field
from functools import cache
import json
import math
from pathlib import Path

from mc2p.contracts.common import ContractViolation
from mc2p.motion_nav.block_motion_traits import BLOCK_MOTION_FACTS_FILENAME


BLOCK_MINING_FACTS_FILENAME = "block-mining-facts-1_21.json"
_CONFIG = Path(__file__).resolve().parents[2] / "config/motion-navigation"
_TOOL_KINDS = ("pickaxe", "shovel", "axe", "hoe")
_TOOL_SPEEDS = {
    "wooden": 2.0,
    "stone": 4.0,
    "iron": 6.0,
    "diamond": 8.0,
    "netherite": 9.0,
    "golden": 12.0,
}
_TIER_RANKS = {
    "none": 0,
    "wooden": 1,
    "golden": 1,
    "stone": 2,
    "iron": 3,
    "diamond": 4,
    "netherite": 4,
}
_TOOLS = {
    f"minecraft:{tier}_{kind}": (kind, speed, _TIER_RANKS[tier])
    for tier, speed in _TOOL_SPEEDS.items()
    for kind in _TOOL_KINDS
}
_EXCLUDED_BLOCKS = frozenset({
    "minecraft:tnt", "minecraft:spawner", "minecraft:trial_spawner",
    "minecraft:vault", "minecraft:budding_amethyst",
})


@dataclass(frozen=True, slots=True)
class BlockMiningFact:
    destroy_time: float
    requires_correct_tool: bool
    preferred_tool: str
    min_tool_tier: str

    def __post_init__(self) -> None:
        if (type(self.destroy_time) not in (int, float) or not math.isfinite(self.destroy_time)
                or type(self.requires_correct_tool) is not bool
                or self.preferred_tool not in ("none", *_TOOL_KINDS)
                or self.min_tool_tier not in ("none", "stone", "iron", "diamond")):
            raise ContractViolation("invalid vanilla block mining fact")


@dataclass(frozen=True, slots=True, eq=False)
class BlockMiningCatalog:
    _blocks: dict[str, BlockMiningFact] = field(repr=False)
    _gravity_blocks: frozenset[str] = field(default=frozenset(), repr=False)
    _safe_blocks: frozenset[str] = field(default=frozenset(), repr=False)
    _fluid_blocks: frozenset[str] = field(default=frozenset(), repr=False)
    _installed: bool = field(default=False, repr=False)

    @classmethod
    def load(cls, mining_path: Path, motion_path: Path) -> BlockMiningCatalog:
        try:
            mining = json.loads(mining_path.read_text("utf-8"))
            motion = json.loads(motion_path.read_text("utf-8"))
            motion_blocks = {
                block_id: fact for block_id, fact in motion["blocks"].items()
                if fact["registered_block"]
            }
            if (mining["schema_version"] != "mc2p.block-mining-facts.v1"
                    or motion["schema_version"] != "mc2p.block-motion-facts.v1"
                    or mining["minecraft_version"] != "1.21"
                    or motion["minecraft_version"] != "1.21"
                    or mining["source_jar_sha256"] != motion["source_jar_sha256"]
                    or mining["block_count"] != motion["block_count"]
                    or mining["block_count"] != len(motion_blocks)
                    or mining["blocks"].keys() != motion_blocks.keys()):
                raise ContractViolation("block mining facts do not match the frozen block motion facts")
            blocks = {block_id: BlockMiningFact(**values) for block_id, values in mining["blocks"].items()}
            fluids = frozenset(
                block_id for block_id, fact in motion_blocks.items()
                if "fluid" in fact.get("motion_effects", ())
                or all(recommendation["fluid"] for shape in fact["collision"]["shapes"]
                       for recommendation in shape["recommendations"])
            )
            safe = frozenset(
                block_id for block_id, fact in motion_blocks.items()
                if blocks[block_id].destroy_time >= 0
                and not fact["block_entity"]
                and block_id not in fluids
                and "hazard" not in fact.get("motion_effects", ())
                and not any(entry["declared_by"] == "WitherRoseBlock"
                            for entry in fact["contact_callbacks"].get("onEntityCollision", ()))
                and block_id not in _EXCLUDED_BLOCKS
                and not block_id.startswith("minecraft:infested_")
            )
            gravity = frozenset(block_id for block_id, fact in motion_blocks.items() if fact["gravity"])
            return cls(blocks, gravity, safe, fluids)
        except (KeyError, TypeError, ValueError, OSError) as error:
            if isinstance(error, ContractViolation):
                raise
            raise ContractViolation("block mining catalog is invalid") from error

    def __reduce__(self):
        if self._installed:
            return default_block_mining_catalog, ()
        return type(self), (self._blocks, self._gravity_blocks, self._safe_blocks, self._fluid_blocks)

    def fact(self, block_id: str) -> BlockMiningFact | None:
        return self._blocks.get(block_id)

    def is_gravity_block(self, block_id: str) -> bool:
        return block_id in self._gravity_blocks

    def is_safe_mineable_block(self, block_id: str) -> bool:
        return block_id in self._safe_blocks

    def is_fluid_block(self, block_id: str) -> bool:
        return block_id in self._fluid_blocks


@cache
def default_block_mining_catalog() -> BlockMiningCatalog:
    catalog = BlockMiningCatalog.load(
        _CONFIG / BLOCK_MINING_FACTS_FILENAME, _CONFIG / BLOCK_MOTION_FACTS_FILENAME,
    )
    object.__setattr__(catalog, "_installed", True)
    return catalog


def tool_kind_for_item(tool_item_id: str | None) -> str | None:
    tool = _TOOLS.get(tool_item_id)
    return None if tool is None else tool[0]


def estimate_break_ticks(
    block_id: str,
    tool_item_id: str | None,
    catalog: BlockMiningCatalog | None = None,
) -> int | None:
    """Return vanilla break ticks for a grounded player without active effects."""
    fact = (catalog if catalog is not None else default_block_mining_catalog()).fact(block_id)
    if fact is None or fact.destroy_time < 0:
        return None
    if fact.destroy_time == 0:
        return 1
    kind, speed, rank = _TOOLS.get(tool_item_id, (None, 1.0, 0))
    matches = kind == fact.preferred_tool
    if not matches:
        speed = 1.0
    can_harvest = (
        not fact.requires_correct_tool
        or (matches and rank >= _TIER_RANKS[fact.min_tool_tier])
    )
    delta = speed / (fact.destroy_time * (30.0 if can_harvest else 100.0))
    return max(1, math.ceil(1.0 / delta))


def is_gravity_block(block_id: str) -> bool:
    return default_block_mining_catalog().is_gravity_block(block_id)


def is_safe_mineable_block(block_id: str) -> bool:
    return default_block_mining_catalog().is_safe_mineable_block(block_id)
