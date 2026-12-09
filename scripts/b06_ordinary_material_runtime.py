"""Fabric validation that ordinary full-cube materials share B06 motion profiles."""
from __future__ import annotations

from pathlib import Path

from mc2p.motion_nav.world_model import BlockPos, CellFact, CellKnowledge


ROOT = Path(__file__).resolve().parents[1]
CONFIG = ROOT / "config/motion-navigation"
ORDINARY_MATERIALS = (
    "minecraft:dirt",
    "minecraft:glass",
    "minecraft:grass_block",
    "minecraft:oak_planks",
    "minecraft:stone",
)
_SOURCE = "b06-ordinary-material"


def cell_matches_material(cell: CellFact, material: str) -> bool:
    return (
        type(cell) is CellFact
        and cell.knowledge is CellKnowledge.BLOCK
        and cell.block is not None
        and cell.block.material_key == material
    )
