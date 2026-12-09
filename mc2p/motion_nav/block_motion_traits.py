"""Material capabilities from the frozen Minecraft 1.21 block-motion facts."""
from __future__ import annotations

from dataclasses import dataclass, field
from enum import StrEnum
from functools import cache
import json
from pathlib import Path

from mc2p.contracts.common import ContractViolation, require_identifier
from mc2p.motion_nav.environment_identity import FROZEN_ENVIRONMENT_ID
from mc2p.motion_nav.world_model import (
    BlockGeometry, BlockPos, CellKnowledge, WorldQueryCache, WorldView,
)


ORDINARY_GROUND_MODEL_ID = "ordinary-ground-v1"
BLOCK_MOTION_FACTS_FILENAME = "block-motion-facts-1_21.json"
BLOCK_REGISTRY_FILENAME = "vanilla-block-registry-1_21.json"
_CONFIG = Path(__file__).resolve().parents[2] / "config/motion-navigation"
_DEFAULT_PARAMETERS = (0.6, 1.0, 1.0)
_PARAMETER_FIELDS = ("slipperiness", "velocity_multiplier", "jump_velocity_multiplier")
_FULL_CUBE = ((0, 0, 0, 1, 1, 1),)
_LATER_SHAPE_SUFFIXES = ("_door", "_trapdoor", "_fence_gate", "_wall")
_LATER_MECHANISMS = frozenset({
    "minecraft:tripwire_hook", "minecraft:big_dripleaf_stem",
})
_EXCLUDED_CONTACT_IDS = frozenset({
    "minecraft:magma_block", "minecraft:campfire", "minecraft:soul_campfire",
    "minecraft:cactus", "minecraft:sweet_berry_bush", "minecraft:wither_rose",
    "minecraft:powder_snow", "minecraft:tripwire", "minecraft:farmland",
    "minecraft:turtle_egg", "minecraft:big_dripleaf",
})
_PLACEMENT_EXCLUDED_UTILITY_IDS = frozenset({
    "minecraft:bedrock", "minecraft:cartography_table", "minecraft:crafting_table",
    "minecraft:fletching_table", "minecraft:loom", "minecraft:note_block",
    "minecraft:observer", "minecraft:redstone_lamp", "minecraft:reinforced_deepslate",
    "minecraft:respawn_anchor", "minecraft:smithing_table",
    "minecraft:sponge", "minecraft:wet_sponge",
})
_PLACEMENT_EXCLUDED_PREFIXES = ("minecraft:infested_",)
_PLACEMENT_EXCLUDED_SUFFIXES = ("_copper_bulb", "_coral_block")


class TraitStatus(StrEnum):
    SUPPORTED = "supported"
    PASSABLE = "passable"
    DEFERRED = "deferred"
    UNSUPPORTED = "unsupported"


class MotionEffect(StrEnum):
    BOUNCY = "bouncy"
    CLIMBABLE = "climbable"
    CONDITIONAL_SUPPORT = "conditional_support"
    FLUID = "fluid"
    HAZARD = "hazard"
    SLIPPERY = "slippery"
    SURFACE_SLOWING = "surface_slowing"
    VOLUME_SLOWING = "volume_slowing"
    WORLD_CHANGE_RISK = "world_change_risk"


@dataclass(frozen=True, slots=True)
class BlockMotionClassification:
    status: TraitStatus
    material_key: str
    ground_model_id: str | None
    effects: frozenset[MotionEffect]
    reason_code: str


# Existing collision facts already carry canonical, sorted boxes for explicit shapes.
_Signature = tuple[str, tuple[tuple[float, ...], ...], bool]


@dataclass(frozen=True, slots=True)
class _BlockMotion:
    parameters: tuple[float, float, float]
    classifications: dict[_Signature, BlockMotionClassification]
    unmatched: BlockMotionClassification


def _validated_shape_family(material: str, family: str, varies_by: list[str]) -> bool:
    if material in _LATER_MECHANISMS or material.endswith(_LATER_SHAPE_SUFFIXES):
        return False
    if varies_by:
        return ((material.endswith("_slab") and family == "slab")
                or (material.endswith("_stairs") and family == "stairs")
                or (material == "minecraft:snow" and family in {"snow", "empty"}))
    if family == "dirt_path":
        return material == "minecraft:dirt_path"
    return family in {"full_cube", "slab", "stairs", "carpet", "empty"}


def _status_for(fact: dict, recommendation: dict, validated_family: bool,
                effects: frozenset[MotionEffect],
                parameters: tuple[float, float, float]) -> TraitStatus:
    use = recommendation["use"]
    if (not validated_family or effects or fact["collision"]["dynamic"]
            or fact["contact_callbacks"] or fact["external_contact_effects"]
            or recommendation["fluid"] or parameters != _DEFAULT_PARAMETERS):
        return TraitStatus.DEFERRED
    if use == "ordinary":
        return TraitStatus.SUPPORTED
    if use == "passable":
        return TraitStatus.PASSABLE
    return TraitStatus.DEFERRED


def _shape_signature(boxes: tuple[tuple[float, ...], ...], fluid: bool) -> _Signature:
    if not boxes:
        return "empty", (), fluid
    if boxes == _FULL_CUBE:
        return "full_cube", (), fluid
    return "boxes", boxes, fluid


def _classification(material: str, status: TraitStatus, family: str, kind: str,
                    effects: frozenset[MotionEffect]) -> BlockMotionClassification:
    if status is TraitStatus.SUPPORTED:
        if family == "full_cube":
            reason = "ordinary_ground_supported"
        elif kind == "full_cube":
            reason = "ordinary_shape_full_cube_supported"
        else:
            reason = "ordinary_shape_supported"
        return BlockMotionClassification(status, material, ORDINARY_GROUND_MODEL_ID, effects, reason)
    if status is TraitStatus.PASSABLE:
        return BlockMotionClassification(
            status, material, ORDINARY_GROUND_MODEL_ID, effects, "ordinary_occupancy_supported")
    return BlockMotionClassification(
        status, material, None, effects,
        "special_behavior_deferred" if effects else "motion_state_deferred")


@dataclass(frozen=True, slots=True, eq=False)
class BlockMotionCatalog:
    """One immutable capability index for the observed ID and collision signature."""

    registered_materials: frozenset[str]
    ordinary_support_materials: frozenset[str]
    effects_by_material: tuple[tuple[str, frozenset[MotionEffect]], ...]
    _full_cube_materials: frozenset[str] = field(repr=False)
    _blocks: dict[str, _BlockMotion] = field(repr=False)
    _placeable_full_cube_materials: frozenset[str] = field(default=frozenset(), repr=False)
    _installed: bool = field(default=False, repr=False)
    environment_id = FROZEN_ENVIRONMENT_ID
    minecraft_version = "1.21"

    def __reduce__(self):
        # The worker reuses its own installed index instead of receiving it per request.
        if self._installed:
            return default_block_motion_catalog, ()
        return type(self), (self.registered_materials, self.ordinary_support_materials,
                            self.effects_by_material, self._full_cube_materials, self._blocks,
                            self._placeable_full_cube_materials)

    @classmethod
    def load(cls, facts_path: Path, registry_path: Path) -> BlockMotionCatalog:
        if not isinstance(facts_path, Path) or not isinstance(registry_path, Path):
            raise ContractViolation("block motion catalog paths must be Path values")
        try:
            facts = json.loads(facts_path.read_text("utf-8"))
            registry = json.loads(registry_path.read_text("utf-8"))
            if (facts["schema_version"] != "mc2p.block-motion-facts.v1"
                    or registry["schema_version"] != "mc2p.vanilla-block-registry.v1"
                    or facts["minecraft_version"] != cls.minecraft_version
                    or registry["minecraft_version"] != cls.minecraft_version
                    or facts["source_jar_sha256"] != registry["source_jar_sha256"]):
                raise ContractViolation("block motion facts do not match the frozen registry")
            materials = tuple(registry["materials"])
            blocks = facts["blocks"]
            if (registry["material_count"] != len(materials)
                    or facts["registry_id_count"] != len(materials)
                    or materials != tuple(sorted(set(materials))) or set(materials) != blocks.keys()
                    or facts["block_count"] != sum(block["registered_block"] for block in blocks.values())
                    or facts["state_count"] != sum(block["state_count"] for block in blocks.values())):
                raise ContractViolation("block motion facts must cover the frozen registry")
            return cls._index(materials, blocks)
        except (KeyError, TypeError, ValueError, OSError) as error:
            if isinstance(error, ContractViolation):
                raise
            raise ContractViolation("block motion catalog is invalid") from error

    @classmethod
    def _index(cls, materials: tuple[str, ...], blocks: dict) -> BlockMotionCatalog:
        indexed = {}
        full_cube = set()
        placeable_full_cube = set()
        supports = set()
        effects_by_material = []
        for material in materials:
            require_identifier(material, "registered block material")
            fact = blocks[material]
            if not fact["registered_block"]:
                continue
            effects = frozenset(MotionEffect(tag) for tag in fact.get("motion_effects", ()))
            if effects:
                effects_by_material.append((material, effects))
            parameters = tuple(fact[key] for key in _PARAMETER_FIELDS)
            classifications = {}
            supports_material = False
            excluded_dry_support = False
            collision = fact["collision"]
            for shape in collision["shapes"]:
                family = shape["family"]
                if family == "full_cube" and material.endswith("_slab"):
                    # An oxidizable double slab can share the full-cube reference boxes.
                    family = "slab"
                boxes = tuple(tuple(box) for box in shape["boxes"])
                validated_family = _validated_shape_family(material, family, collision["varies_by"])
                for recommendation in shape["recommendations"]:
                    fluid = recommendation["fluid"]
                    signature = _shape_signature(boxes, fluid)
                    status = _status_for(fact, recommendation, validated_family, effects, parameters)
                    kind = signature[0]
                    if ((status is TraitStatus.SUPPORTED and not boxes)
                            or (status is TraitStatus.PASSABLE and boxes)):
                        raise ContractViolation(f"inconsistent collision and material usage for {material}")
                    result = _classification(material, status, family, kind, effects)
                    if classifications.setdefault(signature, result) != result:
                        raise ContractViolation(f"ambiguous observed motion signature for {material}")
                    if status is TraitStatus.SUPPORTED:
                        supports_material = True
                        if family == "full_cube":
                            full_cube.add(material)
                            if (not fact["gravity"]
                                    and not fact["block_entity"]
                                    and not fact["waterloggable"]
                                    and material not in _PLACEMENT_EXCLUDED_UTILITY_IDS
                                    and not material.startswith(_PLACEMENT_EXCLUDED_PREFIXES)
                                    and not material.endswith(_PLACEMENT_EXCLUDED_SUFFIXES)):
                                placeable_full_cube.add(material)
                    elif boxes and not fluid:
                        excluded_dry_support = True
                    if (status in {TraitStatus.SUPPORTED, TraitStatus.PASSABLE}
                            and (material in _EXCLUDED_CONTACT_IDS
                                 or material.endswith("_pressure_plate"))):
                        raise ContractViolation(f"hazard or trigger in ordinary motion catalog: {material}")
            if supports_material:
                # Low-level support queries report the IDs of actual dry contributors.
                if excluded_dry_support:
                    raise ContractViolation(f"ambiguous dry support states for {material}")
                supports.add(material)
            unmatched_status = TraitStatus.DEFERRED if effects else TraitStatus.UNSUPPORTED
            unmatched_reason = (
                "special_behavior_deferred" if effects else
                "ordinary_geometry_mismatch" if material in full_cube else
                "ordinary_shape_geometry_mismatch" if supports_material else
                "motion_behavior_unclassified"
            )
            indexed[material] = _BlockMotion(
                parameters, classifications,
                BlockMotionClassification(unmatched_status, material, None, effects, unmatched_reason),
            )
        return cls(frozenset(materials), frozenset(supports), tuple(effects_by_material),
                   frozenset(full_cube), indexed, frozenset(placeable_full_cube))

    def classify(self, geometry: BlockGeometry) -> BlockMotionClassification:
        if type(geometry) is not BlockGeometry:
            raise ContractViolation("block motion classification requires block geometry")
        material = geometry.material_key
        block = self._blocks.get(material)
        if block is None:
            return BlockMotionClassification(
                TraitStatus.UNSUPPORTED, material, None, frozenset(),
                "motion_behavior_unclassified" if material in self.registered_materials
                else "material_not_in_frozen_registry",
            )
        signature = (geometry.collision_kind, tuple(box.as_tuple() for box in geometry.boxes),
                     geometry.fluid)
        return block.classifications.get(signature, block.unmatched)

    def allows_occupancy(self, geometry: BlockGeometry, model_id: str) -> bool:
        """Accept modeled body contact. Collision clearance is checked separately."""
        return (model_id == ORDINARY_GROUND_MODEL_ID
                and self.classify(geometry).ground_model_id == model_id)

    def allows_support(self, geometry: BlockGeometry, model_id: str) -> bool:
        result = self.classify(geometry)
        return result.status is TraitStatus.SUPPORTED and result.ground_model_id == model_id

    def material_parameters(self, geometry: BlockGeometry) -> tuple[float, float, float] | None:
        """Sample movement scalars independently of support and body contact."""
        block = self._blocks.get(geometry.material_key)
        return block.parameters if block is not None and not geometry.fluid else None

    @property
    def horizontal_material_parameters(self) -> frozenset[tuple[float, float]]:
        return frozenset(block.parameters[:2] for block in self._blocks.values())

    @property
    def air_parameters(self) -> tuple[float, float, float]:
        return self._blocks["minecraft:air"].parameters

    @property
    def air_slipperiness(self) -> float:
        return self.air_parameters[0]

    @property
    def placeable_full_cube_materials(self) -> frozenset[str]:
        return self._placeable_full_cube_materials

    def allows_full_cube_placement(self, material: str) -> bool:
        """Accept stable, gravity-free, non-interactive full cubes for placement."""
        require_identifier(material, "placement block material")
        return material in self._placeable_full_cube_materials

    def materials_for_ground_model(self, model_id: str, *,
                                   include_shape_materials: bool = False) -> frozenset[str]:
        require_identifier(model_id, "ground model id")
        if type(include_shape_materials) is not bool:
            raise ContractViolation("shape material inclusion must be explicit")
        if model_id != ORDINARY_GROUND_MODEL_ID:
            raise ContractViolation("ground model is not present in the block motion catalog")
        return self.ordinary_support_materials if include_shape_materials else self._full_cube_materials


@cache
def default_block_motion_catalog() -> BlockMotionCatalog:
    catalog = BlockMotionCatalog.load(_CONFIG / BLOCK_MOTION_FACTS_FILENAME,
                                      _CONFIG / BLOCK_REGISTRY_FILENAME)
    object.__setattr__(catalog, "_installed", True)
    return catalog


def unsupported_motion_cells(
    catalog: BlockMotionCatalog,
    world: WorldView,
    positions: tuple[BlockPos, ...],
    ground_model_id: str,
    *,
    query_cache: WorldQueryCache | None = None,
) -> tuple[BlockPos, ...]:
    """Return known dependency blocks whose material has unmodeled player contact."""
    if (type(catalog) is not BlockMotionCatalog or type(world) is not WorldView
            or type(positions) is not tuple):
        raise ContractViolation("motion cell check requires catalog, world and immutable cells")
    require_identifier(ground_model_id, "motion cell ground model id")
    if query_cache is not None and (
            type(query_cache) is not WorldQueryCache
            or query_cache.world is not world):
        raise ContractViolation("motion cell query cache belongs to another world view")
    cell = world.cell if query_cache is None else query_cache.cell
    rejected = []
    for position in sorted(set(positions)):
        fact = cell(position)
        if fact.knowledge is CellKnowledge.BLOCK and not catalog.allows_occupancy(fact.block, ground_model_id):
            rejected.append(position)
    return tuple(rejected)
