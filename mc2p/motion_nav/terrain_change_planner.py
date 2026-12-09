"""Layer-2 terrain-change transitions and cost-aware planning.

Single source of truth for movement-oriented block placement rules shared by both
known-map navigation and 3D exploration. Pure movement caches remain untouched;
every plan yields only the first confirmable Layer-1 RequiredInteraction (D025).
"""
from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass, replace
import heapq
import math
from typing import Literal

from mc2p.contracts.common import (
    ContractViolation,
    require_finite,
    require_identifier,
    require_nonnegative_int,
)
from mc2p.motion_nav.actions.profiles import ActionProfiles
from mc2p.motion_nav.block_mining_traits import (
    default_block_mining_catalog,
    estimate_break_ticks,
    tool_kind_for_item,
)
from mc2p.motion_nav.block_motion_traits import (
    BlockMotionCatalog,
    ORDINARY_GROUND_MODEL_ID,
    default_block_motion_catalog,
)
from mc2p.motion_nav.ground_modes import GroundModeProfile
from mc2p.motion_nav.ground_motion import GroundMotionProfile
from mc2p.motion_nav.known_map_planner import (
    KnownMapBounds,
    KnownMapSnapshot,
    PlannerStateKey,
    SurfacePlannerOptions,
    SurfacePlanningRequest,
    _SurfaceExpander,
    _surface_edge_cost_ticks,
    seconds_to_planning_ticks,
)
from mc2p.motion_nav.support_surfaces import SurfaceNodeId
from mc2p.motion_nav.world_interaction import (
    InteractionKind,
    MiningToolPolicy,
    PlacementMaterialPolicy,
    PlacementPosture,
    RequiredBlockMining,
    RequiredInteraction,
)
from mc2p.motion_nav.world_model import BlockGeometry, BlockPos, CellKnowledge, WorldView


_DIRECTIONS: tuple[tuple[int, int, str], ...] = (
    (-1, 0, "west"),
    (0, -1, "north"),
    (0, 1, "south"),
    (1, 0, "east"),
)
_OPPOSITE_FACE: dict[tuple[int, int], str] = {
    (-1, 0): "east",
    (1, 0): "west",
    (0, -1): "south",
    (0, 1): "north",
}
_PERPENDICULAR_DIRS: dict[tuple[int, int], tuple[tuple[int, int], tuple[int, int]]] = {
    (-1, 0): ((0, -1), (0, 1)),
    (1, 0): ((0, -1), (0, 1)),
    (0, -1): ((-1, 0), (1, 0)),
    (0, 1): ((-1, 0), (1, 0)),
}
_DEFAULT_JUMP_UP_TICKS = 12.0
_STANDING_FILL_WORK_OFFSET = 0.12
_STANDING_FILL_TOLERANCE = 0.25
_STANDING_STEP_TOLERANCE = 0.35
_SNEAK_BRIDGE_WORK_OFFSET = 0.62
_SNEAK_BRIDGE_TOLERANCE = 0.08
_JUMP_PILLAR_TOLERANCE = 0.18
_ADJACENT_BLOCK_OFFSETS = (
    (-1, 0, 0), (1, 0, 0), (0, -1, 0), (0, 1, 0), (0, 0, -1), (0, 0, 1),
)
MAX_HOTBAR_PLACEMENT_BLOCKS = 9 * 64


def _validate_task_budget(budget: int | None) -> None:
    if budget is not None and (type(budget) is not int or not 1 <= budget <= MAX_HOTBAR_PLACEMENT_BLOCKS):
        raise ContractViolation(
            f"terrain change task budget must be None or within 1..{MAX_HOTBAR_PLACEMENT_BLOCKS}"
        )


def _effective_budget(limit: int | None, remaining: int) -> int:
    clamped = max(0, remaining)
    return clamped if limit is None else min(limit, clamped)


class TerrainLedger:
    """Single mutable per-task ledger for terrain placement and mining budgets."""

    def __init__(
        self,
        placement_remaining: int,
        mining_remaining: int,
        recently_placed: frozenset[BlockPos] = frozenset(),
        settled_interaction_ids: frozenset[str] = frozenset(),
    ) -> None:
        require_nonnegative_int(placement_remaining, "terrain placement remainder")
        require_nonnegative_int(mining_remaining, "terrain mining remainder")
        if type(recently_placed) is not frozenset:
            raise ContractViolation("terrain ledger recently_placed must be frozenset")
        if type(settled_interaction_ids) is not frozenset:
            raise ContractViolation("terrain ledger settled_interaction_ids must be frozenset")
        for interaction_id in settled_interaction_ids:
            require_identifier(interaction_id, "settled interaction id")
        self._placement_remaining = placement_remaining
        self._mining_remaining = mining_remaining
        self._recently_placed: set[BlockPos] = set(recently_placed)
        self._settled_interaction_ids: set[str] = set(settled_interaction_ids)

    @property
    def placement_remaining(self) -> int:
        return self._placement_remaining

    @property
    def mining_remaining(self) -> int:
        return self._mining_remaining

    @property
    def recently_placed(self) -> frozenset[BlockPos]:
        return frozenset(self._recently_placed)

    @property
    def settled_interaction_ids(self) -> frozenset[str]:
        return frozenset(self._settled_interaction_ids)

    def settle(
        self,
        interaction_id: str,
        kind: Literal["placement", "mining"],
        destination: BlockPos | None = None,
    ) -> bool:
        require_identifier(interaction_id, "settled interaction id")
        if kind not in ("placement", "mining"):
            raise ContractViolation("terrain settlement kind must be placement or mining")
        if interaction_id in self._settled_interaction_ids:
            return False
        if kind == "mining":
            if self._mining_remaining < 1:
                raise ContractViolation("terrain mining budget is exhausted")
            self._mining_remaining -= 1
            self._settled_interaction_ids.add(interaction_id)
            return True
        if destination is None:
            raise ContractViolation("placement settlement requires destination")
        if self._placement_remaining < 1:
            raise ContractViolation("terrain placement budget is exhausted")
        self._placement_remaining -= 1
        self._recently_placed.add(destination)
        self._settled_interaction_ids.add(interaction_id)
        return True


@dataclass(frozen=True, slots=True)
class PlacementPolicy:
    material: PlacementMaterialPolicy = PlacementMaterialPolicy()
    task_budget: int | None = None
    block_cost_equiv_blocks: float = 4.0
    place_ticks_per_block: float = 25.0
    max_chain_blocks: int | None = None
    allow_standing_place: bool = True
    allow_sneak_bridge: bool = True
    allow_jump_pillar: bool = True
    allow_sneak_descend: bool = True

    def __post_init__(self) -> None:
        if type(self.material) is not PlacementMaterialPolicy:
            raise ContractViolation("placement policy requires a typed material policy")
        _validate_task_budget(self.task_budget)
        require_finite(self.block_cost_equiv_blocks, "block detour equivalent")
        if self.block_cost_equiv_blocks <= 0.0:
            raise ContractViolation("block detour equivalent must be positive")
        if (self.max_chain_blocks is not None
                and (type(self.max_chain_blocks) is not int or not 1 <= self.max_chain_blocks <= 8)):
            raise ContractViolation("terrain change max chain blocks must be None or within 1..8")
        require_finite(self.place_ticks_per_block, "placement ticks per block")
        if self.place_ticks_per_block < 0.0:
            raise ContractViolation("placement ticks per block must be non-negative")
        for flag_name in (
            "allow_standing_place",
            "allow_sneak_bridge",
            "allow_jump_pillar",
            "allow_sneak_descend",
        ):
            if type(getattr(self, flag_name)) is not bool:
                raise ContractViolation(f"terrain change flag {flag_name} must be bool")

    def initial_budget(self) -> int:
        return MAX_HOTBAR_PLACEMENT_BLOCKS if self.task_budget is None else self.task_budget

    def effective_budget(self, remaining_budget: int) -> int:
        return _effective_budget(self.task_budget, remaining_budget)

    def identity_key(self, remaining_budget: int) -> tuple:
        return (
            self.material.allowed_block_ids,
            self.material.reserve_count,
            self.effective_budget(remaining_budget),
            self.block_cost_equiv_blocks,
            self.max_chain_blocks,
            self.place_ticks_per_block,
            self.allow_standing_place,
            self.allow_sneak_bridge,
            self.allow_jump_pillar,
            self.allow_sneak_descend,
        )


@dataclass(frozen=True, slots=True)
class MiningPolicy:
    allowed_tool_kinds: tuple[str, ...] = ("pickaxe", "shovel", "axe", "hand")
    min_tool_durability_reserve: int = 2
    task_budget: int | None = None
    dig_equiv_blocks: float = 3.0
    unknown_thickness_equiv_blocks: float = 6.0
    require_known_exit_air: bool = True
    allow_horizontal_clear: bool = True
    allow_headroom_clear: bool = True
    max_expected_break_ticks: int = 100
    allow_stair_descend_clear: bool = True

    def __post_init__(self) -> None:
        if (type(self.allowed_tool_kinds) is not tuple or not self.allowed_tool_kinds
                or any(type(kind) is not str or kind not in ("pickaxe", "shovel", "axe", "hoe", "hand")
                       for kind in self.allowed_tool_kinds)):
            raise ContractViolation("mining allowed tool kinds must be a nonempty tuple of supported kinds")
        require_nonnegative_int(self.min_tool_durability_reserve, "mining tool durability reserve")
        require_nonnegative_int(self.max_expected_break_ticks, "maximum expected break ticks")
        if self.max_expected_break_ticks < 1:
            raise ContractViolation("maximum expected break ticks must be positive")
        _validate_task_budget(self.task_budget)
        for name in ("dig_equiv_blocks", "unknown_thickness_equiv_blocks"):
            value = getattr(self, name)
            require_finite(value, name)
            if value < 0.0:
                raise ContractViolation(f"{name} must be non-negative")
        for name in ("require_known_exit_air", "allow_horizontal_clear", "allow_headroom_clear",
                     "allow_stair_descend_clear"):
            if type(getattr(self, name)) is not bool:
                raise ContractViolation(f"mining flag {name} must be bool")

    def initial_budget(self) -> int:
        return MAX_HOTBAR_PLACEMENT_BLOCKS if self.task_budget is None else self.task_budget

    def effective_budget(self, remaining_budget: int) -> int:
        return _effective_budget(self.task_budget, remaining_budget)

    def identity_key(self, remaining_budget: int) -> tuple:
        return (
            self.allowed_tool_kinds,
            self.min_tool_durability_reserve,
            self.effective_budget(remaining_budget),
            self.dig_equiv_blocks,
            self.unknown_thickness_equiv_blocks,
            self.require_known_exit_air,
            self.allow_horizontal_clear,
            self.allow_headroom_clear,
            self.max_expected_break_ticks,
            self.allow_stair_descend_clear,
        )


@dataclass(frozen=True, slots=True)
class TerrainChangePolicy:
    placement: PlacementPolicy | None = PlacementPolicy()
    mining: MiningPolicy | None = None
    unknown_detour_factor: float = 1.0
    allow_shortcut_over_detour: bool = True
    maximum_search_nodes: int = 4096

    def __post_init__(self) -> None:
        if self.placement is not None and type(self.placement) is not PlacementPolicy:
            raise ContractViolation("terrain change placement must be PlacementPolicy or None")
        if self.mining is not None and type(self.mining) is not MiningPolicy:
            raise ContractViolation("terrain change mining must be MiningPolicy or None")
        require_finite(self.unknown_detour_factor, "unknown detour factor")
        if self.unknown_detour_factor < 1.0:
            raise ContractViolation("unknown detour factor must be at least 1.0")
        if type(self.allow_shortcut_over_detour) is not bool:
            raise ContractViolation("terrain change allow_shortcut_over_detour must be bool")
        if type(self.maximum_search_nodes) is not int or not 1 <= self.maximum_search_nodes <= 65_536:
            raise ContractViolation("terrain change search node budget is invalid")

    @property
    def has_placement(self) -> bool:
        return self.placement is not None

    @property
    def has_mining(self) -> bool:
        return self.mining is not None

    @property
    def is_enabled(self) -> bool:
        return self.has_placement or self.has_mining

    def initial_placement_budget(self) -> int:
        return 0 if self.placement is None else self.placement.initial_budget()

    def effective_placement_budget(self, remaining: int) -> int:
        return 0 if self.placement is None else self.placement.effective_budget(remaining)

    def initial_mining_budget(self) -> int:
        return 0 if self.mining is None else self.mining.initial_budget()

    def effective_mining_budget(self, remaining: int) -> int:
        return 0 if self.mining is None else self.mining.effective_budget(remaining)

    def identity_key(self, remaining_placement: int, remaining_mining: int = 0) -> tuple:
        placement = self.effective_placement_budget(remaining_placement)
        mining = self.effective_mining_budget(remaining_mining)
        return (
            None if placement <= 0 else self.placement.identity_key(placement),
            None if mining <= 0 else self.mining.identity_key(mining),
            self.unknown_detour_factor,
            self.allow_shortcut_over_detour,
            self.maximum_search_nodes,
        )


def normalize_terrain_change_policy(policy: TerrainChangePolicy | None) -> TerrainChangePolicy | None:
    if policy is None:
        return None
    if type(policy) is not TerrainChangePolicy:
        raise ContractViolation("terrain change policy must be TerrainChangePolicy or None")
    if policy.placement is None and policy.mining is None:
        return None
    return policy


TERRAIN_CHANGE_PRESET_NAMES: tuple[str, ...] = (
    "pure_locomotion",
    "conservative",
    "direct",
    "tunnel_and_bridge",
)
ENTITY_TERRAIN_CHANGE_MODES: tuple[str, ...] = ("off", "place", "place_dig")
_ENTITY_TERRAIN_CHANGE_BUDGET = 32
_PRESETS = {
    "pure_locomotion": (False, PlacementPolicy(), MiningPolicy(), 1.0),
    "conservative": (True, PlacementPolicy(), MiningPolicy(unknown_thickness_equiv_blocks=8.0), 1.0),
    "direct": (
        True, PlacementPolicy(block_cost_equiv_blocks=0.8, place_ticks_per_block=20.0),
        MiningPolicy(dig_equiv_blocks=1.0), 1.8,
    ),
    "tunnel_and_bridge": (
        True, PlacementPolicy(block_cost_equiv_blocks=0.2, place_ticks_per_block=10.0),
        MiningPolicy(dig_equiv_blocks=0.2, unknown_thickness_equiv_blocks=0.0,
                     require_known_exit_air=False), 2.5,
    ),
}
_UNSET = object()


def terrain_change_preset(
    name: str,
    *,
    allow_place: bool | None = None,
    allow_dig: bool | None = None,
    placement_budget: int | None = None,
    mining_budget: int | None = None,
    block_cost_equiv_blocks: float | None = None,
    place_ticks_per_block: float | None = None,
    max_chain_blocks: int | None = _UNSET,
    dig_equiv_blocks: float | None = None,
    unknown_thickness_equiv_blocks: float | None = None,
    require_known_exit_air: bool | None = None,
    unknown_detour_factor: float | None = None,
    allow_shortcut_over_detour: bool | None = None,
    maximum_search_nodes: int | None = None,
    material: PlacementMaterialPolicy | None = None,
    min_tool_durability_reserve: int | None = None,
) -> TerrainChangePolicy | None:
    if type(name) is not str or name not in _PRESETS:
        raise ContractViolation(f"unknown terrain change preset {name!r}")
    for flag, value in (("allow_place", allow_place), ("allow_dig", allow_dig)):
        if value is not None and type(value) is not bool:
            raise ContractViolation(f"terrain change preset {flag} must be bool or None")
    default_place, placement, mining, factor = _PRESETS[name]
    placement_overrides = dict(
        material=material,
        task_budget=placement_budget,
        block_cost_equiv_blocks=block_cost_equiv_blocks,
        place_ticks_per_block=place_ticks_per_block,
    )
    placement_overrides = {key: value for key, value in placement_overrides.items() if value is not None}
    if max_chain_blocks is not _UNSET:
        placement_overrides["max_chain_blocks"] = max_chain_blocks
    mining_overrides = dict(
        task_budget=mining_budget,
        dig_equiv_blocks=dig_equiv_blocks,
        unknown_thickness_equiv_blocks=unknown_thickness_equiv_blocks,
        require_known_exit_air=require_known_exit_air,
        min_tool_durability_reserve=min_tool_durability_reserve,
    )
    placement = replace(placement, **placement_overrides)
    mining = replace(mining, **{key: value for key, value in mining_overrides.items() if value is not None})
    return normalize_terrain_change_policy(TerrainChangePolicy(
        placement=placement if (default_place if allow_place is None else allow_place) else None,
        mining=mining if allow_dig else None,
        unknown_detour_factor=factor if unknown_detour_factor is None else unknown_detour_factor,
        allow_shortcut_over_detour=True if allow_shortcut_over_detour is None else allow_shortcut_over_detour,
        maximum_search_nodes=4096 if maximum_search_nodes is None else maximum_search_nodes,
    ))


def entity_terrain_change_policy(mode: str) -> TerrainChangePolicy | None:
    """Resolve an entity task terrain-change mode name to a policy."""
    if type(mode) is not str or mode not in ENTITY_TERRAIN_CHANGE_MODES:
        raise ContractViolation(f"unknown entity terrain change mode: {mode!r}")
    if mode == "off":
        return None
    if mode == "place":
        return terrain_change_preset(
            "conservative",
            allow_place=True,
            allow_dig=False,
            placement_budget=_ENTITY_TERRAIN_CHANGE_BUDGET,
        )
    return terrain_change_preset(
        "conservative",
        allow_place=True,
        allow_dig=True,
        placement_budget=_ENTITY_TERRAIN_CHANGE_BUDGET,
        mining_budget=_ENTITY_TERRAIN_CHANGE_BUDGET,
    )


@dataclass(frozen=True, slots=True)
class PlacementStep:
    """One concrete, first confirmable block placement at a real work surface."""

    kind: str
    work_node: SurfaceNodeId
    support: BlockPos
    face: str
    destination: BlockPos
    work_position: tuple[float, float, float]
    posture: PlacementPosture
    work_position_tolerance: float
    dependencies: tuple[BlockPos, ...]


@dataclass(frozen=True, slots=True)
class PlacementMacroEdge:
    """One bounded local terrain-change macro-edge over 1..K placed blocks."""

    start_node: SurfaceNodeId
    end_coords: tuple[int, float, int]
    placed_blocks: int
    move_ticks: float
    cost_ticks: float
    first_step: PlacementStep
    path: tuple[tuple[int, int, int], ...]


@dataclass(frozen=True, slots=True)
class MiningStep:
    """First block to clear from one standing work surface."""

    work_node: SurfaceNodeId
    target: BlockPos
    face: str
    expected_block_id: str
    work_position: tuple[float, float, float]
    dependencies: tuple[BlockPos, ...]
    expected_break_ticks: int
    work_position_tolerance: float = 0.35
    kind: str = "horizontal_clear"


@dataclass(frozen=True, slots=True)
class MiningMacroEdge:
    """A clearance and its follow-up move, handed off one observed block at a time."""

    start_node: SurfaceNodeId
    end_coords: tuple[int, float, int]
    mined_blocks: int
    move_ticks: float
    cost_ticks: float
    first_step: MiningStep
    path: tuple[BlockPos, ...]
    required_placements: int = 0


@dataclass(frozen=True, slots=True)
class TerrainChangePlan:
    """Next confirmable interaction, its work surface and total route cost."""

    requirement: RequiredInteraction | RequiredBlockMining
    work_node: SurfaceNodeId
    path: tuple[tuple[int, int, int], ...]
    required_placements: int
    expanded_nodes: int
    total_cost_ticks: float = 0.0
    step_kind: str = "sneak_bridge"
    required_minings: int = 0

    @property
    def interaction_kind(self) -> InteractionKind:
        return self.requirement.kind

    def __post_init__(self) -> None:
        if type(self.requirement) not in (RequiredInteraction, RequiredBlockMining):
            raise ContractViolation("terrain change plan requires an interaction")
        if type(self.work_node) is not SurfaceNodeId:
            raise ContractViolation("terrain change plan requires a work surface")
        if type(self.path) is not tuple or len(self.path) < 2:
            raise ContractViolation("terrain change plan requires a bounded path")
        require_nonnegative_int(self.required_placements, "terrain change placement count")
        require_nonnegative_int(self.required_minings, "terrain change mining count")
        if (self.required_placements if type(self.requirement) is RequiredInteraction
                else self.required_minings) < 1:
            raise ContractViolation("terrain change plan must budget its first interaction")
        if type(self.expanded_nodes) is not int or self.expanded_nodes < 1:
            raise ContractViolation("terrain change plan expansion count is invalid")


def placement_overhead_ticks(
    placed_blocks: int,
    walk_ticks_per_block: float,
    policy: TerrainChangePolicy,
) -> float:
    """Unified penalty + execution overhead in planning ticks for k placed blocks."""
    placement = policy.placement
    if placement is None:
        raise ContractViolation("placement overhead requires a placement policy")
    require_nonnegative_int(placed_blocks, "placed block count")
    return float(placed_blocks) * (
        float(placement.place_ticks_per_block)
        + float(placement.block_cost_equiv_blocks) * float(walk_ticks_per_block)
    )


def build_required_interaction(
    step: PlacementStep,
    *,
    request_id: str,
    goal_id: str,
    goal_revision: int,
    world_session: str,
    policy: TerrainChangePolicy,
    use_material_policy: bool = True,
    expected_item_id: str | None = None,
    expected_block_id: str | None = None,
) -> RequiredInteraction:
    """Convert one Layer-2 PlacementStep into a formal Layer-1 RequiredInteraction."""
    placement = policy.placement
    if placement is None:
        raise ContractViolation("placement interaction requires a placement policy")
    default_id = placement.material.allowed_block_ids[0]
    item_id = default_id if expected_item_id is None else expected_item_id
    block_id = item_id if expected_block_id is None else expected_block_id
    dx, dy, dz = step.destination
    return RequiredInteraction(
        interaction_id=f"{request_id}/place/{dx}/{dy}/{dz}",
        request_id=request_id,
        goal_id=goal_id,
        goal_revision=goal_revision,
        world_session=world_session,
        kind=InteractionKind.PLACE_BLOCK,
        support=step.support,
        face=step.face,
        destination=step.destination,
        expected_item_id=item_id,
        expected_block_id=block_id,
        work_position=step.work_position,
        dependencies=step.dependencies,
        requires_sneak=(step.posture is PlacementPosture.SNEAK_EDGE),
        work_position_tolerance=step.work_position_tolerance,
        posture=step.posture,
        material_policy=(placement.material if use_material_policy else None),
    )


def build_required_block_mining(
    step: MiningStep,
    *,
    request_id: str,
    goal_id: str,
    goal_revision: int,
    world_session: str,
    policy: TerrainChangePolicy,
) -> RequiredBlockMining:
    mining = policy.mining
    if mining is None:
        raise ContractViolation("mining interaction requires a mining policy")
    x, y, z = step.target
    return RequiredBlockMining(
        interaction_id=f"{request_id}/mine/{x}/{y}/{z}",
        request_id=request_id,
        goal_id=goal_id,
        goal_revision=goal_revision,
        world_session=world_session,
        kind=InteractionKind.MINE_BLOCK,
        target=step.target,
        face=step.face,
        expected_block_id=step.expected_block_id,
        work_position=step.work_position,
        dependencies=step.dependencies,
        tool_policy=MiningToolPolicy(
            mining.allowed_tool_kinds,
            mining.min_tool_durability_reserve,
            mining.max_expected_break_ticks,
        ),
        expected_break_ticks=step.expected_break_ticks,
        max_mining_ticks=max(30, step.expected_break_ticks * 3 + 20),
        work_position_tolerance=step.work_position_tolerance,
    )


def _is_known_air(world: WorldView, pos: BlockPos) -> bool:
    return world.cell(pos).knowledge is CellKnowledge.AIR


def _is_known_solid_full_support(
    world: WorldView,
    pos: BlockPos,
    catalog: BlockMotionCatalog,
) -> bool:
    fact = world.cell(pos)
    return (
        fact.knowledge is CellKnowledge.BLOCK
        and fact.block is not None
        and not fact.block.fluid
        and fact.block.collision_kind == "full_cube"
        and catalog.allows_support(fact.block, ORDINARY_GROUND_MODEL_ID)
    )


def _is_known_clickable_full_cube(world: WorldView, pos: BlockPos) -> bool:
    fact = world.cell(pos)
    return (
        fact.knowledge is CellKnowledge.BLOCK
        and fact.block is not None
        and not fact.block.fluid
        and fact.block.collision_kind == "full_cube"
    )


def _has_cliff_wall_above(
    world: WorldView,
    x: int,
    dest_y: int,
    z: int,
    *,
    max_above: int = 5,
) -> bool:
    """True when (x, dest_y, z) is unobserved directly below a known solid cliff column."""
    if world.cell((x, dest_y, z)).knowledge is not CellKnowledge.UNKNOWN:
        return False
    for dy in range(1, max_above + 1):
        fact = world.cell((x, dest_y + dy, z))
        if fact.knowledge is CellKnowledge.AIR:
            return False
        if _is_known_clickable_full_cube(world, (x, dest_y + dy, z)):
            return True
    return False


def _has_known_standing_headroom(world: WorldView, x: int, feet_y: int, z: int) -> bool:
    return _is_known_air(world, (x, feet_y, z)) and _is_known_air(world, (x, feet_y + 1, z))


def _inside_xz(bounds: KnownMapBounds, x: int, z: int) -> bool:
    return bounds.min_x <= x <= bounds.max_x and bounds.min_z <= z <= bounds.max_z


def _inside_y(bounds: KnownMapBounds, feet_y: int) -> bool:
    return bounds.min_feet_y <= feet_y <= bounds.max_feet_y


def _is_valid_landing(
    world: WorldView,
    x: int,
    feet_y: int,
    z: int,
    *,
    allow_speculative: bool,
    require_known_support: bool,
    catalog: BlockMotionCatalog,
) -> bool:
    support_pos = (x, feet_y - 1, z)
    if _is_known_solid_full_support(world, support_pos, catalog):
        if _has_known_standing_headroom(world, x, feet_y, z):
            return True
        if allow_speculative:
            return all(
                world.cell((x, feet_y + dy, z)).knowledge
                in {CellKnowledge.AIR, CellKnowledge.UNKNOWN}
                for dy in (0, 1)
            )
        return False
    if not allow_speculative or require_known_support:
        return False
    if world.cell(support_pos).knowledge is not CellKnowledge.UNKNOWN:
        return False
    return all(
        world.cell((x, feet_y + dy, z)).knowledge
        in {CellKnowledge.AIR, CellKnowledge.UNKNOWN}
        for dy in (0, 1)
    )


def _has_adjacent_wall_or_overhang(
    world: WorldView,
    wx: int,
    feet_y: int,
    wz: int,
    bounds: KnownMapBounds | None,
    catalog: BlockMotionCatalog,
) -> bool:
    """Require an adjacent visible cliff face or overhang lip before pillaring."""
    for dx, dz, _ in _DIRECTIONS:
        nx, nz = wx + dx, wz + dz
        if bounds is not None and not _inside_xz(bounds, nx, nz):
            continue
        for dy in (0, 1, 2):
            if _is_known_solid_full_support(world, (nx, feet_y + dy, nz), catalog):
                return True
    return False


def next_chained_placement_step(
    world: WorldView,
    previous_step_kind: str,
    previous_requirement: RequiredInteraction,
    *,
    catalog: BlockMotionCatalog | None = None,
) -> PlacementStep | None:
    """Build the next same-posture chained step only when real world facts allow it."""
    cat = default_block_motion_catalog() if catalog is None else catalog
    if previous_step_kind == "jump_pillar":
        wx, prev_y, wz = previous_requirement.destination
        next_feet_y = prev_y + 1
        next_support = (wx, prev_y, wz)
        next_dest = (wx, next_feet_y, wz)
        if not (_is_known_solid_full_support(world, next_support, cat)
                and _is_known_air(world, next_dest)
                and _is_known_air(world, (wx, next_feet_y + 1, wz))
                and _is_known_air(world, (wx, next_feet_y + 2, wz))
                and _has_adjacent_wall_or_overhang(world, wx, next_feet_y, wz, None, cat)):
            return None
        return PlacementStep(
            kind="jump_pillar",
            work_node=SurfaceNodeId(wx, wz, next_feet_y, 0),
            support=next_support,
            face="up",
            destination=next_dest,
            work_position=(wx + 0.5, float(next_feet_y), wz + 0.5),
            posture=PlacementPosture.JUMP_PILLAR,
            work_position_tolerance=_JUMP_PILLAR_TOLERANCE,
            dependencies=tuple(sorted({
                next_support,
                next_dest,
                (wx, next_feet_y + 1, wz),
                (wx, next_feet_y + 2, wz),
            })),
        )
    if previous_step_kind == "sneak_bridge":
        sx, sy, sz = previous_requirement.support
        px, py, pz = previous_requirement.destination
        dx, dz = px - sx, pz - sz
        if py != sy or abs(dx) + abs(dz) != 1:
            return None
        feet_y = py + 1
        next_support = (px, py, pz)
        next_dest = (px + dx, py, pz + dz)
        if not (_is_known_solid_full_support(world, next_support, cat)
                and _has_known_standing_headroom(world, px, feet_y, pz)
                and _is_known_air(world, next_dest)
                and _has_known_standing_headroom(world, px + dx, feet_y, pz + dz)):
            return None
        return PlacementStep(
            kind="sneak_bridge",
            work_node=SurfaceNodeId(px, pz, feet_y, 0),
            support=next_support,
            face=previous_requirement.face,
            destination=next_dest,
            work_position=(
                px + 0.5 + dx * _SNEAK_BRIDGE_WORK_OFFSET,
                float(feet_y),
                pz + 0.5 + dz * _SNEAK_BRIDGE_WORK_OFFSET,
            ),
            posture=PlacementPosture.SNEAK_EDGE,
            work_position_tolerance=_SNEAK_BRIDGE_TOLERANCE,
            dependencies=tuple(sorted({
                next_support,
                next_dest,
                (px + dx, feet_y, pz + dz),
                (px + dx, feet_y + 1, pz + dz),
            })),
        )
    return None


def generate_placement_transitions(
    world: WorldView,
    work_node: SurfaceNodeId,
    work_position_y: float,
    bounds: KnownMapBounds,
    walk_ticks_per_block: float,
    policy: TerrainChangePolicy,
    remaining_budget: int,
    *,
    real_targets: Mapping[tuple[int, float, int], float] | None = None,
    allow_speculative_landing: bool = False,
    jump_up_ticks: float = _DEFAULT_JUMP_UP_TICKS,
    catalog: BlockMotionCatalog | None = None,
) -> tuple[PlacementMacroEdge, ...]:
    """Generate demand-gated local P1/P2/P3 placement edges from one real surface."""
    placement = policy.placement
    if placement is None:
        return ()
    budget_left = placement.effective_budget(remaining_budget)
    if budget_left <= 0:
        return ()
    unbounded_atomic = placement.max_chain_blocks is None
    max_k = budget_left if unbounded_atomic else min(placement.max_chain_blocks, budget_left)
    if max_k <= 0:
        return ()
    if abs(work_position_y - round(work_position_y)) > 1.0e-7:
        return ()
    feet_y = round(work_position_y)
    wx, wz = work_node.column_x, work_node.column_z
    cat = default_block_motion_catalog() if catalog is None else catalog
    work_support = (wx, feet_y - 1, wz)
    if not _is_known_solid_full_support(world, work_support, cat):
        return ()

    transitions: list[PlacementMacroEdge] = []
    for dx, dz, face in _DIRECTIONS:
        nx, nz = wx + dx, wz + dz
        if not _inside_xz(bounds, nx, nz):
            continue

        # Demand gate 1: horizontal gap / pit fill (P1a standing or P2 sneak bridge).
        same_level_end = (nx, float(feet_y), nz)
        already_walkable = (
            real_targets is not None
            and real_targets.get(same_level_end, math.inf) <= walk_ticks_per_block * 2.5
        )
        if (not already_walkable
                and (placement.allow_standing_place or placement.allow_sneak_bridge)
                and _is_known_air(world, (nx, feet_y - 1, nz))
                and _has_known_standing_headroom(world, nx, feet_y, nz)):
            pit_floor = (nx, feet_y - 2, nz)
            can_standing_fill = (
                placement.allow_standing_place
                and _is_known_clickable_full_cube(world, pit_floor)
            )
            if unbounded_atomic:
                if can_standing_fill:
                    step = PlacementStep(
                        kind="standing_fill",
                        work_node=work_node,
                        support=pit_floor,
                        face="up",
                        destination=(nx, feet_y - 1, nz),
                        work_position=(
                            wx + 0.5 + dx * _STANDING_FILL_WORK_OFFSET,
                            float(feet_y),
                            wz + 0.5 + dz * _STANDING_FILL_WORK_OFFSET,
                        ),
                        posture=PlacementPosture.STANDING,
                        work_position_tolerance=_STANDING_FILL_TOLERANCE,
                        dependencies=tuple(sorted({
                            work_support,
                            pit_floor,
                            (nx, feet_y - 1, nz),
                            (nx, feet_y, nz),
                            (nx, feet_y + 1, nz),
                        })),
                    )
                elif placement.allow_sneak_bridge:
                    step = PlacementStep(
                        kind="sneak_bridge",
                        work_node=work_node,
                        support=work_support,
                        face=face,
                        destination=(nx, feet_y - 1, nz),
                        work_position=(
                            wx + 0.5 + dx * _SNEAK_BRIDGE_WORK_OFFSET,
                            float(feet_y),
                            wz + 0.5 + dz * _SNEAK_BRIDGE_WORK_OFFSET,
                        ),
                        posture=PlacementPosture.SNEAK_EDGE,
                        work_position_tolerance=_SNEAK_BRIDGE_TOLERANCE,
                        dependencies=tuple(sorted({
                            work_support,
                            (nx, feet_y - 1, nz),
                            (nx, feet_y, nz),
                            (nx, feet_y + 1, nz),
                        })),
                    )
                else:
                    step = None
                if step is not None:
                    move_ticks = float(walk_ticks_per_block)
                    total_cost = move_ticks + placement_overhead_ticks(
                        1, walk_ticks_per_block, policy,
                    )
                    transitions.append(PlacementMacroEdge(
                        start_node=work_node,
                        end_coords=(nx, float(feet_y), nz),
                        placed_blocks=1,
                        move_ticks=move_ticks,
                        cost_ticks=total_cost,
                        first_step=step,
                        path=((wx, feet_y, wz), (nx, feet_y, nz)),
                    ))
            else:
                bridge_cells: list[tuple[int, int, int]] = [(wx, feet_y, wz)]
                for k in range(1, max_k + 1):
                    cx, cz = wx + k * dx, wz + k * dz
                    if not _inside_xz(bounds, cx, cz):
                        break
                    if not (_is_known_air(world, (cx, feet_y - 1, cz))
                            and _has_known_standing_headroom(world, cx, feet_y, cz)):
                        break
                    bridge_cells.append((cx, feet_y, cz))
                    lx, lz = wx + (k + 1) * dx, wz + (k + 1) * dz
                    if not _inside_xz(bounds, lx, lz):
                        continue
                    if not _is_valid_landing(
                        world, lx, feet_y, lz,
                        allow_speculative=allow_speculative_landing,
                        require_known_support=False,
                        catalog=cat,
                    ):
                        continue
                    if k == 1 and can_standing_fill:
                        step = PlacementStep(
                            kind="standing_fill",
                            work_node=work_node,
                            support=pit_floor,
                            face="up",
                            destination=(nx, feet_y - 1, nz),
                            work_position=(
                                wx + 0.5 + dx * _STANDING_FILL_WORK_OFFSET,
                                float(feet_y),
                                wz + 0.5 + dz * _STANDING_FILL_WORK_OFFSET,
                            ),
                            posture=PlacementPosture.STANDING,
                            work_position_tolerance=_STANDING_FILL_TOLERANCE,
                            dependencies=tuple(sorted({
                                work_support,
                                pit_floor,
                                (nx, feet_y - 1, nz),
                                (nx, feet_y, nz),
                                (nx, feet_y + 1, nz),
                            })),
                        )
                    elif placement.allow_sneak_bridge:
                        step = PlacementStep(
                            kind="sneak_bridge",
                            work_node=work_node,
                            support=work_support,
                            face=face,
                            destination=(nx, feet_y - 1, nz),
                            work_position=(
                                wx + 0.5 + dx * _SNEAK_BRIDGE_WORK_OFFSET,
                                float(feet_y),
                                wz + 0.5 + dz * _SNEAK_BRIDGE_WORK_OFFSET,
                            ),
                            posture=PlacementPosture.SNEAK_EDGE,
                            work_position_tolerance=_SNEAK_BRIDGE_TOLERANCE,
                            dependencies=tuple(sorted({
                                work_support,
                                (nx, feet_y - 1, nz),
                                (nx, feet_y, nz),
                                (nx, feet_y + 1, nz),
                            })),
                        )
                    else:
                        continue
                    move_ticks = float(k + 1) * walk_ticks_per_block
                    total_cost = move_ticks + placement_overhead_ticks(
                        k, walk_ticks_per_block, policy,
                    )
                    transitions.append(PlacementMacroEdge(
                        start_node=work_node,
                        end_coords=(lx, float(feet_y), lz),
                        placed_blocks=k,
                        move_ticks=move_ticks,
                        cost_ticks=total_cost,
                        first_step=step,
                        path=(*bridge_cells, (lx, feet_y, lz)),
                    ))
                    break

        # Demand gate 4: P4 sneak wall step-down (place a 2-block-lower landing ledge against a cliff/side wall).
        descend_landing_y = feet_y - 2
        descend_dest_y = feet_y - 3
        already_droppable = (
            real_targets is not None
            and any(
                (nx, float(feet_y - dy), nz) in real_targets
                for dy in (0, 1, 2, 3)
            )
        )
        if (placement.allow_sneak_descend
                and not already_droppable
                and _inside_y(bounds, descend_landing_y)
                and _is_known_air(world, (nx, feet_y + 1, nz))
                and _is_known_air(world, (nx, feet_y, nz))
                and _is_known_air(world, (nx, feet_y - 1, nz))
                and _is_known_air(world, (nx, feet_y - 2, nz))
                and _is_known_air(world, (nx, descend_dest_y, nz))):
            descend_support: BlockPos | None = None
            descend_face: str | None = None
            # Prefer a known perpendicular side wall (wide 2.5 deg x 38 deg aim window),
            # then a known front cliff wall; in 3D exploration, also allow crouching over
            # the lip to peek and confirm an occluded cliff wall directly below a solid rim.
            for wdx, wdz in _PERPENDICULAR_DIRS[(dx, dz)]:
                cand = (nx + wdx, descend_dest_y, nz + wdz)
                if _is_known_clickable_full_cube(world, cand):
                    descend_support = cand
                    descend_face = _OPPOSITE_FACE[(wdx, wdz)]
                    break
            if descend_support is None and _is_known_clickable_full_cube(world, (wx, descend_dest_y, wz)):
                descend_support = (wx, descend_dest_y, wz)
                descend_face = face
            if descend_support is None and allow_speculative_landing:
                for wdx, wdz in _PERPENDICULAR_DIRS[(dx, dz)]:
                    cand = (nx + wdx, descend_dest_y, nz + wdz)
                    if _has_cliff_wall_above(world, nx + wdx, descend_dest_y, nz + wdz, max_above=5):
                        descend_support = cand
                        descend_face = _OPPOSITE_FACE[(wdx, wdz)]
                        break
            if (descend_support is None and allow_speculative_landing
                    and _has_cliff_wall_above(world, wx, descend_dest_y, wz, max_above=3)):
                descend_support = (wx, descend_dest_y, wz)
                descend_face = face
            if descend_support is not None and descend_face is not None:
                descend_dest = (nx, descend_dest_y, nz)
                step = PlacementStep(
                    kind="sneak_descend",
                    work_node=work_node,
                    support=descend_support,
                    face=descend_face,
                    destination=descend_dest,
                    work_position=(
                        wx + 0.5 + dx * _SNEAK_BRIDGE_WORK_OFFSET,
                        float(feet_y),
                        wz + 0.5 + dz * _SNEAK_BRIDGE_WORK_OFFSET,
                    ),
                    posture=PlacementPosture.SNEAK_EDGE,
                    work_position_tolerance=_SNEAK_BRIDGE_TOLERANCE,
                    dependencies=tuple(sorted({
                        work_support,
                        descend_support,
                        descend_dest,
                        (nx, feet_y - 2, nz),
                        (nx, feet_y - 1, nz),
                        (nx, feet_y, nz),
                        (nx, feet_y + 1, nz),
                    })),
                )
                move_ticks = 2.0 * float(walk_ticks_per_block)
                total_cost = move_ticks + placement_overhead_ticks(
                    1, walk_ticks_per_block, policy,
                )
                transitions.append(PlacementMacroEdge(
                    start_node=work_node,
                    end_coords=(nx, float(descend_landing_y), nz),
                    placed_blocks=1,
                    move_ticks=move_ticks,
                    cost_ticks=total_cost,
                    first_step=step,
                    path=((wx, feet_y, wz), (nx, descend_landing_y, nz)),
                ))

        # Demand gate 2: P1b standing 2-block step-assist (place 1 block at mid to climb +2).
        if (placement.allow_standing_place
                and _inside_y(bounds, feet_y + 2)
                and _is_known_clickable_full_cube(world, (nx, feet_y - 1, nz))
                and _is_known_air(world, (nx, feet_y, nz))
                and _is_known_air(world, (nx, feet_y + 1, nz))
                and _is_known_air(world, (nx, feet_y + 2, nz))
                and _is_known_air(world, (wx, feet_y + 2, wz))):
            mid_support = (nx, feet_y - 1, nz)
            mid_dest = (nx, feet_y, nz)
            for tdx, tdz, _ in _DIRECTIONS:
                tx, tz = nx + tdx, nz + tdz
                if (tx, tz) == (wx, wz) or not _inside_xz(bounds, tx, tz):
                    continue
                if not _is_valid_landing(
                    world, tx, feet_y + 2, tz,
                    allow_speculative=allow_speculative_landing,
                    require_known_support=True,
                    catalog=cat,
                ):
                    continue
                step = PlacementStep(
                    kind="standing_step_assist",
                    work_node=work_node,
                    support=mid_support,
                    face="up",
                    destination=mid_dest,
                    work_position=(wx + 0.5, float(feet_y), wz + 0.5),
                    posture=PlacementPosture.STANDING,
                    work_position_tolerance=_STANDING_STEP_TOLERANCE,
                    dependencies=tuple(sorted({
                        work_support,
                        mid_support,
                        mid_dest,
                        (nx, feet_y + 1, nz),
                        (nx, feet_y + 2, nz),
                        (wx, feet_y + 2, wz),
                        (tx, feet_y + 1, tz),
                    })),
                )
                move_ticks = 2.0 * max(walk_ticks_per_block, float(jump_up_ticks))
                total_cost = move_ticks + placement_overhead_ticks(
                    1, walk_ticks_per_block, policy,
                )
                transitions.append(PlacementMacroEdge(
                    start_node=work_node,
                    end_coords=(tx, float(feet_y + 2), tz),
                    placed_blocks=1,
                    move_ticks=move_ticks,
                    cost_ticks=total_cost,
                    first_step=step,
                    path=((wx, feet_y, wz), (nx, feet_y + 1, nz), (tx, feet_y + 2, tz)),
                ))

        # Demand gate 3 (bounded macro mode): P3 vertical jump-pillar against visible wall.
        if (not unbounded_atomic
                and placement.allow_jump_pillar
                and _is_known_air(world, (wx, feet_y, wz))
                and _is_known_air(world, (wx, feet_y + 1, wz))
                and _is_known_air(world, (wx, feet_y + 2, wz))):
            allowed_headroom = (
                {CellKnowledge.AIR, CellKnowledge.UNKNOWN}
                if allow_speculative_landing
                else {CellKnowledge.AIR}
            )
            for k in range(1, max_k + 1):
                h = k + 1
                target_y = feet_y + h
                if not _inside_y(bounds, target_y):
                    break
                if k > 1 and any(
                    world.cell((wx, feet_y + dy, wz)).knowledge not in allowed_headroom
                    for dy in (k + 1, k + 2)
                ):
                    break
                if not _is_valid_landing(
                    world, nx, target_y, nz,
                    allow_speculative=allow_speculative_landing,
                    require_known_support=True,
                    catalog=cat,
                ):
                    continue
                pillar_deps = {
                    work_support,
                    (wx, feet_y, wz),
                    (wx, feet_y + 1, wz),
                    (wx, feet_y + 2, wz),
                    (nx, target_y - 1, nz),
                }
                step = PlacementStep(
                    kind="jump_pillar",
                    work_node=work_node,
                    support=work_support,
                    face="up",
                    destination=(wx, feet_y, wz),
                    work_position=(wx + 0.5, float(feet_y), wz + 0.5),
                    posture=PlacementPosture.JUMP_PILLAR,
                    work_position_tolerance=_JUMP_PILLAR_TOLERANCE,
                    dependencies=tuple(sorted(pillar_deps)),
                )
                move_ticks = float(k + 1) * max(walk_ticks_per_block, float(jump_up_ticks))
                total_cost = move_ticks + placement_overhead_ticks(
                    k, walk_ticks_per_block, policy,
                )
                pillar_path = (
                    tuple((wx, feet_y + dy, wz) for dy in range(k + 1))
                    + ((nx, target_y, nz),)
                )
                transitions.append(PlacementMacroEdge(
                    start_node=work_node,
                    end_coords=(nx, float(target_y), nz),
                    placed_blocks=k,
                    move_ticks=move_ticks,
                    cost_ticks=total_cost,
                    first_step=step,
                    path=pillar_path,
                ))

    # Demand gate 3 (unbounded atomic mode): single +1 wall-hugging jump-pillar step.
    if (unbounded_atomic
            and placement.allow_jump_pillar
            and _inside_y(bounds, feet_y + 1)
            and _is_known_air(world, (wx, feet_y, wz))
            and _is_known_air(world, (wx, feet_y + 1, wz))
            and _is_known_air(world, (wx, feet_y + 2, wz))
            and _has_adjacent_wall_or_overhang(world, wx, feet_y, wz, bounds, cat)):
        pillar_deps = {
            work_support,
            (wx, feet_y, wz),
            (wx, feet_y + 1, wz),
            (wx, feet_y + 2, wz),
        }
        step = PlacementStep(
            kind="jump_pillar",
            work_node=work_node,
            support=work_support,
            face="up",
            destination=(wx, feet_y, wz),
            work_position=(wx + 0.5, float(feet_y), wz + 0.5),
            posture=PlacementPosture.JUMP_PILLAR,
            work_position_tolerance=_JUMP_PILLAR_TOLERANCE,
            dependencies=tuple(sorted(pillar_deps)),
        )
        move_ticks = max(walk_ticks_per_block, float(jump_up_ticks))
        total_cost = move_ticks + placement_overhead_ticks(
            1, walk_ticks_per_block, policy,
        )
        transitions.append(PlacementMacroEdge(
            start_node=work_node,
            end_coords=(wx, float(feet_y + 1), wz),
            placed_blocks=1,
            move_ticks=move_ticks,
            cost_ticks=total_cost,
            first_step=step,
            path=((wx, feet_y, wz), (wx, feet_y + 1, wz)),
        ))

    return tuple(transitions)


def generate_speculative_placement_neighbors(
    world: WorldView,
    coords: tuple[int, float, int],
    bounds: KnownMapBounds,
    walk_ticks_per_block: float,
    policy: TerrainChangePolicy,
    remaining_budget: int,
    *,
    jump_up_ticks: float = _DEFAULT_JUMP_UP_TICKS,
    catalog: BlockMotionCatalog | None = None,
    allow_unknown_headroom: bool = True,
) -> tuple[tuple[tuple[int, float, int], int, float], ...]:
    """Generate bounded or atomic speculative placement continuations from an unvisited surface.

    Used only inside the hypothetical tail of 3D exploration search (and virtual
    continuation steps of unbounded known-map planning) so multi-stage or long
    placement obstacles (tall cliffs, overhangs, wide chasms) remain reachable
    within the remaining placement budget. Never produces an executable interaction;
    execution always stops at the first real boundary or real PlacementMacroEdge.
    """
    placement = policy.placement
    if placement is None:
        return ()
    budget_left = placement.effective_budget(remaining_budget)
    if budget_left <= 0:
        return ()
    unbounded_atomic = placement.max_chain_blocks is None
    max_k = budget_left if unbounded_atomic else min(placement.max_chain_blocks, budget_left)
    if max_k <= 0:
        return ()
    wx, wy, wz = coords
    if abs(wy - round(wy)) > 1.0e-7:
        return ()
    feet_y = round(wy)
    cat = default_block_motion_catalog() if catalog is None else catalog
    allowed_headroom = (
        {CellKnowledge.AIR, CellKnowledge.UNKNOWN}
        if allow_unknown_headroom
        else {CellKnowledge.AIR}
    )
    neighbors: list[tuple[tuple[int, float, int], int, float]] = []

    if unbounded_atomic:
        for dx, dz, _ in _DIRECTIONS:
            nx, nz = wx + dx, wz + dz
            if not _inside_xz(bounds, nx, nz):
                continue
            if ((placement.allow_standing_place or placement.allow_sneak_bridge)
                    and _is_known_air(world, (nx, feet_y - 1, nz))
                    and world.cell((nx, feet_y, nz)).knowledge in allowed_headroom
                    and world.cell((nx, feet_y + 1, nz)).knowledge in allowed_headroom):
                can_standing_fill = (
                    placement.allow_standing_place
                    and _is_known_clickable_full_cube(world, (nx, feet_y - 2, nz))
                )
                if can_standing_fill or placement.allow_sneak_bridge:
                    total_cost = float(walk_ticks_per_block) + placement_overhead_ticks(
                        1, walk_ticks_per_block, policy,
                    )
                    neighbors.append(((nx, float(feet_y), nz), 1, total_cost))
            descend_landing_y = feet_y - 2
            descend_dest_y = feet_y - 3
            if (placement.allow_sneak_descend
                    and _inside_y(bounds, descend_landing_y)
                    and _is_known_air(world, (nx, feet_y - 1, nz))
                    and _is_known_air(world, (nx, feet_y - 2, nz))
                    and _is_known_air(world, (nx, descend_dest_y, nz))
                    and world.cell((nx, feet_y, nz)).knowledge in allowed_headroom
                    and world.cell((nx, feet_y + 1, nz)).knowledge in allowed_headroom):
                has_wall_support = _is_known_clickable_full_cube(world, (wx, descend_dest_y, wz))
                if not has_wall_support and allow_unknown_headroom:
                    has_wall_support = _has_cliff_wall_above(world, wx, descend_dest_y, wz, max_above=3)
                if not has_wall_support:
                    for wdx, wdz in _PERPENDICULAR_DIRS[(dx, dz)]:
                        cand = (nx + wdx, descend_dest_y, nz + wdz)
                        if _is_known_clickable_full_cube(world, cand):
                            has_wall_support = True
                            break
                        if (allow_unknown_headroom
                                and _has_cliff_wall_above(world, nx + wdx, descend_dest_y, nz + wdz, max_above=6)):
                            has_wall_support = True
                            break
                if has_wall_support:
                    total_cost = 2.0 * float(walk_ticks_per_block) + placement_overhead_ticks(
                        1, walk_ticks_per_block, policy,
                    )
                    neighbors.append(((nx, float(descend_landing_y), nz), 1, total_cost))
        # The hypothetical landing already establishes standing clearance.
        # A pillar only enters one new cell above it, including after M2b.
        if (placement.allow_jump_pillar
                and _inside_y(bounds, feet_y + 1)
                and world.cell((wx, feet_y + 2, wz)).knowledge in allowed_headroom
                and _has_adjacent_wall_or_overhang(world, wx, feet_y, wz, bounds, cat)):
            total_cost = max(walk_ticks_per_block, float(jump_up_ticks)) + placement_overhead_ticks(
                1, walk_ticks_per_block, policy,
            )
            neighbors.append(((wx, float(feet_y + 1), wz), 1, total_cost))
        elif (not placement.allow_jump_pillar and placement.allow_standing_place
                and _inside_y(bounds, feet_y + 2)
                and all(world.cell((wx, feet_y + dy, wz)).knowledge in allowed_headroom
                        for dy in (0, 1, 2))):
            for dx, dz, _ in _DIRECTIONS:
                nx, nz = wx + dx, wz + dz
                if (not _inside_xz(bounds, nx, nz)
                        or world.cell((nx, feet_y - 1, nz)).knowledge
                            not in {CellKnowledge.BLOCK, CellKnowledge.UNKNOWN}
                        or any(world.cell((nx, feet_y + dy, nz)).knowledge not in allowed_headroom
                               for dy in (0, 1, 2))):
                    continue
                for tdx, tdz, _ in _DIRECTIONS:
                    tx, tz = nx + tdx, nz + tdz
                    if (tx, tz) == (wx, wz) or not _inside_xz(bounds, tx, tz):
                        continue
                    if not _is_valid_landing(
                        world, tx, feet_y + 2, tz,
                        allow_speculative=True,
                        require_known_support=True,
                        catalog=cat,
                    ):
                        continue
                    total_cost = 2.0 * max(walk_ticks_per_block, float(jump_up_ticks)) + placement_overhead_ticks(
                        1, walk_ticks_per_block, policy,
                    )
                    neighbors.append(((tx, float(feet_y + 2), tz), 1, total_cost))
        return tuple(neighbors)

    for dx, dz, _ in _DIRECTIONS:
        nx, nz = wx + dx, wz + dz
        if not _inside_xz(bounds, nx, nz):
            continue

        # 1. Speculative horizontal fill/bridge across an observed air gap.
        if ((placement.allow_standing_place or placement.allow_sneak_bridge)
                and _is_known_air(world, (nx, feet_y - 1, nz))
                and world.cell((nx, feet_y, nz)).knowledge in allowed_headroom
                and world.cell((nx, feet_y + 1, nz)).knowledge in allowed_headroom):
            can_standing_fill = (
                placement.allow_standing_place
                and _is_known_clickable_full_cube(world, (nx, feet_y - 2, nz))
            )
            for k in range(1, max_k + 1):
                cx, cz = wx + k * dx, wz + k * dz
                if not _inside_xz(bounds, cx, cz):
                    break
                if not (_is_known_air(world, (cx, feet_y - 1, cz))
                        and world.cell((cx, feet_y, cz)).knowledge in allowed_headroom
                        and world.cell((cx, feet_y + 1, cz)).knowledge in allowed_headroom):
                    break
                if k > 1 and not placement.allow_sneak_bridge:
                    break
                if k == 1 and not can_standing_fill and not placement.allow_sneak_bridge:
                    continue
                lx, lz = wx + (k + 1) * dx, wz + (k + 1) * dz
                if not _inside_xz(bounds, lx, lz):
                    continue
                if not _is_valid_landing(
                    world, lx, feet_y, lz,
                    allow_speculative=True,
                    require_known_support=False,
                    catalog=cat,
                ):
                    continue
                move_ticks = float(k + 1) * walk_ticks_per_block
                total_cost = move_ticks + placement_overhead_ticks(
                    k, walk_ticks_per_block, policy,
                )
                neighbors.append(((lx, float(feet_y), lz), k, total_cost))
                break

        # 2. Speculative vertical climb onto a visible solid ledge/cliff top.
        if ((placement.allow_jump_pillar or placement.allow_standing_place)
                and all(world.cell((wx, feet_y + dy, wz)).knowledge in allowed_headroom
                        for dy in (0, 1, 2))):
            if placement.allow_jump_pillar:
                for k in range(1, max_k + 1):
                    target_y = feet_y + k + 1
                    if not _inside_y(bounds, target_y):
                        break
                    if k > 1 and any(
                        world.cell((wx, feet_y + dy, wz)).knowledge not in allowed_headroom
                        for dy in (k + 1, k + 2)
                    ):
                        break
                    if not _is_valid_landing(
                        world, nx, target_y, nz,
                        allow_speculative=True,
                        require_known_support=True,
                        catalog=cat,
                    ):
                        continue
                    move_ticks = float(k + 1) * max(walk_ticks_per_block, float(jump_up_ticks))
                    total_cost = move_ticks + placement_overhead_ticks(
                        k, walk_ticks_per_block, policy,
                    )
                    neighbors.append(((nx, float(target_y), nz), k, total_cost))
            elif (placement.allow_standing_place
                    and _inside_y(bounds, feet_y + 2)
                    and world.cell((nx, feet_y - 1, nz)).knowledge
                        in {CellKnowledge.BLOCK, CellKnowledge.UNKNOWN}
                    and all(world.cell((nx, feet_y + dy, nz)).knowledge in allowed_headroom
                            for dy in (0, 1, 2))):
                for tdx, tdz, _ in _DIRECTIONS:
                    tx, tz = nx + tdx, nz + tdz
                    if (tx, tz) == (wx, wz) or not _inside_xz(bounds, tx, tz):
                        continue
                    if not _is_valid_landing(
                        world, tx, feet_y + 2, tz,
                        allow_speculative=True,
                        require_known_support=True,
                        catalog=cat,
                    ):
                        continue
                    move_ticks = 2.0 * max(walk_ticks_per_block, float(jump_up_ticks))
                    total_cost = move_ticks + placement_overhead_ticks(
                        1, walk_ticks_per_block, policy,
                    )
                    neighbors.append(((tx, float(feet_y + 2), tz), 1, total_cost))

    return tuple(neighbors)


def mining_overhead_ticks(
    break_ticks: tuple[int, ...],
    walk_ticks_per_block: float,
    policy: TerrainChangePolicy,
) -> float:
    mining = policy.mining
    if mining is None:
        raise ContractViolation("mining overhead requires a mining policy")
    return sum(break_ticks) + len(break_ticks) * mining.dig_equiv_blocks * walk_ticks_per_block


def _mining_tools(mining: MiningPolicy, hotbar_tools: tuple[str, ...] | None) -> tuple[str, ...]:
    if hotbar_tools is None:
        return tuple("hand" if kind == "hand" else f"minecraft:iron_{kind}"
                     for kind in mining.allowed_tool_kinds)
    return tuple(tool for tool in hotbar_tools
                 if (tool if tool == "hand" else tool_kind_for_item(tool)) in mining.allowed_tool_kinds)


def _mining_transitions(
    world: WorldView,
    work_node: SurfaceNodeId,
    work_position_y: float,
    bounds: KnownMapBounds,
    walk_ticks_per_block: float,
    policy: TerrainChangePolicy,
    remaining_mining_budget: int,
    *,
    real_targets: Mapping[tuple[int, float, int], float] | None,
    allow_speculative_landing: bool,
    speculative_origin: bool,
    hotbar_tools: tuple[str, ...] | None,
    recently_placed: frozenset[BlockPos],
    goal_column: tuple[int, int] | None,
    goal_position: tuple[float, float, float] | None,
    remaining_placement_budget: int,
    jump_up_ticks: float,
    catalog: BlockMotionCatalog | None,
) -> tuple[MiningMacroEdge, ...]:
    mining = policy.mining
    if mining is None or not (
        mining.allow_horizontal_clear or mining.allow_headroom_clear or mining.allow_stair_descend_clear
    ):
        return ()
    mining_budget = mining.effective_budget(remaining_mining_budget)
    feet_y = round(work_position_y)
    if mining_budget <= 0 or abs(work_position_y - feet_y) > 1.0e-7:
        return ()
    tools = _mining_tools(mining, hotbar_tools)
    if not tools:
        return ()
    cat = default_block_motion_catalog() if catalog is None else catalog
    wx, wz = work_node.column_x, work_node.column_z
    work_support = (wx, feet_y - 1, wz)
    if not speculative_origin and not _is_known_solid_full_support(world, work_support, cat):
        return ()

    transitions = []
    mining_catalog = default_block_mining_catalog()
    work_cell = (wx, feet_y, wz)
    if goal_column is None and goal_position is not None:
        goal_column = math.floor(goal_position[0]), math.floor(goal_position[2])

    def exit_cell_clear(pos: BlockPos) -> bool:
        fact = world.cell(pos)
        block = fact.block
        return fact.knowledge is CellKnowledge.AIR or (
            block is not None and block.collision_kind == "empty"
            and cat.allows_occupancy(block, ORDINARY_GROUND_MODEL_ID)
        )

    def add_clearance(
        kind: str,
        end: BlockPos,
        to_break: tuple[tuple[BlockPos, BlockGeometry], ...],
        face: str,
        dependencies: set[BlockPos],
        move_ticks: float,
        required_placements: int = 0,
        extra_ticks: float = 0.0,
        work_position_tolerance: float = 0.35,
    ) -> None:
        if not 1 <= len(to_break) <= mining_budget:
            return
        break_ticks = []
        for target, block in to_break:
            if (target == work_support or target in recently_placed or block.fluid
                    or not mining_catalog.is_safe_mineable_block(block.material_key)):
                return
            x, y, z = target
            above = world.cell((x, y + 1, z)).block
            if above is not None and mining_catalog.is_gravity_block(above.material_key):
                return
            adjacent = tuple((x + ax, y + ay, z + az) for ax, ay, az in _ADJACENT_BLOCK_OFFSETS)
            if any(neighbor.fluid or mining_catalog.is_fluid_block(neighbor.material_key)
                   for pos in adjacent if (neighbor := world.cell(pos).block) is not None):
                return
            dependencies.update(adjacent)
            fastest = min(
                (ticks for tool in tools
                 if (ticks := estimate_break_ticks(block.material_key, tool, mining_catalog)) is not None),
                default=math.inf,
            )
            if fastest > mining.max_expected_break_ticks:
                return
            break_ticks.append(fastest)

        target, block = to_break[0]
        total_cost = move_ticks + mining_overhead_ticks(tuple(break_ticks), walk_ticks_per_block, policy)
        total_cost += extra_ticks
        if required_placements:
            total_cost += placement_overhead_ticks(required_placements, walk_ticks_per_block, policy)
        transitions.append(MiningMacroEdge(
            start_node=work_node,
            end_coords=(end[0], float(end[1]), end[2]),
            mined_blocks=len(to_break),
            move_ticks=move_ticks,
            cost_ticks=total_cost,
            first_step=MiningStep(
                work_node=work_node,
                target=target,
                face=face,
                expected_block_id=block.material_key,
                work_position=(wx + 0.5, float(feet_y), wz + 0.5),
                dependencies=tuple(sorted(dependencies)),
                expected_break_ticks=break_ticks[0],
                work_position_tolerance=work_position_tolerance,
                kind=kind,
            ),
            path=(work_cell, end),
            required_placements=required_placements,
        ))

    for dx, dz, _ in _DIRECTIONS if mining.allow_horizontal_clear else ():
        nx, nz = wx + dx, wz + dz
        if not _inside_xz(bounds, nx, nz):
            continue
        if real_targets is not None and (nx, float(feet_y), nz) in real_targets:
            continue
        upper, lower = (nx, feet_y + 1, nz), (nx, feet_y, nz)
        occupancy = tuple((pos, world.cell(pos)) for pos in (upper, lower))
        if any(fact.knowledge is CellKnowledge.UNKNOWN for _, fact in occupancy):
            continue
        to_break = tuple((pos, fact.block) for pos, fact in occupancy if fact.block is not None)
        if not 1 <= len(to_break) <= mining_budget:
            continue

        support = nx, feet_y - 1, nz
        floor = world.cell(support)
        landing_y = feet_y
        required_placements = 0
        if not _is_known_solid_full_support(world, support, cat):
            if not allow_speculative_landing or floor.knowledge is CellKnowledge.BLOCK:
                continue
            if floor.knowledge is CellKnowledge.AIR:
                if (_inside_y(bounds, feet_y - 1)
                        and _is_known_solid_full_support(world, (nx, feet_y - 2, nz), cat)):
                    landing_y -= 1
                elif (policy.placement is not None and policy.placement.allow_sneak_bridge
                        and policy.effective_placement_budget(remaining_placement_budget) > 0):
                    required_placements = 1
                else:
                    continue

        lands_at_goal = ((nx, nz) == goal_column and goal_position is not None
                         and abs(goal_position[1] - landing_y) <= 1.0)
        back_cells = ((nx + dx, feet_y, nz + dz), (nx + dx, feet_y + 1, nz + dz))
        exit_blocked_or_unknown = not lands_at_goal and not all(map(exit_cell_clear, back_cells))
        if speculative_origin and mining.require_known_exit_air and exit_blocked_or_unknown:
            continue

        add_clearance(
            "horizontal_clear", (nx, landing_y, nz), to_break, _OPPOSITE_FACE[(dx, dz)],
            {work_support, support, upper, lower}, float(walk_ticks_per_block),
            required_placements,
            extra_ticks=(mining.unknown_thickness_equiv_blocks * walk_ticks_per_block
                         if exit_blocked_or_unknown else 0.0),
        )

    landing_y = feet_y - 1
    if (mining.allow_stair_descend_clear and _inside_y(bounds, landing_y)
            and (not speculative_origin or _is_known_solid_full_support(world, work_support, cat))):
        for dx, dz, _ in _DIRECTIONS:
            nx, nz = wx + dx, wz + dz
            if not _inside_xz(bounds, nx, nz):
                continue
            if real_targets is not None and (nx, float(landing_y), nz) in real_targets:
                continue
            step_down = (nx, landing_y, nz)
            if not _is_known_clickable_full_cube(world, step_down):
                continue
            upper, lower = (nx, feet_y + 1, nz), (nx, feet_y, nz)
            occupancy = tuple((pos, world.cell(pos)) for pos in (upper, lower, step_down))
            if any(fact.knowledge is CellKnowledge.UNKNOWN for _, fact in occupancy):
                continue
            to_break = tuple((pos, fact.block) for pos, fact in occupancy if fact.block is not None)

            new_floor = (nx, landing_y - 1, nz)
            floor_unknown = world.cell(new_floor).knowledge is CellKnowledge.UNKNOWN
            if not (allow_speculative_landing and floor_unknown
                    or _is_known_solid_full_support(world, new_floor, cat)):
                continue
            lands_at_goal = ((nx, nz) == goal_column and goal_position is not None
                             and abs(goal_position[1] - landing_y) <= 1.0)
            floor_or_exit_unknown = not lands_at_goal and (
                floor_unknown or not all(exit_cell_clear((nx + dx, landing_y + dy, nz + dz)) for dy in (0, 1))
            )
            if speculative_origin and mining.require_known_exit_air and floor_or_exit_unknown:
                continue

            face = "up" if to_break[0][0] == step_down else _OPPOSITE_FACE[(dx, dz)]
            add_clearance(
                "stair_descend_clear", (nx, landing_y, nz), to_break, face,
                {work_support, upper, lower, step_down, new_floor}, float(walk_ticks_per_block),
                extra_ticks=(mining.unknown_thickness_equiv_blocks * walk_ticks_per_block
                             if floor_or_exit_unknown else 0.0),
                # A standing player's 0.6-wide footprint fits on the work block within this radius.
                work_position_tolerance=0.20,
            )

    if not mining.allow_headroom_clear or not _inside_y(bounds, feet_y + 1):
        return tuple(transitions)
    work_head = (wx, feet_y + 1, wz)
    if not (_is_known_air(world, work_cell) and _is_known_air(world, work_head)):
        return tuple(transitions)
    work_roof = (wx, feet_y + 2, wz)
    roof = world.cell(work_roof)
    work_dependencies = {work_support, work_cell, work_head}
    if (roof.block is not None
            and (real_targets is None or work_head not in real_targets)
            and policy.placement is not None and policy.placement.allow_jump_pillar
            and policy.effective_placement_budget(remaining_placement_budget) > 0
            and _has_adjacent_wall_or_overhang(world, wx, feet_y, wz, bounds, cat)):
        add_clearance(
            "headroom_pillar", work_head, ((work_roof, roof.block),), "down",
            work_dependencies | {work_roof}, jump_up_ticks, required_placements=1,
        )

    if roof.knowledge is CellKnowledge.UNKNOWN:
        return tuple(transitions)
    for dx, dz, _ in _DIRECTIONS:
        nx, nz = wx + dx, wz + dz
        if not _inside_xz(bounds, nx, nz):
            continue
        support, landing, landing_roof = (nx, feet_y, nz), (nx, feet_y + 1, nz), (nx, feet_y + 2, nz)
        if real_targets is not None and landing in real_targets:
            continue
        if not (_is_known_solid_full_support(world, support, cat) and _is_known_air(world, landing)):
            continue
        head = world.cell(landing_roof)
        if head.knowledge is CellKnowledge.UNKNOWN or (roof.block is None and head.block is None):
            continue
        # JumpUp briefly rises above the standing headroom of the upper tread.
        apex = {(wx, feet_y + 3, wz), (nx, feet_y + 3, nz)}
        if not all(_is_known_air(world, cell) for cell in apex):
            continue
        to_break = tuple((pos, fact.block)
                         for pos, fact in ((work_roof, roof), (landing_roof, head)) if fact.block is not None)
        add_clearance(
            "headroom_jump_up", landing, to_break, "down" if roof.block is not None else _OPPOSITE_FACE[(dx, dz)],
            work_dependencies | {work_roof, support, landing, landing_roof} | apex, jump_up_ticks,
        )
    return tuple(transitions)


def generate_mining_transitions(
    world: WorldView,
    work_node: SurfaceNodeId,
    work_position_y: float,
    bounds: KnownMapBounds,
    walk_ticks_per_block: float,
    policy: TerrainChangePolicy,
    remaining_mining_budget: int,
    *,
    real_targets: Mapping[tuple[int, float, int], float] | None = None,
    allow_speculative_landing: bool = False,
    hotbar_tools: tuple[str, ...] | None = None,
    recently_placed: frozenset[BlockPos] = frozenset(),
    goal_column: tuple[int, int] | None = None,
    goal_position: tuple[float, float, float] | None = None,
    remaining_placement_budget: int = 0,
    jump_up_ticks: float = _DEFAULT_JUMP_UP_TICKS,
    catalog: BlockMotionCatalog | None = None,
) -> tuple[MiningMacroEdge, ...]:
    """Generate clearances deliverable from a real standing surface."""
    return _mining_transitions(
        world, work_node, work_position_y, bounds, walk_ticks_per_block, policy,
        remaining_mining_budget, real_targets=real_targets,
        allow_speculative_landing=allow_speculative_landing, speculative_origin=False,
        hotbar_tools=hotbar_tools, recently_placed=recently_placed,
        goal_column=goal_column, goal_position=goal_position,
        remaining_placement_budget=remaining_placement_budget, jump_up_ticks=jump_up_ticks, catalog=catalog,
    )


def generate_speculative_mining_neighbors(
    world: WorldView,
    coords: tuple[int, float, int],
    bounds: KnownMapBounds,
    walk_ticks_per_block: float,
    policy: TerrainChangePolicy,
    remaining_mining_budget: int,
    *,
    hotbar_tools: tuple[str, ...] | None = None,
    recently_placed: frozenset[BlockPos] = frozenset(),
    goal_column: tuple[int, int] | None = None,
    goal_position: tuple[float, float, float] | None = None,
    remaining_placement_budget: int = 0,
    jump_up_ticks: float = _DEFAULT_JUMP_UP_TICKS,
) -> tuple[MiningMacroEdge, ...]:
    """Price further clearances in an exploration hypothesis."""
    wx, wy, wz = coords
    return _mining_transitions(
        world, SurfaceNodeId(wx, wz, math.floor(wy), 0), wy, bounds, walk_ticks_per_block,
        policy, remaining_mining_budget, real_targets=None, allow_speculative_landing=True,
        speculative_origin=True, hotbar_tools=hotbar_tools, recently_placed=recently_placed,
        goal_column=goal_column, goal_position=goal_position,
        remaining_placement_budget=remaining_placement_budget,
        jump_up_ticks=jump_up_ticks, catalog=None,
    )


def shortcut_lower_bound_ticks(
    start_pos: tuple[float, float, float],
    goal_pos: tuple[float, float, float],
    walk_ticks_per_block: float,
    policy: TerrainChangePolicy,
) -> float | None:
    """Fast lower bound for a route with at least one terrain interaction."""
    overheads = []
    if policy.placement is not None:
        overheads.append(placement_overhead_ticks(1, walk_ticks_per_block, policy))
    if policy.mining is not None:
        overheads.append(1.0 + policy.mining.dig_equiv_blocks * walk_ticks_per_block)
    if not overheads:
        return None
    horizontal = abs(start_pos[0] - goal_pos[0]) + abs(start_pos[2] - goal_pos[2])
    vertical = abs(start_pos[1] - goal_pos[1])
    return max(horizontal, vertical) * walk_ticks_per_block + min(overheads)


def plan_terrain_change_route(
    snapshot: KnownMapSnapshot,
    request: SurfacePlanningRequest,
    ground_profile: GroundMotionProfile,
    action_profiles: ActionProfiles,
    policy: TerrainChangePolicy,
    remaining_budget: int,
    *,
    remaining_mining_budget: int = 0,
    hotbar_tools: tuple[str, ...] | None = None,
    recently_placed: frozenset[BlockPos] = frozenset(),
    excluded_mining: frozenset[tuple] = frozenset(),
    ground_mode_profile: GroundModeProfile | None = None,
    max_cost_ticks: float | None = None,
    use_material_policy: bool = True,
    expected_item_id: str | None = None,
    expected_block_id: str | None = None,
) -> TerrainChangePlan | None:
    """Search real movement and hypothetical terrain edges for the first interaction."""
    if (type(snapshot) is not KnownMapSnapshot
            or type(request) is not SurfacePlanningRequest
            or type(policy) is not TerrainChangePolicy):
        raise ContractViolation("terrain change planning requires typed inputs")
    if snapshot.world.session.value != request.world_session:
        raise ContractViolation("terrain change planning world session changed")
    placement = policy.placement
    budget = policy.effective_placement_budget(remaining_budget)
    mining_budget = policy.effective_mining_budget(remaining_mining_budget)
    if budget <= 0 and mining_budget <= 0:
        return None

    catalog = default_block_motion_catalog()
    expander = _SurfaceExpander(
        snapshot.world,
        snapshot.bounds,
        ground_profile,
        action_profiles,
        ground_mode_profile=ground_mode_profile,
        damage_budget=request.damage_budget,
        allow_partial_surfaces=True,
        options=SurfacePlannerOptions(tight_lower_bound=True, first_layer_pricing=True),
    )
    start_node = expander.node(request.start)
    goal_node = expander.node(request.goal)
    if start_node is None:
        return None
    goal_column = request.goal.column_x, request.goal.column_z
    gx_col, gz_col = goal_column
    gy = float(request.goal.vertical_band) if goal_node is None else goal_node.position[1]
    goal_position = gx_col, gy, gz_col
    if goal_node is None and (
            mining_budget <= 0
            or not _inside_xz(snapshot.bounds, gx_col, gz_col)
            or not _inside_y(snapshot.bounds, round(gy))
            or not _is_known_solid_full_support(
                snapshot.world, (gx_col, round(gy) - 1, gz_col), catalog)):
        return None
    goal_position = (gx_col + .5, gy, gz_col + .5) if goal_node is None else goal_node.position
    walk_ticks = seconds_to_planning_ticks(
        1.0 / ground_profile.maximum_speed_blocks_per_second
    )
    if max_cost_ticks is not None:
        if max_cost_ticks <= shortcut_lower_bound_ticks(
            start_node.position, goal_position, walk_ticks, policy,
        ) + 1.0e-7:
            return None

    jump_profiles = action_profiles.profiles_for("jump_up")
    jump_ticks = (
        min(seconds_to_planning_ticks(p.cost_seconds) for p in jump_profiles)
        if jump_profiles else _DEFAULT_JUMP_UP_TICKS
    )
    unbounded_atomic = placement is not None and placement.max_chain_blocks is None
    unit_h = expander.horizontal_cost_lower_bound_ticks()
    Node = SurfaceNodeId | tuple[int, float, int]
    State = tuple[Node, int, int]
    Macro = PlacementMacroEdge | MiningMacroEdge

    def node_coords(node: Node) -> tuple[int, float, int]:
        if isinstance(node, SurfaceNodeId):
            return (node.column_x, expander.nodes[node].position[1], node.column_z)
        return node

    def heuristic(node: Node) -> float:
        nx, ny, nz = node_coords(node)
        dxz = abs(nx - gx_col) + abs(nz - gz_col)
        dy = abs(ny - gy)
        return max(dxz * unit_h, dy * walk_ticks)

    # Each surface retains the non-dominated costs and two independent budgets.
    start_key: State = (request.start, 0, 0)
    best: dict[State, float] = {start_key: 0.0}
    frontier: dict[Node, list[tuple[float, int, int]]] = {request.start: [(0.0, 0, 0)]}
    previous: dict[State, tuple[State, Macro | None]] = {}
    heap: list[tuple[float, int, float, int, State]] = []
    serial = 0
    heapq.heappush(heap, (heuristic(request.start), 0, 0.0, serial, start_key))
    expanded = 0
    cost_limit = math.inf if max_cost_ticks is None else float(max_cost_ticks) - 1.0e-6
    best_goal: State | None = None

    def push_state(
        parent_state: State,
        next_node: Node,
        next_used_place: int,
        next_used_dig: int,
        next_g: float,
        macro_edge: Macro | None,
    ) -> None:
        nonlocal serial
        h = heuristic(next_node)
        if next_g + h >= cost_limit:
            return
        labels = frontier.get(next_node, ())
        if any(cost <= next_g + 1.0e-9 and placed <= next_used_place and dug <= next_used_dig
               for cost, placed, dug in labels):
            return
        frontier[next_node] = [
            (cost, placed, dug) for cost, placed, dug in labels
            if not (next_g <= cost + 1.0e-9 and next_used_place <= placed and next_used_dig <= dug)
        ]
        frontier[next_node].append((next_g, next_used_place, next_used_dig))
        next_key = (next_node, next_used_place, next_used_dig)
        best[next_key] = next_g
        previous[next_key] = (parent_state, macro_edge)
        serial += 1
        heapq.heappush(heap, (next_g + h, next_used_place + next_used_dig, next_g, serial, next_key))

    while heap and expanded < policy.maximum_search_nodes:
        f_score, _, g_cost, _, state = heapq.heappop(heap)
        if f_score >= cost_limit:
            break
        if g_cost > best.get(state, math.inf) + 1.0e-9:
            continue
        node, used_place, used_dig = state
        if any(cost <= g_cost + 1.0e-9 and placed <= used_place and dug <= used_dig
               and (cost < g_cost - 1.0e-9 or placed < used_place or dug < used_dig)
               for cost, placed, dug in frontier[node]):
            continue
        expanded += 1
        if node == request.goal or (goal_node is None and node == (gx_col, gy, gz_col)):
            if not (used_place or used_dig):
                return None
            best_goal = state
            break

        left = budget - used_place
        left_dig = mining_budget - used_dig
        if isinstance(node, SurfaceNodeId):
            # 1. Real movement edges from the shared _SurfaceExpander.
            real_targets: dict[tuple[int, float, int], float] = {}
            for edge in expander.outgoing(node):
                edge_cost = float(_surface_edge_cost_ticks(edge))
                end_node = expander.nodes[edge.end]
                end_coord = (
                    edge.end.column_x, end_node.position[1], edge.end.column_z,
                )
                if edge_cost < real_targets.get(end_coord, math.inf):
                    real_targets[end_coord] = edge_cost
                push_state(state, edge.end, used_place, used_dig, g_cost + edge_cost, None)

            current_node = expander.nodes[node]
            if left_dig > 0:
                for macro in generate_mining_transitions(
                    snapshot.world, node, current_node.position[1], snapshot.bounds,
                    walk_ticks, policy, left_dig, real_targets=real_targets, catalog=catalog,
                    hotbar_tools=hotbar_tools, recently_placed=recently_placed, goal_position=goal_position,
                    remaining_placement_budget=left, jump_up_ticks=jump_ticks,
                ):
                    step = macro.first_step
                    work_face = (node.column_x, node.column_z, node.vertical_band, node.surface_index)
                    if ("mine", work_face, step.target, step.face) not in excluded_mining:
                        push_state(state, macro.end_coords, used_place + macro.required_placements,
                                   used_dig + macro.mined_blocks,
                                   g_cost + macro.cost_ticks, macro)
            if left <= 0:
                continue
            for macro in generate_placement_transitions(
                snapshot.world,
                node,
                current_node.position[1],
                snapshot.bounds,
                walk_ticks,
                policy,
                left,
                real_targets=real_targets,
                allow_speculative_landing=False,
                jump_up_ticks=jump_ticks,
                catalog=catalog,
            ):
                lx, ly, lz = macro.end_coords
                end_surfaces = expander.column(lx, lz)
                landing = next(
                    (s for s in end_surfaces if abs(s.position[1] - ly) <= 1.0e-7),
                    None,
                )
                if landing is not None:
                    push_state(
                        state, landing.node_id,
                        used_place + macro.placed_blocks, used_dig,
                        g_cost + macro.cost_ticks,
                        macro,
                    )
                elif unbounded_atomic:
                    push_state(
                        state, macro.end_coords,
                        used_place + macro.placed_blocks, used_dig,
                        g_cost + macro.cost_ticks,
                        macro,
                    )
        else:
            # A virtual stand created by clearing headroom or supplying support.
            vx, vy, vz = node
            # 1. Re-enter real surface at this column if one exists.
            reentered = False
            for surface in expander.column(vx, vz):
                if abs(surface.position[1] - vy) <= 1.0e-7:
                    push_state(state, surface.node_id, used_place, used_dig, g_cost, None)
                    reentered = True
            if reentered:
                continue
            # 2. Step or jump from the virtual surface onto adjacent real ground.
            feet_y = round(vy)
            for dx, dz, _ in _DIRECTIONS:
                nx, nz = vx + dx, vz + dz
                if not _inside_xz(snapshot.bounds, nx, nz):
                    continue
                for surface in expander.column(nx, nz):
                    sy = surface.position[1]
                    if abs(sy - vy) <= 0.6 + 1.0e-7:
                        if _has_known_standing_headroom(snapshot.world, nx, round(sy), nz):
                            push_state(state, surface.node_id, used_place, used_dig, g_cost + walk_ticks, None)
                    elif abs(sy - (vy + 1.0)) <= 0.1 + 1.0e-7:
                        if (_is_known_air(snapshot.world, (vx, feet_y + 2, vz))
                                and _has_known_standing_headroom(snapshot.world, nx, round(sy), nz)):
                            push_state(
                                state, surface.node_id, used_place, used_dig,
                                g_cost + max(walk_ticks, float(jump_ticks)),
                                None,
                            )
                    elif 0.6 < vy - sy <= 3.0 + 1.0e-7:
                        sy_int = round(sy)
                        if all(_is_known_air(snapshot.world, (nx, y, nz))
                               for y in range(sy_int, feet_y + 2)):
                            push_state(
                                state, surface.node_id, used_place, used_dig,
                                g_cost + walk_ticks * (1.0 + (vy - sy) * 0.5),
                                None,
                            )
            # 3. Continue atomic bridge/pillar placements through known air.
            if left > 0:
                for end_coords, used_k, edge_cost in generate_speculative_placement_neighbors(
                    snapshot.world,
                    node,
                    snapshot.bounds,
                    walk_ticks,
                    policy,
                    left,
                    jump_up_ticks=jump_ticks,
                    catalog=catalog,
                    allow_unknown_headroom=False,
                ):
                    push_state(
                        state, end_coords,
                        used_place + used_k, used_dig,
                        g_cost + edge_cost,
                        None,
                    )
            if left_dig > 0:
                for macro in _mining_transitions(
                    snapshot.world, SurfaceNodeId(vx, vz, feet_y, 0), vy, snapshot.bounds,
                    walk_ticks, policy, left_dig, real_targets=None, allow_speculative_landing=False,
                    speculative_origin=True, hotbar_tools=hotbar_tools, recently_placed=recently_placed,
                    goal_column=None, goal_position=goal_position,
                    remaining_placement_budget=left, jump_up_ticks=jump_ticks,
                    catalog=catalog,
                ):
                    push_state(state, macro.end_coords, used_place + macro.required_placements,
                               used_dig + macro.mined_blocks,
                               g_cost + macro.cost_ticks, None)

    if best_goal is None:
        return None

    chain_states: list[State] = [best_goal]
    chain_macros: list[Macro | None] = []
    while chain_states[-1] != start_key:
        parent, macro = previous[chain_states[-1]]
        chain_states.append(parent)
        chain_macros.append(macro)
    chain_states.reverse()
    chain_macros.reverse()

    first_macro = next((m for m in chain_macros if m is not None), None)
    if first_macro is None:
        return None

    def state_cell(node_ref: Node) -> tuple[int, int, int]:
        cx, cy, cz = node_coords(node_ref)
        return (cx, round(cy), cz)

    full_path: list[tuple[int, int, int]] = []
    for index, macro in enumerate(chain_macros):
        if macro is None:
            cell = state_cell(chain_states[index][0])
            if not full_path or full_path[-1] != cell:
                full_path.append(cell)
        else:
            for cell in macro.path:
                if not full_path or full_path[-1] != cell:
                    full_path.append(cell)
    last_cell = state_cell(chain_states[-1][0])
    if not full_path or full_path[-1] != last_cell:
        full_path.append(last_cell)

    step = first_macro.first_step
    identity = dict(
        request_id=request.request_id,
        goal_id=request.goal_id,
        goal_revision=request.goal_revision,
        world_session=request.world_session,
        policy=policy,
    )
    if isinstance(step, MiningStep):
        requirement = build_required_block_mining(step, **identity)
    else:
        requirement = build_required_interaction(
            step, **identity, use_material_policy=use_material_policy,
            expected_item_id=expected_item_id, expected_block_id=expected_block_id,
        )
    return TerrainChangePlan(
        requirement=requirement,
        work_node=step.work_node,
        path=tuple(full_path),
        required_placements=best_goal[1],
        expanded_nodes=max(1, expanded),
        total_cost_ticks=best[best_goal],
        step_kind=step.kind,
        required_minings=best_goal[2],
    )
