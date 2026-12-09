"""Compatibility shim delegating B11 bridge planning to terrain_change_planner."""
from __future__ import annotations

from dataclasses import dataclass

from mc2p.contracts.common import ContractViolation, require_identifier
from mc2p.motion_nav.actions.profiles import ActionProfiles
from mc2p.motion_nav.ground_motion import GroundMotionProfile
from mc2p.motion_nav.known_map_planner import KnownMapSnapshot, SurfacePlanningRequest
from mc2p.motion_nav.terrain_change_planner import (
    PlacementPolicy,
    TerrainChangePlan,
    TerrainChangePolicy,
    plan_terrain_change_route,
)
from mc2p.motion_nav.world_interaction import PlacementMaterialPolicy


# Alias so existing type checks and PlanningUpdate annotations stay uniform.
BridgeInteractionPlan = TerrainChangePlan


@dataclass(frozen=True, slots=True)
class BridgePlacementPolicy:
    expected_item_id: str = "minecraft:dirt"
    expected_block_id: str = "minecraft:dirt"
    maximum_blocks: int = 3
    maximum_search_nodes: int = 4096

    def __post_init__(self) -> None:
        require_identifier(self.expected_item_id, "bridge item id")
        require_identifier(self.expected_block_id, "bridge block id")
        if type(self.maximum_blocks) is not int or not 1 <= self.maximum_blocks <= 3:
            raise ContractViolation("bridge block limit must be within 1..3")
        if (type(self.maximum_search_nodes) is not int
                or not 1 <= self.maximum_search_nodes <= 65_536):
            raise ContractViolation("bridge search budget is invalid")

    def to_terrain_change_policy(self) -> TerrainChangePolicy:
        return TerrainChangePolicy(
            placement=PlacementPolicy(
                material=PlacementMaterialPolicy((self.expected_item_id,), reserve_count=0),
                task_budget=self.maximum_blocks,
                block_cost_equiv_blocks=8.0,
                max_chain_blocks=self.maximum_blocks,
                allow_standing_place=False,
                allow_sneak_bridge=True,
                allow_jump_pillar=False,
                allow_sneak_descend=False,
            ),
            mining=None,
            maximum_search_nodes=self.maximum_search_nodes,
            allow_shortcut_over_detour=False,
        )


_DEFAULT_BRIDGE_GROUND_PROFILE = GroundMotionProfile(
    tick_seconds=0.05,
    acceleration_blocks_per_second2=20.0,
    velocity_retention_per_tick=0.546,
    maximum_speed_blocks_per_second=4.317,
    profile_id="bridge-compat-ground",
)


def plan_next_bridge_interaction(
    snapshot: KnownMapSnapshot,
    request: SurfacePlanningRequest,
    policy: BridgePlacementPolicy,
    *,
    ground_profile: GroundMotionProfile | None = None,
    action_profiles: ActionProfiles | None = None,
) -> BridgeInteractionPlan | None:
    """Return one next bridge placement via the unified terrain-change planner."""
    if (type(snapshot) is not KnownMapSnapshot
            or type(request) is not SurfacePlanningRequest
            or type(policy) is not BridgePlacementPolicy):
        raise ContractViolation("bridge planning requires typed inputs")
    if snapshot.world.session.value != request.world_session:
        raise ContractViolation("bridge planning world session changed")
    if (request.start.vertical_band != request.goal.vertical_band
            or request.start.surface_index != 0
            or request.goal.surface_index != 0):
        return None
    return plan_terrain_change_route(
        snapshot,
        request,
        ground_profile or _DEFAULT_BRIDGE_GROUND_PROFILE,
        action_profiles or ActionProfiles({}),
        policy.to_terrain_change_policy(),
        policy.maximum_blocks,
        use_material_policy=False,
        expected_item_id=policy.expected_item_id,
        expected_block_id=policy.expected_block_id,
    )
