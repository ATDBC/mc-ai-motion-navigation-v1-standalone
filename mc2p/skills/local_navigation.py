"""Observed collision geometry shared by perception and retained control probes."""
from mc2p.contracts.common import ContractViolation
from mc2p.contracts.observation_v3 import ObservedBlockV3, AabbV3
from mc2p.skills.block_geometry import world_boxes


BODY_MARGIN = .35  # Standing width .6 plus .05; other poses are unsupported.


def prepare_block_collision(block: ObservedBlockV3) -> tuple[AabbV3, ...] | None:
    """Pure per-check geometry, not a permission or a cross-observation cache."""
    try:
        boxes = world_boxes(block)
    except ContractViolation:
        return None  # Unsupported geometry is never a clearance certificate.
    if block.fluid_id is not None:
        x,y,z = block.position
        boxes += (AabbV3(x,y,z,x+1,y+1,z+1),)  # Keep the existing unsupported-fluid boundary.
    return boxes
