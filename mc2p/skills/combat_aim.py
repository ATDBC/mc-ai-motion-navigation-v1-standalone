"""Shared player-eye to visible-entity-point aiming geometry."""
from __future__ import annotations

import math
from typing import Callable

from mc2p.contracts.common import ContractViolation, require_finite
from mc2p.contracts.observation import Vec3V0


PointSightCheck = Callable[[Vec3V0, Vec3V0], bool]

_UPPER_CENTER_HEIGHT_FRACTION = 0.75
_NEAR_UPPER_HEIGHT_FRACTION = 0.85
_NEAR_SIDE_WIDTH_FRACTION = 0.35
_DEFAULT_EYE_HEIGHT_BLOCKS = 1.62


def _angles_to_relative_point(
    relative_point: Vec3V0,
    eye_height_blocks: float,
) -> tuple[float, float]:
    horizontal = max(
        math.hypot(relative_point.x, relative_point.z),
        .001,
    )
    yaw = math.degrees(math.atan2(-relative_point.x, relative_point.z))
    pitch = math.degrees(math.atan2(
        eye_height_blocks - relative_point.y,
        horizontal,
    ))
    return yaw, pitch


def _validate_aim_inputs(
    relative_position: Vec3V0,
    bounding_box_size: Vec3V0,
    eye_height_blocks: float,
) -> None:
    if (type(relative_position) is not Vec3V0
            or type(bounding_box_size) is not Vec3V0):
        raise ContractViolation("combat aim requires typed relative geometry")
    require_finite(eye_height_blocks, "combat eye height")
    if eye_height_blocks <= 0 or bounding_box_size.y <= 0:
        raise ContractViolation("combat aim heights must be positive")


def combat_aim_angles(
    relative_position: Vec3V0,
    bounding_box_size: Vec3V0,
    eye_height_blocks: float,
    *,
    own_position: Vec3V0 | None = None,
    sight_clear: PointSightCheck | None = None,
) -> tuple[float, float] | None:
    """Return absolute Minecraft yaw/pitch from the observed player eye.

    Without ``sight_clear`` (or ``own_position``), aims at the box center.
    When both are provided, selects the first visible candidate point or returns
    ``None`` if all candidates are occluded.
    """
    if sight_clear is not None and own_position is not None:
        return select_visible_aim_angles(
            own_position,
            relative_position,
            bounding_box_size,
            eye_height_blocks,
            sight_clear,
        )
    _validate_aim_inputs(relative_position, bounding_box_size, eye_height_blocks)
    center = Vec3V0(
        relative_position.x,
        relative_position.y + bounding_box_size.y / 2,
        relative_position.z,
    )
    return _angles_to_relative_point(center, eye_height_blocks)


def aim_candidate_offsets(
    relative_position: Vec3V0,
    bounding_box_size: Vec3V0,
) -> tuple[Vec3V0, ...]:
    """Ordered aim candidates relative to observer feet: center, upper center, near upper side."""
    if (type(relative_position) is not Vec3V0
            or type(bounding_box_size) is not Vec3V0):
        raise ContractViolation("combat aim requires typed relative geometry")
    if bounding_box_size.y <= 0:
        raise ContractViolation("combat aim heights must be positive")
    rx, ry, rz = relative_position.x, relative_position.y, relative_position.z
    bx = max(0.0, bounding_box_size.x)
    by = bounding_box_size.y
    bz = max(0.0, bounding_box_size.z)
    center = Vec3V0(rx, ry + by / 2, rz)
    upper_center = Vec3V0(rx, ry + _UPPER_CENTER_HEIGHT_FRACTION * by, rz)
    dist_xz = math.hypot(rx, rz)
    if dist_xz > 1.0e-6:
        ux, uz = -rx / dist_xz, -rz / dist_xz
        step_x = ux * min(bx * _NEAR_SIDE_WIDTH_FRACTION, dist_xz * 0.5)
        step_z = uz * min(bz * _NEAR_SIDE_WIDTH_FRACTION, dist_xz * 0.5)
    else:
        step_x = step_z = 0.0
    near_upper = Vec3V0(
        rx + step_x,
        ry + _NEAR_UPPER_HEIGHT_FRACTION * by,
        rz + step_z,
    )
    return (center, upper_center, near_upper)


def select_visible_aim_point(
    own_position: Vec3V0,
    relative_position: Vec3V0,
    bounding_box_size: Vec3V0,
    eye_height_blocks: float,
    sight_clear: PointSightCheck | None = None,
) -> Vec3V0 | None:
    """Return the first visible aim candidate (relative to observer feet), or None."""
    if type(own_position) is not Vec3V0:
        raise ContractViolation("combat aim requires typed observer position")
    _validate_aim_inputs(relative_position, bounding_box_size, eye_height_blocks)
    candidates = aim_candidate_offsets(relative_position, bounding_box_size)
    if sight_clear is None:
        return candidates[0]
    eye = Vec3V0(own_position.x, own_position.y + eye_height_blocks, own_position.z)
    for candidate in candidates:
        world_point = Vec3V0(
            own_position.x + candidate.x,
            own_position.y + candidate.y,
            own_position.z + candidate.z,
        )
        if sight_clear(eye, world_point):
            return candidate
    return None


def select_visible_aim_angles(
    own_position: Vec3V0,
    relative_position: Vec3V0,
    bounding_box_size: Vec3V0,
    eye_height_blocks: float,
    sight_clear: PointSightCheck | None = None,
) -> tuple[float, float] | None:
    """Return yaw/pitch to the first visible aim candidate, or None when all are occluded."""
    point = select_visible_aim_point(
        own_position,
        relative_position,
        bounding_box_size,
        eye_height_blocks,
        sight_clear,
    )
    if point is None:
        return None
    return _angles_to_relative_point(point, eye_height_blocks)


def has_visible_aim_point(
    stand: Vec3V0,
    target_position: Vec3V0,
    bounding_box_size: Vec3V0,
    sight_clear: PointSightCheck,
    *,
    eye_height_blocks: float = _DEFAULT_EYE_HEIGHT_BLOCKS,
) -> bool:
    """True when at least one aim candidate on target is visible from stand."""
    if type(stand) is not Vec3V0 or type(target_position) is not Vec3V0:
        raise ContractViolation("combat aim visibility requires typed positions")
    relative = Vec3V0(
        target_position.x - stand.x,
        target_position.y - stand.y,
        target_position.z - stand.z,
    )
    return (
        select_visible_aim_point(
            stand, relative, bounding_box_size, eye_height_blocks, sight_clear,
        )
        is not None
    )
