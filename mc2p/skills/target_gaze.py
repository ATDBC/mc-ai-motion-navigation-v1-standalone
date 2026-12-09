"""Bounded gaze angles for an observed target."""
from __future__ import annotations

import math

from mc2p.contracts.common import ContractViolation, require_finite
from mc2p.contracts.observation import Vec3V0


def target_gaze_angles(
    own_position: Vec3V0,
    eye_height_blocks: float,
    target_position: Vec3V0,
    *,
    target_height_blocks: float = 1.8,
    aim_height_fraction: float = 0.45,
    max_abs_pitch_degrees: float = 35.0,
) -> tuple[float, float]:
    """Return the Minecraft yaw and bounded pitch toward the target's torso."""
    if type(own_position) is not Vec3V0 or type(target_position) is not Vec3V0:
        raise ContractViolation("target gaze requires typed positions")
    require_finite(eye_height_blocks, "target gaze eye height")
    require_finite(target_height_blocks, "target gaze target height")
    require_finite(aim_height_fraction, "target gaze aim height fraction")
    require_finite(max_abs_pitch_degrees, "target gaze pitch limit")
    if eye_height_blocks <= 0 or target_height_blocks <= 0:
        raise ContractViolation("target gaze heights must be positive")
    if not 0 <= aim_height_fraction <= 1:
        raise ContractViolation("target gaze aim height fraction must be in [0, 1]")
    if not 0 <= max_abs_pitch_degrees <= 90:
        raise ContractViolation("target gaze pitch limit must be in [0, 90]")

    dx = target_position.x - own_position.x
    dz = target_position.z - own_position.z
    horizontal = max(math.hypot(dx, dz), 0.001)
    aim_y = target_position.y + target_height_blocks * aim_height_fraction
    yaw = math.degrees(math.atan2(-dx, dz))
    raw_pitch = math.degrees(math.atan2(own_position.y + eye_height_blocks - aim_y, horizontal))
    pitch = max(-max_abs_pitch_degrees, min(max_abs_pitch_degrees, raw_pitch))
    return yaw, pitch
