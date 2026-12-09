"""D176 subtitle quantization shared by sound playback and source matching."""
from __future__ import annotations

import math
from typing import Literal


def quantize_sound(
    position: tuple[float, float, float],
    listener_eye: tuple[float, float, float],
    listener_yaw: float,
    volume: float = 1.0,
    attenuation: float | None = 16.0,
) -> tuple[Literal["front", "left", "right"], Literal["loud", "medium", "faint"]] | None:
    """Return audible direction and loudness. None attenuation is Minecraft's NONE."""
    dx, dy, dz = (source - listener for source, listener in zip(position, listener_eye, strict=True))
    horizontal = math.sqrt(dx * dx + dz * dz)
    if horizontal < 0.5:
        return None

    gain = max(0.0, min(1.0, volume))
    if attenuation is not None:
        if attenuation <= 0:
            return None
        radius = max(1.0, volume) * attenuation
        distance = math.sqrt(dx * dx + dy * dy + dz * dz)
        gain *= max(0.0, 1.0 - distance / radius)
    if not gain > 0:
        return None

    yaw = math.radians(listener_yaw)
    sin, cos = math.sin(yaw), math.cos(yaw)
    forward = -dx * sin + dz * cos
    right = -dx * cos - dz * sin
    if forward > 0.5 * horizontal or abs(right) <= 1e-15 * horizontal:
        direction = "front"
    else:
        direction = "right" if right > 0 else "left"
    loudness = "loud" if gain >= 2 / 3 else "medium" if gain >= 1 / 3 else "faint"
    return direction, loudness


def sound_direction_matches(
    sound_direction: Literal["front", "left", "right"],
    position: tuple[float, float, float],
    listener_eye: tuple[float, float, float],
    listener_yaw: float,
) -> bool:
    """Check whether the subtitle sector intersects the expected bearing ±15°."""
    dx, dz = position[0] - listener_eye[0], position[2] - listener_eye[2]
    if math.hypot(dx, dz) < 0.5:
        return False
    bearing = math.remainder(math.degrees(math.atan2(-dx, dz)) - listener_yaw, 360.0)
    bearing = round(bearing, 12)  # Keep inclusive sector edges stable after atan2.
    front_half_angle = 60.0
    tolerance = 15.0
    if sound_direction == "front":
        # Vanilla uses the no-arrow label for the open front cone and exact rear.
        return abs(bearing) < front_half_angle + tolerance or abs(bearing) >= 180.0 - tolerance
    toward_side = bearing if sound_direction == "right" else -bearing
    return toward_side >= front_half_angle - tolerance or toward_side < -180.0 + tolerance
