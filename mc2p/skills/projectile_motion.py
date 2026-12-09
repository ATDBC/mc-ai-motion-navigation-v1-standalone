"""Ordinary arrows in air, using Minecraft 1.21 projectile tick order."""
from __future__ import annotations


ARROW_ENTITY_TYPE = "minecraft:arrow"
ARROW_DRAG = 0.99
ARROW_GRAVITY = 0.05
# PersistentProjectileEntity.getEntityCollision calls the ProjectileUtil
# overload that expands each target box by 0.3f (Minecraft 1.21).
ARROW_HIT_MARGIN = 0.30000001192092896


def arrow_step(position, velocity):
    # PersistentProjectileEntity.tick: sweep before applying air drag and gravity.
    end = tuple(p + v for p, v in zip(position, velocity))
    after = tuple(v * ARROW_DRAG for v in velocity)
    return end, (after[0], after[1] - ARROW_GRAVITY, after[2])


def segment_box_entry(start, end, box) -> float | None:
    """First intersection fraction on a closed segment and an axis-aligned box."""
    near, far = 0.0, 1.0
    for i in range(3):
        delta = end[i] - start[i]
        if delta == 0.0:
            if not box[i] <= start[i] <= box[i + 3]:
                return None
            continue
        lo, hi = sorted(((box[i] - start[i]) / delta, (box[i + 3] - start[i]) / delta))
        near, far = max(near, lo), min(far, hi)
        if near > far:
            return None
    return near


def arrow_hit_fraction(start, end, target_box) -> float | None:
    expanded = tuple(value + (-ARROW_HIT_MARGIN if axis < 3 else ARROW_HIT_MARGIN)
                     for axis, value in enumerate(target_box))
    return segment_box_entry(start, end, expanded)
