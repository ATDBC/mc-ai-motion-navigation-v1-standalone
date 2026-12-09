"""D138 高度图；模拟和 Fabric 共用，不包含导航配置。"""
from __future__ import annotations

from dataclasses import dataclass, replace
import random
from types import MappingProxyType
from collections.abc import Mapping

from tests.sim.backend import Scene, SLAB_ID


@dataclass(frozen=True, slots=True)
class ContinuityCourse:
    name: str
    heights: Mapping[tuple[int, int], int]
    start: tuple[float, float, float]
    goal: tuple[float, float, float]
    yaw_degrees: float = 0.0
    damage_budget: float = 0.0
    # Coordinates name the top block to replace with a bottom slab. heights
    # still stores that block's integer Y, not the fractional support surface.
    top_slabs: frozenset[tuple[int, int]] = frozenset()

    def __post_init__(self):
        object.__setattr__(self, "heights", MappingProxyType(dict(self.heights)))
        object.__setattr__(self, "top_slabs", frozenset(self.top_slabs))
        if not self.top_slabs <= self.heights.keys():
            raise ValueError("top slabs must belong to course columns")


def _straight(name, rows, goal):
    return ContinuityCourse(
        name, {(x, z): top for z, top in enumerate(rows) if top is not None
               for x in (-1, 0, 1)}, (.5, 64., .5), goal,
    )


def _hill(name, rows, first_x, first_z, goal):
    return ContinuityCourse(
        name, {(first_x + x, first_z + z): top
               for z, row in enumerate(rows) for x, top in enumerate(row)},
        (.5, 64., -1.5), goal,
    )


def _irregular_field() -> ContinuityCourse:
    # The maximum of Manhattan-distance hills is 1-Lipschitz: every shared
    # edge changes by at most one block, so the full rectangle is connected.
    rng = random.Random(138139)
    peaks = [(rng.randrange(-4, 5), rng.randrange(15), rng.randrange(64, 67))
             for _ in range(14)]
    heights = {(x, z): max(63, max(h - abs(x-px) - abs(z-pz) for px, pz, h in peaks))
               for x in range(-4, 5) for z in range(15)}
    return ContinuityCourse("irregular-field", heights,
                            (.5, heights[0, 0]+1., .5), (.5, heights[0, 14]+1., 14.5))


def all_courses() -> tuple[ContinuityCourse, ...]:
    original = (
        _straight("flat", [63] * 13, (.5, 64., 11.5)),
        _straight("gap-walk-gap", [63] * 3 + [None] + [63] * 3 + [None] + [63] * 5,
                  (.5, 64., 11.5)),
        _straight("gap-gap-2", [63] * 3 + [None] + [63] * 2 + [None] + [63] * 5,
                  (.5, 64., 10.5)),
        _straight("gap-gap-1", [63] * 3 + [None, 63, None] + [63] * 5,
                  (.5, 64., 9.5)),
        _straight("steps-up", [63] * 3 + [64] * 2 + [65] * 2 + [66] * 4,
                  (.5, 67., 9.5)),
        _straight("gap-then-up", [63] * 3 + [None] + [63] * 2 + [64] * 4,
                  (.5, 65., 8.5)),
        _straight("up-then-gap", [63] * 3 + [64] * 2 + [None] + [64] * 4,
                  (.5, 65., 8.5)),
        _straight("down-then-gap", [63] * 3 + [62] * 2 + [None] + [62] * 4,
                  (.5, 63., 8.5)),
        _hill("hill-switchback", [
            [63, 63, 63, 63, 63, 63, 63],
            [63, 63, 63, 63, 63, 63, 63],
            [63, 63, 63, 63, 63, 63, 63],
            [63, 63, 64, 65, 65, 65, 63],
            [63, 63, 65, 66, 67, 66, 63],
            [63, 68, 68, 68, 68, 66, 63],
            [63, 69, 70, 69, 68, 66, 63],
            [63, 69, 71, 69, 67, 66, 63],
            [63, 69, 71, 69, 63, 63, 63],
            [63, 69, 69, 69, 63, 63, 63],
            [63, 63, 63, 63, 63, 63, 63],
        ], -2, -3, (.5, 72., 5.5)),
        _hill("hill-pyramid", [[63] * 9 for _ in range(3)] + [
            [63, 63, 63, 63, 63, 63, 63, 63, 63],
            [63, 63, 64, 64, 63, 63, 63, 63, 63],
            [63, 64, 64, 65, 65, 64, 63, 63, 63],
            [63, 64, 65, 65, 66, 65, 64, 63, 63],
            [63, 63, 65, 66, 66, 67, 65, 64, 63],
            [63, 63, 64, 66, 67, 68, 66, 64, 63],
            [63, 63, 64, 65, 67, 67, 66, 63, 63],
            [63, 63, 63, 64, 65, 66, 65, 63, 63],
            [63, 63, 63, 63, 64, 64, 63, 63, 63],
        ], -4, -3, (1.5, 69., 5.5)),
    )
    return original + (
        replace(original[8], name="hill-descent", start=original[8].goal,
                goal=original[8].start, yaw_degrees=180.),
        _straight("up-down-alternate", [63]*3 + ([64]*2 + [63]*2)*4, (.5, 64., 17.5)),
        _straight("long-mixed", [63]*5 + [64]*3 + [65]*3 + [None] + [65]*3
                  + [64]*3 + [None] + [64]*3 + [None] + [64]*3 + [65]*5,
                  (.5, 66., 29.5)),
        _straight("drop-2", [63]*4 + [61]*9, (.5, 62., 11.5)),
        replace(_straight("drop-4-budget", [67]*4 + [63]*9, (.5, 64., 11.5)),
                start=(.5, 68., .5), damage_budget=2.),
        _irregular_field(),
        replace(_straight("slab-steps", [63]*3 + [64]*4 + [65]*4 + [66]*6,
                          (.5, 67., 15.5)),
                top_slabs=frozenset((x, z) for x in (-1, 0, 1) for z in (3, 4, 7, 8, 11, 12))),
    )


def long_jump_courses() -> tuple[ContinuityCourse, ...]:
    """T106 long-jump courses, kept separate from the frozen 17-course suite."""
    turn_heights = {(x, z): 63 for x in (-1, 0, 1) for z in range(4)}
    turn_heights.update({(x, z): 63 for x in range(-1, 9) for z in (7, 8, 9)})
    return (
        _straight("lj-gap-2", [63]*4 + [None]*2 + [63]*6, (.5, 64., 11.5)),
        _straight("lj-gap-3", [63]*4 + [None]*3 + [63]*6, (.5, 64., 12.5)),
        _straight("lj-rest-gap-3", [63] + [None]*3 + [63]*6, (.5, 64., 9.5)),
        _straight("lj-gap2-gap3", [63]*4 + [None]*2 + [63]*3 + [None]*3 + [63]*5,
                  (.5, 64., 16.5)),
        _straight("lj-gap3-gap1", [63]*4 + [None]*3 + [63]*2 + [None] + [63]*5,
                  (.5, 64., 14.5)),
        _straight("lj-gap2-then-up", [63]*4 + [None]*2 + [63]*2 + [64]*4,
                  (.5, 65., 11.5)),
        ContinuityCourse("lj-gap3-then-turn", turn_heights,
                         (.5, 64., .5), (8.5, 64., 7.5)),
    )


def sprint_courses() -> tuple[ContinuityCourse, ...]:
    """D147 long straight courses, separate from the frozen 17 + 7 suite."""
    turn_heights = {(x, z): 63 for x in (-1, 0, 1) for z in range(17)}
    turn_heights.update({(x, z): 63 for x in range(17) for z in (14, 15, 16)})
    return (
        _straight("straight-20", [63] * 22, (.5, 64., 20.5)),
        _straight("straight-30", [63] * 32, (.5, 64., 30.5)),
        ContinuityCourse("L-15-15", turn_heights,
                         (.5, 64., .5), (15.5, 64., 15.5)),
    )


def course_scene(course: ContinuityCourse) -> Scene:
    solids = {(x, y, z): "minecraft:stone"
              for (x, z), top in course.heights.items() for y in range(60, top + 1)}
    for x, z in course.top_slabs:
        solids[x, course.heights[x, z], z] = SLAB_ID + "[type=bottom]"
    xs, zs = zip(*course.heights)
    return Scene(solids, ((min(xs) - 3, max(xs) + 3), (52, 80),
                          (min(zs) - 3, max(zs) + 3)))
