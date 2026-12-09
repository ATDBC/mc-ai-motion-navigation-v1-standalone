"""Local geometries for T287 with the same observed-map exploration runner."""
from __future__ import annotations

from tests.sim.backend import SLAB_ID, Scene


SCENES = (
    "t287-only-gap", "t287-jump-or-detour", "t287-short-bypass", "t287-low-wall",
    "t287-half-step", "t287-drop", "t287-occluded-drop", "t287-longjump-turn",
)


def load_scene(name):
    if name not in SCENES:
        raise ValueError(f"Unknown T287 fixture: {name}")
    stone = "minecraft:stone"
    start, goal = (.5, 64., .5), (.5, 64., 28.5)
    yaw = 0.
    solids = {}

    def floor(x0, x1, z0, z1, y=63):
        solids.update({(x, y, z): stone
                       for x in range(x0, x1 + 1) for z in range(z0, z1 + 1)})

    floor(-1, 1, 0, 29)
    if name in ("t287-only-gap", "t287-jump-or-detour", "t287-short-bypass"):
        for x in range(-1, 2):
            del solids[x, 63, 8]
        if name == "t287-only-gap":
            solids.update({(x, y, z): stone for x in (-2, 2)
                           for y in range(63, 69) for z in range(-1, 30)})
        else:
            bypass = 7 if name == "t287-jump-or-detour" else 1
            floor(2, bypass, 6, 7)
            floor(bypass, bypass, 8, 9)
            floor(2, bypass, 10, 11)
    elif name == "t287-low-wall":
        # The wide start shelf exposes the lower exit around the side while
        # the one-block route across the wall still requires a height action.
        floor(2, 4, 0, 7)
        del solids[-1, 63, 8]
        del solids[1, 63, 8]
        floor(0, 0, 8, 8, 64)
        start = (4.5, 64., 3.5)
    elif name == "t287-half-step":
        solids.update({(x, 64, z): SLAB_ID + "[type=bottom]"
                       for x in range(-1, 2) for z in range(6, 11)})
    elif name in ("t287-drop", "t287-occluded-drop"):
        for x in range(-1, 2):
            for z in range(6, 30):
                del solids[x, 63, z]
        floor(-1, 1, 6, 29, 61)
        goal = (.5, 62., 14.5)
        if name == "t287-drop":
            # View the two-block landing diagonally from the upper shelf.
            start, yaw = (-.5, 64., 5.5), -52.
        else:
            floor(-4, -2, 3, 6)
            floor(-4, -2, 7, 7, 62)
            floor(-4, -2, 8, 12, 61)
            floor(-2, -2, 12, 13, 61)
            solids.update({(1, y, 6): stone for y in range(62, 66)})
    else:
        solids.clear()
        floor(-1, 1, 0, 7)
        floor(0, 0, 11, 12)
        floor(1, 19, 11, 11)
        goal = (18.5, 64., 11.5)
    scene = Scene(solids, ((-18, 37), (53, 75), (-16, 45))).with_floor()
    return scene, start, goal, yaw, dict(id=name, title=name), [], __file__, "T287"
