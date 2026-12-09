"""Build simulation truth from archived maze layouts, without seeding actor memory."""
from __future__ import annotations

from collections import deque
import json
import math
from pathlib import Path
import random

from tests.sim.backend import Scene


ROOT = Path(__file__).resolve().parents[2]
MAZE_NAMES = tuple(f"maze_{number:02d}" for number in range(1, 7))

# These coordinates describe the fixture, never an input to the explorer.
DEAD_END_JUNCTION = (.5, 64., 6.5)
DEAD_END_FORWARD_CANDIDATE = (.5, 64., 8.5)
DEAD_END_EXIT_CANDIDATE = (-1.5, 64., 6.5)


def maze_scene(name: str) -> tuple[Scene, tuple[float, float, float], tuple[float, float, float]]:
    """Return the truth world, original start and original goal for one maze.

    The runner's ``with_floor`` fills the minimum volume y *inclusively*.
    Keeping that minimum at floor_y preserves the original one-block-higher feet.
    Privileged wall columns are used only here to construct the test world.
    """
    if name not in MAZE_NAMES:
        raise ValueError(f"unknown archived maze: {name}")
    family = ("navigation-mazes-v1" if name in MAZE_NAMES[:3]
              else "navigation-maze-boundaries-v1")
    layout = json.loads((ROOT / "experiments" / family / "layouts"
                         / f"{name}.json").read_text(encoding="utf-8"))
    size_x, size_z = layout["size_blocks"]
    floor_y = layout["floor_y"]
    wall_height = layout["wall_height_blocks"]
    solids = {(x, floor_y, z): layout["floor_block"]
              for x in range(size_x) for z in range(size_z)}
    for x, z in layout["privileged_layout"]["wall_columns"]:
        for y in range(floor_y + 1, floor_y + wall_height + 1):
            solids[(x, y, z)] = layout["wall_block"]
    scene = Scene(solids, ((0, size_x - 1),
                           (floor_y, floor_y + wall_height + 3),
                           (0, size_z - 1)))
    start = tuple(float(value) for value in layout["proposed_initial_pose"]["position"])
    goal = tuple(float(value) for value in layout["proposed_actor_task"]["position"])
    return scene, start, goal


def dead_end_scene() -> tuple[Scene, tuple[float, float, float], tuple[float, float, float]]:
    """Two-block passages with a tempting, bent dead end beyond the junction.

    From start (.5, 1.5), the two representative candidates have scores
    7 + 22 = 29 (forward), and 7 + sqrt(2**2 + 24**2) > 31 (exit).
    The forward passage bends east before its sealed end, hiding the seal
    from the junction. The real passage first goes west, away from the goal.
    """
    stone = "minecraft:stone"
    inside = {(x, z) for x in (0, 1) for z in range(26)}
    inside |= {(x, z) for x in range(10) for z in (24, 25)}
    inside |= {(x, z) for x in range(-8, 2) for z in (6, 7)}
    inside |= {(x, z) for x in (-8, -7) for z in range(6, 32)}
    inside |= {(x, z) for x in range(-8, 2) for z in (30, 31)}
    walls = {(x + dx, z + dz) for x, z in inside
             for dx in (-1, 0, 1) for dz in (-1, 0, 1)} - inside
    x0, x1 = min(x for x, _ in walls), max(x for x, _ in walls)
    z0, z1 = min(z for _, z in walls), max(z for _, z in walls)
    solids = {(x, 63, z): stone for x in range(x0, x1 + 1)
              for z in range(z0, z1 + 1)}
    solids.update({(x, y, z): stone for x, z in walls for y in range(64, 67)})
    return Scene(solids, ((x0, x1), (63, 70), (z0, z1))), (.5, 64., 1.5), (.5, 64., 30.5)


def _passages_scene(inside: set[tuple[int, int]], top: int = 66) -> Scene:
    """Build the lead probe's full-stone, two-dimensional passage fixture."""
    stone = "minecraft:stone"
    walls = {(x + dx, z + dz) for x, z in inside
             for dx in (-1, 0, 1) for dz in (-1, 0, 1)} - inside
    x0, x1 = min(x for x, _ in walls), max(x for x, _ in walls)
    z0, z1 = min(z for _, z in walls), max(z for _, z in walls)
    solids = {(x, 63, z): stone for x in range(x0, x1 + 1)
              for z in range(z0, z1 + 1)}
    solids.update({(x, y, z): stone for x, z in walls for y in range(64, top + 1)})
    return Scene(solids, ((x0, x1), (63, top + 4), (z0, z1)))


def long_dead_end_scene(depth: int = 45):
    """A deep forward dead end whose real exit goes west at the junction."""
    inside = {(x, z) for x in (0, 1) for z in range(depth + 8)}
    inside |= {(x, z) for x in range(10) for z in (depth + 6, depth + 7)}
    inside |= {(x, z) for x in range(-8, 2) for z in (6, 7)}
    inside |= {(x, z) for x in (-8, -7) for z in range(6, depth + 14)}
    inside |= {(x, z) for x in range(-8, 2) for z in (depth + 12, depth + 13)}
    return _passages_scene(inside), (.5, 64., 1.5), (.5, 64., depth + 12.5)


def bent_dead_end_scene(size: int):
    """The corrected ``l_sealed`` probe: east/south dead end, westward exit."""
    inside = {(x, z) for x in range(size) for z in (0, 1)}
    inside |= {(x, z) for x in (size - 2, size - 1) for z in range(size)}
    inside |= {(x, z) for x in range(-8, 0) for z in (0, 1)}
    inside |= {(x, z) for x in (-8, -7) for z in range(size + 6)}
    inside |= {(x, z) for x in range(-8, size + 3) for z in (size + 4, size + 5)}
    inside |= {(x, z) for x in (size + 1, size + 2)
               for z in range(size - 2, size + 6)}
    return _passages_scene(inside), (1.5, 64., .5), (size + 1.5, 64., size - 1.5)


def open_yard_scene(size: int, goal_x: int | None = None):
    """Open square with the lead probe's diagonal or off-centre goal."""
    stone = "minecraft:stone"
    solids = {(x, 63, z): stone for x in range(size) for z in range(size)}
    scene = Scene(solids, ((0, size - 1), (63, 68), (0, size - 1)))
    return scene, (1.5, 64., 1.5), ((size if goal_x is None else goal_x) - 1.5,
                                  64., size - 1.5)


def far_corridor_scene(length: int = 100):
    inside = {(x, z) for x in (0, 1) for z in range(length + 2)}
    return _passages_scene(inside), (.5, 64., 1.5), (.5, 64., length + .5)


def far_open_scene(length: int = 100):
    stone = "minecraft:stone"
    solids = {(x, 63, z): stone for x in range(-8, 9) for z in range(length + 2)}
    scene = Scene(solids, ((-8, 8), (63, 68), (0, length + 1)))
    return scene, (.5, 64., 1.5), (.5, 64., length + .5)


def sealed_goal_scene():
    """A walled 30-square yard with a sealed room around a standable goal."""
    stone = "minecraft:stone"
    scene = _passages_scene({(x, z) for x in range(30) for z in range(30)})
    for y in (64, 65, 66):
        for x in range(18, 23):
            for z in range(18, 23):
                if x in (18, 22) or z in (18, 22):
                    scene.solids[(x, y, z)] = stone
    return scene, (2.5, 64., 2.5), (20.5, 64., 20.5)


def _obstacle_yard(walls, start=(1.5, 64., 1.5), goal=(62.5, 64., 62.5)):
    stone = "minecraft:stone"
    solids = {(x, 63, z): stone for x in range(64) for z in range(64)}
    solids.update({(x, y, z): stone for x, z in walls for y in range(64, 67)})
    return Scene(solids, ((0, 63), (63, 70), (0, 63))), start, goal


def _yard_connected(walls, start, goal):
    source = (math.floor(start[0]), math.floor(start[2]))
    target = (math.floor(goal[0]), math.floor(goal[2]))
    seen, pending = {source}, deque([source])
    while pending:
        x, z = pending.popleft()
        if (x, z) == target:
            return True
        for point in ((x + 1, z), (x - 1, z), (x, z + 1), (x, z - 1)):
            if (0 <= point[0] < 64 and 0 <= point[1] < 64
                    and point not in walls and point not in seen):
                seen.add(point)
                pending.append(point)
    return False


def scatter_scene(percent: int = 5, seed: int = 1):
    """A 64-square yard with seeded, three-block pillars and a connected goal."""
    start, goal = (1.5, 64., 1.5), (62.5, 64., 62.5)
    rng = random.Random(seed)
    cells = [(x, z) for x in range(64) for z in range(64)
             if (x, z) not in {(1, 1), (62, 62)}]
    walls = set(rng.sample(cells, round(4096 * percent / 100)))
    # Redraw rather than carving a privileged path through the obstacles.
    while not _yard_connected(walls, start, goal):
        walls = set(rng.sample(cells, round(4096 * percent / 100)))
    return _obstacle_yard(walls, start, goal)


def long_wall_scene():
    """A long wall with its only opening at the end farther from the goal."""
    # Extend through the simulator's floor halo so there is no second opening.
    return _obstacle_yard({(32, z) for z in range(6, 66)})


def u_trap_scene():
    """Start inside a U whose opening faces away from the goal."""
    walls = ({(x, 38) for x in range(20, 44)}
             | {(x, z) for x in (20, 43) for z in range(12, 39)})
    return _obstacle_yard(walls, (31.5, 64., 25.5), (31.5, 64., 43.5))
