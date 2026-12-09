"""Truth and geometry references for T272e's additional exploration cases."""

from __future__ import annotations

import math

from tests.sim.backend import Scene
from tests.sim.maze_scenes import long_wall_scene, sealed_goal_scene
from tests.sim.runner import seed_memory


WALL_SCENES = ("long-wall", "long-wall-near-opening", "long-wall-south-goal")
EXTRA_SCENES = (*WALL_SCENES[1:], "sealed-goal", "sealed-body", "long-wall-fabric")
_ROOM_MIN, _ROOM_MAX = 18, 22


def _wall_fixture(name):
    from scripts.exploration_fabric_runtime import build_fixture_from_scene

    source, start, goal = long_wall_scene()
    if name == "long-wall-south-goal":
        # The extra column must be supported on the original yard, before padding.
        goal = (goal[0], goal[1], goal[2] + 1.)
        x, y, z = map(math.floor, goal)
        if (source.solids.get((x, y - 1, z)) != "minecraft:stone"
                or any((x, height, z) in source.solids for height in (y, y + 1))):
            raise ValueError("the south goal must fit on the original yard floor")
    fixture = build_fixture_from_scene("long-wall", source, start, goal, offset=(0, 0, 0))
    scene = fixture.scene
    if name == "long-wall-near-opening":
        # Mirror just the wall in the padded yard. The gap switches from z <= 5
        # to z >= 58 while both endpoints and the entire floor stay in place.
        z_low, z_high = scene.volume[2]
        scene = Scene({(x, y, z_low + z_high - z if y >= start[1] else z): block
                       for (x, y, z), block in scene.solids.items()}, scene.volume)
    return scene, fixture.start, fixture.goal, fixture.yaw_degrees


def load_scene(name):
    """Return the exploration gauge fixture tuple for a T272e case."""
    from scripts.exploration_fabric_runtime import build_fixture_from_scene

    if name == "long-wall-fabric":
        from scripts.exploration_fabric_runtime import build_fixture

        fixture = build_fixture("long-wall")
        scene, start, goal, yaw = fixture.scene, fixture.start, fixture.goal, fixture.yaw_degrees
    elif name in WALL_SCENES:
        scene, start, goal, yaw = _wall_fixture(name)
    elif name in ("sealed-goal", "sealed-body"):
        source, start, goal = sealed_goal_scene()
        if name == "sealed-body":
            start, goal = goal, start
        fixture = build_fixture_from_scene(name, source, start, goal, offset=(0, 0, 0))
        scene, start, goal, yaw = fixture.scene, fixture.start, fixture.goal, fixture.yaw_degrees
    else:
        raise ValueError(f"Unknown T272e exploration scene: {name}")
    return (scene, start, goal, yaw, {"id": name, "title": name}, [],
            "tests/sim/t272e_scenes.py:load_scene", "T272e 扩展场景")


def seed_enclosed_start(runtime, scene, goal):
    """Supply historical facts for the enclosure and one observed goal column."""
    adapter = runtime.navigation_observation_adapter
    feet_y = math.floor(adapter.latest_frame.body.position[1])
    # Include collision owners below the surface scan and overhead clearance.
    heights = (feet_y - 6, feet_y + 7)
    room = ((_ROOM_MIN, _ROOM_MAX), heights, (_ROOM_MIN, _ROOM_MAX))
    goal_x, _, goal_z = map(math.floor, goal)
    goal_column = ((goal_x, goal_x), heights, (goal_z, goal_z))
    for volume in (room, goal_column):
        solids = {point: block for point, block in scene.solids.items()
                  if all(low <= value <= high for value, (low, high) in zip(point, volume))}
        seed_memory(runtime, Scene(solids, volume))
    return adapter.latest_frame


def enclosure_failure_evidence(scene, start, goal, final):
    """Classify an unreachable endpoint using the sealed fixture's actual geometry."""
    if final is None or abs(final[1] - start[1]) >= .1:
        return None
    feet = math.floor(start[1])
    required_walls = ((x, y, z)
                      for x in range(_ROOM_MIN, _ROOM_MAX + 1)
                      for z in range(_ROOM_MIN, _ROOM_MAX + 1)
                      if x in (_ROOM_MIN, _ROOM_MAX) or z in (_ROOM_MIN, _ROOM_MAX)
                      for y in range(feet, feet + 3))
    if any(scene.solids.get(cell) != "minecraft:stone" for cell in required_walls):
        return None

    def inside(point):
        return all(_ROOM_MIN + 1 <= point[axis] < _ROOM_MAX for axis in (0, 2))

    if inside(start) == inside(goal) or inside(final) != inside(start):
        return None
    x, z = math.floor(final[0]), math.floor(final[2])
    if (scene.solids.get((x, feet - 1, z)) != "minecraft:stone"
            or any((x, y, z) in scene.solids for y in (feet, feet + 1))):
        return None
    target = "身体" if inside(start) else "目标"
    return f"{target}位于三格高完整石墙封闭房间内，终点仍在起点一侧的原支撑层，同层步行无解。"


def wall_distance_baseline(scene, start, goal, *, half_width=.3):
    """Length of the shortest flat centerline through the genuine wall opening.

    This is a terrain reference for excess distance. Tangency to the two
    expanded wall corners gives the geometric lower bound for this footprint.
    """
    feet = math.floor(start[1])
    wall = {(x, z) for x, y, z in scene.solids if y == feet}
    xs, zs = zip(*wall)
    x_low, x_high, z_low, z_high = min(xs), max(xs), min(zs), max(zs)
    if wall != {(x, z) for x in range(x_low, x_high + 1)
                for z in range(z_low, z_high + 1)}:
        raise ValueError("wall distance needs a solid rectangular obstacle")
    floor_low, floor_high = scene.volume[2]
    openings = []
    if z_low > floor_low:
        openings.append(z_low - half_width)
    if z_high < floor_high:
        openings.append(z_high + 1 + half_width)
    if len(openings) != 1 or not start[0] < x_low <= x_high < goal[0]:
        raise ValueError("wall distance needs one opening and opposite endpoints")
    crossing_z, = openings
    return (math.dist((start[0], start[2]), (x_low - half_width, crossing_z))
            + (x_high - x_low + 1 + 2 * half_width)
            + math.dist((x_high + 1 + half_width, crossing_z), (goal[0], goal[2])))
