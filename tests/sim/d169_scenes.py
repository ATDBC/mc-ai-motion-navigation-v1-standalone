"""Collision truth fixtures for D169's ground motion and exploration regressions."""

from tests.sim.backend import SLAB_ID, Scene
from tests.sim.runner import Scenario

_STONE = "minecraft:stone"
_SLAB = SLAB_ID + "[type=bottom]"
_STAIR_SOUTH = "minecraft:oak_stairs[facing=south,half=bottom,shape=straight]"


def pit_side_slab() -> Scenario:
    """Run south down a half slab with lateral velocity toward the east pit."""
    solids = {(x, y, z): _STONE for x in (-1, 0) for z in range(-2, 9)
              for y in range(59, 63 + (z < 2))}
    solids.update({(x, 63, z): _SLAB for x in (-1, 0) for z in range(2, 9)})
    solids.update({(x, 58, z): _STONE for x in range(1, 4) for z in range(-2, 9)})
    return Scenario("d169-pit-side-slab", Scene(solids, ((-3, 4), (57, 69), (-3, 10))),
                    (.55, 64., 1.25), (.5, 63.5, 7.5), preload_map=False,
                    start_velocity_blocks_per_tick=(.06, 0., .20))


def diagonal_stairs_low_ceiling() -> Scenario:
    """The covered stair at (1,64,1) blocks ascent. The east stair is open.

    The diagonal from (.5,64,.5) meets the covered stair's low tread.
    The ceiling starts at Y=66, leaving 2.0 blocks on the approach, 1.5
    over the low tread and 1.0 over the high tread.
    """
    solids = {(x, y, z): _STONE for x in range(-1, 4) for z in range(-2, 6)
              for y in range(62, 64 + (z >= 2))}
    solids[1, 64, 1] = solids[2, 64, 1] = _STAIR_SOUTH
    solids[1, 66, 1] = _STONE
    return Scenario("d169-diagonal-stairs-low-ceiling",
                    Scene(solids, ((-3, 5), (60, 72), (-3, 7))),
                    (.5, 64., .5), (2.5, 65., 3.5), yaw_degrees=-45., preload_map=False)


def consecutive_down_steps_release() -> Scenario:
    """Head south across 5/4/2 layers of snow, then bare stone.

    The edges at Z=2,4,6 leave room to release input before the next edge.
    Collision heights above the base are .5, .375, .125 and 0 blocks.
    """
    solids = {(x, y, z): _STONE for x in range(-1, 2) for z in range(-2, 10)
              for y in (62, 63)}
    for z in range(-2, 6):
        layers = 5 if z < 2 else 4 if z < 4 else 2
        solids.update({(x, 64, z): f"minecraft:snow[layers={layers}]" for x in range(-1, 2)})
    return Scenario("d169-consecutive-down-steps-release",
                    Scene(solids, ((-3, 3), (60, 70), (-3, 11))),
                    (.5, 64.5, .5), (.5, 64., 8.5), preload_map=False)


def second_floor_same_xz() -> Scenario:
    """Leave the roof overhang to the south and climb the east switchback."""
    solids = {(x, y, z): _STONE for x in range(-1, 6) for z in range(-2, 10)
              for y in (62, 63)}
    solids.update({(x, 67, z): _STONE for x in range(-1, 3) for z in range(-2, 3)})
    solids.update({(x, y, z): _STONE for x in range(3, 6) for z in range(-2, 8)
                   for y in range(64, 68 - max(0, z) // 2)})
    return Scenario("d169-second-floor-same-xz",
                    Scene(solids, ((-4, 8), (58, 76), (-5, 13))),
                    (.5, 64., .5), (.5, 68., .5), preload_map=False)


def ridge_over_start_goal() -> Scenario:
    """The capped corridor spans the ridge across its full walkable width."""
    solids = {(x, y, z): _STONE for x in range(-2, 3) for z in range(-2, 28)
              for y in range(57, (78 if abs(x) == 2 or z in (-2, 27)
                                  else 64 + min(6, max(0, min(z - 2, 26 - z) // 2))))}
    return Scenario("d169-ridge-over-start-goal",
                    Scene(solids, ((-4, 4), (57, 81), (-4, 29))),
                    (.5, 64., .5), (.5, 64., 25.5), preload_map=False)


def three_level_slope_b() -> Scenario:
    """T307 b, with the 1/2/1-block drops at Z=4,7,10."""
    solids = {}
    for z in range(-3, 20):
        feet = 64 if z < 4 else 63 if z < 7 else 61 if z < 10 else 60
        solids.update({(x, y, z): _STONE for x in range(-2, 3) for y in range(55, feet)})
    return Scenario("d169-three-level-slope-b", Scene(solids, ((-5, 5), (54, 71), (-6, 23))),
                    (.5, 64., .5), (.5, 60., 15.5), preload_map=False, max_ticks=240)


D169_EXPLORATION_SCENE_NAMES = (
    "d169-second-floor-same-xz",
    "d169-ridge-over-start-goal",
    "d169-three-level-slope-b",
)


def d169_exploration_scene(name: str):
    factories = {
        "d169-second-floor-same-xz": second_floor_same_xz,
        "d169-ridge-over-start-goal": ridge_over_start_goal,
        "d169-three-level-slope-b": three_level_slope_b,
    }
    if name not in factories:
        raise ValueError(f"unknown D169 exploration scene: {name}")
    case = factories[name]()
    return case.scene, case.start, case.goal, case.yaw_degrees
