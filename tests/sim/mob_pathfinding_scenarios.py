"""Hand-sized TEST_ORACLE terrain for the independent zombie path fixture."""
from dataclasses import dataclass

from tests.sim.backend import Scene


@dataclass(frozen=True, slots=True)
class MobPathScenario:
    name: str
    scene: Scene
    start: tuple[float, float, float]
    target: tuple[float, float, float]


def _ground(extent=8):
    return {(x, 63, z): "minecraft:stone"
            for x in range(-extent, extent + 1)
            for z in range(-extent, extent + 1)}


def _scene(solids, extent=8):
    return Scene(solids, ((-extent, extent), (62, 73), (-extent, extent)))


def open_field(*, extent=18):
    return MobPathScenario("open_field", _scene(_ground(extent), extent),
                           (.5, 64., -6.5), (.5, 64., .5))


def house(*, door=False, extent=18):
    """Five by five interior, three-high walls and a solid roof."""
    solids = _ground(extent)
    solids.update({(x, y, z): "minecraft:stone"
                   for x in range(-3, 4) for z in range(-3, 4)
                   for y in range(64, 67) if abs(x) == 3 or abs(z) == 3})
    solids.update({(x, 67, z): "minecraft:stone"
                   for x in range(-3, 4) for z in range(-3, 4)})
    if door:
        del solids[(0, 64, -3)]
        del solids[(0, 65, -3)]
    return MobPathScenario("open_house" if door else "closed_house",
                           _scene(solids, extent), (.5, 64., -6.5), (.5, 64., .5))


def finite_wall(*, extent=18):
    solids = _ground(extent)
    solids.update({(0, y, z): "minecraft:stone"
                   for y in range(64, 67) for z in range(-3, 4)})
    return MobPathScenario("finite_wall", _scene(solids, extent),
                           (-2.5, 64., .5), (3.5, 64., .5))


def platform(*, stair=False):
    solids = _ground()
    solids.update({(x, y, z): "minecraft:stone"
                   for x in range(-1, 2) for z in range(-1, 2)
                   for y in (64, 65)})
    if stair:
        solids[(0, 64, -2)] = "minecraft:stone"
    return MobPathScenario("platform_stair" if stair else "platform",
                           _scene(solids), (.5, 64., -3.5), (.5, 66., .5))


def slab_step():
    solids = _ground()
    solids[(0, 64, 0)] = "minecraft:smooth_stone_slab"
    return MobPathScenario("slab_step", _scene(solids),
                           (.5, 64., -1.5), (.5, 64.5, .5))


def drop(*, height=3):
    solids = _ground()
    solids.update({(x, y, z): "minecraft:stone"
                   for x in range(-1, 2) for z in range(-1, 2)
                   for y in range(64, 64 + height)})
    return MobPathScenario(f"drop_{height}", _scene(solids),
                           (.5, 64. + height, .5), (.5, 64., 5.5))


def blocked_corner(*, both=False):
    solids = {(x, 63, z): "minecraft:stone" for x in range(2) for z in range(2)}
    solids.update({(1, y, 0): "minecraft:stone" for y in range(64, 67)})
    if both:
        solids.update({(0, y, 1): "minecraft:stone" for y in range(64, 67)})
    return MobPathScenario("blocked_corner", Scene(solids, ((0, 1), (62, 70), (0, 1))),
                           (.5, 64., .5), (1.5, 64., 1.5))
