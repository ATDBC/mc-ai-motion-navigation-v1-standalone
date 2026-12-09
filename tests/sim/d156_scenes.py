"""D156 placement and mining exploration scenes shared by simulation and Fabric."""
from __future__ import annotations

from tests.sim.backend import Scene
from tests.sim.runner import Scenario

_STONE = "minecraft:stone"
_MAGMA = "minecraft:magma_block"
_BEDROCK = "minecraft:bedrock"


def _add_enclosure(
    solids: dict[tuple[int, int, int], str],
    *,
    z_min: int,
    z_max: int,
    y_min: int,
    y_max: int,
    x_half: int = 1,
) -> None:
    """Seal side walls at +-(x_half + 1) and end walls at z_min / z_max."""
    wall_xs = (-x_half - 1, x_half + 1)
    for z in range(z_min, z_max + 1):
        for y in range(y_min, y_max + 1):
            for wx in wall_xs:
                solids[(wx, y, z)] = _STONE
    for x in range(-x_half - 1, x_half + 2):
        for y in range(y_min, y_max + 1):
            solids[(x, y, z_min)] = _STONE
            solids[(x, y, z_max)] = _STONE


def magma_trench_scene() -> Scenario:
    """P1a standing_fill: 1-wide magma trench inside a 2-block-high mine tunnel."""
    solids: dict[tuple[int, int, int], str] = {}
    _add_enclosure(solids, z_min=-1, z_max=13, y_min=61, y_max=67)
    for x in range(-1, 2):
        for z in range(0, 13):
            solids[(x, 61, z)] = _STONE
            if z == 6:
                solids[(x, 62, z)] = _MAGMA
            else:
                solids[(x, 62, z)] = _STONE
                solids[(x, 63, z)] = _STONE
            # 2-block ceiling (y=66) prevents jumping over the trench.
            solids[(x, 66, z)] = _STONE
    return Scenario(
        "d156-magma-trench",
        Scene(solids, ((-3, 3), (61, 69), (-2, 14))),
        (0.5, 64.0, 1.5),
        (0.5, 64.0, 11.5),
        yaw_degrees=0.0,
        preload_map=False,
    )


def sealed_two_step_scene() -> Scenario:
    """P1b standing_step_assist: two consecutive sealed +2 sheer ledges."""
    solids: dict[tuple[int, int, int], str] = {}
    _add_enclosure(solids, z_min=-1, z_max=17, y_min=62, y_max=74)
    for x in range(-1, 2):
        for z in range(0, 17):
            top_y = 63 if z <= 5 else 65 if z <= 11 else 67
            for y in range(62, top_y + 1):
                solids[(x, y, z)] = _STONE
    return Scenario(
        "d156-sealed-two-step",
        Scene(solids, ((-3, 3), (62, 75), (-2, 18))),
        (0.5, 64.0, 1.5),
        (0.5, 68.0, 14.5),
        yaw_degrees=0.0,
        preload_map=False,
    )


def mine_ravine_bridge_scene() -> Scenario:
    """P2 sneak_bridge: 3-block-wide deep ravine inside a 2-block-high mine shaft."""
    solids: dict[tuple[int, int, int], str] = {}
    _add_enclosure(solids, z_min=-1, z_max=15, y_min=55, y_max=68)
    for x in range(-1, 2):
        for z in range(0, 15):
            solids[(x, 55, z)] = _STONE
            solids[(x, 56, z)] = _STONE
            if z <= 5 or z >= 9:
                for y in range(57, 64):
                    solids[(x, y, z)] = _STONE
            # 2-block ceiling (y=66) prevents JumpGap / LongJump across the ravine.
            solids[(x, 66, z)] = _STONE
    return Scenario(
        "d156-mine-ravine-bridge",
        Scene(solids, ((-3, 3), (55, 69), (-2, 16))),
        (0.5, 64.0, 1.5),
        (0.5, 64.0, 12.5),
        yaw_degrees=0.0,
        preload_map=False,
    )


def sheer_cliff_4_scene() -> Scenario:
    """P3 jump_pillar (k=3): sealed 4-block sheer cliff requiring a 3-block pillar."""
    solids: dict[tuple[int, int, int], str] = {}
    _add_enclosure(solids, z_min=-1, z_max=14, y_min=62, y_max=74)
    for x in range(-1, 2):
        for z in range(0, 14):
            top_y = 63 if z <= 6 else 67
            for y in range(62, top_y + 1):
                solids[(x, y, z)] = _STONE
    return Scenario(
        "d156-sheer-cliff-4",
        Scene(solids, ((-3, 3), (62, 75), (-2, 15))),
        (0.5, 64.0, 1.5),
        (0.5, 68.0, 11.5),
        yaw_degrees=0.0,
        preload_map=False,
    )


def gauntlet_scene() -> Scenario:
    """Combined P1b (+2) + P2 (2-wide ravine under arch) + P3 (+3 cliff) = 5 blocks."""
    solids: dict[tuple[int, int, int], str] = {}
    _add_enclosure(solids, z_min=-1, z_max=23, y_min=56, y_max=76)
    for x in range(-1, 2):
        for z in range(0, 23):
            solids[(x, 56, z)] = _STONE
            solids[(x, 57, z)] = _STONE
            if z <= 5:
                for y in range(58, 64):
                    solids[(x, y, z)] = _STONE
            elif z <= 10:
                for y in range(58, 66):
                    solids[(x, y, z)] = _STONE
            elif z <= 12:
                # 2-wide deep ravine (y=58..67 air) with low cave arch at y=68.
                pass
            elif z <= 16:
                for y in range(58, 66):
                    solids[(x, y, z)] = _STONE
            else:
                for y in range(58, 69):
                    solids[(x, y, z)] = _STONE
            if 9 <= z <= 14:
                # 2-block ceiling above feet_y=66 prevents jumping across the ravine.
                solids[(x, 68, z)] = _STONE
    return Scenario(
        "d156-gauntlet",
        Scene(solids, ((-3, 3), (56, 77), (-2, 24))),
        (0.5, 64.0, 1.5),
        (0.5, 69.0, 20.5),
        yaw_degrees=0.0,
        preload_map=False,
    )


def tall_cliff_10_scene() -> Scenario:
    """Unbounded P3 jump_pillar: sealed 10-block sheer cliff (9 chained pillars + jump_up)."""
    solids: dict[tuple[int, int, int], str] = {}
    _add_enclosure(solids, z_min=-1, z_max=15, y_min=62, y_max=80)
    for x in range(-1, 2):
        for z in range(0, 15):
            top_y = 63 if z <= 6 else 73
            for y in range(62, top_y + 1):
                solids[(x, y, z)] = _STONE
    return Scenario(
        "d156-tall-cliff-10",
        Scene(solids, ((-3, 3), (62, 81), (-2, 16))),
        (0.5, 64.0, 1.5),
        (0.5, 74.0, 12.5),
        yaw_degrees=0.0,
        preload_map=False,
    )


def wide_chasm_12_scene() -> Scenario:
    """Unbounded P2 sneak_bridge: 12-block-wide deep ravine under a 2-block roof (>16-block total)."""
    solids: dict[tuple[int, int, int], str] = {}
    _add_enclosure(solids, z_min=-1, z_max=25, y_min=54, y_max=68)
    for x in range(-1, 2):
        for z in range(0, 25):
            solids[(x, 54, z)] = _STONE
            solids[(x, 55, z)] = _MAGMA if 6 <= z <= 17 else _STONE
            if z <= 5 or z >= 18:
                for y in range(56, 64):
                    solids[(x, y, z)] = _STONE
            # 2-block ceiling (y=66) prevents jumping and requires continuous sneak bridging.
            solids[(x, 66, z)] = _STONE
    return Scenario(
        "d156-wide-chasm-12",
        Scene(solids, ((-3, 3), (54, 69), (-2, 26))),
        (0.5, 64.0, 1.5),
        (0.5, 64.0, 21.5),
        yaw_degrees=0.0,
        preload_map=False,
    )


def overhang_cliff_scene() -> Scenario:
    """Overhang cliff: 7-block sheer wall with a 1-block overhang lip at y=68 forcing pillar->bridge->pillar."""
    solids: dict[tuple[int, int, int], str] = {}
    _add_enclosure(solids, z_min=-1, z_max=16, y_min=62, y_max=78)
    for x in range(-1, 2):
        for z in range(0, 16):
            top_y = 63 if z <= 7 else 70
            for y in range(62, top_y + 1):
                solids[(x, y, z)] = _STONE
        # 1-block-deep overhang lip sticking out at z=7, y=68.
        solids[(x, 68, 7)] = _STONE
    return Scenario(
        "d156-overhang-cliff",
        Scene(solids, ((-3, 3), (62, 79), (-2, 17))),
        (0.5, 64.0, 1.5),
        (0.5, 71.0, 13.5),
        yaw_degrees=0.0,
        preload_map=False,
    )


def cliff_descent_10_scene() -> Scenario:
    """High-to-low P4 sneak_descend: 10-block sheer canyon drop requiring 4 wall step-down blocks."""
    solids: dict[tuple[int, int, int], str] = {}
    _add_enclosure(solids, z_min=-1, z_max=19, y_min=62, y_max=80)
    for x in range(-1, 2):
        for z in range(0, 19):
            top_y = 73 if z <= 6 else 63
            for y in range(62, top_y + 1):
                solids[(x, y, z)] = _STONE
    return Scenario(
        "d156-cliff-descent-10",
        Scene(solids, ((-3, 3), (62, 81), (-2, 20))),
        (0.5, 74.0, 1.5),
        (0.5, 64.0, 15.5),
        yaw_degrees=0.0,
        preload_map=False,
    )


def open_cliff_descent_8_scene() -> Scenario:
    """Open 8-block plateau drop with NO side walls: bridge 1 out to expose cliff face then stair-step down."""
    solids: dict[tuple[int, int, int], str] = {}
    for x in range(-5, 6):
        for z in range(0, 15):
            solids[(x, 62, z)] = _STONE
            solids[(x, 63, z)] = _STONE
            if -4 <= x <= 4 and z <= 5:
                for y in range(64, 72):
                    solids[(x, y, z)] = _STONE
    return Scenario(
        "d156-open-cliff-descent-8",
        Scene(solids, ((-6, 6), (62, 78), (-1, 16))),
        (0.5, 72.0, 1.5),
        (0.5, 64.0, 11.5),
        yaw_degrees=0.0,
        preload_map=False,
    )


def irregular_cliff_descent_scene() -> Scenario:
    """Irregular 10-block natural cliff descent with jagged contour, hollow undercut, and rocky outcrops."""
    solids: dict[tuple[int, int, int], str] = {}
    # Wide valley floor (y=62..63) with no artificial side-wall corridor near start.
    for x in range(-6, 7):
        for z in range(0, 18):
            solids[(x, 62, z)] = _STONE
            solids[(x, 63, z)] = _STONE
    # Jagged mesa cliff contour at y=64..73 (standing top y=74).
    rim_z_by_x = {
        -5: 6, -4: 6, -3: 6,
        -2: 5, -1: 5, 0: 5,
        1: 6, 2: 6,
        3: 7, 4: 7, 5: 7,
    }
    for x, rim_z in rim_z_by_x.items():
        for z in range(0, rim_z + 1):
            for y in range(64, 74):
                solids[(x, y, z)] = _STONE
    # Hollow undercut / cave notch directly under the center rim (forces adapting away from hollow wall!).
    for x in (-1, 0):
        for y in range(68, 72):
            solids.pop((x, y, 5), None)
    # Irregular overhanging stone brow on the west bay.
    for y in (70, 71):
        solids[(-2, y, 6)] = _STONE
    # Natural mid-cliff protruding rock shelf on the east nose (y=68 top -> standing y=69).
    for x in (1, 2):
        for y in range(64, 69):
            solids[(x, y, 7)] = _STONE
    # Lower natural boulder near the valley foot (y=65 top -> standing y=66, safe 2-block drop to 64).
    for y in range(64, 66):
        solids[(3, y, 8)] = _STONE
    return Scenario(
        "d156-irregular-cliff-descent",
        Scene(solids, ((-7, 7), (62, 80), (-1, 19))),
        (0.5, 74.0, 1.5),
        (0.5, 64.0, 14.5),
        yaw_degrees=0.0,
        preload_map=False,
    )


def _mining_corridor(name: str, *, ravine: bool) -> Scenario:
    solids: dict[tuple[int, int, int], str] = {}
    for z in range(-1, 14):
        for x in (-1, 1):
            for y in range(55, 67):
                solids[x, y, z] = _BEDROCK
        solids[0, 66, z] = _BEDROCK
        if ravine and 6 <= z <= 8:
            solids[0, 56, z] = _MAGMA
        else:
            for y in range(55, 64):
                solids[0, y, z] = _STONE
    for z in (-1, 13):
        for y in (64, 65):
            solids[0, y, z] = _BEDROCK
    for y in (64, 65):
        solids[0, y, 5] = _STONE
    return Scenario(
        name, Scene(solids, ((-2, 2), (55, 68), (-2, 14))),
        (0.5, 64.0, 1.5), (0.5, 64.0, 11.5), yaw_degrees=0.0, preload_map=False,
    )


def thin_stone_wall_scene() -> Scenario:
    return _mining_corridor("d156-thin-stone-wall", ravine=False)


def dig_and_bridge_scene() -> Scenario:
    return _mining_corridor("d156-dig-and-bridge", ravine=True)


def headroom_ledge_scene() -> Scenario:
    solids = {}
    for z in range(-1, 10):
        for x in (-1, 1):
            for y in range(63, 69):
                solids[x, y, z] = _BEDROCK
        solids[0, 63, z] = _BEDROCK
        solids[0, 68, z] = _BEDROCK
        if z >= 5:
            solids[0, 64, z] = _BEDROCK
        if z in (-1, 9):
            for y in range(64, 68):
                solids[0, y, z] = _BEDROCK
    solids[0, 66, 4] = _STONE
    return Scenario(
        "d156-headroom-ledge", Scene(solids, ((-1, 1), (63, 68), (-1, 9))),
        (0.5, 64.0, 1.5), (0.5, 65.0, 7.5), yaw_degrees=0.0, preload_map=False,
    )


def overhang_shaft_scene() -> Scenario:
    solids = {(0, 63, 0): _BEDROCK, (0, 68, 0): _STONE}
    for x, z in ((-1, 0), (1, 0), (0, -1), (0, 1)):
        for y in range(63, 70):
            solids[x, y, z] = _BEDROCK
    return Scenario(
        "d156-overhang-shaft", Scene(solids, ((-2, 2), (63, 74), (-2, 2))),
        (0.5, 64.0, 0.5), (0.5, 70.0, 1.5), yaw_degrees=0.0, preload_map=False,
    )


def stair_descend_mine_scene() -> Scenario:
    """Three two-block stone treads under a descending bedrock ceiling."""
    solids = {}
    for z in range(-1, 12):
        feet_y = 67 - sum(z > tread_end for tread_end in (3, 5, 7))
        for x in (-1, 1):
            for y in range(63, 71):
                solids[x, y, z] = _BEDROCK
        for y in range(63, feet_y):
            solids[0, y, z] = _BEDROCK
        for y in range(feet_y + 2, 71):
            solids[0, y, z] = _BEDROCK
        if 2 <= z <= 7:
            solids[0, feet_y - 1, z] = _STONE
        if z in (-1, 11):
            for y in range(feet_y, feet_y + 2):
                solids[0, y, z] = _BEDROCK
    return Scenario(
        "d156-stair-descend-mine", Scene(solids, ((-1, 1), (63, 70), (-1, 11))),
        (0.5, 67.0, 1.5), (0.5, 64.0, 9.5), yaw_degrees=0.0, preload_map=False,
    )


def stair_descend_pit_trap_scene() -> Scenario:
    # The shortcut is a capped shaft. The side corridor descends to the same low platform.
    solids = {}
    floors = {(0, 0): 66, (0, 1): 66, (0, 3): 63, (0, 4): 63, (0, 5): 63}
    floors.update({(x, 1): 66 for x in range(1, 6)})
    floors.update({(5, z): max(63, 67 - z) for z in range(2, 6)})
    floors.update({(x, 5): 63 for x in range(1, 5)})
    for x in range(-1, 7):
        for z in range(-1, 7):
            if (x, z) == (0, 2):
                solids[x, 66, z] = _STONE
                solids[x, 57, z] = _MAGMA
                solids[x, 69, z] = _BEDROCK
                continue
            floor = floors.get((x, z))
            if floor is None:
                for y in range(57, 71):
                    solids[x, y, z] = _BEDROCK
                continue
            for y in range(57, floor + 1):
                solids[x, y, z] = _BEDROCK
            roof = 68 if (x, z) == (0, 3) else 69
            for y in range(roof, 71):
                solids[x, y, z] = _BEDROCK
    return Scenario(
        "d156-stair-descend-pit-trap", Scene(solids, ((-1, 6), (57, 70), (-1, 6))),
        (0.5, 67.0, 0.5), (0.5, 64.0, 4.5), yaw_degrees=0.0, preload_map=False,
    )


def thick_mountain_detour_scene() -> Scenario:
    solids: dict[tuple[int, int, int], str] = {}
    detour_x = 5
    far_wall_x = detour_x + 10
    for x in range(-2, far_wall_x + 1):
        for z in range(-1, 17):
            solids[x, 63, z] = _STONE
            solids[x, 66, z] = _BEDROCK
            if x in (-2, far_wall_x) or z in (-1, 16):
                for y in (64, 65):
                    solids[x, y, z] = _BEDROCK
            elif x < detour_x and 5 <= z <= 10:
                for y in (64, 65):
                    solids[x, y, z] = _BEDROCK if z == 5 and x != 0 else _STONE
    return Scenario(
        "d156-thick-mountain-detour", Scene(solids, ((-3, far_wall_x + 1), (62, 68), (-2, 17))),
        (0.5, 64.0, 1.5), (0.5, 64.0, 14.5), yaw_degrees=0.0, preload_map=False,
    )


D156_SCENE_NAMES: tuple[str, ...] = (
    "d156-magma-trench",
    "d156-sealed-two-step",
    "d156-mine-ravine-bridge",
    "d156-sheer-cliff-4",
    "d156-gauntlet",
    "d156-tall-cliff-10",
    "d156-wide-chasm-12",
    "d156-overhang-cliff",
    "d156-cliff-descent-10",
    "d156-open-cliff-descent-8",
    "d156-irregular-cliff-descent",
    "d156-thin-stone-wall",
    "d156-thick-mountain-detour",
    "d156-dig-and-bridge",
    "d156-headroom-ledge",
    "d156-overhang-shaft",
    "d156-stair-descend-mine",
    "d156-stair-descend-pit-trap",
)


def d156_scene(name: str):
    factories = {
        "d156-magma-trench": magma_trench_scene,
        "d156-sealed-two-step": sealed_two_step_scene,
        "d156-mine-ravine-bridge": mine_ravine_bridge_scene,
        "d156-sheer-cliff-4": sheer_cliff_4_scene,
        "d156-gauntlet": gauntlet_scene,
        "d156-tall-cliff-10": tall_cliff_10_scene,
        "d156-wide-chasm-12": wide_chasm_12_scene,
        "d156-overhang-cliff": overhang_cliff_scene,
        "d156-cliff-descent-10": cliff_descent_10_scene,
        "d156-open-cliff-descent-8": open_cliff_descent_8_scene,
        "d156-irregular-cliff-descent": irregular_cliff_descent_scene,
        "d156-thin-stone-wall": thin_stone_wall_scene,
        "d156-thick-mountain-detour": thick_mountain_detour_scene,
        "d156-dig-and-bridge": dig_and_bridge_scene,
        "d156-headroom-ledge": headroom_ledge_scene,
        "d156-overhang-shaft": overhang_shaft_scene,
        "d156-stair-descend-mine": stair_descend_mine_scene,
        "d156-stair-descend-pit-trap": stair_descend_pit_trap_scene,
    }
    if name not in factories:
        raise ValueError(f"unknown D156 scene: {name}")
    case = factories[name]()
    return case.scene, case.start, case.goal, case.yaw_degrees
