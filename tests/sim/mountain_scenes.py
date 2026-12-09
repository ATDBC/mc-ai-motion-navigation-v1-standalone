"""Procedural natural-style mountain climbing scenes for unknown-map exploration.

Unlike regular staircases, each mountain uses multi-octave smooth heightfields,
steep 2-6 block cliff bands, broken talus shelves, dead-end rocky spurs, and
irregular winding ledges so reaching the summit requires continuous elevation
gain with frequent heading changes across all cardinal directions.
"""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import math

from tests.sim.backend import Scene

_STONE = "minecraft:stone"
_ANDESITE = "minecraft:andesite"
_COBBLE = "minecraft:cobblestone"
_DEEPSLATE = "minecraft:deepslate"
_DIRT = "minecraft:dirt"
_COARSE_DIRT = "minecraft:coarse_dirt"
_GRASS = "minecraft:grass_block"
_MOSS = "minecraft:moss_block"
_SNOW_BLOCK = "minecraft:snow_block"
_SHORT_GRASS = "minecraft:short_grass"
_POPPY = "minecraft:poppy"
_SPRUCE_LOG = "minecraft:spruce_log"
_SPRUCE_LEAVES = "minecraft:spruce_leaves[persistent=true]"


@dataclass(frozen=True)
class MountainMeta:
    id: str
    title_zh: str
    description: str
    elevation_gain: int


MOUNTAIN_META: tuple[MountainMeta, ...] = (
    MountainMeta(
        "mountain-winding-ascent",
        "乱石盘山坡（+16格）",
        "草坡山脚到碎石山顶，正面为 3-5 格峭壁与假支脊，需沿不规则岩台频繁变向盘山登顶。",
        16,
    ),
    MountainMeta(
        "mountain-cliff-switchback",
        "绝壁之字峰（+20格）",
        "多层 3-6 格陡崖与窄台沿环绕山峰，含死胡同假坡与临崖急弯，四方向交替跳上之字攀升。",
        20,
    ),
    MountainMeta(
        "mountain-snowy-ridge",
        "风雪乱坡山脊（+18格）",
        "草坡→碎岩→薄雪山顶的双峰山脊，含假山头、浅鞍部下坡与 1-4 层自然积雪微高差。",
        18,
    ),
)
MOUNTAIN_SCENE_NAMES = tuple(meta.id for meta in MOUNTAIN_META)
MOUNTAIN_META_BY_ID = {meta.id: meta for meta in MOUNTAIN_META}


def _hash2(ix: int, iz: int, seed: int) -> float:
    n = (ix * 374761393 + iz * 668265263 + seed * 1442695041) & 0xFFFFFFFF
    n = ((n ^ (n >> 13)) * 1274126177) & 0xFFFFFFFF
    return ((n ^ (n >> 16)) & 0xFFFFFF) / float(0x1000000)


def _value_noise(x: float, z: float, scale: float, seed: int) -> float:
    sx, sz = x / scale, z / scale
    ix, iz = math.floor(sx), math.floor(sz)
    fx, fz = sx - ix, sz - iz
    u = fx * fx * (3.0 - 2.0 * fx)
    v = fz * fz * (3.0 - 2.0 * fz)
    a = _hash2(ix, iz, seed)
    b = _hash2(ix + 1, iz, seed)
    c = _hash2(ix, iz + 1, seed)
    d = _hash2(ix + 1, iz + 1, seed)
    return (a * (1.0 - u) + b * u) * (1.0 - v) + (c * (1.0 - u) + d * u) * v


def _fbm(x: float, z: float, seed: int) -> float:
    return (
        0.55 * _value_noise(x, z, 9.5, seed)
        + 0.30 * _value_noise(x, z, 4.7, seed + 17)
        + 0.15 * _value_noise(x, z, 2.3, seed + 53)
    )


def _dist_segment(px: float, pz: float, ax: float, az: float, bx: float, bz: float) -> tuple[float, float]:
    dx, dz = bx - ax, bz - az
    denom = dx * dx + dz * dz
    if denom <= 1e-9:
        return math.hypot(px - ax, pz - az), 0.0
    t = max(0.0, min(1.0, ((px - ax) * dx + (pz - az) * dz) / denom))
    return math.hypot(px - (ax + t * dx), pz - (az + t * dz)), t


def _polyline_profile(px: float, pz: float, nodes: tuple[tuple[float, float, float], ...]) -> tuple[float, float]:
    best_d = 1e9
    best_h = nodes[0][2]
    for (ax, az, ah), (bx, bz, bh) in zip(nodes, nodes[1:]):
        d, t = _dist_segment(px, pz, ax, az, bx, bz)
        if d < best_d:
            best_d = d
            best_h = ah + (bh - ah) * t
    return best_d, best_h


def _carve_natural_pass(
    heights: dict[tuple[int, int], int],
    waypoints: tuple[tuple[int, int, int], ...],
    *,
    width: float,
    seed: int,
    base_y: int = 64,
) -> set[tuple[int, int]]:
    """Blend an irregular rocky gully/ledge into a steep heightfield.

    Uses organic per-column width jitter and noisy edge blending so the result
    reads as eroded talus/ledges rather than a man-made staircase, while
    guaranteeing every adjacent step along the winding route stays <= 1 block.
    """
    protected: set[tuple[int, int]] = set()
    # First blend a noisy corridor around the polyline into the heightfield.
    f_nodes = tuple((float(x), float(z), float(y)) for x, z, y in waypoints)
    for (x, z), current in list(heights.items()):
        dist, target = _polyline_profile(float(x), float(z), f_nodes)
        local_w = width + (_value_noise(x, z, 3.1, seed + 91) - 0.5) * 1.1
        if dist <= local_w + 1.8:
            bump = (_value_noise(x, z, 2.4, seed + 131) - 0.5) * 1.35
            desired = max(base_y, round(target + bump))
            if dist <= local_w:
                heights[x, z] = desired
            else:
                alpha = max(0.0, min(1.0, 1.0 - (dist - local_w) / 1.8))
                heights[x, z] = max(base_y, round(current * (1.0 - alpha) + desired * alpha))

    # Walk an irregular 4-connected spine between consecutive waypoints,
    # clamping only step jumps > 1 so the trail stays genuinely scrambly.
    spine: list[tuple[int, int, int]] = []
    for (x0, z0, y0), (x1, z1, y1) in zip(waypoints, waypoints[1:]):
        cx, cz = x0, z0
        steps_total = abs(x1 - x0) + abs(z1 - z0)
        taken = 0
        while (cx, cz) != (x1, z1):
            frac = 0.0 if steps_total == 0 else taken / steps_total
            spine.append((cx, cz, round(y0 + (y1 - y0) * frac)))
            dx = x1 - cx
            dz = z1 - cz
            # Irregularly interleave X and Z moves using deterministic noise.
            if dx != 0 and dz != 0:
                pick_x = _hash2(cx + taken, cz, seed + 211) < (abs(dx) / (abs(dx) + abs(dz)))
                if pick_x:
                    cx += 1 if dx > 0 else -1
                else:
                    cz += 1 if dz > 0 else -1
            elif dx != 0:
                cx += 1 if dx > 0 else -1
            else:
                cz += 1 if dz > 0 else -1
            taken += 1
        spine.append((x1, z1, y1))

    prev_y = spine[0][2]
    for idx, (x, z, target_y) in enumerate(spine):
        if idx == 0:
            y = target_y
        else:
            cur = heights.get((x, z), target_y)
            # Stay near terrain noise, but pull toward target_y and cap delta to 1.
            nudged = round(0.65 * target_y + 0.35 * cur)
            y = max(prev_y - 1, min(prev_y + 1, nudged))
            # Ensure we still reach the final waypoint height in remaining steps.
            rem = len(spine) - 1 - idx
            final_y = spine[-1][2]
            if y < final_y - rem:
                y = min(prev_y + 1, final_y - rem)
            elif y > final_y + rem:
                y = max(prev_y - 1, final_y + rem)
        heights[x, z] = max(base_y, y)
        protected.add((x, z))
        # Widen selectively on one noisy side for natural 1-2 block ledges.
        if _hash2(x, z, seed + 307) > 0.42:
            sx = 1 if _hash2(x, z, seed + 311) > 0.5 else -1
            nx, nz = x + sx, z
            if (nx, nz) in heights and (nx, nz) not in protected:
                if abs(heights[nx, nz] - y) <= 2:
                    heights[nx, nz] = y
        prev_y = y
    return protected


def _add_spruce_tree(
    solids: dict[tuple[int, int, int], str],
    x: int,
    ground_y: int,
    z: int,
    trunk_h: int = 4,
) -> None:
    """Place a small decorative alpine spruce well off the climbing path."""
    for dy in range(trunk_h):
        solids[(x, ground_y + dy, z)] = _SPRUCE_LOG
    top = ground_y + trunk_h
    solids[(x, top, z)] = _SPRUCE_LEAVES
    for dx in (-1, 0, 1):
        for dz in (-1, 0, 1):
            if abs(dx) + abs(dz) <= 1:
                solids.setdefault((x + dx, top - 1, z + dz), _SPRUCE_LEAVES)
            if dx != 0 or dz != 0:
                solids.setdefault((x + dx, top - 2, z + dz), _SPRUCE_LEAVES)


def _materialize_mountain(
    heights: dict[tuple[int, int], int],
    *,
    x_range: tuple[int, int],
    z_range: tuple[int, int],
    base_y: int,
    seed: int,
    protected: set[tuple[int, int]],
    snow_line: int | None = None,
    tree_spots: tuple[tuple[int, int], ...] = (),
    overhangs: tuple[tuple[int, int, int, str], ...] = (),
    clear_pads: tuple[tuple[int, int], ...] = (),
) -> tuple[dict[tuple[int, int, int], str], tuple[tuple[int, int], tuple[int, int], tuple[int, int]]]:
    """Turn a column heightmap (top walkable feet Y) into solid Minecraft blocks."""
    solids: dict[tuple[int, int, int], str] = {}
    max_y = max(heights.values())
    floor_y = base_y - 1  # Flush with build_fixture_from_scene's 3-layer padded floor.

    def steepness(cx: int, cz: int) -> int:
        h = heights[cx, cz]
        return max(
            abs(heights.get((cx + dx, cz + dz), h) - h)
            for dx, dz in ((1, 0), (-1, 0), (0, 1), (0, -1))
        )

    for x in range(x_range[0], x_range[1] + 1):
        for z in range(z_range[0], z_range[1] + 1):
            feet_y = heights[x, z]
            top_block_y = feet_y - 1
            steep = steepness(x, z)
            n = _hash2(x, z, seed + 501)
            # Fill interior solid rock cleanly so Fabric /fill commands stay compact.
            for y in range(floor_y, top_block_y):
                if y >= top_block_y - 1 and steep <= 1 and (snow_line is None or feet_y < snow_line):
                    solids[(x, y, z)] = _DIRT
                elif y <= base_y - 1:
                    solids[(x, y, z)] = _STONE
                else:
                    # Exposed cliff faces get subtle natural stone/andesite/cobble variety.
                    exposed = any(heights.get((x + dx, z + dz), base_y) - 1 < y
                                  for dx, dz in ((1, 0), (-1, 0), (0, 1), (0, -1)))
                    if exposed:
                        rn = _hash2(x + y * 3, z - y * 5, seed + 607)
                        if rn < 0.16:
                            solids[(x, y, z)] = _ANDESITE
                        elif rn < 0.28:
                            solids[(x, y, z)] = _COBBLE
                        elif rn < 0.34 and y >= base_y + 6:
                            solids[(x, y, z)] = _DEEPSLATE
                        else:
                            solids[(x, y, z)] = _STONE
                    else:
                        solids[(x, y, z)] = _STONE

            # Choose natural surface block based on altitude & slope.
            if snow_line is not None and feet_y >= snow_line + 1 and steep <= 2:
                surface = _SNOW_BLOCK if n > 0.25 else _STONE
            elif snow_line is not None and feet_y >= snow_line - 1 and steep <= 1 and n > 0.45:
                surface = _SNOW_BLOCK
            elif steep >= 2 or feet_y >= base_y + 11:
                if n < 0.22:
                    surface = _ANDESITE
                elif n < 0.38:
                    surface = _COBBLE
                elif n < 0.46 and steep <= 2 and feet_y < base_y + 14:
                    surface = _COARSE_DIRT
                else:
                    surface = _STONE
            else:
                if n < 0.12 and feet_y >= base_y + 5:
                    surface = _MOSS
                elif n < 0.20 and feet_y >= base_y + 4:
                    surface = _COARSE_DIRT
                else:
                    surface = _GRASS
            solids[(x, top_block_y, z)] = surface

            # Natural thin snow drifts on the upper mountain:
            # - 1-layer snow (zero collision height) can sit anywhere including climb steps;
            # - 2-4 layer drifts sit only on flat/gentle ledges (steep == 0) so +1 JumpUp
            #   landings never exceed 1.0 block height.
            if (snow_line is not None and feet_y >= snow_line
                    and (x, z) not in clear_pads and steep <= 2):
                sn = _value_noise(x, z, 3.6, seed + 709)
                if feet_y >= snow_line + 2 or sn > 0.44:
                    if steep == 0 and (x, z) not in protected:
                        layers = 1 + min(3, int(sn * 4.2))
                    elif steep == 0:
                        layers = 1 + min(2, int(sn * 3.0))
                    else:
                        layers = 1
                    solids[(x, feet_y, z)] = f"minecraft:snow[layers={layers}]"
            elif (surface in (_GRASS, _MOSS) and (x, z) not in clear_pads
                  and (x, z) not in protected and steep <= 1):
                fn = _hash2(x, z, seed + 811)
                if fn < 0.11:
                    solids[(x, feet_y, z)] = _SHORT_GRASS
                elif fn < 0.135:
                    solids[(x, feet_y, z)] = _POPPY

    for ox, oy, oz, mat in overhangs:
        solids[(ox, oy, oz)] = mat

    for tx, tz in tree_spots:
        if (tx, tz) in heights:
            # Make sure trunk sits on dirt/grass and clear grass plant if present.
            gy = heights[tx, tz]
            solids.pop((tx, gy, tz), None)
            solids[(tx, gy - 1, tz)] = _DIRT
            _add_spruce_tree(solids, tx, gy, tz, trunk_h=4)

    max_solid_y = max(y for _, y, _ in solids)
    volume = (x_range, (floor_y, max(max_y + 4, max_solid_y + 3)), z_range)
    return solids, volume


def _terrace_cliffs(raw: float, strata: tuple[tuple[float, float], ...]) -> float:
    """Turn a smooth hill into natural stepped rock strata separated by 2-4 block cliffs."""
    val = raw
    for threshold, lift in strata:
        if raw > threshold:
            val += lift
    return val


def mountain_winding_ascent() -> tuple[Scene, tuple[float, float, float], tuple[float, float, float], float]:
    """Natural asymmetric rocky mountain (+16 blocks) with cliff bands and winding talus ledges."""
    seed = 33701
    base_y = 64
    x0, x1, z0, z1 = 0, 31, 0, 31
    heights: dict[tuple[int, int], int] = {}
    for x in range(x0, x1 + 1):
        for z in range(z0, z1 + 1):
            d_main = math.hypot((x - 21.0) / 13.5, (z - 21.0) / 13.5)
            d_west = math.hypot((x - 10.0) / 8.5, (z - 19.5) / 9.0)
            h_main = 11.2 * max(0.0, 1.0 - d_main * d_main) ** 1.05
            h_west = 7.0 * max(0.0, 1.0 - d_west * d_west) ** 1.15
            h = max(h_main, h_west)
            n = (_fbm(x, z, seed) - 0.5) * 3.4
            raw = h + (n if h > 1.0 else n * 0.2)
            # Three natural eroded rock cliff strata (2.2-2.6 block jumps) prevent straight-line ascent.
            terraced = _terrace_cliffs(raw, ((2.8, 2.3), (6.2, 2.4), (9.4, 2.3)))
            heights[x, z] = max(base_y, min(base_y + 16, base_y + round(terraced)))

    # Irregular winding natural route with frequent 90-deg turns across all 4 cardinal directions.
    waypoints = (
        (3, 3, 64),
        (9, 4, 65),
        (15, 5, 66),
        (22, 7, 67),
        (26, 10, 69),
        (27, 15, 71),
        (24, 15, 72),
        (22, 12, 73),
        (17, 13, 74),
        (13, 17, 74),
        (12, 22, 76),
        (16, 26, 78),
        (21, 27, 79),
        (23, 24, 79),
        (21, 21, 80),
    )
    protected = _carve_natural_pass(heights, waypoints, width=1.1, seed=seed, base_y=base_y)

    # Deceptive rocky spur climbing SW from (6,7) up to y=70 then hitting a sheer 4-block cliff wall.
    spur = ((6, 6, 64), (8, 10, 66), (11, 12, 68), (14, 12, 70))
    _carve_natural_pass(heights, spur, width=0.85, seed=seed + 19, base_y=base_y)

    # Flatten start meadow and summit plateau cleanly (3x3), then stamp winding spine cleanly.
    clear_pads: set[tuple[int, int]] = set()
    for px, pz, py in ((3, 3, 64), (21, 21, 80)):
        for dx in (-1, 0, 1):
            for dz in (-1, 0, 1):
                heights[px + dx, pz + dz] = py
                clear_pads.add((px + dx, pz + dz))
    protected = _carve_natural_pass(heights, waypoints, width=1.0, seed=seed, base_y=base_y)
    # Prevent accidental shortcut straight from the false spur (14,12,70) onto the y=74 mid-ledge.
    for x in range(13, 18):
        for z in range(13, 16):
            if (x, z) not in protected and heights[x, z] in (71, 72):
                heights[x, z] = 74
    heights[3, 3] = 64
    heights[21, 21] = 80

    tree_spots = ((5, 22), (28, 5), (7, 28))
    solids, volume = _materialize_mountain(
        heights, x_range=(x0, x1), z_range=(z0, z1), base_y=base_y, seed=seed,
        protected=protected, tree_spots=tree_spots, clear_pads=tuple(clear_pads),
    )
    return Scene(solids, volume), (3.5, 64.0, 3.5), (21.5, 80.0, 21.5), -45.0


def mountain_cliff_switchback() -> tuple[Scene, tuple[float, float, float], tuple[float, float, float], float]:
    """Steep craggy peak (+20 blocks) with 3-6 block cliffs and exposed 4-direction switchback ledges."""
    seed = 33702
    base_y = 64
    x0, x1, z0, z1 = 0, 33, 0, 33
    heights: dict[tuple[int, int], int] = {}
    for x in range(x0, x1 + 1):
        for z in range(z0, z1 + 1):
            d = math.hypot((x - 18.0) / 14.0, (z - 18.0) / 14.0)
            core = 13.5 * max(0.0, 1.0 - d * d) ** 0.90
            crag = (_fbm(x, z, seed) - 0.45) * 3.8
            raw = core + (crag if core > 1.2 else crag * 0.2)
            # Four dramatic vertical cliff strata around the crag.
            terraced = _terrace_cliffs(raw, ((2.5, 2.4), (5.6, 2.5), (8.6, 2.5), (11.2, 2.5)))
            heights[x, z] = max(base_y, min(base_y + 20, base_y + round(terraced)))

    # True 360+ degree switchback scrambling around cliff ledges in all 4 cardinal directions.
    waypoints = (
        (4, 4, 64),
        (9, 6, 65),
        (16, 6, 67),
        (23, 8, 69),
        (27, 12, 71),
        (27, 19, 73),
        (25, 25, 75),
        (20, 27, 76),
        (14, 27, 78),
        (10, 23, 79),
        (10, 17, 80),
        (13, 13, 81),
        (17, 13, 82),
        (21, 15, 83),
        (20, 18, 83),
        (18, 18, 84),
    )
    protected = _carve_natural_pass(heights, waypoints, width=1.0, seed=seed, base_y=base_y)

    # Keep deceptive false ramp on the SW face that dead-ends at a sheer 4-block wall.
    _carve_natural_pass(heights, ((6, 9, 65), (8, 13, 68), (10, 14, 71)), width=0.85, seed=seed + 31, base_y=base_y)

    clear_pads: set[tuple[int, int]] = set()
    for px, pz, py in ((4, 4, 64), (18, 18, 84)):
        for dx in (-1, 0, 1):
            for dz in (-1, 0, 1):
                heights[px + dx, pz + dz] = py
                clear_pads.add((px + dx, pz + dz))
    protected = _carve_natural_pass(heights, waypoints, width=0.95, seed=seed, base_y=base_y)
    # Reinforce sheer crag core so inner cliff walls stay >= 3 blocks high away from ledges.
    for x in range(13, 24):
        for z in range(14, 24):
            if (x, z) not in protected and (x, z) not in clear_pads:
                dc = math.hypot(x - 18.0, z - 18.0)
                if 2.2 <= dc <= 4.8 and heights[x, z] < 83:
                    heights[x, z] = 84
    heights[4, 4] = 64
    heights[18, 18] = 84

    overhangs = (
        (16, 77, 10, _STONE), (17, 77, 10, _ANDESITE), (17, 78, 10, _STONE),
        (24, 80, 19, _STONE), (24, 81, 19, _COBBLE),
    )
    tree_spots = ((4, 28), (29, 5), (29, 29))
    solids, volume = _materialize_mountain(
        heights, x_range=(x0, x1), z_range=(z0, z1), base_y=base_y, seed=seed,
        protected=protected, tree_spots=tree_spots, overhangs=overhangs, clear_pads=tuple(clear_pads),
    )
    return Scene(solids, volume), (4.5, 64.0, 4.5), (18.5, 84.0, 18.5), -45.0


def mountain_snowy_ridge() -> tuple[Scene, tuple[float, float, float], tuple[float, float, float], float]:
    """Twin-peak alpine ridge (+18 blocks) with false spur, mid-ridge saddle, and 1-4 layer snow drifts."""
    seed = 33703
    base_y = 64
    x0, x1, z0, z1 = 0, 35, 0, 29
    heights: dict[tuple[int, int], int] = {}
    for x in range(x0, x1 + 1):
        for z in range(z0, z1 + 1):
            d_west = math.hypot((x - 13.5) / 10.0, (z - 14.0) / 10.0)
            d_east = math.hypot((x - 28.5) / 12.0, (z - 15.0) / 11.5)
            d_north = math.hypot((x - 16.5) / 6.0, (z - 5.5) / 5.5)
            h_west = 8.5 * max(0.0, 1.0 - d_west * d_west) ** 1.05
            h_east = 12.2 * max(0.0, 1.0 - d_east * d_east) ** 1.0
            h_north = 10.0 * max(0.0, 1.0 - d_north * d_north) ** 1.05
            h = max(h_west, h_east, h_north)
            n = (_fbm(x, z, seed) - 0.5) * 3.2
            raw = h + (n if h > 1.0 else n * 0.2)
            terraced = _terrace_cliffs(raw, ((2.8, 2.3), (6.0, 2.5), (9.2, 2.6)))
            heights[x, z] = max(base_y, min(base_y + 18, base_y + round(terraced)))

    # Winding route: Valley -> S foothills -> W shoulder -> rocky saddle dip -> S-E snow ledges -> N-E switchback -> W onto Summit.
    waypoints = (
        (3, 14, 64),
        (7, 19, 66),
        (11, 22, 68),
        (15, 20, 70),
        (13, 16, 72),
        (15, 12, 74),
        (19, 12, 73),  # shallow rocky saddle dip
        (21, 16, 72),
        (22, 22, 74),
        (26, 24, 76),
        (31, 22, 78),
        (32, 16, 80),
        (31, 11, 81),
        (28, 12, 81),
        (28, 15, 82),
    )
    protected = _carve_natural_pass(heights, waypoints, width=1.1, seed=seed, base_y=base_y)

    # False north ridge climb to y=75 ending at a sheer cliff.
    _carve_natural_pass(heights, ((6, 11, 65), (10, 8, 68), (14, 6, 72), (17, 6, 75)),
                        width=0.9, seed=seed + 41, base_y=base_y)

    clear_pads: set[tuple[int, int]] = set()
    for px, pz, py in ((3, 14, 64), (28, 15, 82)):
        for dx in (-1, 0, 1):
            for dz in (-1, 0, 1):
                heights[px + dx, pz + dz] = py
                clear_pads.add((px + dx, pz + dz))
    protected = _carve_natural_pass(heights, waypoints, width=1.05, seed=seed, base_y=base_y)
    heights[3, 14] = 64
    heights[28, 15] = 82

    tree_spots = ((5, 4), (7, 25), (24, 4))
    solids, volume = _materialize_mountain(
        heights, x_range=(x0, x1), z_range=(z0, z1), base_y=base_y, seed=seed,
        protected=protected, snow_line=75, tree_spots=tree_spots, clear_pads=tuple(clear_pads),
    )
    return Scene(solids, volume), (3.5, 64.0, 14.5), (28.5, 82.0, 15.5), -90.0


def mountain_scene(name: str):
    factories = {
        "mountain-winding-ascent": mountain_winding_ascent,
        "mountain-cliff-switchback": mountain_cliff_switchback,
        "mountain-snowy-ridge": mountain_snowy_ridge,
    }
    if name not in factories:
        raise ValueError(f"unknown mountain scene: {name}")
    return factories[name]()


def reference_walk_climb_path(
    scene: Scene,
    start: tuple[float, float, float],
    goal: tuple[float, float, float],
) -> dict:
    """Compute a simple 4-cardinal reference path (walk, +1 jump_up, -1..-3 drop) for map inspection."""
    solids = scene.solids
    geom_cache: dict[str, tuple[str, float]] = {}

    def block_top(x: int, y: int, z: int) -> tuple[str, float] | None:
        mat = solids.get((x, y, z))
        if mat is None:
            return None
        cached = geom_cache.get(mat)
        if cached is None:
            g = scene.geometry(mat)
            top = 1.0 if g.collision_kind == "full_cube" else max((b.max_y for b in g.boxes), default=0.0)
            cached = (g.collision_kind, top)
            geom_cache[mat] = cached
        return cached

    def standable_y(x: int, z: int) -> list[float]:
        (x0, x1), (y0, y1), (z0, z1) = scene.volume
        if not (x0 <= x <= x1 and z0 <= z <= z1):
            return []
        found = []
        for y in range(y0, y1 + 1):
            info = block_top(x, y, z)
            if info is None or info[0] == "empty" or info[1] <= 0.0:
                continue
            feet = y + info[1]
            # Check ~1.8 blocks headroom above feet.
            clear = True
            for cy in range(math.floor(feet), math.ceil(feet + 1.8 - 1e-6)):
                if cy == y:
                    continue
                above = block_top(x, cy, z)
                if above is not None and above[0] != "empty" and cy + above[1] > feet + 1e-6:
                    clear = False
                    break
            if clear:
                found.append(round(feet, 4))
        return found

    columns: dict[tuple[int, int], list[float]] = {}

    def col_ys(x: int, z: int) -> list[float]:
        key = (x, z)
        res = columns.get(key)
        if res is None:
            res = columns[key] = standable_y(x, z)
        return res

    sx, sy, sz = math.floor(start[0]), round(start[1], 4), math.floor(start[2])
    gx, gy, gz = math.floor(goal[0]), round(goal[1], 4), math.floor(goal[2])
    s_ys = col_ys(sx, sz)
    g_ys = col_ys(gx, gz)
    if not s_ys or not g_ys:
        return {"reachable": False, "points": [], "steps": 0, "jump_ups": 0, "turns": 0, "jump_dirs": {}}
    start_node = (sx, min(s_ys, key=lambda v: abs(v - sy)), sz)
    goal_node = (gx, min(g_ys, key=lambda v: abs(v - gy)), gz)

    q = deque([start_node])
    parent: dict[tuple[int, float, int], tuple[int, float, int] | None] = {start_node: None}
    while q:
        x, y, z = q.popleft()
        if (x, y, z) == goal_node:
            break
        for dx, dz in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            nx, nz = x + dx, z + dz
            for ny in col_ys(nx, nz):
                dy = ny - y
                if dy > 1.05 or dy < -3.05:
                    continue
                if dy > 0.6:
                    # Need headroom above source cell for jumping up 1 block.
                    head = block_top(x, math.floor(y) + 2, z)
                    if head is not None and head[0] != "empty":
                        continue
                nxt = (nx, ny, nz)
                if nxt not in parent:
                    parent[nxt] = (x, y, z)
                    q.append(nxt)

    if goal_node not in parent:
        return {"reachable": False, "points": [], "steps": 0, "jump_ups": 0, "turns": 0, "jump_dirs": {}}

    nodes = []
    cur: tuple[int, float, int] | None = goal_node
    while cur is not None:
        nodes.append(cur)
        cur = parent[cur]
    nodes.reverse()

    jump_dirs = {"E(+X)": 0, "W(-X)": 0, "S(+Z)": 0, "N(-Z)": 0}
    turns = 0
    prev_dir = None
    max_straight_jump = 0
    cur_jump_dir = None
    cur_jump_run = 0
    for a, b in zip(nodes, nodes[1:]):
        d = (b[0] - a[0], b[2] - a[2])
        if prev_dir is not None and d != prev_dir:
            turns += 1
        prev_dir = d
        if b[1] - a[1] > 0.6:
            name = {(1, 0): "E(+X)", (-1, 0): "W(-X)", (0, 1): "S(+Z)", (0, -1): "N(-Z)"}[d]
            jump_dirs[name] += 1
            if d == cur_jump_dir:
                cur_jump_run += 1
            else:
                cur_jump_dir = d
                cur_jump_run = 1
            max_straight_jump = max(max_straight_jump, cur_jump_run)
        else:
            cur_jump_dir = None
            cur_jump_run = 0

    return {
        "reachable": True,
        "points": [[x + 0.5, round(y, 4), z + 0.5] for x, y, z in nodes],
        "steps": len(nodes) - 1,
        "jump_ups": sum(jump_dirs.values()),
        "turns": turns,
        "max_straight_jump": max_straight_jump,
        "jump_dirs": jump_dirs,
    }
