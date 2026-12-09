"""Authoring-time 3D/2D map catalog for inspecting exploration terrains before Fabric runs."""
from __future__ import annotations

import math
from pathlib import Path
import sys
import threading

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from scripts.exploration_fabric_cli import LEGACY_EXTRA_MAZES, SCENE_NAMES
from scripts.exploration_fabric_runtime import legacy_maze_scene, simulation_scene
from tests.sim.d156_scenes import D156_SCENE_NAMES, d156_scene
from tests.sim.d169_scenes import D169_EXPLORATION_SCENE_NAMES, d169_exploration_scene
from tests.sim.drop_scenes import DROP_SCENE_NAMES
from tests.sim.material_scenes import (
    MATERIAL_SCENE_NAMES,
    T326_SCENE_NAMES,
    T327_SCENE_NAMES,
    hidden_material_scene,
)
from tests.sim.mountain_scenes import (
    MOUNTAIN_META,
    MOUNTAIN_META_BY_ID,
    MOUNTAIN_SCENE_NAMES,
    mountain_scene,
    reference_walk_climb_path,
)

_D156_GROUP = "地形改造 (D156)"
_D156_TITLES = {
    "d156-magma-trench": ("矮顶岩浆沟（P1a 填坑）", "2 格矮顶矿道中横亘 1 格宽岩浆块沟槽，无法跳跃且不能踩岩浆，需原地填块（1 块）通过。"),
    "d156-sealed-two-step": ("封闭双阶（P1b 垫脚 +2×2）", "两级封闭的 +2 格垂直台阶，无绕行路，需两次站立垫脚（2 块）登顶。"),
    "d156-mine-ravine-bridge": ("矮顶深峡（P2 潜行连搭 ×3）", "2 格矮顶矿道横跨 3 格宽、8 格深裂谷，无法跳跃，需连续潜行搭桥（3 块）通过。"),
    "d156-sheer-cliff-4": ("4 格绝壁（P3 跳搭 ×3）", "无绕行路的 4 格垂直绝壁，需连续原地跳搭 3 块并跳上顶台。"),
    "d156-gauntlet": ("D156 综合障碍（P1b+P2+P3）", "依次串联 +2 绝壁垫脚（1 块）、矮拱深峡搭桥（2 块）与 +3 绝壁跳搭（2 块），共需 5 块。"),
    "d156-tall-cliff-10": ("10 格高崖（无上限连跳搭 ×9）", "无绕行路的 10 格垂直高崖，需连续原地跳搭 9 块并跳上顶台，验证无上限攀爬与连续链式执行。"),
    "d156-wide-chasm-12": ("12 格宽深谷（超视距连搭桥 ×12）", "2 格矮顶矿道横跨 12 格宽深谷（对岸初始在 16 格视野外），需连续潜行搭桥 12 块通过。"),
    "d156-overhang-cliff": ("倒挂屋檐绝壁（跳搭+回搭绕檐）", "7 格垂直绝壁中部伸出 1 格倒挂石檐，需先贴壁跳搭、再反向潜行搭桥绕过石檐、再继续跳搭登顶。"),
    "d156-cliff-descent-10": ("10 格绝壁下撤（贴壁阶梯下搭 ×4）", "从 10 格高崖顶往崖底行进，直接跳下会摔伤，需沿崖壁每降 2 格潜行贴壁放 1 块落脚平台，零伤安全落地。"),
    "d156-open-cliff-descent-8": ("8 格开阔高崖下撤（无侧墙斜阶下搭）", "无左右侧墙的 8 格高台断崖，通过崖唇探头确认主崖壁并沿主崖壁斜阶下搭零伤到达崖底。"),
    "d156-irregular-cliff-descent": ("10 格不规则断崖下撤（内凹掏空+凸岩）", "折线不规则 10 格自然断崖，中部崖唇下方掏空内凹、西侧有悬石眉、东侧半山腰带凸出岩台与崖脚巨石，需结合探头避空、贴壁下搭与天然落脚点零伤下撤。"),
    "d156-thin-stone-wall": ("薄石墙（M1 横挖）", "封闭的基岩矿道被一格厚的石墙挡住，挖开上下两块石头即可穿过。"),
    "d156-thick-mountain-detour": ("厚岩体与侧路（M1 绕行取舍）", "直线方向是六格厚的岩体，右侧留有通道，用于比较开凿隧道与绕行的代价。"),
    "d156-dig-and-bridge": ("石墙接深沟（M1 挖搭）", "基岩矿道内先挖开薄石墙，再搭桥跨过三格宽的深沟，沟底铺有岩浆块。"),
    "d156-headroom-ledge": ("低檐台阶（M2 削顶跳上）", "一格高的基岩台阶前有石质低檐，挖掉碍事的石块后可跳上台阶。"),
    "d156-overhang-shaft": ("悬石竖井（M2 削顶跳搭）", "基岩竖井上方有悬空石块，需清掉头顶障碍并继续跳搭至井口。"),
    "d156-stair-descend-mine": ("封闭石阶（M3 向下挖）", "挖开封闭石道内的三段石踏步，从 y=67 逐阶走到 y=64。"),
    "d156-stair-descend-pit-trap": ("踏步下的岩浆深坑（M3 揭坑绕行）", "从高台挖开踏步后发现岩浆深坑，留在原工作面并沿侧道下到低台。"),
}

_D169_TITLES = {
    "d169-ridge-over-start-goal": ("跨高度山脊（+6格）", "起点与终点同高但中间为 +6 格窄脊，用于验证连续上坡与跨高度探索。"),
    "d169-second-floor-same-xz": ("同列二楼折返（+4格）", "终点位于起点正上方 +4 格屋顶，需绕出屋檐并沿东侧折返坡登顶。"),
    "d169-three-level-slope-b": ("三级连续下落（−4格）", "1/2/1 格三级台阶连续下落，验证沿崖边观察探头与连续下坡。"),
}

_MAZE_TITLES = {
    "long-wall": ("长墙绕行", "长墙阻隔直线，需绕到墙端进入目标侧。"),
    "dead-end": ("弯折死胡同", "前方为弯折死胡同，需退回并转向正确通道。"),
    "u-trap": ("U 型凹槽", "目标位于 U 型口袋外侧，需退出凹槽绕行。"),
    "corner": ("直角拐角", "基础直角墙体绕行场景。"),
}

_DECORATIVE_KINDS = frozenset({"foliage", "flower"})


def _material_kind(block_id: str) -> str:
    raw = str(block_id or "").lower()
    base = raw.split("[", 1)[0]
    if base.startswith("minecraft:"):
        base = base[len("minecraft:"):]
    if base == "grass_block":
        return "grass"
    if base in ("dirt", "coarse_dirt", "podzol", "rooted_dirt"):
        return "coarse_dirt" if base == "coarse_dirt" else "dirt"
    if base == "moss_block":
        return "moss"
    if base == "andesite":
        return "andesite"
    if base in ("cobblestone", "mossy_cobblestone"):
        return "cobble"
    if base in ("deepslate", "cobbled_deepslate"):
        return "deepslate"
    if base == "snow_block":
        return "snow_block"
    if base == "snow":
        return "snow_thin" if "layers=1" in raw else "snow"
    if base in ("spruce_log", "oak_log", "birch_log", "dark_oak_log"):
        return "wood"
    if "leaves" in base:
        return "leaves"
    if base in ("short_grass", "tall_grass", "fern"):
        return "foliage"
    if base in ("poppy", "dandelion", "cornflower", "oxeye_daisy"):
        return "flower"
    if "carpet" in base:
        return "carpet"
    if "fence" in base or "wall" in base:
        return "fence"
    if "slab" in base:
        return "slab"
    if "stairs" in base:
        return "stairs"
    if "ice" in base:
        return "ice"
    if "soul_sand" in base:
        return "soul_sand"
    if "honey" in base:
        return "honey"
    if "slime" in base:
        return "slime"
    if "planks" in base:
        return "planks"
    if base == "bedrock":
        return "bedrock"
    if "magma" in base:
        return "magma"
    return "stone"


def _snow_layers(block_id: str) -> int | None:
    if not block_id.startswith("minecraft:snow["):
        return None
    for part in block_id.split("[", 1)[1].rstrip("]").split(","):
        k, _, v = part.partition("=")
        if k.strip() == "layers" and v.strip().isdigit():
            return int(v.strip())
    return None


def _load_authored_scene(scene_id: str):
    """Load the unpadded source scene so the terrain fills the map viewer cleanly."""
    if scene_id in MOUNTAIN_SCENE_NAMES:
        scene, start, goal, yaw = mountain_scene(scene_id)
        return scene, start, goal, yaw
    if scene_id in D156_SCENE_NAMES:
        scene, start, goal, yaw = d156_scene(scene_id)
        return scene.with_floor(), start, goal, yaw
    if scene_id in D169_EXPLORATION_SCENE_NAMES:
        scene, start, goal, yaw = d169_exploration_scene(scene_id)
        return scene.with_floor(), start, goal, yaw
    if scene_id in T326_SCENE_NAMES:
        scene, start, goal, yaw = hidden_material_scene(scene_id)
        return scene.with_floor(), start, goal, yaw
    if scene_id in LEGACY_EXTRA_MAZES:
        scene, start, goal, yaw = legacy_maze_scene(scene_id)
        return scene.with_floor(), start, goal, yaw
    if scene_id in SCENE_NAMES:
        scene, start, goal = simulation_scene(scene_id)
        return scene.with_floor(), start, goal, 0.0
    raise KeyError(f"未知地形场景：{scene_id}")


def _scene_meta(scene_id: str) -> dict:
    if scene_id in MOUNTAIN_META_BY_ID:
        m = MOUNTAIN_META_BY_ID[scene_id]
        return {
            "id": m.id,
            "title": m.title_zh,
            "group": "自然高山",
            "description": m.description,
            "elevation_gain": m.elevation_gain,
        }
    if scene_id in _D156_TITLES:
        title, desc = _D156_TITLES[scene_id]
        return {"id": scene_id, "title": title, "group": _D156_GROUP, "description": desc}
    if scene_id in _D169_TITLES:
        title, desc = _D169_TITLES[scene_id]
        return {"id": scene_id, "title": title, "group": "跨高度与下落", "description": desc}
    if scene_id in DROP_SCENE_NAMES:
        return {"id": scene_id, "title": f"下落测试 {scene_id}", "group": "跨高度与下落",
                "description": "1—3 格台沿下落与视野探头测试地形。"}
    if scene_id in T327_SCENE_NAMES or scene_id in T326_SCENE_NAMES or scene_id in MATERIAL_SCENE_NAMES:
        return {"id": scene_id, "title": scene_id, "group": "薄雪与材质",
                "description": "特殊材质摩擦、半砖/楼梯或薄雪覆层地形。"}
    if scene_id in _MAZE_TITLES:
        title, desc = _MAZE_TITLES[scene_id]
        return {"id": scene_id, "title": title, "group": "迷宫与障碍", "description": desc}
    return {"id": scene_id, "title": scene_id, "group": "迷宫与障碍",
            "description": "探索迷宫或障碍测试地形。"}


def _catalog_groups() -> list[dict]:
    ordered_ids: list[str] = [
        *D156_SCENE_NAMES,
        *MOUNTAIN_SCENE_NAMES,
        *D169_EXPLORATION_SCENE_NAMES,
        *DROP_SCENE_NAMES,
        *T327_SCENE_NAMES,
        *T326_SCENE_NAMES,
        *MATERIAL_SCENE_NAMES,
        *(f"maze_{n:02d}" for n in range(1, 7)),
        *LEGACY_EXTRA_MAZES,
        "long-wall", "dead-end", "u-trap", "corner",
        "long-dead-end-45", "far-corridor-60", "yard-64", "scatter-5-s1",
    ]
    seen: set[str] = set()
    by_group: dict[str, list[dict]] = {}
    group_order = ("自然高山", _D156_GROUP, "跨高度与下落", "薄雪与材质", "迷宫与障碍")
    for scene_id in ordered_ids:
        if scene_id in seen or scene_id not in SCENE_NAMES:
            continue
        seen.add(scene_id)
        item = _scene_meta(scene_id)
        by_group.setdefault(item["group"], []).append(item)
    return [{"name": g, "scenes": by_group[g]} for g in group_order if by_group.get(g)]


def _fabric_chunks_estimate(volume) -> int:
    (x0, x1), _, (z0, z1) = volume
    low_x, high_x = x0 - 16, x1 + 16
    low_z, high_z = z0 - 16, z1 + 16
    staging_x = low_x - 80
    staging_z = low_z - 80
    load_x0, load_z0 = staging_x - 2, staging_z - 2
    return (high_x // 16 - load_x0 // 16 + 1) * (high_z // 16 - load_z0 // 16 + 1)


def build_scene_map_payload(scene_id: str) -> dict:
    """Build surface-culled 3D block payload, 2D elevation heightmap, and reference path."""
    scene, start, goal, yaw = _load_authored_scene(scene_id)
    meta = _scene_meta(scene_id)
    solids = scene.solids
    if not solids:
        raise ValueError(f"场景 {scene_id} 没有实体方块")

    geom_cache: dict[str, tuple[str, str, tuple]] = {}

    def classify(block_id: str):
        cached = geom_cache.get(block_id)
        if cached is not None:
            return cached
        kind = _material_kind(block_id)
        g = scene.geometry(block_id)
        if kind in _DECORATIVE_KINDS:
            boxes = ((0.24, 0.0, 0.24, 0.76, 0.52, 0.76),)
            res = (kind, "decor", boxes)
        elif kind in ("snow_thin", "snow"):
            layers = _snow_layers(block_id) or 1
            vh = round(min(1.0, layers / 8.0), 4)
            if vh >= 1.0:
                res = ("snow_block", "full", ())
            else:
                res = (kind, "boxes", ((0.0, 0.0, 0.0, 1.0, vh, 1.0),))
        elif g.collision_kind == "full_cube":
            res = (kind, "full", ())
        elif g.boxes:
            boxes = tuple(
                (round(b.min_x, 4), round(b.min_y, 4), round(b.min_z, 4),
                 round(b.max_x, 4), round(b.max_y, 4), round(b.max_z, 4))
                for b in g.boxes
            )
            res = (kind, "boxes", boxes)
        else:
            res = (kind, "decor", ((0.25, 0.0, 0.25, 0.75, 0.45, 0.75),))
        geom_cache[block_id] = res
        return res

    xs = [p[0] for p in solids]
    ys = [p[1] for p in solids]
    zs = [p[2] for p in solids]
    min_x = min(min(xs), math.floor(start[0]), math.floor(goal[0]))
    max_x = max(max(xs), math.floor(start[0]), math.floor(goal[0]))
    min_y = min(ys)
    max_y = max(ys)
    min_z = min(min(zs), math.floor(start[2]), math.floor(goal[2]))
    max_z = max(max(zs), math.floor(start[2]), math.floor(goal[2]))

    # Classify every block and collect opaque full-cube positions for 6-neighbor surface culling.
    classified: dict[tuple[int, int, int], tuple[str, str, tuple]] = {}
    opaque_full: set[tuple[int, int, int]] = set()
    for pos, block_id in solids.items():
        info = classify(block_id)
        classified[pos] = info
        if info[1] == "full" and info[0] != "leaves":
            opaque_full.add(pos)

    tiles = []
    for (x, y, z), (kind, shape, boxes) in classified.items():
        if shape == "full" and kind != "leaves":
            # Cull hidden interior stone/dirt blocks surrounded by opaque full cubes.
            top_blocked = (x, y + 1, z) in opaque_full
            sides_blocked = (
                (x + 1, y, z) in opaque_full
                and (x - 1, y, z) in opaque_full
                and (x, y, z + 1) in opaque_full
                and (x, y, z - 1) in opaque_full
            )
            bottom_blocked = (y == min_y) or ((x, y - 1, z) in opaque_full)
            if top_blocked and sides_blocked and bottom_blocked:
                continue
            tiles.append([x, y, z, kind])
        elif shape == "full":
            tiles.append([x, y, z, kind])
        else:
            tiles.append([x, y, z, kind, [list(b) for b in boxes]])

    # Build 2D elevation heightmap (highest walkable ground/snow surface, ignoring trees/foliage).
    nx = max_x - min_x + 1
    nz = max_z - min_z + 1
    top_ground: dict[tuple[int, int], float] = {}
    for (x, y, z), (kind, shape, boxes) in classified.items():
        if kind in ("leaves", "wood", "foliage", "flower"):
            continue
        if shape == "full":
            top_h = float(y + 1)
        elif boxes:
            # For thin snow, report actual walkable collision height (layers-1)/8.
            block_id = solids[(x, y, z)]
            layers = _snow_layers(block_id)
            if layers is not None:
                top_h = y + (layers - 1) / 8.0
            else:
                top_h = y + max(b[4] for b in boxes)
        else:
            continue
        prev = top_ground.get((x, z))
        if prev is None or top_h > prev:
            top_ground[(x, z)] = round(top_h, 3)

    grid: list[float | None] = []
    valid_heights = []
    for z in range(min_z, max_z + 1):
        for x in range(min_x, max_x + 1):
            h = top_ground.get((x, z))
            grid.append(h)
            if h is not None:
                valid_heights.append(h)

    min_feet = min(valid_heights) if valid_heights else float(start[1])
    max_feet = max(valid_heights) if valid_heights else float(goal[1])
    ref = reference_walk_climb_path(scene, start, goal)

    return {
        "id": scene_id,
        "title": meta["title"],
        "group": meta["group"],
        "description": meta["description"],
        "start": [round(float(v), 3) for v in start],
        "goal": [round(float(v), 3) for v in goal],
        "yaw": round(float(yaw), 2),
        "bounds": {
            "x0": min_x, "x1": max_x,
            "y0": min_y, "y1": max_y,
            "z0": min_z, "z1": max_z,
        },
        "base_y": int(math.floor(min_feet)),
        "stats": {
            "size": [nx, int(round(max_feet - min_feet)), nz],
            "elevation_gain": round(float(goal[1] - start[1]), 2),
            "min_feet_y": round(float(min_feet), 3),
            "max_feet_y": round(float(max_feet), 3),
            "total_blocks": len(solids),
            "surface_blocks": len(tiles),
            "fabric_chunks": _fabric_chunks_estimate(scene.volume),
        },
        "tiles": tiles,
        "heightmap": {
            "x0": min_x, "z0": min_z, "nx": nx, "nz": nz,
            "min_y": round(float(min_feet), 3),
            "max_y": round(float(max_feet), 3),
            "grid": grid,
        },
        "reference_path": ref,
    }


class MapCatalogStore:
    """In-memory cached store of authored terrain maps for the replay web viewer."""

    def __init__(self, root: Path | None = None):
        self.root = Path(root).resolve() if root is not None else ROOT
        self._lock = threading.Lock()
        self._cache: dict[str, tuple[int, dict]] = {}

    def _source_mtime(self) -> int:
        mtime = 0
        for rel in (
            "tests/sim/mountain_scenes.py",
            "tests/sim/d169_scenes.py",
            "tests/sim/material_scenes.py",
        ):
            p = self.root / rel
            if p.exists():
                mtime = max(mtime, p.stat().st_mtime_ns)
        return mtime

    def catalog(self) -> dict:
        return {
            "default_scene": MOUNTAIN_SCENE_NAMES[0],
            "groups": _catalog_groups(),
        }

    def get(self, scene_id: str, *, refresh: bool = False) -> dict:
        if scene_id not in SCENE_NAMES:
            raise KeyError(f"未知地形场景：{scene_id}")
        mtime = self._source_mtime()
        with self._lock:
            cached = self._cache.get(scene_id)
            if not refresh and cached is not None and cached[0] == mtime:
                return cached[1]
        payload = build_scene_map_payload(scene_id)
        with self._lock:
            self._cache[scene_id] = (mtime, payload)
        return payload
