"""Project version-matched simulation fixtures and recorded three-layer knowledge."""
from functools import lru_cache
import math
import re

if __package__:
    from .catalog import inside, read_json
    from .exploration_fabric import spatial_tile
else:
    from catalog import inside, read_json
    from exploration_fabric import spatial_tile

from tests.sim.backend import Scene


@lru_cache(maxsize=1)
def fixture_archive(signature):
    return read_json(signature[0])


def matched_fixture(bundle, reference, scene):
    name, revision = reference.get('file'), reference.get('revision')
    fixture_id = scene.get('fixture_id')
    if (not isinstance(name, str) or re.fullmatch(r'[a-zA-Z0-9][a-zA-Z0-9_.-]*\.json', name) is None
            or not isinstance(revision, str) or not revision or not isinstance(fixture_id, str)):
        return None
    root = bundle.parent.parent.resolve()
    path = inside(root, f'fixtures/{name}')
    if path != root / 'fixtures' / name or not path.is_file():
        return None
    stat = path.stat()
    archive = fixture_archive((path, stat.st_size, stat.st_mtime_ns))
    if not isinstance(archive, dict) or archive.get('revision') != revision:
        return None
    fixture = archive['scenes'].get(fixture_id)
    if not isinstance(fixture, dict):
        return None
    for endpoint in ('start', 'goal'):
        x, _, z = fixture[endpoint]
        if [round(x, 4), round(z, 4)] != scene.get(endpoint):
            return None
    return fixture


def recorded_columns(frame):
    for entry in frame.get('new') or ():
        if not isinstance(entry, (list, tuple)) or len(entry) != 6:
            continue
        x, z, kind, *layers = entry
        if (type(x) is int and type(z) is int and type(kind) is int and 0 <= kind <= 5
                and all(type(state) is int and 0 <= state <= 2 for state in layers)):
            yield x, z, layers


def terrain_tiles(fixture, frames, base):
    layout = fixture.get('layout') or {}
    volume = fixture['volume']
    (x0, x1), (y0, y1), (z0, z1) = volume
    outer_floor = min(base - 1, layout.get('pit_bottom_y', layout.get('floor_y', y0 + 2)))
    positions = [(point[0], point[2]) for point in (fixture['start'], fixture['goal'])]
    positions.extend(frame['b'] for frame in frames if frame.get('b') is not None)
    size = layout.get('size_blocks')
    if size:
        width, depth = size
        positions.extend(((0, 0), (width - 1, depth - 1)))
    else:
        positions.extend((x, z) for frame in frames for x, z, _ in recorded_columns(frame))
    xs, zs = zip(*positions)
    x0, x1 = max(x0, math.floor(min(xs))), min(x1, math.floor(max(xs)))
    z0, z1 = max(z0, math.floor(min(zs))), min(z1, math.floor(max(zs)))
    solids = {(x, y, z): material for x, y, z, material in fixture['solids']
              if x0 <= x <= x1 and outer_floor <= y <= y1 and z0 <= z <= z1}
    scene = Scene(solids, volume)
    geometry = {material: scene.geometry(material) for material in set(solids.values())}
    return {position: spatial_tile(position, geometry[material])
            for position, material in sorted(solids.items())}


def projected_frames(frames, tiles, base):
    known, indices, seen_tiles = set(), {}, []
    projected = []
    for frame in frames:
        delta = []
        for x, z, layers in recorded_columns(frame):
            for y, state in enumerate(layers, base - 1):
                position = x, y, z
                tile = tiles.get(position)
                occupied = state == 2 and tile is not None and bool(tile[-1])
                if occupied and position not in known:
                    if position not in indices:
                        indices[position] = len(seen_tiles)
                        seen_tiles.append(tile)
                    known.add(position)
                    delta.append([indices[position], 1])
                elif not occupied and position in known:
                    known.remove(position)
                    delta.append([indices[position], 0])
        projected.append(dict(frame, spatial=dict(delta=delta)) if delta else frame)
    return projected, seen_tiles


def project_scene(scene, bundle, reference):
    """Use fixture heights only for static geometry, with unavailable features omitted."""
    try:
        fixture = matched_fixture(bundle, reference, scene)
        if fixture is None:
            return scene
        base = math.floor(fixture['start'][1])
        tiles = terrain_tiles(fixture, scene['frames'], base)
        frames, seen_tiles = projected_frames(scene['frames'], tiles, base)
    except (OSError, ValueError, KeyError, TypeError, IndexError, AttributeError):
        return scene
    return dict(scene, frames=frames, spatial=dict(projected=True, base=base,
                start=fixture['start'], goal=fixture['goal'], terrain=list(tiles.values()),
                seen_tiles=seen_tiles, vision=None))
