"""Shared full-block rules and standing-area bitmaps."""
from __future__ import annotations

from collections import Counter
from enum import IntEnum
from math import ceil, floor, inf
from time import perf_counter_ns

from mc2p.motion_nav.geometry import _axis_cells
from mc2p.motion_nav.world_model import CellKnowledge, COLLISION_OWNER_BELOW_REACH_CELLS, UNKNOWN_CELL

TILE_SIZE = 16
_ROW = (1 << TILE_SIZE) - 1
_EDGE_EPS = 1.e-7
_SOLID_EPS = 1.e-9


class CellKind(IntEnum):
    UNKNOWN = 0
    AIR = 1
    FULL = 2
    FLUID = 3
    UNSUPPORTED = 4
    PARTIAL = 5
    EMPTY = 6


class LineDecision(IntEnum):
    ACCEPT = 1
    REJECT = 2
    FALLBACK = 3


def classify_cell(fact):
    if fact.knowledge is CellKnowledge.AIR:
        return CellKind.AIR
    block = fact.block
    if block is None:
        return CellKind.UNKNOWN
    if block.fluid:
        return CellKind.FLUID
    if block.collision_kind == 'full_cube':
        return CellKind.FULL
    if block.collision_kind == 'unsupported':
        return CellKind.UNSUPPORTED
    if block.collision_kind == 'empty':
        return CellKind.EMPTY
    return CellKind.PARTIAL


def material_allowed(profile, block):
    return block is None or profile.allows_occupancy(block)


def _material_allowed_in_layer(profile, block):
    if block is not None and block.collision_kind == 'full_cube':
        return profile.allows_support(block)
    return material_allowed(profile, block)


def _mask(start, stop, origin):
    first = max(start-origin, 0)
    last = min(stop-origin, TILE_SIZE)
    return ((1 << last) - (1 << first)) if first < last else 0


def swept_rows(a, b, half, epsilon=_EDGE_EPS):
    """Yield (z, first_x, stop_x) for the open swept square on each row."""
    x,z = a[0],a[2]
    dx,dz = b[0]-x,b[2]-z
    if dz < 0:
        x,z = b[0],b[2]
        dx,dz = -dx,-dz
    reach = half-epsilon
    for row in range(floor(z-reach), ceil(z+dz+reach)):
        if dz:
            lo = max(0., (row-reach-z)/dz)
            hi = min(1., (row+1+reach-z)/dz)
            if lo > hi:
                continue
            left,right = x+dx*lo,x+dx*hi
        else:
            left,right = x,x+dx
        first, stop = floor(min(left,right)-reach), ceil(max(left,right)+reach)
        if first < stop:
            yield row,first,stop


def _rectangle(a,b,half):
    return (_axis_cells(min(a[0],b[0])-half,max(a[0],b[0])+half),
            _axis_cells(min(a[2],b[2])-half,max(a[2],b[2])+half))


class _Tile:
    def __init__(self):
        self.layers = {}
        self.models = {}
        self.blocks = {}

    def set(self, position, fact):
        x,y,z = position
        bit, row = 1 << (x % TILE_SIZE), z % TILE_SIZE
        kind = classify_cell(fact)
        layers = self.layers.setdefault(y, [[0]*TILE_SIZE for _ in range(CellKind.EMPTY)])
        for value, rows in enumerate(layers, 1):
            if value == kind:
                rows[row] |= bit
            else:
                rows[row] &= ~bit
        if fact.block is None:
            self.blocks.pop(position,None)
        else:
            self.blocks[position] = fact.block
        for profile, masks in self.models.values():
            rows = masks.setdefault(y,[0]*TILE_SIZE)
            if _material_allowed_in_layer(profile, fact.block):
                rows[row] &= ~bit
            else:
                rows[row] |= bit

    def model(self, key, profile):
        entry = self.models.get(key)
        if entry is None:
            masks = {}
            answers = {}
            for (x,y,z),block in self.blocks.items():
                allowed = answers.get(block)
                if allowed is None:
                    allowed = answers[block] = _material_allowed_in_layer(profile, block)
                if not allowed:
                    masks.setdefault(y,[0]*TILE_SIZE)[z % TILE_SIZE] |= 1 << (x % TILE_SIZE)
            entry = self.models[key] = (profile,masks)
        return entry[1]


_EMPTY = (0,) * TILE_SIZE


class StandingRegions:
    """One owner of real tile masks. Request bounds and hypothetical layers are views."""
    def __init__(self):
        self.tiles = {}
        self.world = None
        self.stats = Counter()

    def bind(self, world, bounds, layer, support):
        self.world = world
        return StandingQuery(self,bounds,layer,support)

    def bind_real(self, world, bounds=None):
        return self.bind(world, bounds, None, None)

    def update_cell(self, position, fact):
        tile = self.tiles.get((position[0] // TILE_SIZE, position[2] // TILE_SIZE))
        if tile is not None:
            began = perf_counter_ns()
            tile.set(position, fact)
            self.stats['updated_cells'] += 1
            self.stats['bitmap_update_ns'] += perf_counter_ns() - began

    def advance(self, updates, forgotten):
        for position, fact in updates.items():
            self.update_cell(position, fact)
        for position in forgotten:
            self.update_cell(position, UNKNOWN_CELL)

    def build(self,key):
        began = perf_counter_ns()
        tile = _Tile()
        for position,fact in self.world.standing_tile_cells(*key):
            tile.set(position,fact)
        self.tiles[key] = tile
        self.stats['bitmap_build_ns'] += perf_counter_ns()-began
        return tile

class StandingQuery:
    def __init__(self, regions, bounds, layer, support):
        self.regions,self.bounds = regions,bounds
        self.world = regions.world
        self.layer,self.support = layer,support
        self.low = -inf if bounds is None else bounds.min_feet_y-1-COLLISION_OWNER_BELOW_REACH_CELLS
        self.high = inf if bounds is None else bounds.max_feet_y+1+bounds.extra_top_clearance_cells
        self.profile = None
        self.model_key = None
        self.support_allowed = True
        self.tile_models = {}

    def _model(self,profile):
        if self.profile is not profile:
            self.profile = profile
            self.model_key = (None if profile is None else
                (profile.support_materials,profile.motion_catalog,profile.ground_model_id))
            self.support_allowed = (profile is None or self.support is None
                                    or profile.allows_support(self.support))
            self.tile_models.clear()

    def _tile(self,key):
        tile = self.regions.tiles.get(key)
        return self.regions.build(key) if tile is None else tile

    def _slice(self,tile,models,y,row,scope,synthetic):
        values = tile.layers.get(y) if self.low <= y <= self.high else None
        if values is None:
            air = full = hazard = partial = empty = bad = 0
        else:
            air,full,fluid,unsupported,partial,empty = (r[row]&scope for r in values)
            hazard = fluid|unsupported
            bad = models.get(y,_EMPTY)[row]&scope
        if synthetic and self.layer is not None and self.low <= y <= self.high:
            unknown = scope & ~(air|full|hazard|partial|empty)
            if y == self.layer-1:
                full |= unknown
                if not self.support_allowed:
                    bad |= unknown
            elif y == self.layer or y == self.layer+1:
                air |= unknown
        if self.profile is not None:
            air |= empty & ~bad
        return air,full,hazard,partial,bad

    def cell_kind(self, position):
        """Effective category and provenance for one position in this request."""
        x,y,z = position
        b = self.bounds
        if b is not None and not (b.min_x <= x <= b.max_x and self.low <= y <= self.high
                                  and b.min_z <= z <= b.max_z):
            return CellKind.UNKNOWN,False
        tile = self._tile((x//TILE_SIZE,z//TILE_SIZE))
        layer = tile.layers.get(y)
        if layer is not None:
            bit,row = 1 << (x%TILE_SIZE),z%TILE_SIZE
            for kind, rows in enumerate(layer,1):
                if rows[row]&bit:
                    return CellKind(kind),False
        if self.layer is not None and y == self.layer-1:
            return CellKind.FULL,True
        if self.layer is not None and y in (self.layer,self.layer+1):
            return CellKind.AIR,True
        return CellKind.UNKNOWN,False

    def ordinary_walk(self, x, y, z, to_x, to_z):
        """Check the two columns of a level walk between adjacent cell centres."""
        bounds = self.bounds
        for cx, cz in ((x, z), (to_x, to_z)):
            if bounds is not None and not (
                    bounds.min_x <= cx <= bounds.max_x
                    and bounds.min_z <= cz <= bounds.max_z
                    and self.low <= y - 1 and y + 1 <= self.high):
                return False
            tile = self._tile((cx // TILE_SIZE, cz // TILE_SIZE))
            row, bit = cz % TILE_SIZE, 1 << (cx % TILE_SIZE)
            for level, kind in ((y - 1, CellKind.FULL), (y, CellKind.AIR), (y + 1, CellKind.AIR)):
                values = tile.layers.get(level)
                if values is not None and values[kind - 1][row] & bit:
                    continue
                if (self.layer is None or level not in (self.layer - 1, self.layer, self.layer + 1)
                        or kind != (CellKind.FULL if level == self.layer - 1 else CellKind.AIR)
                        or (values is not None and any(rows[row] & bit for rows in values))):
                    return False
        return True

    def line(self,a,b,half_width,margin,profile,*,real_only=False,contact_reads=None):
        """Test the open swept band with the same masks used for edge proofs."""
        if a[1] != b[1] or a[1] != floor(a[1]):
            return LineDecision.FALLBACK
        self._model(profile)
        half = half_width+margin
        y = int(a[1])
        bounds = self.bounds
        decision = LineDecision.ACCEPT
        rows = tuple(swept_rows(a,b,half))
        for z, first, last in rows:
            row = z%TILE_SIZE
            for tx in range(first//TILE_SIZE,(last-1)//TILE_SIZE+1):
                key = tx,z//TILE_SIZE
                origin = tx*TILE_SIZE
                swept = _mask(first,last,origin)
                scope = swept if bounds is None else (
                    swept & _mask(bounds.min_x,bounds.max_x+1,origin)
                    if bounds.min_z <= z <= bounds.max_z else 0)
                if scope != swept:
                    return LineDecision.FALLBACK
                tile = self._tile(key)
                models = {} if profile is None else self.tile_models.get(key)
                if models is None:
                    began = perf_counter_ns()
                    models = self.tile_models[key] = tile.model(self.model_key,profile)
                    self.regions.stats['bitmap_model_ns'] += perf_counter_ns()-began
                floor_air,floor_full,floor_hazard,_,floor_bad = self._slice(tile,models,y-1,row,scope,not real_only)
                body_air,body_full,body_hazard,_,body_bad = self._slice(tile,models,y,row,scope,not real_only)
                head_air,head_full,head_hazard,_,head_bad = self._slice(tile,models,y+1,row,scope,not real_only)
                if body_hazard|head_hazard|body_bad|head_bad|floor_hazard|floor_bad:
                    return LineDecision.FALLBACK
                if swept & ~(floor_full & body_air & head_air):
                    if floor_air|body_full|head_full:
                        decision = LineDecision.REJECT
                    elif decision is LineDecision.ACCEPT:
                        decision = LineDecision.FALLBACK
        if decision is LineDecision.ACCEPT and a[0] != b[0] and a[2] != b[2]:
            # Exact continuous collision also treats isolated diagonal corner contact
            # as a collision. Defer if a contact cell can own a collision box.
            band = {z: (first, last) for z, first, last in rows}
            xs, zs = _rectangle(a, b, half)
            for z, first, last in swept_rows(a, b, half, -_EDGE_EPS):
                if z not in zs:
                    continue
                low, high = band.get(z, (0, 0))
                for x in (*range(max(first, xs.start), min(low, last, xs.stop)),
                          *range(max(high, first, xs.start), min(last, xs.stop))):
                    for level in (y - 1, y, y + 1):
                        if contact_reads is not None:
                            contact_reads.add((x, level, z))
                        kind, synthetic = self.cell_kind((x, level, z))
                        if synthetic and real_only:
                            return LineDecision.FALLBACK
                        if (kind is CellKind.AIR
                                or level == y - 1 and kind is CellKind.FULL
                                or kind in (CellKind.FLUID, CellKind.UNSUPPORTED)):
                            continue
                        return LineDecision.FALLBACK
        return decision

    def prove(self,a,b,half_width,margin,profile,*,height=1.8,endpoints=(),real_only=False,
              query_cache=None):
        """Return swept-band and endpoint dependencies for an ordinary leg."""
        if height != 1.8 or a[1] != b[1] or a[1] != floor(a[1]):
            return None
        contacts = set()
        decision = self.line(a,b,half_width,margin,profile,real_only=real_only,contact_reads=contacts)
        if decision is not LineDecision.ACCEPT and self.world._owner is None and query_cache is None:
            return None
        y = int(a[1])
        deps = set(endpoints)
        for z, first, last in swept_rows(a,b,half_width+margin):
            deps.update((x, level, z) for x in range(first,last) for level in (y-1,y,y+1))
        read_positions = deps | contacts
        if self.world._owner is not None and query_cache is None:
            self.world.validate_sections({
                (x // TILE_SIZE, level // TILE_SIZE, z // TILE_SIZE)
                for x, level, z in read_positions
            })
        if query_cache is not None:
            query_cache.record_dependencies(read_positions)
        if decision is not LineDecision.ACCEPT:
            return None
        if profile is not None and any(
                not material_allowed(profile, self.world.cell(p).block)
                for p in endpoints):
            return None
        return tuple(sorted(deps))
