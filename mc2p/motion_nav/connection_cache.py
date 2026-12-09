"""Content-validated surface columns and connections owned by one planner worker.

The optional binding observes one exact WorldView and its decision query cache.
It never owns body-entry proofs or stores observation/question provenance.
"""
from __future__ import annotations

from collections import Counter
from collections.abc import Mapping, MutableMapping
from dataclasses import dataclass, field, fields, is_dataclass
from typing import TYPE_CHECKING
from time import perf_counter_ns

from mc2p.contracts.common import ContractViolation
from mc2p.motion_nav.block_motion_traits import BlockMotionCatalog
from mc2p.motion_nav.world_model import (
    BlockGeometry, CellFact, CellKnowledge, UNKNOWN_CELL, WorldQueryCache, WorldView,
)

if TYPE_CHECKING:
    from mc2p.motion_nav.known_map_planner import KnownMapBounds


def _geometry(fact):
    return fact.knowledge, fact.block


def _configuration(value):
    # Include catalog fields excluded from profile dataclass equality as well.
    if type(value) is BlockMotionCatalog:
        return value
    if is_dataclass(value) and not isinstance(value, type):
        return type(value), tuple((item.name, _configuration(getattr(value, item.name)))
                                 for item in fields(value) if not item.name.startswith('_'))
    if isinstance(value, Mapping):
        return tuple(sorted((key, _configuration(item)) for key, item in value.items()))
    if isinstance(value, (tuple, list)):
        return tuple(_configuration(item) for item in value)
    return value


def _inside_volume(bounds, position):
    from mc2p.motion_nav.world_model import COLLISION_OWNER_BELOW_REACH_CELLS
    x, y, z = position
    return (bounds.min_x <= x <= bounds.max_x and bounds.min_z <= z <= bounds.max_z
            and bounds.min_feet_y - 1 - COLLISION_OWNER_BELOW_REACH_CELLS <= y
            <= bounds.max_feet_y + 1 + bounds.extra_top_clearance_cells)


def _coordinate_bounds(positions):
    axes = tuple(zip(*positions))
    return tuple(value for axis in axes for value in (min(axis), max(axis))) if axes else None


def _contains_fact_bounds(bounds, box):
    from mc2p.motion_nav.world_model import COLLISION_OWNER_BELOW_REACH_CELLS
    return (box is None or (
        bounds.min_x <= box[0] and box[1] <= bounds.max_x
        and bounds.min_z <= box[4] and box[5] <= bounds.max_z
        and bounds.min_feet_y - 1 - COLLISION_OWNER_BELOW_REACH_CELLS <= box[2]
        and box[3] <= bounds.max_feet_y + 1 + bounds.extra_top_clearance_cells))


def _contains_probe_bounds(bounds, box):
    return (box is None or (
        bounds.min_x <= box[0] and box[1] <= bounds.max_x
        and bounds.min_z <= box[2] and box[3] <= bounds.max_z))


@dataclass
class _Frame:
    facts: dict = field(default_factory=dict)
    columns: set = field(default_factory=set)
    probes: dict = field(default_factory=dict)
    events: list = field(default_factory=list)
    bounds_read: bool = False
    cacheable: bool = True


@dataclass(frozen=True)
class _Entry:
    value: object
    facts: dict
    columns: frozenset
    probes: tuple
    events: tuple
    complete: bool
    unsupported: bool
    truncated: bool
    bounds: object
    bounds_read: bool
    known_bounds: object
    cacheable: bool
    fact_bounds: tuple | None = field(init=False)
    probe_bounds: tuple | None = field(init=False)

    def __post_init__(self):
        # Frames have already merged every nested query's actual reads here.
        object.__setattr__(self, 'fact_bounds', _coordinate_bounds(self.facts))
        object.__setattr__(self, 'probe_bounds', _coordinate_bounds(point for point, _ in self.probes))


class _Facts(Mapping):
    def __init__(self, source, binding):
        self.source, self.binding = source, binding

    def get(self, position, default=None):
        result = self.source.get(position, default)
        if isinstance(result, CellFact):
            self.binding._note_fact(position, result)
        return result

    def __getitem__(self, position):
        result = self.source[position]
        self.binding._note_fact(position, result)
        return result

    def __iter__(self):
        self.binding._note_bounds()
        return iter(self.source)

    def __len__(self):
        self.binding._note_bounds()
        return len(self.source)


class _Bounds(Mapping):
    def __init__(self, source, binding):
        self.source, self.binding = source, binding

    def __getitem__(self, key):
        return self.source[key]

    def get(self, key, default=None):
        return self.source.get(key, default)

    def __iter__(self):
        self.binding._note_bounds()
        return iter(self.source)

    def __len__(self):
        self.binding._note_bounds()
        return len(self.source)


class _Sections(Mapping):
    def __init__(self, source, binding):
        self.source, self.binding = source, binding

    def get(self, key, default=None):
        value = self.source.get(key)
        # An absent section still has a queried UNKNOWN cell to record.
        return _Facts({} if value is None else value, self.binding)

    def __getitem__(self, key):
        return _Facts(self.source[key], self.binding)

    def __iter__(self):
        return iter(self.source)

    def __len__(self):
        return len(self.source)


class _Points(MutableMapping):
    def __init__(self, source, binding):
        self.source, self.binding = source, binding

    def get(self, key, default=None):
        value = self.source.get(key, default)
        if value is not None:
            # Native point memos omit some actual reads (for example the
            # above-owner shielding probe). Their callers remain native-only.
            for frame in self.binding.active:
                frame.cacheable = False
            self.binding.cache.stats['untracked_point_memo_hits'] += 1
        return value

    def __getitem__(self, key):
        return self.get(key) if key in self.source else self.source[key]

    def __setitem__(self, key, value):
        self.source[key] = value

    def __delitem__(self, key):
        del self.source[key]

    def __iter__(self):
        return iter(self.source)

    def __len__(self):
        return len(self.source)


class _Owner:
    def __init__(self, source, binding):
        self.source = source
        self._sections = _Sections(source._sections, binding)
        self._point_queries = _Points(source._point_queries, binding)

    def __getattr__(self, name):
        return getattr(self.source, name)


class _QueryFacts(dict):
    def __init__(self, source, binding, boxes=False):
        super().__init__(source)
        self.binding, self.boxes = binding, boxes

    def get(self, position, default=None):
        value = super().get(position, default)
        if value is not None:
            if self.boxes:
                self.binding._read_position(position)
            else:
                self.binding._note_fact(position, value)
        return value


class PlannerConnectionCache:
    """Reuse pure geometry across sequential requests with matching capabilities."""
    def __init__(self):
        self.columns = {}
        self.connections = {}
        self.column_shapes = {}
        self.stats = Counter()
        self._context = None
        self._prepared_world = None
        self._fact_entries = None
        self._entry_facts = None

    def clear(self):
        self.columns.clear()
        self.connections.clear()
        self.column_shapes.clear()
        self._prepared_world = None
        if self._fact_entries is not None:
            self._fact_entries.clear()
            self._entry_facts.clear()

    def prepare_world(self, world):
        """Authorize one binding after the owner advances all effective facts.

        Only the exact detached object receives the authorization. The next
        bind consumes it; normal callers keep content validation and no index.
        """
        if type(world) is not WorldView or world._owner is not None:
            raise ContractViolation('prepared connection facts require an exact detached world')
        if self._fact_entries is None:
            # Earlier ordinary entries have no declared advancement lifecycle.
            self.clear()
            self._fact_entries = {}
            self._entry_facts = {}
        self._prepared_world = world

    def invalidate_facts(self, updates):
        """Advance unclipped effective facts, invalidating their actual readers.

        Values are CellFact or (CellKnowledge, BlockGeometry | None). The owner
        supplies synthetic facts for unknown cells according to its policy.
        """
        self._prepared_world = None
        if not isinstance(updates, Mapping):
            raise ContractViolation('connection fact updates require a mapping')
        if self._fact_entries is None:
            return 0
        invalid = set()
        for position, value in updates.items():
            if type(value) is CellFact:
                geometry = _geometry(value)
            elif (type(value) is tuple and len(value) == 2
                    and type(value[0]) is CellKnowledge
                    and (type(value[1]) is BlockGeometry if value[0] is CellKnowledge.BLOCK
                         else value[1] is None)):
                geometry = value
            else:
                raise ContractViolation('connection fact update requires typed geometry')
            self.stats['proactive_cells'] += 1
            for kind, key in tuple(self._fact_entries.get(position, ())):
                table = self.columns if kind == 'column' else self.connections
                entry = table.get(key)
                if entry is None or entry.facts[position] != geometry:
                    invalid.add((kind, key))
        count = sum(self._discard(kind, key) for kind, key in invalid)
        self.stats['proactive_invalidations'] += count
        return count

    def _discard(self, kind, key):
        table = self.columns if kind == 'column' else self.connections
        entry = table.pop(key, None)
        if self._fact_entries is not None:
            token = kind, key
            positions = self._entry_facts.pop(token, ())
            for position in positions:
                readers = self._fact_entries.get(position)
                if readers is not None:
                    readers.discard(token)
                    if not readers:
                        del self._fact_entries[position]
        return entry is not None

    def _store(self, kind, key, entry):
        table = self.columns if kind == 'column' else self.connections
        if self._fact_entries is None:
            table[key] = entry
            return
        self._discard(kind, key)
        table[key] = entry
        token = kind, key
        self._entry_facts[token] = entry.facts
        for position in entry.facts:
            self._fact_entries.setdefault(position, set()).add(token)

    def bind(self, world, *, bounds, ground_profile, action_profiles,
             ground_mode_profile, damage_budget, allow_partial_surfaces,
             enabled_action_specs, options, hypothetical_strategy_id):
        prepared = world is self._prepared_world
        self._prepared_world = None
        if type(world) is not WorldView:
            raise ContractViolation('connection cache requires an exact world view')
        if not isinstance(hypothetical_strategy_id, str) or not hypothetical_strategy_id:
            raise ContractViolation('connection cache requires a hypothetical strategy id')
        context = _configuration((world.session, ground_profile, action_profiles,
            ground_mode_profile, damage_budget, allow_partial_surfaces,
            tuple(enabled_action_specs), options, hypothetical_strategy_id,
            bounds.min_feet_y, bounds.max_feet_y, bounds.extra_top_clearance_cells))
        if context != self._context:
            self.clear()
            self._context = context
            self.stats['context_resets'] += 1
        return _Binding(self, world, bounds, prepared)

    def _invalidate_column(self, point):
        keys = [key for key, entry in self.connections.items() if point in entry.columns]
        for key in keys:
            self._discard('connection', key)
        self.stats['surface_identity_invalidations'] += len(keys)


class _Binding:
    def __init__(self, cache, source, bounds, prepared=False):
        self.cache, self.source, self.bounds = cache, source, bounds
        self._content_current = prepared
        self.read_cells = set()
        self.validation_read_cells = set()
        self.active = []
        self.local_columns = {}
        self.local_edges = {}
        # Detached facts stay fixed for this binding. Live views recheck expiry.
        if source._owner is None:
            self._validation_geometry = {}
            self.world = WorldView(source.session, source.geometry_revision,
                source.evidence_revision, None, _Facts(source._snapshot_facts, self),
                source._section_geometry_revisions, source._section_evidence_revisions)
        else:
            self._validation_geometry = None
            revisions = source._section_geometry_revisions
            self.world = WorldView(source.session, source.geometry_revision,
                source.evidence_revision, _Owner(source._owner, self), None,
                None if revisions is None else _Bounds(revisions, self),
                source._section_evidence_revisions)
        object.__setattr__(self.world, '_point_queries', _Points(source._point_queries, self))

    def track_query_cache(self, query_cache):
        if query_cache is None:
            return
        if type(query_cache) is not WorldQueryCache or query_cache.world is not self.world:
            raise ContractViolation('tracked query cache must belong to the bound world')
        query_cache._facts = _QueryFacts(query_cache._facts, self)
        query_cache._boxes = _QueryFacts(query_cache._boxes, self, boxes=True)
        query_cache._track_region_reads = self._record_region_reads

    def _record_region_reads(self, positions):
        for position in positions:
            if self.active and all(position in frame.facts for frame in self.active):
                continue
            self._read_position(position)

    def _note_fact(self, position, fact):
        self.read_cells.add(position)
        for frame in self.active:
            frame.facts[position] = _geometry(fact)

    def _read_position(self, position):
        self._note_fact(position, self.source.cell(position))

    def _note_bounds(self):
        for frame in self.active:
            frame.bounds_read = True

    def note_column_probe(self, x, z, result):
        for frame in self.active:
            frame.probes[(x, z)] = result

    def note_blockers(self, status, dependencies, **kwargs):
        if self.active:
            self.active[-1].events.append(('blocker', status, dependencies, dict(kwargs)))

    def _merge(self, entry):
        self.read_cells.update(entry.facts)
        for frame in self.active:
            frame.facts.update(entry.facts)
            frame.columns.update(entry.columns)
            frame.probes.update(entry.probes)
            frame.bounds_read = frame.bounds_read or entry.bounds_read
            frame.cacheable = frame.cacheable and entry.cacheable

    def _valid_entry(self, entry, expander):
        same_bounds = entry.bounds == expander.bounds
        if entry.truncated and not same_bounds:
            self.cache.stats['boundary_invalidations'] += 1
            return False
        probe_bounds_contained = (same_bounds or (
            _contains_probe_bounds(entry.bounds, entry.probe_bounds)
            and _contains_probe_bounds(expander.bounds, entry.probe_bounds)))
        if not same_bounds and probe_bounds_contained:
            self.cache.stats['probe_bbox_hits'] += 1
        if not probe_bounds_contained:
            for (x, z), inside in entry.probes:
                now = expander.bounds.min_x <= x <= expander.bounds.max_x and expander.bounds.min_z <= z <= expander.bounds.max_z
                if now != inside:
                    self.cache.stats['boundary_invalidations'] += 1
                    return False
        fact_bounds_contained = (same_bounds or (
            _contains_fact_bounds(entry.bounds, entry.fact_bounds)
            and _contains_fact_bounds(expander.bounds, entry.fact_bounds)))
        if not same_bounds and fact_bounds_contained:
            self.cache.stats['fact_bbox_hits'] += 1
            self.cache.stats['fact_bbox_skipped_cells'] += len(entry.facts)
        facts = () if fact_bounds_contained and self._content_current else entry.facts.items()
        for position, geometry in facts:
            # A noncontained box may enclose unread gaps. Compare the actual
            # points before invalidating, including reads outside both scopes.
            if (not fact_bounds_contained and _inside_volume(entry.bounds, position)
                    != _inside_volume(expander.bounds, position)):
                self.cache.stats['boundary_invalidations'] += 1
                return False
            if self._content_current:
                continue
            self.validation_read_cells.add(position)
            self.cache.stats['validation_cells'] += 1
            if self._validation_geometry is None:
                current_geometry = _geometry(self.source.cell(position))
            else:
                current_geometry = self._validation_geometry.get(position)
                if current_geometry is None:
                    current_geometry = _geometry(self.source.cell(position))
                    self._validation_geometry[position] = current_geometry
            if current_geometry != geometry:
                self.cache.stats['content_invalidations'] += 1
                return False
        if entry.bounds_read and self.source.known_horizontal_bounds() != entry.known_bounds:
            self.cache.stats['known_bounds_invalidations'] += 1
            return False
        if self._content_current:
            self.cache.stats['prepared_validation_hits'] += 1
            self.cache.stats['prepared_validation_skipped_cells'] += len(entry.facts)
        return True

    def _valid(self, entry, expander):
        started = perf_counter_ns()
        try:
            return self._valid_entry(entry, expander)
        finally:
            self.cache.stats['validation_ns'] += perf_counter_ns() - started

    def _compute(self, expander, callback):
        frame = _Frame()
        prior = expander.complete, expander.has_unsupported, expander.scope_truncated
        expander.complete, expander.has_unsupported, expander.scope_truncated = True, False, False
        self.active.append(frame)
        try:
            value = callback()
            complete, unsupported, truncated = expander.complete, expander.has_unsupported, expander.scope_truncated
        finally:
            self.active.pop()
            expander.complete = prior[0] and expander.complete
            expander.has_unsupported = prior[1] or expander.has_unsupported
            expander.scope_truncated = prior[2] or expander.scope_truncated
        return _Entry(value, frame.facts, frozenset(frame.columns), tuple(frame.probes.items()),
            tuple(frame.events), complete, unsupported, truncated, expander.bounds,
            frame.bounds_read, self.source.known_horizontal_bounds() if frame.bounds_read else None, frame.cacheable)

    def _replay(self, expander, entry, frontier=None):
        expander.complete = expander.complete and entry.complete
        expander.has_unsupported = expander.has_unsupported or entry.unsupported
        expander.scope_truncated = expander.scope_truncated or entry.truncated
        # Replaying a nested call must not copy its events into the parent.
        # The parent stores the call itself; current local-column state decides
        # whether its blockers are emitted at this request's frontier.
        self.active.append(_Frame())
        try:
            for event in entry.events:
                if event[0] == 'column':
                    _, x, z, kwargs = event
                    expander.column(x, z, **kwargs)
                else:
                    _, status, dependencies, kwargs = event
                    if frontier is not None:
                        kwargs = dict(kwargs, **frontier)
                    expander._record_blockers(status, dependencies, **kwargs)
        finally:
            self.active.pop()
        self._merge(entry)

    def column(self, expander, x, z, compute, **kwargs):
        point = x, z
        inside = expander._inside_column(x, z)
        for frame in self.active:
            frame.columns.add(point)
        if self.active:
            self.active[-1].events.append(('column', x, z, dict(kwargs)))
        if not inside:
            return compute()
        if point in expander.columns:
            self.cache.stats['column_local_hits'] += 1
            entry = self.local_columns.get(point)
            if entry is not None:
                self._merge(entry)
            return compute()
        entry = self.cache.columns.get(point)
        if entry is not None and self._valid(entry, expander):
            self.cache.stats['column_hits'] += 1
            nodes, status, dependencies = entry.value
            expander.columns[point] = nodes
            expander.column_status[point] = status
            expander.column_dependencies[point] = dependencies
            for node in nodes:
                expander.nodes[node.node_id] = node
            from mc2p.motion_nav.known_map_planner import PlanningFrontierKind
            frontier = dict(frontier_kind=kwargs.get('frontier_kind', PlanningFrontierKind.SEARCH_EDGE),
                            frontier_key=kwargs.get('frontier_key') or f'column:{x},{z}')
            self._replay(expander, entry, frontier)
        else:
            self.cache.stats['column_queries'] += 1
            def calculate():
                nodes = compute()
                return nodes, expander.column_status[point], expander.column_dependencies[point]
            entry = self._compute(expander, calculate)
            nodes, status, dependencies = entry.value
            shape = tuple((node.node_id, node.position, node.surface) for node in nodes)
            if point in self.cache.column_shapes and self.cache.column_shapes[point] != shape:
                self.cache._invalidate_column(point)
            self.cache.column_shapes[point] = shape
            if entry.cacheable:
                self.cache._store('column', point, entry)
            else:
                self.cache._discard('column', point)
                self.cache.stats['column_uncacheable'] += 1
        self.local_columns[point] = entry
        self._merge(entry)
        return entry.value[0]

    def edges(self, expander, start, end, compute):
        local_key = start.node_id, end.node_id
        key = start.node_id, start.position, end.node_id, end.position
        self.cache.stats['connection_interface_calls'] += 1
        if local_key in expander.edge_cache:
            self.cache.stats['connection_local_hits'] += 1
            entry = self.local_edges.get(local_key)
            if entry is not None:
                self._merge(entry)
            return compute()
        entry = self.cache.connections.get(key)
        if entry is not None and self._valid(entry, expander):
            self.cache.stats['connection_hits'] += 1
            self.cache.stats['connection_success_hits' if entry.value else 'connection_failure_hits'] += 1
            self._replay(expander, entry)
            expander.edge_cache[local_key] = entry.value
        else:
            self.cache.stats['connection_queries'] += 1
            def calculate():
                for frame in self.active:
                    frame.columns.update(((start.node_id.column_x, start.node_id.column_z),
                                          (end.node_id.column_x, end.node_id.column_z)))
                for node in (start, end):
                    point = node.node_id.column_x, node.node_id.column_z
                    column = self.local_columns.get(point)
                    if column is None:
                        self.active[-1].cacheable = False
                    else:
                        self._merge(column)
                return compute()
            entry = self._compute(expander, calculate)
            if entry.cacheable:
                self.cache._store('connection', key, entry)
            else:
                self.cache._discard('connection', key)
                self.cache.stats['connection_uncacheable'] += 1
            self.cache.stats['connection_success_queries' if entry.value else 'connection_failure_queries'] += 1
        self.local_edges[local_key] = entry
        self._merge(entry)
        return entry.value
