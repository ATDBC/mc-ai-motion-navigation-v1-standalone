"""Pickleable threat input for worker-side, selection-only spatial costs.

The recipe owns no live world, navigation lifecycle or body control. The caller
keeps driving the body while this immutable input waits/builds/searches. A
returned table never grants execution: that needs current observation checks.
"""
from __future__ import annotations

from dataclasses import dataclass, field
import math

from mc2p.contracts.common import require_identifier, require_nonnegative_int
from mc2p.contracts.server_aggro import SERVER_AGGRO_MAX_AGE_NS
from mc2p.motion_nav.route_costs import COST_STATUSES, RouteCostBasis, RouteCostSnapshot
from mc2p.motion_nav.world_model import CellKnowledge, WorldView
from mc2p.skills.engagement_memory import POSITION_FRESHNESS_NS
from mc2p.skills.threat_assessment import MobSpecies, load_species
from mc2p.skills.threat_facts import (
    NOMINAL_GAME_TICK_NS, ThreatFact, ThreatFactsSnapshot, ThreatSourceSample,
)
from mc2p.skills.threat_spatial_risk import (
    FlatGeometryCache, MODEL_VERSION, PLANNING_RISK_HORIZON_TICKS, PLAYER_SIZE,
    SpatialRiskBuilder, arrow_exposure,
)


def _sample_basis(sample):
    return (sample.source, sample.sampling_basis, sample.sampled_at_decision_ns,
            sample.age_upper_ns, sample.validity, sample.coverage, sample.position,
            sample.velocity, sample.bounding_box, sample.entity_type,
            sample.on_ground, sample.visual_track_id)


def _source_basis(facts):
    return (facts.decision_ns, facts.source_status,
            tuple((fact.identity, tuple(_sample_basis(s) for s in fact.sources))
                  for fact in facts.entries))


def _species_basis(species):
    return tuple((s.entity_type, s.adult_min_height_blocks,
                  s.movement_speed_blocks_per_tick, s.melee_box_expansion_blocks,
                  s.ranged, s.explodes, s.aggro_range_blocks) for s in species)


def _immutable_primitives(value):
    if type(value) is tuple:
        return all(_immutable_primitives(item) for item in value)
    return type(value) in (str, int, float, bool, bytes, type(None))


@dataclass(frozen=True, slots=True)
class ThreatCostRecipe:
    """One flat risk table, with a separately declared larger geometry prism.

    Coverage uses inclusive feet cells: (min_x,max_x,y,y,min_z,max_z). Missing
    geometry in the declared prism remains unknown in the existing risk model.
    Species values are frozen into the recipe; the worker does not reload them.
    """

    snapshot_id: str
    version: int
    facts: ThreatFactsSnapshot
    coverage: tuple[int, int, int, int, int, int]
    movement_tick: int = 0
    horizon_ticks: int = PLANNING_RISK_HORIZON_TICKS
    species: tuple[MobSpecies, ...] = field(default_factory=load_species)
    body_size: tuple[float, float, float] = (.6, 1.95, .6)
    ranged_exposure: tuple[tuple[float, float, float], float] | None = None

    def __post_init__(self):
        require_identifier(self.snapshot_id, "threat cost recipe id")
        require_nonnegative_int(self.version, "threat cost recipe version")
        require_nonnegative_int(self.movement_tick, "threat cost movement tick")
        require_nonnegative_int(self.horizon_ticks, "threat cost horizon")
        b = self.coverage
        if (type(b) is not tuple or len(b) != 6 or any(type(v) is not int for v in b)
                or any(b[i] > b[i+1] for i in (0, 2, 4)) or b[2] != b[3]):
            raise ValueError("threat cost coverage requires one integer feet layer")
        if type(self.facts) is not ThreatFactsSnapshot or type(self.facts.entries) is not tuple:
            raise TypeError("threat cost recipe requires frozen facts")
        if (any(type(f) is not ThreatFact or type(f.sources) is not tuple
                or not _immutable_primitives((f.server_key, f.visual_track_ids))
                or any(type(s) is not ThreatSourceSample for s in f.sources)
                for f in self.facts.entries)
                or not _immutable_primitives(_source_basis(self.facts))):
            raise TypeError("threat cost recipe facts must contain immutable sample data")
        if (type(self.species) is not tuple or any(type(s) is not MobSpecies for s in self.species)
                or not _immutable_primitives(_species_basis(self.species))):
            raise TypeError("threat cost recipe requires frozen species parameters")
        if (type(self.body_size) is not tuple or len(self.body_size) != 3
                or any(not math.isfinite(v) or v <= 0 for v in self.body_size)
                or self.body_size[0] > 1 or self.body_size[2] > 1 or self.body_size[1] > 3):
            raise ValueError("threat cost recipe requires supported flat body dimensions")

    @property
    def identity(self):
        return self.snapshot_id, self.version

    @property
    def model_basis(self):
        basis = MODEL_VERSION, self.horizon_ticks, self.body_size, _species_basis(self.species)
        return basis if self.ranged_exposure is None else (*basis, self.ranged_exposure)

    @property
    def geometry_coverage(self):
        # Include the original origin and its age projection. Radius matches
        # SpatialRiskBuilder, with another two cells for body/raster neighbors.
        if self.ranged_exposure is not None:
            return self.coverage
        b = list(self.coverage)
        by_type = {s.entity_type: s for s in self.species}
        for fact in self.facts.entries:
            for sample in fact.sources:
                if sample.validity != "valid":
                    continue
                descriptor = by_type.get(sample.entity_type)
                if descriptor is None:
                    continue
                age = sample.age_at(self.facts.decision_ns)/NOMINAL_GAME_TICK_NS
                speed = descriptor.movement_speed_blocks_per_tick
                radius = speed*self.horizon_ticks + age*max(speed, math.hypot(*sample.velocity[::2]))
                for axis, low in ((0, 0), (2, 4)):
                    attack = (sample.size[axis]+PLAYER_SIZE[axis])/2 + descriptor.melee_box_expansion_blocks
                    a = sample.position[axis]
                    z = a + sample.velocity[axis]*age
                    b[low] = min(b[low], math.floor(min(a, z)-radius-attack-2))
                    b[low+1] = max(b[low+1], math.floor(max(a, z)+radius+attack+2))
                b[2] = min(b[2], math.floor(sample.position[1]))
                b[3] = max(b[3], math.floor(sample.position[1]))
        # KnownMapSnapshotBuilder adds two body cells. A taller supported mob
        # needs the remaining body cell copied too.
        b[3] += max(0, math.ceil(self.body_size[1])-2)
        return tuple(b)

    def build(self, world_view: WorldView) -> RouteCostSnapshot:
        return self.build_cached(world_view, {})

    def build_cached(self, world_view: WorldView, cache: dict) -> RouteCostSnapshot:
        """Keep one worker-owned geometry cache, invalidating on its full basis."""
        if self.ranged_exposure is not None:
            eye, damage_per_tick = self.ranged_exposure
            x0, x1, y0, y1, z0, z1 = self.coverage
            rates = tuple(
                arrow_exposure(world_view, eye, (x + .5, y, z + .5), self.body_size[1], damage_per_tick)
                for x in range(x0, x1 + 1) for y in range(y0, y1 + 1) for z in range(z0, z1 + 1)
            )
            basis = RouteCostBasis(self.identity, world_view.session.value, world_view.geometry_revision,
                                  self.facts.version, self.facts.decision_ns, self.coverage,
                                  _source_basis(self.facts), self.model_basis)
            return RouteCostSnapshot(self.snapshot_id, self.version, self.movement_tick,
                self.facts.version, world_view.geometry_revision, self.coverage, rates,
                bytes(len(rates)), basis=basis, exposure_rate=True)
        b = self.geometry_coverage
        bounds = ((b[0], self.coverage[2], b[4]), (b[1], self.coverage[2], b[5]))
        # Detached planning views can copy different known cells at the same
        # global geometry revision. changes_since() alone cannot detect that.
        # Include exactly the support/body knowledge read by FlatGeometryCache;
        # refreshed evidence with unchanged coverage still reuses its skeleton.
        feet_y = self.coverage[2]
        known_coverage = bytes(
            world_view.cell((x, y, z)).knowledge is not CellKnowledge.UNKNOWN
            for x in range(b[0], b[1]+1)
            for z in range(b[4], b[5]+1)
            for y in range(feet_y-1, feet_y+math.ceil(max(self.body_size[1], PLAYER_SIZE[1]))))
        key = (world_view.session.value, world_view.geometry_revision, bounds,
               self.body_size, MODEL_VERSION, known_coverage)
        previous = cache.get("threat-flat-geometry")
        if previous is None or previous[0] != key:
            geometry = FlatGeometryCache(world_view, bounds, body_size=self.body_size)
            cache["threat-flat-geometry"] = key, geometry
        else:
            geometry = previous[1]
            geometry.bind(world_view)
        while not geometry.complete:
            geometry.step(max_nodes=4096, max_ns=2_000_000)
        c = self.coverage
        builder = SpatialRiskBuilder(geometry, self.facts, movement_tick=self.movement_tick,
            snapshot_id=self.snapshot_id, version=self.version,
            coverage=((c[0], c[2], c[4]), (c[1], c[3], c[5])),
            horizon_ticks=self.horizon_ticks, species=self.species)
        while not builder.complete:
            builder.step(max_nodes=4096, max_ns=2_000_000)
        spatial = builder.snapshot()
        basis = RouteCostBasis(self.identity, world_view.session.value,
            world_view.geometry_revision, self.facts.version, self.facts.decision_ns,
            self.coverage, _source_basis(self.facts),
            self.model_basis)
        return RouteCostSnapshot(self.snapshot_id, self.version, self.movement_tick,
            self.facts.version, world_view.geometry_revision, self.coverage,
            spatial.costs, bytes(COST_STATUSES.index(s) for s in spatial.states), basis=basis)


@dataclass(frozen=True, slots=True)
class RouteCostUsability:
    usable: bool
    reasons: tuple[str, ...]


def usable_threat_route_costs(table: RouteCostSnapshot | None,
                            current_facts: ThreatFactsSnapshot, *, world_session: str,
                            geometry_version: int, body_position: tuple[float, float, float],
                            now_ns: int, model_version: str = MODEL_VERSION,
                            model_basis: tuple | None = None) -> RouteCostUsability:
    """Pure selection check; never approves a physical action or a safe route.

    All ages advance from their original projection clocks through queue/build
    latency. Ordinary fact-version/position changes do not assert a linear
    prediction error: the table models a nominal reachable region. Current
    execution still needs the reaction layer's fresh fact and route checks.
    """
    reasons = []
    if table is None:
        return RouteCostUsability(False, ("no_cost_table",))
    basis = table.basis
    if basis is None:
        return RouteCostUsability(False, ("missing_build_basis",))
    if basis.world_session != world_session:
        reasons.append("world_session_changed")
    if basis.geometry_version != geometry_version:
        reasons.append("geometry_changed")
    if table.cell_at(body_position)[1] == "outside_coverage":
        reasons.append("body_outside_coverage")
    elif table.cell_at(body_position)[1] != "computed":
        reasons.append("body_cost_uncomputed")
    if not basis.model_basis or basis.model_basis[0] != model_version:
        reasons.append("model_changed")
    if model_basis is not None and basis.model_basis != model_basis:
        reasons.append("model_parameters_changed")
    if len(basis.source_basis) != 3:
        return RouteCostUsability(False, tuple(reasons + ["unsupported_build_basis"]))
    if now_ns < basis.sampled_at_ns or now_ns < current_facts.decision_ns:
        return RouteCostUsability(False, tuple(reasons + ["clock_before_sample"]))
    if current_facts.version < basis.facts_version:
        reasons.append("facts_version_regressed")
    _, population, entries = basis.source_basis
    if not any(source == "server_aggro" and state == "valid" for source, state, _ in population):
        reasons.append("table_population_unavailable")
    if not any(source == "server_aggro" and state == "valid"
               for source, state, _ in current_facts.source_status):
        reasons.append("current_population_unavailable")
    # Empty populations still have a sampling time and expire on disconnect.
    if now_ns-basis.sampled_at_ns > SERVER_AGGRO_MAX_AGE_NS:
        reasons.append("sample_stale")
    old = dict(entries)
    for identity, samples in entries:
        valid = [s for s in samples if s[4] == "valid"]
        if not valid or not any(s[3]+now_ns-s[2] <= (
                SERVER_AGGRO_MAX_AGE_NS if s[0] == "server_aggro" else POSITION_FRESHNESS_NS)
                for s in valid):
            reasons.append("sample_stale")
    for fact in current_facts.entries:
        if fact.identity not in old:
            reasons.append("new_threat_identity")
            continue
        valid = [s for s in fact.sources if s.validity == "valid" and s.age_at(now_ns) <= (
            SERVER_AGGRO_MAX_AGE_NS if s.source == "server_aggro" else POSITION_FRESHNESS_NS)]
        if not valid:
            reasons.append("current_threat_source_unavailable")
        original = [s for s in old[fact.identity] if s[4] == "valid"]
        sizes = {(round(s[8][3]-s[8][0], 8), round(s[8][4]-s[8][1], 8),
                  round(s[8][5]-s[8][2], 8), s[9]) for s in original}
        if any((*tuple(round(v, 8) for v in s.size), s.entity_type) not in sizes for s in valid):
            reasons.append("threat_body_changed")
    reasons = tuple(dict.fromkeys(reasons))
    return RouteCostUsability(not reasons, reasons)
