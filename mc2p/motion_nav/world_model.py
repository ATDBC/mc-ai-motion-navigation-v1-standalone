"""World-session, time and three-state voxel knowledge for the new motion core."""
from __future__ import annotations

from dataclasses import dataclass, field
from collections import deque
from contextvars import ContextVar
from enum import StrEnum
from functools import wraps
import math
import threading
from typing import TYPE_CHECKING, Iterable, Mapping
import uuid

from mc2p.contracts.common import ContractViolation, require_identifier, require_nonnegative_int

if TYPE_CHECKING:
    from mc2p.motion_nav.physics_adapter import PhysicsWorldBounds
    from mc2p.motion_nav.physics_types import PhysicsRuleset
    from mc2p.motion_nav.prepared_motion import (
        DependencyVersions, SnapshotBorrowResult, WorldSnapshotVersion,
    )
    from mc2p.motion_nav.world_snapshot import DependencyCheck


BlockPos = tuple[int, int, int]
SectionPos = tuple[int, int, int]
WORLD_SECTION_SIZE = 16
DEFAULT_MAX_KNOWN_CELLS = 262_144
DEFAULT_PROTECTION_RADIUS_BLOCKS = 32.0
DEFAULT_MAX_SNAPSHOT_CELLS = 16_384
_EPSILON = 1.0e-9
MIN_BLOCK_COLLISION_Y = 0.0
# Vanilla Minecraft 1.21 collision shapes reach at most 1.5 blocks (fences,
# walls and fence gates).
MAX_BLOCK_COLLISION_Y = 1.5
COLLISION_OWNER_BELOW_REACH_CELLS = 1


def _position(value: BlockPos) -> None:
    if (type(value) is not tuple or len(value) != 3
            or type(value[0]) is not int or type(value[1]) is not int or type(value[2]) is not int):
        raise ContractViolation("block position must be an integer triple")


def block_section(position: BlockPos) -> SectionPos:
    """Return the 16x16x16 section that owns one block position."""
    _position(position)
    return _block_section_from_valid_position(position)


def _block_section_from_valid_position(position: BlockPos) -> SectionPos:
    """Return a section after the caller has validated the block position."""
    x, y, z = position
    return x // WORLD_SECTION_SIZE, y // WORLD_SECTION_SIZE, z // WORLD_SECTION_SIZE


def _section(value: SectionPos) -> None:
    if type(value) is not tuple or len(value) != 3 \
            or any(type(part) is not int for part in value):
        raise ContractViolation("section position must be an integer triple")


def _finite(value: float, name: str) -> None:
    if type(value) not in (int, float) or not math.isfinite(float(value)):
        raise ContractViolation(f"{name} must be finite")


@dataclass(frozen=True, slots=True)
class WorldSessionId:
    value: str

    def __post_init__(self) -> None:
        require_identifier(self.value, "world session id")


@dataclass(frozen=True, slots=True)
class ObservationStamp:
    session: WorldSessionId
    sequence_id: int
    world_tick: int
    controller_clock_id: str
    received_monotonic_ns: int

    def __post_init__(self) -> None:
        if type(self.session) is not WorldSessionId:
            raise ContractViolation("observation stamp requires a world session")
        require_nonnegative_int(self.sequence_id, "observation sequence")
        require_nonnegative_int(self.world_tick, "world tick")
        require_identifier(self.controller_clock_id, "controller clock id")
        require_nonnegative_int(self.received_monotonic_ns, "receipt time")

    @property
    def causal_order(self) -> tuple[int, int]:
        """Order facts inside one world session by controller observation order.

        Minecraft world time can move backward after sleep, server correction or
        an administrator command.  The observation sequence remains monotonic
        for the lifetime of the world session, so it must lead this ordering.
        """
        return self.sequence_id, self.world_tick

    @property
    def world_order(self) -> tuple[int, int]:
        """Compatibility name for the causal observation order."""
        return self.causal_order

    def elapsed_seconds(self, earlier: ObservationStamp) -> float:
        return elapsed_seconds(self, earlier)


@dataclass(frozen=True, slots=True)
class SnapshotMaterializationDiagnostics:
    """Bounded work performed by the most recent snapshot-section commit."""

    requested_sections: int
    dirty_sections_before: int
    selected_sections: int
    materialized_sections: int
    committed_sections: int
    dirty_sections_after: int


@dataclass(frozen=True, slots=True)
class VisualAirEvidence:
    """What part of one visually empty cell was actually exposed."""

    stamp: ObservationStamp
    observer_distance_blocks: float
    lower_region_visible: bool

    def __post_init__(self) -> None:
        if type(self.stamp) is not ObservationStamp:
            raise ContractViolation("visual-air evidence requires an observation stamp")
        _finite(self.observer_distance_blocks, "visual-air observer distance")
        if self.observer_distance_blocks < 0:
            raise ContractViolation("visual-air observer distance must be nonnegative")
        if type(self.lower_region_visible) is not bool:
            raise ContractViolation("visual-air lower-region evidence must be explicit")


def elapsed_seconds(later: ObservationStamp, earlier: ObservationStamp) -> float:
    if type(later) is not ObservationStamp or type(earlier) is not ObservationStamp:
        raise ContractViolation("elapsed time requires observation stamps")
    if later.session != earlier.session:
        raise ContractViolation("cannot subtract time across world sessions")
    if later.controller_clock_id != earlier.controller_clock_id:
        raise ContractViolation("cannot subtract different monotonic clocks")
    if later.received_monotonic_ns < earlier.received_monotonic_ns:
        raise ContractViolation("later observation precedes earlier observation")
    return (later.received_monotonic_ns - earlier.received_monotonic_ns) / 1_000_000_000.0


@dataclass(frozen=True, slots=True)
class Aabb:
    min_x: float
    min_y: float
    min_z: float
    max_x: float
    max_y: float
    max_z: float

    def __post_init__(self) -> None:
        for value in self.as_tuple():
            _finite(value, "AABB coordinate")
        if not (self.min_x < self.max_x and self.min_y < self.max_y and self.min_z < self.max_z):
            raise ContractViolation("AABB must have positive volume")

    def as_tuple(self) -> tuple[float, ...]:
        return self.min_x, self.min_y, self.min_z, self.max_x, self.max_y, self.max_z

    def moved(self, dx: float, dy: float, dz: float) -> Aabb:
        for value in (dx, dy, dz):
            _finite(value, "AABB displacement")
        min_x, min_y, min_z = self.min_x + dx, self.min_y + dy, self.min_z + dz
        max_x, max_y, max_z = self.max_x + dx, self.max_y + dy, self.max_z + dz
        # Translation can still overflow or round distinct endpoints together.
        # The existing constructor supplies the exception for those cases.
        if not (min_x < max_x and min_y < max_y and min_z < max_z
                and math.isfinite(min_x) and math.isfinite(min_y) and math.isfinite(min_z)
                and math.isfinite(max_x) and math.isfinite(max_y) and math.isfinite(max_z)):
            return Aabb(min_x, min_y, min_z, max_x, max_y, max_z)
        box = object.__new__(Aabb)
        object.__setattr__(box, "min_x", min_x)
        object.__setattr__(box, "min_y", min_y)
        object.__setattr__(box, "min_z", min_z)
        object.__setattr__(box, "max_x", max_x)
        object.__setattr__(box, "max_y", max_y)
        object.__setattr__(box, "max_z", max_z)
        return box


_UNIT_BLOCK_BOX = Aabb(0, 0, 0, 1, 1, 1)


@dataclass(frozen=True, slots=True)
class BlockGeometry:
    material_key: str
    collision_kind: str
    boxes: tuple[Aabb, ...] = ()
    fluid: bool = False

    def __post_init__(self) -> None:
        require_identifier(self.material_key, "block material key")
        if self.collision_kind not in {"empty", "full_cube", "boxes", "unsupported"}:
            raise ContractViolation("invalid collision kind")
        if type(self.boxes) is not tuple or any(type(box) is not Aabb for box in self.boxes):
            raise ContractViolation("block boxes must be an immutable AABB tuple")
        if self.collision_kind == "boxes":
            if not self.boxes or tuple(box.as_tuple() for box in self.boxes) != tuple(
                    sorted(set(box.as_tuple() for box in self.boxes))):
                raise ContractViolation("explicit collision boxes must be sorted and unique")
            if any(
                box.min_x < -_EPSILON or box.max_x > 1.0 + _EPSILON
                or box.min_z < -_EPSILON or box.max_z > 1.0 + _EPSILON
                or box.min_y < MIN_BLOCK_COLLISION_Y - _EPSILON
                or box.max_y > MAX_BLOCK_COLLISION_Y + _EPSILON
                for box in self.boxes
            ):
                raise ContractViolation(
                    "block collision boxes exceed the supported vertical neighbor extent"
                )
        elif self.boxes:
            raise ContractViolation("compact collision kinds cannot carry boxes")
        if type(self.fluid) is not bool:
            raise ContractViolation("fluid flag must be boolean")

    @classmethod
    def full_cube(cls, material_key: str, *, fluid: bool = False) -> BlockGeometry:
        return cls(material_key, "full_cube", fluid=fluid)

    @classmethod
    def empty(cls, material_key: str, *, fluid: bool = False) -> BlockGeometry:
        return cls(material_key, "empty", fluid=fluid)

    @classmethod
    def unsupported(cls, material_key: str, *, fluid: bool = False) -> BlockGeometry:
        return cls(material_key, "unsupported", fluid=fluid)

    def world_boxes(self, position: BlockPos) -> tuple[Aabb, ...]:
        _position(position)
        x, y, z = position
        if self.collision_kind == "empty":
            return ()
        if self.collision_kind == "unsupported":
            raise ContractViolation("unsupported_block_collision")
        if self.collision_kind == "full_cube":
            return (_UNIT_BLOCK_BOX.moved(x, y, z),)
        return tuple(box.moved(x, y, z) for box in self.boxes)


class CellKnowledge(StrEnum):
    UNKNOWN = "unknown"
    AIR = "air"
    BLOCK = "block"


@dataclass(frozen=True, slots=True)
class CellFact:
    knowledge: CellKnowledge
    stamp: ObservationStamp | None = None
    block: BlockGeometry | None = None
    visual_air_evidence: VisualAirEvidence | None = None

    def __post_init__(self) -> None:
        if type(self.knowledge) is not CellKnowledge:
            raise ContractViolation("invalid cell knowledge")
        if self.knowledge is CellKnowledge.UNKNOWN:
            if (self.stamp is not None or self.block is not None
                    or self.visual_air_evidence is not None):
                raise ContractViolation("unknown cell cannot carry a fact")
        elif type(self.stamp) is not ObservationStamp:
            raise ContractViolation("known cell requires an observation stamp")
        elif self.knowledge is CellKnowledge.AIR and self.block is not None:
            raise ContractViolation("known air cannot carry block geometry")
        elif self.knowledge is CellKnowledge.BLOCK and type(self.block) is not BlockGeometry:
            raise ContractViolation("known block requires block geometry")
        if (self.visual_air_evidence is not None
                and self.knowledge is not CellKnowledge.AIR):
            raise ContractViolation("only known air can carry visual evidence")
        if (self.visual_air_evidence is not None
                and self.visual_air_evidence.stamp.session != self.stamp.session):
            raise ContractViolation("visual-air evidence belongs to another session")


UNKNOWN_CELL = CellFact(CellKnowledge.UNKNOWN)


@dataclass(frozen=True, slots=True)
class ImmutableWorldSection:
    """One observed section's persistent storage, shared by borrowed versions."""

    position: SectionPos
    facts: tuple[tuple[BlockPos, CellFact], ...]
    dependency_versions: tuple[tuple[BlockPos, int], ...]

    def __post_init__(self) -> None:
        from mc2p.contracts.motion_activation import validate_frozen_value
        validate_frozen_value(self)
        self._validate_structure()

    @classmethod
    def _from_validated_observation(
        cls,
        position: SectionPos,
        facts: tuple[tuple[BlockPos, CellFact], ...],
        dependency_versions: tuple[tuple[BlockPos, int], ...],
    ) -> ImmutableWorldSection:
        """Build from owner-created facts that already ran their constructors.

        The public constructor and the process boundary still validate the
        complete immutable graph.  The world owner only needs to validate the
        section index because every CellFact entered through _apply after its
        own dataclass constructor had checked the nested values.
        """
        value = object.__new__(cls)
        object.__setattr__(value, "position", position)
        object.__setattr__(value, "facts", facts)
        object.__setattr__(value, "dependency_versions", dependency_versions)
        value._validate_structure()
        return value

    def _validate_structure(self) -> None:
        _section(self.position)
        if type(self.facts) is not tuple or type(self.dependency_versions) is not tuple:
            raise ContractViolation("section facts and versions must be immutable")
        positions = tuple(position for position, _ in self.facts)
        if positions != tuple(sorted(set(positions))):
            raise ContractViolation("section facts must be sorted and unique")
        if positions != tuple(position for position, _ in self.dependency_versions):
            raise ContractViolation("section versions must cover its facts")
        for position, fact in self.facts:
            if block_section(position) != self.position or type(fact) is not CellFact:
                raise ContractViolation("snapshot cell does not belong to its declared section")
        for _, number in self.dependency_versions:
            require_nonnegative_int(number, "semantic cell version")


@dataclass(frozen=True, slots=True, weakref_slot=True)
class SnapshotSourceProvenance:
    """Original metadata and section references retained by a borrowed version."""

    token: str
    metadata: tuple[object, ...]
    section_references: tuple[ImmutableWorldSection, ...]


def _snapshot_observation(method):
    """Apply facts and invalidate derived snapshot state under the owner lock.

    Observation never constructs an immutable worker section. Geometry
    changes retire the current cached reference immediately; evidence-only
    refreshes leave the old immutable reference available to old borrowers.
    A later borrow materializes only the dirty sections in its own bounds.
    """
    @wraps(method)
    def apply(self, *args, **kwargs):
        with self._snapshot_version_lock:
            try:
                return method(self, *args, **kwargs)
            finally:
                changed_sections = {
                    block_section(position)
                    for position in self._snapshot_changed_positions
                }
                self._retire_changed_snapshot_sections(changed_sections)
                self._snapshot_changed_positions.clear()
    return apply


class WorldUpdateStatus(StrEnum):
    APPLIED = "applied"
    PARTIAL = "partial"
    CAPACITY_EXHAUSTED = "capacity_exhausted"


@dataclass(frozen=True, slots=True)
class WorldUpdateResult:
    status: WorldUpdateStatus
    applied_count: int
    unchanged_count: int
    rejected_positions: tuple[BlockPos, ...] = ()
    evicted_positions: tuple[BlockPos, ...] = ()

    def __post_init__(self) -> None:
        if type(self.status) is not WorldUpdateStatus:
            raise ContractViolation("world update status must be typed")
        require_nonnegative_int(self.applied_count, "world applied count")
        require_nonnegative_int(self.unchanged_count, "world unchanged count")
        for values, name in (
            (self.rejected_positions, "rejected positions"),
            (self.evicted_positions, "evicted positions"),
        ):
            if type(values) is not tuple:
                raise ContractViolation(f"world {name} must be immutable")
            for position in values:
                _position(position)
        if self.rejected_positions != tuple(sorted(set(self.rejected_positions))):
            raise ContractViolation("world rejected positions must be sorted and unique")
        if self.evicted_positions != tuple(sorted(set(self.evicted_positions))):
            raise ContractViolation("world evicted positions must be sorted and unique")


@dataclass(frozen=True, slots=True)
class WorldView:
    session: WorldSessionId
    geometry_revision: int
    evidence_revision: int
    _owner: WorldKnowledge | None
    _snapshot_facts: dict[BlockPos, CellFact] | None = None
    _section_geometry_revisions: dict[SectionPos, int] | None = None
    _section_evidence_revisions: dict[SectionPos, int] | None = None
    _view_version: int = field(init=False, compare=False, repr=False)
    # Derived results belong to this view; omit them from its value identity.
    _point_queries: dict = field(default_factory=dict, init=False, compare=False, repr=False)

    def __post_init__(self) -> None:
        if sum(source is not None for source in (
                self._owner, self._snapshot_facts)) != 1:
            raise ContractViolation("world view requires exactly one fact source")
        # A manually constructed live view can supply older revision maps.
        # WorldKnowledge.view supplies the current version with its maps.
        object.__setattr__(self, "_view_version", -1)

    def _is_current(self) -> bool:
        return self._owner is None or self._owner._version == self._view_version

    @classmethod
    def detached(cls, session: WorldSessionId, geometry_revision: int,
                 evidence_revision: int,
                 facts: Mapping[BlockPos, CellFact]) -> WorldView:
        if type(session) is not WorldSessionId or not isinstance(facts, Mapping):
            raise ContractViolation("detached world view requires a session and facts")
        copied: dict[BlockPos, CellFact] = {}
        for position, fact in facts.items():
            _position(position)
            if type(fact) is not CellFact:
                raise ContractViolation("detached world fact is invalid")
            if fact.knowledge is not CellKnowledge.UNKNOWN:
                copied[position] = fact
        return cls(session, geometry_revision, evidence_revision, None, copied)

    def cell(self, position: BlockPos) -> CellFact:
        _position(position)
        return self._cell_at_valid_position(position)

    def known_cells(
        self, bounds: tuple[int, int, int, int, int, int],
    ) -> tuple[tuple[BlockPos, CellFact], ...]:
        """Known facts in inclusive (min_x, max_x, min_y, max_y, min_z, max_z).

        Live views validate every intersecting section, including empty ones,
        exactly as a cell read does. Returned facts are immutable values.
        """
        if (type(bounds) is not tuple or len(bounds) != 6
                or any(type(value) is not int for value in bounds)
                or any(bounds[axis] > bounds[axis + 1] for axis in (0, 2, 4))):
            raise ContractViolation("known cell bounds must be an inclusive integer prism")
        min_x, max_x, min_y, max_y, min_z, max_z = bounds
        if self._owner is None:
            assert self._snapshot_facts is not None
            return tuple((position, fact) for position, fact in self._snapshot_facts.items()
                if min_x <= position[0] <= max_x and min_y <= position[1] <= max_y
                and min_z <= position[2] <= max_z and fact.knowledge is not CellKnowledge.UNKNOWN)
        result = []
        for section_x in range(min_x // WORLD_SECTION_SIZE, max_x // WORLD_SECTION_SIZE + 1):
            for section_y in range(min_y // WORLD_SECTION_SIZE, max_y // WORLD_SECTION_SIZE + 1):
                for section_z in range(min_z // WORLD_SECTION_SIZE, max_z // WORLD_SECTION_SIZE + 1):
                    section = section_x, section_y, section_z
                    if self._owner._version != self._view_version:
                        self._validate_section(section)
                    facts = self._owner._sections.get(section)
                    if facts is not None:
                        result.extend((position, fact) for position, fact in facts.items()
                            if min_x <= position[0] <= max_x and min_y <= position[1] <= max_y
                            and min_z <= position[2] <= max_z and fact.knowledge is not CellKnowledge.UNKNOWN)
        return tuple(result)

    def standing_tile_cells(self, x: int, z: int):
        """Known cells in a horizontal section column, over its observed heights."""
        if self._owner is None:
            return self.known_cells((x * WORLD_SECTION_SIZE, (x + 1) * WORLD_SECTION_SIZE - 1,
                -2**31, 2**31 - 1, z * WORLD_SECTION_SIZE, (z + 1) * WORLD_SECTION_SIZE - 1))
        sections = tuple(section for section in self._owner._sections
                         if section[0] == x and section[2] == z)
        self._validate_known_sections(sections)
        return tuple((position, fact) for section in sections
                     for position, fact in self._owner._sections.get(section, {}).items()
                     if fact.knowledge is not CellKnowledge.UNKNOWN)

    def _freeze_columns(self, min_x: int, max_x: int, min_z: int, max_z: int) -> WorldView:
        """Retain immutable facts for a deferred, bounded horizontal query."""
        if self._owner is None:
            return self
        min_x, max_x = min_x // WORLD_SECTION_SIZE, max_x // WORLD_SECTION_SIZE
        min_z, max_z = min_z // WORLD_SECTION_SIZE, max_z // WORLD_SECTION_SIZE
        facts = {}
        for section, cells in self._owner._sections.items():
            x, _, z = section
            if min_x <= x <= max_x and min_z <= z <= max_z:
                self._validate_known_sections((section,))
                facts.update(cells)
        return WorldView(self.session, self.geometry_revision, self.evidence_revision, None, facts)

    def changes_since(self, revision: int) -> tuple[BlockPos, ...] | None:
        """None means the bounded semantic change history is incomplete."""
        if revision == self.geometry_revision:
            return ()
        if self._owner is None:
            return None
        return self._owner.changes_since(revision, through=self.geometry_revision)

    def standing_query(self):
        """Bind a real-fact region query to this view."""
        from mc2p.motion_nav.standing_regions import StandingRegions

        regions = (StandingRegions() if self._owner is None
                   else self._owner._standing_regions)
        return regions.bind_real(self)


    def _cell_at_valid_position(self, position: BlockPos) -> CellFact:
        """Read one already validated position for a per-decision query cache."""
        if self._owner is not None:
            section = _block_section_from_valid_position(position)
            if self._owner._version != self._view_version:
                self._validate_section(section)
            facts = self._owner._sections.get(section)
            return UNKNOWN_CELL if facts is None else facts.get(position, UNKNOWN_CELL)
        assert self._snapshot_facts is not None
        return self._snapshot_facts.get(position, UNKNOWN_CELL)

    def known_horizontal_bounds(self) -> tuple[float, float, float, float] | None:
        """(min_x, max_x, min_z, max_z) enclosing every cell that may carry a fact."""
        if self._owner is None:
            positions, size = self._snapshot_facts or {}, 1
        else:
            positions, size = self._section_geometry_revisions or {}, WORLD_SECTION_SIZE
        if not positions:
            return None
        return (min(p[0] for p in positions) * size, (max(p[0] for p in positions) + 1) * size,
                min(p[2] for p in positions) * size, (max(p[2] for p in positions) + 1) * size)

    def geometry_revisions(
        self, sections: Iterable[SectionPos],
    ) -> tuple[tuple[SectionPos, int], ...]:
        ordered = sorted(set(sections))
        for section in ordered:
            _section(section)
        return self._known_geometry_revisions(ordered)

    def _known_geometry_revisions(self, sections: Iterable[SectionPos]):
        revisions = self._section_geometry_revisions
        if revisions is None:
            return tuple((section, 0) for section in sections)
        return tuple((section, revisions.get(section, 0)) for section in sections)

    def validate_sections(self, sections: Iterable[SectionPos]) -> None:
        """Reject a live snapshot after any requested section changes.

        Batch geometry users call this once before reusing facts derived from
        several cells. Detached snapshots are immutable and need no check.
        """
        if self._owner is None:
            return
        sections = set(sections)
        for section in sections:
            _section(section)
            if self._owner._version != self._view_version:
                self._validate_section(section)

    def _validate_known_sections(self, sections: Iterable[SectionPos]) -> None:
        """Fast path for sections already produced from validated cells."""
        if self._is_current():
            return
        for section in sections:
            self._validate_section(section)

    def _validate_section(self, section: SectionPos) -> None:
        geometry = 0 if self._section_geometry_revisions is None \
            else self._section_geometry_revisions.get(section, 0)
        evidence = 0 if self._section_evidence_revisions is None \
            else self._section_evidence_revisions.get(section, 0)
        if (self._owner._section_geometry_revisions.get(section, 0) != geometry
                or self._owner._section_evidence_revisions.get(section, 0) != evidence):
            raise ContractViolation("world view expired after section changed")

    def set_protection(
        self,
        center: tuple[float, float, float],
        dependencies: tuple[BlockPos, ...],
    ) -> None:
        if self._owner is None:
            raise ContractViolation("detached world view cannot change protection")
        self._owner.set_protection(center, dependencies)


class WorldQueryCache:
    """Reuse facts per decision and exact region points in the world lifetime."""

    _MAX_POINT_QUERY_ENTRIES = 2048
    _proposal_cache: ContextVar[tuple[WorldQueryCache, int] | None] = ContextVar(
        "navigation_proposal_query_cache", default=None,
    )

    @classmethod
    def for_proposal(cls, world: WorldView, observation_sequence: int) -> WorldQueryCache | None:
        active = cls._proposal_cache.get()
        if (active is not None and active[0].world is world
                and active[1] == observation_sequence and world._is_current()):
            return active[0]
        return None

    def __init__(self, world: WorldView) -> None:
        if type(world) is not WorldView:
            raise ContractViolation("world query cache requires a world view")
        self.world = world
        self._facts: dict[BlockPos, CellFact] = {}
        self._boxes: dict[BlockPos, tuple[Aabb, ...]] = {}
        self._standing_query = None
        self._track_region_reads = None
        self._region_sections: set[SectionPos] = set()

    def standing_query(self):
        if self._standing_query is None:
            self._standing_query = self.world.standing_query()
        return self._standing_query

    def record_dependencies(self, positions: Iterable[BlockPos]) -> None:
        """Record facts already read by region masks on a tracked cache."""
        if self.world._owner is not None:
            sections = {tuple(part // WORLD_SECTION_SIZE for part in position)
                        for position in positions}
            self.world.validate_sections(sections)
            self._region_sections.update(sections)
        if self._track_region_reads is not None:
            self._track_region_reads(positions)

    def cell(self, position: BlockPos) -> CellFact:
        cached = self._facts.get(position)
        if cached is not None:
            return cached
        _position(position)
        fact = self.world._cell_at_valid_position(position)
        self._facts[position] = fact
        return fact

    def collision_boxes(self, position: BlockPos) -> tuple[Aabb, ...]:
        cached = self._boxes.get(position)
        if cached is not None:
            return cached
        fact = self.cell(position)
        boxes = () if fact.block is None else fact.block.world_boxes(position)
        self._boxes[position] = boxes
        return boxes

    def point_result(self, key):
        """Reuse a point result only while its dependency sections still match."""
        entry = self.world._point_queries.get(key)
        if entry is not None:
            sections, _, result = entry
            self.world._validate_known_sections(sections)
            return result
        owner = self.world._owner
        if owner is None:
            return None
        entry = owner._point_queries.get(key)
        if entry is None:
            return None
        sections, revisions, result = entry
        # Validate the current view on every reuse, including evidence refreshes.
        self.world._validate_known_sections(sections)
        if self.world._known_geometry_revisions(sections) != revisions:
            return None
        self._remember_point(self.world._point_queries, key, entry)
        return result

    def store_point_result(self, key, result, *, read_positions: Iterable[BlockPos] = ()) -> None:
        """Remember a complete point result and its dependency section revisions."""
        sections = {
            tuple(part // WORLD_SECTION_SIZE for part in position)
            for positions in (result.dependencies, read_positions)
            for position in positions
        }
        ordered = tuple(sorted(sections))
        self.world.validate_sections(ordered)
        for section in ordered:  # Detached views still validate geometry revision keys.
            _section(section)
        self._store_point_sections(key, result, ordered)

    def _store_point_result(self, key, result, *, read_positions: Iterable[BlockPos] = ()) -> None:
        sections = {_block_section_from_valid_position(p) for p in result.dependencies}
        sections.update(_block_section_from_valid_position(p) for p in read_positions)
        ordered = tuple(sorted(sections))
        self.world._validate_known_sections(ordered)
        self._store_point_sections(key, result, ordered)

    def _store_point_sections(self, key, result, ordered: tuple[SectionPos, ...]) -> None:
        entry = (ordered, self.world._known_geometry_revisions(ordered), result)
        self._remember_point(self.world._point_queries, key, entry)
        if self.world._owner is not None:
            self._remember_point(self.world._owner._point_queries, key, entry)

    @classmethod
    def _remember_point(cls, cache, key, entry) -> None:
        if len(cache) >= cls._MAX_POINT_QUERY_ENTRIES:
            cache.clear()
        cache[key] = entry

    @property
    def touched_cells(self) -> tuple[BlockPos, ...]:
        return tuple(sorted(self._facts))

    def validate_for(self, world: WorldView) -> None:
        if world is not self.world:
            raise ContractViolation("query cache belongs to another world view")
        if world._is_current():
            return
        world._validate_known_sections(
            {_block_section_from_valid_position(p) for p in self._facts} | self._region_sections
        )


class WorldKnowledge:
    """Single owner of semantic cell facts for one world session."""

    def __init__(
        self,
        session: WorldSessionId,
        *,
        max_known_cells: int = DEFAULT_MAX_KNOWN_CELLS,
        protection_radius_blocks: float = DEFAULT_PROTECTION_RADIUS_BLOCKS,
        max_snapshot_cells: int = DEFAULT_MAX_SNAPSHOT_CELLS,
    ) -> None:
        if type(session) is not WorldSessionId:
            raise ContractViolation("world knowledge requires a session")
        if type(max_known_cells) is not int or max_known_cells < 1:
            raise ContractViolation("world knowledge capacity must be positive")
        _finite(protection_radius_blocks, "world protection radius")
        if protection_radius_blocks < 0:
            raise ContractViolation("world protection radius must be nonnegative")
        if type(max_snapshot_cells) is not int or max_snapshot_cells < 1:
            raise ContractViolation("snapshot capacity must be a positive integer")
        if max_snapshot_cells > DEFAULT_MAX_SNAPSHOT_CELLS:
            raise ContractViolation("snapshot capacity exceeds the cell limit")
        self.session = session
        self._max_known_cells = max_known_cells
        self._max_tombstones = max_known_cells
        self._protection_radius_blocks = float(protection_radius_blocks)
        self._sections: dict[SectionPos, dict[BlockPos, CellFact]] = {}
        self._known_cell_count = 0
        # Bounded derived geometry; this existing world owner sets its lifetime.
        self._point_queries: dict = {}
        from mc2p.motion_nav.standing_regions import StandingRegions
        self._standing_regions = StandingRegions()
        self._invalidated_at: dict[BlockPos, ObservationStamp] = {}
        self._geometry_revision = 0
        self._geometry_changes: deque[tuple[int, BlockPos]] = deque()
        self._changes_complete_after = 0
        self._evidence_revision = 0
        self._version = 0
        self._section_geometry_revisions: dict[SectionPos, int] = {}
        self._section_evidence_revisions: dict[SectionPos, int] = {}
        self._section_last_order: dict[SectionPos, tuple[int, int]] = {}
        self._protection_center: tuple[float, float, float] | None = None
        self._protected_dependency_sections: frozenset[SectionPos] = frozenset()
        self._snapshot_version_lock = threading.RLock()
        self._snapshot_sections: dict[SectionPos, ImmutableWorldSection] = {}
        self._snapshot_dirty_sections: set[SectionPos] = set()
        self._snapshot_dirty_positions: dict[SectionPos, set[BlockPos]] = {}
        self._snapshot_changed_positions: set[BlockPos] = set()
        self._cell_semantic_versions: dict[BlockPos, int] = {}
        self._snapshot_epoch = uuid.uuid4().int << 64
        self._snapshot_local_revision = 0
        self._max_snapshot_cells = max_snapshot_cells
        self._snapshot_materialization_diagnostics = \
            SnapshotMaterializationDiagnostics(0, 0, 0, 0, 0, 0)

    @property
    def known_cell_count(self) -> int:
        return self._known_cell_count

    def changes_since(self, revision: int, *, through: int | None = None) -> tuple[BlockPos, ...] | None:
        require_nonnegative_int(revision, "world change cursor")
        if revision < self._changes_complete_after:
            return None
        end = self._geometry_revision if through is None else through
        return tuple(sorted({position for number, position in self._geometry_changes
                             if revision < number <= end}))

    def _record_geometry_changes(self, positions: Iterable[BlockPos]) -> None:
        for position in positions:
            if len(self._geometry_changes) >= 4096:
                revision, old_position = self._geometry_changes.popleft()
                self._changes_complete_after = max(self._changes_complete_after, revision)
                if (self._cell_semantic_versions.get(old_position) == revision
                        and self._cell(old_position) is UNKNOWN_CELL):
                    self._cell_semantic_versions.pop(old_position, None)
            self._geometry_changes.append((self._geometry_revision, position))
            self._cell_semantic_versions[position] = self._geometry_revision
            section = block_section(position)
            self._snapshot_dirty_sections.add(section)
            self._snapshot_dirty_positions.setdefault(section, set()).add(position)
            self._snapshot_changed_positions.add(position)

    @property
    def section_count(self) -> int:
        return len(self._sections)

    @property
    def tombstone_count(self) -> int:
        return len(self._invalidated_at)

    @property
    def metadata_section_count(self) -> int:
        """Number of sections retained by facts, revisions, or tombstones."""
        return len(
            set(self._sections)
            | set(self._section_last_order)
            | set(self._section_geometry_revisions)
            | set(self._section_evidence_revisions)
        )

    @property
    def snapshot_materialization_diagnostics(
        self,
    ) -> SnapshotMaterializationDiagnostics:
        return self._snapshot_materialization_diagnostics

    def section_geometry_revision(self, section: SectionPos) -> int:
        _section(section)
        return self._section_geometry_revisions.get(section, 0)

    def section_evidence_revision(self, section: SectionPos) -> int:
        _section(section)
        return self._section_evidence_revisions.get(section, 0)

    def set_protection(
        self,
        center: tuple[float, float, float],
        dependencies: tuple[BlockPos, ...],
    ) -> None:
        self.set_protection_center(center)
        self.set_protected_dependencies(dependencies)

    def set_protection_center(self, center: tuple[float, float, float]) -> None:
        if (type(center) is not tuple or len(center) != 3
                or any(type(value) not in (int, float)
                       or not math.isfinite(float(value)) for value in center)):
            raise ContractViolation("world protection center must be a finite triple")
        self._protection_center = tuple(float(value) for value in center)

    def set_protected_dependencies(
        self, dependencies: tuple[BlockPos, ...],
    ) -> None:
        if type(dependencies) is not tuple:
            raise ContractViolation("world protection dependencies must be immutable")
        for position in dependencies:
            _position(position)
        self._protected_dependency_sections = frozenset(
            block_section(position) for position in dependencies
        )

    def _stamp(self, value: ObservationStamp) -> None:
        if type(value) is not ObservationStamp or value.session != self.session:
            raise ContractViolation("world fact belongs to another session")

    def observe_blocks(self, stamp: ObservationStamp,
                       blocks: Mapping[BlockPos, BlockGeometry]) -> WorldUpdateResult:
        result, _ = self.observe_blocks_with_changes(stamp, blocks)
        return result

    @_snapshot_observation
    def observe_blocks_with_changes(
        self,
        stamp: ObservationStamp,
        blocks: Mapping[BlockPos, BlockGeometry],
    ) -> tuple[WorldUpdateResult, tuple[BlockPos, ...]]:
        """Apply one block batch and report cells whose geometry changed."""
        self._stamp(stamp)
        if not isinstance(blocks, Mapping):
            raise ContractViolation("visible blocks must be a mapping")
        results = []
        changed = []
        evicted: set[BlockPos] = set()
        for position in sorted(blocks):
            _position(position)
            section_position = block_section(position)
            geometry = blocks[position]
            if type(geometry) is not BlockGeometry:
                raise ContractViolation("visible block requires geometry")
            section = self._sections.get(section_position)
            existing = (
                UNKNOWN_CELL if section is None
                else section.get(position, UNKNOWN_CELL)
            )
            semantic_changed = (
                existing is UNKNOWN_CELL
                or existing.knowledge is not CellKnowledge.BLOCK
                or (existing.block is not geometry and existing.block != geometry)
            )
            outcome, removed = self._apply(
                position, CellFact(CellKnowledge.BLOCK, stamp, geometry),
                existing=existing, section_position=section_position,
            )
            results.append((position, outcome))
            if outcome == "applied" and semantic_changed:
                changed.append(position)
            evicted.update(removed)
        return self._update_result(results, evicted), tuple(changed)

    @_snapshot_observation
    def confirm_air(
        self, stamp: ObservationStamp, positions: tuple[BlockPos, ...],
        visual_evidence: Mapping[BlockPos, VisualAirEvidence] | None = None,
    ) -> WorldUpdateResult:
        self._stamp(stamp)
        if type(positions) is not tuple:
            raise ContractViolation("confirmed air must be an immutable position tuple")
        if visual_evidence is None:
            visual_evidence = {}
        if not isinstance(visual_evidence, Mapping):
            raise ContractViolation("visual-air evidence must be a mapping")
        position_set = set(positions)
        for position, evidence in visual_evidence.items():
            _position(position)
            if (position not in position_set
                    or type(evidence) is not VisualAirEvidence
                    or evidence.stamp.session != self.session):
                raise ContractViolation("visual-air evidence does not match confirmed air")
        results = []
        evicted: set[BlockPos] = set()
        for position in sorted(position_set):
            _position(position)
            evidence = visual_evidence.get(position)
            if evidence is None:
                existing = self._cell(position)
                if (existing.knowledge is CellKnowledge.AIR
                        and existing.visual_air_evidence is not None):
                    evidence = existing.visual_air_evidence
            outcome, removed = self._apply(
                position, CellFact(
                    CellKnowledge.AIR, stamp,
                    visual_air_evidence=evidence,
                ),
            )
            results.append((position, outcome))
            evicted.update(removed)
        return self._update_result(results, evicted)

    @staticmethod
    def _update_result(
        results: list[tuple[BlockPos, str]], evicted: set[BlockPos],
    ) -> WorldUpdateResult:
        applied = sum(outcome == "applied" for _, outcome in results)
        unchanged = sum(outcome == "unchanged" for _, outcome in results)
        rejected = tuple(sorted(
            position for position, outcome in results if outcome == "rejected"
        ))
        status = (
            WorldUpdateStatus.APPLIED if not rejected
            else WorldUpdateStatus.PARTIAL if applied or unchanged
            else WorldUpdateStatus.CAPACITY_EXHAUSTED
        )
        return WorldUpdateResult(
            status, applied, unchanged, rejected, tuple(sorted(evicted)),
        )

    def _cell(self, position: BlockPos) -> CellFact:
        section = self._sections.get(block_section(position))
        return UNKNOWN_CELL if section is None else section.get(position, UNKNOWN_CELL)

    def _apply(
        self,
        position: BlockPos,
        incoming: CellFact,
        *,
        existing: CellFact | None = None,
        section_position: SectionPos | None = None,
    ) -> tuple[str, tuple[BlockPos, ...]]:
        assert incoming.stamp is not None
        if section_position is None:
            section_position = block_section(position)
        if existing is None:
            existing = self._cell(position)
        invalidated = self._invalidated_at.get(position)
        if invalidated is not None:
            if incoming.stamp.causal_order <= invalidated.causal_order:
                return "unchanged", ()
            del self._invalidated_at[position]
        if existing is UNKNOWN_CELL:
            existing = None
        if existing is not None:
            assert existing.stamp is not None
            if incoming.stamp.causal_order < existing.stamp.causal_order:
                return "unchanged", ()
            if (incoming.stamp.causal_order == existing.stamp.causal_order
                    and existing.knowledge is CellKnowledge.BLOCK
                    and incoming.knowledge is CellKnowledge.AIR):
                return "unchanged", ()
            if incoming.stamp.causal_order == existing.stamp.causal_order and existing == incoming:
                return "unchanged", ()
        evicted: tuple[BlockPos, ...] = ()
        if existing is None and self._known_cell_count >= self._max_known_cells:
            evicted = self._evict_one_section()
            if not evicted:
                return "rejected", ()
        semantic_changed = (
            existing is None
            or existing.knowledge is not incoming.knowledge
            or (existing.block is not incoming.block
                and existing.block != incoming.block)
        )
        section = self._sections.setdefault(section_position, {})
        section[position] = incoming
        if existing is None:
            self._known_cell_count += 1
        previous_order = self._section_last_order.get(section_position)
        if previous_order is None or incoming.stamp.causal_order > previous_order:
            self._section_last_order[section_position] = incoming.stamp.causal_order
        self._evidence_revision += 1
        self._version += 1
        self._section_evidence_revisions[section_position] = self._evidence_revision
        self._snapshot_dirty_sections.add(section_position)
        self._snapshot_dirty_positions.setdefault(section_position, set()).add(position)
        if semantic_changed:
            self._geometry_revision += 1
            self._record_geometry_changes((position,))
            self._section_geometry_revisions[section_position] = self._geometry_revision
            self._standing_regions.update_cell(position, incoming)
        return "applied", evicted

    def _section_is_protected(self, section: SectionPos) -> bool:
        if section in self._protected_dependency_sections:
            return True
        if self._protection_center is None:
            return False
        squared = 0.0
        for section_part, center_part in zip(section, self._protection_center):
            minimum = section_part * WORLD_SECTION_SIZE
            maximum = minimum + WORLD_SECTION_SIZE
            if center_part < minimum:
                squared += (minimum - center_part) ** 2
            elif center_part > maximum:
                squared += (center_part - maximum) ** 2
        return squared <= self._protection_radius_blocks ** 2

    def _evict_one_section(self) -> tuple[BlockPos, ...]:
        candidates = [
            section for section in self._sections
            if not self._section_is_protected(section)
        ]
        if not candidates:
            return ()
        selected = min(
            candidates,
            key=lambda section: (self._section_last_order.get(section, (-1, -1)), section),
        )
        removed = tuple(sorted(self._sections.pop(selected)))
        self._standing_regions.tiles.pop((selected[0], selected[2]), None)
        self._known_cell_count -= len(removed)
        for position in tuple(self._invalidated_at):
            if block_section(position) == selected:
                del self._invalidated_at[position]
        self._section_last_order.pop(selected, None)
        self._geometry_revision += 1
        self._record_geometry_changes(removed)
        self._evidence_revision += 1
        self._version += 1
        # A removed section returns to revision zero.  A future observation
        # receives the newer global revision, so old live views cannot become
        # accidentally valid again while per-section metadata remains bounded.
        self._section_geometry_revisions.pop(selected, None)
        self._section_evidence_revisions.pop(selected, None)
        return removed

    @_snapshot_observation
    def invalidate(self, stamp: ObservationStamp, positions: tuple[BlockPos, ...]) -> None:
        """Apply a world-change tombstone so delayed facts cannot restore old geometry."""
        self._stamp(stamp)
        if type(positions) is not tuple:
            raise ContractViolation("world invalidation must be an immutable position tuple")
        for position in sorted(set(positions)):
            _position(position)
            tombstone = self._invalidated_at.get(position)
            if tombstone is not None and tombstone.causal_order >= stamp.causal_order:
                continue
            existing = self._cell(position)
            if existing is UNKNOWN_CELL:
                existing = None
            if (existing is not None and existing.stamp is not None
                    and existing.stamp.causal_order > stamp.causal_order):
                continue
            self._invalidated_at[position] = stamp
            section_position = block_section(position)
            previous_order = self._section_last_order.get(section_position)
            if previous_order is None or stamp.causal_order > previous_order:
                self._section_last_order[section_position] = stamp.causal_order
            if existing is not None:
                section = self._sections[section_position]
                del section[position]
                self._known_cell_count -= 1
                if not section:
                    del self._sections[section_position]
                    self._section_last_order.pop(section_position, None)
                self._geometry_revision += 1
                self._record_geometry_changes((position,))
                self._section_geometry_revisions[section_position] = \
                    self._geometry_revision
                self._standing_regions.update_cell(position, UNKNOWN_CELL)
            self._evidence_revision += 1
            self._version += 1
            self._section_evidence_revisions[section_position] = \
                self._evidence_revision
        self._prune_tombstones()

    def _commit_snapshot_sections(
        self, sections: set[SectionPos],
    ) -> None:
        if type(sections) is not set:
            raise ContractViolation("snapshot materialization requires an explicit section set")
        for section in sections:
            _section(section)
        dirty_sections_before = len(self._snapshot_dirty_sections)
        selected = self._snapshot_dirty_sections.intersection(sections)
        materialized_sections = 0
        for position in selected:
            cells = self._sections.get(position)
            if not cells:
                self._snapshot_sections.pop(position, None)
                self._snapshot_dirty_positions.pop(position, None)
                continue
            previous = self._snapshot_sections.get(position)
            dirty = self._snapshot_dirty_positions.get(position, set())
            if (previous is not None and len(previous.facts) == len(cells)
                    and all(cell in cells for cell, _ in previous.facts)):
                # Evidence refreshes preserve cell membership and semantic
                # versions. Reuse every unchanged pair and the complete
                # dependency tuple, so a one-cell stamp refresh does not
                # allocate thousands of short-lived tracked tuples.
                facts = tuple(
                    (pair[0], cells[pair[0]]) if pair[0] in dirty else pair
                    for pair in previous.facts
                )
                versions = previous.dependency_versions
            else:
                facts = tuple(sorted(cells.items()))
                versions = tuple(
                    (cell, self._snapshot_epoch + self._cell_semantic_versions[cell])
                    for cell, _ in facts
                )
            self._snapshot_sections[position] = \
                ImmutableWorldSection._from_validated_observation(position, facts, versions)
            materialized_sections += 1
        self._snapshot_dirty_sections.difference_update(selected)
        for position in selected:
            self._snapshot_dirty_positions.pop(position, None)
        self._snapshot_materialization_diagnostics = SnapshotMaterializationDiagnostics(
            requested_sections=len(sections),
            dirty_sections_before=dirty_sections_before,
            selected_sections=len(selected),
            materialized_sections=materialized_sections,
            committed_sections=len(selected),
            dirty_sections_after=len(self._snapshot_dirty_sections),
        )

    def _retire_changed_snapshot_sections(
        self, sections: set[SectionPos],
    ) -> None:
        """Retire stale cache entries without materializing replacements."""
        for section in sections:
            self._snapshot_sections.pop(section, None)
            # Once the immutable base is gone, the next borrow performs a
            # complete section build. Per-cell evidence deltas are no longer
            # useful and must not accumulate removed positions.
            self._snapshot_dirty_positions.pop(section, None)
            if self._sections.get(section):
                self._snapshot_dirty_sections.add(section)
            else:
                # Empty and evicted sections have no immutable payload to
                # build. Keeping their marker would make the pending set grow
                # independently of the live-world capacity.
                self._snapshot_dirty_sections.discard(section)


    def dependency_versions(self, positions: tuple[BlockPos, ...]) -> DependencyVersions:
        if type(positions) is not tuple:
            raise ContractViolation("dependency positions must be immutable")
        for position in positions:
            _position(position)
        with self._snapshot_version_lock:
            return tuple((position, self._snapshot_epoch + self._cell_semantic_versions.get(
                position, self._geometry_revision)) for position in sorted(set(positions)))

    def dependency_changes(self, versions: DependencyVersions) -> DependencyCheck:
        from mc2p.motion_nav.world_snapshot import DependencyCheck, DependencyStatus
        if type(versions) is not tuple:
            raise ContractViolation("dependency versions must be immutable")
        changed = []
        incomplete = False
        with self._snapshot_version_lock:
            positions = tuple(position for position, _ in versions)
            if positions != tuple(sorted(set(positions))):
                raise ContractViolation("dependency positions must be sorted and unique")
            for position, version in versions:
                _position(position)
                require_nonnegative_int(version, "semantic cell version")
                revision = version - self._snapshot_epoch
                if not 0 <= revision <= self._geometry_revision:
                    changed.append(position)
                    continue
                current = self._cell_semantic_versions.get(position)
                if current is not None:
                    if current != revision:
                        changed.append(position)
                elif revision < self._changes_complete_after:
                    incomplete = True
                elif any(number > revision and cell == position
                         for number, cell in self._geometry_changes):
                    changed.append(position)
        status = (DependencyStatus.CHANGED if changed else
                  DependencyStatus.HISTORY_INCOMPLETE if incomplete else DependencyStatus.UNCHANGED)
        return DependencyCheck(status, tuple(changed))

    def borrow_snapshot_version(self, bounds: PhysicsWorldBounds, *,
                                ruleset: PhysicsRuleset) -> WorldSnapshotVersion | None:
        """Preserve the original optional-version API for existing callers."""
        return self.try_borrow_snapshot_version(bounds, ruleset=ruleset).version

    def try_borrow_snapshot_version(self, bounds: PhysicsWorldBounds, *,
                                    ruleset: PhysicsRuleset) -> SnapshotBorrowResult:
        from mc2p.motion_nav.physics_adapter import PhysicsWorldBounds
        from mc2p.motion_nav.physics_types import PhysicsRuleset
        from mc2p.motion_nav.prepared_motion import (
            SnapshotBorrowResult, SnapshotBorrowStatus, WorldSnapshotVersion,
        )
        if type(bounds) is not PhysicsWorldBounds or type(ruleset) is not PhysicsRuleset:
            raise ContractViolation("snapshot borrowing requires bounds and ruleset")
        size = ((bounds.max_x - bounds.min_x + 1) * (bounds.max_y - bounds.min_y + 1)
                * (bounds.max_z - bounds.min_z + 1))
        if size > self._max_snapshot_cells:
            return SnapshotBorrowResult(SnapshotBorrowStatus.CAPACITY)
        if not self._snapshot_version_lock.acquire(False):
            return SnapshotBorrowResult(SnapshotBorrowStatus.BUSY)
        try:
            requested_sections = {
                (x, y, z)
                for x in range(bounds.min_x // WORLD_SECTION_SIZE,
                               bounds.max_x // WORLD_SECTION_SIZE + 1)
                for y in range(bounds.min_y // WORLD_SECTION_SIZE,
                               bounds.max_y // WORLD_SECTION_SIZE + 1)
                for z in range(bounds.min_z // WORLD_SECTION_SIZE,
                               bounds.max_z // WORLD_SECTION_SIZE + 1)
            }
            # Build current immutable payloads only for this request. Dirty
            # sections elsewhere remain pending for their own future borrow.
            self._commit_snapshot_sections(requested_sections)
            references = tuple(
                self._snapshot_sections[position]
                for position in sorted(requested_sections)
                if position in self._snapshot_sections
            )
            self._snapshot_local_revision += 1
            metadata = (self.session.value, self._geometry_revision, self._evidence_revision,
                        self._snapshot_epoch + self._snapshot_local_revision,
                        Aabb(bounds.min_x, bounds.min_y, bounds.min_z,
                             bounds.max_x + 1, bounds.max_y + 1, bounds.max_z + 1), ruleset)
            source = SnapshotSourceProvenance(uuid.uuid4().hex, metadata, references)
            return SnapshotBorrowResult(SnapshotBorrowStatus.READY,
                                       WorldSnapshotVersion(*metadata, references, source))
        finally:
            self._snapshot_version_lock.release()


    def _prune_tombstones(self) -> None:
        while len(self._invalidated_at) > self._max_tombstones:
            candidates = sorted(
                self._invalidated_at,
                key=lambda position: (
                    self._section_is_protected(block_section(position)),
                    self._invalidated_at[position].causal_order,
                    position,
                ),
            )
            selected = candidates[0]
            section = block_section(selected)
            del self._invalidated_at[selected]
            has_fact = section in self._sections
            has_tombstone = any(
                block_section(position) == section
                for position in self._invalidated_at
            )
            if not has_fact and not has_tombstone:
                self._section_last_order.pop(section, None)
                self._section_geometry_revisions.pop(section, None)
                self._section_evidence_revisions.pop(section, None)
                self._version += 1

    def view(self) -> WorldView:
        version = self._version
        view = WorldView(
            self.session, self._geometry_revision, self._evidence_revision, self,
            _section_geometry_revisions=dict(self._section_geometry_revisions),
            _section_evidence_revisions=dict(self._section_evidence_revisions),
        )
        object.__setattr__(view, "_view_version", version)
        return view
