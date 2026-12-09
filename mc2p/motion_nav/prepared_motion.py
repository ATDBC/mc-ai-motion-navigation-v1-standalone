"""Immutable borrowed world versions and bounded motion resource close results."""
from __future__ import annotations

from dataclasses import dataclass
from enum import StrEnum
from typing import TypeAlias

from mc2p.contracts.common import ContractViolation, require_identifier, require_nonnegative_int
from mc2p.contracts.motion_activation import validate_frozen_value
from mc2p.motion_nav.physics_types import PhysicsRuleset
from mc2p.motion_nav.world_model import (
    Aabb, BlockPos, ImmutableWorldSection, SnapshotSourceProvenance,
)


DependencyVersions: TypeAlias = tuple[tuple[BlockPos, int], ...]
SectionReferences: TypeAlias = tuple[ImmutableWorldSection, ...]
MAXIMUM_PREPARED_ID_UTF8_BYTES = 128


def _ids(value: object, *names: str) -> None:
    for name in names:
        identifier = getattr(value, name)
        if type(identifier) is not str or not identifier:
            raise ContractViolation(f"{name} must be a non-empty identifier")
        try:
            encoded = identifier.encode("utf-8")
        except UnicodeEncodeError as error:
            raise ContractViolation(f"{name} must have a valid UTF-8 encoding") from error
        if len(encoded) > MAXIMUM_PREPARED_ID_UTF8_BYTES:
            raise ContractViolation(f"{name} exceeds 128 UTF-8 bytes")
        require_identifier(identifier, name)


def _nonnegative(value: object, *names: str) -> None:
    for name in names:
        require_nonnegative_int(getattr(value, name), name)


@dataclass(frozen=True, slots=True)
class WorldSnapshotVersion:
    world_session_id: str
    geometry_revision: int
    evidence_revision: int
    local_revision: int
    bounds: Aabb
    ruleset: PhysicsRuleset
    section_references: SectionReferences
    source_provenance: SnapshotSourceProvenance | None = None

    def __post_init__(self) -> None:
        _ids(self, "world_session_id")
        _nonnegative(self, "geometry_revision", "evidence_revision", "local_revision")
        if self.source_provenance is not None and type(self.source_provenance) is not SnapshotSourceProvenance:
            raise ContractViolation("borrowed snapshot requires typed source provenance")
        if type(self.bounds) is not Aabb or type(self.ruleset) is not PhysicsRuleset:
            raise ContractViolation("borrowed snapshot requires immutable bounds and ruleset")
        if (type(self.section_references) is not tuple
                or any(type(section) is not ImmutableWorldSection for section in self.section_references)):
            raise ContractViolation("borrowed snapshot requires immutable section references")
        # Each section was checked when observation committed it. Borrowing must
        # not walk or flatten its fact graph again.
        sections = tuple(section.position for section in self.section_references)
        if sections != tuple(sorted(set(sections))):
            raise ContractViolation("snapshot section references must be ordered and unique")


class SnapshotBorrowStatus(StrEnum):
    READY = "ready"
    BUSY = "busy"
    CAPACITY = "capacity"


@dataclass(frozen=True, slots=True)
class SnapshotBorrowResult:
    status: SnapshotBorrowStatus
    version: WorldSnapshotVersion | None = None

    def __post_init__(self) -> None:
        if (type(self.status) is not SnapshotBorrowStatus
                or self.version is not None and type(self.version) is not WorldSnapshotVersion):
            raise ContractViolation("snapshot borrow requires a typed status and version")
        if (self.status is SnapshotBorrowStatus.READY) != (self.version is not None):
            raise ContractViolation("only a ready snapshot borrow carries a version")


@dataclass(frozen=True, slots=True)
class MotionCloseReport:
    """Actual resource state after one bounded close attempt."""
    worker_exit_code: int | None = None
    live_workers: int = 0
    live_receivers: int = 0
    live_queue_feeders: int = 0
    expected_close_feeder_errors: int = 0
    unexpected_feeder_errors: int = 0
    unfinished_computations: int = 0
    timed_out: bool = False

    def __post_init__(self) -> None:
        validate_frozen_value(self)
        _nonnegative(self, "live_workers", "live_receivers", "live_queue_feeders",
                     "expected_close_feeder_errors", "unexpected_feeder_errors",
                     "unfinished_computations")

    @property
    def fully_released(self) -> bool:
        return not any((self.live_workers, self.live_receivers,
                        self.live_queue_feeders, self.unfinished_computations))
