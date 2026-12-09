"""Immutable world dependency validation results."""
from __future__ import annotations

from dataclasses import dataclass
from enum import StrEnum

from mc2p.contracts.common import ContractViolation
from mc2p.motion_nav.world_model import BlockPos, _position


class DependencyStatus(StrEnum):
    UNCHANGED = "unchanged"
    CHANGED = "changed"
    HISTORY_INCOMPLETE = "history_incomplete"


@dataclass(frozen=True, slots=True)
class DependencyCheck:
    status: DependencyStatus
    changed_positions: tuple[BlockPos, ...] = ()

    def __post_init__(self) -> None:
        if type(self.status) is not DependencyStatus or type(self.changed_positions) is not tuple:
            raise ContractViolation("dependency check requires immutable typed values")
        for position in self.changed_positions:
            _position(position)
        if self.changed_positions != tuple(sorted(set(self.changed_positions))):
            raise ContractViolation("changed dependencies must be sorted and unique")
        if (self.status is DependencyStatus.CHANGED) != bool(self.changed_positions):
            raise ContractViolation("only changed dependencies carry changed positions")
