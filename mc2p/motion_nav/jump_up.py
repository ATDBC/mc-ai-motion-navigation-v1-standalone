"""Calibrated adjacent one-block JumpUp capability and observed-state executor."""
from __future__ import annotations

from dataclasses import dataclass, field
import json
import math
from pathlib import Path

from mc2p.contracts.common import ContractViolation, require_identifier
from mc2p.motion_nav.block_motion_traits import (
    BlockMotionCatalog, unsupported_motion_cells,
)
from mc2p.motion_nav.environment_identity import MotionEnvironmentIdentity
from mc2p.motion_nav.geometry import QueryStatus, occupied_cells_for_sweep, query_support, sweep
from mc2p.motion_nav.movement_transition import MovementTransition, ResourceChange
from mc2p.motion_nav.world_model import Aabb, BlockPos, WorldView


JumpNodeId = tuple[int, int, int]


def _finite(value: float, name: str) -> float:
    if type(value) not in (int, float) or not math.isfinite(float(value)):
        raise ContractViolation(f"{name} must be finite")
    return float(value)


def _node(value: JumpNodeId, name: str) -> None:
    if type(value) is not tuple or len(value) != 3 or any(type(item) is not int for item in value):
        raise ContractViolation(f"{name} must be an integer triple")


@dataclass(frozen=True, slots=True)
class JumpUpProfile:
    profile_id: str
    minecraft_version: str
    tick_seconds: float
    support_materials: frozenset[str]
    maximum_entry_speed_blocks_per_second: float
    entry_center_tolerance_blocks: float
    maximum_forward_offset_blocks: float
    maximum_backward_offset_blocks: float
    maximum_lateral_offset_blocks: float
    maximum_yaw_error_degrees: float
    horizontal_safety_margin_blocks: float
    reference_positions: tuple[tuple[float, float, float], ...]
    landing_level_tolerance_blocks: float
    maximum_exit_speed_blocks_per_second: float
    cost_seconds: float
    environment_id: str = "legacy-unbound"
    ground_model_id: str | None = None
    motion_catalog: BlockMotionCatalog | None = field(default=None, repr=False, compare=False)

    def __post_init__(self) -> None:
        require_identifier(self.profile_id, "JumpUp profile id")
        require_identifier(self.environment_id, "JumpUp environment id")
        if self.ground_model_id is not None:
            require_identifier(self.ground_model_id, "JumpUp ground model id")
        if self.motion_catalog is not None and type(self.motion_catalog) is not BlockMotionCatalog:
            raise ContractViolation("JumpUp motion catalog must be typed")
        if (self.motion_catalog is None) != (self.ground_model_id is None):
            raise ContractViolation("JumpUp ground model and motion catalog must be declared together")
        if self.minecraft_version != "1.21":
            raise ContractViolation("JumpUp profile Minecraft version is unsupported")
        if type(self.support_materials) is not frozenset or not self.support_materials:
            raise ContractViolation("JumpUp support materials must be a nonempty frozenset")
        for material in self.support_materials:
            require_identifier(material, "JumpUp support material")
        positive = (
            "tick_seconds", "maximum_entry_speed_blocks_per_second",
            "entry_center_tolerance_blocks", "maximum_yaw_error_degrees",
            "maximum_backward_offset_blocks", "maximum_lateral_offset_blocks",
            "landing_level_tolerance_blocks", "maximum_exit_speed_blocks_per_second",
            "cost_seconds",
        )
        for name in positive:
            if _finite(getattr(self, name), name) <= 0:
                raise ContractViolation(f"{name} must be positive")
        if _finite(self.horizontal_safety_margin_blocks, "horizontal safety margin") < 0:
            raise ContractViolation("horizontal safety margin must be nonnegative")
        if _finite(self.maximum_forward_offset_blocks, "maximum forward offset") < 0:
            raise ContractViolation("maximum forward offset must be nonnegative")
        if (type(self.reference_positions) is not tuple or len(self.reference_positions) < 2
                or any(type(point) is not tuple or len(point) != 3 for point in self.reference_positions)):
            raise ContractViolation("JumpUp reference trajectory must contain immutable 3D points")
        for point in self.reference_positions:
            for value in point:
                _finite(value, "JumpUp reference position")
        if self.reference_positions[0] != (0.0, 0.0, 0.0):
            raise ContractViolation("JumpUp reference trajectory must start at the origin")
        if abs(self.reference_positions[-1][1] - 1.0) > self.landing_level_tolerance_blocks:
            raise ContractViolation("JumpUp reference trajectory must land one block up")


def load_jump_up_profile(
    path: Path,
    *,
    environment: MotionEnvironmentIdentity | None = None,
    catalog: BlockMotionCatalog | None = None,
) -> JumpUpProfile:
    if not isinstance(path, Path):
        raise ContractViolation("JumpUp profile path must be a Path")
    value = json.loads(path.read_text("utf-8"))
    schema = value.get("schema_version")
    if schema not in {"mc2p.jump-up-profile.v1", "mc2p.jump-up-profile.v2"}:
        raise ContractViolation("unsupported JumpUp profile schema")
    scope, entry, trajectory, landing = (
        value["scope"], value["entry"], value["trajectory"], value["landing"]
    )
    if schema == "mc2p.jump-up-profile.v2":
        if type(environment) is not MotionEnvironmentIdentity or type(catalog) is not BlockMotionCatalog:
            raise ContractViolation("JumpUp v2 profile requires environment and block catalog")
        environment.require_profile_environment(scope["environment_id"])
        if scope["minecraft_version"] != environment.minecraft_version:
            raise ContractViolation("JumpUp Minecraft version does not match environment")
        model_id = scope["ground_model_id"]
        support_materials = catalog.materials_for_ground_model(model_id)
        environment_id = scope["environment_id"]
    else:
        model_id = None
        support_materials = frozenset(scope["support_materials"])
        environment_id = "legacy-unbound"
    return JumpUpProfile(
        value["profile_id"], scope["minecraft_version"], scope["tick_seconds"],
        support_materials,
        entry["maximum_horizontal_speed_blocks_per_second"],
        entry["center_tolerance_blocks"],
        entry["maximum_forward_offset_blocks"],
        entry["maximum_backward_offset_blocks"],
        entry["maximum_lateral_offset_blocks"],
        entry["maximum_yaw_error_degrees"],
        trajectory["horizontal_safety_margin_blocks"],
        tuple(tuple(float(axis) for axis in point) for point in trajectory["reference_positions"]),
        landing["level_tolerance_blocks"],
        landing["maximum_exit_speed_blocks_per_second"],
        value["cost_seconds"],
        environment_id, model_id, catalog if schema == "mc2p.jump-up-profile.v2" else None,
    )


@dataclass(frozen=True, slots=True)
class JumpUpQuery:
    status: QueryStatus
    dependencies: tuple[BlockPos, ...]
    missing_cells: tuple[BlockPos, ...] = ()
    reason_code: str = ""


@dataclass(frozen=True, slots=True)
class JumpUpEdge:
    start: JumpNodeId
    end: JumpNodeId
    profile_id: str
    direction: tuple[int, int]
    cost_seconds: float
    dependencies: tuple[BlockPos, ...]
    transition: MovementTransition | None = None

    def __post_init__(self) -> None:
        _node(self.start, "JumpUp edge start")
        _node(self.end, "JumpUp edge end")
        require_identifier(self.profile_id, "JumpUp edge profile id")
        if (self.end[1] - self.start[1] != 1
                or abs(self.end[0] - self.start[0]) + abs(self.end[2] - self.start[2]) != 1):
            raise ContractViolation("JumpUp edge must rise one block to a horizontal neighbor")
        expected = (self.end[0] - self.start[0], self.end[2] - self.start[2])
        if self.direction != expected:
            raise ContractViolation("JumpUp edge direction does not match its nodes")
        if _finite(self.cost_seconds, "JumpUp edge cost") <= 0:
            raise ContractViolation("JumpUp edge cost must be positive")
        if type(self.dependencies) is not tuple:
            raise ContractViolation("JumpUp edge dependencies must be immutable")
        if self.transition is not None and type(self.transition) is not MovementTransition:
            raise ContractViolation("JumpUp edge transition must be typed")

    @property
    def resource_change(self) -> ResourceChange:
        return self.transition.resource_change if self.transition is not None else ResourceChange()


def _body_at(node: JumpNodeId, margin: float = 0.0) -> Aabb:
    x, y, z = node
    return Aabb(x + .2 - margin, float(y), z + .2 - margin,
                x + .8 + margin, float(y) + 1.8, z + .8 + margin)


def _merge_status(current: QueryStatus, incoming: QueryStatus) -> QueryStatus:
    order = {
        QueryStatus.FEASIBLE: 0,
        QueryStatus.NEEDS_INFORMATION: 1,
        QueryStatus.UNSUPPORTED: 2,
        QueryStatus.BLOCKED: 3,
    }
    return incoming if order[incoming] > order[current] else current


def query_jump_up(world: WorldView, start: JumpNodeId, end: JumpNodeId,
                  profile: JumpUpProfile) -> JumpUpQuery:
    if type(world) is not WorldView or type(profile) is not JumpUpProfile:
        raise ContractViolation("JumpUp query requires a world view and profile")
    _node(start, "JumpUp start"); _node(end, "JumpUp end")
    dx, dy, dz = end[0] - start[0], end[1] - start[1], end[2] - start[2]
    if dy != 1 or abs(dx) + abs(dz) != 1:
        return JumpUpQuery(QueryStatus.UNSUPPORTED, (), (), "unsupported_relation")

    dependencies: set[BlockPos] = set()
    missing: set[BlockPos] = set()
    status = QueryStatus.FEASIBLE

    for label, body in (("start", _body_at(start)), ("landing", _body_at(end))):
        support = query_support(body, world)
        dependencies.update(support.dependencies)
        missing.update(support.missing_cells)
        status = _merge_status(status, support.status)
        if (support.status is QueryStatus.FEASIBLE
                and (support.support_fraction < .999
                     or not set(support.support_materials).issubset(profile.support_materials))):
            status = _merge_status(status, QueryStatus.UNSUPPORTED)

    base = _body_at(start, profile.horizontal_safety_margin_blocks)
    previous = profile.reference_positions[0]
    for index, point in enumerate(profile.reference_positions[1:], start=1):
        # Reference X is lateral, reference Z is forward. Rotate forward onto
        # the requested cardinal direction and lateral onto its right-hand axis.
        lateral, rise, forward = point
        previous_lateral, previous_rise, previous_forward = previous
        target_rise = rise + (1.0e-6 if index == len(profile.reference_positions) - 1 else 0.0)
        source_rise = previous_rise
        horizontal = (
            dx * (forward - previous_forward) + dz * (lateral - previous_lateral),
            0.0,
            dz * (forward - previous_forward) - dx * (lateral - previous_lateral),
        )
        # Minecraft resolves the vertical component before horizontal collision.
        # Preserve that order; a straight chord falsely intersects the target
        # platform while the player is already rising past its upper corner.
        for move in ((0.0, target_rise - source_rise, 0.0), horizontal):
            result = sweep(base, move, world)
            dependencies.update(result.dependencies)
            missing.update(result.missing_cells)
            status = _merge_status(status, result.status)
            if (profile.motion_catalog is not None and profile.ground_model_id is not None
                    and unsupported_motion_cells(
                        profile.motion_catalog, world, occupied_cells_for_sweep(base, move),
                        profile.ground_model_id,
                    )):
                status = _merge_status(status, QueryStatus.UNSUPPORTED)
            base = base.moved(*move)
        previous = point
    reason = {
        QueryStatus.FEASIBLE: "jump_up_feasible",
        QueryStatus.BLOCKED: "jump_up_blocked",
        QueryStatus.NEEDS_INFORMATION: "jump_up_needs_information",
        QueryStatus.UNSUPPORTED: "jump_up_unsupported",
    }[status]
    return JumpUpQuery(status, tuple(sorted(dependencies)), tuple(sorted(missing)), reason)
