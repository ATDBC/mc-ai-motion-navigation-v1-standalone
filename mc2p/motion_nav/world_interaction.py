"""Typed, observation-confirmed world interactions used by B11."""
from __future__ import annotations

from dataclasses import dataclass
from enum import StrEnum
import math
import time

from mc2p.contracts.action_v1 import InteractBlockV1, MineBlockV1
from mc2p.contracts.common import (
    ContractViolation,
    FieldStatusV0,
    require_identifier,
    require_nonnegative_int,
)
from mc2p.contracts.observation_request_v3 import ObservationRequestV3
from mc2p.contracts.observation_v2 import InventoryStateV2
from mc2p.contracts.observation_v3 import ObservationSnapshotV3, TargetingStateV3
from mc2p.motion_nav.async_work import (
    AsyncComputationScope,
    AsyncAdmissionDisposition,
    AsyncAdmissionRecord,
    AsyncWorkIdentity,
    AsyncWorkKind,
    AsyncWorkWindow,
    WorkRetirementSummary,
    AsyncWorkLifecycle,
    AsyncOwnerScope,
    WorkCheck,
    AsyncOwnerDiagnostics,
)
from mc2p.motion_nav.block_mining_traits import (
    default_block_mining_catalog, is_gravity_block, is_safe_mineable_block,
)
from mc2p.motion_nav.block_motion_traits import default_block_motion_catalog
from mc2p.motion_nav.observed_block_adapter import _AIR_IDS, _VISUALLY_HIDDEN_CONTACT_IDS
from mc2p.motion_nav.runtime_adapter import NavigationFrame, NavigationObservationAdapter
from mc2p.motion_nav.world_model import Aabb, BlockGeometry, BlockPos, CellKnowledge


_FACE_OFFSETS: dict[str, BlockPos] = {
    "down": (0, -1, 0),
    "up": (0, 1, 0),
    "north": (0, 0, -1),
    "south": (0, 0, 1),
    "west": (-1, 0, 0),
    "east": (1, 0, 0),
}
# V3 does not expose the interaction-range attribute. Mining supports survival.
_SURVIVAL_BLOCK_REACH = 4.5

def _block_position(value: BlockPos, name: str) -> None:
    if (type(value) is not tuple or len(value) != 3
            or any(type(axis) is not int or not -30_000_000 <= axis <= 30_000_000
                   for axis in value)):
        raise ContractViolation(f"{name} must be a bounded integer block position")


def _finite_position(value: tuple[float, float, float], name: str) -> None:
    if (type(value) is not tuple or len(value) != 3
            or any(type(axis) not in (int, float) or not math.isfinite(float(axis))
                   for axis in value)):
        raise ContractViolation(f"{name} must be a finite position")


def _overlaps(left: Aabb, right: Aabb) -> bool:
    return (
        left.min_x < right.max_x and left.max_x > right.min_x
        and left.min_y < right.max_y and left.max_y > right.min_y
        and left.min_z < right.max_z and left.max_z > right.min_z
    )


def _forward_box_exit(
    eye: tuple[float, float, float],
    direction: tuple[float, float, float],
    box: Aabb,
) -> float | None:
    t_enter, t_exit = -math.inf, math.inf
    bounds = box.as_tuple()
    for axis, (origin, delta) in enumerate(zip(eye, direction)):
        low, high = bounds[axis], bounds[axis + 3]
        if abs(delta) < 1.0e-10:
            if not low < origin < high:
                return None
            continue
        first, last = (low - origin) / delta, (high - origin) / delta
        t_enter = max(t_enter, min(first, last))
        t_exit = min(t_exit, max(first, last))
    return t_exit if 0.0 < t_enter < t_exit else None


def _ray_passes_removed_shape(
    observation: ObservationSnapshotV3,
    frame: NavigationFrame,
    position: BlockPos,
    block: BlockGeometry,
) -> bool:
    targeting = observation.targeting.value
    perception = observation.perception.value
    own = observation.self_state.value
    if (observation.targeting.status is not FieldStatusV0.VALID
            or targeting is None or targeting.block_position == position
            or observation.perception.status is not FieldStatusV0.VALID
            or perception is None or own is None or own.eye_height_blocks is None):
        return False
    current_block = next((item for item in perception.blocks if item.position == position), None)
    if current_block is not None and current_block.block_id not in _AIR_IDS:
        return False
    if current_block is None and not any(
        result.position == position and result.status == "visible_air"
        for result in perception.air_query_results
    ):
        cells = perception.visible_air_cells
        if cells is None or tuple(p - o for p, o in zip(position, cells.origin)) not in cells.offsets:
            return False

    px, py, pz = frame.body.position
    eye = (px, py + own.eye_height_blocks, pz)
    yaw, pitch = frame.body.yaw_radians, frame.body.pitch_radians
    cos_pitch = math.cos(pitch)
    direction = (-math.sin(yaw) * cos_pitch, -math.sin(pitch), math.cos(yaw) * cos_pitch)
    exits = (_forward_box_exit(eye, direction, box) for box in block.world_boxes(position))
    t_exit = max((distance for distance in exits if distance is not None), default=0.0)
    if t_exit == 0.0:
        return False
    if targeting.hit_kind == "miss":
        return own.game_mode == "survival" and t_exit < _SURVIVAL_BLOCK_REACH
    hit = targeting.hit_position
    assert hit is not None
    return math.dist(eye, (hit.x, hit.y, hit.z)) > t_exit - 1.0e-4


class InteractionKind(StrEnum):
    PLACE_BLOCK = "place_block"
    MINE_BLOCK = "mine_block"


class PlacementPosture(StrEnum):
    STANDING = "standing"
    SNEAK_EDGE = "sneak_edge"
    JUMP_PILLAR = "jump_pillar"


DEFAULT_PLACEMENT_BLOCK_IDS: tuple[str, ...] = (
    "minecraft:dirt",
    "minecraft:cobblestone",
    "minecraft:cobbled_deepslate",
    "minecraft:netherrack",
    "minecraft:stone",
    "minecraft:oak_planks",
)


@dataclass(frozen=True, slots=True)
class PlacementMaterialPolicy:
    """Reusable full-cube placement material permission and inventory reserve."""

    allowed_block_ids: tuple[str, ...] = DEFAULT_PLACEMENT_BLOCK_IDS
    reserve_count: int = 0

    def __post_init__(self) -> None:
        if (type(self.allowed_block_ids) is not tuple
                or not self.allowed_block_ids
                or len(set(self.allowed_block_ids)) != len(self.allowed_block_ids)):
            raise ContractViolation(
                "placement allowed block ids must be a non-empty unique tuple"
            )
        catalog = default_block_motion_catalog()
        for block_id in self.allowed_block_ids:
            require_identifier(block_id, "placement allowed block id")
            if not catalog.allows_full_cube_placement(block_id):
                raise ContractViolation(
                    f"unsupported placement full-cube material: {block_id}"
                )
        require_nonnegative_int(self.reserve_count, "placement reserve count")


@dataclass(frozen=True, slots=True)
class PlacementMaterialSelection:
    slot: int
    item_id: str
    block_id: str
    slot_count: int
    total_available: int
    spendable: int
    requires_hotbar_switch: bool


@dataclass(frozen=True, slots=True)
class PlacementMaterialCheck:
    selection: PlacementMaterialSelection | None
    failure_reason: str | None
    total_available: int
    spendable: int


def spendable_placement_blocks(
    inventory: InventoryStateV2,
    policy: PlacementMaterialPolicy,
) -> int:
    """Return hotbar spendable block count via the sole Layer-1 material selector."""
    return _hand.select_placement_material(inventory, policy, required_count=1).spendable


class PlacementState(StrEnum):
    READY = "ready"
    AWAITING_CONFIRMATION = "awaiting_confirmation"
    COMPLETE = "complete"
    FAILED = "failed"
    CANCELLED = "cancelled"


class PlacementFailureKind(StrEnum):
    NONE = "none"
    WORLD_DEPENDENCY_CHANGED = "world_dependency_changed"
    TERMINAL = "terminal"


MiningFailureKind = PlacementFailureKind


@dataclass(frozen=True, slots=True)
class MiningToolPolicy:
    allowed_tool_kinds: tuple[str, ...] = ("pickaxe", "shovel", "axe", "hand")
    min_durability_reserve: int = 2
    max_expected_break_ticks: int = 100

    def __post_init__(self) -> None:
        if (type(self.allowed_tool_kinds) is not tuple
                or not self.allowed_tool_kinds
                or any(kind not in ("pickaxe", "shovel", "axe", "hoe", "hand")
                       for kind in self.allowed_tool_kinds)
                or len(set(self.allowed_tool_kinds)) != len(self.allowed_tool_kinds)):
            raise ContractViolation("mining allowed tool kinds must be a non-empty unique tuple")
        require_nonnegative_int(self.min_durability_reserve, "mining tool durability reserve")
        if type(self.max_expected_break_ticks) is not int or self.max_expected_break_ticks < 1:
            raise ContractViolation("maximum expected break ticks must be positive")


@dataclass(frozen=True, slots=True)
class MiningToolSelection:
    slot: int
    item_id: str | None
    tool_kind: str
    expected_break_ticks: int
    requires_hotbar_switch: bool


@dataclass(frozen=True, slots=True)
class MiningToolCheck:
    selection: MiningToolSelection | None
    failure_reason: str | None


def summarize_hotbar_mining_tools(
    inventory: InventoryStateV2,
    policy: MiningToolPolicy,
) -> tuple[str, ...]:
    return tuple(sorted({
        item_id if item_id is not None else "hand"
        for _, item_id, _, _ in _hand._hotbar_mining_candidates(inventory, policy)
    }))


class MiningState(StrEnum):
    READY = "ready"
    MINING = "mining"
    COMPLETE = "complete"
    FAILED = "failed"
    CANCELLED = "cancelled"


@dataclass(frozen=True, slots=True)
class RequiredBlockMining:
    interaction_id: str
    request_id: str
    goal_id: str
    goal_revision: int
    world_session: str
    target: BlockPos
    face: str
    expected_block_id: str | None
    work_position: tuple[float, float, float]
    dependencies: tuple[BlockPos, ...]
    tool_policy: MiningToolPolicy
    expected_break_ticks: int
    max_mining_ticks: int | None = None
    work_position_tolerance: float = 0.35
    lease_ticks: int = 20
    kind: InteractionKind = InteractionKind.MINE_BLOCK

    def __post_init__(self) -> None:
        for value, name in (
            (self.interaction_id, "interaction id"),
            (self.request_id, "planning request id"),
            (self.goal_id, "goal id"),
            (self.world_session, "world session"),
        ):
            require_identifier(value, name)
        if self.expected_block_id is not None:
            require_identifier(self.expected_block_id, "expected mined block id")
        require_nonnegative_int(self.goal_revision, "goal revision")
        if self.kind is not InteractionKind.MINE_BLOCK:
            raise ContractViolation("mining requirement requires the mine block interaction kind")
        _block_position(self.target, "mining target")
        if self.face not in _FACE_OFFSETS:
            raise ContractViolation("invalid mining face")
        _finite_position(self.work_position, "mining work position")
        if (type(self.dependencies) is not tuple
                or self.dependencies != tuple(sorted(set(self.dependencies)))):
            raise ContractViolation("mining dependencies must be sorted and unique")
        for dependency in self.dependencies:
            _block_position(dependency, "mining dependency")
        if type(self.tool_policy) is not MiningToolPolicy:
            raise ContractViolation("mining requires a typed tool policy")
        if type(self.expected_break_ticks) is not int or self.expected_break_ticks < 1:
            raise ContractViolation("expected break ticks must be positive")
        if self.max_mining_ticks is None:
            object.__setattr__(self, "max_mining_ticks", max(30, self.expected_break_ticks * 3 + 20))
        elif (type(self.max_mining_ticks) is not int
                or self.max_mining_ticks < max(20, self.expected_break_ticks)):
            raise ContractViolation("mining timeout must cover expected break ticks and minimum 20 ticks")
        if (type(self.work_position_tolerance) not in (int, float)
                or not math.isfinite(self.work_position_tolerance)
                or not 0.0 < self.work_position_tolerance <= 1.0):
            raise ContractViolation("mining work-position tolerance is invalid")
        if type(self.lease_ticks) is not int or not 1 <= self.lease_ticks <= 20:
            raise ContractViolation("mining lease must be within 1..20 ticks")


@dataclass(frozen=True, slots=True)
class MiningProposal:
    interaction_id: str
    observation_sequence: int
    state: MiningState
    reason: str
    operation: MineBlockV1 | None
    observation_request: ObservationRequestV3
    target_hotbar_slot: int | None = None


@dataclass(frozen=True, slots=True)
class MiningReport:
    interaction_id: str
    state: MiningState
    reason: str
    attempts: int
    submitted_observation_sequence: int | None
    submitted_control_sequence: int | None
    terminal: bool
    failure_kind: MiningFailureKind


class BlockMiningTransaction:
    """Renew one mining target until later world evidence confirms its removal."""

    def __init__(
        self,
        requirement: RequiredBlockMining,
        *,
        computation_scope: AsyncComputationScope,
    ) -> None:
        if type(requirement) is not RequiredBlockMining:
            raise ContractViolation("block mining requires a typed interaction")
        if (type(computation_scope) is not AsyncComputationScope
                or computation_scope.world_session_id != requirement.world_session):
            raise ContractViolation("mining requires its original computation scope")
        self.requirement = requirement
        self.computation_scope = computation_scope
        self._state = MiningState.READY
        self._reason = "not_started"
        self._failure_kind = MiningFailureKind.NONE
        self._failures = 0
        self._unavailable = 0
        self._started_tick: int | None = None
        self._submitted_observation_sequence: int | None = None
        self._submitted_control_sequence: int | None = None
        self._proposed_tick: int | None = None
        self._pending_proposal: MiningProposal | None = None
        self._partial_mining_block: BlockGeometry | None = None
        self._request = ObservationRequestV3("interaction_v1", (requirement.target,))

    @property
    def report(self) -> MiningReport:
        return MiningReport(
            self.requirement.interaction_id, self._state, self._reason, self._failures,
            self._submitted_observation_sequence, self._submitted_control_sequence,
            self._state in {MiningState.COMPLETE, MiningState.FAILED, MiningState.CANCELLED},
            self._failure_kind,
        )

    def cancel(self, reason: str) -> None:
        require_identifier(reason, "mining cancellation reason")
        if self.report.terminal:
            raise ContractViolation("terminal mining cannot be cancelled")
        self._state = MiningState.CANCELLED
        self._reason = reason
        self._pending_proposal = None

    def fail(
        self, reason: str, *, failure_kind: MiningFailureKind = MiningFailureKind.TERMINAL,
    ) -> None:
        require_identifier(reason, "mining failure reason")
        if self.report.terminal:
            raise ContractViolation("terminal mining cannot fail again")
        self._state = MiningState.FAILED
        self._reason = reason
        self._failure_kind = failure_kind
        self._pending_proposal = None

    @staticmethod
    def _movement_tick(frame: NavigationFrame) -> int:
        tick = frame.body.movement_tick_id
        return frame.body.stamp.world_tick if tick is None else tick

    def observe_partial_removal(
        self, observation: ObservationSnapshotV3, adapter: NavigationObservationAdapter,
    ) -> None:
        """Confirm a broken non-cube from the result of the active mining operation."""
        block = self._partial_mining_block
        if (self._state is not MiningState.MINING or block is None
                or self._submitted_observation_sequence is None
                or observation.sequence_id <= self._submitted_observation_sequence):
            return
        frame = adapter.latest_frame
        if (frame is None or frame.session.value != self.requirement.world_session
                or frame.body.sequence_id != observation.sequence_id):
            raise ContractViolation("mining removal observation and latest frame differ")
        position = self.requirement.target
        if (frame.world.cell(position).block == block
                and _ray_passes_removed_shape(observation, frame, position, block)
                and adapter.confirm_mined_air(frame, position)):
            self._state = MiningState.COMPLETE
            self._reason = "mining_confirmed"

    def propose(self, observation: ObservationSnapshotV3, frame: NavigationFrame) -> MiningProposal:
        if type(observation) is not ObservationSnapshotV3 or type(frame) is not NavigationFrame:
            raise ContractViolation("mining proposal requires formal observation and frame")
        requirement = self.requirement
        if frame.session.value != requirement.world_session:
            raise ContractViolation("mining world session changed")
        if frame.body.sequence_id != observation.sequence_id:
            raise ContractViolation("mining observation and body frame differ")
        operation = None
        slot = None
        self._pending_proposal = None
        if not self.report.terminal:
            target = frame.world.cell(requirement.target)
            mining = self._state is MiningState.MINING
            body = frame.body
            box = body.body_box
            tx, ty, tz = requirement.target
            overlaps_support = (
                ty == math.floor(body.position[1]) - 1
                and math.floor(box.min_x + 1.0e-7) <= tx <= math.floor(box.max_x - 1.0e-7)
                and math.floor(box.min_z + 1.0e-7) <= tz <= math.floor(box.max_z - 1.0e-7)
            )
            if (mining and target.knowledge is CellKnowledge.AIR
                    and self._submitted_observation_sequence is not None
                    and target.stamp.sequence_id > self._submitted_observation_sequence):
                self._state = MiningState.COMPLETE
                self._reason = "mining_confirmed"
            elif overlaps_support:
                if not mining and math.dist(body.position, requirement.work_position) > 1.0e-7:
                    self._reason = "work_position_not_reached"
                else:
                    self.fail("mining_standing_support")
            elif self._dependency_changed(frame):
                self.fail("mining_dependency_changed",
                          failure_kind=MiningFailureKind.WORLD_DEPENDENCY_CHANGED)
            elif mining:
                operation = self._continue_mining(observation, frame)
            else:
                operation, slot = self._prepare_mining(observation, frame)
        proposal = MiningProposal(
            requirement.interaction_id, observation.sequence_id, self._state,
            self._reason, operation, self._request, slot,
        )
        if operation is not None:
            self._proposed_tick = self._movement_tick(frame)
            self._pending_proposal = proposal
        return proposal

    def _dependency_changed(self, frame: NavigationFrame) -> bool:
        target = self.requirement.target
        expected = self.requirement.expected_block_id
        target_fact = frame.world.cell(target)
        if target_fact.knowledge is CellKnowledge.AIR:
            return True
        block = target_fact.block
        if block is not None and (
            block.fluid
            or not is_safe_mineable_block(block.material_key)
            or (expected is not None and block.material_key != expected)
        ):
            return True
        x, y, z = target
        above = frame.world.cell((x, y + 1, z)).block
        if above is not None and is_gravity_block(above.material_key):
            return True
        catalog = default_block_mining_catalog()
        return any(
            neighbor.fluid or catalog.is_fluid_block(neighbor.material_key)
            for dx, dy, dz in _FACE_OFFSETS.values()
            if (neighbor := frame.world.cell((x + dx, y + dy, z + dz)).block) is not None
        )

    def _target_aligned(self, observation: ObservationSnapshotV3) -> bool:
        targeting = observation.targeting
        return (
            targeting.status is FieldStatusV0.VALID
            and targeting.value.hit_kind == "block"
            and targeting.value.block_position == self.requirement.target
            and targeting.value.face == self.requirement.face
        )

    def _continue_mining(
        self, observation: ObservationSnapshotV3, frame: NavigationFrame,
    ) -> MineBlockV1 | None:
        req = self.requirement
        assert self._started_tick is not None and req.max_mining_ticks is not None
        if self._movement_tick(frame) - self._started_tick > req.max_mining_ticks:
            self.fail("mining_timeout")
        elif self._unavailable >= 2:
            self.fail("target_unavailable")
        elif (not frame.body.is_on_ground
              or math.dist(frame.body.position, req.work_position) > req.work_position_tolerance + 0.15):
            self.fail("mining_work_position_lost")
        elif not self._target_aligned(observation):
            self.fail("mining_target_lost")
        elif frame.world.cell(req.target).knowledge is CellKnowledge.BLOCK:
            self._reason = "mining_in_progress"
            return MineBlockV1(*req.target, req.face)
        else:
            self.fail("mining_target_unobserved", failure_kind=MiningFailureKind.WORLD_DEPENDENCY_CHANGED)
        return None

    def _prepare_mining(
        self, observation: ObservationSnapshotV3, frame: NavigationFrame,
    ) -> tuple[MineBlockV1 | None, int | None]:
        req = self.requirement
        if observation.self_state.value is None or observation.self_state.value.game_mode != "survival":
            self.fail("unsupported_game_mode")
        elif frame.world.cell(req.target).knowledge is CellKnowledge.UNKNOWN:
            self._reason = "target_observation_pending"
        elif math.dist(frame.body.position, req.work_position) > req.work_position_tolerance:
            self._reason = "work_position_not_reached"
        elif not frame.body.is_on_ground:
            self._reason = "body_not_grounded"
        elif math.hypot(frame.body.velocity_blocks_per_second[0],
                        frame.body.velocity_blocks_per_second[2]) > 0.15:
            self._reason = "body_not_settled"
        elif observation.inventory.status is not FieldStatusV0.VALID:
            self._reason = "inventory_unavailable"
        else:
            block = frame.world.cell(req.target).block
            assert block is not None and observation.inventory.value is not None
            tool = _hand.select_mining_tool(observation.inventory.value, block.material_key, req.tool_policy)
            if tool.selection is None:
                assert tool.failure_reason is not None
                self.fail(tool.failure_reason)
            elif tool.selection.requires_hotbar_switch:
                self._reason = "hotbar_selection_required"
                return None, tool.selection.slot
            elif not self._target_aligned(observation):
                self._reason = "target_not_aligned"
            else:
                self._partial_mining_block = (
                    block if block.collision_kind == "boxes"
                    and block.material_key not in _VISUALLY_HIDDEN_CONTACT_IDS else None
                )
                self._reason = "ready_to_mine"
                return MineBlockV1(*req.target, req.face), None
        return None, None

    def register_dispatch(
        self,
        proposal: MiningProposal,
        *,
        selected: bool,
        receipt_status: str,
        receipt_reason: str,
        control_sequence: int,
        dispatched_monotonic_ns: int | None = None,
    ) -> None:
        if proposal is not self._pending_proposal or self.report.terminal:
            raise ContractViolation("mining dispatch has no current operation")
        if type(selected) is not bool:
            raise ContractViolation("mining selection must be explicit")
        require_identifier(receipt_status, "mining receipt status")
        require_identifier(receipt_reason, "mining receipt reason")
        require_nonnegative_int(control_sequence, "mining control sequence")
        self._pending_proposal = None
        if not selected:
            self._reason = "operation_not_selected"
            return
        if receipt_status == "pending_confirmation":
            if self._state is MiningState.READY:
                self._started_tick = self._proposed_tick
                self._submitted_observation_sequence = proposal.observation_sequence
                self._submitted_control_sequence = control_sequence
            self._state = MiningState.MINING
            self._reason = "mining_requested"
            self._unavailable = 0
            self._failures = 0
        elif receipt_reason == "target_unavailable" and self._state is MiningState.MINING:
            self._unavailable += 1
            self._reason = receipt_reason
        else:
            self._unavailable = 0
            self._reason = receipt_reason
            if receipt_reason != "attack_cooldown":
                self._failures += 1
                if self._failures >= 3:
                    self.fail(receipt_reason)


@dataclass(frozen=True, slots=True)
class RequiredInteraction:
    interaction_id: str
    request_id: str
    goal_id: str
    goal_revision: int
    world_session: str
    kind: InteractionKind
    support: BlockPos
    face: str
    destination: BlockPos
    expected_item_id: str
    expected_block_id: str
    work_position: tuple[float, float, float]
    dependencies: tuple[BlockPos, ...]
    requires_sneak: bool = False
    maximum_attempts: int = 2
    confirmation_timeout_ticks: int = 8
    work_position_tolerance: float = 0.4
    posture: PlacementPosture | None = None
    material_policy: PlacementMaterialPolicy | None = None

    def __post_init__(self) -> None:
        for value, name in (
            (self.interaction_id, "interaction id"),
            (self.request_id, "planning request id"),
            (self.goal_id, "goal id"),
            (self.world_session, "world session"),
            (self.expected_item_id, "expected item id"),
            (self.expected_block_id, "expected block id"),
        ):
            require_identifier(value, name)
        require_nonnegative_int(self.goal_revision, "goal revision")
        if type(self.kind) is not InteractionKind:
            raise ContractViolation("world interaction kind must be typed")
        _block_position(self.support, "interaction support")
        _block_position(self.destination, "interaction destination")
        offset = _FACE_OFFSETS.get(self.face)
        if offset is None:
            raise ContractViolation("invalid interaction face")
        expected_destination = tuple(
            self.support[index] + offset[index] for index in range(3)
        )
        if self.destination != expected_destination:
            raise ContractViolation("interaction destination does not match clicked face")
        _finite_position(self.work_position, "interaction work position")
        if type(self.requires_sneak) is not bool:
            raise ContractViolation("interaction sneak requirement must be explicit")
        if self.posture is None:
            resolved_posture = (
                PlacementPosture.SNEAK_EDGE
                if self.requires_sneak
                else PlacementPosture.STANDING
            )
            object.__setattr__(self, "posture", resolved_posture)
        else:
            if type(self.posture) is not PlacementPosture:
                raise ContractViolation("interaction placement posture must be typed")
            if self.posture is PlacementPosture.SNEAK_EDGE:
                object.__setattr__(self, "requires_sneak", True)
            elif self.requires_sneak:
                raise ContractViolation(
                    "only sneak_edge placement posture may require sneak"
                )
        if self.material_policy is not None:
            if type(self.material_policy) is not PlacementMaterialPolicy:
                raise ContractViolation("interaction material policy must be typed")
            if self.expected_item_id not in self.material_policy.allowed_block_ids:
                raise ContractViolation(
                    "interaction expected item must belong to its material policy"
                )
            if self.expected_block_id != self.expected_item_id:
                raise ContractViolation(
                    "policy-backed placement requires matching item and block ids"
                )
        if (type(self.dependencies) is not tuple
                or self.dependencies != tuple(sorted(set(self.dependencies)))):
            raise ContractViolation("interaction dependencies must be sorted and unique")
        for dependency in self.dependencies:
            _block_position(dependency, "interaction dependency")
        if self.support not in self.dependencies or self.destination not in self.dependencies:
            raise ContractViolation("interaction dependencies omit support or destination")
        if type(self.maximum_attempts) is not int or not 1 <= self.maximum_attempts <= 4:
            raise ContractViolation("interaction attempt limit must be within 1..4")
        if (type(self.confirmation_timeout_ticks) is not int
                or not 1 <= self.confirmation_timeout_ticks <= 40):
            raise ContractViolation("interaction confirmation timeout must be within 1..40 ticks")
        if (type(self.work_position_tolerance) not in (int, float)
                or not math.isfinite(float(self.work_position_tolerance))
                or not 0.0 < self.work_position_tolerance <= 1.0):
            raise ContractViolation("interaction work-position tolerance is invalid")

    def effective_material_policy(self) -> PlacementMaterialPolicy:
        if self.material_policy is not None:
            return self.material_policy
        return PlacementMaterialPolicy((self.expected_item_id,), reserve_count=0)


@dataclass(frozen=True, slots=True)
class PlacementReport:
    interaction_id: str
    state: PlacementState
    reason: str
    attempts: int
    submitted_observation_sequence: int | None
    submitted_control_sequence: int | None
    terminal: bool
    failure_kind: PlacementFailureKind


@dataclass(frozen=True, slots=True)
class PlacementProposal:
    interaction_id: str
    observation_sequence: int
    state: PlacementState
    reason: str
    operation: InteractBlockV1 | None
    observation_request: ObservationRequestV3
    target_hotbar_slot: int | None = None


class BlockPlacementTransaction:
    """One bounded block placement; success comes only from later observation."""

    def __init__(self, requirement: RequiredInteraction, *,
                 computation_scope: AsyncComputationScope, clock_ns=time.monotonic_ns) -> None:
        if type(requirement) is not RequiredInteraction:
            raise ContractViolation("block placement requires a typed interaction")
        if requirement.kind is not InteractionKind.PLACE_BLOCK:
            raise ContractViolation("block placement received another interaction kind")
        self.requirement = requirement
        if (type(computation_scope) is not AsyncComputationScope
                or computation_scope.world_session_id != requirement.world_session):
            raise ContractViolation("placement requires its original computation scope")
        self.computation_scope = computation_scope
        if not callable(clock_ns):
            raise ContractViolation("placement clock must be callable")
        self._clock = clock_ns
        self._owner_instance_id = AsyncOwnerScope().allocate()
        self._state = PlacementState.READY
        self._reason = "not_started"
        self._failure_kind = PlacementFailureKind.NONE
        self._attempts = 0
        self._last_proposed_sequence: int | None = None
        self._last_proposed_movement_tick: int | None = None
        self._submitted_observation_sequence: int | None = None
        self._submitted_movement_tick: int | None = None
        self._submitted_item_id: str | None = None
        self._submitted_block_id: str | None = None
        self._submitted_item_count: int | None = None
        self._submitted_slot: int | None = None
        self._submitted_control_sequence: int | None = None
        self._pending_hotbar_slot: int | None = None
        self._world_confirmed = False
        self._inventory_confirmed = False
        self._work_revision = 0
        self._work = AsyncWorkLifecycle(history_limit=16)
        self._last_admission: AsyncAdmissionRecord | None = None
        self._admission_records: list[AsyncAdmissionRecord] = []

    def bind_clock(self, clock_ns) -> None:
        if not callable(clock_ns) or self._work_identity is not None:
            raise ContractViolation("placement clock must be bound before dispatch")
        self._clock = clock_ns

    @property
    def _work_identity(self):
        return self._work.identity

    @property
    def _work_window(self):
        return self._work.window

    @property
    def work_identity(self) -> AsyncWorkIdentity | None:
        return self._work_identity

    @property
    def work_window(self) -> AsyncWorkWindow | None:
        return self._work_window

    @property
    def async_diagnostics(self) -> AsyncOwnerDiagnostics:
        resources = () if self._work_identity is None else ((self._work_identity, "placement_confirmation"),)
        return AsyncOwnerDiagnostics(self._owner_instance_id, self._work_identity,
                                    self._work_window, self._work.events,
                                    self.admission_records, resources)

    @property
    def last_admission(self) -> AsyncAdmissionRecord | None:
        return self._last_admission

    @property
    def admission_records(self) -> tuple[AsyncAdmissionRecord, ...]:
        return tuple(self._admission_records)

    @property
    def report(self) -> PlacementReport:
        return PlacementReport(
            self.requirement.interaction_id,
            self._state,
            self._reason,
            self._attempts,
            self._submitted_observation_sequence,
            self._submitted_control_sequence,
            self._state in {
                PlacementState.COMPLETE,
                PlacementState.FAILED,
                PlacementState.CANCELLED,
            },
            self._failure_kind,
        )

    def cancel(self, reason: str) -> None:
        require_identifier(reason, "placement cancellation reason")
        if self.report.terminal:
            raise ContractViolation("terminal placement cannot be cancelled")
        self._state = PlacementState.CANCELLED
        self._reason = reason
        self._failure_kind = PlacementFailureKind.NONE
        self._last_proposed_sequence = None
        self._retire_current_work(reason)

    def fail(self, reason: str) -> None:
        require_identifier(reason, "placement failure reason")
        if self.report.terminal:
            raise ContractViolation("terminal placement cannot fail again")
        self._fail(reason)

    def propose(
        self,
        observation: ObservationSnapshotV3,
        frame: NavigationFrame,
    ) -> PlacementProposal:
        if type(observation) is not ObservationSnapshotV3 or type(frame) is not NavigationFrame:
            raise ContractViolation("placement proposal requires formal observation and frame")
        if frame.session.value != self.requirement.world_session:
            raise ContractViolation("placement world session changed")
        if frame.body.sequence_id != observation.sequence_id:
            raise ContractViolation("placement observation and body frame differ")
        request = ObservationRequestV3("interaction_v1", (self.requirement.destination,))
        self._pending_hotbar_slot = None
        if self.report.terminal:
            return self._proposal(observation.sequence_id, None, request)
        if self._state is PlacementState.AWAITING_CONFIRMATION:
            self._observe_confirmation(observation, frame)
            return self._proposal(observation.sequence_id, None, request)
        precondition = self._precondition_failure(observation, frame)
        if precondition is not None:
            reason, failure_kind = precondition
            if failure_kind is not None:
                self._fail(reason, failure_kind=failure_kind)
            else:
                self._reason = reason
                self._last_proposed_sequence = None
            return self._proposal(observation.sequence_id, None, request)
        operation = InteractBlockV1(*self.requirement.support, self.requirement.face)
        self._reason = "ready_to_place"
        self._last_proposed_sequence = observation.sequence_id
        self._last_proposed_movement_tick = self._movement_tick(frame)
        return self._proposal(observation.sequence_id, operation, request)

    def register_dispatch(
        self,
        proposal: PlacementProposal,
        *,
        selected: bool,
        receipt_status: str,
        receipt_reason: str,
        control_sequence: int,
        dispatched_monotonic_ns: int | None = None,
    ) -> None:
        if type(proposal) is not PlacementProposal or proposal.interaction_id != self.requirement.interaction_id:
            raise ContractViolation("placement dispatch uses another proposal")
        if (proposal.operation is None
                or self._state is not PlacementState.READY
                or proposal.observation_sequence != self._last_proposed_sequence):
            raise ContractViolation("placement dispatch has no current operation")
        if type(selected) is not bool:
            raise ContractViolation("placement selection must be explicit")
        require_identifier(receipt_status, "placement receipt status")
        require_identifier(receipt_reason, "placement receipt reason")
        require_nonnegative_int(control_sequence, "placement control sequence")
        self._last_proposed_sequence = None
        if not selected:
            self._reason = "operation_not_selected"
            return
        if receipt_status != "pending_confirmation":
            self._reason = f"operation_{receipt_status}"
            if receipt_status in {"rejected", "operation_rejected", "timed_out"}:
                self._record_failed_attempt()
            return
        self._attempts += 1
        self._state = PlacementState.AWAITING_CONFIRMATION
        self._reason = "awaiting_world_confirmation"
        self._submitted_observation_sequence = proposal.observation_sequence
        if self._last_proposed_movement_tick is None:
            raise ContractViolation("placement dispatch lost its proposal clock")
        self._submitted_movement_tick = self._last_proposed_movement_tick
        self._submitted_control_sequence = control_sequence
        self._work_revision += 1
        identity = AsyncWorkIdentity(
            self.computation_scope,
            self._owner_instance_id,
            AsyncWorkKind.PLACEMENT_CONFIRMATION,
            self.requirement.interaction_id,
            self._work_revision,
        )
        dispatched_ns = self._clock() if dispatched_monotonic_ns is None else dispatched_monotonic_ns
        window = AsyncWorkWindow(
            self._submitted_movement_tick,
            dispatched_ns,
            dispatched_ns
            + self.requirement.confirmation_timeout_ticks * 50_000_000,
        )
        self._work.begin(identity, window)
        self._world_confirmed = False
        self._inventory_confirmed = False
        # Item, slot and world-tick evidence was frozen while producing this
        # exact proposal.  Dispatch only records which control sequence used it.

    def _proposal(
        self,
        sequence: int,
        operation: InteractBlockV1 | None,
        request: ObservationRequestV3,
    ) -> PlacementProposal:
        return PlacementProposal(
            self.requirement.interaction_id,
            sequence,
            self._state,
            self._reason,
            operation,
            request,
            self._pending_hotbar_slot,
        )

    def _precondition_failure(
        self,
        observation: ObservationSnapshotV3,
        frame: NavigationFrame,
    ) -> tuple[str, PlacementFailureKind | None] | None:
        body = frame.body
        is_jump_pillar = self.requirement.posture is PlacementPosture.JUMP_PILLAR
        destination_box = Aabb(
            self.requirement.destination[0], self.requirement.destination[1],
            self.requirement.destination[2], self.requirement.destination[0] + 1,
            self.requirement.destination[1] + 1, self.requirement.destination[2] + 1,
        )
        if not is_jump_pillar and _overlaps(body.body_box, destination_box):
            return "destination_intersects_body", PlacementFailureKind.TERMINAL
        support = frame.world.cell(self.requirement.support)
        destination = frame.world.cell(self.requirement.destination)
        can_peek_support = (
            support.knowledge is CellKnowledge.UNKNOWN
            and self.requirement.posture is PlacementPosture.SNEAK_EDGE
            and self.requirement.destination[1] < round(self.requirement.work_position[1]) - 1
        )
        if support.knowledge is not CellKnowledge.BLOCK and not can_peek_support:
            return (
                "support_not_known_block",
                PlacementFailureKind.WORLD_DEPENDENCY_CHANGED,
            )
        if destination.knowledge is not CellKnowledge.AIR:
            return (
                "destination_not_known_air",
                PlacementFailureKind.WORLD_DEPENDENCY_CHANGED,
            )
        if observation.self_state.value is None or observation.self_state.value.game_mode != "survival":
            return "unsupported_game_mode", PlacementFailureKind.TERMINAL
        if observation.inventory.status is not FieldStatusV0.VALID or observation.inventory.value is None:
            return "inventory_unavailable", None
        inventory = observation.inventory.value
        material_check = _hand.select_placement_material(
            inventory,
            self.requirement.effective_material_policy(),
            required_count=1,
        )
        if material_check.selection is None:
            if material_check.failure_reason == "no_allowed_placement_material":
                reason = (
                    "expected_item_not_in_main_hand"
                    if self.requirement.material_policy is None
                    else "no_allowed_placement_material"
                )
            else:
                reason = "placement_material_reserved"
            return reason, PlacementFailureKind.TERMINAL
        selection = material_check.selection
        if selection.requires_hotbar_switch:
            self._pending_hotbar_slot = selection.slot
            return "hotbar_selection_required", None
        horizontal_error = math.hypot(
            body.position[0] - self.requirement.work_position[0],
            body.position[2] - self.requirement.work_position[2],
        )
        horizontal_speed = math.hypot(
            body.velocity_blocks_per_second[0],
            body.velocity_blocks_per_second[2],
        )
        targeting = observation.targeting
        target_aligned = (
            targeting.status is FieldStatusV0.VALID
            and type(targeting.value) is TargetingStateV3
            and targeting.value.hit_kind == "block"
            and targeting.value.block_position == self.requirement.support
            and targeting.value.face == self.requirement.face
        )
        if is_jump_pillar:
            # The pillar needs the body over the destination column; the centre
            # tolerance only keeps that true with margin. A body already inside the
            # column (e.g. in a 1x1 pit whose corner the approach cannot reach) is
            # in position (D172 sealed-box stall).
            box = body.body_box
            inside_column = (
                destination_box.min_x - 1.0e-7 <= box.min_x
                and box.max_x <= destination_box.max_x + 1.0e-7
                and destination_box.min_z - 1.0e-7 <= box.min_z
                and box.max_z <= destination_box.max_z + 1.0e-7
            )
            if horizontal_error > self.requirement.work_position_tolerance and not inside_column:
                return "work_position_not_reached", None
            if body.is_on_ground:
                if abs(body.position[1] - self.requirement.work_position[1]) > 0.1:
                    return "work_position_not_reached", None
                if horizontal_speed > 0.08:
                    return "body_not_settled", None
                if not target_aligned:
                    return "target_not_aligned", None
                return "jump_pillar_takeoff_required", None
            if body.position[1] < self.requirement.work_position[1] - 0.15:
                return "work_position_not_reached", None
            if horizontal_speed > 0.12:
                return "body_not_settled", None
            if not target_aligned:
                return "target_not_aligned", None
            if support.knowledge is not CellKnowledge.BLOCK:
                return "support_observation_pending", None
            if (_overlaps(body.body_box, destination_box)
                    or body.velocity_blocks_per_second[1] < -1.6):
                return "jump_pillar_ascending", None
        else:
            if (horizontal_error > self.requirement.work_position_tolerance
                    or abs(body.position[1] - self.requirement.work_position[1]) > 0.1):
                return "work_position_not_reached", None
            if not body.is_on_ground:
                return "body_not_grounded", None
            if self.requirement.posture is PlacementPosture.SNEAK_EDGE and not body.is_sneaking:
                return "sneak_not_confirmed", None
            if horizontal_speed > 0.08:
                return "body_not_settled", None
            if not target_aligned:
                return "target_not_aligned", None
            if support.knowledge is not CellKnowledge.BLOCK:
                return "support_observation_pending", None
        self._submitted_item_id = selection.item_id
        self._submitted_block_id = (
            self.requirement.expected_block_id
            if self.requirement.material_policy is None
            else selection.block_id
        )
        self._submitted_item_count = selection.slot_count
        self._submitted_slot = selection.slot
        self._submitted_observation_sequence = frame.body.stamp.sequence_id
        return None

    def _observe_confirmation(
        self,
        observation: ObservationSnapshotV3,
        frame: NavigationFrame,
    ) -> None:
        if (self._submitted_observation_sequence is None
                or self._submitted_movement_tick is None
                or self._submitted_item_id is None
                or self._submitted_block_id is None
                or self._submitted_item_count is None
                or self._submitted_slot is None
                or self._work_identity is None
                or self._work_window is None):
            raise ContractViolation("placement confirmation lost its submission evidence")
        if self._confirmation_expired(frame):
            self._finish_confirmation_timeout(frame)
            return
        if observation.sequence_id <= self._submitted_observation_sequence:
            self._reason = "awaiting_new_observation"
            return
        destination = frame.world.cell(self.requirement.destination)
        if destination.knowledge is CellKnowledge.BLOCK:
            assert destination.block is not None
            if destination.block.material_key != self._submitted_block_id:
                self._record_admission(
                    frame, facts_valid=False,
                    disposition=AsyncAdmissionDisposition.TERMINATED,
                )
                self._fail("unexpected_destination_block")
                return
            self._world_confirmed = True
        elif destination.knowledge is CellKnowledge.AIR:
            self._world_confirmed = False
        if observation.inventory.status is FieldStatusV0.VALID and observation.inventory.value is not None:
            inventory = observation.inventory.value
            if inventory.selected_hotbar_slot != self._submitted_slot:
                self._record_admission(
                    frame, facts_valid=False,
                    disposition=AsyncAdmissionDisposition.TERMINATED,
                )
                self._fail("selected_slot_changed")
                return
            held = inventory.main_hand
            actual_count = 0 if held.empty else held.count
            actual_id = None if held.empty else held.item_id
            if actual_count not in {
                self._submitted_item_count,
                self._submitted_item_count - 1,
            }:
                self._record_admission(
                    frame, facts_valid=False,
                    disposition=AsyncAdmissionDisposition.TERMINATED,
                )
                self._fail("inventory_count_mismatch")
                return
            if actual_count > 0 and actual_id != self._submitted_item_id:
                self._record_admission(
                    frame, facts_valid=False,
                    disposition=AsyncAdmissionDisposition.TERMINATED,
                )
                self._fail("inventory_item_changed")
                return
            self._inventory_confirmed = actual_count == self._submitted_item_count - 1
        if self._world_confirmed and self._inventory_confirmed:
            if self._confirmation_expired(frame):
                self._finish_confirmation_timeout(frame)
                return
            accepted_ns = self._clock()
            if not self._work.try_apply(self._work_identity, accepted_ns,
                                        current_scope=self._work_identity.scope):
                self._finish_confirmation_timeout(frame)
                return
            self._record_admission(
                frame, facts_valid=True,
                disposition=AsyncAdmissionDisposition.APPLIED,
                accepted_ns=accepted_ns,
            )
            self._state = PlacementState.COMPLETE
            self._reason = "placement_confirmed"
            self._retire_current_work("placement_confirmed")
            return
        if not self._world_confirmed:
            self._reason = "awaiting_world_confirmation"
        elif not self._inventory_confirmed:
            self._reason = "awaiting_inventory_confirmation"

    def _finish_confirmation_timeout(self, frame: NavigationFrame) -> None:
        if self._attempts < self.requirement.maximum_attempts:
            self._record_admission(
                frame, facts_valid=None,
                disposition=AsyncAdmissionDisposition.RECOMPUTE,
            )
            self._state = PlacementState.READY
            self._reason = "confirmation_timeout_retry"
            self._retire_current_work("confirmation_timeout_retry")
            self._clear_submission()
            return
        self._record_admission(
            frame, facts_valid=None,
            disposition=AsyncAdmissionDisposition.TERMINATED,
        )
        self._fail("confirmation_timeout")

    def _confirmation_expired(self, frame: NavigationFrame) -> bool:
        assert self._work_window is not None
        return (
            self._movement_tick(frame)
            >= self._work_window.started_movement_tick
            + self.requirement.confirmation_timeout_ticks
            or self._work.check(self._work_identity, self._clock(),
                               current_scope=self._work_identity.scope) is not WorkCheck.READY
        )

    @staticmethod
    def _movement_tick(frame: NavigationFrame) -> int:
        tick = frame.body.movement_tick_id
        return frame.body.stamp.world_tick if tick is None else tick

    def _record_admission(
        self,
        frame: NavigationFrame,
        *,
        facts_valid: bool | None,
        disposition: AsyncAdmissionDisposition,
        accepted_ns: int | None = None,
    ) -> None:
        assert self._work_identity is not None
        assert self._work_window is not None
        record = AsyncAdmissionRecord(
            self._work_identity,
            self._clock() if accepted_ns is None else accepted_ns,
            self._work_window.deadline_monotonic_ns,
            True,
            facts_valid,
            disposition,
        )
        self._last_admission = record
        if len(self._admission_records) >= 16:
            del self._admission_records[0]
        self._admission_records.append(record)

    def _retire_current_work(self, cause: str) -> WorkRetirementSummary | None:
        identity = self._work_identity
        if identity is None:
            return None
        return self._work.finish(identity, cause, self._clock())

    def _record_failed_attempt(self) -> None:
        self._attempts += 1
        if self._attempts >= self.requirement.maximum_attempts:
            self._fail("operation_attempts_exhausted")
        else:
            self._state = PlacementState.READY

    def _clear_submission(self) -> None:
        self._submitted_observation_sequence = None
        self._submitted_movement_tick = None
        self._submitted_item_id = None
        self._submitted_block_id = None
        self._submitted_item_count = None
        self._submitted_slot = None
        self._submitted_control_sequence = None
        self._pending_hotbar_slot = None
        self._world_confirmed = False
        self._inventory_confirmed = False

    def _fail(
        self,
        reason: str,
        *,
        failure_kind: PlacementFailureKind = PlacementFailureKind.TERMINAL,
    ) -> None:
        if type(failure_kind) is not PlacementFailureKind:
            raise ContractViolation("placement failure kind must be typed")
        self._state = PlacementState.FAILED
        self._reason = reason
        self._failure_kind = failure_kind
        self._last_proposed_sequence = None
        self._retire_current_work(reason)


from mc2p.motion_nav import hand as _hand
