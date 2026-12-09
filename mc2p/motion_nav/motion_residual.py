"""Compare observed player motion with B09-R prediction from applied inputs.

This module does not infer a damage source.  It answers the narrower question:
given the last accepted state, the exact inputs consumed by Minecraft and the
known collision world, did the body move as the current physics model predicts?
"""
from __future__ import annotations

from dataclasses import dataclass, replace
from enum import StrEnum
import math
from typing import Mapping, TYPE_CHECKING

from mc2p.contracts.action_receipt import ClientInputApplicationV1
from mc2p.contracts.action_v1 import MovementV1
from mc2p.contracts.common import ContractViolation
from mc2p.motion_nav.online_motion import (
    InputApplicationLedger,
    MotionTickPhase,
    StateAnchor,
)
from mc2p.motion_nav.physics_1_21 import step
from mc2p.motion_nav.physics_adapter import PhysicsWorldView
from mc2p.motion_nav.physics_adapter import build_physics_state
from mc2p.motion_nav.physics_types import (
    CalculationStatus,
    JAVA_1_21_RULESET,
    PhysicsRuleset,
    PhysicsState,
    StepResult,
    TickInput,
)
from mc2p.motion_nav.thin_snow import thin_snow_foundations_along
from mc2p.motion_nav.world_model import BlockPos
from mc2p.motion_nav.runtime_adapter import NavigationFrame
from mc2p.contracts.observation_v3 import ObservationSnapshotV3

if TYPE_CHECKING:
    from mc2p.motion_nav.safety import GroundMaterialProof


class MotionResidualStatus(StrEnum):
    MATCHED = "matched"
    DEVIATION = "deviation"
    NEEDS_INPUT = "needs_input"
    NEEDS_WORLD = "needs_world"
    UNSUPPORTED = "unsupported"
    INVALID_INPUT = "invalid_input"


@dataclass(frozen=True, slots=True)
class MotionResidualThresholds:
    """Provisional shadow-mode thresholds for ordinary Java 1.21 movement.

    They are deliberately explicit.  Fabric evidence may tighten or widen them,
    but callers cannot silently use a different definition of external motion.
    """

    position_blocks: float = 0.08
    velocity_blocks_per_tick: float = 0.08

    def __post_init__(self) -> None:
        for name in ("position_blocks", "velocity_blocks_per_tick"):
            value = getattr(self, name)
            if type(value) not in (int, float) or not math.isfinite(float(value)) \
                    or value < 0:
                raise ContractViolation("motion residual thresholds must be finite and nonnegative")


DEFAULT_MOTION_RESIDUAL_THRESHOLDS = MotionResidualThresholds()

_ORDINARY_PLAYER_ASSUMPTIONS = {
    "jumping_cooldown_ticks": 0,
    "movement_speed_attribute": 0.1,
    "step_height_blocks": 0.6,
    "gravity_attribute": 0.08,
    "jump_strength_attribute": 0.42,
}
_RELEASED_INPUT = MovementV1()


@dataclass(frozen=True, slots=True)
class MotionResidualResult:
    status: MotionResidualStatus
    anchor_tick: int
    observed_tick: int
    predicted_state: PhysicsState | None = None
    position_error_blocks: float | None = None
    velocity_error_blocks_per_tick: float | None = None
    contact_mismatch: bool = False
    dependencies: tuple[BlockPos, ...] = ()
    missing_ticks: tuple[int, ...] = ()
    missing_cells: tuple[BlockPos, ...] = ()
    reasons: tuple[str, ...] = ()
    material_uncertain: bool = False

    def __post_init__(self) -> None:
        if type(self.status) is not MotionResidualStatus:
            raise ContractViolation("motion residual status must be typed")
        if type(self.anchor_tick) is not int or self.anchor_tick < 0 \
                or type(self.observed_tick) is not int or self.observed_tick < 0:
            raise ContractViolation("motion residual ticks must be nonnegative integers")
        complete = self.status in {
            MotionResidualStatus.MATCHED, MotionResidualStatus.DEVIATION,
        }
        if complete != (type(self.predicted_state) is PhysicsState):
            raise ContractViolation("only a complete residual can carry predicted state")
        if complete != (
            self.position_error_blocks is not None
            and self.velocity_error_blocks_per_tick is not None
        ):
            raise ContractViolation("complete residual requires numeric errors")
        for value in (self.position_error_blocks, self.velocity_error_blocks_per_tick):
            if value is not None and (not math.isfinite(value) or value < 0):
                raise ContractViolation("motion residual errors must be finite and nonnegative")
        if self.status is MotionResidualStatus.NEEDS_INPUT and not self.missing_ticks:
            raise ContractViolation("missing input result requires missing ticks")
        if self.status is MotionResidualStatus.NEEDS_WORLD and not self.missing_cells:
            raise ContractViolation("missing world result requires missing cells")
        if self.status in {
            MotionResidualStatus.UNSUPPORTED, MotionResidualStatus.INVALID_INPUT,
        } and not self.reasons:
            raise ContractViolation("incomplete residual result requires reasons")

    @property
    def has_external_motion(self) -> bool:
        return self.status is MotionResidualStatus.DEVIATION


def _magnitude(values: tuple[float, float, float]) -> float:
    return math.sqrt(sum(float(value) * float(value) for value in values))


def _difference(
    left: tuple[float, float, float], right: tuple[float, float, float],
) -> tuple[float, float, float]:
    return tuple(float(a) - float(b) for a, b in zip(left, right))


def _compare_states(
    start_tick: int, observed: PhysicsState, predicted: PhysicsState,
    dependencies: set[BlockPos], thresholds: MotionResidualThresholds,
    *, within_material_proof: bool | None = None,
) -> MotionResidualResult:
    position_error = _magnitude(_difference(observed.position, predicted.position))
    velocity_error = _magnitude(_difference(
        observed.velocity_blocks_per_tick, predicted.velocity_blocks_per_tick,
    ))
    contact_mismatch = (
        observed.on_ground != predicted.on_ground
        or observed.horizontal_collision != predicted.horizontal_collision
        or observed.vertical_collision != predicted.vertical_collision
    )
    if within_material_proof is None:
        deviated = (
            position_error > thresholds.position_blocks
            or velocity_error > thresholds.velocity_blocks_per_tick
            or contact_mismatch
        )
    else:
        deviated = not within_material_proof
        contact_mismatch = deviated and contact_mismatch
    return MotionResidualResult(
        MotionResidualStatus.DEVIATION if deviated else MotionResidualStatus.MATCHED,
        start_tick, observed.movement_tick_id, predicted, position_error,
        velocity_error, contact_mismatch, tuple(sorted(dependencies)),
        material_uncertain=within_material_proof is not None,
    )


def _matches_movement(sample: ClientInputApplicationV1, movement: MovementV1) -> bool:
    return (sample.forward, sample.strafe, sample.jump, sample.sneak, sample.sprint) == (
        movement.forward, movement.strafe, movement.jump, movement.sneak, movement.sprint,
    )


def _neutral_release_sample(sample: ClientInputApplicationV1) -> bool:
    return sample.state in {"neutral", "lease_exhausted", "expired"} and (
        _matches_movement(sample, _RELEASED_INPUT)
    )


def _matches_yaw(left: float, right: float) -> bool:
    return abs(math.remainder(left - right, math.tau)) <= 1.e-6


def _material_residual(
    proof: GroundMaterialProof, request: int, start_tick: int,
    before_cell_sample: PhysicsState, observed: PhysicsState,
    ledger: InputApplicationLedger, world: PhysicsWorldView, yaw: float,
    missing: StepResult, dependencies: set[BlockPos], thresholds: MotionResidualThresholds,
    replayed_states: Mapping[int, PhysicsState],
) -> MotionResidualResult | None:
    """Use an admitted material envelope only for its real movement receipts."""
    failed_tick = before_cell_sample.movement_tick_id + 1
    record = ledger.record(request)
    earliest = proof.start_movement_tick + 1
    last = observed.movement_tick_id
    foundations = {source.floor_cell for source in proof.thin_snow_foundations}
    remaining = set(missing.missing_cells) - foundations
    if (
        record is None or record.session != observed.session
        or record.requested_first_tick < earliest
        or record.latest_allowed_first_tick > proof.latest_first_tick
        or record.action.movement != proof.command or record.action.safe_default is not None
        or record.action.valid_for_ticks > proof.control_ticks
        or not earliest <= failed_tick <= last
        or not remaining.issubset(missing.missing_material_cells)
        or not remaining.issubset(proof.material_cells)
    ):
        return None
    active_ticks = tuple(tick for tick in record.applied_ticks if tick <= last)
    if not active_ticks:
        return None
    actual_first = active_ticks[0]
    last_active = active_ticks[-1]
    if (not record.requested_first_tick <= actual_first <= record.latest_allowed_first_tick
            or active_ticks != tuple(range(actual_first, last_active + 1))
            or last_active >= actual_first + record.action.valid_for_ticks
            or (actual_first <= failed_tick <= last_active
                and not _matches_yaw(yaw, proof.movement_yaw_radians))):
        return None
    for tick in range(actual_first, last + 1):
        sample = ledger.sample(tick)
        if sample is None:
            return None
        if tick > last_active:
            if not _neutral_release_sample(sample):
                return None
        elif (sample.request_sequence_id != request
                or sample.state not in {"leased", "neutral"}
                or not _matches_movement(sample, proof.command)):
            return None

    envelope = proof
    if actual_first == earliest + 1:
        prior_sample = ledger.sample(earliest)
        if prior_sample is None:
            return None
        prior_movement = _RELEASED_INPUT
        if not _neutral_release_sample(prior_sample):
            prior_request = prior_sample.request_sequence_id
            if prior_sample.state != "leased" or prior_request in (None, request):
                return None
            prior_record = ledger.record(prior_request)
            if (prior_record is None or prior_record.session != observed.session
                    or earliest not in prior_record.applied_ticks
                    or not _matches_movement(prior_sample, prior_record.action.movement)):
                return None
            prior_movement = prior_record.action.movement

        prior = replayed_states.get(earliest)
        look_delta = math.radians(record.action.look.yaw_delta_degrees)
        if failed_tick == earliest:
            prior_yaw = yaw
        elif prior is not None:
            prior_yaw = prior.yaw_radians
        else:
            # A later anchor includes the activation look. Undo it and any
            # first-use looks carried by intervening neutral releases.
            prior_yaw = before_cell_sample.yaw_radians - look_delta
            for tick in range(last_active + 1, failed_tick):
                sample = ledger.sample(tick)
                if sample.state == "neutral" and sample.request_sequence_id is not None:
                    release_record = ledger.record(sample.request_sequence_id)
                    if release_record is None or release_record.session != observed.session:
                        return None
                    if release_record.applied_ticks and release_record.applied_ticks[0] == tick:
                        prior_yaw -= math.radians(release_record.action.look.yaw_delta_degrees)

        branch = proof.delayed_branch_for(prior_movement, prior_yaw)
        if (branch is None
                or not _matches_yaw(prior_yaw + look_delta, proof.movement_yaw_radians)
                or (prior is not None and not branch.contains_prior(prior))):
            return None
        envelope = branch
    elif actual_first != earliest:
        return None

    if not proof.matches(world):
        return None
    before_release = last_active if failed_tick > last_active + 1 else None
    if failed_tick > actual_first and not envelope.contains(
        before_cell_sample, last_active_tick=before_release,
    ):
        # A predecessor observation already outside the original input window
        # cannot be justified by proving that old input again.
        return None
    release = last_active if last > last_active else None
    reference = envelope.reference_state(last, last_active_tick=release)
    if reference is None:
        return None
    return _compare_states(
        start_tick, observed, reference, dependencies.union(proof.dependencies), thresholds,
        within_material_proof=envelope.contains(observed, last_active_tick=release),
    )


def _stationary_ground_material_residual(
    previous: PhysicsState, observed: PhysicsState,
    samples: tuple[ClientInputApplicationV1, ...], world: PhysicsWorldView,
    missing: StepResult, dependencies: set[BlockPos], thresholds: MotionResidualThresholds,
) -> MotionResidualResult | None:
    """Refresh a stationary observed contact before a proved command is submitted."""
    if (previous.position != observed.position or not all(
            state.on_ground and state.vertical_collision and not state.horizontal_collision
            and state.pose == "standing" and not state.sprinting and not state.sneaking
            and all(abs(state.velocity_blocks_per_tick[axis]) < .003 for axis in (0, 2))
            for state in (previous, observed)) or not all(_neutral_release_sample(s) for s in samples)):
        return None
    sources = thin_snow_foundations_along(world._world, observed.position, observed.position,
                                        half_width=observed.body_width / 2.)
    known_envelope_cells = set(missing.missing_material_cells)
    known_envelope_cells.update(source.floor_cell for source in sources)
    if not set(missing.missing_cells).issubset(known_envelope_cells):
        return None

    from mc2p.motion_nav.safety import verify_ground_material_window

    checked = verify_ground_material_window(
        previous, _RELEASED_INPUT, world, control_ticks=1, profile=None,
        allows_transition=lambda _, after: after.position[::2] == observed.position[::2],
        allows_bounds=lambda low, high: low[::2] == high[::2] == observed.position[::2],
        thin_snow_foundations=sources,
    )
    proof = checked.material_proof
    tick = previous.movement_tick_id + 1
    if proof is None or not proof.contains(replace(observed, movement_tick_id=tick)):
        return None
    reference = proof.reference_state(tick)
    assert reference is not None
    reference = replace(reference, movement_tick_id=observed.movement_tick_id,
                        jumping_cooldown_ticks=max(0, previous.jumping_cooldown_ticks
                                                   - len(samples)))
    return _compare_states(previous.movement_tick_id, observed, reference,
                           dependencies.union(proof.dependencies), thresholds,
                           within_material_proof=True)


def calculate_motion_residual(
    anchor: StateAnchor,
    observed_state: PhysicsState,
    ledger: InputApplicationLedger,
    world: PhysicsWorldView,
    *,
    ruleset: PhysicsRuleset = JAVA_1_21_RULESET,
    thresholds: MotionResidualThresholds = DEFAULT_MOTION_RESIDUAL_THRESHOLDS,
    material_proofs: Mapping[int, GroundMaterialProof] | None = None,
) -> MotionResidualResult:
    """Replay the consumed movement ticks and compare their final body state."""
    if (type(anchor) is not StateAnchor or type(observed_state) is not PhysicsState
            or type(ledger) is not InputApplicationLedger
            or type(world) is not PhysicsWorldView
            or type(ruleset) is not PhysicsRuleset
            or type(thresholds) is not MotionResidualThresholds):
        raise ContractViolation("motion residual requires typed inputs")
    start_tick = anchor.movement_tick_id
    end_tick = observed_state.movement_tick_id
    if (anchor.phase is not MotionTickPhase.AFTER_MOVEMENT
            or end_tick <= start_tick
            or anchor.session != observed_state.session
            or world.session != anchor.session
            or anchor.ruleset_id != ruleset.ruleset_id
            or observed_state.ruleset_id != ruleset.ruleset_id
            or anchor.state_schema != ruleset.state_schema
            or observed_state.state_schema != ruleset.state_schema):
        return MotionResidualResult(
            MotionResidualStatus.INVALID_INPUT, start_tick, end_tick,
            reasons=("anchor_or_identity_not_comparable",),
        )

    first_tick = start_tick + 1
    samples = ledger.samples_between(first_tick, end_tick)
    samples_by_tick = {sample.movement_tick_id: sample for sample in samples}
    missing_ticks = tuple(
        tick for tick in range(first_tick, end_tick + 1)
        if tick not in samples_by_tick
    )
    if missing_ticks:
        return MotionResidualResult(
            MotionResidualStatus.NEEDS_INPUT, start_tick, end_tick,
            missing_ticks=missing_ticks,
        )

    predicted = anchor.physics_state
    replayed_states = {start_tick: predicted} if material_proofs else {}
    dependencies: set[BlockPos] = set()
    for tick in range(first_tick, end_tick + 1):
        sample = samples_by_tick[tick]
        yaw = predicted.yaw_radians
        if sample.request_sequence_id is not None:
            record = ledger.record(sample.request_sequence_id)
            if record is None or record.session != anchor.session or not record.applied_ticks:
                return MotionResidualResult(
                    MotionResidualStatus.NEEDS_INPUT, start_tick, end_tick,
                    missing_ticks=(tick,),
                )
            if tick == min(record.applied_ticks):
                yaw += math.radians(record.action.look.yaw_delta_degrees)
        tick_input = TickInput(
            float(sample.forward), float(sample.strafe), sample.jump,
            sample.sneak, sample.sprint, yaw,
        )
        result = step(predicted, tick_input, world, ruleset)
        dependencies.update(result.dependencies)
        if result.status is CalculationStatus.NEEDS_WORLD:
            if material_proofs:
                request = sample.request_sequence_id
                candidates = {}
                if request is not None and request in material_proofs:
                    candidates[request] = material_proofs[request]
                for later_tick in range(tick + 1, end_tick + 1):
                    later_request = samples_by_tick[later_tick].request_sequence_id
                    if later_request is not None and later_request in material_proofs:
                        candidates.setdefault(later_request, material_proofs[later_request])
                if _neutral_release_sample(sample):
                    for sequence in reversed(tuple(material_proofs)):
                        candidates.setdefault(sequence, material_proofs[sequence])
                for sequence, evidence in candidates.items():
                    bounded = _material_residual(
                        evidence, sequence, start_tick, predicted, observed_state,
                        ledger, world, yaw, result, dependencies, thresholds, replayed_states,
                    )
                    if bounded is not None:
                        return bounded
            resting = _stationary_ground_material_residual(
                anchor.physics_state, observed_state, samples, world, result, dependencies, thresholds,
            )
            if resting is not None:
                return resting
            return MotionResidualResult(
                MotionResidualStatus.NEEDS_WORLD, start_tick, end_tick,
                dependencies=tuple(sorted(dependencies)),
                missing_cells=result.missing_cells,
            )
        if result.status is CalculationStatus.UNSUPPORTED:
            return MotionResidualResult(
                MotionResidualStatus.UNSUPPORTED, start_tick, end_tick,
                dependencies=tuple(sorted(dependencies)),
                reasons=result.unsupported_reasons,
            )
        if result.status is not CalculationStatus.OK or result.next_state is None:
            return MotionResidualResult(
                MotionResidualStatus.INVALID_INPUT, start_tick, end_tick,
                dependencies=tuple(sorted(dependencies)),
                reasons=result.invalid_reasons or ("physics_step_failed",),
            )
        predicted = result.next_state
        if material_proofs:
            replayed_states[tick] = predicted

    return _compare_states(
        start_tick, observed_state, predicted, dependencies, thresholds,
    )


class MotionResidualTracker:
    """Maintain one observation anchor while keeping every comparison bounded."""

    def __init__(
        self,
        *,
        ruleset: PhysicsRuleset = JAVA_1_21_RULESET,
        thresholds: MotionResidualThresholds = DEFAULT_MOTION_RESIDUAL_THRESHOLDS,
        maximum_replay_ticks: int = 8,
    ) -> None:
        if type(ruleset) is not PhysicsRuleset \
                or type(thresholds) is not MotionResidualThresholds:
            raise ContractViolation("motion residual tracker requires typed policy")
        if type(maximum_replay_ticks) is not int or maximum_replay_ticks < 1:
            raise ContractViolation("motion residual replay bound must be positive")
        self._ruleset = ruleset
        self._thresholds = thresholds
        self._maximum_replay_ticks = maximum_replay_ticks
        self._anchor: StateAnchor | None = None
        self._last_sequence_id: int | None = None
        self._material_proofs: dict[int, GroundMaterialProof] = {}

    @property
    def anchor(self) -> StateAnchor | None:
        return self._anchor

    def reset(self) -> None:
        self._anchor = None
        self._last_sequence_id = None
        self._material_proofs.clear()

    def register_ground_material_proof(
        self, control_sequence: int, proof: GroundMaterialProof,
    ) -> None:
        """Remember the envelope for a navigation movement selected by Runtime."""
        if len(self._material_proofs) >= self._maximum_replay_ticks:
            self._material_proofs.pop(next(iter(self._material_proofs)))
        self._material_proofs[control_sequence] = proof

    def observe(
        self,
        snapshot: ObservationSnapshotV3,
        frame: NavigationFrame,
        ledger: InputApplicationLedger,
    ) -> MotionResidualResult | None:
        if (type(snapshot) is not ObservationSnapshotV3
                or type(frame) is not NavigationFrame
                or type(ledger) is not InputApplicationLedger):
            raise ContractViolation("motion residual tracker requires formal observation data")
        own = snapshot.self_state.value
        if own is None or own.movement_tick_id is None:
            self.reset()
            return None
        build = build_physics_state(
            frame, self._ruleset, _ORDINARY_PLAYER_ASSUMPTIONS,
        )
        if build.state is None:
            self.reset()
            return None
        observed = replace(build.state, movement_tick_id=own.movement_tick_id)
        previous = self._anchor
        if (previous is None or previous.session != frame.session
                or self._last_sequence_id is None):
            self._material_proofs.clear()
            self._set_anchor(snapshot, observed)
            return None
        if snapshot.sequence_id == self._last_sequence_id:
            return None
        if snapshot.sequence_id < self._last_sequence_id:
            raise ContractViolation("motion residual observation sequence regressed")
        if observed.movement_tick_id - previous.movement_tick_id \
                > self._maximum_replay_ticks:
            self._set_anchor(snapshot, observed)
            return MotionResidualResult(
                MotionResidualStatus.INVALID_INPUT,
                previous.movement_tick_id,
                observed.movement_tick_id,
                reasons=("residual_replay_window_exceeded",),
            )
        result = calculate_motion_residual(
            previous, observed, ledger,
            PhysicsWorldView(frame.world, self._ruleset),
            ruleset=self._ruleset, thresholds=self._thresholds,
            material_proofs=self._material_proofs,
        )
        self._last_sequence_id = snapshot.sequence_id
        if result.status in {
            MotionResidualStatus.NEEDS_INPUT,
            MotionResidualStatus.NEEDS_WORLD,
        }:
            # Receipts and explicit air queries can complete this same interval
            # on a later observation.  Keep the last proved state as the anchor
            # instead of silently forgetting the unexplained tick.
            return result
        # Public observation owns position, velocity, pose and contacts.  The
        # calculator carries forward the one hidden tick state we currently
        # model (jump cooldown) when its replay was complete.
        anchored = observed
        if result.predicted_state is not None:
            anchored = replace(
                observed,
                jumping_cooldown_ticks=(
                    result.predicted_state.jumping_cooldown_ticks
                ),
            )
        self._set_anchor(snapshot, anchored)
        return result

    def _set_anchor(
        self, snapshot: ObservationSnapshotV3, state: PhysicsState,
    ) -> None:
        self._anchor = StateAnchor(
            state.session, snapshot.sequence_id, state.movement_tick_id,
            MotionTickPhase.AFTER_MOVEMENT, None, None,
            self._ruleset.ruleset_id, self._ruleset.state_schema,
            "mc2p.input-projection.v1", state,
            (None if snapshot.self_state.value is None
             else snapshot.self_state.value.health_points),
            (None if snapshot.self_state.value is None
             else snapshot.self_state.value.absorption_points),
        )
        self._last_sequence_id = snapshot.sequence_id
