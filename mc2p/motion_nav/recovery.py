"""Choose a fully replayed recovery program without acquiring body ownership.

受力反方向优先（用户提出，2026-10-26）；刚受冲量时速度即受力方向。
"""
from __future__ import annotations

from dataclasses import dataclass, field
import math

from mc2p.contracts.action_v1 import MovementV1
from mc2p.motion_nav.block_motion_traits import BlockMotionCatalog, default_block_motion_catalog
from mc2p.motion_nav.body_state import BODY_STATE_DECLARATIONS, RecoveryCandidate, classify_body_state
from mc2p.motion_nav.hazards import (
    HazardAccumulator, HazardGrade, HazardPermission, hazard_severity,
    is_hazard_acceptable, summarize_hazards,
)
from mc2p.motion_nav.physics_types import PhysicsState
from mc2p.motion_nav.safety import (
    GroundSafetyEvaluation, RecoveryPhysicsContext, RecoveryProgramEvaluation, RecoveryProgramTick,
    evaluate_recovery_program,
)
from mc2p.motion_nav.world_model import BlockPos, CellKnowledge, WorldView


@dataclass(frozen=True, slots=True)
class RecoveryCandidateSummary:
    """grade is only a lower bound when grade_is_final is False."""
    name: str
    group: str
    grade: HazardGrade
    completed: bool
    reason: str
    pruned: bool = False
    grade_is_final: bool = True


@dataclass(frozen=True, slots=True)
class RecoveryCandidateResult:
    name: str
    group: str
    grade: HazardGrade
    evaluation: RecoveryProgramEvaluation
    expected_damage_points: float

    @property
    def program(self) -> tuple[RecoveryProgramTick, ...]:
        return self.evaluation.program

    @property
    def trajectory(self) -> tuple[PhysicsState, ...]:
        return self.evaluation.trajectory

    @property
    def final_state(self) -> PhysicsState:
        return self.evaluation.final_state


@dataclass(frozen=True, slots=True)
class RecoveryChoice:
    selected: RecoveryCandidateResult | None
    acceptable: bool
    reason: str
    candidates: tuple[RecoveryCandidateSummary, ...]


@dataclass(slots=True)
class _RecoveryQueryContext:
    state: PhysicsState
    world: WorldView
    remaining_damage_points: float
    current_health_points: float
    permission: HazardPermission = HazardPermission()
    preferred_supports: frozenset[BlockPos] = frozenset()
    world_min_y: int | None = None
    catalog: BlockMotionCatalog | None = None
    recovery_world: RecoveryPhysicsContext = field(init=False)

    def __post_init__(self):
        if self.catalog is None:
            self.catalog = default_block_motion_catalog()
        self.recovery_world = RecoveryPhysicsContext(self.world)


def _on_preferred_support(state, context):
    world, preferred = context.world, context.preferred_supports
    if not preferred:
        return False
    body = state.body_box
    for position in context.recovery_world.support(body).dependencies:
        if position not in preferred:
            continue
        fact = context.recovery_world.query_cache.cell(position)
        if fact.knowledge is not CellKnowledge.BLOCK or fact.block is None:
            continue
        if any(abs(box.max_y - body.min_y) <= .05
               and min(box.max_x, body.max_x) > max(box.min_x, body.min_x)
               and min(box.max_z, body.max_z) > max(box.min_z, body.min_z)
               for box in fact.block.world_boxes(position)):
            return True
    return False


def _candidate_rank(context, candidate, final, grade, damage, index):
    return (
        hazard_severity(grade), damage if grade is HazardGrade.OVER_BUDGET else 0.,
        candidate.name != "neutral",
        not _on_preferred_support(final, context), index,
    )


def _ordered_candidates(state, candidates):
    """Neutral, opposite-velocity directions, then declared ground programs."""
    vx, _, vz = state.velocity_blocks_per_tick
    directions = [candidate for candidate in candidates if candidate.group == "air16"]
    directions.sort(key=lambda candidate: -(
        (-vx) * (-math.sin(candidate.yaw_radians))
        + (-vz) * math.cos(candidate.yaw_radians)))
    # Stable sorting preserves declaration order for ties and zero velocity.
    return tuple([candidate for candidate in candidates if candidate.name == "neutral"]
                 + directions
                 + [candidate for candidate in candidates
                    if candidate.name != "neutral" and candidate.group != "air16"])


def _evaluate_candidate(context: _RecoveryQueryContext, candidate: RecoveryCandidate,
                        index: int, best: RecoveryCandidateResult | None = None,
                        best_key: tuple | None = None):
    """Return a full result, or an explicitly pruned lower-bound summary."""
    accumulator = HazardAccumulator(
        context.world, remaining_damage_points=context.remaining_damage_points,
        current_health_points=context.current_health_points, catalog=context.catalog,
        world_min_y=context.world_min_y, recovery_world=context.recovery_world,
    )

    def can_still_win(grade):
        if candidate.name == "neutral" and best is None:
            return True
        if hazard_severity(grade) == hazard_severity(HazardGrade.LETHAL):
            return False
        if best_key is None:
            return True
        # Until the final body is known, any preferred support may still be
        # reached. Only prune when this optimistic rank cannot beat the best.
        damage = accumulator.prior_damage_points if grade is HazardGrade.OVER_BUDGET else 0.
        lower = (hazard_severity(grade), damage, candidate.name != "neutral",
                 not bool(context.preferred_supports), index)
        return lower < best_key

    def observe(state):
        accumulator.append(state)
        return can_still_win(accumulator.grade)

    def before_release(final):
        if not can_still_win(accumulator.grade):
            return False
        return best_key is None or _candidate_rank(
            context, candidate, final, accumulator.grade, accumulator.prior_damage_points, index,
        ) < best_key

    evaluation = evaluate_recovery_program(
        context.state, context.world, candidate, recovery_world=context.recovery_world,
        observer=observe, before_release=before_release,
    )
    if evaluation.pruned:
        return None, RecoveryCandidateSummary(
            candidate.name, candidate.group, accumulator.grade, False, evaluation.reason,
            pruned=True, grade_is_final=False,
        )
    if accumulator.previous is None:
        # Invalid starts can end before the first observer call. Their known
        # body hazards still belong to the result, including lethal contact.
        for state in evaluation.trajectory:
            accumulator.append(state)
    trajectory = evaluation.trajectory
    failure = evaluation.failure
    if evaluation.release is not None and evaluation.release.rollout is not None:
        tail = evaluation.release.rollout
        trajectory += tail.trajectory[1:]
        for state in tail.trajectory[1:]:
            accumulator.append(state)
        failure = tail.failure or failure
    hazard_evaluation = GroundSafetyEvaluation(
        evaluation.completed,
        failure if failure in {"missing_world", "unsupported_physics", "invalid_start_state"}
        else None, trajectory, None, evaluation.missing_cells,
    )
    hazards = summarize_hazards(
        hazard_evaluation, context.world,
        remaining_damage_points=context.remaining_damage_points,
        current_health_points=context.current_health_points, catalog=context.catalog,
        world_min_y=context.world_min_y, accumulator=accumulator,
    )
    grade = hazards.grade
    if not evaluation.completed:
        grade = max((grade, HazardGrade.UNKNOWN), key=hazard_severity)
    damage = sum(
        hit.expected_damage_points if hit.expected_damage_points is not None else math.inf
        for hit in hazards.hits
        if hit.expected_damage_points is not None or hit.grade is HazardGrade.OVER_BUDGET
    )
    return RecoveryCandidateResult(candidate.name, candidate.group, grade, evaluation, damage), \
        RecoveryCandidateSummary(candidate.name, candidate.group, grade,
                                 evaluation.completed, evaluation.reason)


def choose_recovery(
    state: PhysicsState, world: WorldView, *, remaining_damage_points: float,
    current_health_points: float, permission: HazardPermission = HazardPermission(),
    preferred_supports: frozenset[BlockPos] = frozenset(), world_min_y: int | None = None,
) -> RecoveryChoice:
    """Compare consequences, over-budget damage, neutral input and route support.

    Every comparison uses hazards.hazard_severity: proved OVER_BUDGET harm
    precedes UNKNOWN, and an incomplete program is at least UNKNOWN. Prefix
    severity only increases, so optimistic lower-bound pruning remains exact.
    Permission marks acceptance; it never changes ranking and never makes a
    lethal program selectable.
    A dominated candidate reports only its proved grade lower bound. The
    selected candidate retains the complete program and release proof. The
    first fully verified SAFE candidate ends evaluation immediately.
    """
    declaration = BODY_STATE_DECLARATIONS[classify_body_state(state)]
    if not declaration.physics_supported:
        return RecoveryChoice(None, False, "unsupported_body_state", ())
    context = _RecoveryQueryContext(state, world, remaining_damage_points,
                                    current_health_points, permission,
                                    preferred_supports, world_min_y)
    summaries = []
    best = None
    best_key = None
    for index, candidate in enumerate(_ordered_candidates(state, declaration.recovery_candidates)):
        result, summary = _evaluate_candidate(context, candidate, index, best, best_key)
        summaries.append(summary)
        if result is None or hazard_severity(result.grade) == hazard_severity(HazardGrade.LETHAL):
            continue
        ranking = _candidate_rank(
            context, candidate, result.final_state, result.grade, result.expected_damage_points, index,
        )
        if best_key is None or ranking < best_key:
            best_key = ranking
            best = result
        if hazard_severity(result.grade) == hazard_severity(HazardGrade.SAFE):
            break
    if best is None:
        return RecoveryChoice(None, False, "no_nonlethal_candidate", tuple(summaries))
    acceptable = is_hazard_acceptable(best.grade, permission)
    return RecoveryChoice(best, acceptable, "selected" if acceptable else "risk_not_permitted",
                          tuple(summaries))


def recovery_tick_input(
    state: PhysicsState, world: WorldView, *, remaining_damage_points: float,
    current_health_points: float, preferred_supports: frozenset[BlockPos] = frozenset(),
) -> tuple[MovementV1, float | None, RecoveryChoice]:
    """Recheck the actual body and execute only the selected program's first tick.

    An unacceptable choice still carries the least harmful available input.
    No program cursor or recovery ownership survives this call.
    """
    choice = choose_recovery(
        state, world, remaining_damage_points=remaining_damage_points,
        current_health_points=current_health_points, preferred_supports=preferred_supports,
    )
    selected = choice.selected
    if selected is None or not selected.program:
        return MovementV1(), None, choice
    first = selected.program[0]
    yaw = first.yaw_radians
    delta = math.atan2(math.sin(yaw-state.yaw_radians), math.cos(yaw-state.yaw_radians))
    return first.movement, (yaw if abs(delta) > 1e-12 else None), choice


def recovery_route_supports(route, action_index: int, world: WorldView) -> frozenset[BlockPos]:
    """Read known supporting blocks beneath the remaining planned path points."""
    if route is None:
        return frozenset()
    # Local import: capability registration itself imports the controllers.
    from mc2p.motion_nav.actions.registry import action_spec
    from mc2p.motion_nav.world_model import Aabb

    supports = set()
    for action in route.actions[action_index:]:
        fixed = action_spec(action).following_fixed_route(action)
        points = ([(p.x, p.y, p.z) for p in fixed.points] if fixed is not None
                  else [action_spec(action).segment_end_position(action)])
        for x, y, z in points:
            # All current capabilities use the standing player's 0.6-wide feet.
            for bx in range(math.floor(x-.3), math.ceil(x+.3)):
                for bz in range(math.floor(z-.3), math.ceil(z+.3)):
                    position = (bx, math.floor(y-1e-7), bz)
                    fact = world.cell(position)
                    if fact.knowledge is not CellKnowledge.BLOCK or fact.block is None:
                        continue
                    feet = Aabb(x-.3, y, z-.3, x+.3, y+1.8, z+.3)
                    if any(abs(box.max_y-y) <= .05
                           and min(box.max_x, feet.max_x) > max(box.min_x, feet.min_x)
                           and min(box.max_z, feet.max_z) > max(box.min_z, feet.min_z)
                           for box in fact.block.world_boxes(position)):
                        supports.add(position)
    return frozenset(supports)
