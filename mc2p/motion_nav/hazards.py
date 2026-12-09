"""Describe trajectory consequences without changing movement decisions.

This module reads existing evaluations and world facts; it never runs physics.
Ticks are movement tick ids, positions are the body's feet at that tick. A
failure without a trajectory may identify a hazard with no locatable hit.
Missing trajectories and invalid starts prevent a conclusion of safety.
"""
from __future__ import annotations

from dataclasses import dataclass
from enum import IntEnum
import math
from typing import Callable

from mc2p.contracts.common import ContractViolation
from mc2p.motion_nav.block_motion_traits import (
    BlockMotionCatalog, MotionEffect, default_block_motion_catalog,
)
from mc2p.motion_nav.body_state import (
    BODY_STATE_DECLARATIONS, PHYSICS_POSES, classify_body_state,
)
from mc2p.motion_nav.geometry import query_support
from mc2p.motion_nav.motion_risk import landing_damage_points
from mc2p.motion_nav.physics_types import PhysicsState
from mc2p.motion_nav.safety import GroundSafetyEvaluation, RecoveryPhysicsContext
from mc2p.motion_nav.world_model import Aabb, CellKnowledge, WorldView


class HazardGrade(IntEnum):
    UNKNOWN = -1
    SAFE = 0
    WITHIN_BUDGET = 1
    OVER_BUDGET = 2
    LETHAL = 3


@dataclass(frozen=True, slots=True)
class HazardPermission:
    allow_unknown: bool = False
    allow_over_budget: bool = False
    allow_lethal: bool = False

    def __post_init__(self) -> None:
        if any(type(value) is not bool for value in (
                self.allow_unknown, self.allow_over_budget, self.allow_lethal)):
            raise ContractViolation("hazard permissions must be explicit booleans")


def is_hazard_acceptable(
    grade: HazardGrade, permission: HazardPermission = HazardPermission(),
) -> bool:
    """Each exceptional consequence needs its own explicit permission."""
    if type(grade) is not HazardGrade or type(permission) is not HazardPermission:
        raise ContractViolation("hazard acceptance requires a grade and permission")
    return {
        HazardGrade.UNKNOWN: permission.allow_unknown,
        HazardGrade.SAFE: True,
        HazardGrade.WITHIN_BUDGET: True,
        HazardGrade.OVER_BUDGET: permission.allow_over_budget,
        HazardGrade.LETHAL: permission.allow_lethal,
    }[grade]


@dataclass(frozen=True, slots=True)
class HazardHit:
    hazard_name: str
    tick: int | None
    position: tuple[float, float, float] | None
    grade: HazardGrade
    expected_damage_points: float | None = None


@dataclass(frozen=True, slots=True)
class HazardSummary:
    hits: tuple[HazardHit, ...]
    grade: HazardGrade


@dataclass(frozen=True, slots=True)
class HazardOccurrence:
    """A detected event; damage is known only for ordinary landings."""
    tick: int | None
    position: tuple[float, float, float] | None
    expected_damage_points: float | None = None
    prior_damage_points: float = 0.


@dataclass(frozen=True, slots=True)
class HazardContext:
    evaluation: GroundSafetyEvaluation | None
    trajectory: tuple[PhysicsState, ...]
    world: WorldView
    catalog: BlockMotionCatalog
    remaining_damage_points: float
    current_health_points: float
    world_min_y: int | None = None
    prior_damage_points: float = 0.
    recovery_world: RecoveryPhysicsContext | None = None
    body_facts: tuple[frozenset[str], bool] | None = None
    contact_materials: frozenset[str] | None = None
    body_box: Aabb | None = None


@dataclass(frozen=True, slots=True)
class HazardDescription:
    name: str
    identify: Callable[[HazardContext], tuple[HazardOccurrence, ...]]
    grade: Callable[[HazardOccurrence, HazardContext], HazardGrade]
    uses_previous_state: bool = False


def _event(state: PhysicsState) -> HazardOccurrence:
    return HazardOccurrence(state.movement_tick_id, state.position)


def _body_cell_bounds(box: Aabb) -> tuple[int, int, int, int, int, int]:
    return (math.floor(box.min_x), math.ceil(box.max_x),
            math.floor(box.min_y), math.ceil(box.max_y),
            math.floor(box.min_z), math.ceil(box.max_z))


def _cells_in_bounds(bounds: tuple[int, int, int, int, int, int]):
    min_x, max_x, min_y, max_y, min_z, max_z = bounds
    for x in range(min_x, max_x):
        for y in range(min_y, max_y):
            for z in range(min_z, max_z):
                yield (x, y, z)


def _body_cells(state: PhysicsState):
    return _cells_in_bounds(_body_cell_bounds(state.body_box))


def _cell(context: HazardContext, position):
    return (context.world.cell(position) if context.recovery_world is None
            else context.recovery_world.query_cache.cell(position))


def _support(context: HazardContext, body: Aabb):
    return (query_support(body, context.world) if context.recovery_world is None
            else context.recovery_world.support(body))


def _facts_in_cells(positions, world: WorldView, recovery_world: RecoveryPhysicsContext | None
                    ) -> tuple[frozenset[str], bool]:
    cell = world.cell if recovery_world is None else recovery_world.query_cache.cell
    materials = set()
    missing = False
    for position in positions:
        fact = cell(position)
        if fact.knowledge is CellKnowledge.BLOCK:
            assert fact.block is not None
            materials.add(fact.block.material_key)
        elif fact.knowledge is CellKnowledge.UNKNOWN:
            missing = True
    return frozenset(materials), missing


def _body_materials(state: PhysicsState, context: HazardContext) -> frozenset[str]:
    if context.body_facts is not None:
        return context.body_facts[0]
    materials, _ = _facts_in_cells(_body_cells(state), context.world, context.recovery_world)
    return materials


def _plain_falls(context: HazardContext) -> tuple[HazardOccurrence, ...]:
    events = []
    prior_damage = context.prior_damage_points
    for before, after in zip(context.trajectory, context.trajectory[1:]):
        if before.on_ground or not after.on_ground:
            continue
        damage = landing_damage_points(before, after)
        events.append(HazardOccurrence(after.movement_tick_id, after.position, damage, prior_damage))
        prior_damage += damage
    return tuple(events)


def _fall_grade(event: HazardOccurrence, context: HazardContext) -> HazardGrade:
    assert event.expected_damage_points is not None
    damage = event.expected_damage_points
    if damage == 0.:
        return HazardGrade.SAFE
    if damage >= context.current_health_points-event.prior_damage_points:
        return HazardGrade.LETHAL
    if damage <= max(0., context.remaining_damage_points-event.prior_damage_points):
        return HazardGrade.WITHIN_BUDGET
    return HazardGrade.OVER_BUDGET


def _lava(context: HazardContext) -> tuple[HazardOccurrence, ...]:
    return tuple(_event(state) for state in context.trajectory
                 if "minecraft:lava" in _body_materials(state, context))


def _magma_support(state: PhysicsState, context: HazardContext) -> bool:
    # Reuse the existing support owner's search range, but inspect known magma
    # contacts independently: an unsupported neighbor clears the overall
    # support result's materials without disproving this known contact.
    body = state.body_box if context.body_box is None else context.body_box
    support = _support(context, body)
    for position in support.dependencies:
        fact = _cell(context, position)
        if (fact.knowledge is not CellKnowledge.BLOCK or fact.block is None
                or fact.block.material_key != "minecraft:magma_block"
                or fact.block.fluid or fact.block.collision_kind == "unsupported"):
            continue
        for box in fact.block.world_boxes(position):
            if (abs(box.max_y-body.min_y) <= .05
                    and min(body.max_x, box.max_x) > max(body.min_x, box.min_x)
                    and min(body.max_z, box.max_z) > max(body.min_z, box.min_z)):
                return True
    return False


def _contact_damage(context: HazardContext) -> tuple[HazardOccurrence, ...]:
    # This is the single catalog-owned set, not a second list of hazard blocks.
    materials = context.contact_materials
    if materials is None:
        materials = frozenset(material for material, effects in context.catalog.effects_by_material
                              if MotionEffect.HAZARD in effects and material != "minecraft:lava")
    events = []
    for state in context.trajectory:
        if materials & _body_materials(state, context):
            events.append(_event(state))
        elif (state.on_ground and "minecraft:magma_block" in materials
              and _magma_support(state, context)):
            events.append(_event(state))
    return tuple(events)


def _other_fluid(context: HazardContext) -> tuple[HazardOccurrence, ...]:
    return tuple(_event(state) for state in context.trajectory
                 if "minecraft:water" in _body_materials(state, context))


def identify_void(
    trajectory: tuple[PhysicsState, ...], *, world_min_y: int | None = None,
) -> tuple[HazardOccurrence, ...]:
    """Identify feet below a caller-supplied floor; None creates no void hits."""
    if world_min_y is not None and type(world_min_y) is not int:
        raise ContractViolation("world minimum height must be an integer or None")
    if world_min_y is None:
        return ()
    return tuple(_event(state) for state in trajectory if state.position[1] < world_min_y)


def _void(context: HazardContext) -> tuple[HazardOccurrence, ...]:
    return identify_void(context.trajectory, world_min_y=context.world_min_y)


def _failed_event(context: HazardContext) -> HazardOccurrence:
    return _event(context.trajectory[-1]) if context.trajectory else HazardOccurrence(None, None)


def _unsupported_physics(context: HazardContext) -> tuple[HazardOccurrence, ...]:
    events = tuple(_event(state) for state in context.trajectory
                   if (not BODY_STATE_DECLARATIONS[classify_body_state(state)].physics_supported
                       or state.pose not in PHYSICS_POSES))
    if context.evaluation is not None and context.evaluation.failure == "unsupported_physics":
        failed = _failed_event(context)
        if failed not in events:
            events += (failed,)
    return events


def _missing_world(context: HazardContext) -> tuple[HazardOccurrence, ...]:
    def is_missing(state):
        body = state.body_box if context.body_box is None else context.body_box
        if context.body_facts is not None:
            missing_body = context.body_facts[1]
        else:
            missing_body = any(_cell(context, position).knowledge is CellKnowledge.UNKNOWN
                               for position in _cells_in_bounds(_body_cell_bounds(body)))
        return missing_body or bool(_support(context, body).missing_cells)

    events = tuple(_event(state) for state in context.trajectory if is_missing(state))
    if context.evaluation is not None and context.evaluation.failure == "missing_world":
        failed = _failed_event(context)
        if failed not in events:
            events += (failed,)
    return events


def _lethal(_event: HazardOccurrence, _context: HazardContext) -> HazardGrade:
    return HazardGrade.LETHAL


def _over_budget(_event: HazardOccurrence, _context: HazardContext) -> HazardGrade:
    return HazardGrade.OVER_BUDGET


def _unknown(_event: HazardOccurrence, _context: HazardContext) -> HazardGrade:
    return HazardGrade.UNKNOWN


HAZARD_DESCRIPTIONS = (
    HazardDescription("plain_fall", _plain_falls, _fall_grade, uses_previous_state=True),
    HazardDescription("lava", _lava, _lethal),
    HazardDescription("contact_damage", _contact_damage, _over_budget),
    HazardDescription("other_fluid", _other_fluid, _unknown),
    HazardDescription("void", _void, _lethal),
    HazardDescription("unsupported_physics", _unsupported_physics, _unknown),
    HazardDescription("missing_world", _missing_world, _unknown),
)

# Proven survivable harm precedes uncertainty; lethal is always most severe.
# HazardGrade's numeric values are labels, not this consequence ordering.
_SEVERITY = {
    HazardGrade.SAFE: 0, HazardGrade.WITHIN_BUDGET: 1, HazardGrade.OVER_BUDGET: 2,
    HazardGrade.UNKNOWN: 3, HazardGrade.LETHAL: 4,
}


def hazard_severity(grade: HazardGrade) -> int:
    """SAFE < WITHIN_BUDGET < OVER_BUDGET < UNKNOWN < LETHAL."""
    return _SEVERITY[grade]



class HazardAccumulator:
    """Append-only real hits for a fixed nonempty trajectory prefix.

    The running grade is a lower bound, not a claim that the candidate has
    completed. Empty-trajectory and calculation-failure UNKNOWN are applied
    only by finish. Fall events carry all earlier landing damage.
    Each append takes the maximum by hazard_severity; later hits can never
    improve the grade of an existing prefix under that same ordering.
    """

    def __init__(self, world: WorldView, *, remaining_damage_points: float,
                 current_health_points: float, catalog: BlockMotionCatalog | None = None,
                 world_min_y: int | None = None,
                 recovery_world: RecoveryPhysicsContext | None = None):
        self.world = world
        self.catalog = catalog if catalog is not None else default_block_motion_catalog()
        self.remaining_damage_points = remaining_damage_points
        self.current_health_points = current_health_points
        self.world_min_y = world_min_y
        self.recovery_world = recovery_world
        self.previous = None
        self.prior_damage_points = 0.
        self.grade = HazardGrade.SAFE
        self._hits = {description.name: [] for description in HAZARD_DESCRIPTIONS}
        self._body_facts = (recovery_world.body_cell_facts
                            if recovery_world is not None and recovery_world.world is world else {})
        self._contact_materials = frozenset(
            material for material, effects in self.catalog.effects_by_material
            if MotionEffect.HAZARD in effects and material != "minecraft:lava")

    def append(self, state: PhysicsState) -> None:
        if type(state) is not PhysicsState or state.session != self.world.session:
            raise ContractViolation("hazard trajectory belongs to another world")
        single_state = (state,)
        state_context = None
        for description in HAZARD_DESCRIPTIONS:
            if description.uses_previous_state:
                trajectory = single_state if self.previous is None else (self.previous, state)
                context = HazardContext(
                    None, trajectory, self.world, self.catalog, self.remaining_damage_points,
                    self.current_health_points, self.world_min_y, self.prior_damage_points,
                    self.recovery_world, contact_materials=self._contact_materials,
                )
            else:
                if state_context is None:
                    body = state.body_box
                    bounds = _body_cell_bounds(body)
                    facts = self._body_facts.get(bounds)
                    if facts is None:
                        facts = _facts_in_cells(_cells_in_bounds(bounds), self.world, self.recovery_world)
                        self._body_facts[bounds] = facts
                    state_context = HazardContext(
                        None, single_state, self.world, self.catalog, self.remaining_damage_points,
                        self.current_health_points, self.world_min_y, self.prior_damage_points,
                        self.recovery_world, facts, self._contact_materials, body,
                    )
                context = state_context
            for event in description.identify(context):
                grade = description.grade(event, context)
                self._hits[description.name].append(HazardHit(
                    description.name, event.tick, event.position, grade,
                    event.expected_damage_points))
                self.grade = max((self.grade, grade), key=hazard_severity)
                if description.uses_previous_state and event.expected_damage_points is not None:
                    self.prior_damage_points += event.expected_damage_points
                    state_context = None
        self.previous = state

    def finish(self, evaluation: GroundSafetyEvaluation | None = None) -> HazardSummary:
        failure = evaluation.failure if evaluation is not None else None
        grade = self.grade
        if self.previous is None or failure == "invalid_start_state":
            grade = max((grade, HazardGrade.UNKNOWN), key=hazard_severity)
        hits = []
        for description in HAZARD_DESCRIPTIONS:
            events = self._hits[description.name]
            hits.extend(events)
            if failure in {"missing_world", "unsupported_physics"} and description.name == failure:
                hit = HazardHit(failure, self.previous.movement_tick_id if self.previous else None,
                                self.previous.position if self.previous else None, HazardGrade.UNKNOWN)
                if hit not in events:
                    hits.append(hit)
                grade = max((grade, HazardGrade.UNKNOWN), key=hazard_severity)
        return HazardSummary(tuple(hits), grade)


def summarize_hazards(
    evaluation: GroundSafetyEvaluation | tuple[PhysicsState, ...], world: WorldView, *,
    remaining_damage_points: float, current_health_points: float,
    catalog: BlockMotionCatalog | None = None, world_min_y: int | None = None,
    accumulator: HazardAccumulator | None = None,
) -> HazardSummary:
    """Collect all registered hits and the most severe consequence.

    An absent trajectory or invalid starting state makes the conclusion at
    least UNKNOWN. Explicit missing-world/unsupported-physics failures still
    identify their hazards, with tick and position None when no state exists.
    An absent trajectory alone does not invent a missing-world hit.
    An unfinished ground evaluation can still describe its known prefix; this
    summary does not prove that its requested future ticks were evaluated.
    The caller supplies the real world floor. None disables only void hits;
    unknown body/support cells remain independently UNKNOWN.
    """
    if type(world) is not WorldView:
        raise ContractViolation("hazard summary requires a world view")
    for value in (remaining_damage_points, current_health_points):
        if type(value) not in (float, int) or not math.isfinite(value) or value < 0:
            raise ContractViolation("hazard budget and health must be finite and nonnegative")
    if world_min_y is not None and type(world_min_y) is not int:
        raise ContractViolation("world minimum height must be an integer or None")
    result = evaluation if type(evaluation) is GroundSafetyEvaluation else None
    trajectory = result.trajectory if result is not None else evaluation
    if type(trajectory) is not tuple or any(type(state) is not PhysicsState for state in trajectory):
        raise ContractViolation("hazard evaluation requires an immutable physics trajectory")
    if any(state.session != world.session for state in trajectory):
        raise ContractViolation("hazard trajectory belongs to another world")
    if accumulator is not None:
        return accumulator.finish(result)
    if catalog is None:
        catalog = default_block_motion_catalog()
    context = HazardContext(result, trajectory, world, catalog, remaining_damage_points,
                            current_health_points, world_min_y)
    hits = tuple(
        HazardHit(description.name, event.tick, event.position,
                  description.grade(event, context), event.expected_damage_points)
        for description in HAZARD_DESCRIPTIONS for event in description.identify(context)
    )
    initial = (HazardGrade.UNKNOWN if not trajectory or
               (result is not None and result.failure == "invalid_start_state") else HazardGrade.SAFE)
    grade = max((initial, *(hit.grade for hit in hits)), key=hazard_severity)
    return HazardSummary(hits, grade)
