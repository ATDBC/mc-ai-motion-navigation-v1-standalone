"""Shared observed-state core for calibrated gap jumps and controlled drops."""
from __future__ import annotations

from dataclasses import dataclass
from collections import OrderedDict
import json
import math
from pathlib import Path

from mc2p.contracts.common import ContractViolation, require_identifier
from mc2p.motion_nav.geometry import QueryStatus, _axis_cells, query_support, sweep
from mc2p.motion_nav.block_motion_traits import BlockMotionCatalog
from mc2p.motion_nav.environment_identity import MotionEnvironmentIdentity
from mc2p.motion_nav.movement_transition import MovementMode
from mc2p.motion_nav.support_surfaces import (
    HorizontalRegion, SupportSurface, SurfaceNodeId,
)
from mc2p.motion_nav.world_model import (
    Aabb, BlockGeometry, BlockPos, CellFact, CellKnowledge, ObservationStamp,
    WorldSessionId, WorldView,
)


def _finite(value: float, name: str) -> float:
    if type(value) not in (int, float) or not math.isfinite(float(value)):
        raise ContractViolation(f"{name} must be finite")
    return float(value)


@dataclass(frozen=True, slots=True)
class AirMotionProfile:
    profile_id: str
    environment_id: str
    mode: MovementMode
    horizontal_cells: int
    target_height_delta_blocks: float
    sprint_input: bool
    minimum_entry_speed_blocks_per_second: float
    maximum_entry_speed_blocks_per_second: float
    entry_center_tolerance_blocks: float
    maximum_forward_offset_blocks: float
    maximum_backward_offset_blocks: float
    maximum_lateral_offset_blocks: float
    maximum_yaw_error_degrees: float
    horizontal_safety_margin_blocks: float
    reference_positions: tuple[tuple[float, float, float], ...]
    landing_horizontal_radius_blocks: float
    landing_level_tolerance_blocks: float
    maximum_exit_speed_blocks_per_second: float
    recovery_forward_blocks: float
    maximum_fall_distance_blocks: float
    cost_seconds: float
    support_materials: frozenset[str]
    minecraft_version: str = "1.21"
    tick_seconds: float = .05
    risk_policy_id: str = "no_expected_damage"
    minimum_food_points: int = 0

    def __post_init__(self) -> None:
        require_identifier(self.profile_id, "air motion profile id")
        require_identifier(self.environment_id, "air motion environment id")
        require_identifier(self.risk_policy_id, "air motion risk policy id")
        if self.minecraft_version != "1.21":
            raise ContractViolation("air motion Minecraft version is unsupported")
        if type(self.horizontal_cells) is not int or self.horizontal_cells < 1:
            raise ContractViolation("air motion horizontal distance must be positive cells")
        if type(self.sprint_input) is not bool:
            raise ContractViolation("air motion input flags must be bool")
        if (type(self.minimum_food_points) is not int
                or not 0 <= self.minimum_food_points <= 20):
            raise ContractViolation("air motion food threshold must be within 0..20")
        if self.sprint_input and self.minimum_food_points < 7:
            raise ContractViolation("sprint air motion must require at least seven food points")
        minimum = _finite(
            self.minimum_entry_speed_blocks_per_second, "minimum entry speed",
        )
        maximum = _finite(
            self.maximum_entry_speed_blocks_per_second, "maximum entry speed",
        )
        if minimum < 0 or maximum < minimum:
            raise ContractViolation("air motion entry speed interval is invalid")
        for name in (
            "entry_center_tolerance_blocks", "maximum_yaw_error_degrees",
            "landing_horizontal_radius_blocks",
            "landing_level_tolerance_blocks", "maximum_exit_speed_blocks_per_second",
            "cost_seconds", "tick_seconds",
        ):
            if _finite(getattr(self, name), name) <= 0:
                raise ContractViolation(f"{name} must be positive")
        for name in (
            "horizontal_safety_margin_blocks", "recovery_forward_blocks",
            "maximum_fall_distance_blocks",
            "maximum_forward_offset_blocks", "maximum_backward_offset_blocks",
            "maximum_lateral_offset_blocks",
        ):
            if _finite(getattr(self, name), name) < 0:
                raise ContractViolation(f"{name} must be nonnegative")
        if type(self.support_materials) is not frozenset or not self.support_materials:
            raise ContractViolation("air motion support materials must be nonempty")
        for material in self.support_materials:
            require_identifier(material, "air motion support material")
        if (type(self.reference_positions) is not tuple
                or len(self.reference_positions) < 2
                or any(type(point) is not tuple or len(point) != 3
                       for point in self.reference_positions)):
            raise ContractViolation("air motion trajectory must be immutable 3D points")
        for point in self.reference_positions:
            for value in point:
                _finite(value, "air motion reference coordinate")
        if self.reference_positions[0] != (0.0, 0.0, 0.0):
            raise ContractViolation("air motion trajectory must start at the origin")
        final = self.reference_positions[-1]
        if (abs(final[0]) > 1.0e-9
                or abs(final[1] - self.target_height_delta_blocks)
                > self.landing_level_tolerance_blocks
                or abs(final[2] - self.horizontal_cells)
                > self.landing_horizontal_radius_blocks):
            raise ContractViolation("air motion trajectory does not end in its declared landing")



def load_air_motion_profiles(
    path: Path,
    *,
    environment: MotionEnvironmentIdentity,
    catalog: BlockMotionCatalog,
    mode: MovementMode | None = None,
) -> tuple[AirMotionProfile, ...]:
    if (not isinstance(path, Path)
            or type(environment) is not MotionEnvironmentIdentity
            or type(catalog) is not BlockMotionCatalog):
        raise ContractViolation("air motion profiles require path, environment and catalog")
    try:
        document = json.loads(path.read_text("utf-8"))
        if document.get("schema_version") != "mc2p.air-motion-profiles.v1":
            raise ContractViolation("unsupported air motion profile schema")
        scope = document["scope"]
        environment.require_profile_environment(scope["environment_id"])
        if (scope["minecraft_version"] != environment.minecraft_version
                or abs(float(scope["tick_seconds"]) - environment.tick_seconds) > 1.0e-12):
            raise ContractViolation("air motion profile environment does not match runtime")
        materials = catalog.materials_for_ground_model(scope["ground_model_id"])
        profiles = []
        for value in document["profiles"]:
            if mode is not None and value["mode"] != mode.value:
                continue
            entry, trajectory, landing = (
                value["entry"], value["trajectory"], value["landing"]
            )
            profiles.append(AirMotionProfile(
                value["profile_id"], scope["environment_id"],
                MovementMode(value["mode"]), value["horizontal_cells"],
                value["target_height_delta_blocks"],
                value["sprint_input"],
                entry["minimum_horizontal_speed_blocks_per_second"],
                entry["maximum_horizontal_speed_blocks_per_second"],
                entry["center_tolerance_blocks"],
                entry["maximum_forward_offset_blocks"],
                entry["maximum_backward_offset_blocks"],
                entry["maximum_lateral_offset_blocks"],
                entry["maximum_yaw_error_degrees"],
                trajectory["horizontal_safety_margin_blocks"],
                tuple(tuple(float(axis) for axis in point)
                      for point in trajectory["reference_positions"]),
                landing["horizontal_radius_blocks"],
                landing["level_tolerance_blocks"],
                landing["maximum_exit_speed_blocks_per_second"],
                landing["recovery_forward_blocks"],
                value["maximum_fall_distance_blocks"], value["cost_seconds"],
                materials, scope["minecraft_version"], scope["tick_seconds"],
                value.get("risk_policy_id", "no_expected_damage"),
                value.get("minimum_food_points", 0),
            ))
        result = tuple(profiles)
        if (not result or len({profile.profile_id for profile in result}) != len(result)):
            raise ContractViolation("air motion profiles must be nonempty with unique identities")
        return result
    except (KeyError, TypeError, ValueError, json.JSONDecodeError) as error:
        if isinstance(error, ContractViolation):
            raise
        raise ContractViolation("air motion profile document is invalid") from error


@dataclass(frozen=True, slots=True)
class AirMotionQuery:
    status: QueryStatus
    dependencies: tuple[BlockPos, ...]
    missing_cells: tuple[BlockPos, ...] = ()
    reason_code: str = ""


def _merge_status(current: QueryStatus, incoming: QueryStatus) -> QueryStatus:
    order = {
        QueryStatus.FEASIBLE: 0,
        QueryStatus.NEEDS_INFORMATION: 1,
        QueryStatus.UNSUPPORTED: 2,
        QueryStatus.BLOCKED: 3,
    }
    return incoming if order[incoming] > order[current] else current


def _body_at(surface: SupportSurface, margin: float = 0.0) -> Aabb:
    x, y, z = surface.position
    return Aabb(
        x - .3 - margin, y, z - .3 - margin,
        x + .3 + margin, y + 1.8, z + .3 + margin,
    )


def _relation(start: SupportSurface, end: SupportSurface) -> tuple[int, int, int]:
    return (
        end.node_id.column_x - start.node_id.column_x,
        end.node_id.column_z - start.node_id.column_z,
        abs(end.node_id.column_x - start.node_id.column_x)
        + abs(end.node_id.column_z - start.node_id.column_z),
    )


def _query_air_motion_native(world: WorldView, start: SupportSurface, end: SupportSurface,
                             profile: AirMotionProfile) -> AirMotionQuery:
    if (type(world) is not WorldView or type(start) is not SupportSurface
            or type(end) is not SupportSurface or type(profile) is not AirMotionProfile):
        raise ContractViolation("air motion query requires world, surfaces and profile")
    dx, dz, distance = _relation(start, end)
    height_delta = end.position[1] - start.position[1]
    base_dependencies = set(start.dependencies) | set(end.dependencies)
    if (distance != profile.horizontal_cells or (dx != 0 and dz != 0)
            or abs(height_delta - profile.target_height_delta_blocks)
            > profile.landing_level_tolerance_blocks):
        return AirMotionQuery(
            QueryStatus.UNSUPPORTED, tuple(sorted(base_dependencies)), (),
            "air_motion_relation_outside_profile",
        )
    unit_x, unit_z = dx // distance, dz // distance
    dependencies = set(base_dependencies)
    missing: set[BlockPos] = set()
    status = QueryStatus.FEASIBLE
    for surface in (start, end):
        support = query_support(_body_at(surface), world)
        dependencies.update(support.dependencies)
        missing.update(support.missing_cells)
        status = _merge_status(status, support.status)
        if (support.status is QueryStatus.FEASIBLE
                and (support.support_fraction < .5
                     or not set(support.support_materials).issubset(
                         profile.support_materials))):
            status = _merge_status(status, QueryStatus.UNSUPPORTED)

    forward_offsets = (
        -profile.maximum_backward_offset_blocks,
        0.0,
        profile.maximum_forward_offset_blocks,
    )
    lateral_offsets = (
        -profile.maximum_lateral_offset_blocks,
        0.0,
        profile.maximum_lateral_offset_blocks,
    )
    entry_offsets = tuple(sorted({
        (lateral, forward)
        for lateral in lateral_offsets
        for forward in forward_offsets
        if math.hypot(lateral, forward)
        <= profile.entry_center_tolerance_blocks + 1.0e-9
    }))
    for entry_lateral, entry_forward in entry_offsets:
        # Directional boundary samples keep the entry domain honest.  A single
        # enlarged box would incorrectly treat a legal forward offset as the
        # same thing as an unsafe backward offset at a drop edge.
        body = _body_at(start, profile.horizontal_safety_margin_blocks).moved(
            unit_x * entry_forward + unit_z * entry_lateral,
            0.0,
            unit_z * entry_forward - unit_x * entry_lateral,
        )
        entry_support = query_support(body, world)
        dependencies.update(entry_support.dependencies)
        missing.update(entry_support.missing_cells)
        status = _merge_status(status, entry_support.status)
        if (entry_support.status is QueryStatus.FEASIBLE
                and (entry_support.support_fraction < .5
                     or not set(entry_support.support_materials).issubset(
                         profile.support_materials))):
            status = _merge_status(status, QueryStatus.UNSUPPORTED)

        previous = profile.reference_positions[0]
        for index, point in enumerate(profile.reference_positions[1:], start=1):
            lateral, rise, forward = point
            old_lateral, old_rise, old_forward = previous
            # The reference uses forward/lateral axes. Minecraft resolves
            # vertical collision before horizontal collision during each tick.
            target_rise = rise
            if index == len(profile.reference_positions) - 1:
                target_rise += 1.0e-6
            horizontal = (
                unit_x * (forward - old_forward)
                + unit_z * (lateral - old_lateral),
                0.0,
                unit_z * (forward - old_forward)
                - unit_x * (lateral - old_lateral),
            )
            for movement in ((0.0, target_rise - old_rise, 0.0), horizontal):
                result = sweep(body, movement, world)
                dependencies.update(result.dependencies)
                missing.update(result.missing_cells)
                status = _merge_status(status, result.status)
                if result.status is QueryStatus.BLOCKED:
                    # BLOCKED dominates every later result. This prefix is
                    # a blocking witness; accepted paths retain full facts.
                    return AirMotionQuery(
                        QueryStatus.BLOCKED, tuple(sorted(dependencies)),
                        tuple(sorted(missing)), "air_motion_blocked",
                    )
                body = body.moved(*movement)
            previous = point

        landing_support = query_support(body, world)
        dependencies.update(landing_support.dependencies)
        missing.update(landing_support.missing_cells)
        status = _merge_status(status, landing_support.status)
        if (landing_support.status is QueryStatus.FEASIBLE
                and (landing_support.support_fraction < .5
                     or not set(landing_support.support_materials).issubset(
                         profile.support_materials))):
            status = _merge_status(status, QueryStatus.UNSUPPORTED)

        if profile.recovery_forward_blocks > 0:
            movement = (
                unit_x * profile.recovery_forward_blocks, 0.0,
                unit_z * profile.recovery_forward_blocks,
            )
            recovery = sweep(body, movement, world)
            dependencies.update(recovery.dependencies)
            missing.update(recovery.missing_cells)
            status = _merge_status(status, recovery.status)
            recovered_body = body.moved(*movement)
            support = query_support(recovered_body, world)
            dependencies.update(support.dependencies)
            missing.update(support.missing_cells)
            status = _merge_status(status, support.status)
            if (support.status is QueryStatus.FEASIBLE
                    and (support.support_fraction < .5
                         or not set(support.support_materials).issubset(
                             profile.support_materials))):
                status = _merge_status(status, QueryStatus.UNSUPPORTED)
    reason = {
        QueryStatus.FEASIBLE: "air_motion_feasible",
        QueryStatus.BLOCKED: "air_motion_blocked",
        QueryStatus.NEEDS_INFORMATION: "air_motion_needs_information",
        QueryStatus.UNSUPPORTED: "air_motion_unsupported",
    }[status]
    return AirMotionQuery(
        status, tuple(sorted(dependencies)), tuple(sorted(missing)), reason,
    )


@dataclass(frozen=True, slots=True)
class _AirMotionTemplate:
    ordered_reads: tuple[BlockPos, ...]
    support_cells: frozenset[BlockPos]
    dependencies: tuple[BlockPos, ...]


def _template_surface(x: int, y: float, z: int) -> SupportSurface:
    return SupportSurface(
        SurfaceNodeId(x, z, math.floor(y), 0), (x + .5, y, z + .5),
        HorizontalRegion(float(x), float(z), float(x + 1), float(z + 1)),
        1., ('minecraft:stone',), (),
    )


def _template_support_bodies(start: SupportSurface, end: SupportSurface,
                             profile: AirMotionProfile, ux: int, uz: int):
    yield _body_at(start)
    yield _body_at(end)
    offsets = sorted({
        (lateral, forward)
        for lateral in (-profile.maximum_lateral_offset_blocks, 0.,
                        profile.maximum_lateral_offset_blocks)
        for forward in (-profile.maximum_backward_offset_blocks, 0.,
                        profile.maximum_forward_offset_blocks)
        if math.hypot(lateral, forward)
        <= profile.entry_center_tolerance_blocks + 1.0e-9
    })
    for entry_lateral, entry_forward in offsets:
        body = _body_at(start, profile.horizontal_safety_margin_blocks).moved(
            ux * entry_forward + uz * entry_lateral, 0.,
            uz * entry_forward - ux * entry_lateral,
        )
        yield body
        previous = profile.reference_positions[0]
        for index, point in enumerate(profile.reference_positions[1:], start=1):
            lateral, rise, forward = point
            old_lateral, old_rise, old_forward = previous
            target_rise = rise
            if index == len(profile.reference_positions) - 1:
                target_rise += 1.0e-6
            body = body.moved(0., target_rise - old_rise, 0.)
            body = body.moved(
                ux * (forward - old_forward) + uz * (lateral - old_lateral),
                0., uz * (forward - old_forward) - ux * (lateral - old_lateral),
            )
            previous = point
        yield body
        if profile.recovery_forward_blocks > 0:
            yield body.moved(ux * profile.recovery_forward_blocks, 0.,
                             uz * profile.recovery_forward_blocks)


_AIR_MOTION_TEMPLATES: OrderedDict = OrderedDict()
_MAX_AIR_MOTION_TEMPLATES = 256
_PENDING_AIR_MOTION_TEMPLATE = object()


def _resolve_air_motion_template(key) -> _AirMotionTemplate | None:
    template = _AIR_MOTION_TEMPLATES.get(key)
    if template is _PENDING_AIR_MOTION_TEMPLATE:
        template = _build_air_motion_template(*key)
        _AIR_MOTION_TEMPLATES[key] = template
    return template


def _build_air_motion_template(profile: AirMotionProfile,
                               direction: tuple[int, int]) -> _AirMotionTemplate | None:
    ux, uz = direction
    start = _template_surface(0, 64., 0)
    end = _template_surface(ux * profile.horizontal_cells,
                            64. + profile.target_height_delta_blocks,
                            uz * profile.horizontal_cells)
    support_cells = set()
    for body in _template_support_bodies(start, end, profile, ux, uz):
        level = round(body.min_y)
        if abs(level - body.min_y) > .05:
            return None
        support_cells.update((x, level - 1, z)
                             for x in _axis_cells(body.min_x, body.max_x)
                             for z in _axis_cells(body.min_z, body.max_z))
    session = WorldSessionId('air-motion-template')
    stamp = ObservationStamp(session, 0, 0, 'template', 0)
    air = CellFact(CellKnowledge.AIR, stamp)
    cube = CellFact(CellKnowledge.BLOCK, stamp, BlockGeometry.full_cube(
        sorted(profile.support_materials)[0]))
    ordered_reads = []

    class TemplateFacts(dict):
        def get(self, position, default=None):
            ordered_reads.append(position)
            return cube if position in support_cells else air

    # An exact detached view records the complete native proof, including
    # landing/recovery support and all directional entry samples.
    world = WorldView(session, 0, 0, None, TemplateFacts())
    result = _query_air_motion_native(world, start, end, profile)
    if result.status is not QueryStatus.FEASIBLE:
        return None
    return _AirMotionTemplate(tuple(dict.fromkeys(ordered_reads)),
                              frozenset(support_cells), result.dependencies)


def register_air_motion_templates(profiles, *, eager: bool = False) -> tuple:
    """Reserve the native profile/direction keys for their first matching query."""
    result = tuple(profiles)
    for profile in result:
        if type(profile) is AirMotionProfile:
            for direction in ((-1, 0), (0, -1), (0, 1), (1, 0)):
                key = profile, direction
                _AIR_MOTION_TEMPLATES.setdefault(key, _PENDING_AIR_MOTION_TEMPLATE)
                _AIR_MOTION_TEMPLATES.move_to_end(key)
                if len(_AIR_MOTION_TEMPLATES) > _MAX_AIR_MOTION_TEMPLATES:
                    _AIR_MOTION_TEMPLATES.popitem(last=False)
                if eager:
                    _resolve_air_motion_template(key)
    return result


def prepare_air_motion_templates(profiles) -> tuple:
    """Materialize all registered directions for explicit prewarming."""
    return register_air_motion_templates(profiles, eager=True)


def _template_air_motion(world: WorldView, start: SupportSurface,
                         end: SupportSurface,
                         profile: AirMotionProfile) -> AirMotionQuery | None:
    if (type(world) is not WorldView or type(start) is not SupportSurface
            or type(end) is not SupportSurface or type(profile) is not AirMotionProfile):
        return None
    dx, dz, distance = _relation(start, end)
    if (distance != profile.horizontal_cells or dx != 0 and dz != 0
            or start.position[1] != round(start.position[1])
            or abs(end.position[1] - start.position[1]
                   - profile.target_height_delta_blocks) > 1.0e-9
            or any(surface.position[0] != surface.node_id.column_x + .5
                   or surface.position[2] != surface.node_id.column_z + .5
                   for surface in (start, end))):
        return None
    key = (profile, (dx // distance, dz // distance))
    template = _resolve_air_motion_template(key)
    if template is None:
        return None
    _AIR_MOTION_TEMPLATES.move_to_end(key)
    ox, oy, oz = start.node_id.column_x, round(start.position[1]) - 64, start.node_id.column_z
    for x, y, z in template.ordered_reads:
        fact = world.cell((x + ox, y + oy, z + oz))
        if (x, y, z) in template.support_cells:
            if (fact.knowledge is not CellKnowledge.BLOCK or fact.block is None
                    or fact.block.fluid or fact.block.collision_kind != 'full_cube'
                    or fact.block.material_key not in profile.support_materials):
                return None
        elif fact.knowledge is not CellKnowledge.AIR:
            return None
    dependencies = set(start.dependencies) | set(end.dependencies)
    dependencies.update((x + ox, y + oy, z + oz)
                         for x, y, z in template.dependencies)
    return AirMotionQuery(QueryStatus.FEASIBLE, tuple(sorted(dependencies)), (),
                          'air_motion_feasible')


def query_air_motion(world: WorldView, start: SupportSurface, end: SupportSurface,
                     profile: AirMotionProfile, *, fast_path: bool = True) -> AirMotionQuery:
    if fast_path:
        result = _template_air_motion(world, start, end, profile)
        if result is not None:
            return result
    return _query_air_motion_native(world, start, end, profile)
