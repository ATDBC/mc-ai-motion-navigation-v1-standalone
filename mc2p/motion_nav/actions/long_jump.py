"""Same-height long jumps with capability-owned planning and stopping geometry."""
from __future__ import annotations

from dataclasses import dataclass
import math

from mc2p.contracts.common import ContractViolation, require_identifier
from mc2p.motion_nav.movement_transition import MovementMode, MovementTransition, ResourceChange
from mc2p.motion_nav.segment_entry import SegmentEntryWindow
from mc2p.motion_nav.support_surfaces import SupportSurface, SurfaceNodeId
from mc2p.motion_nav.world_model import BlockPos


@dataclass(frozen=True, slots=True)
class LongJumpEdge:
    start: SurfaceNodeId
    end: SurfaceNodeId
    profile_id: str
    cost_seconds: float
    dependencies: tuple[BlockPos, ...]
    transition: MovementTransition | None = None

    def __post_init__(self):
        if type(self.start) is not SurfaceNodeId or type(self.end) is not SurfaceNodeId:
            raise ContractViolation("long jump edge requires surface node ids")
        require_identifier(self.profile_id, "long jump profile id")
        if (type(self.cost_seconds) not in (int, float)
                or not math.isfinite(float(self.cost_seconds)) or self.cost_seconds <= 0
                or type(self.dependencies) is not tuple):
            raise ContractViolation("long jump edge cost and dependencies are invalid")
        if self.transition is not None and (
                type(self.transition) is not MovementTransition
                or self.transition.mode is not MovementMode.JUMP_GAP):
            raise ContractViolation("long jump transition must use the existing jump-gap movement mode")
        dx = abs(self.end.column_x - self.start.column_x)
        dz = abs(self.end.column_z - self.start.column_z)
        if dx + dz not in (3, 4) or dx and dz:
            raise ContractViolation("long jump requires cardinal node distance 3 or 4")

    @property
    def resource_change(self):
        return self.transition.resource_change if self.transition else ResourceChange()


@dataclass(frozen=True, slots=True)
class LongJumpSegment:
    edge: LongJumpEdge
    start_surface: SupportSurface
    end_surface: SupportSurface
    dependencies: tuple[BlockPos, ...]
    transition: MovementTransition | None = None
    entry_window: SegmentEntryWindow | None = None

    def __post_init__(self):
        if type(self.edge) is not LongJumpEdge:
            raise ContractViolation("long jump segment requires a typed edge")
        if (type(self.start_surface) is not SupportSurface
                or type(self.end_surface) is not SupportSurface
                or self.edge.start != self.start_surface.node_id
                or self.edge.end != self.end_surface.node_id
                or not landing_height_matches(
                    self.end_surface.position[1] - self.start_surface.position[1])):
            raise ContractViolation("long jump requires matching same-height endpoint surfaces")
        if type(self.dependencies) is not tuple:
            raise ContractViolation("long jump segment dependencies must be immutable")
        if self.transition is not None and (
                type(self.transition) is not MovementTransition
                or self.transition.mode is not MovementMode.JUMP_GAP):
            raise ContractViolation("long jump segment transition must use jump-gap movement mode")
        if self.entry_window is not None and type(self.entry_window) is not SegmentEntryWindow:
            raise ContractViolation("long jump segment entry window must be typed")


@dataclass(frozen=True, slots=True)
class SurfaceLongJumpEdge:
    start: SurfaceNodeId
    end: SurfaceNodeId
    air_edge: LongJumpEdge
    entry_window: SegmentEntryWindow

    def __post_init__(self):
        if (type(self.air_edge) is not LongJumpEdge
                or self.air_edge.start != self.start or self.air_edge.end != self.end
                or type(self.entry_window) is not SegmentEntryWindow):
            raise ContractViolation("surface long jump requires a matching edge and entry window")

    @property
    def cost_seconds(self): return self.air_edge.cost_seconds

    @property
    def dependencies(self): return self.air_edge.dependencies

    @property
    def transition(self): return self.air_edge.transition

    @property
    def resource_change(self): return self.air_edge.resource_change


def landing_height_matches(delta):
    return math.isclose(delta, 0.0, abs_tol=1.0e-7)


def long_jump_geometry(action, anchor):
    from mc2p.motion_nav.actions.common import surface_geometry
    from mc2p.motion_nav.actions.contracts import SolveGeometry
    from mc2p.motion_nav.motion_solver import LandingRegion
    distance = abs(action.edge.end.column_x - action.edge.start.column_x) + abs(
        action.edge.end.column_z - action.edge.start.column_z)
    geometry = surface_geometry(action, anchor, float(distance), 40)
    if geometry.landing is None or geometry.direction is None:
        return geometry
    dx, dz = geometry.direction
    landing = geometry.landing
    # Both known landing blocks belong to this capability's stopping region.
    return SolveGeometry(geometry.direction, LandingRegion(
        landing.min_x + min(0, dx), landing.max_x + max(0, dx),
        landing.min_z + min(0, dz), landing.max_z + max(0, dz), landing.surface_y,
    ), geometry.start, geometry.maximum_ticks)


def load_profile(config_root, environment, catalog):
    from mc2p.motion_nav.air_motion import load_air_motion_profiles
    return load_air_motion_profiles(config_root / 'long-jump-v1.json',
        environment=environment, catalog=catalog, mode=MovementMode.JUMP_GAP)


def build_edges(context, start, end):
    from mc2p.motion_nav.air_motion import query_air_motion
    from mc2p.motion_nav.geometry import QueryStatus, query_support
    from mc2p.motion_nav.known_map_planner import PlanningBlockerKind, PlanningFrontierKind
    from mc2p.motion_nav.world_model import Aabb
    if context is None:
        return ()
    dx = end.node_id.column_x - start.node_id.column_x
    dz = end.node_id.column_z - start.node_id.column_z
    distance = abs(dx) + abs(dz)
    if (distance not in (3, 4) or dx and dz
            or not landing_height_matches(end.position[1] - start.position[1])):
        return ()
    profiles = tuple(p for p in edge_profile(context)
                     if p.horizontal_cells == distance)
    if not profiles:
        return ()
    unit_x, unit_z = dx // distance, dz // distance
    for offset in range(1, distance):
        column = (start.node_id.column_x + unit_x * offset,
                  start.node_id.column_z + unit_z * offset)
        nodes = context.column(*column)
        if (context.column_status.get(column, QueryStatus.NEEDS_INFORMATION)
                is QueryStatus.UNSUPPORTED
                or any(abs(node.position[1] - start.position[1]) <= .6 + 1.e-9
                       and abs(end.position[1] - node.position[1]) <= .6 + 1.e-9
                       for node in nodes)):
            return ()
    next_column = (end.node_id.column_x + unit_x, end.node_id.column_z + unit_z)
    following = next((node for node in context.column(*next_column)
                      if landing_height_matches(node.position[1] - end.position[1])), None)
    frontier = f'edge:{start.node_id!r}->{end.node_id!r}'
    if following is None:
        if context.column_status.get(next_column) is QueryStatus.NEEDS_INFORMATION:
            from mc2p.motion_nav.support_surfaces import query_support_surfaces

            y = end.position[1]
            landing = query_support_surfaces(context.world, *next_column, y, y,
                                             body_height=context.body_height)
            context.record_blockers(landing.status, landing.missing_cells,
                kind=PlanningBlockerKind.ACTION_PRECONDITION, requirement_key='long-jump:landing-tail',
                frontier_kind=PlanningFrontierKind.ACTION, frontier_key=frontier)
        return ()
    x, y, z = following.position
    support = query_support(Aabb(x-.3, y, z-.3, x+.3, y+1.8, z+.3), context.world)
    if support.status is not QueryStatus.FEASIBLE or support.support_fraction < .5:
        context.record_blockers(support.status, support.missing_cells,
            kind=PlanningBlockerKind.ACTION_PRECONDITION, requirement_key='long-jump:landing-tail',
            frontier_kind=PlanningFrontierKind.ACTION, frontier_key=frontier)
        return ()
    found = []
    for profile in profiles:
        if not set(support.support_materials).issubset(profile.support_materials):
            continue
        query = query_air_motion(context.world, start.surface, end.surface, profile)
        context.remember_status(query.status)
        dependencies = tuple(sorted(set(query.dependencies) | set(following.surface.dependencies)
                                    | set(support.dependencies)))
        context.record_blockers(query.status, dependencies,
            kind=PlanningBlockerKind.ACTION_PRECONDITION,
            requirement_key=f'long-jump:{profile.profile_id}',
            frontier_kind=PlanningFrontierKind.ACTION,
            frontier_key=frontier)
        if query.status is not QueryStatus.FEASIBLE:
            continue
        transition = context.air_transition(profile, dependencies)
        edge = LongJumpEdge(start.node_id, end.node_id, profile.profile_id,
                            profile.cost_seconds, dependencies, transition)
        found.append(SurfaceLongJumpEdge(start.node_id, end.node_id, edge,
            context.action_entry_window(start, end, profile_id=profile.profile_id,
                minimum_speed=profile.minimum_entry_speed_blocks_per_second,
                maximum_speed=profile.maximum_entry_speed_blocks_per_second,
                center_tolerance=profile.entry_center_tolerance_blocks,
                maximum_forward_offset=profile.maximum_forward_offset_blocks,
                maximum_backward_offset=profile.maximum_backward_offset_blocks,
                maximum_lateral_offset=profile.maximum_lateral_offset_blocks,
                maximum_yaw_error_degrees=profile.maximum_yaw_error_degrees)))
    return tuple(found)


def edge_profile(context):
    return context.action_profiles.profiles_for(LONG_JUMP_SPEC.kind_name)


def search_offsets(profiles):
    return tuple((dx, dz) for p in profiles or () for dx, dz in (
        (-p.horizontal_cells, 0), (0, -p.horizontal_cells),
        (0, p.horizontal_cells), (p.horizontal_cells, 0)))


def edge_to_segment(edge, context):
    return LongJumpSegment(edge.air_edge, context.previous.surface,
                           context.next_node.surface, edge.dependencies,
                           edge.transition, edge.entry_window)


def entry_limits(action, context, config, motion_profile):
    from mc2p.motion_nav.actions.common import air_entry_limits
    return air_entry_limits(action, context, config, motion_profile)


def solve_damage_budget(budget):
    from mc2p.motion_nav.motion_risk import TaskDamageBudget
    return TaskDamageBudget()


def _make_spec():
    from mc2p.motion_nav.actions.contracts import (
        ActionSpec, AirTemplateOrder, BodyCommitment, DependencyValidation,
        ExecutionMode, StopHold, SolveTiming,
    )
    from mc2p.motion_nav.actions.common import (
        unchanged_consecutive_edges, no_profile_geometry_validation,
        unchanged_solve_policy, no_following_fixed_route, no_completion_execution,
        create_verified_controller, rejects_route_look_binding, zero_damage,
        no_damage_commit, no_entry_observation, ready_precondition,
        no_fixed_route_id, no_terminal_path_length_override, surface_end_position,
        surface_path_length, surface_progress_fingerprint, air_edge_profile_id,
        surface_completed, no_handoff, no_ground_continuation, segment_route_entry_window,
    )
    return ActionSpec(
        load_profile=load_profile,
        dependency_validation=DependencyValidation.STRICT_ACTION,
        owns_segmented_validation_plan=False,
        can_attach_completion_contract=no_handoff,
        allows_completion_execution=no_completion_execution,
        allows_goal_tail_continuation=no_handoff,
        previews_successor_landing=False,
        build_edges=build_edges, edge_profile=edge_profile, edge_generation_order=5,
        edge_source_modes=frozenset({MovementMode.WALK}),
        search_offsets=search_offsets, forms_ground_traversal_run=False,
        edge_to_segment=edge_to_segment, merges_consecutive_edges=False,
        promote_consecutive_edges=unchanged_consecutive_edges,
        validate_profile_geometry=no_profile_geometry_validation,
        maximum_start_ticks=2, minimum_prewarm_prefix_ticks=3,
        maximum_solve_candidates=3, requires_observed_takeoff=True,
        allows_horizontal_collision=False, allows_successor_prewarm=False,
        checks_precomputed_kind_and_budget=False,
        following_fixed_route=no_following_fixed_route,
        solve_damage_budget=solve_damage_budget, solve_policy=unchanged_solve_policy,
        template_order=AirTemplateOrder.CONFIGURED,
        landing_height_matches=landing_height_matches,
        unsupported_solve_relation_reason="long_jump_requires_same_height_distance_3_or_4",
        permits_rejected_candidate_replay=no_handoff,
        entry_limits=entry_limits, entry_poses=frozenset({("standing", None)}),
        requires_sprint_food=True, checks_entry_velocity_direction=False,
        allows_wall_contact_while_preparing=False, can_settle_on_ground_before_start=True,
        accepts_moving_handoff=no_handoff, route_entry_window=segment_route_entry_window,
        may_start_from_own_entry_window=False, ground_continuation=no_ground_continuation,
        may_continue_during_direct=no_handoff, allows_forward_route_entry=no_handoff,
        edge_requires_ground_traversal_proof=no_handoff,
        requires_height_traversal_proof=no_handoff, accepts_ground_continuation=no_handoff,
        execution_mode=ExecutionMode.PYTHON_PER_TICK,
        create_controller=create_verified_controller,
        accepts_route_look_binding=rejects_route_look_binding, tracking_activity=False,
        kind_name="long_jump", edge_type=SurfaceLongJumpEdge, segment_type=LongJumpSegment,
        body_commitment=BodyCommitment.TRANSITION, requires_verified_motion=True,
        expected_damage_points=zero_damage, stop_hold=StopHold(True, None, None),
        solve_timing=SolveTiming.SYNC_TAKEOFF, sync_takeoff_templates=None,
        # Keep aligned with motion_coordination._SYNC_TAKEOFF_CHECK_RANGE_BLOCKS.
        entry_lookahead_blocks=3.0,
        solve_kind="long_jump", solve_geometry=long_jump_geometry,
        completed=surface_completed, entry_observation=no_entry_observation,
        precondition=ready_precondition, tracks_damage=False, damage_committed=no_damage_commit,
        segment_end_position=surface_end_position,
        following_motion_base_position=surface_end_position,
        segment_path_length=surface_path_length, edge_route_profile_id=air_edge_profile_id,
        edge_identity_profile_id=air_edge_profile_id,
        progress_fingerprint=surface_progress_fingerprint,
        initial_connection_fixed_route_id=no_fixed_route_id,
        terminal_path_length_override=no_terminal_path_length_override,
    )


def __getattr__(name):
    if name != "LONG_JUMP_SPEC":
        raise AttributeError(name)
    # The solver loads the registry after defining its proof contracts. Loading
    # it first also permits a cold import of this capability without a cycle.
    from mc2p.motion_nav import motion_solver
    if "LONG_JUMP_SPEC" not in globals():
        globals()["LONG_JUMP_SPEC"] = _make_spec()
    return globals()["LONG_JUMP_SPEC"]
