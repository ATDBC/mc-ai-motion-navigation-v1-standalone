"""Controlled descent facts; the coordinator still owns landing and reanchoring."""
from mc2p.motion_nav.actions.contracts import SolveTiming
from mc2p.motion_nav.movement_transition import MovementMode
from mc2p.motion_nav.actions.common import (
    no_search_offsets, unchanged_consecutive_edges,
    unchanged_solve_policy, unchanged_solve_damage_budget,
    no_following_fixed_route, no_landing_height, no_completion_execution,
)
from mc2p.motion_nav.actions.contracts import ExecutionMode, AirTemplateOrder
from mc2p.motion_nav.actions.common import create_verified_controller, rejects_route_look_binding
import math
from mc2p.motion_nav.action_requirements import (
    ActionPreconditionResult, ActionPreconditionStatus as Status,
    ActionPreconditionReason as Reason, AcquisitionSpec, acquisition_id,
)
from mc2p.motion_nav.geometry import QueryStatus, query_support
from mc2p.motion_nav.landing_evidence import (
    direct_drop_visual_evidence_sufficient, stale_landing_support,
)
from mc2p.motion_nav.world_model import CellKnowledge
from mc2p.contracts.action_v1 import MovementV1
from mc2p.motion_nav.action_route import ControlledDropSegment
from mc2p.motion_nav.motion_risk import conservative_plain_fall_damage_points
from mc2p.motion_nav.known_map_planner import SurfaceControlledDropEdge
from mc2p.motion_nav.actions.common import (surface_end_position, surface_path_length,
    surface_progress_fingerprint, air_edge_profile_id, no_fixed_route_id, no_terminal_path_length_override)
from mc2p.motion_nav.actions.contracts import ActionSpec, BodyCommitment, DependencyValidation, EntryObservation, EntryObservationContext, StopHold
from mc2p.motion_nav.actions.common import air_entry_limits, surface_completed, surface_geometry

from mc2p.motion_nav.actions.common import (
    no_handoff, no_ground_continuation, segment_route_entry_window,
)


def expected_damage_points(action):
    return conservative_plain_fall_damage_points(max(
        0.0, action.start_surface.position[1] - action.end_surface.position[1]))


def damage_committed(action, frame, *, force=False):
    return force or not frame.body.is_on_ground


def solve_geometry(action, anchor):
    return surface_geometry(action, anchor, 1.0, 80)


def entry_observation(action, frame, *, require_landing_sight=False):
    if isinstance(frame, EntryObservationContext):
        require_landing_sight = frame.require_landing_sight
        frame = frame.frame
    height = action.start_surface.position[1] - action.end_surface.position[1]
    large = require_landing_sight and height > 1.0 + 1.0e-6
    recheck = can_acquire = False
    if frame is not None and frame.body.is_on_ground:
        x, y, z = frame.body.position
        recheck = abs(y - action.start_surface.position[1]) <= .25
        region = action.start_surface.region
        can_acquire = (large and abs(y - action.start_surface.position[1]) <= .10
                       and region.min_x + .05 <= x <= region.max_x - .05
                       and region.min_z + .05 <= z <= region.max_z - .05)
    landing_cell = (action.end_surface.node_id.column_x, math.floor(action.end_surface.position[1]),
                    action.end_surface.node_id.column_z)
    return EntryObservation(landing_cell, action.dependencies, action.entry_window,
                            recheck, can_acquire, large)


def precondition(route, action_index, frame, *, task_id, edge_probe=None, acquisition_grant=None,
                 require_landing_sight=False):
    action = route.action_route.actions[action_index]
    entry = entry_observation(action, frame, require_landing_sight=require_landing_sight)
    if action.start_surface.position[1] - action.end_surface.position[1] <= 1.0 + 1.0e-6:
        return ActionPreconditionResult(Status.READY, Reason.READY)
    current, target = frame.body.position, action.end_surface.position
    body = frame.body.body_box.moved(target[0] - current[0], target[1] - current[1], target[2] - current[2])
    support = query_support(body, frame.world)
    if support.status is QueryStatus.NEEDS_INFORMATION:
        return ActionPreconditionResult(Status.NEEDS_INFORMATION, Reason.LANDING_SUPPORT_INFORMATION_REQUIRED,
                                        missing_cells=support.missing_cells)
    if support.status is QueryStatus.UNSUPPORTED:
        return ActionPreconditionResult(Status.REJECTED, Reason.LANDING_SUPPORT_UNSUPPORTED)
    if support.status is not QueryStatus.FEASIBLE or support.support_fraction <= 0.0:
        return ActionPreconditionResult(Status.REJECTED, Reason.LANDING_SUPPORT_MISSING)
    if not require_landing_sight:
        fact = frame.world.cell(entry.landing_cell)
        if fact.knowledge is CellKnowledge.UNKNOWN:
            return ActionPreconditionResult(Status.NEEDS_INFORMATION, Reason.LANDING_LOWER_EVIDENCE_REQUIRED,
                                            missing_cells=(entry.landing_cell,))
        if fact.knowledge is CellKnowledge.AIR:
            return ActionPreconditionResult(Status.READY, Reason.READY)
        return ActionPreconditionResult(Status.REJECTED, Reason.LANDING_SUPPORT_UNSUPPORTED)
    stale_support = stale_landing_support(frame, support.dependencies)
    fact = frame.world.cell(entry.landing_cell)
    if (fact.knowledge is CellKnowledge.BLOCK
            or acquisition_grant is not None and acquisition_grant.applies(route, action_index, frame)
            or direct_drop_visual_evidence_sufficient(frame, entry.landing_cell, edge_probe=edge_probe)):
        if stale_support:
            return ActionPreconditionResult(Status.NEEDS_INFORMATION, Reason.LANDING_SUPPORT_INFORMATION_REQUIRED,
                                            missing_cells=stale_support)
        return ActionPreconditionResult(Status.READY, Reason.READY)
    dependencies = tuple(sorted(set(action.dependencies) | set(support.dependencies) | {entry.landing_cell}))
    acquisition = AcquisitionSpec(acquisition_id(route, action_index, entry.landing_cell),
        task_id, route.goal_id, route.goal_revision, route.route_id, route.route_revision,
        action_index, entry.landing_cell, route.world_session, frame.world.geometry_revision, dependencies)
    return ActionPreconditionResult(Status.NEEDS_ACQUISITION, Reason.LANDING_LOWER_EVIDENCE_REQUIRED,
                                    acquisition, (entry.landing_cell,))



def landing_height_matches(delta):
    return (delta <= -1.0 + 1.0e-7 and delta >= -16.0 - 1.0e-7
            and math.isclose(delta, round(delta), abs_tol=1.0e-7))



def edge_profile(context):
    return context.action_profiles.profiles_for(CONTROLLED_DROP_SPEC.kind_name)


def build_edges(context, start, end):
    from mc2p.motion_nav.known_map_planner import (
        seconds_to_planning_ticks,
        PlanningBlockerKind, PlanningFrontierKind,
    )
    from mc2p.motion_nav.controlled_drop import ControlledDropEdge, query_controlled_drop
    found = []
    dx = end.node_id.column_x - start.node_id.column_x
    dz = end.node_id.column_z - start.node_id.column_z
    delta_y = end.position[1] - start.position[1]
    distance = abs(dx) + abs(dz)
    frontier_key = f"edge:{start.node_id!r}->{end.node_id!r}"
    if delta_y < -1.0e-6 and distance <= 1:
        for profile in edge_profile(context):
            direct_height = -delta_y
            predicted_damage = conservative_plain_fall_damage_points(
                direct_height
            )
            relation_is_supported = (
                distance == 1
                and direct_height <= 16.0 + 1.0e-6
                and math.isclose(
                    direct_height, round(direct_height), abs_tol=1.0e-6,
                )
                and context.damage_budget.maximum_expected_damage_points
                   + 1.0e-9 >= predicted_damage
            )
            intermediate_support = any(
                end.position[1] + 1.0e-6 < node.position[1]
                < start.position[1] - 1.0e-6
                for node in context.column(
                    end.node_id.column_x, end.node_id.column_z,
                )
            )
            if relation_is_supported and not intermediate_support:
                if math.isclose(direct_height, 1.0, abs_tol=1.0e-6):
                    drop = query_controlled_drop(
                        context.world, start.surface, end.surface, profile,
                    )
                    drop_status = drop.status
                    drop_dependencies = drop.dependencies
                else:
                    drop_status, drop_dependencies = \
                        context.provisional_direct_drop_query(
                            context.world, start.surface, end.surface,
                            body_height_blocks=context.body_height,
                        )
                context.remember_status(drop_status)
                context.record_blockers(
                    drop_status, drop_dependencies,
                    kind=PlanningBlockerKind.ACTION_PRECONDITION,
                    requirement_key=f"controlled-drop:{profile.profile_id}",
                    frontier_kind=PlanningFrontierKind.ACTION,
                    frontier_key=frontier_key,
                )
            else:
                drop_status = QueryStatus.UNSUPPORTED
                drop_dependencies = tuple(sorted(
                    set(start.dependencies) | set(end.dependencies)
                ))
            if drop_status is QueryStatus.FEASIBLE:
                estimated_ticks = max(
                    seconds_to_planning_ticks(profile.cost_seconds),
                    5 + math.ceil(math.sqrt(direct_height / .04)),
                )
                transition = context.air_transition(profile, drop_dependencies)
                air_edge = ControlledDropEdge(
                    start.node_id, end.node_id, profile.profile_id,
                    estimated_ticks * context.planning_tick_seconds,
                    drop_dependencies, transition,
                )
                found.append(SurfaceControlledDropEdge(
                    start.node_id, end.node_id, air_edge,
                    context.controlled_drop_entry_window(
                        start, end, profile=profile,
                    ),
                    predicted_damage,
                ))
    return tuple(found)


def edge_to_segment(edge, context):
    return ControlledDropSegment(
            edge.air_edge, context.previous.surface, context.next_node.surface,
            edge.dependencies, edge.transition, edge.entry_window,
        )

def prove_low_descent(context, nodes, edges, entry_state):
    """Try the first ground run of a selected real route, retaining its strict fallback."""
    from mc2p.motion_nav.fixed_route import RoutePoint
    from mc2p.motion_nav.ground_traversal import (
        MAXIMUM_CONTINUOUS_DROP_BLOCKS, ground_traversal_entry_route, verify_ground_traversal,
    )
    from mc2p.motion_nav.known_map_planner import SurfaceWalkEdge
    from mc2p.motion_nav.physics_adapter import PhysicsWorldView
    from mc2p.motion_nav.physics_types import JAVA_1_21_RULESET

    if entry_state is None or not entry_state.on_ground or entry_state.session != context.world.session:
        return None
    drops = []
    for end, edge in enumerate(edges):
        if type(edge) is SurfaceWalkEdge:
            continue
        if (type(edge) is SurfaceControlledDropEdge
                and edge.predicted_damage_points == 0.
                and nodes[end].position[1] - nodes[end + 1].position[1]
                <= MAXIMUM_CONTINUOUS_DROP_BLOCKS + 1.e-9):
            drops.append(end)
            continue
        break
    else:
        end = len(edges)
    while drops:
        run_nodes = nodes[:end + 1]
        route, node_path = ground_traversal_entry_route(
            entry_state, tuple(RoutePoint(*node.position) for node in run_nodes),
            tuple(node.node_id for node in run_nodes), 'continuous-low-descent',
        )
        offset = len(node_path) - len(run_nodes)
        verified = verify_ground_traversal(
            entry_state, route, PhysicsWorldView(context.world, JAVA_1_21_RULESET),
            context.ground_profile, maximum_ticks=200, surface_node_path=node_path,
            drop_landing=tuple((index + 1 + offset, nodes[index + 1].surface.region)
                               for index in drops),
        )
        if verified.plan is None:
            end = drops.pop()
            continue

        promoted = []
        for index in drops:
            edge = edges[index]
            dependencies = tuple(sorted(set(edge.dependencies) | set(verified.plan.dependencies)))
            walk = SurfaceWalkEdge(edge.start, edge.end, edge.cost_seconds, dependencies,
                context.walk_transition(context.ground_profile, edge.cost_seconds, dependencies,
                                        mode_profile=context.ground_mode_profile), True)
            promoted.append((index, walk))
        return tuple(promoted), verified.plan
    return None


def promote_consecutive_edges(context, value, disabled_edges):
    """Promote the first continuous stair descent to one proved Walk run.

    Two or more consecutive one-block descents in the same direction model
    Minecraft's normal keep-moving stair descent. The 1.21 calculator proves
    the whole run from the concrete entry state before execution.
    """
    if not value.path or value.cost_seconds is None:
        return value
    from dataclasses import replace
    from mc2p.motion_nav.actions.registry import ACTION_REGISTRY
    from mc2p.motion_nav.known_map_planner import (
        SurfaceWalkEdge,
    )
    index = 0
    while (index < len(value.segments)
           and ACTION_REGISTRY.for_edge(type(value.segments[index])).forms_ground_traversal_run):
        index += 1
    first = index
    direction = None
    while index < len(value.segments):
        edge = value.segments[index]
        if type(edge) is not SurfaceControlledDropEdge:
            break
        start_node = context.nodes[edge.start]
        end_node = context.nodes[edge.end]
        dx = edge.end.column_x - edge.start.column_x
        dz = edge.end.column_z - edge.start.column_z
        step_direction = (dx, dz)
        if (
            abs(dx) + abs(dz) != 1
            or not math.isclose(
                start_node.position[1] - end_node.position[1],
                1.0,
                abs_tol=1.0e-6,
            )
            or edge.predicted_damage_points > 1.0e-9
            or (edge.start, edge.end)
                in disabled_edges
            or (direction is not None and step_direction != direction)
        ):
            break
        direction = step_direction
        index += 1
    if index - first < 2:
        return value

    converted = list(value.segments)
    old_ticks = 0
    new_ticks = 0
    cost_seconds = (
        1.0 / context.ground_profile.maximum_speed_blocks_per_second
    )
    for edge_index in range(first, index):
        edge = value.segments[edge_index]
        assert type(edge) is SurfaceControlledDropEdge
        old_ticks += context.surface_edge_cost_ticks(edge)
        walk = SurfaceWalkEdge(
            edge.start,
            edge.end,
            cost_seconds,
            edge.dependencies,
            context.walk_transition(
                context.ground_profile,
                cost_seconds,
                edge.dependencies,
                mode_profile=context.ground_mode_profile,
            ),
            True,
        )
        converted[edge_index] = walk
        new_ticks += context.surface_edge_cost_ticks(walk)
    return replace(
        value,
        segments=tuple(converted),
        cost_seconds=float(int(value.cost_seconds) - old_ticks + new_ticks),
    )


def validate_profile_geometry(profile):
    from mc2p.contracts.common import ContractViolation
    if profile.mode is MovementMode.CONTROLLED_DROP:
        fall = max(0.0, -profile.target_height_delta_blocks)
        if fall > profile.maximum_fall_distance_blocks + 1.0e-9:
            raise ContractViolation("controlled drop exceeds its zero-damage fall range")


def load_profile(config_root, environment, catalog):
    from mc2p.motion_nav.air_motion import load_air_motion_profiles
    profile, = load_air_motion_profiles(config_root / 'air-motions-b09-v1.json', environment=environment, catalog=catalog, mode=MovementMode.CONTROLLED_DROP)
    validate_profile_geometry(profile)
    return profile


CONTROLLED_DROP_SPEC = ActionSpec(
    load_profile=load_profile,
    dependency_validation=DependencyValidation.STRICT_ACTION,
    owns_segmented_validation_plan=False,
    can_attach_completion_contract=no_handoff,
    allows_completion_execution=no_completion_execution,
    allows_goal_tail_continuation=no_handoff,
    previews_successor_landing=False,
    build_edges=build_edges, edge_profile=edge_profile,
    edge_generation_order=3,
    edge_source_modes=frozenset({MovementMode.WALK}),
    search_offsets=no_search_offsets,
    forms_ground_traversal_run=False,
    edge_to_segment=edge_to_segment, merges_consecutive_edges=False,
    promote_consecutive_edges=promote_consecutive_edges,
    validate_profile_geometry=validate_profile_geometry,
    maximum_start_ticks=3, minimum_prewarm_prefix_ticks=4,
    maximum_solve_candidates=64,
    requires_observed_takeoff=False,
    allows_horizontal_collision=False,
    allows_successor_prewarm=False,
    checks_precomputed_kind_and_budget=True,
    following_fixed_route=no_following_fixed_route,
    solve_damage_budget=unchanged_solve_damage_budget,
    solve_policy=unchanged_solve_policy,
    template_order=AirTemplateOrder.WALK_OFF_FIRST,
    landing_height_matches=landing_height_matches,
    unsupported_solve_relation_reason="air_transition_relation_is_unsupported",
    permits_rejected_candidate_replay=no_handoff,
    entry_limits=air_entry_limits,
    entry_poses=frozenset({("standing", None), ("crouching", True)}),
    requires_sprint_food=False,
    checks_entry_velocity_direction=True,
    allows_wall_contact_while_preparing=False,
    can_settle_on_ground_before_start=True,
    accepts_moving_handoff=no_handoff, route_entry_window=segment_route_entry_window,
    may_start_from_own_entry_window=True, ground_continuation=no_ground_continuation,
    may_continue_during_direct=no_handoff, allows_forward_route_entry=no_handoff,
    edge_requires_ground_traversal_proof=no_handoff,
    requires_height_traversal_proof=no_handoff, accepts_ground_continuation=no_handoff,
    execution_mode=ExecutionMode.PYTHON_PER_TICK, create_controller=create_verified_controller,
    accepts_route_look_binding=rejects_route_look_binding, tracking_activity=False,
    kind_name="controlled_drop", edge_type=SurfaceControlledDropEdge,
    segment_end_position=surface_end_position, following_motion_base_position=surface_end_position,
    segment_path_length=surface_path_length,
    edge_route_profile_id=air_edge_profile_id, edge_identity_profile_id=air_edge_profile_id,
    progress_fingerprint=surface_progress_fingerprint,
    initial_connection_fixed_route_id=no_fixed_route_id,
    terminal_path_length_override=no_terminal_path_length_override,
    segment_type=ControlledDropSegment, body_commitment=BodyCommitment.TRANSITION,
    requires_verified_motion=True, expected_damage_points=expected_damage_points,
    stop_hold=StopHold(True, MovementV1(sneak=True), MovementV1(sneak=True)),
    solve_timing=SolveTiming.BACKGROUND, sync_takeoff_templates=None, solve_kind='controlled_drop',
    solve_geometry=solve_geometry, completed=surface_completed,
    entry_observation=entry_observation, precondition=precondition,
    tracks_damage=True, damage_committed=damage_committed,
)
