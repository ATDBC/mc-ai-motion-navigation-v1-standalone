"""Explicit jump_up capability facts."""
from mc2p.motion_nav.movement_transition import MovementMode
from mc2p.motion_nav.actions.common import (
    no_search_offsets, unchanged_consecutive_edges, no_profile_geometry_validation,
    unchanged_solve_policy, unchanged_solve_damage_budget,
    no_following_fixed_route, no_landing_height, no_completion_execution,
)
from mc2p.motion_nav.actions.contracts import ExecutionMode, AirTemplateOrder, SolveTiming
from mc2p.motion_nav.actions.common import create_verified_controller, rejects_route_look_binding
import math
from mc2p.motion_nav.action_route import JumpUpSegment
from mc2p.motion_nav.known_map_planner import SurfaceJumpUpEdge
from mc2p.motion_nav.motion_solver import AirTransitionCommandTemplate, LandingRegion
from mc2p.motion_nav.actions.contracts import ActionSpec, BodyCommitment, DependencyValidation, HandoffEntryLimits, SolveGeometry, StopHold
from mc2p.motion_nav.actions.common import (
    zero_damage, no_damage_commit, no_entry_observation, ready_precondition,
    no_fixed_route_id, no_terminal_path_length_override, region_completed, fingerprint,
)

from mc2p.motion_nav.actions.common import (
    no_handoff, no_ground_continuation, segment_route_entry_window,
)


def jump_up_geometry(action, anchor):
    x, y, z = action.edge.end
    half = None if anchor is None else anchor.physics_state.body_width / 2.0
    landing = (None if half is None else LandingRegion(
        x + half, x + 1.0 - half, z + half, z + 1.0 - half, float(y)))
    sx, sy, sz = action.edge.start
    return SolveGeometry(action.edge.direction, landing, (sx + .5, float(sy), sz + .5), 40)


def jump_up_completed(action, frame):
    x, y, z = action.edge.end
    return region_completed(frame, float(x), float(x + 1), float(z), float(z + 1), float(y))


def segment_end_position(action): return action.edge.end
def following_motion_base_position(action):
    return action.edge.end[0] + .5, float(action.edge.end[1]), action.edge.end[2] + .5
def segment_path_length(action): return math.dist(action.edge.start, action.edge.end)
def edge_profile_id(edge): return edge.jump_edge.profile_id
def progress_fingerprint(action): return fingerprint((action.edge.start, action.edge.end))


def entry_limits(action, context, config, motion_profile):
    from mc2p.contracts.common import ContractViolation
    profile = context.action_profiles.profile_by_id(action.edge.profile_id)
    if profile is None or profile not in context.action_profiles.profiles_for(JUMP_UP_SPEC.kind_name):
        raise ContractViolation("JumpUp segment requires a calibrated profile")
    return HandoffEntryLimits(profile.entry_center_tolerance_blocks,
                              profile.maximum_entry_speed_blocks_per_second, None)



def landing_height_matches(delta): return math.isclose(delta, 1.0, abs_tol=1.0e-7)



def edge_profile(context):
    return context.action_profiles.profiles_for(JUMP_UP_SPEC.kind_name)


def build_edges(context, start, end):
    from mc2p.motion_nav.known_map_planner import (
        PlanningBlockerKind, PlanningFrontierKind,
    )
    from mc2p.motion_nav.jump_up import JumpUpEdge, query_jump_up
    from mc2p.motion_nav.geometry import QueryStatus
    found = []
    dx = end.node_id.column_x - start.node_id.column_x
    dz = end.node_id.column_z - start.node_id.column_z
    delta_y = end.position[1] - start.position[1]
    distance = abs(dx) + abs(dz)
    frontier_key = f"edge:{start.node_id!r}->{end.node_id!r}"
    for profile in edge_profile(context):
        if (abs(delta_y) > 1.0e-6 and distance <= 1
              and abs(delta_y - 1.0) <= 1.0e-6
              and distance == 1
              and abs(start.position[0] - (start.node_id.column_x + .5)) <= 1.0e-6
              and abs(start.position[2] - (start.node_id.column_z + .5)) <= 1.0e-6
              and abs(end.position[0] - (end.node_id.column_x + .5)) <= 1.0e-6
              and abs(end.position[2] - (end.node_id.column_z + .5)) <= 1.0e-6
              and abs(start.position[1] - round(start.position[1])) <= 1.0e-6
              and abs(end.position[1] - round(end.position[1])) <= 1.0e-6):
            start_id = (
                start.node_id.column_x, round(start.position[1]),
                start.node_id.column_z,
            )
            end_id = (
                end.node_id.column_x, round(end.position[1]),
                end.node_id.column_z,
            )
            jump = query_jump_up(
                context.world, start_id, end_id, profile,
            )
            context.remember_status(jump.status)
            context.record_blockers(
                jump.status, jump.dependencies,
                kind=PlanningBlockerKind.ACTION_PRECONDITION,
                requirement_key=f"jump-up:{profile.profile_id}",
                frontier_kind=PlanningFrontierKind.ACTION,
                frontier_key=frontier_key,
            )
            if jump.status is QueryStatus.FEASIBLE:
                jump_edge = JumpUpEdge(
                    start_id, end_id, profile.profile_id,
                    (dx, dz), profile.cost_seconds,
                    jump.dependencies,
                    context.jump_transition(profile, jump.dependencies),
                )
                found.append(SurfaceJumpUpEdge(
                    start.node_id, end.node_id, jump_edge,
                    context.action_entry_window(
                        start, end,
                        profile_id=profile.profile_id,
                        minimum_speed=0.0,
                        maximum_speed=(
                            profile
                            .maximum_entry_speed_blocks_per_second
                        ),
                        center_tolerance=(
                            profile.entry_center_tolerance_blocks
                        ),
                        maximum_forward_offset=(
                            profile.maximum_forward_offset_blocks
                        ),
                        maximum_backward_offset=(
                            profile.maximum_backward_offset_blocks
                        ),
                        maximum_lateral_offset=(
                            profile.maximum_lateral_offset_blocks
                        ),
                        maximum_yaw_error_degrees=(
                            profile.maximum_yaw_error_degrees
                        ),
                    ),
                ))
    return tuple(found)


def edge_to_segment(edge, context):
    return JumpUpSegment(
            edge.jump_edge, edge.dependencies, edge.transition, edge.entry_window,
        )

def load_profile(config_root, environment, catalog):
    from mc2p.motion_nav.jump_up import load_jump_up_profile
    return load_jump_up_profile(config_root / 'jump-up-b06-v1.json', environment=environment, catalog=catalog)


JUMP_UP_SPEC = ActionSpec(
    load_profile=load_profile,
    dependency_validation=DependencyValidation.STRICT_ACTION,
    owns_segmented_validation_plan=False,
    can_attach_completion_contract=no_handoff,
    allows_completion_execution=no_completion_execution,
    allows_goal_tail_continuation=no_handoff,
    previews_successor_landing=False,
    build_edges=build_edges, edge_profile=edge_profile,
    edge_generation_order=2,
    edge_source_modes=frozenset({MovementMode.WALK}),
    search_offsets=no_search_offsets,
    forms_ground_traversal_run=False,
    edge_to_segment=edge_to_segment, merges_consecutive_edges=False,
    promote_consecutive_edges=unchanged_consecutive_edges,
    validate_profile_geometry=no_profile_geometry_validation,
    maximum_start_ticks=3, minimum_prewarm_prefix_ticks=0,
    maximum_solve_candidates=64,
    requires_observed_takeoff=True,
    allows_horizontal_collision=True,
    allows_successor_prewarm=False,
    allows_stable_landing_fallback=True,
    checks_precomputed_kind_and_budget=True,
    following_fixed_route=no_following_fixed_route,
    solve_damage_budget=unchanged_solve_damage_budget,
    solve_policy=unchanged_solve_policy,
    template_order=AirTemplateOrder.FORWARD_FIRST,
    landing_height_matches=landing_height_matches,
    unsupported_solve_relation_reason="air_transition_relation_is_unsupported",
    permits_rejected_candidate_replay=no_handoff,
    entry_limits=entry_limits,
    entry_poses=frozenset({("standing", None)}),
    requires_sprint_food=True,
    checks_entry_velocity_direction=False,
    allows_wall_contact_while_preparing=True,
    can_settle_on_ground_before_start=True,
    accepts_moving_handoff=no_handoff, route_entry_window=segment_route_entry_window,
    may_start_from_own_entry_window=False, ground_continuation=no_ground_continuation,
    may_continue_during_direct=no_handoff, allows_forward_route_entry=no_handoff,
    edge_requires_ground_traversal_proof=no_handoff,
    requires_height_traversal_proof=no_handoff, accepts_ground_continuation=no_handoff,
    execution_mode=ExecutionMode.PYTHON_PER_TICK, create_controller=create_verified_controller,
    accepts_route_look_binding=rejects_route_look_binding, tracking_activity=False, kind_name="jump_up", edge_type=SurfaceJumpUpEdge,
               segment_type=JumpUpSegment, body_commitment=BodyCommitment.TRANSITION,
               requires_verified_motion=True, expected_damage_points=zero_damage,
               stop_hold=StopHold(False, None, None), solve_timing=SolveTiming.SYNC_TAKEOFF,
               # Keep aligned with motion_coordination._SYNC_TAKEOFF_CHECK_RANGE_BLOCKS.
               entry_lookahead_blocks=3.0,
               # T112/T113: bounded synchronous search, in the verified order.
               sync_takeoff_templates=(
                   AirTransitionCommandTemplate(0, 1, True, True, 1, 8),
                   AirTransitionCommandTemplate(1, 1, True, True, 1, 8),
                   AirTransitionCommandTemplate(0, 1, True, True, 1, 1),
               ),
               solve_kind='jump_up', solve_geometry=jump_up_geometry,
               completed=jump_up_completed, entry_observation=no_entry_observation,
               precondition=ready_precondition, tracks_damage=False, damage_committed=no_damage_commit,
               segment_end_position=segment_end_position,
               following_motion_base_position=following_motion_base_position,
               segment_path_length=segment_path_length,
               edge_route_profile_id=edge_profile_id,
               edge_identity_profile_id=edge_profile_id,
               progress_fingerprint=progress_fingerprint,
               initial_connection_fixed_route_id=no_fixed_route_id,
               terminal_path_length_override=no_terminal_path_length_override)
