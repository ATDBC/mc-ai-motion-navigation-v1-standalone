"""Explicit jump_gap capability facts."""
from mc2p.motion_nav.actions.contracts import SolveTiming
from mc2p.motion_nav.movement_transition import MovementMode
from mc2p.motion_nav.actions.common import (
    no_search_offsets, unchanged_consecutive_edges,
    unchanged_solve_policy, unchanged_solve_damage_budget,
    no_following_fixed_route, no_landing_height, no_completion_execution,
)
import math
from dataclasses import replace
from mc2p.motion_nav.motion_solver import AirTransitionCommandTemplate
from mc2p.motion_nav.motion_risk import TaskDamageBudget
from mc2p.motion_nav.actions.contracts import ExecutionMode, AirTemplateOrder
from mc2p.motion_nav.actions.common import create_verified_controller, rejects_route_look_binding
from mc2p.motion_nav.action_route import JumpGapSegment
from mc2p.motion_nav.known_map_planner import SurfaceJumpGapEdge
from mc2p.motion_nav.actions.contracts import (
    ActionSpec, BodyCommitment, DependencyValidation, StopHold,
)
from mc2p.motion_nav.actions.common import (
    zero_damage, no_damage_commit, no_entry_observation, ready_precondition,
    no_fixed_route_id, no_terminal_path_length_override, surface_end_position,
    surface_path_length, surface_progress_fingerprint, air_edge_profile_id,
    air_entry_limits, surface_completed, surface_geometry,
)

from mc2p.motion_nav.actions.common import (
    no_handoff, no_ground_continuation, segment_route_entry_window,
)


def gap_geometry(action, anchor): return surface_geometry(action, anchor, 2.0, 20)



def landing_height_matches(delta): return math.isclose(delta, 0.0, abs_tol=1.0e-7)


def solve_damage_budget(budget): return TaskDamageBudget()


def solve_policy(policy, continuation):
    if continuation is None:
        return policy
    return replace(policy, templates=(
        AirTransitionCommandTemplate(0, 1, True, True, 1, 19, False),
        AirTransitionCommandTemplate(0, 1, True, True, 1, 19, True),
        *policy.templates[:10],
    ))



def edge_profile(context):
    return context.action_profiles.profiles_for(JUMP_GAP_SPEC.kind_name)


def build_edges(context, start, end):
    from mc2p.motion_nav.known_map_planner import (
        PlanningBlockerKind, PlanningFrontierKind,
    )
    from mc2p.motion_nav.jump_gap import JumpGapEdge, query_jump_gap
    from mc2p.motion_nav.geometry import QueryStatus
    found = []
    dx = end.node_id.column_x - start.node_id.column_x
    dz = end.node_id.column_z - start.node_id.column_z
    delta_y = end.position[1] - start.position[1]
    distance = abs(dx) + abs(dz)
    frontier_key = f"edge:{start.node_id!r}->{end.node_id!r}"
    for profile in edge_profile(context):
        if abs(delta_y) > 1.0e-6:
            continue
        if distance != profile.horizontal_cells:
            pass
        else:
            unit_x, unit_z = dx // distance, dz // distance
            middle = context.column(
                start.node_id.column_x + unit_x,
                start.node_id.column_z + unit_z,
            )
            middle_status = context.column_status.get(
                (start.node_id.column_x + unit_x,
                 start.node_id.column_z + unit_z),
                QueryStatus.NEEDS_INFORMATION,
            )
            middle_has_walk_connection = any(
                abs(node.position[1] - start.position[1])
                <= .6 + 1.0e-9
                and abs(end.position[1] - node.position[1])
                <= .6 + 1.0e-9
                for node in middle
            )
            if (middle_status is not QueryStatus.UNSUPPORTED
                    and not middle_has_walk_connection):
                jump = query_jump_gap(
                    context.world, start.surface, end.surface, profile,
                )
                context.remember_status(jump.status)
                context.record_blockers(
                    jump.status, jump.dependencies,
                    kind=PlanningBlockerKind.ACTION_PRECONDITION,
                    requirement_key=f"jump-gap:{profile.profile_id}",
                    frontier_kind=PlanningFrontierKind.ACTION,
                    frontier_key=frontier_key,
                )
                if jump.status is QueryStatus.FEASIBLE:
                    transition = context.air_transition(profile, jump.dependencies)
                    air_edge = JumpGapEdge(
                        start.node_id, end.node_id, profile.profile_id,
                        profile.cost_seconds, jump.dependencies, transition,
                    )
                    found.append(SurfaceJumpGapEdge(
                        start.node_id, end.node_id, air_edge,
                        context.action_entry_window(
                            start, end, profile_id=profile.profile_id,
                            minimum_speed=(
                                profile.minimum_entry_speed_blocks_per_second
                            ),
                            maximum_speed=(
                                profile.maximum_entry_speed_blocks_per_second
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
    return JumpGapSegment(
            edge.air_edge, context.previous.surface, context.next_node.surface,
            edge.dependencies, edge.transition, edge.entry_window,
        )


def search_offsets(profiles):
    return tuple(offset for profile in profiles
        for cells in (profile.horizontal_cells,)
        for offset in ((-cells, 0), (0, -cells), (0, cells), (cells, 0)))

def validate_profile_geometry(profile):
    from mc2p.contracts.common import ContractViolation
    if (profile.mode is not MovementMode.CONTROLLED_DROP
            and abs(profile.target_height_delta_blocks) > 1.0e-9):
        raise ContractViolation("B09 gap jump profile must land at the start height")


def load_profile(config_root, environment, catalog):
    from mc2p.motion_nav.air_motion import load_air_motion_profiles
    profile, = load_air_motion_profiles(config_root / 'air-motions-b09-v1.json', environment=environment, catalog=catalog, mode=MovementMode.JUMP_GAP)
    validate_profile_geometry(profile)
    return profile


JUMP_GAP_SPEC = ActionSpec(
    load_profile=load_profile,
    dependency_validation=DependencyValidation.STRICT_ACTION,
    owns_segmented_validation_plan=False,
    can_attach_completion_contract=no_handoff,
    allows_completion_execution=no_completion_execution,
    allows_goal_tail_continuation=no_handoff,
    previews_successor_landing=False,
    build_edges=build_edges, edge_profile=edge_profile,
    edge_generation_order=4,
    edge_source_modes=frozenset({MovementMode.WALK, MovementMode.SPRINT, MovementMode.CROUCH, MovementMode.CRAWL}),
    search_offsets=search_offsets,
    forms_ground_traversal_run=False,
    edge_to_segment=edge_to_segment, merges_consecutive_edges=False,
    promote_consecutive_edges=unchanged_consecutive_edges,
    validate_profile_geometry=validate_profile_geometry,
    maximum_start_ticks=2, minimum_prewarm_prefix_ticks=3,
    maximum_solve_candidates=12,
    requires_observed_takeoff=True,
    allows_horizontal_collision=False,
    allows_successor_prewarm=False,
    checks_precomputed_kind_and_budget=False,
    following_fixed_route=no_following_fixed_route,
    solve_damage_budget=solve_damage_budget,
    solve_policy=solve_policy,
    template_order=AirTemplateOrder.CONTINUATION,
    landing_height_matches=landing_height_matches,
    unsupported_solve_relation_reason="jump_gap_is_outside_b10b_trial",
    permits_rejected_candidate_replay=no_handoff,
    entry_limits=air_entry_limits,
    entry_poses=frozenset({("standing", None)}),
    requires_sprint_food=True,
    checks_entry_velocity_direction=True,
    allows_wall_contact_while_preparing=False,
    can_settle_on_ground_before_start=True,
    accepts_moving_handoff=no_handoff, route_entry_window=segment_route_entry_window,
    may_start_from_own_entry_window=False, ground_continuation=no_ground_continuation,
    may_continue_during_direct=no_handoff, allows_forward_route_entry=no_handoff,
    edge_requires_ground_traversal_proof=no_handoff,
    requires_height_traversal_proof=no_handoff, accepts_ground_continuation=no_handoff,
    execution_mode=ExecutionMode.PYTHON_PER_TICK, create_controller=create_verified_controller,
    accepts_route_look_binding=rejects_route_look_binding, tracking_activity=False, kind_name="jump_gap", edge_type=SurfaceJumpGapEdge,
               segment_type=JumpGapSegment, body_commitment=BodyCommitment.TRANSITION,
               requires_verified_motion=True, expected_damage_points=zero_damage,
               stop_hold=StopHold(True, None, None), solve_timing=SolveTiming.BACKGROUND, sync_takeoff_templates=None,
               solve_kind='jump_gap', solve_geometry=gap_geometry,
               completed=surface_completed, entry_observation=no_entry_observation,
               precondition=ready_precondition, tracks_damage=False, damage_committed=no_damage_commit,
               segment_end_position=surface_end_position,
               following_motion_base_position=surface_end_position,
               segment_path_length=surface_path_length,
               edge_route_profile_id=air_edge_profile_id,
               edge_identity_profile_id=air_edge_profile_id,
               progress_fingerprint=surface_progress_fingerprint,
               initial_connection_fixed_route_id=no_fixed_route_id,
               terminal_path_length_override=no_terminal_path_length_override)
