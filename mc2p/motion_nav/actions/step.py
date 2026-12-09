"""Explicit step capability facts."""
from dataclasses import replace
import math
from mc2p.contracts.action_v1 import LookV1, MovementV1
from mc2p.motion_nav.geometry import QueryStatus
from mc2p.motion_nav.ground_motion import world_direction_control
from mc2p.motion_nav.motion_risk import landing_damage_points
from mc2p.motion_nav.online_motion import project_movement_command
from mc2p.motion_nav.physics_1_21 import step as physics_step
from mc2p.motion_nav.physics_adapter import PhysicsWorldView
from mc2p.motion_nav.physics_types import JAVA_1_21_RULESET
from mc2p.motion_nav.recovery import recovery_tick_input
from mc2p.motion_nav.body_control import BodyControlPhase
from mc2p.motion_nav.movement_transition import MovementMode
from mc2p.motion_nav.safety import ground_material_maybe_needed, verify_ground_material_window
from mc2p.motion_nav.thin_snow import thin_snow_foundations_along
from mc2p.motion_nav.actions.common import (
    no_search_offsets, unchanged_consecutive_edges, no_profile_geometry_validation,
    unchanged_solve_policy, unchanged_solve_damage_budget,
    no_following_fixed_route, no_landing_height, no_completion_execution,
)
from mc2p.contracts.common import ContractViolation
from mc2p.motion_nav.actions.common import ControllerDefaults, rejects_route_look_binding
from mc2p.motion_nav.actions.contracts import (
    ActionRouteState, AirTemplateOrder, ControllerTickContext, ControllerTickResult, ExecutionMode,
)
from mc2p.motion_nav.step_transition import StepController as _StepController, StepState
from mc2p.motion_nav.action_route import StepSegment
from mc2p.motion_nav.step_transition import StepEdge
from mc2p.motion_nav.actions.contracts import (
    ActionSpec, BodyCommitment, DependencyValidation, HandoffEntryLimits, StopHold,
)
from mc2p.motion_nav.actions.common import (
    zero_damage, no_damage_commit, no_entry_observation, no_destination_completion,
    ready_precondition, no_fixed_route_id, no_terminal_path_length_override,
    surface_end_position, surface_path_length, surface_progress_fingerprint,
)

from mc2p.motion_nav.actions.common import (
    no_handoff, no_ground_continuation, segment_route_entry_window,
)


def edge_profile_id(edge): return edge.profile_id


class StepController(_StepController, ControllerDefaults):
    """Translate Step results while retaining the existing state machine."""

    def __init__(self, profile):
        super().__init__(profile, allow_thin_snow=True)

    def decide_tick(self, context):
        anchor, frame = context.state_anchor, context.frame
        current_anchor = (anchor is not None
                          and anchor.session == frame.session
                          and anchor.observation_sequence_id == frame.body.sequence_id
                          and (frame.body.movement_tick_id is None
                               or anchor.movement_tick_id == frame.body.movement_tick_id))
        ascending = (self._start is not None and self._end is not None
                     and self._end.position[1] > self._start.position[1])
        if (ascending and not current_anchor and context.input_confirmed
                and not context.cancel_requested and not self._cancel_requested
                and self.state in {StepState.PREPARE, StepState.MOVING, StepState.VERIFY_LANDING}
                and (context.input_ledger is not None or thin_snow_foundations_along(
                    frame.world, self._start.position, self._end.position))):
            return ControllerTickResult(submit_input=False, reason="step_observed_state_required")
        decision = self.decide(frame, input_confirmed=context.input_confirmed)
        terminal = {
            StepState.BLOCKED: ActionRouteState.BLOCKED,
            StepState.NEEDS_INFORMATION: ActionRouteState.NEEDS_INFORMATION,
            StepState.UNSUPPORTED: ActionRouteState.UNSUPPORTED,
            StepState.FAILED: ActionRouteState.FAILED,
            StepState.CANCELLED: ActionRouteState.CANCELLED,
            StepState.INPUT_LOST: ActionRouteState.INPUT_LOST,
        }
        if decision.state is StepState.COMPLETE:
            return ControllerTickResult(advance=True)
        movement, look, lease = decision.movement, None, decision.input_lease_ticks
        recovery_phase = None
        if (current_anchor and ascending
                and decision.state in {StepState.MOVING, StepState.VERIFY_LANDING}):
            proved = self._material_tick(context, movement, decision.reason_code)
            if proved is not None:
                return proved
        if (decision.state is StepState.CANCELLING and current_anchor
                and frame.body.health_points is not None):
            movement, yaw, _ = recovery_tick_input(
                anchor.physics_state, frame.world,
                remaining_damage_points=context.remaining_damage_points,
                current_health_points=frame.body.health_points,
                preferred_supports=context.preferred_supports,
            )
            lease = 1
            recovery_phase = BodyControlPhase.ENTRY_RECOVERY
            if yaw is not None:
                look = LookV1(math.degrees(math.atan2(
                    math.sin(yaw-frame.body.yaw_radians),
                    math.cos(yaw-frame.body.yaw_radians))), 0.)
        return ControllerTickResult(
            state=terminal.get(decision.state,
                ActionRouteState.CANCELLING if context.cancel_requested else None),
            movement=movement, look=look, input_lease_ticks=lease,
            body_phase=recovery_phase,
            reason=decision.reason_code, missing_cells=decision.missing_cells,
        )

    def _material_tick(
        self, context: ControllerTickContext, movement: MovementV1, reason: str,
    ) -> ControllerTickResult | None:
        frame = context.frame
        assert context.state_anchor is not None
        state = context.state_anchor.physics_state
        world = PhysicsWorldView(frame.world, JAVA_1_21_RULESET)
        start, end = self._start, self._end
        assert start is not None and end is not None
        x, y, z = state.position
        vx, _, vz = state.velocity_blocks_per_tick
        # Include the active tick and all possible neutral displacement. A down
        # step within the release uses at most airborne retention.
        horizon = 1. + 1. / (1. - .91)
        acceleration = state.movement_speed_attribute * 1.300001
        reach_x = (abs(vx) + acceleration) * horizon
        reach_z = (abs(vz) + acceleration) * horizon
        foundations = thin_snow_foundations_along(frame.world,
            (x - reach_x, min(start.position[1], y), z - reach_z),
            (x + reach_x, end.position[1], z + reach_z),
            half_width=state.body_width / 2.)
        if not foundations and not ground_material_maybe_needed(state, movement, world, 1):
            # The active input may change which layer supplies the coefficient.
            # Check the actual rise while we still have an exact lower anchor.
            if y >= end.position[1] or not ground_material_maybe_needed(
                    replace(state, position=(x, end.position[1], z)), movement, world, 1):
                return None
            projected = project_movement_command(state, movement)
            if projected.tick_input is not None:
                exact = physics_step(state, projected.tick_input, world, JAVA_1_21_RULESET)
                if exact.next_state is not None and exact.next_state.position[1] <= y:
                    return None

        dx = end.position[0] - start.position[0]
        dz = end.position[2] - start.position[2]

        def lateral(x, z):
            return dz * (x - start.position[0]) - dx * (z - start.position[2])

        limits = tuple(
            lateral(x, z) for region in (start.region, end.region)
            for x in (region.min_x, region.max_x) for z in (region.min_z, region.max_z)
        )
        low, high = min(limits), max(limits)
        lowest_y = min((start.position[1], *(source.minimum_feet_y for source in foundations
            if start.position[1] <= source.nominal_feet_y <= end.position[1])))
        lowest_target_y = min((end.position[1], *(source.minimum_feet_y
            for source in end.thin_snow_foundations if source in foundations)))

        def allows_bounds(minimum, maximum):
            return (lowest_y - 1.e-6 <= minimum[1]
                    and maximum[1] <= end.position[1] + 1.e-6
                    and all(low - 1.e-6 <= lateral(x, z) <= high + 1.e-6
                            for x in (minimum[0], maximum[0])
                            for z in (minimum[2], maximum[2])))

        def allows_transition(previous, outcome):
            return (outcome.on_ground and not outcome.horizontal_collision
                    and landing_damage_points(previous, outcome) == 0.
                    and allows_bounds(outcome.position, outcome.position))

        def verify(command):
            return verify_ground_material_window(
                state, command, world, control_ticks=1, profile=context.ground_profile,
                allows_transition=allows_transition, allows_bounds=allows_bounds,
                thin_snow_foundations=foundations,
            )

        neutral = MovementV1()
        moving = self._speed(frame) > self.profile.maximum_exit_speed_blocks_per_second
        coast = None
        if moving and y >= lowest_target_y - 1.e-6:
            coast = verify(neutral)
            if coast.material_proof is not None:
                release = coast.material_proof.releases[0]
                stop_x = (release.maximum if vx > 0 else release.minimum)[0]
                stop_z = (release.maximum if vz > 0 else release.minimum)[2]
                error_x = end.position[0] - stop_x
                error_z = end.position[2] - stop_z
                if math.hypot(error_x, error_z) <= self.profile.target_horizontal_radius_blocks:
                    movement = neutral
                    reason = "step_releasing_to_proven_ground"
                elif vx * error_x + vz * error_z < 0.:
                    direction = world_direction_control(error_x, error_z, state.yaw_radians)
                    octant = math.pi / 4. * round(math.atan2(
                        -direction.strafe, direction.forward) / (math.pi / 4.))
                    movement = MovementV1(forward=round(math.cos(octant)),
                                          strafe=round(math.sin(octant)))
                    reason = "step_braking_toward_endpoint"
        verified = coast if movement == neutral and coast is not None else verify(movement)
        if verified.material_proof is None and movement != neutral and moving:
            coast = coast if coast is not None else verify(neutral)
            if coast.material_proof is not None:
                movement = neutral
                verified = coast
                reason = "step_releasing_to_proven_ground"
        if verified.material_proof is None:
            return ControllerTickResult(
                state={QueryStatus.NEEDS_INFORMATION: ActionRouteState.NEEDS_INFORMATION,
                       QueryStatus.UNSUPPORTED: ActionRouteState.UNSUPPORTED}.get(
                           verified.status, ActionRouteState.BLOCKED),
                submit_input=False, reason=verified.reason, missing_cells=verified.missing_cells,
            )
        next_tick = state.movement_tick_id + 1
        return ControllerTickResult(
            movement=movement, look=LookV1() if movement != neutral else None,
            reason=reason, expected_movement_tick=next_tick, latest_movement_tick=next_tick,
            material_proof=verified.material_proof,
        )


def create_controller(context):
    action = context.route.actions[context.action_index]
    profiles = context.action_profiles.profiles_for(STEP_SPEC.kind_name)
    if not profiles:
        raise ContractViolation("Step segment requires a calibrated profile")
    profile = context.action_profiles.profile_by_id(action.edge.profile_id)
    if profile not in profiles:
        raise ContractViolation("Step segment uses another calibrated profile")
    controller = StepController(profile)
    controller.start(action.start_surface, action.end_surface, context.frame)
    return controller


def entry_limits(action, context, config, motion_profile):
    profile = context.action_profiles.profile_by_id(action.edge.profile_id)
    if profile is None or profile not in context.action_profiles.profiles_for(STEP_SPEC.kind_name):
        raise ContractViolation("Step segment requires a calibrated profile")
    return HandoffEntryLimits(profile.target_horizontal_radius_blocks,
                              profile.maximum_entry_speed_blocks_per_second, None)




def edge_profile(context):
    return context.action_profiles.profiles_for(STEP_SPEC.kind_name)


def build_edges(context, start, end):
    from mc2p.motion_nav.known_map_planner import (
        PlanningBlockerKind, PlanningFrontierKind,
    )
    from mc2p.motion_nav.step_transition import query_step
    from mc2p.motion_nav.geometry import QueryStatus
    found = []
    dx = end.node_id.column_x - start.node_id.column_x
    dz = end.node_id.column_z - start.node_id.column_z
    delta_y = end.position[1] - start.position[1]
    distance = abs(dx) + abs(dz)
    frontier_key = f"edge:{start.node_id!r}->{end.node_id!r}"
    for profile in edge_profile(context):
        if (abs(delta_y) > 1.0e-6 and distance <= 1
                and -profile.maximum_down_height_blocks - 1.0e-9
                <= delta_y
                <= profile.maximum_up_height_blocks + 1.0e-9):
            result = query_step(
                context.world, start.surface, end.surface, profile, allow_thin_snow=True,
            )
            context.remember_status(result.status)
            context.record_blockers(
                result.status, result.dependencies,
                kind=PlanningBlockerKind.ACTION_PRECONDITION,
                requirement_key=f"step:{profile.profile_id}",
                frontier_kind=PlanningFrontierKind.ACTION,
                frontier_key=frontier_key,
            )
            if result.status is QueryStatus.FEASIBLE:
                found.append(StepEdge(
                    start.node_id, end.node_id, profile.profile_id,
                    result.direction, profile.cost_seconds,
                    result.dependencies,
                    context.step_transition(profile, result.dependencies),
                ))
    return tuple(found)


def edge_to_segment(edge, context):
    start = context.previous.surface
    window = context.entry_window(context.previous, context.next_node, edge.transition)
    if edge.direction == "up" and start.thin_snow_foundations:
        minimum = min((window.minimum_feet_y, *(source.minimum_feet_y
            for source in start.thin_snow_foundations
            if abs(source.nominal_feet_y - start.position[1]) <= 1.e-9)))
        if minimum < window.minimum_feet_y:
            window = replace(window, minimum_feet_y=minimum)
    return StepSegment(
        edge, start, context.next_node.surface, edge.dependencies, edge.transition, window,
    )

def load_profile(config_root, environment, catalog):
    from mc2p.motion_nav.step_transition import load_step_profile
    return load_step_profile(config_root / 'step-b07-v1.json', environment=environment)


STEP_SPEC = ActionSpec(
    load_profile=load_profile,
    dependency_validation=DependencyValidation.STRICT_ACTION,
    owns_segmented_validation_plan=False,
    can_attach_completion_contract=no_handoff,
    allows_completion_execution=no_completion_execution,
    allows_goal_tail_continuation=no_handoff,
    previews_successor_landing=False,
    build_edges=build_edges, edge_profile=edge_profile,
    edge_generation_order=1,
    edge_source_modes=frozenset({MovementMode.WALK}),
    search_offsets=no_search_offsets,
    forms_ground_traversal_run=False,
    edge_to_segment=edge_to_segment, merges_consecutive_edges=False,
    promote_consecutive_edges=unchanged_consecutive_edges,
    validate_profile_geometry=no_profile_geometry_validation,
    maximum_start_ticks=0, minimum_prewarm_prefix_ticks=0,
    maximum_solve_candidates=0,
    requires_observed_takeoff=False,
    allows_horizontal_collision=False,
    allows_successor_prewarm=False,
    checks_precomputed_kind_and_budget=False,
    following_fixed_route=no_following_fixed_route,
    solve_damage_budget=unchanged_solve_damage_budget,
    solve_policy=unchanged_solve_policy,
    template_order=AirTemplateOrder.CONFIGURED,
    landing_height_matches=no_landing_height,
    unsupported_solve_relation_reason="air_transition_relation_is_unsupported",
    permits_rejected_candidate_replay=no_handoff,
    entry_limits=entry_limits,
    entry_poses=frozenset({("standing", None)}),
    requires_sprint_food=False,
    checks_entry_velocity_direction=False,
    allows_wall_contact_while_preparing=False,
    can_settle_on_ground_before_start=False,
    accepts_moving_handoff=no_handoff, route_entry_window=segment_route_entry_window,
    may_start_from_own_entry_window=False, ground_continuation=no_ground_continuation,
    may_continue_during_direct=no_handoff, allows_forward_route_entry=no_handoff,
    edge_requires_ground_traversal_proof=no_handoff,
    requires_height_traversal_proof=no_handoff, accepts_ground_continuation=no_handoff,
    execution_mode=ExecutionMode.PYTHON_PER_TICK,
               create_controller=create_controller, accepts_route_look_binding=rejects_route_look_binding,
               tracking_activity=False, kind_name="step", edge_type=StepEdge,
               segment_type=StepSegment, body_commitment=BodyCommitment.TRANSITION,
               requires_verified_motion=False, expected_damage_points=zero_damage,
               stop_hold=StopHold(False, None, None), solve_timing=None, sync_takeoff_templates=None,
               solve_kind=None, solve_geometry=None, completed=no_destination_completion,
               entry_observation=no_entry_observation, precondition=ready_precondition,
               tracks_damage=False, damage_committed=no_damage_commit,
               segment_end_position=surface_end_position,
               following_motion_base_position=surface_end_position,
               segment_path_length=surface_path_length,
               edge_route_profile_id=edge_profile_id,
               edge_identity_profile_id=edge_profile_id,
               progress_fingerprint=surface_progress_fingerprint,
               initial_connection_fixed_route_id=no_fixed_route_id,
               terminal_path_length_override=no_terminal_path_length_override)
