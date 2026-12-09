"""Explicit walk capability facts."""
from __future__ import annotations
from mc2p.motion_nav.actions.common import (
    no_search_offsets, unchanged_consecutive_edges, no_profile_geometry_validation,
    unchanged_solve_policy, unchanged_solve_damage_budget,
    no_following_fixed_route, no_landing_height,
)
from dataclasses import replace
import math
from mc2p.contracts.action_v1 import LookV1, MovementV1
from mc2p.contracts.common import ContractViolation
from mc2p.motion_nav.action_requirements import (
    ActionPreconditionReason as Reason, ActionPreconditionResult, ActionPreconditionStatus as Status,
)
from mc2p.motion_nav.fixed_route import (
    FixedRouteController as _FixedRouteController, FixedRouteConfig,
    FixedRoute, FixedRouteDecision, FixedRouteState, GroundHandoffDisposition,
    terminal_route_config,
)
from mc2p.motion_nav.ground_motion import GroundMotionProfile
from mc2p.motion_nav.landing_evidence import stale_landing_support
from mc2p.motion_nav.motion_candidate import verified_candidate_can_start
from mc2p.motion_nav.motion_solver import HEADING_TOLERANCE_RADIANS
from mc2p.motion_nav.movement_transition import MovementMode
from mc2p.motion_nav.physics_types import PhysicsState
from mc2p.motion_nav.runtime_adapter import NavigationFrame
from mc2p.motion_nav.route_validation import RouteProgressEvidence
from mc2p.motion_nav.safety import verified_ground_route_candidate
from mc2p.motion_nav.world_model import WorldQueryCache
from mc2p.motion_nav.geometry import QueryStatus, query_support
from mc2p.motion_nav.body_control import BodyControlPhase
from mc2p.motion_nav.actions.contracts import ExecutionMode, AirTemplateOrder, ActionRouteState, ControllerTickResult
from mc2p.motion_nav.actions.common import ControllerDefaults
from mc2p.motion_nav.action_route import WalkSegment
from mc2p.motion_nav.known_map_planner import SurfaceWalkEdge
from mc2p.motion_nav.actions.contracts import (
    ActionSpec, BodyCommitment, DependencyValidation, EntryObservation,
    EntryObservationContext, HandoffEntryLimits, StopHold,
)
from mc2p.motion_nav.actions.common import (
    zero_damage, no_damage_commit, no_destination_completion, no_profile, fingerprint,
)


def _upcoming_drop_landing(action, frame):
    plan = action.traversal_plan
    if plan is None or not plan.drop_landing or frame is None or not frame.body.is_on_ground:
        return None
    position = frame.body.position
    landings = (
        after for before, after in zip(plan.trajectory, plan.trajectory[1:])
        if not before.on_ground and after.on_ground
        and abs(before.position[1] + before.fall_distance_blocks - position[1]) <= .10
        and after.position[1] < position[1] - .10
    )
    return min(landings, key=lambda state: math.dist(position, state.position), default=None)


def entry_observation(action, frame):
    if isinstance(frame, EntryObservationContext):
        frame = frame.frame
    landing = _upcoming_drop_landing(action, frame)
    if landing is None:
        return None
    support = query_support(landing.body_box, frame.world)
    return EntryObservation(tuple(map(math.floor, landing.position)), support.dependencies,
                            None, True, False, False)


def precondition(route, action_index, frame, *, task_id, edge_probe=None, acquisition_grant=None,
                 require_landing_sight=False):
    action = route.action_route.actions[action_index]
    landing = _upcoming_drop_landing(action, frame)
    if landing is None:
        return ActionPreconditionResult(Status.READY, Reason.READY)
    support = query_support(landing.body_box, frame.world)
    if support.status is QueryStatus.NEEDS_INFORMATION:
        return ActionPreconditionResult(Status.NEEDS_INFORMATION, Reason.LANDING_SUPPORT_INFORMATION_REQUIRED,
                                        missing_cells=support.missing_cells)
    if support.status is QueryStatus.UNSUPPORTED:
        return ActionPreconditionResult(Status.REJECTED, Reason.LANDING_SUPPORT_UNSUPPORTED)
    if (support.status is not QueryStatus.FEASIBLE
            or support.support_fraction < FixedRouteConfig().minimum_support_fraction):
        return ActionPreconditionResult(Status.REJECTED, Reason.LANDING_SUPPORT_MISSING)
    if require_landing_sight:
        stale = stale_landing_support(frame, support.dependencies)
        if stale:
            return ActionPreconditionResult(Status.NEEDS_INFORMATION, Reason.LANDING_SUPPORT_INFORMATION_REQUIRED,
                                            missing_cells=stale)
    return ActionPreconditionResult(Status.READY, Reason.READY)


def segment_end_position(action):
    point = action.fixed_route.points[-1]
    return point.x, point.y, point.z


def segment_path_length(action):
    points = action.fixed_route.points
    return sum(math.dist((a.x,a.y,a.z), (b.x,b.y,b.z)) for a,b in zip(points, points[1:]))


def edge_identity_profile_id(edge):
    transition = edge.transition
    return transition.trajectory_profile_id if transition is not None else ""


def progress_fingerprint(action):
    points = action.fixed_route.points
    return fingerprint(((points[0].x, points[0].y, points[0].z),
                        (points[-1].x, points[-1].y, points[-1].z)))


def initial_connection_fixed_route_id(action): return action.fixed_route.route_id


def terminal_path_length_override(action, route_length, connection_length):
    return route_length - connection_length if action.traversal_plan is None else None


def accepts_moving_handoff(action):
    return (action.traversal_plan is None
            and (action.transition is None or action.transition.mode is MovementMode.WALK))


def can_attach_completion_contract(action):
    return action.traversal_plan is None


def allows_completion_execution(traversal_plan, mode_profile):
    return (traversal_plan is None
            and (mode_profile is None or mode_profile.mode is MovementMode.WALK))


def allows_goal_tail_continuation(mode):
    return mode is MovementMode.WALK


def entry_limits(action, context, config, motion_profile):
    mode = action.transition.mode if action.transition is not None else MovementMode.WALK
    if mode is MovementMode.SPRINT:
        return HandoffEntryLimits(None, None,
            motion_profile.maximum_speed_blocks_per_second
            + config.speed_model_tolerance_blocks_per_second)
    # The Walk tail owns deceleration from the preceding Sprint segment.
    # Ordinary Walk interfaces retain their existing stopped-entry behavior.
    previous = context.route.actions[context.action_index]
    if (mode is MovementMode.WALK and action.traversal_plan is None
            and previous.transition is not None
            and previous.transition.mode is MovementMode.SPRINT):
        return HandoffEntryLimits(None, None,
            motion_profile.maximum_speed_blocks_per_second
            + config.speed_model_tolerance_blocks_per_second)
    return None


def route_entry_window(action):
    if action.traversal_plan is not None:
        return action.traversal_plan.entry_window, None
    return None, (action.transition.entry if action.transition is not None else None)


def ground_continuation(action):
    return action.traversal_plan.continuation if action.traversal_plan is not None else None


def may_continue_during_direct(action, traversal_ready):
    return action.traversal_plan is None or traversal_ready


def _is_ordinary_ground_walk(mode, requires_traversal):
    return not requires_traversal and mode in (MovementMode.WALK, MovementMode.SPRINT)


def is_ordinary_walk_segment(action):
    return (type(action) is WalkSegment and _is_ordinary_ground_walk(
        MovementMode.WALK if action.transition is None else action.transition.mode,
        action.traversal_plan is not None,
    ))


def allows_forward_route_entry(edge):
    return _is_ordinary_ground_walk(edge.transition.mode, edge.requires_ground_traversal_proof)


def edge_requires_ground_traversal_proof(edge):
    return edge.requires_ground_traversal_proof


def requires_height_traversal_proof(action):
    points = action.fixed_route.points
    return action.traversal_plan is None and any(
        abs(b.y - a.y) > .6 + 1.e-9 for a, b in zip(points, points[1:])
    )


def accepts_ground_continuation(continuation):
    return continuation.mode is MovementMode.WALK


def _ordinary_walk_start_window(
    action: WalkSegment,
    decision: FixedRouteDecision,
    frame: NavigationFrame,
    *, physics_state: PhysicsState | None = None,
    profile: GroundMotionProfile | None = None,
    query_cache: WorldQueryCache | None = None,
    first_command: bool = False,
    minimum_support: float = .15,
) -> tuple[int, int] | None:
    """Reuse a safe ordinary candidate only after a proved stationary prefix.

    The candidate already covers its complete lease and released-input tail.
    An equivalent one-tick neutral entry makes that same spatial proof valid
    one tick later. The submitted lease remains unchanged.
    """
    movement_tick = frame.body.movement_tick_id
    if (
        not first_command
        or not WALK_SPEC.accepts_moving_handoff(action)
        or decision.state is not FixedRouteState.RUNNING
        or decision.movement == MovementV1()
        or decision.input_lease_ticks < 2
        or not frame.body.is_on_ground
        or frame.body.pose != "standing"
        or movement_tick is None
        or math.hypot(
            frame.body.velocity_blocks_per_second[0],
            frame.body.velocity_blocks_per_second[2],
        ) > 1.0e-6
        or physics_state is None
        or profile is None
        or query_cache is None
        or physics_state.status_effects
        or physics_state.jumping_cooldown_ticks
    ):
        return None
    prefix = verified_ground_route_candidate(
        frame, physics_state, MovementV1(), control_ticks=1, tail_ticks=0,
        minimum_support=minimum_support, profile=profile, query_cache=query_cache,
    )
    delayed = prefix.tracking_end
    if prefix.status is not QueryStatus.FEASIBLE or delayed is None:
        return None
    if (math.dist(delayed.position, physics_state.position) > 1.e-9
            or any(abs(a-b) > 1.e-9 for a,b in zip(
                delayed.velocity_blocks_per_tick,physics_state.velocity_blocks_per_tick))
            or replace(delayed,movement_tick_id=physics_state.movement_tick_id,
                       position=physics_state.position,
                       velocity_blocks_per_tick=physics_state.velocity_blocks_per_tick)
                != physics_state):
        return None
    return movement_tick + 1, movement_tick + 2


class FixedRouteController(_FixedRouteController, ControllerDefaults):
    """Adapt ground feedback without changing its control algorithm."""

    @property
    def goal_motion_fixed_route(self) -> FixedRoute | None:
        # Coverage belongs to the final business Walk whenever it carries motion,
        # even while a strict entry or continuation keeps tracking disabled.
        return self._route if self._goal_motion is not None else None

    def successor_requires_route_look(self, frame: NavigationFrame, next_action) -> bool:
        """Reserve the optional view throughout a nearby required-yaw entry."""
        return self._entry_look_window(frame, next_action) is not None

    def _entry_look_window(self, frame: NavigationFrame, next_action):
        window = getattr(next_action, "entry_window", None)
        if window is None or window.required_yaw_radians is None:
            return None
        custom_radius = self.config.successor_entry_lookahead_blocks
        radius = self.config.lookahead_max_blocks if custom_radius is None else custom_radius
        x, _, z = frame.body.position
        rx, _, rz = window.reference_point
        if math.hypot(x - rx, z - rz) > radius:
            return None
        if custom_radius is not None and self._geometry is not None:
            projection = self._geometry.project(
                x, z, self._progress, self._segment_index,
                self.config.maximum_cross_track_blocks,
                prefer_next_segment=self._no_progress_frames >= 3,
            )
            # The appended takeoff approach point lies past the original route end.
            route_end_progress = (self._geometry.cumulative[-2]
                                  if self._sync_takeoff_approach_active()
                                  else self._geometry.total_length)
            remaining = max(0.0, route_end_progress - projection.progress)
            if remaining > radius:
                return None
        return window

    def _upcoming_entry_look(
        self,
        frame: NavigationFrame,
        next_action,
        conditioned_yaw_radians: float | None,
    ) -> tuple[float, LookV1] | None:
        """Return the next entry's required turn while Walk owns the approach."""
        window = self._entry_look_window(frame, next_action)
        if window is None:
            return None
        required = window.required_yaw_radians
        observed_delta = math.atan2(
            math.sin(required - frame.body.yaw_radians),
            math.cos(required - frame.body.yaw_radians),
        )
        tolerance = min(window.maximum_yaw_error_radians or 0.0,
                        HEADING_TOLERANCE_RADIANS)
        if conditioned_yaw_radians is not None:
            # The Runtime caller has already selected this frame's external
            # combat/safety view.  Let ordinary Walk use that final yaw.  If
            # it does not satisfy the next entry, the strict successor stays
            # closed and the existing ground progress bound ends the wait.
            return None
        if abs(observed_delta) <= tolerance + 1.0e-9:
            return None
        return required, LookV1(math.degrees(observed_delta), 0.0)

    def _route_heading_look(self, frame: NavigationFrame, next_action):
        """Look along ordinary travel while preserving entry and external views."""
        if (self.state is not FixedRouteState.RUNNING or self._cancel_requested
                or self._traversal_plan is not None or not frame.body.is_on_ground
                or (self.mode_profile is not None
                    and self.mode_profile.mode not in {MovementMode.WALK, MovementMode.SPRINT})):
            return None
        if self._entry_look_window(frame, next_action) is not None:
            return None
        goal = self._geometry.goal
        body_x, _, body_z = frame.body.position
        if math.hypot(goal.x-body_x, goal.z-body_z) <= 1.0:
            return None
        target_x, target_z = self._tracking_target(frame)
        desired = math.atan2(-(target_x-body_x), target_z-body_z)
        delta = math.atan2(math.sin(desired-frame.body.yaw_radians),
                           math.cos(desired-frame.body.yaw_radians))
        if abs(delta) <= 1.e-9:
            return None
        return desired, LookV1(math.degrees(delta), 0.)

    def decide_tick(self, context):
        action, frame = context.action, context.frame
        state_anchor, input_ledger = context.state_anchor, context.input_ledger
        movement_yaw_radians = context.movement_yaw_radians
        entry_look = self._upcoming_entry_look(frame, context.next_action, movement_yaw_radians)
        if entry_look is None and movement_yaw_radians is None:
            entry_look = self._route_heading_look(frame, context.next_action)
        if entry_look is not None:
            movement_yaw_radians = entry_look[0]
        movement_frame = frame
        if movement_yaw_radians is not None:
            movement_frame = replace(frame, body=replace(frame.body,
                yaw_radians=float(movement_yaw_radians)))
        successor = context.verified_successor
        if (self._sync_takeoff_target is not None and successor is not None
                and not context.cancel_requested and context.input_confirmed
                and state_anchor is not None and input_ledger is not None
                and verified_candidate_can_start(successor, state_anchor)):
            return ControllerTickResult(advance=True, advance_yaw_radians=context.movement_yaw_radians,
                route_progress_evidence=RouteProgressEvidence(context.action_index,
                    action.fixed_route.route_id, self._progress, frame.body.sequence_id))
        first_command = self._last_sequence is None
        ground_state = (None if state_anchor is None else replace(
            state_anchor.physics_state,
            yaw_radians=movement_frame.body.yaw_radians,
            pitch_radians=movement_frame.body.pitch_radians,
        ))
        ground_cache = (WorldQueryCache.for_proposal(frame.world, frame.body.sequence_id)
                        or WorldQueryCache(frame.world))
        decision = self.decide(movement_frame, input_confirmed=context.input_confirmed,
                              heading_bound_input=entry_look is not None,
                              physics_state=ground_state, query_cache=ground_cache,
                              remaining_damage_points=context.remaining_damage_points,
                              preferred_supports=context.preferred_supports,
                              recovery_physics_state=(None if state_anchor is None
                                                      else state_anchor.physics_state))
        if not isinstance(decision, FixedRouteDecision):
            raise ContractViolation("ordinary Walk requires a typed fixed-route decision")
        if extends_ordinary_input_lease(action):
            decision = self._extend_ordinary_input_lease(
                movement_frame, decision, ground_state, ground_cache,
            )
        progress_evidence = RouteProgressEvidence(context.action_index,
            action.fixed_route.route_id, decision.progress_blocks, frame.body.sequence_id)
        successor = (None if context.cancel_requested or not context.input_confirmed
                     or state_anchor is None or input_ledger is None
                     else context.verified_successor)
        verified_successor_ready = (successor is not None
                                   and verified_candidate_can_start(successor, state_anchor))
        boundary_ready = context.pending_action_boundary_index == context.action_index + 1
        if ((verified_successor_ready or boundary_ready)
                and decision.state in {FixedRouteState.RUNNING, FixedRouteState.BRAKING,
                                       FixedRouteState.SUCCEEDED}
                and decision.handoff_disposition is not GroundHandoffDisposition.REJECTED):
            return ControllerTickResult(advance=True, advance_yaw_radians=context.movement_yaw_radians,
                                        route_progress_evidence=progress_evidence)
        if decision.state is FixedRouteState.SUCCEEDED:
            if context.cancel_requested:
                return ControllerTickResult(state=ActionRouteState.CANCELLED,
                                            reason="cancelled_on_ground")
            return ControllerTickResult(advance=True, advance_yaw_radians=context.movement_yaw_radians,
                                        route_progress_evidence=progress_evidence)
        mapping = {
            FixedRouteState.BLOCKED: ActionRouteState.BLOCKED,
            FixedRouteState.NEEDS_INFORMATION: ActionRouteState.NEEDS_INFORMATION,
            FixedRouteState.UNSUPPORTED: ActionRouteState.UNSUPPORTED,
            FixedRouteState.INPUT_LOST: ActionRouteState.INPUT_LOST,
            FixedRouteState.FAILED: ActionRouteState.FAILED,
            FixedRouteState.CANCELLED: ActionRouteState.CANCELLED,
            FixedRouteState.NEEDS_REPLAN: ActionRouteState.NEEDS_REPLAN,
        }
        material_proof = decision.material_proof
        if material_proof is None:
            ordinary_start_window = _ordinary_walk_start_window(
                action, decision, movement_frame, physics_state=ground_state,
                profile=context.ground_profile, query_cache=ground_cache,
                first_command=first_command,
                minimum_support=self.config.minimum_support_fraction,
            )
        else:
            if (entry_look is not None or movement_yaw_radians is None
                    or movement_yaw_radians == frame.body.yaw_radians):
                material_proof = self._widen_ground_material_window(decision, state_anchor, input_ledger)
            first_tick = material_proof.start_movement_tick + 1
            ordinary_start_window = (first_tick, material_proof.latest_first_tick)
        look = entry_look[1] if entry_look is not None else None
        if decision.movement_yaw_radians is not None:
            delta = math.atan2(
                math.sin(decision.movement_yaw_radians - frame.body.yaw_radians),
                math.cos(decision.movement_yaw_radians - frame.body.yaw_radians),
            )
            look = LookV1(math.degrees(delta), 0.0)
        return ControllerTickResult(state=mapping.get(decision.state),
            movement=decision.movement,
            input_lease_ticks=decision.input_lease_ticks,
            reason=decision.reason, missing_cells=decision.missing_cells,
            look=look,
            body_phase=(BodyControlPhase.ENTRY_RECOVERY
                        if decision.movement_yaw_radians is not None else None),
            expected_movement_tick=None if ordinary_start_window is None else ordinary_start_window[0],
            latest_movement_tick=None if ordinary_start_window is None else ordinary_start_window[1],
            ground_handoff_disposition=decision.handoff_disposition,
            route_progress_evidence=progress_evidence,
            material_proof=material_proof,
            goal_motion_error_blocks=decision.goal_motion_error_blocks,
            goal_motion_neutral=decision.goal_motion_neutral,
            goal_motion_endpoint_wait=decision.goal_motion_endpoint_wait,
            goal_motion_endpoint_wait_reason=decision.goal_motion_endpoint_wait_reason,
            goal_motion_candidate_scores=decision.goal_motion_candidate_scores,
            goal_motion_candidates_validated=decision.goal_motion_candidates_validated,
            goal_motion_expired=decision.goal_motion_expired,
            goal_motion_desired_mode=decision.goal_motion_desired_mode,
            goal_motion_actual_sprinting=decision.goal_motion_actual_sprinting,
            goal_motion_sprint_available=decision.goal_motion_sprint_available,
            goal_motion_sprint_change_reason=decision.goal_motion_sprint_change_reason,
            goal_motion_sprint_changed=decision.goal_motion_sprint_changed,
            goal_motion_sprint_endpoint_veto=decision.goal_motion_sprint_endpoint_veto,
            goal_motion_formal_rollouts=decision.goal_motion_formal_rollouts,
            goal_motion_frame_kind=decision.goal_motion_frame_kind,
        )


def accepts_route_look_binding(action):
    return action.transition is None or action.transition.mode is MovementMode.WALK


def extends_ordinary_input_lease(action):
    if type(action) is not WalkSegment:
        return False
    if accepts_route_look_binding(action):
        return True
    return (action.transition.mode is MovementMode.SPRINT
            and action.traversal_plan is None
            and all(abs(a.y - b.y) <= .6 + 1.e-9
                    for a, b in zip(action.fixed_route.points, action.fixed_route.points[1:])))


def create_controller(context):
    from mc2p.motion_nav.actions.registry import action_spec
    action = context.route.actions[context.action_index]
    frame = context.frame
    mode = (action.transition.mode if action.transition is not None
            else MovementMode.WALK)
    mode_profile = None
    motion_profile = context.ground_profile
    if action.transition is not None and context.ground_modes is not None:
        mode_profile = context.ground_modes.require(mode)
        motion_profile = mode_profile.motion
        if action.transition.trajectory_profile_id != motion_profile.profile_id:
            raise ContractViolation("ground segment uses another calibrated profile")
    elif mode is not MovementMode.WALK or (
            action.transition is not None
            and action.transition.trajectory_profile_id != context.ground_profile.profile_id):
        if context.ground_modes is None:
            raise ContractViolation("walk segment requires configured B08 ground modes")
        mode_profile = context.ground_modes.require(mode)
        motion_profile = mode_profile.motion
        if (action.transition is not None
                and action.transition.trajectory_profile_id != motion_profile.profile_id):
            raise ContractViolation("ground segment uses another calibrated profile")
    config = FixedRouteConfig()
    next_index = context.action_index + 1
    next_action = (context.route.actions[next_index]
                   if next_index < len(context.route.actions) else None)
    goal_motion = context.goal_motion if next_action is None else None
    tracking_entry_mode = None
    tracking_sprint_profile = None
    if goal_motion is not None and context.ground_modes is not None:
        tracking_sprint_profile = replace(context.ground_modes.require(MovementMode.SPRINT),
            minimum_food_points=10)
        if mode is MovementMode.SPRINT:
            tracking_entry_mode = mode_profile
        mode = MovementMode.WALK
        mode_profile = context.ground_modes.require(MovementMode.WALK)
        motion_profile = mode_profile.motion
    next_spec = action_spec(next_action) if next_action is not None else None
    if next_spec is not None and next_spec.entry_lookahead_blocks is not None:
        config = replace(config, successor_entry_lookahead_blocks=next_spec.entry_lookahead_blocks)
    next_limits = (next_spec.entry_limits(next_action, context, config, motion_profile)
                   if next_spec is not None else None)
    successor_route = None
    if (next_limits is not None
            and next_limits.moving_speed_blocks_per_second is not None
            and mode in {MovementMode.WALK, MovementMode.SPRINT}):
        # Keep moving across a mode boundary. The successor controller
        # confirms its own mode and owns the reserved Walk deceleration tail.
        config = replace(
            config,
            handoff_speed_blocks_per_second=next_limits.moving_speed_blocks_per_second,
        )
        successor_route = next_spec.following_fixed_route(next_action)
    elif (next_index < len(context.route.actions)
            and action_spec(context.route.actions[context.action_index + 1]).body_commitment
            is BodyCommitment.TRANSITION):
        next_action = context.route.actions[context.action_index + 1]
        entry_tolerance = next_limits.endpoint_tolerance_blocks
        entry_speed = next_limits.stopped_speed_blocks_per_second
        common = dict(
            endpoint_tolerance_blocks=min(
                config.endpoint_tolerance_blocks,
                entry_tolerance,
            ),
            handoff_entry_window=next_action.entry_window,
        )
        verified_kind = action_spec(next_action).solve_kind
        if (next_index in context.required_verified_motion
                and verified_kind is not None):
            # The R4 solver validates the continuous entry state.  The
            # approach controller therefore preserves eligible motion
            # and leaves only one tick of input ownership at the edge.
            policy = context.air_transition_policies[verified_kind]
            effective_window = (
                replace(
                    next_action.entry_window,
                    minimum_speed_blocks_per_second=0.0,
                    maximum_speed_blocks_per_second=(
                        policy.maximum_entry_speed_blocks_per_second
                    ),
                    maximum_velocity_direction_error_radians=math.radians(
                        policy.maximum_velocity_heading_error_degrees
                    ),
                    maximum_yaw_error_radians=(
                        math.radians(
                            policy.maximum_velocity_heading_error_degrees
                        )
                        if next_action.entry_window.required_yaw_radians
                           is not None else None
                    ),
                )
                if next_action.entry_window is not None else None
            )
            config = replace(
                config, **{
                    **common,
                    "handoff_entry_window": effective_window,
                },
                handoff_speed_blocks_per_second=(
                    policy.maximum_entry_speed_blocks_per_second
                ),
                input_lease_ticks=1,
            )
        else:
            config = replace(
                config, **common,
                stopped_speed_blocks_per_second=min(
                    config.stopped_speed_blocks_per_second,
                    entry_speed,
                ),
            )
    if (context.action_index + 1 == len(context.route.actions)
            and context.route.goal_state is not None):
        config = terminal_route_config(config, motion_profile,
            context.route.goal_state, action.fixed_route.points[-1],
            action.fixed_route.execution_contract)
    fallback = None
    entry_mode_profile = tracking_entry_mode
    if mode is MovementMode.SPRINT and context.ground_modes is not None:
        from mc2p.motion_nav.ground_modes import item_use_allows_sprint

        food_threshold = dict(action.transition.minimum_entry_resources.values).get("food_points")
        if food_threshold is not None:
            mode_profile = replace(mode_profile, minimum_food_points=int(food_threshold))
        if food_threshold is not None or not item_use_allows_sprint(frame.body):
            fallback = context.ground_modes.require(MovementMode.WALK)
    if (mode is MovementMode.WALK and context.action_index > 0
            and context.ground_modes is not None):
        previous_transition = context.route.actions[context.action_index - 1].transition
        if previous_transition is not None and previous_transition.mode is MovementMode.SPRINT:
            entry_mode_profile = context.ground_modes.require(MovementMode.SPRINT)
    if (mode is MovementMode.WALK and context.action_index == 0
            and action.fixed_route.sprint_entry_inertia and context.ground_modes is not None):
        entry_mode_profile = context.ground_modes.require(MovementMode.SPRINT)
    tracking_route = action.fixed_route
    previous = context.verified_motion.get(context.action_index - 1)
    previous_continuation = (previous.proof.continuation if previous is not None else None)
    if previous_continuation is None and context.action_index > 0:
        previous_action = context.route.actions[context.action_index - 1]
        previous_continuation = action_spec(previous_action).ground_continuation(previous_action)
    from mc2p.motion_nav.segment_entry import TURN_SUCCESSOR_ENTRY
    if (previous_continuation is not None
            and previous_continuation.following_route_id == tracking_route.route_id
            and previous_continuation.entry_window.profile_id != TURN_SUCCESSOR_ENTRY
            and WALK_SPEC.may_continue_during_direct(action, False)):
        # The completed proof established this actual entry on the
        # first straight leg. Do not route back through its old centre
        # or let projection clip progress to the discarded point.
        from mc2p.motion_nav.fixed_route import RoutePoint
        progress = previous_continuation.progress(frame.body.position)
        remaining = tracking_route.points[1:]
        window = previous_continuation.entry_window
        dx, dz = window.horizontal_approach_direction
        for point_index, point in enumerate(remaining):
            lateral = (-(point.x - window.reference_point[0]) * dz
                       + (point.z - window.reference_point[2]) * dx)
            if (abs(lateral) > 1.0e-7 or abs(point.y - window.reference_point[1]) > 1.0e-7
                    or previous_continuation.progress((point.x, point.y, point.z)) > progress + 1.0e-7):
                remaining = remaining[point_index:]
                break
        points = (RoutePoint(*frame.body.position), *remaining)
        strict_distance = tracking_route.strict_entry_distance_blocks
        if strict_distance is not None:
            def length(route_points):
                return sum(math.dist((a.x, a.y, a.z), (b.x, b.y, b.z))
                           for a, b in zip(route_points, route_points[1:]))
            strict_distance = max(0., strict_distance
                - length(tracking_route.points) + length(points))
        tracking_route = replace(tracking_route, points=points,
            strict_entry_distance_blocks=strict_distance)
    if fallback is not None:
        from mc2p.motion_nav.flat_sprint import (
            SPRINT_ACROSS_TURNS, sprint_is_profitable,
        )
        from mc2p.motion_nav.ground_modes import evaluate_ground_mode, ModeReadiness
        first, last = tracking_route.points[0], tracking_route.points[-1]
        length = math.hypot(last.x - first.x, last.z - first.z)
        if SPRINT_ACROSS_TURNS:
            length = sum(math.hypot(b.x-a.x,b.z-a.z)
                         for a,b in zip(tracking_route.points,tracking_route.points[1:]))
        remaining_length = 0.
        walk_tail_blocks = None
        if length > 1.e-9:
            if SPRINT_ACROSS_TURNS:
                second = tracking_route.points[1]
                entry_length = math.hypot(second.x-first.x,second.z-first.z)
                entry_dx, entry_dz = (second.x-first.x)/entry_length, (second.z-first.z)/entry_length
                passed = max(0.,(frame.body.position[0]-first.x)*entry_dx
                             +(frame.body.position[2]-first.z)*entry_dz)
                penultimate = tracking_route.points[-2]
                exit_length = math.hypot(last.x-penultimate.x,last.z-penultimate.z)
                dx, dz = (last.x-penultimate.x)/exit_length, (last.z-penultimate.z)/exit_length
            else:
                dx, dz = (last.x - first.x) / length, (last.z - first.z) / length
                passed = max(0., (frame.body.position[0] - first.x) * dx
                             + (frame.body.position[2] - first.z) * dz)
            remaining_length = max(0., length - passed)
            following = (next_spec.following_fixed_route(next_action)
                         if next_spec is not None else None)
            if following is not None:
                following_is_walk = (next_action.transition is None
                    or next_action.transition.mode is MovementMode.WALK)
                # Savings include the already-reserved Walk tail, stopping
                # at the next corner or outside ordinary ground.
                for a, b in zip(following.points, following.points[1:]):
                    along = (b.x - a.x) * dx + (b.z - a.z) * dz
                    across = -(b.x - a.x) * dz + (b.z - a.z) * dx
                    if abs(a.y - b.y) > .6 + 1.e-9 or abs(across) > 1.e-9 or along <= 0:
                        break
                    remaining_length += along
                    if following_is_walk:
                        walk_tail_blocks = (walk_tail_blocks or 0.) + along
        vx, _, vz = frame.body.velocity_blocks_per_second
        if (evaluate_ground_mode(mode_profile, frame.body) in {
                ModeReadiness.RESOURCE_UNAVAILABLE, ModeReadiness.INVALID_ENTRY,
            } or not sprint_is_profitable(remaining_length, math.hypot(vx, vz),
                walk_tail_blocks=walk_tail_blocks)):
            entry_mode_profile = mode_profile
            mode_profile = fallback
            motion_profile = fallback.motion
            fallback = None
    handoff_route = None
    if (mode_profile is not None and mode_profile.mode is MovementMode.SPRINT
            and next_limits is not None and next_limits.moving_speed_blocks_per_second is not None
            and next_spec is not None):
        handoff_route = next_spec.following_fixed_route(next_action)
    controller = FixedRouteController(
        motion_profile, config, mode_profile=mode_profile,
        fallback_mode_profile=fallback, entry_mode_profile=entry_mode_profile,
        handoff_route=handoff_route,
        successor_route=successor_route,
        goal_motion=goal_motion,
        goal_motion_sprint_state=context.goal_motion_sprint_state,
        tracking_sprint_profile=tracking_sprint_profile,
    )
    controller.start(
        tracking_route, frame,
        traversal_plan=action.traversal_plan,
        continuation=(None if action.traversal_plan is None
                      else action.traversal_plan.continuation),
    )
    return controller



def following_fixed_route(action): return action.fixed_route


def permits_rejected_candidate_replay(mode_profile):
    return mode_profile is None or mode_profile.mode is MovementMode.WALK



def edge_profile(context):
    return (context.ground_profile,)


def build_edges(context, start, end):
    from mc2p.motion_nav.known_map_planner import (
        PlanningBlockerKind, PlanningFrontierKind,
    )
    found = []
    dx = end.node_id.column_x - start.node_id.column_x
    dz = end.node_id.column_z - start.node_id.column_z
    delta_y = end.position[1] - start.position[1]
    distance = abs(dx) + abs(dz)
    frontier_key = f"edge:{start.node_id!r}->{end.node_id!r}"
    if abs(delta_y) <= .6 + 1.0e-9 and distance == 1:
        if abs(delta_y) > 1.e-6:
            if (context.ground_mode_profile is not None
                    and context.ground_mode_profile.mode not in {MovementMode.WALK, MovementMode.SPRINT}):
                return ()
            status, dependencies = context.surface_walk_query(
                context.world, start.surface, end.surface,
                body_height_blocks=context.body_height, ground_profile=context.ground_profile,
            )
        else:
            status, dependencies = context.surface_walk_query(
                context.world, start.surface, end.surface,
                body_height_blocks=context.body_height,
            )
        context.remember_status(status)
        context.record_blockers(
            status, dependencies,
            kind=PlanningBlockerKind.SWEEP,
            requirement_key=f"ground-sweep:{context.body_height:.6f}",
            frontier_kind=PlanningFrontierKind.SEARCH_EDGE,
            frontier_key=frontier_key,
        )
        if status is QueryStatus.FEASIBLE:
            cost = distance / (
                context.ground_profile.maximum_speed_blocks_per_second
            )
            found.append(SurfaceWalkEdge(
                start.node_id, end.node_id, cost, dependencies,
                context.walk_transition(
                    context.ground_profile, cost, dependencies,
                    mode_profile=context.ground_mode_profile,
                ),
                requires_ground_traversal_proof=False,
                body_height_blocks=context.body_height,
            ))
    return tuple(found)


def edge_to_segment(edge, context):
    return WalkSegment(
            context.fixed_route, context.node_ids, context.dependencies,
            context.transition, context.traversal_plan,
        )

def load_profile(config_root, environment, catalog):
    return None


def preserves_changed_dependencies(action, world, positions):
    plan = action.traversal_plan
    return plan is not None and all(
        plan.preserves_snow_foundation(world, position) for position in positions
    )


WALK_SPEC = ActionSpec(
    load_profile=load_profile,
    dependency_validation=DependencyValidation.CORRIDOR_SEGMENTS,
    preserves_changed_dependencies=preserves_changed_dependencies,
    owns_segmented_validation_plan=True,
    can_attach_completion_contract=can_attach_completion_contract,
    allows_completion_execution=allows_completion_execution,
    allows_goal_tail_continuation=allows_goal_tail_continuation,
    previews_successor_landing=True,
    build_edges=build_edges, edge_profile=edge_profile,
    edge_generation_order=0,
    edge_source_modes=frozenset({MovementMode.WALK, MovementMode.SPRINT, MovementMode.CROUCH, MovementMode.CRAWL}),
    search_offsets=no_search_offsets,
    forms_ground_traversal_run=True,
    edge_to_segment=edge_to_segment, merges_consecutive_edges=True,
    promote_consecutive_edges=unchanged_consecutive_edges,
    validate_profile_geometry=no_profile_geometry_validation,
    maximum_start_ticks=0, minimum_prewarm_prefix_ticks=0,
    maximum_solve_candidates=0,
    requires_observed_takeoff=False,
    allows_horizontal_collision=False,
    allows_successor_prewarm=True,
    checks_precomputed_kind_and_budget=False,
    following_fixed_route=following_fixed_route,
    solve_damage_budget=unchanged_solve_damage_budget,
    solve_policy=unchanged_solve_policy,
    template_order=AirTemplateOrder.CONFIGURED,
    landing_height_matches=no_landing_height,
    unsupported_solve_relation_reason="air_transition_relation_is_unsupported",
    permits_rejected_candidate_replay=permits_rejected_candidate_replay,
               entry_limits=entry_limits, entry_poses=frozenset({("standing", None)}),
               requires_sprint_food=False, checks_entry_velocity_direction=False,
               allows_wall_contact_while_preparing=False, can_settle_on_ground_before_start=False,
               accepts_moving_handoff=accepts_moving_handoff, route_entry_window=route_entry_window,
               may_start_from_own_entry_window=False, ground_continuation=ground_continuation,
               may_continue_during_direct=may_continue_during_direct,
               allows_forward_route_entry=allows_forward_route_entry,
               edge_requires_ground_traversal_proof=edge_requires_ground_traversal_proof,
               requires_height_traversal_proof=requires_height_traversal_proof,
               accepts_ground_continuation=accepts_ground_continuation,
               execution_mode=ExecutionMode.PYTHON_PER_TICK,
               create_controller=create_controller, accepts_route_look_binding=accepts_route_look_binding,
               tracking_activity=True, kind_name="walk", edge_type=SurfaceWalkEdge,
               segment_type=WalkSegment, body_commitment=BodyCommitment.GROUND,
               requires_verified_motion=False, expected_damage_points=zero_damage,
               stop_hold=StopHold(False, None, None), solve_timing=None, sync_takeoff_templates=None,
               solve_kind=None, solve_geometry=None, completed=no_destination_completion,
               entry_observation=entry_observation, precondition=precondition,
               tracks_damage=False, damage_committed=no_damage_commit,
               segment_end_position=segment_end_position,
               following_motion_base_position=segment_end_position,
               segment_path_length=segment_path_length,
               edge_route_profile_id=no_profile,
               edge_identity_profile_id=edge_identity_profile_id,
               progress_fingerprint=progress_fingerprint,
               initial_connection_fixed_route_id=initial_connection_fixed_route_id,
               terminal_path_length_override=terminal_path_length_override)
