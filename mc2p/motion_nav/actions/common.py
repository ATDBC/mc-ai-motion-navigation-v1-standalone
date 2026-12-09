"""Shared stateless helpers for the five explicit capability declarations."""
from __future__ import annotations

import hashlib
import math
from dataclasses import replace
from mc2p.contracts.common import ContractViolation
from mc2p.motion_nav.action_requirements import ActionPreconditionResult, ActionPreconditionStatus, ActionPreconditionReason
from mc2p.motion_nav.motion_solver import LandingRegion
from mc2p.motion_nav.actions.contracts import HandoffEntryLimits, SolveGeometry
from mc2p.motion_nav.actions.contracts import ActionRouteState, ControllerTickResult
from mc2p.contracts.action_v1 import LookV1, MovementV1
from mc2p.motion_nav.body_control import StopCause
from mc2p.motion_nav.motion_candidate import (
    VerifiedMotionExecutor as _VerifiedMotionExecutor, VerifiedMotionExecutorState,
)
from mc2p.motion_nav.online_motion import StateAnchor, InputApplicationLedger
from mc2p.motion_nav.recovery import recovery_tick_input
from mc2p.motion_nav.body_control import BodyControlPhase


def rejects_route_look_binding(action): return False


class ControllerDefaults:
    """Explicit answers for operations absent from feedback controllers."""

    def predicted_exit_state(self): return None
    def entry_state(self): return None
    def predicted_exit_hold_input(self): return None
    def has_started(self): return False
    def can_start_from(self, anchor): return None
    def discard_unstarted_proof(self): return False
    def can_reprepare_grounded(self, frame, required): return False
    def retain_landing_after_input_loss(self, anchor): return False
    def requires_safe_handoff(self, transition): return transition
    def request_cancel(self): self.cancel()
    def set_handoff_target(self, target): pass

    def register_submission(self, command_index, *, control_sequence,
                            requested_movement_tick,
                            requested_latest_movement_tick=None):
        raise ContractViolation("current route action is not verified motion")

    def stop_protection(self, frame, anchor, cause):
        raise ContractViolation("same-frame stop protection requires the current air action")


def landed_on_action_destination(action, frame, continuation=None):
    """Accept the existing support/continuation contract after proof input loss."""
    if not frame.body.is_on_ground:
        return False
    if continuation is not None:
        from mc2p.motion_nav.segment_entry import body_fits_segment_entry
        from mc2p.motion_nav.geometry import QueryStatus, query_support, sweep
        window = continuation.recovery_entry_window or continuation.entry_window
        if not body_fits_segment_entry(window, frame.body, continuation.mode):
            return False
        support = query_support(frame.body.body_box, frame.world)
        clearance = sweep(frame.body.body_box, (0., 0., 0.), frame.world)
        return (support.status is QueryStatus.FEASIBLE
                and clearance.status is QueryStatus.FEASIBLE
                and support.support_fraction + 1.0e-9
                    >= continuation.minimum_recovery_support_fraction)
    from mc2p.motion_nav.actions.registry import action_spec
    return action_spec(action).completed(action, frame)


class VerifiedMotionExecutor(_VerifiedMotionExecutor, ControllerDefaults):
    """Translate the unchanged proof executor into the route controller contract."""

    def discard_unstarted_proof(self):
        if self.has_started():
            raise ContractViolation("started verified motion cannot return to entry solving")
        return True

    def can_reprepare_grounded(self, frame, required):
        return (self.state is VerifiedMotionExecutorState.INPUT_LOST
                and frame.body.is_on_ground and required)

    def requires_safe_handoff(self, transition):
        return self.state in {
            VerifiedMotionExecutorState.RUNNING, VerifiedMotionExecutorState.RECOVERING,
        }

    def request_cancel(self):
        # Cancellation consumes the next valid anchor in decide_tick.
        pass

    def _cancel_for_stop(self, frame, anchor, ledger, cause, current_action_affected):
        preserve = cause is not StopCause.DEPENDENCY_CHANGED or (
            not current_action_affected
            and type(ledger) is InputApplicationLedger
            and self.verified_air_landing_matches(anchor, ledger, frame.changed_cells)
        )
        self.cancel(anchor, preserve_verified_remainder=preserve)

    def stop_protection(self, frame, anchor, cause, *, input_ledger=None,
                        current_action_affected=True):
        if (type(anchor) is not StateAnchor or anchor.session != frame.session
                or anchor.observation_sequence_id != frame.body.sequence_id):
            recovery = self.recover_without_anchor()
            return ControllerTickResult(
                state=ActionRouteState.CANCELLING,
                movement=recovery.movement or MovementV1(), reason=recovery.reason,
                submit_input=recovery.movement is not None,
            )
        was_running = self.state is VerifiedMotionExecutorState.RUNNING
        was_preserving = self._recovery_uses_verified_remainder
        self._cancel_for_stop(frame, anchor, input_ledger, cause, current_action_affected)
        if not was_running and not was_preserving:
            return ControllerTickResult(retain_previous=True)
        if not anchor.physics_state.on_ground:
            if not self._recovery_uses_verified_remainder:
                return ControllerTickResult(state=ActionRouteState.CANCELLING,
                                            reason="retain_landing_responsibility")
            return ControllerTickResult(state=ActionRouteState.CANCELLING,
                                        retain_previous=True,
                                        reason="complete_verified_landing_after_cancel")
        speed = math.hypot(anchor.physics_state.velocity_blocks_per_tick[0],
                           anchor.physics_state.velocity_blocks_per_tick[2])
        return ControllerTickResult(state=ActionRouteState.CANCELLING,
            reason="awaiting_cancel_observation" if speed <= .01
            else "retain_landing_responsibility")

    def decide_tick(self, context, *, current_action_affected=True):
        frame, state_anchor, input_ledger = context.frame, context.state_anchor, context.input_ledger
        if (type(state_anchor) is not StateAnchor
                or type(input_ledger) is not InputApplicationLedger
                or (context.cancel_requested and (
                    state_anchor.session != frame.session
                    or state_anchor.observation_sequence_id != frame.body.sequence_id))):
            verified = self.recover_without_anchor()
        else:
            if context.cancel_requested:
                self._cancel_for_stop(frame, state_anchor,
                                      input_ledger if context.input_confirmed else None,
                                      context.stop_cause, current_action_affected)
            verified = self.decide(state_anchor, input_ledger, changed_cells=frame.changed_cells)
        if (not context.cancel_requested
                and verified.state is VerifiedMotionExecutorState.INPUT_LOST
                and type(state_anchor) is StateAnchor
                and (self.confirm_observed_exit_after_input_loss(state_anchor)
                     or (context.verified_candidate is not None
                         and landed_on_action_destination(context.action, frame,
                             context.verified_candidate.proof.continuation)))):
            return ControllerTickResult(advance=True, completed_after_input_loss=True,
                                        advance_yaw_radians=context.movement_yaw_radians)
        terminal = {
            VerifiedMotionExecutorState.CANCELLED: ActionRouteState.CANCELLED,
            VerifiedMotionExecutorState.FAILED: ActionRouteState.FAILED,
            VerifiedMotionExecutorState.INPUT_LOST: ActionRouteState.INPUT_LOST,
        }
        if verified.state is VerifiedMotionExecutorState.COMPLETE:
            return ControllerTickResult(advance=True, advance_yaw_radians=context.movement_yaw_radians)
        state = terminal.get(verified.state,
            ActionRouteState.CANCELLING if verified.state is VerifiedMotionExecutorState.RECOVERING
            else ActionRouteState.RUNNING)
        recovery_phase = None
        verified_landing = (context.stop_cause is StopCause.DEPENDENCY_CHANGED
                            and self._recovery_uses_verified_remainder)
        if verified_landing and verified.movement is not None:
            verified = replace(verified, reason="complete_verified_landing_after_cancel")
        # Recovery is queried from the actual anchor every tick. The normal
        # proof suffix and a preserved cancellation remainder keep their inputs.
        if (verified.movement is not None
                and not verified.submittable_as_verified_command
                and not verified_landing
                and verified.state in {
                    VerifiedMotionExecutorState.RECOVERING,
                    VerifiedMotionExecutorState.INPUT_LOST,
                }
                and type(state_anchor) is StateAnchor
                and state_anchor.session == frame.session
                and state_anchor.observation_sequence_id == frame.body.sequence_id
                and frame.body.health_points is not None):
            movement, yaw, _ = recovery_tick_input(
                state_anchor.physics_state, frame.world,
                remaining_damage_points=context.remaining_damage_points,
                current_health_points=frame.body.health_points,
                preferred_supports=context.preferred_supports,
            )
            verified = replace(verified, movement=movement, movement_yaw_radians=yaw,
                               input_lease_ticks=1)
            recovery_phase = BodyControlPhase.ENTRY_RECOVERY
        look = None
        if verified.movement_yaw_radians is not None:
            delta = math.atan2(
                math.sin(verified.movement_yaw_radians - frame.body.yaw_radians),
                math.cos(verified.movement_yaw_radians - frame.body.yaw_radians),
            )
            look = LookV1(math.degrees(delta), 0.0)
        return ControllerTickResult(
            state=state, movement=verified.movement or MovementV1(),
            input_lease_ticks=max(1, verified.input_lease_ticks), reason=verified.reason,
            look=look, submit_input=verified.movement is not None,
            body_phase=recovery_phase,
            verified_command_index=verified.command_index if verified.submittable_as_verified_command else None,
            expected_movement_tick=verified.expected_movement_tick if verified.submittable_as_verified_command else None,
            latest_movement_tick=verified.latest_movement_tick if verified.submittable_as_verified_command else None,
            safe_default=verified.safe_default, preloaded_end_tick=verified.preloaded_end_tick,
        )


def create_verified_controller(context):
    admitted = context.verified_motion.get(context.action_index)
    if admitted is None:
        return None
    controller = VerifiedMotionExecutor()
    controller.start(admitted)
    return controller


def zero_damage(action): return 0.0


def no_damage_commit(action, frame, *, force=False): return False


def no_entry_observation(action, frame): return None


def no_destination_completion(action, frame): return False


def ready_precondition(*args, **kwargs):
    return ActionPreconditionResult(ActionPreconditionStatus.READY, ActionPreconditionReason.READY)


def surface_geometry(action, anchor, distance, maximum_ticks):
    sx, sy, sz = action.start_surface.position
    dx, dz = action.end_surface.position[0] - sx, action.end_surface.position[2] - sz
    direction = None
    if math.isclose(abs(dx), distance, abs_tol=1.0e-7) and math.isclose(dz, 0.0, abs_tol=1.0e-7):
        direction = (1 if dx > 0 else -1, 0)
    elif math.isclose(abs(dz), distance, abs_tol=1.0e-7) and math.isclose(dx, 0.0, abs_tol=1.0e-7):
        direction = (0, 1 if dz > 0 else -1)
    landing = None
    if anchor is not None:
        half = anchor.physics_state.body_width / 2.0
        region = action.end_surface.region
        if region.max_x - half > region.min_x + half and region.max_z - half > region.min_z + half:
            landing = LandingRegion(region.min_x + half, region.max_x - half,
                                    region.min_z + half, region.max_z - half,
                                    action.end_surface.position[1])
    return SolveGeometry(direction, landing, (sx, sy, sz), maximum_ticks)


def region_completed(frame, min_x, max_x, min_z, max_z, feet_y):
    if not frame.body.is_on_ground:
        return False
    x, y, z = frame.body.position
    if abs(y - feet_y) > .10:
        return False
    overlap_x = max(0.0, min(x + .30, max_x) - max(x - .30, min_x))
    overlap_z = max(0.0, min(z + .30, max_z) - max(z - .30, min_z))
    return overlap_x * overlap_z >= .01


def surface_completed(action, frame):
    region = action.end_surface.region
    return region_completed(frame, region.min_x, region.max_x,
                            region.min_z, region.max_z, action.end_surface.position[1])


def air_entry_limits(action, context, config, motion_profile):
    from mc2p.motion_nav.actions.registry import action_spec
    profile = context.action_profiles.profile_by_id(action.edge.profile_id)
    if (profile is None or profile not in context.action_profiles.profiles_for(
            action_spec(action).kind_name)):
        raise ContractViolation('air segment requires a calibrated profile')
    return HandoffEntryLimits(profile.entry_center_tolerance_blocks,
                              profile.maximum_entry_speed_blocks_per_second, None)


def no_handoff(action, traversal_ready=False): return False


def no_completion_execution(traversal_plan, mode_profile): return False

def no_ground_continuation(action): return None

def segment_route_entry_window(action): return action.entry_window, None


def no_profile(value): return None
def no_fixed_route_id(action): return None
def no_terminal_path_length_override(action, route_length, connection_length): return None
def surface_end_position(action): return action.end_surface.position
def surface_path_length(action):
    return math.dist(action.start_surface.position, action.end_surface.position)
def surface_progress_fingerprint(action):
    return fingerprint((action.start_surface.node_id, action.end_surface.node_id))
def fingerprint(endpoints):
    return hashlib.sha256(repr(endpoints).encode("utf-8")).hexdigest()[:24]
def air_edge_profile_id(edge): return edge.air_edge.profile_id


def unchanged_solve_policy(policy, continuation): return policy


def unchanged_solve_damage_budget(budget): return budget


def no_following_fixed_route(action): return None


def no_landing_height(delta): return False


def no_search_offsets(profiles):
    return ()


def unchanged_consecutive_edges(context, value, disabled_edges):
    return value


def no_profile_geometry_validation(profile):
    pass
