"""Validate the selected LongJump-to-Walk turn on the planning snapshot."""
from dataclasses import dataclass, replace
import math

from mc2p.motion_nav.actions.long_jump import LongJumpSegment, SurfaceLongJumpEdge, long_jump_geometry
from mc2p.motion_nav.fixed_route import FixedRoute, RoutePoint
from mc2p.motion_nav.ground_traversal import verify_ground_traversal
from mc2p.motion_nav.motion_solver import (
    AirTransitionSolveRequest, DEFAULT_AIR_TRANSITION_POLICIES, solve_air_transition,
)
from mc2p.motion_nav.movement_transition import MovementMode
from mc2p.motion_nav.online_motion import CandidateExecutionWindow, MotionTickPhase, StateAnchor
from mc2p.motion_nav.physics_adapter import PhysicsWorldView
from mc2p.motion_nav.physics_types import JAVA_1_21_RULESET
from mc2p.motion_nav.segment_entry import physics_fits_segment_entry, turn_exit_window


@dataclass(frozen=True, slots=True)
class JointRouteProof:
    segments: tuple
    failed_index: int | None = None
    missing_cells: tuple = ()
    reasons: tuple = ()


def prove_selected_turns(world, path, segments, entry_state, ground_profile):
    """Check the route in the same geometry and with the same solver used at takeoff."""
    if entry_state is None or not any(type(edge) is SurfaceLongJumpEdge for edge in segments):
        return JointRouteProof(segments)
    from mc2p.motion_nav.known_map_planner import SurfaceWalkEdge

    proven = list(segments)
    view = None
    for index, (edge, successor) in enumerate(zip(segments, segments[1:])):
        if (type(edge) is not SurfaceLongJumpEdge or type(successor) is not SurfaceWalkEdge
                or successor.requires_ground_traversal_proof
                or successor.transition.mode is not MovementMode.WALK):
            continue
        start, landing, following = path[index:index + 3]
        dx = landing.position[0] - start.position[0]
        dz = landing.position[2] - start.position[2]
        direction = round(dx / math.hypot(dx, dz)), round(dz / math.hypot(dx, dz))
        continuation = turn_exit_window(direction, (landing.position, following.position),
            successor.transition.entry.maximum_speed_blocks_per_second)
        if continuation is None:
            continue
        state = entry_state
        if (index != 0 or not state.on_ground or state.jumping_cooldown_ticks
                or not physics_fits_segment_entry(edge.entry_window, state, MovementMode.WALK)):
            # A future takeoff uses the configured stance at the selected
            # reference point. Its actual state is solved again at takeoff.
            state = replace(entry_state, position=start.position,
                velocity_blocks_per_tick=(0., 0., 0.),
                yaw_radians=edge.entry_window.required_yaw_radians,
                on_ground=True, pose="standing", sprinting=False, sneaking=False,
                jumping_cooldown_ticks=0, horizontal_collision=False,
                vertical_collision=False, fall_distance_blocks=0.)
        if view is None:
            view = PhysicsWorldView(world, JAVA_1_21_RULESET)
        tick = state.movement_tick_id + 1
        anchor = StateAnchor(state.session, 0, state.movement_tick_id,
            MotionTickPhase.AFTER_MOVEMENT, None, None, state.ruleset_id,
            state.state_schema, "mc2p.input-projection.v1", state)
        action = LongJumpSegment(edge.air_edge, start.surface, landing.surface,
                                 edge.dependencies, edge.transition, edge.entry_window)
        geometry = long_jump_geometry(action, anchor)
        if geometry.landing is None:
            return JointRouteProof(segments, index, reasons=("landing_region_narrower_than_body",))
        direction_after = tuple(round(axis) for axis in continuation.entry_window.horizontal_approach_direction)
        policy = DEFAULT_AIR_TRANSITION_POLICIES["long_jump"]
        request = AirTransitionSolveRequest("long_jump", direction, geometry.landing,
            CandidateExecutionWindow(tick, tick), max_candidates=len(policy.templates),
            max_ticks=geometry.maximum_ticks, exit_direction=direction_after,
            exit_motion_ticks=1, policy=policy, continuation=continuation)
        result = solve_air_transition(anchor, view, request)
        if result.proof is None:
            return JointRouteProof(segments, index, result.missing_cells, result.reasons)
        dependencies = set(edge.dependencies) | set(result.proof.world_dependencies)
        route = FixedRoute("long-jump-successor", (
            RoutePoint(*landing.position), RoutePoint(*following.position)))
        exits = (result.proof.exit_state, *(v.exit_state for v in result.proof.delayed_start_variants))
        for exit_state in exits:
            walk = verify_ground_traversal(exit_state, route, view, ground_profile, maximum_ticks=40)
            if walk.plan is None:
                return JointRouteProof(segments, index, walk.missing_cells, walk.reasons)
            dependencies.update(walk.dependencies)
        air_edge = replace(edge.air_edge, dependencies=tuple(sorted(dependencies)))
        proven[index] = replace(edge, air_edge=air_edge)
    return JointRouteProof(tuple(proven))
