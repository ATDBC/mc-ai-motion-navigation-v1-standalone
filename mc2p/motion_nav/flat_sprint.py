"""Choose Sprint on known ordinary ground runs before route admission."""
from __future__ import annotations

from dataclasses import replace
import math

from mc2p.motion_nav.geometry import QueryStatus
from mc2p.motion_nav.ground_modes import NavigationUrgency, item_use_allows_sprint, observed_ground_mode
from mc2p.motion_nav.movement_transition import MovementMode
from mc2p.motion_nav.physics_types import food_allows_sprint


MINIMUM_SPRINT_SAVINGS_RATIO = .09
SPRINT_ACROSS_TURNS = False
BRAKING_SAMPLES_PER_UNIT = 4
# T133 physics_1_21: sustained displacement (not stored inertial velocity).
_SPRINT_BLOCKS_PER_TICK = 5.612335 / 20
# physics_1_21 ordinary forward Sprint: v_next=(v + input*acceleration)*retention.
# Keep the model's full coefficients; the rounded displacement sample above
# remains the conservative braking/lease calibration, not the entry speed bound.
_ORDINARY_RETENTION = .6 * .91
SPRINT_CALIBRATED_INERTIAL_SPEED = (
    .1 * 1.300000011920929 * .21600002 / (.6 ** 3) * .98
    * _ORDINARY_RETENTION / (1. - _ORDINARY_RETENTION) * 20
)
# Python physics and Fabric agree to about 1e-6 blocks/s. Fabric sustained
# Sprint was observed at 3.06433583 blocks/s. Stepping off a <= 0.6-block
# micro-descent while sprinting adds up to four 0.91-retention air ticks
# before returning to ordinary 0.546 ground drag. The entry cap screens out
# excess speed from knockback or sliding on ice.
SPRINT_ENTRY_SPEED_TOLERANCE = 1.e-4  # blocks/s
SPRINT_SUBBLOCK_DESCENT_INERTIAL_SPEED = (
    ((((SPRINT_CALIBRATED_INERTIAL_SPEED / 20.
        + .026 * .98) * .91 + .026 * .98) * .91
      + .026 * .98) * .91 + .026 * .98) * .91 * 20.
)
# Formal six-tick continued-Walk deceleration, plus a complete input lease.
_SPRINT_TO_WALK_BLOCKS = 1.370971


def estimate_ground_travel_ticks(length: float, initial_speed: float = 0.0, *,
                                 walk_prefix_blocks: float = 0.0,
                                 walk_tail_blocks: float | None = None) -> tuple[int, int]:
    """Estimate ticks using the formal flat-ground acceleration recurrence.

    Coefficients are the T133 physics_1_21 ordinary-ground sample: a full
    input adds .0980000146 blocks/tick before .546 velocity retention.
    Include full continued-Walk deceleration and the common release tail.
    Graph candidates retain whole edges by default. An executable route can
    supply its actual Walk tail to use the same continuous Sprint/Walk boundary.
    Both alternatives traverse any shared Walk prefix with the same physics;
    the Sprint suffix therefore inherits the actual predicted Walk velocity.
    """
    sprint_end = max(0., math.floor(length - sprint_braking_distance())
                     if walk_tail_blocks is None else length - walk_tail_blocks)
    def duration(use_sprint):
        velocity = max(0., initial_speed) / 20
        progress = 0.
        ticks = 0
        while ticks < 2000:
            velocity = 0. if abs(velocity) < .003 else velocity
            sprint = use_sprint and walk_prefix_blocks <= progress < sprint_end
            acceleration = .09800001460313798 * (1.3 if sprint else 1.)
            moved = velocity + acceleration
            after = moved * .546
            # The next released-input tail must remain inside this straight.
            coast = 0.
            residual = after
            for _ in range(8):
                if abs(residual) < .003:
                    break
                coast += residual
                residual *= .546
            ticks += 1
            if progress + moved + coast >= length:
                # Same final fractional input and stop convention in both modes.
                return ticks + 6
            progress += moved
            velocity = after
        return ticks + 6
    return duration(False), duration(True)


def estimate_sprint_savings(length: float, initial_speed: float = 0.0, *,
                            walk_prefix_blocks: float = 0.0,
                            walk_tail_blocks: float | None = None) -> int:
    walk, sprint = estimate_ground_travel_ticks(length, initial_speed,
        walk_prefix_blocks=walk_prefix_blocks, walk_tail_blocks=walk_tail_blocks)
    return max(0, walk - sprint)


def sprint_is_profitable(length: float, initial_speed: float = 0.0, *,
                         walk_prefix_blocks: float = 0.0,
                         walk_tail_blocks: float | None = None) -> bool:
    walk, sprint = estimate_ground_travel_ticks(length, initial_speed,
        walk_prefix_blocks=walk_prefix_blocks, walk_tail_blocks=walk_tail_blocks)
    return (walk - sprint) / walk >= MINIMUM_SPRINT_SAVINGS_RATIO


def sprint_braking_distance(state=None, world=None) -> float:
    """Replay formal continued-Walk deceleration, plus two ticks of lease.

    Each physics sample starts on the same real support while measuring
    velocities; route geometry is checked separately along the entire run.
    Without a state, use T133's formal ordinary-ground scan for the estimate.
    """
    return _finish_steps(_sprint_braking_steps(state, world))


def _finish_steps(steps):
    while True:
        try:
            next(steps)
        except StopIteration as done:
            return done.value


def _sprint_braking_steps(state=None, world=None, *, dependencies=None):
    """At most four physics samples per unit; shared by planning and refinement."""
    if state is None or world is None:
        return _SPRINT_TO_WALK_BLOCKS + 2 * _SPRINT_BLOCKS_PER_TICK
    from mc2p.motion_nav.physics_1_21 import step
    from mc2p.motion_nav.physics_adapter import PhysicsWorldView
    from mc2p.motion_nav.physics_types import JAVA_1_21_RULESET, TickInput, CalculationStatus
    adapter = None if callable(world) else PhysicsWorldView(world, JAVA_1_21_RULESET)
    origin = state.position
    micro_descent = False
    working = replace(state, velocity_blocks_per_tick=(0., -.0784000015258789, 0.),
                      sprinting=False, on_ground=True, sneaking=False,
                      supporting_block_pos=None, fall_distance_blocks=0.)
    def sample(current, sprint):
        nonlocal micro_descent
        view = PhysicsWorldView(world(), JAVA_1_21_RULESET) if adapter is None else adapter
        result = step(current, TickInput(1., 0., False, False, sprint, current.yaw_radians),
                      view, JAVA_1_21_RULESET)
        if dependencies is not None:
            dependencies.update(result.dependencies)
        if result.status is not CalculationStatus.OK or result.next_state is None:
            return None, 0.
        next_state = result.next_state
        delta_y = next_state.position[1] - origin[1]
        if (next_state.horizontal_collision or abs(delta_y) > .6 + 1.e-9
                or (not next_state.on_ground and (delta_y > 1.e-9
                    or next_state.velocity_blocks_per_tick[1] > 1.e-9))
                or (sprint and not next_state.sprinting)):
            return None, 0.
        # The calculator carries the old support only on a shifted-contact departure.
        micro_descent |= (delta_y < -1.e-9 or not next_state.on_ground
                          or next_state.supporting_block_pos is not None)
        displacement = math.hypot(next_state.position[0]-origin[0], next_state.position[2]-origin[2])
        # Only carry horizontal inertia between samples at the fixed origin.
        vx, _, vz = next_state.velocity_blocks_per_tick
        return replace(current, velocity_blocks_per_tick=(vx, current.velocity_blocks_per_tick[1], vz),
                       sprinting=next_state.sprinting), displacement
    for index in range(24):
        prior_speed = math.hypot(working.velocity_blocks_per_tick[0],
                                 working.velocity_blocks_per_tick[2])
        working, displacement = sample(working, True)
        if working is None or (index+1) % BRAKING_SAMPLES_PER_UNIT == 0:
            yield 'braking_sample'
        if working is None:
            return math.inf
    steady_displacement = displacement
    if steady_displacement <= 1.e-9:
        return math.inf
    observed_speed = math.hypot(state.velocity_blocks_per_tick[0], state.velocity_blocks_per_tick[2])
    steady_speed = math.hypot(working.velocity_blocks_per_tick[0], working.velocity_blocks_per_tick[2])
    if observed_speed > steady_speed:
        yaw = working.yaw_radians
        working = replace(working, velocity_blocks_per_tick=(
            -math.sin(yaw)*observed_speed, working.velocity_blocks_per_tick[1], math.cos(yaw)*observed_speed))
    distance = 0.
    for index in range(8):
        working, displacement = sample(working, index < 2)
        if working is None or (index+1) % BRAKING_SAMPLES_PER_UNIT == 0:
            yield 'braking_sample'
        if working is None:
            return math.inf
        distance += displacement
    if micro_descent:
        # Each lease/deceleration tick can start on the tread or in the air.
        # Carry the larger horizontal residual forward through either case.
        ground_acceleration = steady_displacement - prior_speed
        ground_retention = steady_speed / steady_displacement
        speed = max(steady_speed, observed_speed)
        descent_distance = 0.
        for index in range(8):
            sprinting = index < 2
            air = speed + .02 * .98 * (1.3 if sprinting else 1.)
            ground = speed + ground_acceleration / (1. if sprinting else 1.3)
            descent_distance += max(air, ground)
            speed = max(air * .91, ground * ground_retention)
        distance = max(distance, descent_distance)
    return distance


def annotate_sprint_candidate(candidate, request, frame, ground_modes, *, physics_state=None,
                              checked_geometry=None):
    """Return a new candidate; accepted routes are never edited in place."""
    from mc2p.motion_nav.known_map_planner import SurfacePlanningStatus
    if (request.urgency is NavigationUrgency.UNHURRIED or ground_modes is None
            or candidate.status is not SurfacePlanningStatus.COMPLETE
            or not candidate.segments):
        return candidate
    body = frame.body
    minimum_food = request.urgency.minimum_food_points
    if (not item_use_allows_sprint(body) or not food_allows_sprint(body.food_points) or body.food_points < minimum_food):
        return candidate
    walk = ground_modes.require(MovementMode.WALK)
    sprint = replace(ground_modes.require(MovementMode.SPRINT), minimum_food_points=minimum_food)
    return _finish_steps(_annotate_sprint_steps(candidate, frame, walk, sprint,
        physics_state=physics_state, checked_geometry=checked_geometry))


def _annotate_sprint_steps(candidate, frame, walk, sprint, *, physics_state=None,
                           current_world=None, dependencies=None, checked_geometry=None):
    """Rebuild modes with one edge query or four physics samples per unit."""
    from mc2p.motion_nav.actions.contracts import BodyCommitment
    from mc2p.motion_nav.actions.registry import ACTION_REGISTRY
    from mc2p.motion_nav.known_map_planner import _walk_transition, seconds_to_planning_ticks
    from mc2p.motion_nav.route_straightening import strict_approach_distance, strict_landing_prefix_end
    from mc2p.motion_nav.route_validation import (
        ground_profile_allows_walk_clearance, query_surface_walk_edge,
    )
    body = frame.body
    world = (lambda: frame.world) if current_world is None else current_world
    if (not item_use_allows_sprint(body) or not food_allows_sprint(body.food_points)
            or body.food_points < sprint.minimum_food_points):
        return candidate
    edges = list(candidate.segments)
    turn_dependencies = set()
    # A traversal proof owns its entire run, including same-height edges.
    traversal_pairs = {
        (a, b) for plan in candidate.ground_traversal_plans
        for a, b in zip(plan.surface_node_path, plan.surface_node_path[1:])
    }
    def direction(i):
        edge = edges[i]
        spec = ACTION_REGISTRY.for_edge(type(edge))
        a, b = candidate.path[i:i+2]
        if (not spec.merges_consecutive_edges or not spec.forms_ground_traversal_run
                or spec.edge_requires_ground_traversal_proof(edge)
                or (edge.start, edge.end) in traversal_pairs
                or edge.transition.mode is not MovementMode.WALK
                or abs(a.position[1] - b.position[1]) > .6 + 1.e-9):
            return None
        dx, dz = b.position[0]-a.position[0], b.position[2]-a.position[2]
        length = math.hypot(dx, dz)
        return (round(dx/length, 9), round(dz/length, 9)) if length > 1.e-9 else None
    i = 0
    changed = False
    while i < len(edges):
        heading = direction(i)
        if heading is None:
            i += 1
            yield 'mode_metadata'
            continue
        end = i+1
        while end < len(edges):
            next_heading = direction(end)
            if next_heading is None or (not SPRINT_ACROSS_TURNS and next_heading != heading):
                break
            if SPRINT_ACROSS_TURNS:
                previous_heading = direction(end-1)
                dot = sum(a*b for a,b in zip(previous_heading,next_heading))
                if dot <= math.cos(math.pi/4)+1e-9:
                    from mc2p.motion_nav.rolling_ground_route import prove_ground_shortcut
                    yield 'turn_metadata'
                    first, last = candidate.path[end-1], candidate.path[end+1]
                    proved = (None if math.dist(first.position,last.position) <= 1e-9 else
                        prove_ground_shortcut(world(), first, last.position, sprint.motion, sprint,
                                              dependencies=turn_dependencies))
                    if dependencies is not None:
                        dependencies.update(turn_dependencies)
                    yield 'turn_edge'
                    if proved is None:
                        break
            end += 1
            if (end-i) % 24 == 0:
                yield 'mode_metadata'
        points = [node.position for node in candidate.path[i:end+1]]
        lengths = [math.hypot(b[0]-a[0], b[2]-a[2]) for a, b in zip(points, points[1:])]
        length = sum(lengths)
        passed = 0.0
        if i == 0:
            dx, dz = heading
            passed = max(0., (body.position[0]-points[0][0])*dx
                         + (body.position[2]-points[0][2])*dz)
        sprint_start = i
        walk_prefix = 0.0
        if i > 0:
            prefix = strict_landing_prefix_end(
                candidate.path[i - 1].position, points, edges[i - 1])
            sprint_start += prefix
            walk_prefix = sum(lengths[:prefix])
        if sprint_is_profitable(length-passed, walk_prefix_blocks=walk_prefix):
            # Unprofitable runs keep Walk without replaying formal physics.
            # Estimate on the run's terminal heading and its real support.
            # Current view direction can face a wall unrelated to this route;
            # collision-clipped samples must never authorize a shorter Walk tail.
            braking_heading = direction(end-1) if SPRINT_ACROSS_TURNS else heading
            braking_origin = points[-2] if SPRINT_ACROSS_TURNS else points[0]
            if not SPRINT_ACROSS_TURNS and abs(points[0][1] - points[1][1]) > 1.e-9:
                braking_origin = next((a for a, b in zip(points, points[1:])
                                       if abs(a[1] - b[1]) <= 1.e-9), braking_origin)
            braking_state = (None if physics_state is None else replace(
                physics_state, position=braking_origin,
                yaw_radians=math.atan2(-braking_heading[0], braking_heading[1])))
            braking_world = frame.world if current_world is None else world
            braking_distance = yield from _sprint_braking_steps(
                braking_state, braking_world, dependencies=dependencies)
            if (end < len(edges) and ACTION_REGISTRY.for_edge(type(edges[end]))
                    .body_commitment is BodyCommitment.TRANSITION):
                # Decelerate to Walk before the strict-action preparation starts.
                braking_distance = max(braking_distance,
                    strict_approach_distance(*points[-2:], edges[end], walk.motion))
            if not math.isfinite(braking_distance):
                i = end
                continue
            # Leave whole graph edges for continued-Walk deceleration.  All
            # those supports and headroom must still be known at admission.
            tail = 0.0
            cut = end
            while cut > i and tail < braking_distance:
                cut -= 1
                tail += lengths[cut-i]
            if (i == 0 and passed > 1.e-7
                    and observed_ground_mode(body) is not MovementMode.SPRINT):
                # Keep the existing Walk prefix unless the body already sprints.
                # A Sprint body can use the same forward-entry geometry directly.
                covered = 0.
                while sprint_start < cut and covered < passed + 1.e-7:
                    covered += lengths[sprint_start - i]
                    sprint_start += 1
            statuses = []
            material_work = 0
            for j in range(i, end):
                a, b = candidate.path[j:j+2]
                selected = sprint.motion if sprint_start <= j < cut else walk.motion
                deps = (None if checked_geometry is None else
                        checked_geometry.get(_sprint_geometry_key(a, b, edges[j])))
                reused = deps is not None
                if not reused:
                    if material_work:
                        yield 'mode_materials'
                        material_work = 0
                    view = world()
                    status, deps = query_surface_walk_edge(view, a.surface, b.surface,
                        body_height_blocks=edges[j].body_height_blocks, ground_profile=selected)
                else:
                    view = world()
                    clearance = ground_profile_allows_walk_clearance(
                        selected, view, a.position, b.position,
                        body_height_blocks=edges[j].body_height_blocks)
                    status = QueryStatus.FEASIBLE if clearance else QueryStatus.UNSUPPORTED
                if dependencies is not None:
                    dependencies.update(deps)
                statuses.append(status is QueryStatus.FEASIBLE)
                if reused:
                    material_work += 1
                    if material_work == 4:
                        yield 'mode_materials'
                        material_work = 0
                else:
                    yield 'mode_edge'
            if material_work:
                yield 'mode_materials'
            if cut > sprint_start and all(statuses):
                for j in range(sprint_start, cut):
                    edge = edges[j]
                    cost = lengths[j-i] / sprint.motion.maximum_speed_blocks_per_second
                    edges[j] = replace(edge, cost_seconds=cost, transition=_walk_transition(
                        sprint.motion, cost, edge.dependencies, mode_profile=sprint))
                changed = True
        i = end
        yield 'mode_metadata'
    if not changed:
        return candidate
    return replace(candidate, segments=tuple(edges), ground_mode_profiles=(walk, sprint),
                   dependencies=(tuple(sorted(set(candidate.dependencies) | turn_dependencies))
                                 if turn_dependencies else candidate.dependencies),
                   total_cost_seconds=sum(edge.cost_seconds for edge in edges),
                   total_cost_ticks=sum(seconds_to_planning_ticks(edge.cost_seconds) for edge in edges))


def _sprint_geometry_key(first, last, edge):
    return first.surface, last.surface, edge.body_height_blocks
