"""Mixed suggestions keep takeoff and recovery together in the live session."""
import unittest
from unittest.mock import patch

from mc2p.contracts.behavior import BehaviorProfileV0
from mc2p.motion_nav.exploration_route import StrictAdviceLeg
from mc2p.motion_nav.fixed_route import SyncTakeoffApproachState
from mc2p.motion_nav.geometry import QueryStatus
from mc2p.motion_nav.goal_planning_policy import GoalPlanningPolicy
from mc2p.motion_nav.ground_navigation import GroundNavigation
from mc2p.motion_nav.motion_solver import SolveResult, SolveStatus
from mc2p.motion_nav.navigation_session import NavigationSession
from mc2p.motion_nav.support_surfaces import SurfaceNodeId
from mc2p.skills.navigation_session_driver import RuntimeNavigationDriver
from tests.sim.backend import Scene
from tests.sim.continuity_courses import course_scene, long_jump_courses
from tests.sim import explore_runner
from tests.sim.explore_runner import run_exploration
from tests.sim.native_vision import NativeVisionBackend
from tests.sim.runner import Scenario, run
from tests.sim.t287_scenes import load_scene
from tests.sim.transport import production_transport


class _FullViewBackend(NativeVisionBackend):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, full_view_air=True, **kwargs)


class AdviceExecutionTests(unittest.TestCase):
    def test_maze_06_floating_takes_both_shorter_routes_before_the_corners(self):
        from scripts.exploration_gauge import run_case

        frames, shorter_routes = [], set()
        original_admit = NavigationSession._admit_route_advice

        def admit(session, *args, **kwargs):
            result = original_admit(session, *args, **kwargs)
            if kwargs.get('shorter_prefix') and result is QueryStatus.FEASIBLE:
                shorter_routes.add(session.ground_progress.accepted_prefix_id)
            return result

        def capture_run(*args, trace_sink, **kwargs):
            def capture(frame):
                trace_sink(frame)
                frames.append(frame)

            return run_exploration(*args, trace_sink=capture, **kwargs)

        with (patch.object(NavigationSession, '_admit_route_advice', admit),
              patch.object(explore_runner, 'run_exploration', capture_run)):
            result = run_case(1, 'maze_06_floating')

        all_takeovers = [event for frame in frames for event in frame['navigation_events']
                         if event['kind'] == 'takeover']
        self.assertTrue(any(event['route_id'] in shorter_routes for event in all_takeovers))
        for tick_range, corner, endpoint in (
            (range(145, 166), (19.5, -60., 11.5), (19.5, -60., 13.5)),
            (range(170, 187), (17.5, -60., 14.5), (17.5, -60., 16.5)),
        ):
            self.assertTrue(any(
                event['applied_movement_tick'] in tick_range
                and tuple(event['actions'][-1]['points'][-1]) == endpoint
                and any(tuple(point) == corner
                        for action in event['actions'] for point in action['points'])
                and any(a[0] != b[0] and a[2] != b[2]
                        for action in event['actions']
                        for a, b in zip(action['points'], action['points'][1:]))
                for event in all_takeovers), all_takeovers)
        self.assertEqual(result['result'], 'arrived')
        self.assertLessEqual(result['arrival_tick'], 230)
        self.assertEqual(result['damage'], 0.)

    def test_maze_08_crosses_the_offered_long_jump_after_a_candidate_hits_bedrock(self):
        from scripts.exploration_gauge import load_scene as load_gauge_scene

        scene, start, goal, yaw, *_ = load_gauge_scene('maze_08')
        frames = []
        result = run_exploration(scene, start, goal, yaw_degrees=yaw, max_ticks=350,
                                 trace_sink=frames.append, capture_navigation=True,
                                 add_floor=False, backend_factory=_FullViewBackend)

        def offers_jump(event):
            return event['kind'] == 'route_advice' and any(
                leg['kind'] == 'long_jump'
                and (leg['start_node_id']['column_x'], leg['start_node_id']['column_z']) == (7, 4)
                and (leg['end_node_id']['column_x'], leg['end_node_id']['column_z']) == (7, 8)
                for leg in event['strict_legs'])

        first_offer = next(event['tick'] for frame in frames for event in frame['navigation_events']
                           if offers_jump(event))
        takeoff = next(frame for previous, frame in zip(frames, frames[1:])
                       if frame['movement_tick'] > first_offer
                       and previous['on_ground'] and not frame['on_ground']
                       and frame['applied_movement']['jump']
                       and 7. < previous['position'][0] < 8.
                       and 4. < previous['position'][2] < 5.)
        landing = next(frame for frame in frames
                       if frame['movement_tick'] > takeoff['movement_tick'] and frame['on_ground'])
        x, y, z = landing['position']
        self.assertTrue(7. < x < 8. and 8. < z < 9., landing)
        self.assertEqual(y, -60.)
        self.assertEqual(result.result, 'arrived')
        self.assertEqual(max(frame['damage'] for frame in frames), 0.)

    def test_half_step_delivers_known_walk_prefix_then_crosses(self):
        scene, start, goal, yaw, *_ = load_scene('t287-half-step')
        frames = []
        result = run_exploration(scene, start, goal, yaw_degrees=yaw, max_ticks=220,
                                 trace_sink=frames.append, capture_navigation=True,
                                 backend_factory=_FullViewBackend)
        advice = next((event for frame in frames for event in frame['navigation_events']
                       if event['kind'] == 'route_advice'), None)
        self.assertIsNotNone(advice)
        self.assertLessEqual(advice['tick'], 6)
        self.assertEqual(tuple(point[1] for point in advice['points'][:2]), (64., 64.))
        first_movement = next(frame['movement_tick'] for frame in frames
                              if frame['position'][2] > start[2] + .02)
        self.assertLessEqual(first_movement, 8)
        approach = next(frame['movement_tick'] for frame in frames if frame['position'][2] >= 4.5)
        crossed = next((frame['movement_tick'] for frame in frames
                        if abs(frame['position'][1] - 64.5) < 1.e-6 and 6 < frame['position'][2] < 11), None)
        self.assertIsNotNone(crossed)
        self.assertLessEqual(crossed - approach, 18)
        self.assertEqual(result.result, 'arrived')
        self.assertEqual(max(frame['damage'] for frame in frames), 0.)

    def test_visible_two_block_drop_executes_and_arrives(self):
        scene, start, goal, yaw, *_ = load_scene('t287-drop')
        frames = []
        result = run_exploration(scene, start, goal, yaw_degrees=yaw, max_ticks=180,
                                 trace_sink=frames.append, capture_navigation=True,
                                 backend_factory=_FullViewBackend)
        descending = next(index for index, frame in enumerate(frames)
                          if not frame['on_ground']
                          and goal[1] < frame['position'][1] < start[1]
                          and frame['velocity'][1] < 0.)
        self.assertTrue(any(frame['on_ground'] and frame['position'][1] == goal[1]
                            for frame in frames[descending + 1:]))
        self.assertEqual(result.result, 'arrived')
        self.assertEqual(max(frame['damage'] for frame in frames), 0.)

    def run_shorter_prefix(self, points, *, goal_id='goal', proof_blocked=False, offer_tick=17):
        start, end = (.5, 64., .5), (3.5, 64., 5.5)
        floor = {(x, 63, z): 'minecraft:stone'
                 for x in range(-2, 8) for z in range(-2, 9) if x <= 1 or z >= 3}
        scene = Scene(floor, ((-4, 10), (55, 70), (-4, 11))).with_floor()
        scenario = Scenario('shorter-prefix', scene, start, (6.5, 64., 5.5), max_ticks=80)
        original_start = RuntimeNavigationDriver.start
        original_proof = GroundNavigation.prove_route_advice
        attempts, offers, rows = [], [], []

        def start_with_advice(driver, *args, **kwargs):
            return original_start(driver, *args, **kwargs,
                                  planning_policy=GoalPlanningPolicy.FOLLOW_ROUTE_ADVICE)

        def prove(ground, frame, **kwargs):
            legs, status, missing = original_proof(ground, frame, **kwargs)
            if ground.advice.version == 2:
                attempts.append(frame.body.movement_tick_id)
                if proof_blocked:
                    return legs, QueryStatus.BLOCKED, missing
            return legs, status, missing

        def tick(ctx):
            if ctx.tick == 1:
                ctx.driver.update_route_advice('goal', 1, route_version=1,
                    points=(start, (.5, 64., 5.5), end), reaches_destination=False)
            if ctx.tick == offer_tick and points:
                offers.append(ctx.driver.update_route_advice(goal_id, 1, route_version=2,
                    points=points, reaches_destination=False))
            ctx.driver.tick(BehaviorProfileV0(), ctx.clock[0] + production_transport.owner_timeout_ns)

        with (patch.object(RuntimeNavigationDriver, 'start', start_with_advice),
              patch.object(GroundNavigation, 'prove_route_advice', prove)):
            run(scenario, transport=production_transport, trace_sink=rows.append, control_step=tick)
        return attempts, offers, [row for row in rows
                                  if offer_tick <= row['loop_tick'] <= offer_tick + 4]

    def test_shorter_same_destination_advice_takes_over_mid_prefix(self):
        attempts, offers, rows = self.run_shorter_prefix(((.5, 64., 3.75), (3.5, 64., 5.5)))
        self.assertEqual(offers, [True])
        self.assertEqual(attempts[0], 17)
        self.assertGreater(rows[-1]['position'][0], .7)

    def test_advice_for_another_destination_does_not_take_over_mid_prefix(self):
        attempts, offers, rows = self.run_shorter_prefix(
            ((.5, 64., 3.75), (3.5, 64., 5.5)), goal_id='another-goal')
        _, _, incumbent = self.run_shorter_prefix(())
        self.assertEqual(offers, [False])
        self.assertFalse(attempts)
        self.assertEqual([row['position'] for row in rows], [row['position'] for row in incumbent])

    def test_advice_saving_less_than_threshold_skips_proof_mid_prefix(self):
        attempts, offers, _ = self.run_shorter_prefix(
            ((.5, 64., 5.25), (3.5, 64., 5.5)), offer_tick=24)
        self.assertEqual(offers, [True])
        self.assertFalse(any(tick <= 28 for tick in attempts), attempts)

    def test_failed_shorter_advice_proof_keeps_incumbent_moving(self):
        attempts, offers, rows = self.run_shorter_prefix(
            ((.5, 64., 3.75), (3.5, 64., 5.5)), proof_blocked=True)
        _, _, incumbent = self.run_shorter_prefix(())
        self.assertEqual(offers, [True])
        self.assertEqual(attempts[0], 17)
        self.assertEqual([row['position'] for row in rows], [row['position'] for row in incumbent])
        self.assertEqual([row['applied_movement'] for row in rows],
                         [row['applied_movement'] for row in incumbent])

    def run_course(self, rule):
        course = next(course for course in long_jump_courses() if course.name == 'lj-gap-3')
        points = tuple((.5, 64., z + .5) for z in (*range(4), *range(7, 13)))
        leg = StrictAdviceLeg(3, 'long_jump', 'fabric-1_21-ordinary-long-jump-3-gap-t106-v1',
                              SurfaceNodeId(0, 3, 64, 0), SurfaceNodeId(0, 7, 64, 0))
        original_start = RuntimeNavigationDriver.start
        rows = []

        def start(driver, *args, **kwargs):
            return original_start(driver, *args, **kwargs,
                                  planning_policy=GoalPlanningPolicy.FOLLOW_ROUTE_ADVICE)

        def tick(context):
            rule(context, points, leg)
            context.driver.tick(BehaviorProfileV0(), context.clock[0] + production_transport.owner_timeout_ns)

        with patch.object(RuntimeNavigationDriver, 'start', start):
            result = run(Scenario(course.name, course_scene(course), course.start, course.goal,
                                  yaw_degrees=course.yaw_degrees, max_ticks=250),
                         transport=production_transport, trace_sink=rows.append, control_step=tick)
        return result, rows

    def test_oversize_successor_takes_over_before_old_ground_prefix_brakes(self):
        old_id = None

        def advise(ctx, points, leg):
            nonlocal old_id
            if ctx.tick == 1:
                ctx.driver.update_route_advice('goal', 1, route_version=1,
                    points=(points[0], points[2]), reaches_destination=False)
            if ctx.tick == 2:
                old_id = ctx.session.active_route.route_id
                ctx.driver.update_route_advice('goal', 1, route_version=2,
                    points=points, reaches_destination=True, strict_legs=(leg,))

        result, rows = self.run_course(advise)
        self.assertEqual(result.outcome, 'success', result.reason)
        first_successor = next(row['movement_tick'] for row in rows
            if (activity := row['applied_body_activity']) is not None
            and activity['route_id'] not in (None, old_id)
            and any(row['applied_movement'][key] for key in ('forward', 'strafe', 'jump')))
        first_braking = next((row['movement_tick'] for row in rows
            if row['route_id'] == old_id and row['session_reason'] == 'goal_braking'), float('inf'))
        self.assertLess(first_successor, first_braking)
        self.assertTrue(any(previous['on_ground'] and not row['on_ground'] and row['applied_movement']['jump']
                            for previous, row in zip(rows, rows[1:])))
        self.assertFalse(any(row['planning_submissions'] for row in rows))

    def test_withdrawal_during_committed_approach_keeps_one_takeoff(self):
        withdrawal = None

        def advise(ctx, points, leg):
            nonlocal withdrawal
            if ctx.tick == 1:
                ctx.driver.update_route_advice('goal', 1, route_version=1,
                    points=points, reaches_destination=True, strict_legs=(leg,))
            executor = ctx.session._executor
            if (withdrawal is None and executor is not None
                    and executor.sync_takeoff_approach_state() is SyncTakeoffApproachState.APPROACHING):
                withdrawal = ctx.tick
                self.assertTrue(ctx.driver.update_route_advice('goal', 1, route_version=2,
                    points=(), reaches_destination=False))

        result, rows = self.run_course(advise)
        self.assertEqual(result.outcome, 'success', result.reason)
        self.assertIsNotNone(withdrawal)
        takeoffs = [row['loop_tick'] for previous, row in zip(rows, rows[1:])
                    if previous['on_ground'] and not row['on_ground'] and row['applied_movement']['jump']]
        self.assertEqual(len(takeoffs), 1, takeoffs)
        self.assertGreaterEqual(takeoffs[0], withdrawal)

    def test_solver_missing_reaches_session_and_names_the_original_leg(self):
        cell = (30, 65, 12)
        failures = []

        def advise(ctx, points, leg):
            if ctx.tick == 1:
                ctx.driver.update_route_advice('goal', 1, route_version=1,
                    points=points, reaches_destination=True, strict_legs=(leg,))
            progress = ctx.session.route_advice_progress
            if progress.failed_leg is not None:
                failures.append((progress, ctx.session._snapshot_missing, leg))

        with patch('mc2p.motion_nav.motion_coordination.solve_air_transition',
                   return_value=SolveResult(SolveStatus.NEEDS_WORLD, missing_cells=(cell,))):
            self.run_course(advise)

        self.assertTrue(failures)
        progress, missing, original_leg = failures[0]
        self.assertEqual(progress.failed_leg, original_leg)
        self.assertEqual(progress.failure_version, 1)
        self.assertEqual(progress.missing_cells, (cell,))
        self.assertEqual(missing, (cell,))
