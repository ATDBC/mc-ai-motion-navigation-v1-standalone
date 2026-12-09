"""D148: delayed plan delivery must not end a still feasible task."""
import math
from dataclasses import replace
import unittest
from unittest.mock import patch

from mc2p.motion_nav.fixed_route import FixedRouteConfig
from mc2p.motion_nav.navigation_handoff import HandoffDestination
from mc2p.motion_nav.navigation_session import NavigationSessionState
from tests.motion_nav.delayed_planner import FlatSessionDriver, flat_goal
from tests.observation_v3_fixtures import valid_snapshot_v3


class D148MovingHandoffTests(unittest.TestCase):
    def driver(self, **kwargs):
        driver = FlatSessionDriver(**kwargs)
        self.addCleanup(driver.close)
        return driver

    def assert_not_failed(self, driver):
        self.assertIsNot(driver.session.report.state, NavigationSessionState.FAILED,
                         driver.session.report)
        self.assertFalse(any(row['proposal'].report.state is NavigationSessionState.FAILED
                             for row in driver.rows), driver.session.report)

    def assert_reaches(self, driver, goal, *, ticks=240):
        for _ in range(ticks):
            driver.tick()
            self.assert_not_failed(driver)
            if driver.session.report.state is NavigationSessionState.COMPLETE:
                break
        self.assertIs(driver.session.report.state, NavigationSessionState.COMPLETE,
                      driver.session.report)
        self.assert_in_goal(driver, goal)

    def assert_in_goal(self, driver, goal):
        box = goal.region
        x, y, z = driver.state.position
        self.assertTrue(box.min_x <= x <= box.max_x and box.min_y <= y <= box.max_y
                        and box.min_z <= z <= box.max_z, driver.state.position)

    def moving_revision(self, angle, *, delay=5, distance=30., uninterrupted=False):
        driver = self.driver(delays=(0, delay), default_delay=delay, sprint=True)
        initial_goal = flat_goal((.5, 64., 24.5))
        origin = driver.state.position
        driver.start(initial_goal)
        driver.advance(4)
        self.assertTrue(driver.state.sprinting)
        z = driver.state.position[2]
        target = (.5 + distance * math.sin(angle), 64., z + distance * math.cos(angle))
        goal = flat_goal(target)
        initial_center = ((initial_goal.region.min_x + initial_goal.region.max_x) / 2,
                          64., (initial_goal.region.min_z + initial_goal.region.max_z) / 2)
        if distance == 30.:
            self.assertGreater(math.dist(origin, target), math.dist(origin, initial_center))
        revision_start = len(driver.rows)
        self.assertTrue(driver.revise(goal))
        self.assert_reaches(driver, goal)
        if angle < math.pi / 2:
            self.assertGreater(driver.state.position[2], z + 2)
        else:
            self.assertGreater((driver.state.position[0] - .5) * math.sin(angle)
                + (driver.state.position[2] - z) * math.cos(angle), 2.)
        selected = [row for row in driver.rows
                    if row['proposal'].route_control is not None
                    and row['proposal'].route_control.route.goal_revision == 2
                    and row['movement'].forward]
        self.assertTrue(selected, 'new revision must actually own selected motion')
        self.assertTrue(any(
            (row['after'].position[0] - row['before'].position[0]) * math.sin(angle)
            + (row['after'].position[2] - row['before'].position[2]) * math.cos(angle) > 0
            for row in selected))
        first = selected[0]
        # The row contains an input selected, registered, and physically sampled
        # by FlatSessionDriver.tick, rather than only an admitted candidate.
        if uninterrupted:
            threshold = FixedRouteConfig().stopped_speed_blocks_per_second / 20
            waiting = [row for row in driver.rows[revision_start:]
                       if row['tick'] <= first['tick']]
            self.assertTrue(waiting)
            self.assertGreater(min(math.hypot(*[row[key].velocity_blocks_per_tick[i]
                for i in (0, 2)]) for row in waiting for key in ('before', 'after')),
                threshold, [(row['tick'], row['proposal'].report.reason) for row in waiting])
        advancing = selected[:8]
        self.assertGreater(len(advancing), 5)
        self.assertGreater(math.dist(advancing[0]['before'].position,
                                     advancing[-1]['after'].position), 1.)
        self.assertTrue(all(job.ready_tick-job.submitted_tick == delay
                            for job in driver.planner.submissions[1:]))
        return driver, revision_start, selected

    def test_sprint_same_direction_delayed_five_ticks(self):
        self.moving_revision(0., uninterrupted=True)

    def test_sprint_thirty_degree_turn_delayed_five_ticks(self):
        self.moving_revision(math.radians(30.))

    def test_same_direction_long_delays_never_stop_before_applied_handoff(self):
        for delay in (1, 8, 12, 14):
            with self.subTest(delay=delay):
                self.moving_revision(0., delay=delay, distance=16., uninterrupted=True)

    def test_forty_five_degree_turn_reaches(self):
        self.moving_revision(math.radians(45.), distance=16.)

    def test_large_turns_may_brake_but_must_reach(self):
        for angle in (90, 180):
            with self.subTest(angle=angle):
                self.moving_revision(math.radians(angle), distance=16.)

    def test_same_direction_handoff_has_passed_first_edge_by_two_blocks(self):
        driver, _, selected = self.moving_revision(0., delay=14, distance=16., uninterrupted=True)
        job = next(job for job in driver.planner.submissions if job.request.goal_revision == 2)
        delivery_tick = next(tick for tick, delivered in driver.planner.deliveries if delivered is job)
        at_delivery = next(row for row in driver.rows if row['tick'] == delivery_tick)
        self.assertGreater(at_delivery['before'].position[2] - job.candidate.path[1].position[2], 2.)
        self.assertTrue(selected[0]['movement'].sprint)

    def test_stop_goal_same_support_uses_ground_handoff(self):
        driver = self.driver(delays=(14, 3), sprint=True)
        driver.start(flat_goal((.5, 64., 24.5)))
        driver.tick()
        z = driver.state.position[2]
        goal = flat_goal((.5, 64., z + .333), radius=.25)
        self.assertTrue(driver.revise(goal))
        with patch.object(driver.session, '_activate_ground_direct_route',
                          wraps=driver.session._activate_ground_direct_route) as ground:
            self.assert_reaches(driver, goal)
        self.assertTrue(ground.called, 'same-support result must use current-body ground admission')
        self.assertLessEqual(math.hypot(driver.state.velocity_blocks_per_tick[0],
                                       driver.state.velocity_blocks_per_tick[2]) * 20,
                             goal.maximum_terminal_speed_blocks_per_second)

    def test_upward_knockback_delayed_five_ticks(self):
        driver = self.driver(delays=(5,), default_delay=5)
        driver.impulse((0., .4, .4))
        goal = flat_goal((.5, 64., 18.5))
        driver.start(goal)
        self.assert_reaches(driver, goal)
        self.assertTrue(any(not row['after'].on_ground for row in driver.rows))
        self.assertTrue(any(row['before'].on_ground and row['movement'].forward
            and row['proposal'].route_control is not None for row in driver.rows))
        self.assertTrue(all(job.ready_tick-job.submitted_tick == 5
                            for job in driver.planner.submissions))

    def test_revised_goal_replans_when_observed_body_has_left_request_support(self):
        driver = self.driver(delays=(14, 3), default_delay=3, sprint=True)
        driver.start(flat_goal((.5, 64., 24.5)))
        driver.tick()
        x, y, z = driver.state.position
        goal = flat_goal((x, y, z + .333), radius=.25)
        self.assertTrue(driver.revise(goal))
        original = driver.session._request
        # The next observation includes displacement after request intake,
        # before that request has admitted a controller from the old support.
        driver.state = replace(driver.state, position=(x, y, z + 1.1),
                               velocity_blocks_per_tick=(0., 0., .4))
        driver._ingest()
        with patch.object(driver.session, '_reissue_request_from_current',
                          wraps=driver.session._reissue_request_from_current) as reissue:
            self.assert_reaches(driver, goal)
        if original.start == original.goal:
            self.assertTrue(any(call.args[1] == 'local_goal_body_left_support'
                                for call in reissue.call_args_list))
        successors = [job for job in driver.planner.submissions[1:]
                      if job.request.start != original.start]
        self.assertTrue(successors, 'must plan from the new support after displacement')
        successor = successors[0]
        row = next(row for row in driver.rows if row['tick'] == successor.submitted_tick)
        self.assertEqual(successor.request.start.column_z, math.floor(row['before'].position[2]))
        self.assertEqual(successor.request.goal, original.goal)
        self.assertTrue(all(job.ready_tick - job.submitted_tick == 3
                            for job in successors))

    def waiting_for_connection_replan(self):
        # T182 now connects this body; keep covering the path used when it cannot.
        fallback = patch("mc2p.motion_nav.route_docking.select_connection_fallback_entry",
                         return_value=None)
        fallback.start()
        self.addCleanup(fallback.stop)
        driver = self.driver(delays=(0, 5), default_delay=5, sprint=True)
        driver.start(flat_goal((.5, 64., 24.5)))
        driver.advance(4)
        goal = flat_goal((.5, 64., driver.state.position[2] - 16.))
        self.assertTrue(driver.revise(goal))
        for _ in range(20):
            driver.tick()
            self.assert_not_failed(driver)
            stop = driver.session._handoff.stop_request
            if stop is not None and stop.destination is HandoffDestination.REPLAN:
                return driver
        self.fail('connection rejection must request REPLAN before terminal failure')

    def test_cancel_while_waiting_for_replan_keeps_cancel_destination(self):
        driver = self.waiting_for_connection_replan()
        driver.session.cancel('test_cancel_during_connection_replan')
        for _ in range(80):
            driver.tick()
            if driver.session.report.terminal:
                break
        self.assertIs(driver.session.report.state, NavigationSessionState.CANCELLED)
        submissions = len(driver.planner.submissions)
        driver.advance(15)
        self.assertIs(driver.session.report.state, NavigationSessionState.CANCELLED)
        self.assertEqual(len(driver.planner.submissions), submissions)

    def test_new_revision_while_waiting_for_replan_owns_eventual_inputs(self):
        driver = self.waiting_for_connection_replan()
        revision_start = len(driver.rows)
        goal = flat_goal((driver.state.position[0] + 16., 64., driver.state.position[2]))
        self.assertTrue(driver.revise(goal))
        self.assert_reaches(driver, goal)
        rows = driver.rows[revision_start:]
        self.assertFalse(any(row['proposal'].route_control is not None
            and row['proposal'].route_control.route.goal_revision == 2
            and row['movement'].forward for row in rows))
        self.assertTrue(any(row['proposal'].route_control is not None
            and row['proposal'].route_control.route.goal_revision == 3
            and row['movement'].forward for row in rows))

    def test_world_switch_while_waiting_for_replan_retires_old_work(self):
        driver = self.waiting_for_connection_replan()
        old_world = driver.frame.session
        frame = driver.session.ingest(replace(valid_snapshot_v3(sequence=driver.sequence+1),
                                              episode_id='d148-new-world'))
        self.assertNotEqual(frame.session, old_world)
        self.assertIs(driver.session.report.state, NavigationSessionState.FAILED)
        self.assertEqual(driver.session.report.reason, 'world_session_changed')
        # Deliver every delayed old-world result through the real coordinator.
        # No physics step is possible in the new, still unknown world.
        anchor = replace(driver.anchor, session=frame.session,
                         observation_sequence_id=frame.body.sequence_id,
                         physics_state=replace(driver.state, session=frame.session))
        for _ in range(15):
            driver.planner.begin_propose()
            proposal = driver.session.propose(frame, anchor, 2_000_000_000,
                                             input_ledger=driver.ledger)
            self.assertIs(proposal.report.state, NavigationSessionState.FAILED)
            self.assertIsNone(proposal.route_control)

    def test_three_goal_revisions_while_capacity_is_full(self):
        driver = self.driver(delays=(14, 14, 0), direct_first=True, keep_active=True)
        driver.start(flat_goal((.5, 64., 18.5)))
        driver.tick()
        self.assertTrue(driver.revise(flat_goal(driver.state.position)))
        driver.tick()
        self.assertTrue(driver.revise(flat_goal((.5, 64., 20.5))))
        driver.tick()
        last = flat_goal((.5, 64., 24.5))
        driver.advance(3, revisions={3: flat_goal(driver.state.position),
            4: flat_goal((.5, 64., 22.5)), 5: last})
        for _ in range(240):
            driver.tick()
            self.assert_not_failed(driver)
            if driver.session.report.reason == 'goal_state_satisfied':
                break
        self.assert_in_goal(driver, last)
        self.assertEqual(driver.revision, 6)
        self.assertTrue(any(job.request.goal_revision == 6 for job in driver.planner.submissions))
        self.assertTrue(any(row['proposal'].route_control is not None
            and row['proposal'].route_control.route.goal_revision == 6
            and row['movement'].forward for row in driver.rows))

    def test_satisfied_goal_replans_after_horizontal_knockback(self):
        driver = self.driver(keep_active=True)
        goal = flat_goal((.5, 64., 10.5))
        driver.start(goal)
        for _ in range(120):
            driver.tick()
            if driver.session.report.reason == 'goal_state_satisfied':
                break
        self.assertEqual(driver.session.report.reason, 'goal_state_satisfied')
        driver.advance(10)
        driver.impulse((0., 0., .4))
        driver.advance(100)
        self.assert_not_failed(driver)
        self.assertEqual(driver.session.report.reason, 'goal_state_satisfied')
        self.assert_in_goal(driver, goal)


class DelayedPlannerFacilityTests(unittest.TestCase):
    def test_fourteen_ticks_of_delivery_delay_and_repeated_polls(self):
        driver = FlatSessionDriver(delays=(14,))
        self.addCleanup(driver.close)
        driver.start(flat_goal((.5, 64., 18.5)))
        driver.tick()
        self.assertEqual(len(driver.planner.submissions), 1)
        job = driver.planner.submissions[0]
        self.assertEqual(job.ready_tick-job.submitted_tick, 14)
        for _ in range(20):
            self.assertEqual(driver.planner.poll_available(), ())
        self.assertEqual(driver.planner.tick, 0)
        driver.advance(13)
        self.assertEqual(driver.planner.deliveries, [])
        driver.tick()
        self.assertEqual([(tick, item.request.request_id)
            for tick, item in driver.planner.deliveries], [(14, job.request.request_id)])
        self.assertGreater(driver.state.position[2], .5)


if __name__ == '__main__':
    unittest.main()
