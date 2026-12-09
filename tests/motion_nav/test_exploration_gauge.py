"""The exploration gauge's metric definitions, independent of navigator behavior."""
import math
import unittest

from scripts.exploration_gauge import compute_metrics


class NeedWaitMetricsTests(unittest.TestCase):
    def test_submitted_strict_motion_or_live_approach_counts_at_need_open(self):
        from types import SimpleNamespace
        from unittest.mock import patch
        from mc2p.motion_nav.fixed_route import SyncTakeoffApproachState
        from tests.sim.explore_runner import _strict_prefix_at_need

        walk = SimpleNamespace(kind_name='walk')
        jump = SimpleNamespace(kind_name='jump_up')
        executor = SimpleNamespace(
            state=SimpleNamespace(value='running'),
            current_verified_action_started=lambda: True,
            sync_takeoff_approach_state=lambda: SyncTakeoffApproachState.APPROACHING)
        route = SimpleNamespace(action_route=SimpleNamespace(actions=(walk, jump)))
        control = SimpleNamespace(route=route, executor=executor, action_index=1)
        with patch('tests.sim.explore_runner.action_spec', side_effect=lambda action: action):
            self.assertEqual(_strict_prefix_at_need(control, None), ('executing', 'jump_up'))
            executor.current_verified_action_started = lambda: False
            self.assertIsNone(_strict_prefix_at_need(control, None))
            control.action_index = 0
            self.assertEqual(_strict_prefix_at_need(control, None), ('approach', 'jump_up'))
            executor.sync_takeoff_approach_state = lambda: SyncTakeoffApproachState.STOPPED
            self.assertIsNone(_strict_prefix_at_need(control, None))

    def test_need_closes_at_correlated_dispatch_with_independent_starts(self):
        from scripts.exploration_gauge import compute_need_episodes

        events = [
            dict(kind='need', need_id='old', basis='legacy', started_ns=100,
                 session_id='sim', goal_revision=4, incumbent_route_id='old-route',
                 reason='no_executable_prefix'),
            dict(kind='need', need_id='new', basis='navigation', started_ns=110,
                 session_id='sim', goal_revision=4, incumbent_route_id='old-route',
                 reason='successor_needed'),
            dict(kind='takeover', session_id='sim', goal_revision=4, route_id='old-route',
                 control_sequence=12, dispatch_ns=115, confirmed_ns=118),
            dict(kind='takeover', session_id='other', goal_revision=5, route_id='unrelated',
                 control_sequence=13, dispatch_ns=120, confirmed_ns=125),
            dict(kind='offer', session_id='sim', goal_revision=5, route_id='candidate',
                 offered_ns=123),
            dict(kind='takeover', session_id='sim', goal_revision=4, route_id='next',
                 control_sequence=15, dispatch_ns=160, confirmed_ns=170,
                 last_dependency_observed_ns=130,
                 trigger_fact_observations=(('known_prefix_changed', 145),)),
        ]
        output = compute_need_episodes(events)
        old, = output['legacy']['delivered']
        new, = output['navigation']['delivered']
        self.assertEqual((old['end_to_end_ns'], new['end_to_end_ns']), (60, 50))
        self.assertEqual((old['compute_wait_ns'], new['compute_wait_ns']), (15, 15))
        self.assertEqual((old['control_sequence'], new['control_sequence']), (15, 15))

    def test_cancelled_or_unattributed_needs_stay_out_of_p95(self):
        from scripts.exploration_gauge import compute_need_episodes

        event = dict(kind='need', need_id='n', basis='navigation', started_ns=100,
                     session_id='sim', goal_revision=4, incumbent_route_id='old-route')
        revised = dict(kind='takeover', session_id='sim', goal_revision=5, route_id='next',
                       dispatch_ns=200, confirmed_ns=210, control_sequence=15)
        output = compute_need_episodes([event, revised, dict(
            kind='need_cancelled', basis='navigation', need_id='n', reason='goal_changed')])
        navigation = output['navigation']
        self.assertFalse(navigation['delivered'])
        self.assertIsNone(navigation['compute_p95_ms'])
        self.assertEqual(navigation['unfinished'][0]['end_reason'], 'goal_changed')

    def test_latency_buckets_use_executable_prefix_at_need_time(self):
        from scripts.exploration_gauge import compute_need_episodes

        def need(name, executable, revision):
            return dict(kind='need', basis='navigation', need_id=name, started_ns=100,
                        session_id='sim', goal_revision=revision,
                        incumbent_route_id='same-installed-route', has_executable_prefix=executable)

        def takeover(name, delay, revision):
            return dict(kind='takeover', need_id=name, session_id='sim', goal_revision=revision,
                        route_id='next', dispatch_ns=100 + delay, confirmed_ns=400, control_sequence=15)

        result = compute_need_episodes([
            need('usable', True, 3), need('exhausted', False, 4),
            takeover('usable', 25, 3), takeover('exhausted', 80, 4),
        ])['navigation']['by_executable_prefix']
        self.assertEqual(result['with_prefix']['compute_p95_ms'], 25 / 1_000_000)
        self.assertEqual(result['without_prefix']['compute_p95_ms'], 80 / 1_000_000)

    def test_missing_observation_for_a_delivered_search_trigger_stays_unfinished(self):
        from scripts.exploration_gauge import compute_need_episodes

        need = dict(kind='need', basis='navigation', need_id='n', started_ns=100,
                    session_id='sim', goal_revision=4, incumbent_route_id='old-route')
        takeover = dict(kind='takeover', session_id='sim', goal_revision=4, route_id='next',
                        dispatch_ns=160, confirmed_ns=170, control_sequence=15,
                        trigger_fact_observations=(('known_prefix_changed', None),))
        navigation = compute_need_episodes([need, takeover])['navigation']
        self.assertFalse(navigation['delivered'])
        self.assertEqual(navigation['unfinished'][0]['end_reason'], 'missing_fact_provenance')

    def test_last_dependency_splits_information_and_computation(self):
        from scripts.exploration_gauge import split_need_wait

        result = split_need_wait(100, 170, 150)
        self.assertEqual(result.compute_boundary_ns, 150)
        self.assertEqual(result.information_wait_ns, 50)
        self.assertEqual(result.compute_wait_ns, 20)
        self.assertEqual(result.end_to_end_ns, 70)

    def test_preexisting_or_absent_fact_places_boundary_at_need(self):
        from scripts.exploration_gauge import split_need_wait

        for fact in (None, 80, 100):
            with self.subTest(last_dependency_ns=fact):
                result = split_need_wait(100, 170, fact)
                self.assertEqual(result.compute_boundary_ns, 100)
                self.assertEqual(result.information_wait_ns, 0)
                self.assertEqual(result.compute_wait_ns, 70)
                self.assertEqual(result.end_to_end_ns, 70)

    def test_fact_cannot_be_observed_after_executable_input(self):
        from scripts.exploration_gauge import split_need_wait

        with self.assertRaises(ValueError):
            split_need_wait(100, 170, 180)
        with self.assertRaises(ValueError):
            split_need_wait(100, 99, None)

    def test_facts_triggering_the_delivered_search_advance_the_boundary(self):
        from scripts.exploration_gauge import split_need_wait

        result = split_need_wait(100, 170, 120, trigger_fact_observations=(
            ('synthetic_dependency_changed', 152), ('synthetic_dependency_changed', 150),
            ('short_prefix', 169), ('body_displaced', 168), ('suffix_changed_inflight', 167),
        ))
        self.assertEqual(result, (152, 52, 18, 70))

    def test_need_and_route_dependency_can_be_later_than_the_trigger(self):
        from scripts.exploration_gauge import split_need_wait

        observed = (('missing_information_known', 99),)
        self.assertEqual(split_need_wait(100, 170, None, trigger_fact_observations=observed),
                         (100, 0, 70, 70))
        self.assertEqual(split_need_wait(100, 170, 155, trigger_fact_observations=observed),
                         (155, 55, 15, 70))
        with self.assertRaises(ValueError):
            split_need_wait(100, 170, 155,
                            trigger_fact_observations=(('scope_facts_changed', 171),))

    def test_nonterminal_braking_requires_a_sampled_route_command(self):
        start, goal = (0., 64., 0.), (5., 64., 0.)
        rows = [
            dict(movement_tick=1, position=(.2, 64., 0.), route_id=None,
                 session_reason='goal_braking', applied_route_input=None),
            dict(movement_tick=2, position=(.3, 64., 0.), route_id=None,
                 applied_route_input=dict(braking=True, destination=False)),
            dict(movement_tick=3, position=(4.9, 64., 0.), route_id=None,
                 applied_route_input=dict(braking=True, destination=True)),
            dict(movement_tick=4, position=goal, route_id=None,
                 applied_route_input=dict(braking=False, destination=True)),
        ]
        result = compute_metrics(rows, start, goal, 4)
        self.assertEqual(result['nonterminal_braking_frames'], 1)
        self.assertEqual(result['nonterminal_braking_tick_ids'], [2])


class ExplorationGaugeFixtureTests(unittest.TestCase):
    def test_fabric_scenes_match_actual_fixture(self):
        from scripts.exploration_fabric_cli import SCENE_NAMES
        from scripts.exploration_fabric_runtime import build_fixture
        from scripts.exploration_gauge import load_scene
        for name in SCENE_NAMES:
            if name == 'far-corridor-60':
                continue  # Not in the gauge's 28-scene catalog.
            with self.subTest(scene=name):
                expected = build_fixture(name, offset=(0, 0, 0))
                scene, start, goal, yaw, *_ = load_scene(name)
                self.assertEqual(scene, expected.scene)
                self.assertEqual((start, goal, yaw),
                                 (expected.start, expected.goal, expected.yaw_degrees))

    def test_extra_scene_uses_fabric_floor_padding(self):
        from scripts.exploration_gauge import _replay_modules, load_scene, scene_catalog
        legacy, _ = _replay_modules()
        for name in ('maze_07', 'maze_08', 'maze_09'):
            with self.subTest(scene=name):
                _, path = scene_catalog()[name]
                _, source, start, goal, _ = legacy.load_maze(path)
                scene, actual_start, actual_goal, *_ = load_scene(name)
                (x0, x1), (y0, y1), (z0, z1) = source.volume
                self.assertEqual(scene.volume,
                                 ((x0-16, x1+16), (y0-2, y1+8), (z0-16, z1+16)))
                self.assertEqual((actual_start, actual_goal), (start, goal))
                for x in (x0-16, x1+16):
                    for z in (z0-16, z1+16):
                        for y in range(y0-2, y0+1):
                            self.assertEqual(scene.solids[x, y, z], 'minecraft:stone')

    def test_runners_preserve_finished_floor(self):
        from tests.sim.backend import Scene
        from tests.sim.explore_runner import run_exploration
        from tests.sim.runner import Scenario, run
        scene = Scene({(0, 63, 0): 'minecraft:stone'}, ((0, 0), (61, 68), (0, 0)))
        class Captured(Exception):
            pass
        test_case = self
        def capture(backend, clock, actual, *args, **kwargs):
            test_case.assertEqual(actual, scene)
            raise Captured
        class CaptureBackend:
            __init__ = capture
        for call in (
                lambda: run_exploration(scene, (.5, 64., .5), (1.5, 64., .5),
                                        backend_factory=CaptureBackend, add_floor=False),
                lambda: run(Scenario('floor', scene, (.5, 64., .5), (1.5, 64., .5)),
                            backend_factory=CaptureBackend, add_floor=False)):
            with self.assertRaises(Captured):
                call()


def trajectory(displacements, inputs=None, **overrides):
    x = 0.
    rows = []
    for i, delta in enumerate(displacements, 1):
        x += delta
        row = dict(movement_tick=i, position=(x, 1., 0.),
                   sampled_input=dict(forward=1. if inputs is None else inputs[i - 1],
                                      strafe=0., sprint=i % 2 == 0),
                   yaw_radians=-math.pi / 2, horizontal_collision=False,
                   damage=0., route_id=None, route_second_point=None,
                   resolved_exploration=False, driver_tick_ns=i * 1_000_000)
        row.update(overrides)
        rows.append(row)
    return rows


class ExplorationGaugeMetricsTests(unittest.TestCase):
    def metrics(self, rows, arrival=None, **kwargs):
        return compute_metrics(rows, (0., 1., 0.), (10., 1., 0.), arrival, **kwargs)

    def test_product_metrics_share_fabric_displacement_and_detect_stuck_episodes(self):
        from scripts.exploration_gauge import compute_product_metrics

        rows = trajectory([.25, .09, .09, .09, .25] + [0.] * 91,
                          exploration_state='exploring', search_pending=False,
                          planning_in_progress=False, navigation_goal_revision=1)
        rows[45]['navigation_goal_revision'] = 2
        for row in rows[46:]:
            row['navigation_goal_revision'] = 2
        rows[-1]['search_pending'] = True
        result = compute_product_metrics(rows, (0., 1., 0.), (1., 1., 0.), None)
        self.assertAlmostEqual(result['sprint_ratio'], 2 / 96)
        self.assertEqual(result['slow_segments']['count'], 1)
        self.assertEqual(result['stuck']['count'], 2)
        self.assertEqual(result['stuck']['longest'], 49)
        self.assertEqual(result['direction_reversals'], 0)
        self.assertEqual(result['head_walk_angle_median_degrees'], 0.)

    def test_stop_go_split_keeps_original_qualified_ticks_across_action_boundary(self):
        from scripts.exploration_gauge import compute_product_metrics

        rows = trajectory([.25, .09, .09, .09, .09, .25, .09, .09, .25],
                          strict_execution=None)
        for row in rows[3:5]:
            row['strict_execution'] = 'controlled_drop'
        result = compute_product_metrics(rows, (0., 1., 0.), (2., 1., 0.), None)
        self.assertEqual(result['slow_segments']['ticks'], 4)
        self.assertEqual(result['slow_segments_strict']['segments'],
                         [dict(start_tick=4, end_tick=5, ticks=2)])
        self.assertEqual(result['slow_segments_outside_strict']['segments'],
                         [dict(start_tick=2, end_tick=3, ticks=2)])

    def test_position_distance_arrival_submission_prefix_and_damage(self):
        rows = trajectory([.2, .3, .4, 2.])
        rows[1].update(horizontal_collision=True, damage=1.)
        rows[2]['damage'] = 1.5
        rows[3]['damage'] = 2.
        result = self.metrics(rows, 3, submissions=[
            dict(purpose='exploration', accepted=True),
            dict(purpose='segment', accepted=True),
            dict(purpose='final', accepted=True),
            dict(purpose='exploration', accepted=False)], prefix_events=[{}, {}])
        self.assertEqual(result['arrival_tick'], 3)
        self.assertAlmostEqual(result['distance'], .9)
        self.assertAlmostEqual(result['distance_ratio'], .09)
        self.assertEqual(result['goal_submissions'], dict(exploration=1, segment=1, final=1))
        self.assertEqual(result['prefix_acceptances'], 2)
        self.assertEqual(result['collision_frames'], 1)
        # Damage covers the whole run, including release after physical arrival.
        self.assertEqual(result['damage'], 2.)
        self.assertAlmostEqual(result['sprint_ratio'], 1 / 3)

    def test_stalls_exclude_startup_and_arrival_and_require_two_ticks(self):
        rows = trajectory([0., 0., .1, .029, 0., .1, 0., .1, .03, 0., 0., 0.])
        result = self.metrics(rows, 11)
        self.assertEqual(result['stall_count'], 1)
        self.assertEqual(result['stall_ticks'], 2)
        self.assertEqual(result['stall_intervals'], [[4, 5]])

    def test_stop_go_uses_union_of_full_twelve_tick_windows(self):
        rows = trajectory([.01] * 15, [0., 1., 0., 1.] + [1.] * 11)
        result = self.metrics(rows)
        self.assertEqual(result['stop_go_ticks'], 13)
        self.assertEqual(result['stop_go_tick_ids'], list(range(1, 14)))
        self.assertEqual(self.metrics(trajectory([.1] * 12, [0., 1., 0., 1.] + [1.] * 8))['stop_go_ticks'], 0)

    def test_route_backtracking_first_appearance_and_strict_thresholds(self):
        rows = trajectory([.1, .1, .1, .1, .1])
        rows[2].update(route_id='a', route_second_point=(-1., 1., 0.))
        rows[3].update(route_id='a', route_second_point=(-1., 1., 0.))
        rows[4].update(route_id='b', route_second_point=(1., 1., 0.))
        self.assertEqual(self.metrics(rows)['route_backtracks'], 1)
        rows[2]['route_second_point'] = None
        result = self.metrics(rows)
        self.assertIsNone(result['route_backtracks'])
        self.assertIn('route_backtracks', result['insufficient_evidence'])

    def test_resolved_exploration_counts_position_deltas_and_stationary_ticks(self):
        rows = trajectory([.1, .2, 0., .4])
        rows[1]['resolved_exploration'] = True
        rows[2]['resolved_exploration'] = True
        result = self.metrics(rows)
        self.assertAlmostEqual(result['resolved_exploration_distance'], .2)
        self.assertEqual(result['resolved_exploration_ticks'], 2)

    def test_turn_window_uses_five_ticks_and_union_without_double_counting(self):
        rows = trajectory([.1] * 12)
        # East through tick 6, north from tick 7. 5-tick lookback marks 7..11.
        for i in range(6, 12):
            rows[i]['position'] = (.6, 1., (i - 5) * .1)
            rows[i]['yaw_radians'] = 0.
        result = self.metrics(rows)
        self.assertEqual(result['turn_window_tick_ids'], list(range(4, 13)))
        self.assertAlmostEqual(result['turn_window_time_deficit_ticks'], 0.)
        # One slower step in that window: P90 remains .1 blocks/tick.
        for i in range(8, 12):
            rows[i]['position'] = (.6, 1., (i - 5) * .1 - .05)
        result = self.metrics(rows)
        self.assertAlmostEqual(result['turn_window_time_deficit_ticks'], .5)

    def test_turn_deficit_keeps_negative_contributions_above_p90(self):
        rows = trajectory([.1] * 12)
        for i in range(6, 12):
            rows[i]['position'] = (.6, 1., (i - 5) * .1)
        rows[-1]['position'] = (.6, 1., .7)
        result = self.metrics(rows)
        self.assertAlmostEqual(result['turn_window_time_deficit_ticks'], -1.)

    def test_route_displacement_threshold_is_inclusive_cosine_threshold_is_strict(self):
        rows = trajectory([.04, .04, .04])
        rows[1].update(route_id='a', route_second_point=(-1., 1., 0.))
        self.assertEqual(self.metrics(rows)['route_backtracks'], 1)
        rows[1]['route_second_point'] = (.08 - .5, 1., math.sqrt(.75))
        self.assertEqual(self.metrics(rows)['route_backtracks'], 0)
        rows = trajectory([.039, .04])
        rows[1].update(route_id='a', route_second_point=(-1., 1., 0.))
        self.assertEqual(self.metrics(rows)['route_backtracks'], 0)

    def test_stop_go_one_block_threshold_is_strict(self):
        rows = trajectory([1 / 12] * 12, [0., 1., 0., 1.] + [1.] * 8)
        self.assertEqual(self.metrics(rows)['stop_go_ticks'], 0)

    def test_turn_angle_threshold_is_strict(self):
        rows = trajectory([.1] * 8)
        rows[-1]['position'] = (.7 + .1 * math.cos(math.pi / 6), 1., .05)
        self.assertEqual(self.metrics(rows)['turn_window_ticks'], 0)

    def test_yaw_uses_minecraft_forward_and_percentiles_use_linear_interpolation(self):
        rows = trajectory([.1] * 3)
        rows[0]['yaw_radians'] = -math.pi / 2
        rows[1]['yaw_radians'] = 0.
        rows[2]['yaw_radians'] = math.pi / 2
        result = self.metrics(rows, measure_main_thread=True)
        self.assertAlmostEqual(result['head_movement_angle_median_degrees'], 90.)
        self.assertAlmostEqual(result['head_movement_angle_p90_degrees'], 162.)
        self.assertEqual(result['main_thread_ms'], dict(p50=2., p95=2.9, maximum=3.))

    def test_missing_evidence_is_null_and_stationary_trace_has_no_speed_reference(self):
        rows = trajectory([0., 0.])
        del rows[0]['damage']
        del rows[0]['resolved_exploration']
        result = self.metrics(rows)
        self.assertIsNone(result['damage'])
        self.assertIsNone(result['resolved_exploration_distance'])
        self.assertIsNone(result['sprint_ratio'])
        self.assertIsNone(result['turn_window_time_deficit_ticks'])


class ExplorationGaugeIntegrationTests(unittest.TestCase):
    def test_known_default_covers_dead_end_detour(self):
        from scripts.exploration_gauge import run_case
        result = run_case(group=3, scene_name='dead-end')
        self.assertEqual(result['result'], 'arrived')
        self.assertEqual(result['planning_margin_cells'], 64)
        self.assertEqual(result['navigation_config']['planning_margin_cells'], 64)
        self.assertEqual(result['navigation_config']['coordinator_planning_margin_cells'], 64)

    def test_known_margin_one_recovers_the_dead_end_detour(self):
        from scripts.exploration_gauge import run_case
        result = run_case(group=4, scene_name='dead-end', known_planning_margin=1)
        self.assertEqual(result['result'], 'arrived')
        self.assertIsNotNone(result['arrival_tick'])
        self.assertEqual(result['planning_margin_cells'], 1)

    def test_corner_group_one_runs_real_exploration(self):
        from scripts.exploration_gauge import run_case
        result = run_case(group=1, scene_name='corner', repeat=0, output=None, overrides=())
        self.assertEqual(result['result'], 'arrived')
        self.assertIsNotNone(result['arrival_tick'])
        self.assertGreater(result['distance'], 0.)
        self.assertEqual(sum(result['goal_submissions'].values()), 0)
        self.assertGreater(result['advice_versions'], 1)
        self.assertFalse(result['insufficient_evidence'])
        self.assertEqual(result['planning_margin_cells'], 1)
        self.assertGreater(result['route_takeover_count'], 1)
        self.assertEqual(result['nonterminal_braking_frames'],
                         len(result['nonterminal_braking_tick_ids']))
        delivered = result['need_timing']['navigation']['delivered']
        self.assertTrue(delivered)
        self.assertEqual(delivered[0]['reason'], 'no_executable_prefix')
        self.assertTrue(all(row['dispatch_ns'] < row['confirmed_ns'] for row in delivered))


if __name__ == '__main__':
    unittest.main()
