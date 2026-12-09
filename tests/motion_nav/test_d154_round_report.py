"""D154 round metrics on small, inspectable movement trajectories."""
import math
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

from scripts import d154_round_report as report


def rows_for(vectors, *, first_tick=1, start=(0., 1., 0.), sprint=False):
    position = list(start)
    rows = []
    for tick, (dx, dz) in enumerate(vectors, first_tick):
        position[0] += dx
        position[2] += dz
        rows.append(dict(movement_tick=tick, loop_tick=tick, position=tuple(position),
                         body_route_control_tick=tick - 1,
                         displacement=math.hypot(dx, dz),
                         sampled_input=dict(forward=1., strafe=0., sprint=sprint),
                         yaw_radians=-math.pi / 2, pitch_radians=0.,
                         horizontal_collision=False, damage=0., route_id=None,
                         route_second_point=None, resolved_exploration=False))
    return rows


def state(tick, **kwargs):
    value = dict(movement_tick=tick, position=(0., 1., 0.), velocity=(1., 0., 0.),
                 body_route=None, suggested_route=None, controller={}, successor=None,
                 planning=False, missing=[], admissions=[], sprint_decisions=[])
    value.update(kwargs)
    return value


def gate(tick, point, identity=1, **kwargs):
    value = dict(tick=tick, type='放下', point=point, gate_id=identity,
                 body_position=(0., 1., 0.), has_previous=identity > 1)
    value.update(kwargs)
    return value


class GeometryTests(unittest.TestCase):
    def test_polyline_progress_projects_to_local_leg(self):
        progress, lateral, length = report.project_progress(
            (3., 1., 1.), [(0., 1., 0.), (4., 1., 0.), (4., 1., 4.)])
        self.assertAlmostEqual(progress, 3.)
        self.assertAlmostEqual(lateral, 1.)
        self.assertAlmostEqual(length, 8.)

    def test_angle_zero_vector_has_no_direction(self):
        self.assertIsNone(report.angle_degrees((0., 0.), (1., 0.)))
        self.assertAlmostEqual(report.angle_degrees((1., 0.), (0., 1.)), 90.)


class CheckpointTests(unittest.TestCase):
    def test_equal_progress_is_behind_and_angle_is_reported(self):
        states = [state(4, position=(3., 1., 0.),
                        suggested_route=dict(points=[(0., 1., 0.), (8., 1., 0.)]))]
        result = report.checkpoint_diagnostics([
            gate(4, (3., 1., 0.), body_position=(3., 1., 0.))], states)
        self.assertEqual(result['behind'], 1)
        self.assertEqual(result['necessary_turns'], 0)

    def test_suggested_route_reversal_is_separately_necessary(self):
        states = [state(4, position=(3., 1., 0.),
                        suggested_route=dict(points=[(3., 1., 0.), (-5., 1., 0.)]))]
        result = report.checkpoint_diagnostics([gate(4, (-1., 1., 0.))], states)
        self.assertEqual(result['behind'], 0)
        self.assertEqual(result['necessary_turns'], 1)

    def test_forward_checkpoint_is_clear(self):
        states = [state(4, position=(3., 1., 0.),
                        suggested_route=dict(points=[(0., 1., 0.), (8., 1., 0.)]))]
        self.assertEqual(report.checkpoint_diagnostics([gate(4, (5., 1., 0.))], states)['behind'], 0)


class ReverseStartTests(unittest.TestCase):
    def reverse_trace(self, reverse_distance):
        rows = rows_for([(.2, 0.), (.2, 0.), (-reverse_distance, 0.)] + [(0., 0.)] * 9)
        states = [state(tick, position=(.4, 1., 0.),
                        body_route=dict(route_id='old' if tick < 2 else 'new',
                                        points=[(.4, 1., 0.), (-2., 1., 0.)]),
                        suggested_route=dict(points=[(.4, 1., 0.), (3., 1., 0.)]))
                  for tick in range(len(rows))]
        states[0]['velocity'] = (0., 0., 0.)
        return rows, states

    def test_reverse_displacement_point_three_is_inclusive(self):
        rows, states = self.reverse_trace(.3)
        self.assertEqual(report.reverse_starts(rows, states, (0., 1., 0.))['count'], 1)
        rows, states = self.reverse_trace(.299)
        self.assertEqual(report.reverse_starts(rows, states, (0., 1., 0.))['count'], 0)

    def test_suggested_reverse_separates_necessary_turn(self):
        rows, states = self.reverse_trace(.3)
        for entry in states:
            entry['suggested_route'] = dict(points=[(.4, 1., 0.), (-3., 1., 0.)])
        result = report.reverse_starts(rows, states, (0., 1., 0.))
        self.assertEqual(result['necessary_count'], 1)

    def test_reverse_window_contains_exactly_first_ten_movement_ticks(self):
        _, states = self.reverse_trace(.3)
        states.append(state(12, body_route=dict(route_id='new', points=[])))
        included = rows_for([(.2, 0.), (.2, 0.)] + [(0., 0.)] * 9 + [(-.3, 0.)])
        excluded = rows_for([(.2, 0.), (.2, 0.)] + [(0., 0.)] * 10 + [(-.3, 0.)])
        self.assertEqual(report.reverse_starts(included, states, (0., 1., 0.))['count'], 1)
        self.assertEqual(report.reverse_starts(excluded, states, (0., 1., 0.))['count'], 0)


class HandoffTests(unittest.TestCase):
    def test_full_view_air_preserves_off_submission_handoffs(self):
        rows = [dict(movement_tick=tick, displacement=.05) for tick in range(1, 31)]
        submissions = [dict(tick=5, accepted=True, is_final_goal=False, revision=1),
                       dict(tick=15, accepted=True, is_final_goal=False, revision=2)]
        baseline = report.handoff_metrics(rows, [], submissions, 'off')
        full_view = report.handoff_metrics(rows, [], submissions, 'off+full-view-air')
        self.assertGreater(baseline['count'], 0)
        self.assertGreater(baseline['low_ticks'], 0)
        self.assertEqual(full_view, baseline)

    def test_overlapping_windows_are_union_and_speed_uses_displacement(self):
        rows = rows_for([(.1, 0.)] * 40)
        for row in rows:
            row['horizontal_speed'] = 100.
        events = [gate(15, (2., 1., 0.), 2), gate(20, (3., 1., 0.), 3)]
        result = report.handoff_metrics(rows, events, [], 'S8L4', sprint_speed=5.)
        self.assertEqual(result['low_tick_ids'], list(range(5, 31)))
        self.assertEqual(result['low_ticks'], 26)
        self.assertEqual(result['low_episodes'], 1)

    def test_off_omits_initial_submission_and_final_goal(self):
        rows = rows_for([(.1, 0.)] * 40)
        submissions = [dict(tick=2, accepted=True, is_final_goal=False),
                       dict(tick=15, accepted=True, is_final_goal=False),
                       dict(tick=35, accepted=True, is_final_goal=True)]
        result = report.handoff_metrics(rows, [], submissions, 'off', sprint_speed=5.)
        self.assertEqual(result['low_tick_ids'], list(range(5, 26)))

    def test_speed_threshold_is_strict(self):
        rows = rows_for([(.15, 0.)] * 20)
        result = report.handoff_metrics(rows, [gate(10, (2., 1., 0.), 2)], [],
                                        'S8L4', sprint_speed=5.)
        self.assertEqual(result['low_ticks'], 0)


class SlowdownTests(unittest.TestCase):
    def ready_successor(self, **updates):
        evidence = dict(measured=True, tick=11, incumbent_route_id='old', route_id='new',
                        validation='continue', validation_sequence=41,
                        observation_sequence=41, progress_validation='continue',
                        mode_readiness='ready', proposal_submit_input=True,
                        proposal_state='running', proposal_reason='tracking_fixed_route',
                        proposal_matches_successor=True,
                        runtime_selected=True, runtime_movement_matches=True,
                        executable=True)
        evidence.update(updates)
        return evidence

    def test_successor_readiness_requires_validation_mode_and_runtime_selection(self):
        value = state(11, body_route=dict(route_id='old'), endpoint_limited=True,
                      successor_readiness=self.ready_successor())
        self.assertEqual(report.classify_slowdown(value)['category'], 'd')
        for update in (dict(validation='stop'), dict(validation_sequence=40),
                       dict(progress_validation='stop'), dict(mode_readiness='pending'),
                       dict(proposal_reason='ground_mode_confirmation_pending'),
                       dict(proposal_submit_input=False), dict(proposal_state='blocked'),
                       dict(proposal_matches_successor=False), dict(runtime_selected=False),
                       dict(runtime_movement_matches=False), dict(tick=12)):
            with self.subTest(update=update):
                value['successor_readiness'] = self.ready_successor(**update)
                self.assertNotEqual(report.classify_slowdown(value)['category'], 'd')

    def test_pending_or_bare_executable_flag_is_not_ready_evidence(self):
        value = state(11, body_route=dict(route_id='old'), endpoint_limited=True,
                      successor=dict(route_id='new', executable=True))
        self.assertNotEqual(report.classify_slowdown(value)['category'], 'd')

    def test_ready_takeover_frame_counts_but_later_successor_braking_does_not(self):
        value = state(11, body_route=dict(route_id='new'), endpoint_limited=False,
                      successor_readiness=self.ready_successor())
        self.assertEqual(report.classify_slowdown(value)['category'], 'd')
        value['movement_tick'] = 12
        value['endpoint_limited'] = True
        self.assertNotEqual(report.classify_slowdown(value)['category'], 'd')

    def test_handoff_d_evidence_survives_owner_alignment_without_misattribution(self):
        rows = rows_for([(.1, 0.)] * 12)
        rows[11]['body_route_snapshot'] = dict(route_id='new')
        samples = [state(11, body_route=dict(route_id='old'),
                         successor=dict(route_id='new'),
                         successor_readiness=self.ready_successor(),
                         successor_controller=dict(reason='goal_braking'))]
        prepared = report._prepare_states(dict(raw_rows=rows, captured=samples,
                                              start=(0., 1., 0.)))
        self.assertEqual(prepared[0]['successor_readiness']['route_id'], 'new')
        self.assertEqual(report.classify_slowdown(prepared[0])['category'], 'd')

    def test_d_interval_ends_when_successor_later_brakes_without_new_ready(self):
        rows = rows_for([(.2,0.)] * 10 + [(.1,0.)] * 3)
        samples = [state(10,body_route=dict(route_id='new'),endpoint_limited=True,
                         successor_readiness=self.ready_successor(tick=10)),
                   state(11,body_route=dict(route_id='new'),endpoint_limited=True),
                   state(12,body_route=dict(route_id='new'),endpoint_limited=True)]
        result = report.slowdown_intervals(rows,samples,(0.,1.,0.),13)
        self.assertEqual(result['categories']['d'],dict(count=1,ticks=1))
        self.assertEqual(result['tick_categories'],{11:'d',12:'h',13:'h'})

    def test_d_can_start_inside_existing_low_interval_without_claiming_its_tail(self):
        rows = rows_for([(.2,0.)] * 10 + [(.1,0.)] * 3)
        samples = [state(10,body_route=dict(route_id='old'),endpoint_limited=True),
                   state(11,body_route=dict(route_id='new'),endpoint_limited=True,
                         successor_readiness=self.ready_successor(tick=11)),
                   state(12,body_route=dict(route_id='new'),endpoint_limited=True)]
        result = report.slowdown_intervals(rows,samples,(0.,1.,0.),13)
        self.assertEqual(result['categories']['d'],dict(count=1,ticks=1))
        self.assertEqual(result['tick_categories'],{11:'h',12:'d',13:'h'})

    def test_unknown_missing_cell_and_known_proof_rejection_differ(self):
        admission = dict(status='needs_information', reason='proof',
                         missing=[dict(position=(2, 1, 0), knowledge='unknown')])
        unknown = state(11, admissions=[admission], missing=admission['missing'],
                        endpoint_limited=True)
        self.assertEqual(report.classify_slowdown(unknown)['category'], 'a')
        admission['missing'][0]['knowledge'] = 'air'
        self.assertEqual(report.classify_slowdown(unknown)['category'], 'c')

    def test_running_planning_ready_successor_and_turn_have_distinct_categories(self):
        self.assertEqual(report.classify_slowdown(
            state(11, planning=True, endpoint_limited=True))['category'], 'b')
        self.assertEqual(report.classify_slowdown(
            state(11, body_route=dict(route_id='old'),
                  successor_readiness=self.ready_successor(),
                  endpoint_limited=True))['category'], 'd')
        self.assertEqual(report.classify_slowdown(
            state(11, controller=dict(phase='turning', remaining=8., braking_distance=1.)))['category'], 'e')

    def test_reverse_switch_and_unexplained_are_separate(self):
        self.assertEqual(report.classify_slowdown(state(11), backward=True)['category'], 'f')
        self.assertEqual(report.classify_slowdown(state(11), switching=True)['category'], 'g')
        self.assertEqual(report.classify_slowdown(state(11))['category'], 'h')

    def test_busy_planner_away_from_endpoint_does_not_establish_cause(self):
        value = state(11, planning=True,
                      controller=dict(remaining=8., braking_distance=1.))
        self.assertEqual(report.classify_slowdown(value)['category'], 'h')

    def test_exact_absolute_speed_threshold_is_excluded(self):
        rows = rows_for([(.13, 0.)] * 12)
        result = report.slowdown_intervals(rows, [], (0., 1., 0.), 12)
        self.assertEqual(result['intervals'], [])

    def test_ground_mode_confirmation_wait_has_explicit_switch_cause(self):
        value = state(11, controller=dict(reason='ground_mode_confirmation_pending'))
        self.assertEqual(report.classify_slowdown(value)['category'], 'g')
        value['controller']['reason'] = 'unrelated_confirmation_pending'
        self.assertEqual(report.classify_slowdown(value)['category'], 'h')

    def test_intervals_exclude_startup_and_terminal_ticks(self):
        rows = rows_for([(.1, 0.)] * 2 + [(.2, 0.)] * 8 + [(.1, 0.)] * 4 + [(.2, 0.)])
        states = [state(tick, planning=True) for tick in range(15)]
        result = report.slowdown_intervals(rows, states, (0., 1., 0.), 15,
                                           terminal_ticks=(14,))
        selected = result['intervals']
        self.assertEqual(len(selected), 1)
        self.assertEqual(selected[0]['start_tick'], 11)
        self.assertEqual(selected[0]['end_tick'], 13)


class ShapeTests(unittest.TestCase):
    def test_open_eight_neighbor_nonaxis_distance(self):
        rows = rows_for([(1., 0.), (1., 1.)])
        walkable = {(x, z) for x in range(-2, 5) for z in range(-2, 4)}
        result = report.motion_shape_metrics(rows, (0., 1., 0.), [], walkable)
        self.assertAlmostEqual(result['movement']['nonaxis_ratio'], math.sqrt(2) / (1 + math.sqrt(2)))
        walkable.remove((3, 2))
        result = report.motion_shape_metrics(rows, (0., 1., 0.), [], walkable)
        self.assertAlmostEqual(result['movement']['nonaxis_ratio'], 0.)

    def test_jitter_twenty_degrees_is_excluded_and_return_within_five_counts(self):
        def sample(degrees):
            angle = math.radians(degrees)
            return rows_for([(.2, 0.), (.2 * math.cos(angle), .2 * math.sin(angle)), (.2, 0.)])
        walkable = {(x, z) for x in range(-2, 3) for z in range(-2, 3)}
        exact = report.motion_shape_metrics(sample(20.), (0., 1., 0.), [], walkable)
        over = report.motion_shape_metrics(sample(21.), (0., 1., 0.), [], walkable)
        self.assertEqual(exact['jitter']['count'], 0)
        self.assertEqual(over['jitter']['count'], 1)

    def test_necessary_turn_ticks_and_settled_ticks_do_not_count_as_jitter(self):
        rows = rows_for([(.2, 0.), (0., .2), (.2, 0.), (0., 0.)])
        result = report.motion_shape_metrics(rows, (0., 1., 0.), [], set(),
                                              necessary_ticks=(2, 3))
        self.assertEqual(result['jitter']['count'], 0)

    def test_jitter_return_window_includes_fifth_tick_and_excludes_sixth(self):
        diagonal = (.2 * math.cos(math.radians(21)), .2 * math.sin(math.radians(21)))
        included = rows_for([(.2, 0.)] + [diagonal] * 5 + [(.2, 0.)])
        excluded = rows_for([(.2, 0.)] + [diagonal] * 6 + [(.2, 0.)])
        self.assertEqual(report.motion_shape_metrics(included, (0., 1., 0.), [], set())['jitter']['count'], 1)
        self.assertEqual(report.motion_shape_metrics(excluded, (0., 1., 0.), [], set())['jitter']['count'], 0)

    def test_jitter_return_can_be_smaller_than_twenty_degrees(self):
        vectors = [(.2 * math.cos(math.radians(angle)),
                    .2 * math.sin(math.radians(angle))) for angle in (0., 21., 11.)]
        result = report.motion_shape_metrics(rows_for(vectors), (0., 1., 0.), [], set())
        self.assertEqual(result['jitter']['count'], 1)

    def test_straight_leg_rms_uses_perpendicular_distance(self):
        rows = rows_for([(1., 1.), (1., 0.), (1., 0.)])
        states = [state(tick, body_route=dict(route_id='a',
                        points=[(0., 1., 0.), (3., 1., 0.)])) for tick in range(3)]
        result = report.motion_shape_metrics(rows, (0., 1., 0.), states, set())
        self.assertAlmostEqual(result['jitter']['straight_rms'], 1.)


class LifecycleTests(unittest.TestCase):
    def test_spacing_distribution_and_unpassed_removal(self):
        events = [gate(1, (0., 1., 0.), 1), gate(2, (8., 1., 0.), 2),
                  dict(tick=3, type='穿过', gate_id=1),
                  dict(tick=4, type='被取代', gate_id=2)]
        result = report.checkpoint_lifecycle(events, [], spacing=8)
        self.assertEqual(result['spacing']['count'], 1)
        self.assertAlmostEqual(result['spacing']['median'], 8.)
        self.assertEqual(result['withdrawn_without_pass_or_accident'], 1)

    def test_accident_removal_is_separate_from_unexplained_removal(self):
        events = [gate(1, (0., 1., 0.), 1),
                  dict(tick=2, type='意外', gate_id=1, reason='blocked', condition=1),
                  dict(tick=3, type='被取代', gate_id=1)]
        result = report.checkpoint_lifecycle(events, [], spacing=8)
        self.assertEqual(result['withdrawn_without_pass_or_accident'], 0)

    def test_merged_temporary_promotion_preserves_pending_checkpoint(self):
        issued = gate(1, (0., 1., 0.), 1)
        issued['type'] = '临时门'
        events = [issued, dict(tick=2, type='临时门转正', gate_id=1, merged=True),
                  dict(tick=3, type='穿过', gate_id=1)]
        result = report.checkpoint_lifecycle(events, [], spacing=8)
        self.assertEqual(result['withdrawn_without_pass_or_accident'], 0)
        self.assertEqual(result['superseded'], 0)
        self.assertEqual(result['crossings'], 1)

    def test_replacing_temporary_promotion_records_pending_withdrawal(self):
        issued = gate(1, (0., 1., 0.), 1)
        issued['type'] = '临时门'
        events = [issued, dict(tick=2, type='临时门转正', gate_id=1, merged=False)]
        result = report.checkpoint_lifecycle(events, [], spacing=8)
        self.assertEqual(result['withdrawn_without_pass_or_accident'], 1)
        self.assertEqual(result['superseded'], 1)


class CaseTests(unittest.TestCase):
    def test_readiness_coverage_distinguishes_historical_missing_from_measured_zero(self):
        rows = rows_for([(.2, 0.)] * 12)
        sample = state(11)
        case = dict(scene='synthetic', config='off', start=(0., 1., 0.),
                    goal=(10., 1., 0.), result='arrived', arrival_tick=12,
                    raw_rows=rows, states=[sample])
        historical = report.analyze_case(case)
        self.assertFalse(historical['successor_readiness']['measured'])
        self.assertIn('successor_executable_at_slowdown', historical['missing_metrics'])
        sample['successor_readiness'] = dict(measured=True, tick=11, executable=False,
                                             reason='no_runtime_dispatch')
        observed = report.analyze_case(case)
        self.assertTrue(observed['successor_readiness']['measured'])
        self.assertEqual(observed['slowdown']['categories']['d'], dict(count=0,ticks=0))
        self.assertNotIn('successor_executable_at_slowdown', observed['missing_metrics'])

    def test_fixed_metrics_path_ratio_sprint_reasons_and_pitch_are_preserved(self):
        rows = rows_for([(.2, 0.)] * 4 + [(2., 0.)])
        rows[3]['sampled_input']['sprint'] = True
        rows[1]['horizontal_collision'] = True
        rows[-1]['damage'] = 3.
        states = [state(0, sprint_decisions=[dict(profitable=False)]),
                  state(1, route_admission_kind='ordinary'),
                  state(2, controller=dict(corner_limited=True)), state(3)]
        for index, entry in enumerate(states):
            entry['body_route'] = dict(route_id=f'route-{index}',
                                       points=[(0., 1., 0.), (10., 1., 0.)])
        case = dict(scene='synthetic', config='off', start=(0., 1., 0.),
                    goal=(10., 1., 0.), result='arrived', arrival_tick=4,
                    raw_rows=rows, states=states, prefix_events=[{}, {}],
                    submissions=[dict(tick=1, accepted=True, purpose='segment'),
                                 dict(tick=3, accepted=True, purpose='final')])
        result = report.analyze_case(case, known_distance=.4)
        self.assertAlmostEqual(result['fixed']['distance'], .8)
        self.assertAlmostEqual(result['path_ratio_known'], 2.)
        self.assertEqual(result['fixed']['collision_frames'], 1)
        self.assertEqual(result['fixed']['damage'], 3.)
        self.assertEqual(result['fixed']['prefix_acceptances'], 2)
        self.assertEqual(result['fixed']['goal_submissions']['segment'], 1)
        self.assertEqual(result['sprint']['sprint_ticks'], 1)
        self.assertAlmostEqual(result['sprint']['ratio'], .25)
        for reason in ('段太短判定不划算', '走图搜索', '转弯断开'):
            self.assertEqual(result['sprint']['non_sprint_reasons'][reason]['ticks'], 1)
        self.assertAlmostEqual(result['pitch_degrees']['median'], 0.)
        self.assertFalse(result['compliant_arrived'])
        self.assertIn('未测', result['missing_metrics']['main_thread_ms'])
        self.assertEqual(result['missing_metrics']['observation_points'], '未实现')

    def test_missing_known_reference_is_explicit(self):
        case = dict(scene='synthetic', config='off', start=(0., 1., 0.),
                    goal=(10., 1., 0.), arrival_tick=1, result='arrived',
                    raw_rows=rows_for([(.2, 0.)]))
        result = report.analyze_case(case)
        self.assertIsNone(result['path_ratio_known'])
        self.assertIn('未测', result['missing_metrics']['path_ratio_known'])


class ComparisonTests(unittest.TestCase):
    def case(self, window, low, all_low, sprint_ticks=(), reasons=None):
        rows = rows_for([(.2, 0.)] * 9)
        for row in rows:
            row['sampled_input']['sprint'] = row['movement_tick'] in sprint_ticks
        return dict(raw_rows=rows, analysis=dict(
            fixed=dict(arrival_tick=6),
            handoff=dict(window_tick_ids=window, low_tick_ids=low,
                         all_low_tick_ids=all_low),
            sprint=dict(non_sprint_reasons={key: dict(tick_ids=ticks)
                                             for key, ticks in (reasons or {}).items()})))

    def test_handoff_window_and_speed_effects_form_exact_identity(self):
        baseline = self.case([1, 2, 3, 4], [1], [1])
        current = self.case([3, 4, 5, 6, 5], [3, 5, 6], [2, 3, 5, 6])
        result = report.compare_cases(baseline, current)
        self.assertEqual(result['handoff_delta'], 2)
        self.assertEqual(result['window_added_low'], 2)
        self.assertEqual(result['window_removed_low'], 1)
        self.assertEqual(result['window_net'], 1)
        self.assertEqual(result['speed_trace_net'], 1)
        self.assertEqual(result['identity_residual'], 0)

    def test_lost_sprint_partition_gains_and_arrival_cutoff(self):
        baseline = self.case([], [], [], sprint_ticks=(1, 2, 3, 5, 9))
        current = self.case([], [], [], sprint_ticks=(3, 4, 5, 6),
                            reasons={'段太短判定不划算': [1], '走图搜索': [2], '其他': [8]})
        result = report.compare_cases(baseline, current)
        self.assertEqual(result['sprint_lost_tick_ids'], [1, 2])
        self.assertEqual(result['sprint_gained_tick_ids'], [4, 6])
        self.assertEqual(result['sprint_net'], 0)
        self.assertEqual(result['sprint_loss_by_reason']['段太短判定不划算'], [1])
        self.assertEqual(result['sprint_loss_by_reason']['走图搜索'], [2])
        self.assertEqual(sum(map(len, result['sprint_loss_by_reason'].values())), 2)
        self.assertEqual(result['sprint_loss_by_reason']['其他'], [])


class TrackingTurnTests(unittest.TestCase):
    def corner(self):
        value = state(12, body_route=dict(route_id='same-route'), controller=dict(
            points=[(0., 1., 0.), (2., 1., 0.), (2., 1., 3.)],
            progress=1.5, remaining=3.5, braking_distance=.4,
            corner_braking_lookahead=1.6))
        previous = state(11, body_route=dict(route_id='same-route'))
        row = rows_for([(0., .1)], first_tick=13)[0]
        row['sampled_input']['movement_yaw_radians'] = 0.
        return value, previous, row

    def test_same_route_nearby_corner_with_rotated_input_has_turn_evidence(self):
        value, previous, row = self.corner()
        evidence = report._tracking_turn_evidence(value, previous, row, (.2, 0.))
        self.assertIsNotNone(evidence)
        self.assertAlmostEqual(evidence['acceleration_turn_degrees'], 90.)
        value['controller']['tracking_turn_evidence'] = evidence
        self.assertEqual(report.classify_slowdown(value)['category'], 'e')

    def test_new_route_endpoint_straight_route_and_aligned_input_reject_turn_evidence(self):
        for condition in ('new_route', 'endpoint', 'straight', 'aligned'):
            with self.subTest(condition=condition):
                value, previous, row = self.corner()
                if condition == 'new_route':
                    previous['body_route']['route_id'] = 'old-route'
                elif condition == 'endpoint':
                    value['controller']['remaining'] = .4
                elif condition == 'straight':
                    value['controller']['points'] = [(0., 1., 0.), (5., 1., 0.)]
                else:
                    row['sampled_input']['movement_yaw_radians'] = -math.pi / 2
                self.assertIsNone(report._tracking_turn_evidence(value, previous, row, (.2, 0.)))

    def test_completed_body_snapshot_selects_successor_controller(self):
        row = rows_for([(.2, 0.)])[0]
        row['body_route_snapshot'] = dict(route_id='successor', goal_revision=2)
        incumbent = dict(route_id='incumbent', points=[(0., 1., 0.), (8., 1., 0.)])
        successor = dict(route_id='successor', points=[(0., 1., 0.), (0., 1., 8.)])
        observed = state(0, body_route=incumbent, successor=successor,
                         controller=dict(phase='old-controller'),
                         successor_controller=dict(phase='new-controller'))
        prepared = report._prepare_states(dict(raw_rows=[row], states=[observed],
                                               start=(0., 1., 0.)))[0]
        self.assertEqual(prepared['body_route']['route_id'], 'successor')
        self.assertEqual(prepared['controller']['phase'], 'new-controller')
        self.assertEqual(prepared['pre_selection_incumbent']['route_id'], 'incumbent')
        self.assertEqual(prepared['observed_body_route_snapshot']['route_id'], 'successor')
        self.assertEqual(observed['body_route']['route_id'], 'incumbent')


class CaptureHelpersTests(unittest.TestCase):
    def test_controller_snapshot_reads_executor_remaining_distance(self):
        frame = SimpleNamespace(world=None)
        start = SimpleNamespace(x=0., y=1., z=0.)
        end = SimpleNamespace(x=8., y=1., z=0.)
        controller = SimpleNamespace(
            _geometry=SimpleNamespace(total_length=8., points=(start, end)),
            _progress=3., remaining_ground_length=Mock(return_value=4.),
        )
        executor = SimpleNamespace(
            _controller=controller, state="tracking", action_index=0,
            remaining_ground_length=Mock(return_value=7.5),
        )
        snapshot = report.controller_snapshot(SimpleNamespace(executor=executor), frame)

        self.assertEqual(snapshot["remaining"], 7.5)
        executor.remaining_ground_length.assert_called_once_with(
            frame, include_cross_track=False)
        decision = dict(caller="walk.py:620", length=5., arguments={"walk_tail_blocks": 1.})
        self.assertEqual(report._selected_profit_decisions(
            dict(controller=snapshot, sprint_decisions=[decision]), "route", snapshot, None),
            [decision])

    def test_behavior_hash_tracks_inputs_position_and_route_but_not_timings(self):
        import copy
        rows = rows_for([(.2, 0.)])
        rows[0].update(route_id='route-a', tick_ns=1, new_logic_ns=2)
        baseline = report.behavior_hash(rows)
        timed = copy.deepcopy(rows)
        timed[0].update(tick_ns=99, new_logic_ns=100)
        self.assertEqual(report.behavior_hash(timed), baseline)
        for key, value in [('position', (4., 1., 0.)), ('route_id', 'route-b'),
                           ('sampled_input', dict(forward=0., strafe=0., sprint=False))]:
            changed = copy.deepcopy(rows)
            changed[0][key] = value
            self.assertNotEqual(report.behavior_hash(changed), baseline)

    def test_configuration_uses_navigation_spacing(self):
        self.assertEqual(report.config_overrides('S8'),
                         ['mc2p.motion_nav.navigation_checkpoints.CHECKPOINT_SPACING_BLOCKS=8'])
        self.assertEqual(report.config_overrides('off'), [])
        with self.assertRaises(ValueError):
            report.config_overrides('S0')

    def test_behavior_hash_keeps_fact_triggers_but_ignores_wall_clock(self):
        event = dict(kind='takeover', route_id='successor',
                     trigger_fact_observations=[('known_prefix_changed', 200)])
        row = dict(movement_tick=8, navigation_events=[event])
        timing_change = dict(event, trigger_fact_observations=[('known_prefix_changed', 900)])
        fact_change = dict(event, trigger_fact_observations=[('known_suffix_changed', 200)])
        self.assertEqual(report.behavior_hash([row]),
                         report.behavior_hash([dict(row, navigation_events=[timing_change])]))
        self.assertNotEqual(report.behavior_hash([row]),
                            report.behavior_hash([dict(row, navigation_events=[fact_change])]))


if __name__ == '__main__':
    unittest.main()
