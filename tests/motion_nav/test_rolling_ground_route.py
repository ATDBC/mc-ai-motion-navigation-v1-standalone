"""Rolling refinements use the ordinary Runtime route-input handoff."""
from dataclasses import replace
import math
from unittest.mock import patch
from time import perf_counter_ns
import unittest

from mc2p.contracts.behavior import BehaviorProfileV0
from mc2p.motion_nav import route_straightening
from mc2p.motion_nav.fixed_route import FixedRouteConfig
from mc2p.motion_nav.route_admission import RouteAdmitter
from mc2p.motion_nav.ground_modes import NavigationUrgency
from tests.sim.backend import Scene, Perturbations
from tests.sim.runner import Scenario, run
from tests.sim.transport import production_transport


def scene_case(name='zigzag'):
    floor = {(x, 63, z): 'minecraft:stone'
             for x in range(-2, 43) for z in range(-2, 37)}
    if name == 'zigzag':
        floor.update({(x, y, z): 'minecraft:stone'
                      for x in (12, 25) for y in (64, 65)
                      for z in (range(-2, 13) if x == 12 else range(6, 37))})
        goal = (39.5, 64., 32.5)
    else:
        goal = (35.5, 64., 32.5)
    return Scenario('rolling-' + name, Scene(floor, ((-2, 42), (60, 69), (-2, 36))),
                    (1.5, 64., 2.5), goal, max_ticks=900)


def observed_run(*, enabled, name='zigzag', perturbations=None, hook=None,
                 audit=None, admitter=None, urgency=NavigationUrgency.UNHURRIED,
                 control_executor=None, long_entry=False):
    events = []
    last = [None]
    known = {}
    audit = {} if audit is None else audit
    audit.update(works=[], frames=[], selections=[], timings=[])
    def control(context):
        supervisor = context.session._supervisor
        previous = supervisor.incumbent_route
        if hook is not None:
            hook(context, audit)
        started = perf_counter_ns()
        external = ()
        if control_executor is None:
            context.driver.tick(BehaviorProfileV0(), context.clock[0] + 5_000_000_000)
        else:
            external = control_executor(context)
        audit['timings'].append((perf_counter_ns()-started)/1e6)
        current = supervisor.incumbent_route
        if current is not None:
            if current.route.route_id not in known:
                known[current.route.route_id] = current
                audit['works'].append(current)
            work = current.refinement
            audit['frames'].append((context.tick, current.route.route_id,
                None if work is None else work.units,
                None if work is None else work.ready_tick))
        ledger = context.driver.runtime.input_ledger.snapshot()
        for event in events:
            sample = next((r for r in ledger
                           if r.control_sequence == event['handoff'].control_sequence), None)
            if sample is not None and sample.applied_ticks:
                event['observed'] = sample
        handoff = supervisor.last_handoff
        if handoff is not None and handoff != last[0]:
            last[0] = handoff
            events.append(dict(tick=context.tick, handoff=handoff,
                records=ledger, before=previous, after=current,
                offer=supervisor._last_offer_diagnostic))
        audit['selections'].append(context.session.diagnostics.retry_total_failures)
        return external
    case = scene_case(name)
    if long_entry:
        floor = dict(case.scene.solids)
        floor.update({(x, 63, z): 'minecraft:stone'
                      for x in range(-2, 43) for z in range(-30, -2)})
        floor.update({(12, y, z): 'minecraft:stone'
                      for y in (64, 65) for z in range(-30, -2)})
        case = replace(case, scene=Scene(floor, ((-2, 42), (60, 69), (-30, 36))),
                       start=(1.5, 64., -25.5))
    if perturbations is not None:
        case = replace(case, perturbations=perturbations)
    if admitter is None:
        admitter = RouteAdmitter(rolling_ground=True) if enabled else RouteAdmitter()
    if long_entry:
        # T335 corner-pullback straightens both zigzag walls within the default
        # 64-probe upfront budget. Bound upfront probes on long_entry so the
        # fixture keeps exercising multi-window rolling refinement when upfront
        # straightening runs out of budget partway through a multi-bend route.
        upfront = route_straightening.straighten_candidate
        bounded = route_straightening.RouteStraighteningConfig(maximum_line_checks=12)
        with patch.object(
            route_straightening,
            'straighten_candidate',
            lambda candidate, request, world, *args, **kwargs: upfront(
                candidate, request, world, bounded, **kwargs
            ),
        ):
            result = run(case, route_admitter=admitter, control_step=control,
                         transport=production_transport, urgency=urgency)
    else:
        result = run(case, route_admitter=admitter, control_step=control,
                     transport=production_transport, urgency=urgency)
    return result, events


def behavior_rows(result):
    fields = ('position', 'velocity', 'on_ground', 'applied_movement', 'session_state',
              'action_kind', 'controller_phase', 'goal_satisfied', 'source_bound')
    return [{key: row.get(key) for key in fields} for row in result.trace]


class RollingGroundRouteTests(unittest.TestCase):
    def test_short_entry_can_offer_a_shorter_remaining_route(self):
        baseline, _ = observed_run(enabled=False)
        result, handoffs = observed_run(enabled=True)
        self.assertEqual(result.outcome, 'success', result.reason)
        self.assertEqual(result.damage, 0.)
        self.assertFalse(result.violations)
        self.assertTrue(handoffs)
        self.assertLess(result.ticks, baseline.ticks)
        def distance(run):
            return sum(math.dist(a['position'], b['position'])
                       for a, b in zip(run.trace, run.trace[1:]))

        self.assertLess(distance(result), distance(baseline))

    def test_two_refinements_use_selected_runtime_inputs(self):
        result, handoffs = observed_run(enabled=True, long_entry=True)
        self.assertEqual(result.outcome, 'success', result.reason)
        self.assertGreaterEqual(len(handoffs), 2)
        self.assertFalse(result.violations)
        self.assertEqual(result.damage, 0.)
        self.assertGreater(handoffs[1]['after'].route.refinement_cursor,
                           handoffs[0]['after'].route.refinement_cursor)
        for event in handoffs:
            before, after = event['before'], event['after']
            self.assertNotEqual(before.route.route_id, after.route.route_id)
            self.assertEqual(after.route.route_revision, before.route.route_revision+1)
            self.assertEqual(before.route.source_request_id, after.route.source_request_id)
            self.assertEqual(before.route.work_identity, after.route.work_identity)
            self.assertEqual(before.route.goal_revision, after.route.goal_revision)
            self.assertEqual(event['handoff'].successor_id, after.route.route_id)
            self.assertIsNotNone(event.get('observed'))
            self.assertGreater(len(event['observed'].applied_ticks), 0)
            self.assertTrue(event['offer']['offered'])
            self.assertIn(event['offer']['branch'], ('sampled_ground_lease', 'accepted_gates'))
            record = next(r for r in event['records'] if r.control_sequence == event['handoff'].control_sequence)
            self.assertLess(before.refinement.ready_tick, record.requested_first_tick)

    def test_default_off_matches_explicit_disabled_behavior(self):
        for name in ('open', 'zigzag'):
            with self.subTest(name=name):
                default, handoffs = observed_run(enabled=False, name=name)
                explicit, _ = observed_run(enabled=False, name=name,
                    admitter=RouteAdmitter(rolling_ground=False))
                self.assertEqual(default.outcome, 'success')
                self.assertFalse(handoffs)
                self.assertEqual(behavior_rows(default), behavior_rows(explicit))
                self.assertEqual(default.ticks, explicit.ticks)

    def test_late_input_and_missing_receipt_keep_real_handoffs(self):
        for mode in ('late', 'omitted'):
            injected = []
            def hook(context, audit):
                current = context.session._supervisor.incumbent_route
                if (injected or current is None or current.refinement is None
                        or current.refinement.ready_tick is None):
                    return
                tick = context.backend.movement_tick + 1
                injected.append(tick)
                if mode == 'late':
                    context.backend.perturbations.late_ticks = frozenset({tick, tick+1})
                else:
                    context.backend.perturbations.omitted_receipt_ticks = frozenset({tick})
            # This receipt-loss fixture exercises one-tick route handoffs.
            config = replace(FixedRouteConfig(), input_lease_ticks=1)
            with self.subTest(mode=mode), patch(
                    'mc2p.motion_nav.actions.walk.FixedRouteConfig', return_value=config):
                result, handoffs = observed_run(enabled=True, hook=hook, long_entry=True)
                self.assertEqual(result.outcome, 'success', result.reason)
                self.assertGreaterEqual(len(handoffs), 2)
                self.assertFalse(result.violations)
                first = handoffs[0]
                record = next(r for r in first['records']
                              if r.control_sequence == first['handoff'].control_sequence)
                self.assertEqual(record.requested_first_tick, injected[0])
                self.assertIn(('late_input' if mode == 'late' else 'omit_receipt', injected[0]),
                              result.applied_perturbations)
                if mode == 'late':
                    self.assertEqual(first['observed'].applied_ticks[0], injected[0]+1)
                    self.assertFalse(any(r['applied_request'] == record.control_sequence
                        and r['movement_tick'] <= injected[0] for r in result.trace))
                else:
                    self.assertNotIn('observed', first)
                    self.assertEqual(next(r for r in result.trace
                        if r['movement_tick'] == injected[0])['applied_request'], record.control_sequence)
                self.assertTrue(any(r['route_id'] == first['after'].route.route_id
                    and r['applied_request'] is not None
                    for r in result.trace if r['movement_tick'] > injected[0]))

    def test_rejected_optional_admission_keeps_original_route_and_budget(self):
        from mc2p.motion_nav.route_admission import AdmissionResult, AdmissionStatus, AdmissionReason
        original = RouteAdmitter.admit_surface
        refused = []
        def refusing(admitter, *args, **kwargs):
            if kwargs.get('refinement_revision', 1) > 1:
                refused.append(kwargs['refinement_revision'])
                return AdmissionResult(AdmissionStatus.REJECTED,
                    AdmissionReason.CURRENT_BODY_CANNOT_CONNECT)
            return original(admitter, *args, **kwargs)
        audit = {}
        with patch.object(RouteAdmitter, 'admit_surface', refusing):
            result, events = observed_run(enabled=True, audit=audit)
        self.assertTrue(refused)
        self.assertEqual(result.outcome, 'success', result.reason)
        self.assertFalse(events)
        baseline, _ = observed_run(enabled=False)
        self.assertEqual(behavior_rows(result), behavior_rows(baseline))
        self.assertEqual(max(audit['selections']), 0)
        self.assertEqual(audit['works'][0].refinement.reason, 'admission_rejected')

    def test_one_unit_per_movement_tick_and_timestamp_refresh(self):
        audit = {}
        calls = []
        from mc2p.motion_nav.rolling_ground_route import RollingGroundRefinement
        original = RollingGroundRefinement.advance
        def monitored(work, frame, decision, scope, *, physics_state=None):
            before = work.units
            value = original(work, frame, decision, scope, physics_state=physics_state)
            original(work, frame, decision, scope, physics_state=physics_state)
            calls.append((id(work), frame.body.movement_tick_id, work.units-before))
            return value
        with patch.object(RollingGroundRefinement, 'advance', monitored):
            result, events = observed_run(enabled=True, audit=audit, long_entry=True)
        self.assertEqual(result.outcome, 'success')
        self.assertGreaterEqual(len(events), 2)
        self.assertTrue(all(delta <= 1 for _, _, delta in calls))
        self.assertTrue(any(work.refinement.units > 4 for work in audit['works']))

    def test_goal_revision_and_cancel_retire_existing_work(self):
        for cancel in (False, True):
            selected = []
            def hook(context, audit):
                current = context.session._supervisor.incumbent_route
                if selected or current is None or current.refinement is None or current.refinement.units < 2:
                    return
                selected.append(current.refinement)
                if cancel:
                    context.session.cancel('rolling-test-cancel')
                else:
                    context.driver.replace_goal('goal', 2, context.goal_state, context.clock[0])
            result, _ = observed_run(enabled=True, hook=hook)
            self.assertTrue(selected)
            self.assertTrue(selected[0].retired)
            self.assertNotEqual(selected[0].reason, 'offered')
            self.assertEqual(result.outcome, 'cancelled' if cancel else 'success')

    def test_relevant_change_retires_work_unrelated_change_does_not(self):
        from mc2p.motion_nav.runtime_adapter import TEST_ORACLE
        from mc2p.motion_nav.world_model import BlockGeometry
        for relevant in (False, True):
            selected = []
            def hook(context, audit):
                current = context.session._supervisor.incumbent_route
                if (selected or current is None or current.refinement is None
                        or current.refinement.units < 2):
                    return
                work = current.refinement
                selected.append(work)
                cell = next(p for p in sorted(work.dependencies) if p[1] == 63) if relevant else (41, 63, 35)
                context.driver.runtime.navigation_observation_adapter.seed_test_oracle_memory(
                    TEST_ORACLE, {cell: BlockGeometry.full_cube('minecraft:dirt')}, ())
            result, handoffs = observed_run(enabled=True, hook=hook, long_entry=True)
            self.assertEqual(result.outcome, 'success', result.reason)
            self.assertTrue(selected)
            if relevant:
                self.assertEqual(selected[0].reason, 'dependencies_changed')
            else:
                self.assertEqual(selected[0].reason, 'offered')
                self.assertGreaterEqual(len(handoffs), 2)

    def test_existing_risk_guard_can_veto_optional_offer(self):
        from mc2p.motion_nav.navigation_session import NavigationSession
        original = NavigationSession._route_risk_admits
        vetoed = []
        def guarded(session, route, frame):
            if route.refinement_parent_id is not None:
                vetoed.append(route.route_id)
                return False
            return original(session, route, frame)
        audit = {}
        with patch.object(NavigationSession, '_route_risk_admits', guarded):
            result, handoffs = observed_run(enabled=True, audit=audit, long_entry=True)
        self.assertTrue(vetoed)
        self.assertEqual(result.outcome, 'success')
        self.assertFalse(handoffs)
        baseline, _ = observed_run(enabled=False, long_entry=True)
        self.assertEqual(behavior_rows(result), behavior_rows(baseline))
        self.assertEqual(max(audit['selections']), 0)

    def test_runtime_arbitration_rejects_optional_route_without_replanning(self):
        from mc2p.contracts.action import ActionPriorityV0
        from mc2p.contracts.action_v1 import ActionIntentV1, MovementV1
        from mc2p.contracts.intent_source import ControlFrameProposalV1, OrderedIntentV1, ordered_intent_id
        from tests.test_player_runtime import _task
        stolen = []
        source = []
        def arbitrate(context):
            runtime, driver = context.driver.runtime, context.driver
            deadline = context.clock[0]+5_000_000_000
            if source:
                runtime.cancel_source(source[0].source_id)
            proposals = driver.prepare_proposals(deadline)
            pending = context.session._supervisor.route
            external = ()
            if not stolen and pending is not None and pending.route.refinement_parent_id is not None:
                stolen.append(pending.route.route_id)
                source.append(runtime.register_ordered_source('rolling-refinement-reject'))
                intent = ActionIntentV1(ordered_intent_id(source[0], 1),
                    source[0].source_id, source[0].episode_id, runtime.observation.sequence_id,
                    ActionPriorityV0.SAFETY, context.clock[0], deadline, movement=MovementV1())
                proposals += (ControlFrameProposalV1((OrderedIntentV1(source[0], 1, intent),)),)
                external = (intent.intent_id,)
            result = runtime.control_frame(_task(deadline), BehaviorProfileV0(), deadline,
                                           proposals=proposals)
            driver.adopt_result(result)
            return external
        audit = {}
        result, handoffs = observed_run(enabled=True, audit=audit,
            control_executor=arbitrate, long_entry=True)
        self.assertTrue(stolen)
        self.assertEqual(result.outcome, 'success', result.reason)
        self.assertFalse(handoffs)
        self.assertEqual(max(audit['selections']), 0)
        self.assertTrue(any(row['suppressed_intents'] for row in result.trace))

    def test_optional_executor_rejection_preserves_original_route(self):
        from mc2p.motion_nav.route_body_controller import RouteControl
        from mc2p.motion_nav.action_route_executor import ActionRouteState
        from mc2p.contracts.action_v1 import MovementV1
        rejected = []
        original = RouteControl.advance
        def reject(control, *args, **kwargs):
            result = original(control, *args, **kwargs)
            if control.route.refinement_parent_id is not None:
                rejected.append(control.route.route_id)
                return replace(result, decision=replace(result.decision,
                    state=ActionRouteState.BLOCKED, movement=MovementV1(), submit_input=False))
            return result
        audit = {}
        with patch.object(RouteControl, 'advance', reject):
            result, handoffs = observed_run(enabled=True, audit=audit, long_entry=True)
        self.assertTrue(rejected)
        self.assertEqual(result.outcome, 'success', result.reason)
        self.assertFalse(handoffs)
        self.assertEqual(max(audit['selections']), 0)

    def test_no_optional_budget_keeps_original_behavior(self):
        from mc2p.motion_nav.rolling_ground_route import RollingGroundRefinement
        with patch.object(RollingGroundRefinement, 'advance', return_value=0):
            result, handoffs = observed_run(enabled=True)
        self.assertEqual(result.outcome, 'success')
        baseline, _ = observed_run(enabled=False)
        self.assertEqual(behavior_rows(result), behavior_rows(baseline))
        self.assertFalse(handoffs)

    def test_unavailable_handoff_is_attempted_once(self):
        from mc2p.motion_nav.execution_supervisor import ExecutionSupervisor
        attempts = []
        original = ExecutionSupervisor.offer_route
        def refuse(supervisor, candidate, *args, **kwargs):
            if candidate.route.refinement_parent_id is not None:
                attempts.append(candidate.route.route_id)
                return False
            return original(supervisor, candidate, *args, **kwargs)
        audit = {}
        with patch.object(ExecutionSupervisor, 'offer_route', refuse):
            result, handoffs = observed_run(enabled=True, audit=audit, long_entry=True)
        self.assertEqual(len(attempts), 1)
        self.assertEqual(result.outcome, 'success', result.reason)
        baseline, _ = observed_run(enabled=False, long_entry=True)
        self.assertEqual(behavior_rows(result), behavior_rows(baseline))
        self.assertFalse(handoffs)
        self.assertEqual(max(audit['selections']), 0)

    def test_route_with_strict_action_has_no_refinement_state(self):
        from mc2p.motion_nav.route_body_controller import RouteControl
        from tests.motion_nav.test_action_continuity_formal import _gap_case
        controls = []
        original = RouteControl.__post_init__
        def capture(control):
            original(control)
            controls.append(control)
        with patch.object(RouteControl, '__post_init__', capture):
            result = run(_gap_case(), route_admitter=RouteAdmitter(rolling_ground=True),
                transport=production_transport, urgency=NavigationUrgency.UNHURRIED)
        self.assertEqual(result.outcome, 'success', result.reason)
        self.assertTrue(any(len(c.route.action_route.actions) > 1 for c in controls))
        self.assertTrue(all(c.refinement is None for c in controls))

    def test_sprint_route_can_refine_without_replacing_the_task(self):
        audit = {}
        result, handoffs = observed_run(enabled=True, audit=audit,
                                       urgency=NavigationUrgency.DEFAULT)
        self.assertEqual(result.outcome, 'success', result.reason)
        self.assertTrue(any(c.refinement is not None for c in audit['works']))
        for event in handoffs:
            self.assertEqual(event['before'].route.source_request_id,
                             event['after'].route.source_request_id)


if __name__ == '__main__':
    unittest.main()
