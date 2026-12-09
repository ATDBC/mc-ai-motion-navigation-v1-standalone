"""Goal replacement during flight and before stale strict actions (T184)."""
from __future__ import annotations

import math
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from mc2p.motion_nav.action_route_executor import ActionRouteState
from mc2p.motion_nav.async_work import AsyncWorkKind
from mc2p.motion_nav.goal_planning_policy import GoalPlanningPolicy
from mc2p.motion_nav.motion_risk import TaskDamageBudget
from mc2p.skills.navigation_session_driver import RuntimeNavigationDriver
from mc2p.motion_nav.navigation_session import NavigationSession, NavigationSessionState
from tests.sim import handoff_scenarios as hs
from tests.sim.event_sequences import _cancel_event
from tests.sim.event_impulses import EventImpulse
from tests.sim.runner import Event, _goal


def _geometry(kind):
    solids = {}
    hs._rectangle(solids, range(-3, 4), range(-3, 4 if kind in {"last", "chain"} else 9))
    if kind in {"last", "chain"}:
        hs._rectangle(solids, range(-3, 4), range(6, 9))
        if kind == "chain":
            hs._rectangle(solids, range(-3, 4), range(11, 17))
    elif kind == "drop":
        hs._rectangle(solids, range(-3, 4), range(9, 17), y=60)
    else:
        hs._rectangle(solids, range(-3, 4), range(10 if kind == "gap" else 11, 17))
    scene = hs.Scene(solids, ((-8, 8), (52, 70), (-8, 22)))
    first = (.5, 64., 6.5 if kind == "last" else 14.5)
    if kind == "drop":
        first = (.5, 61., 14.5)
    second = (2.5, 64., 7.5 if kind == "chain" else 1.5)
    return scene, (.5, 64., -1.5), first, second, 0.


def _takeoffs(trace):
    previous = True
    ticks = []
    for frame in trace:
        ground = frame["on_ground"]
        if previous and not ground:
            ticks.append(frame["movement_tick"])
        previous = ground
    return ticks


def _run(kind, delay=14, *, extra_events=None, goal=None, impulse_timing=None,
         setting="off", revise_goal=True, impulse=(0., 0., .15), late_ticks=None,
         urgency="default"):
    """Keep the formal run_one path; substitute only terrain and public events."""
    original_run = hs.run
    observations = []
    planning_transitions = []
    reanchors = []
    context_holder = {}
    trigger = None
    if impulse_timing is not None:
        trigger = EventImpulse(target_jump=1, timing=impulse_timing,
            offset=6 if impulse_timing == "takeoff" else 1, impulse=impulse,
            action_context_provider=lambda: dict(action_kind=
                context_holder["context"].session.diagnostics.action_kind))
    original_transition = NavigationSession._resume_planning_transition
    original_reissue = NavigationSession._reissue_request_from_current

    def transition(session, frame, reason):
        planning_transitions.append((frame.body.sequence_id, session.report.state.value, reason))
        return original_transition(session, frame, reason)

    def reissue(session, frame, reason, **kwargs):
        planning = session._planning_coordinator
        start = None if planning is None or planning.request is None else planning.request.start
        distance = None if start is None else math.hypot(
            start.column_x + .5 - frame.body.position[0],
            start.column_z + .5 - frame.body.position[2])
        reanchors.append((reason, distance))
        return original_reissue(session, frame, reason, **kwargs)

    def run(scenario, **kwargs):
        if not revise_goal:
            scenario.events.clear()
        if trigger is not None:
            scenario.perturbations.event_impulses = trigger
        if late_ticks is not None:
            scenario.perturbations.late_ticks = late_ticks
        if extra_events is not None:
            revision = {}
            original_revision = scenario.events[0].action

            def revise(context):
                original_revision(context)
                revision["tick"] = context.tick
            scenario.events[0].action = revise
            scenario.events.extend(extra_events(revision))
        original_control = kwargs["control_step"]

        def control(context):
            context_holder["context"] = context
            if trigger is not None:
                context_holder.setdefault("actual_trigger", context.backend.perturbations.event_impulses)
            original_control(context)
            executor = context.session._executor
            observations.append(dict(
                tick=context.backend.movement_tick,
                revision=context.session.diagnostics.goal_revision,
                hold=None if executor is None else executor.hold_strict_start,
                state=context.session.report.state.value,
                reason=context.session.report.reason,
                on_ground=context.backend.state.on_ground,
            ))
        kwargs["control_step"] = control
        return original_run(scenario, **kwargs)

    geometry = _geometry(kind)
    if goal is not None:
        geometry = (*geometry[:3], goal, geometry[4])
    task = dict(family="E" if kind in {"last", "chain"} else "C",
                scenario="landing-gap" if kind in {"last", "chain"} else "corner-gap",
                variant="normal", urgency=urgency, delay=delay, setting=setting,
                reference=False, group="normal", sample_id=f"t184-{kind}-{delay}")
    with patch.object(hs, "geometry", return_value=geometry), patch.object(hs, "run", run), \
            patch.object(NavigationSession, "_resume_planning_transition", transition), \
            patch.object(NavigationSession, "_reissue_request_from_current", reissue):
        row, trace = hs.run_one(task)
    row["observations"] = observations
    row["planning_transitions"] = planning_transitions
    row["reanchors"] = reanchors
    actual_trigger = context_holder.get("actual_trigger")
    row["impulse_injections"] = [] if actual_trigger is None else actual_trigger.injections
    row["impulse_events"] = [] if actual_trigger is None else actual_trigger.events
    return row, trace


class AirRevisionTests(unittest.TestCase):
    def assertReached(self, row, goal=None):
        self.assertEqual(row["outcome"], "success", row)
        self.assertFalse(row["violations"], row["violations"])
        self.assertLess(math.dist(row["final_position"], goal or row["goal"]), .7, row)

    def test_last_action_landing_keeps_new_goal(self):
        row, trace = _run("last")
        self.assertReached(row)
        self.assertFalse(row["revision_event"]["body"]["on_ground"])
        self.assertEqual(row["revision_event"]["session_reason"], "goal_revision_waits_for_landing")
        complete = [f for f in trace if f["session_report_state"] == "complete"]
        self.assertTrue(complete)
        self.assertTrue(all(math.dist(f["position"], row["goal"]) < .7 for f in complete))

    def test_first_of_two_jumps_does_not_start_second_jump(self):
        for delay in (5, 14):
            with self.subTest(delay=delay):
                row, trace = _run("chain", delay)
                self.assertReached(row)
                self.assertEqual(len(_takeoffs(trace)), 1)

    def test_ground_revision_holds_each_stale_strict_action(self):
        for kind in ("long", "gap", "drop"):
            with self.subTest(kind=kind):
                row, trace = _run(kind)
                self.assertReached(row)
                self.assertTrue(row["revision_event"]["body"]["on_ground"])
                self.assertEqual(_takeoffs(trace), [])

    def test_advice_destination_revision_holds_the_old_gap_action(self):
        replace_goal = RuntimeNavigationDriver.replace_goal

        def revise_as_advice(driver, goal_id, revision, *args, **kwargs):
            if revision == 2:
                kwargs["planning_policy"] = GoalPlanningPolicy.FOLLOW_ROUTE_ADVICE
            return replace_goal(driver, goal_id, revision, *args, **kwargs)

        with patch.object(RuntimeNavigationDriver, "replace_goal", revise_as_advice):
            row, trace = _run("gap")
        self.assertTrue(row["revision_event"]["body"]["on_ground"])
        self.assertEqual(_takeoffs(trace), [])
        self.assertTrue(any(frame["hold"] is True and frame["revision"] == 2
                            for frame in row["observations"]))

    def test_second_airborne_revision_wins(self):
        final_goal = (-2.5, 64., 7.5)

        def extras(revision):
            def revise(context):
                goal = _goal(final_goal, context.risk_policy_id)
                self.assertTrue(context.driver.replace_goal(
                    "goal", 3, goal, context.clock[0], damage_budget=TaskDamageBudget(
                        context.risk_policy_id, context.damage_points)))
                self.assertFalse(context.backend.state.on_ground)
                context.goal_state, context.goal_position = goal, final_goal
            return [Event("second-air-revision", lambda c: "tick" in revision
                          and c.tick > revision["tick"], revise, goal_revision=3)]
        row, _ = _run("chain", extra_events=extras)
        self.assertReached(row, final_goal)

    def test_cancel_during_airborne_revision_starts_no_new_plan(self):
        def extras(revision):
            cancel = _cancel_event(1, 1)
            cancel.when = lambda c: "tick" in revision and c.tick > revision["tick"]
            return [cancel]
        row, _ = _run("chain", extra_events=extras)
        self.assertEqual(row["outcome"], "cancelled", row)
        self.assertFalse(row["violations"], row)
        self.assertEqual([e["revision"] for e in row["planner_events"]
                          if e["operation"] == "submit"], [1])

    def test_push_after_airborne_revision_still_reaches_new_goal(self):
        for timing in ("takeoff", "landing"):
            with self.subTest(timing=timing):
                row, _ = _run("chain", impulse_timing=timing)
                self.assertTrue(any(i["applied"] for i in row["impulse_injections"]), row)
                self.assertReached(row)

    def test_constant_late_input_after_airborne_revision_still_ends(self):
        # Replanning for the newer goal must not turn a broken input link into a loop.
        # The new goal needs another jump, so the late input reaches a strict action.
        row, trace = _run("last", 1, late_ticks=frozenset(range(22, 800)),
                          urgency="unhurried")
        self.assertFalse(row["revision_event"]["body"]["on_ground"])
        self.assertEqual(row["revision_event"]["tick"], 21)
        self.assertIn(row["outcome"], {"success", "failed"}, row)
        self.assertLess(row["terminal_tick"], 400)
        self.assertFalse(row["violations"], row["violations"])

    def test_replacement_acceptance_releases_hold_for_new_jump(self):
        # The new goal requires crossing back to the takeoff platform.
        row, trace = _run("last")
        self.assertReached(row)
        self.assertEqual(len(_takeoffs(trace)), 2)
        observations = row["observations"]
        self.assertTrue(any(o["hold"] is True for o in observations))
        self.assertTrue(any(o["hold"] is False and o["revision"] == 2
                            and not o["on_ground"] for o in observations))

    def test_slow_plan_resumes_legally_from_stopping(self):
        row, _ = _run("chain")
        self.assertReached(row)
        self.assertTrue(any(state == "stopping" and reason == "replacement_plan_still_running"
                            for _, state, reason in row["planning_transitions"]), row)
        self.assertFalse(any(reason == "replacement_route_reanchored"
                             for reason, _ in row["reanchors"]), row)

    def test_finished_incumbent_reanchors_only_beyond_eight_blocks(self):
        # Fake the observed support and planner port to test both sides of the
        # distance boundary without manufacturing a physical displacement.
        for distance in (8., 8.01):
            with self.subTest(distance=distance):
                session = SimpleNamespace(
                    _pending_retry=None, _state=NavigationSessionState.STOPPING,
                    _task_stop_requested=Mock(return_value=False), _edge_probe=None,
                    _handoff=SimpleNamespace(stop_request=None), _pending_goal=None,
                    _goal_requests=SimpleNamespace(route_destination=None),
                    _request=SimpleNamespace(request_id="replacement", goal_revision=2),
                    _planning_coordinator=SimpleNamespace(
                        has_owned_work=True,
                        work_identity=SimpleNamespace(work_kind=AsyncWorkKind.PLANNING),
                        request=SimpleNamespace(start=SimpleNamespace(column_x=0, column_z=0))),
                    _close_finished_risk=Mock(), _clear_active_execution=Mock(return_value=True),
                    _resume_planning_transition=Mock(), _reissue_request_from_current=Mock())
                frame = SimpleNamespace(body=SimpleNamespace(position=(distance + .5, 64., .5)))
                decision = SimpleNamespace(state=ActionRouteState.COMPLETE, failure_cause=None)
                control = SimpleNamespace(route=SimpleNamespace(
                    source_request_id="incumbent", goal_revision=1))
                NavigationSession._consume_route_decision(
                    session, decision, frame, 1, None, control=control)
                if distance <= 8.:
                    session._resume_planning_transition.assert_called_once_with(
                        frame, "replacement_plan_still_running")
                    session._reissue_request_from_current.assert_not_called()
                else:
                    session._resume_planning_transition.assert_not_called()
                    self.assertEqual(session._reissue_request_from_current.call_args.args,
                                     (frame, "replacement_route_reanchored"))


if __name__ == "__main__":
    unittest.main()
