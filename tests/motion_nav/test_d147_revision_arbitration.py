"""Default Sprint revisions retain task ownership through real arbitration."""
import unittest

from mc2p.contracts.action import ActionPriorityV0
from mc2p.contracts.action_v1 import ActionIntentV1, MovementV1
from mc2p.contracts.behavior import BehaviorProfileV0
from mc2p.contracts.intent_source import ControlFrameProposalV1, OrderedIntentV1, ordered_intent_id
from mc2p.motion_nav.ground_modes import NavigationUrgency
from tests.sim.continuity_courses import course_scene, sprint_courses
from tests.sim.runner import Event, Scenario, _goal, run
from tests.test_player_runtime import _task


class DefaultSprintRevisionArbitrationTests(unittest.TestCase):
    def test_offset_start_keeps_the_passed_cell_center_behind(self):
        course = sprint_courses()[0]
        start = (.5, 64., .99)
        scenario = Scenario("d147-offset-start", course_scene(course),
                            start, course.goal, max_ticks=180)
        result = run(scenario)
        self.assertEqual(result.outcome, "success", result.reason)
        self.assertEqual(result.damage, 0.)
        self.assertEqual(result.violations, [])
        self.assertTrue(any(row["sampled_input"]["sprint"] for row in result.trace))
        self.assertTrue(all(row["position"][2] >= start[2] - .01 for row in result.trace))

    def test_revision_during_actual_sprint_finishes_after_one_unselected_proposal(self):
        course = sprint_courses()[1]
        revised = []
        arbitration = []
        urgency = []

        def revise(context):
            self.assertTrue(context.backend.state.sprinting)
            self.assertIs(context.session.report.urgency, NavigationUrgency.DEFAULT)
            position = (.5, 64., 26.5)
            goal = _goal(position, context.risk_policy_id)
            self.assertTrue(context.driver.replace_goal("goal", 2, goal, context.clock[0]))
            context.goal_state = goal
            context.goal_position = position
            revised.append(context.tick)

        def control(context):
            driver = context.driver
            runtime = driver.runtime
            deadline = context.clock[0] + 500_000_000
            proposals = driver.prepare_proposals(deadline)
            urgency.append(context.session.report.urgency)
            competitor = None
            external_id = None
            moving = any(entry.intent.movement is not None
                         and entry.intent.movement != MovementV1()
                         for proposal in proposals for entry in proposal.intents)
            if revised and not arbitration and moving:
                competitor = runtime.register_ordered_source("d147-revision-safety")
                intent = ActionIntentV1(ordered_intent_id(competitor, 1),
                    competitor.source_id, competitor.episode_id,
                    runtime.observation.sequence_id, ActionPriorityV0.SAFETY,
                    context.clock[0], deadline, movement=MovementV1())
                external_id = intent.intent_id
                proposals += (ControlFrameProposalV1(
                    intents=(OrderedIntentV1(competitor, 1, intent),)),)
            result = runtime.control_frame(_task(deadline), BehaviorProfileV0(),
                                           deadline, proposals=proposals)
            driver.adopt_result(result)
            if competitor is not None:
                runtime.unregister_ordered_source(competitor)
                self.assertIn(("movement", external_id), result.decision.selected_intents)
                self.assertIsNotNone(driver.source)
                arbitration.append(context.tick)
            return () if external_id is None else (external_id,)

        scenario = Scenario("d147-default-revision-arbitration", course_scene(course),
            course.start, course.goal, max_ticks=220,
            events=[Event("revise-during-sprint",
                lambda context: context.backend.state.sprinting
                    and context.backend.state.position[2] >= 6.5, revise)])
        # Omitting urgency exercises the real public default.
        result = run(scenario, control_step=control)
        self.assertEqual(len(revised), 1)
        self.assertEqual(len(arbitration), 1)
        self.assertEqual(result.outcome, "success", result.reason)
        self.assertEqual(result.damage, 0.)
        self.assertEqual(result.violations, [])
        self.assertLess(result.ticks, scenario.max_ticks)
        self.assertTrue(all(value is NavigationUrgency.DEFAULT for value in urgency))
        self.assertTrue(any(row["goal_revision"] == 2 for row in result.trace))
        self.assertFalse(result.trace[-1]["source_bound"])


if __name__ == "__main__":
    unittest.main()
