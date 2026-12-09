"""Caller look preferences yield to route entry orientation in one preparation."""
from dataclasses import replace
import math
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

from mc2p.motion_nav.navigation_session import NavigationSession, NavigationSessionProfiles
from mc2p.motion_nav.known_map_planner import SurfacePlanningRequest
from mc2p.motion_nav.world_model import BlockGeometry
from tests.motion_nav.test_navigation_session import (
    _InlinePlanner, _gap_session, _known_world, _nodes, _source, frame,
)
from tests.motion_nav import test_t190b_exploration_driver as exploration_tests
from tests.sim.runner import CONFIG, _goal


class CallerLookPriorityTests(unittest.TestCase):
    def session(self):
        world = _known_world({(x, 0, 0): BlockGeometry.full_cube("minecraft:stone")
                              for x in (-1, 0, 1)})
        start, _, goal = _nodes(world, (-1, 0, 1))
        current = frame(world, 0, start.position)
        session = NavigationSession("look-priority", NavigationSessionProfiles.load(CONFIG),
                                    planner_worker=_InlinePlanner(), clock_ns=lambda: 1_000_000_000)
        self.addCleanup(session.close_resources_only)
        session.bind_source(_source())
        session.start(SurfacePlanningRequest(1, "request", "goal", 1, world.session.value,
            start.node_id, goal.node_id, goal_state=_goal(goal.position)), current)
        session.propose(current, None, 2_000_000_000)
        return session, current

    def test_ordinary_walk_keeps_preferred_caller_view(self):
        session, current = self.session()
        current = replace(current, body=replace(current.body, sequence_id=1))
        proposal = session.propose(current, None, 2_000_000_000,
            conditioned_yaw_delta_degrees=90., conditioned_look_intent_id="caller",
            conditioned_look_priority="preferred")
        self.assertTrue(proposal.caller_look_accepted)
        self.assertEqual(proposal.control_frame.intents[0].intent.movement_conditioned_look_intent_id,
                         "caller")

    def test_required_retains_default_behavior(self):
        proposals = []
        for explicit in (False, True):
            session, current = self.session()
            current = replace(current, body=replace(current.body, sequence_id=1))
            proposals.append(session.propose(current, None, 2_000_000_000,
                conditioned_yaw_delta_degrees=90., conditioned_look_intent_id="caller",
                **({"conditioned_look_priority": "required"} if explicit else {})))
        self.assertEqual(proposals[0].control_frame, proposals[1].control_frame)
        self.assertEqual(proposals[0].caller_look_accepted, proposals[1].caller_look_accepted)

    def test_successor_entry_reserves_view_within_original_distance(self):
        session, current = self.session()
        executor = session._executor
        controller = executor._controller
        window = SimpleNamespace(reference_point=current.body.position,
                                 required_yaw_radians=math.pi / 2,
                                 maximum_yaw_error_radians=math.radians(5))
        next_action = SimpleNamespace(entry_window=window)
        original = executor.route
        executor.route = SimpleNamespace(actions=(*original.actions, next_action))
        self.assertTrue(session._preferred_caller_look_requires_route_look(current))
        aligned = replace(current, body=replace(current.body, yaw_radians=math.pi/2))
        self.assertTrue(session._preferred_caller_look_requires_route_look(aligned))
        far = replace(current, body=replace(current.body, position=(100., 1., 0.)))
        self.assertFalse(session._preferred_caller_look_requires_route_look(far))
        self.assertIsNone(controller._upcoming_entry_look(current, next_action, 0.))

    def test_exploration_marks_its_view_as_preferred(self):
        explorer, navigation, _ = exploration_tests.ExplorationLookTests().moving_explorer(
            goal_reachable=True)
        explorer.tick(None, 2_000_000_000)
        self.assertEqual(navigation.prepare_proposals.call_args.kwargs["conditioned_look_priority"],
                         "preferred")

    def test_current_strict_action_rejects_preferred_in_same_proposal(self):
        session, current, anchor = _gap_session(session_id="strict-look-priority")
        self.addCleanup(session.close_resources_only)
        proposal = session.propose(current, anchor, 2_000_000_000,
            conditioned_yaw_delta_degrees=45., conditioned_look_intent_id="exploration-look",
            conditioned_look_priority="preferred")
        self.assertTrue(session.current_action_requires_route_look())
        self.assertFalse(proposal.caller_look_accepted)
        if proposal.control_frame is not None:
            self.assertTrue(all(envelope.intent.movement_conditioned_look_intent_id is None
                                for envelope in proposal.control_frame.intents))

    def test_exploration_entry_rejection_releases_look_and_advances_prepared_once(self):
        explorer, navigation, _ = exploration_tests.ExplorationLookTests().moving_explorer()
        proposals = (object(),)
        navigation.prepare_proposals.return_value = proposals
        navigation.prepared_proposal.caller_look_accepted = False
        navigation.advance_prepared = Mock(return_value="advanced")
        result = explorer._control(None, 2_000_000_000, (5.5, 64., .5))
        navigation.prepare_proposals.assert_called_once()
        navigation.advance_prepared.assert_called_once_with(None, proposals=proposals)
        navigation.runtime.cancel_source.assert_called_once()
        navigation.runtime.unregister_ordered_source.assert_called_once()
        navigation.runtime.control_frame.assert_not_called()
        navigation.tick.assert_not_called()
        self.assertIsNone(explorer._look_source)
        self.assertEqual(result, "advanced")
