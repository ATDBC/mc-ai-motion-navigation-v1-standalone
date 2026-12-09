"""Start-surface admission and body protection after navigation failure."""
from dataclasses import replace
import math
from types import SimpleNamespace
import unittest

from mc2p.contracts.action_v1 import MovementV1
from mc2p.motion_nav.known_map_planner import SurfacePlanningRequest
from mc2p.motion_nav.navigation_session import (
    NavigationSession, NavigationSessionState, NavigationTransitionAction,
)
from mc2p.motion_nav.online_motion import project_movement_command
from mc2p.motion_nav.physics_1_21 import step
from mc2p.motion_nav.physics_adapter import PhysicsWorldView
from mc2p.motion_nav.physics_types import JAVA_1_21_RULESET
from mc2p.motion_nav.route_docking import first_support_connection
from mc2p.motion_nav.support_surfaces import (
    HorizontalRegion, query_support_surfaces,
)
from mc2p.motion_nav.world_model import Aabb, BlockGeometry
from tests.motion_nav import test_navigation_session as session_fixture
from tests.motion_nav.test_b07_step_transition import frame


class StartSupportAndFailureProtectionTests(unittest.TestCase):
    @staticmethod
    def _connection_for(world, position, surface=None):
        if surface is None:
            surface = query_support_surfaces(
                world.view(), 0, 0, 1., 1.,
            ).surfaces[0]
        candidate = SimpleNamespace(path=(SimpleNamespace(
            position=surface.position, surface=surface,
        ),))
        return first_support_connection(candidate, frame(world, 1, position))

    def test_start_surface_overlap_connects_beyond_old_center_distance(self):
        world = session_fixture._known_world({
            (0, 0, 0): BlockGeometry.full_cube('minecraft:stone'),
            (1, 0, 0): BlockGeometry.full_cube('minecraft:stone'),
        })
        connected, distance, dependencies = self._connection_for(
            world, (1.231435, 1., .933673),
        )
        self.assertTrue(connected)
        self.assertGreater(distance, .80)
        self.assertIn((0, 0, 0), dependencies)

    def test_touching_start_surface_edge_without_overlap_is_rejected(self):
        world = session_fixture._known_world({
            (0, 0, 0): BlockGeometry.full_cube('minecraft:stone'),
            (1, 0, 0): BlockGeometry.full_cube('minecraft:stone'),
        })
        self.assertFalse(self._connection_for(world, (1.3, 1., .5))[0])

    def test_neighbor_support_cannot_justify_selected_start_footprint(self):
        world = session_fixture._known_world({
            (0, 0, 0): BlockGeometry(
                'minecraft:stone', 'boxes',
                (Aabb(.4, 0., 0., 1., 1., 1.),),
            ),
        })
        real = query_support_surfaces(
            world.view(), 0, 0, 1., 1.,
        ).surfaces[0]
        # A stale candidate claims the adjacent footprint. The real world only
        # supports the body outside that footprint, so admission must refuse it.
        unrelated = replace(
            real, position=(.2, 1., .5),
            region=HorizontalRegion(0., 0., .4, 1.),
        )
        self.assertFalse(self._connection_for(
            world, (.65, 1., .5), unrelated,
        )[0])

    def test_failed_navigation_protects_retained_body_at_platform_edge(self):
        world = session_fixture._known_world({
            (0, 0, 0): BlockGeometry.full_cube('minecraft:stone'),
            (1, 0, 0): BlockGeometry.full_cube('minecraft:stone'),
        })
        start, goal = session_fixture._nodes(world, (0, 1))
        session = NavigationSession(
            'failed-platform-owner',
            session_fixture.NavigationSessionTests().profiles(),
            planner_worker=session_fixture._InlinePlanner(),
            clock_ns=lambda: 1_000_000_000,
        )
        self.addCleanup(session.close_resources_only)
        session.bind_source(session_fixture._source())
        initial = frame(world, 0, start.position)
        session.start(SurfacePlanningRequest(
            1, 'failed-platform-request', 'goal', 1, world.session.value,
            start.node_id, goal.node_id,
            goal_state=session_fixture._goal(goal.position),
        ), initial)
        session.propose(initial, None, 2_000_000_000)
        owner = session._supervisor.incumbent_route
        self.assertIsNotNone(owner)
        failure = 'motion_retry_exhausted:entry_state_changed'
        session._transition(NavigationTransitionAction.MARK_FAILED, failure)
        current = frame(world, 1, (2.1, 1., .5), velocity=(2.4, 0., 0.))
        current = replace(current, body=replace(current.body, health_points=20.))
        anchor = session_fixture._ground_anchor(current)
        physics = PhysicsWorldView(current.world, JAVA_1_21_RULESET)
        original = anchor.physics_state

        neutral = original
        for _ in range(16):
            neutral = step(
                neutral, project_movement_command(neutral, MovementV1()).tick_input,
                physics, JAVA_1_21_RULESET,
            ).next_state
            if neutral.position[1] < .9:
                break
        self.assertLess(neutral.position[1], .9,
                        'fixture must slip off with neutral input')

        state = original
        movements = []
        for tick in range(1, 17):
            current = frame(
                world, tick, state.position,
                velocity=tuple(
                    value * 20 for value in state.velocity_blocks_per_tick
                ),
                yaw=state.yaw_radians, on_ground=state.on_ground,
            )
            current = replace(
                current, body=replace(current.body, health_points=20.),
            )
            anchor = replace(
                session_fixture._ground_anchor(current), physics_state=state,
            )
            session._frame, session._control_anchor = current, anchor
            session._begin_task_activity(current, None, anchor)
            proposal = session._advance_existing_handoff(
                current, anchor, None, 2_000_000_000,
            )
            intent = proposal.control_frame.intents[0].intent
            movements.append(intent.movement)
            yaw = state.yaw_radians + (
                0. if intent.look is None
                else math.radians(intent.look.yaw_delta_degrees)
            )
            state = step(
                state, project_movement_command(
                    state, intent.movement, movement_yaw_radians=yaw,
                ).tick_input,
                physics, JAVA_1_21_RULESET,
            ).next_state
            self.assertIs(session._supervisor.incumbent_route, owner)
            self.assertIs(session.report.state, NavigationSessionState.FAILED)
            self.assertEqual(session.report.reason, failure)
            self.assertGreaterEqual(state.position[1], 1.)
        self.assertTrue(any(command != MovementV1() for command in movements))
        self.assertTrue(state.on_ground)


if __name__ == '__main__':
    unittest.main()
