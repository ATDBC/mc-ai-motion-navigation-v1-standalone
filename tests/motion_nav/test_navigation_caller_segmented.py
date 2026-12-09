"""Exercise rolling advice on the real Runtime and keep corridor bounds local."""
import math
import unittest

from mc2p.motion_nav.route_admission import AdmissionStatus, RouteAdmitter
from mc2p.motion_nav.route_validation import GroundCapabilityIdentity
from tests.motion_nav.delayed_planner import DelayedPlanner
from tests.motion_nav.test_b07_step_transition import frame
from tests.motion_nav.test_b07_surface_planning import ordinary_profile
from tests.motion_nav.test_d060_terminal_node_exact_proof import _world
from tests.motion_nav.test_d064_ground_direct_handoff import _request
from tests.motion_nav.test_t190b_exploration_driver import _LiveExploration
from tests.sim.backend import Scene
from tests.sim.runner import seed_memory


class CallerRouteAdviceTests(unittest.TestCase):
    def test_corridor_override_is_local_to_one_admission(self):
        world = _world(64, 16)
        current = frame(world, 64, (.5, -60., 1.5))
        request = _request(world, goal_z=12)
        admitter, profile = RouteAdmitter(), ordinary_profile()
        kwargs = dict(ground_profile=profile,
                      capability_identity=GroundCapabilityIdentity.from_profile(profile))
        accepted = admitter.admit_ground_direct(request, current,
                                                maximum_corridor_blocks=13., **kwargs)
        self.assertIs(accepted.status, AdmissionStatus.ACCEPTED)
        self.assertIs(admitter.admit_ground_direct(request, current, **kwargs).status,
                      AdmissionStatus.NOT_APPLICABLE)
        self.assertEqual(admitter.maximum_corridor_blocks, 8.)

    def test_flat_sprint_transfers_between_proved_versions_of_the_same_goal(self):
        scene = Scene({(x, 63, z): 'minecraft:stone' for x in range(-2, 4)
                       for z in range(-2, 26)}, ((-2, 3), (60, 69), (-2, 25)))

        class KnownFlat(_LiveExploration):
            def new_session(self, *args, **kwargs):
                seed_memory(self.runtime, self.backend.scene)
                return super().new_session(*args, **kwargs)

        for delay in (5, 14):
            with self.subTest(delay=delay):
                start, boundary, extension, goal = ((.5, 64., z) for z in (.5, 8.5, 16.5, 24.5))
                live = KnownFlat(scene, start, goal,
                                 planner_factory=lambda: DelayedPlanner(default_delay=delay))
                try:
                    navigation = live.explorer.navigation
                    self.assertTrue(navigation.update_route_advice(
                        'goal', 1, route_version=1, points=(start, boundary),
                        reaches_destination=False))
                    samples = []
                    sent = False
                    for _ in range(100):
                        if not sent and live.backend.state.position[2] >= 5.5:
                            self.assertTrue(navigation.update_route_advice(
                                'goal', 1, route_version=2, points=(start, boundary, extension),
                                reaches_destination=False))
                            sent = True
                        live.step(navigation)
                        progress = navigation.session.route_advice_progress
                        state = live.backend.state
                        speed = 20. * math.hypot(state.velocity_blocks_per_tick[0],
                                                 state.velocity_blocks_per_tick[2])
                        samples.append((state.position[2], speed, state.sprinting, progress.taken_version))
                        if state.position[2] >= 9.5:
                            break
                    self.assertTrue(any(sprinting and version == 1 for _, _, sprinting, version in samples))
                    self.assertTrue(any(sprinting and version == 2 for _, _, sprinting, version in samples))
                    transfer = [speed for z, speed, _, _ in samples if 5.5 <= z <= 9.5]
                    self.assertTrue(transfer)
                    self.assertGreater(min(transfer), 3.)
                    self.assertEqual(navigation.goal_revision, 1)
                    self.assertEqual(live.backend.damage_taken, 0.)
                    self.assertEqual(live.planner.submissions, [])
                finally:
                    live.close()


if __name__ == '__main__':
    unittest.main()
