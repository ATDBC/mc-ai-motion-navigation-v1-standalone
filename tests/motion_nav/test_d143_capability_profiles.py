import pickle
import json
import multiprocessing
import tempfile
import unittest
from dataclasses import FrozenInstanceError, replace
from pathlib import Path
from unittest.mock import patch

from mc2p.contracts.common import ContractViolation
from mc2p.motion_nav.actions.profiles import ActionProfiles
from mc2p.motion_nav.actions import registry
from mc2p.motion_nav.actions.registry import ACTION_REGISTRY, solving_action_spec
from mc2p.motion_nav.navigation_session import NavigationSessionProfiles
from mc2p.motion_nav.motion_solver import (
    AirTransitionSolverPolicy, AirTransitionCommandTemplate, AirTransitionSolveRequest,
    LandingRegion, load_air_transition_solver_policies,
)
from mc2p.motion_nav.online_motion import CandidateExecutionWindow


def _profile_child(profiles, output):
    output.put((tuple(profiles), profiles['jump_gap'].profile_id))


def _extension_profile(context):
    return context.action_profiles.profiles_for('test_air_extension')


class ExtraSegment:
    pass


class ExtraEdge:
    pass


class CapabilityProfilesTests(unittest.TestCase):
    def test_session_profiles_are_owned_by_registered_capabilities_and_pickle(self):
        profiles = NavigationSessionProfiles.load(Path('config/motion-navigation'))
        self.assertEqual(set(profiles.action_profiles), {s.kind_name for s in ACTION_REGISTRY.specs})
        self.assertIsNone(profiles.action_profiles['walk'])
        self.assertEqual(pickle.loads(pickle.dumps(profiles.action_profiles)), profiles.action_profiles)
        with self.assertRaises((FrozenInstanceError, AttributeError)):
            profiles.action_profiles.entries = ()
        with self.assertRaises(TypeError):
            profiles.action_profiles['step'] = None

    def test_only_registered_background_capabilities_are_solve_kinds(self):
        self.assertIsNotNone(solving_action_spec(''.join(('jump', '_gap'))))
        self.assertIsNone(solving_action_spec('walk'))
        template = AirTransitionCommandTemplate(0, 1, True, True, 0, 0)
        for kind in ('walk', 'unregistered'):
            with self.subTest(kind=kind), self.assertRaises(ContractViolation):
                AirTransitionSolverPolicy(kind, 'test', 10., 1., 10., (template,))

    def test_mapping_copies_input_and_rejects_duplicate_capabilities(self):
        source = {'walk': None}
        profiles = ActionProfiles(source)
        source.clear()
        self.assertEqual(tuple(profiles), ('walk',))
        with self.assertRaises(ContractViolation):
            ActionProfiles((('walk', None), ('walk', None)))

    def test_mapping_supports_spawn_and_two_profiles_with_the_same_movement_mode(self):
        profiles = NavigationSessionProfiles.load(Path('config/motion-navigation')).action_profiles
        gap = profiles['jump_gap']
        paired = ActionProfiles({'jump_gap': gap, 'test_air_extension': replace(gap, profile_id='independent-test-air-extension')})
        from mc2p.motion_nav.known_map_planner import _SurfaceExpander, KnownMapBounds
        from tests.motion_nav.test_b07_surface_planning import flat_surface_world, ordinary_profile
        base = solving_action_spec('jump_gap')
        extra = replace(base, kind_name='test_air_extension', solve_kind='test_air_extension',
                        segment_type=ExtraSegment, edge_type=ExtraEdge, edge_generation_order=99,
                        edge_profile=_extension_profile)
        with patch.object(registry, 'ACTION_REGISTRY', registry.ActionRegistry((*ACTION_REGISTRY.specs, extra))):
            expander = _SurfaceExpander(flat_surface_world(2).view(), KnownMapBounds(0, 1, 1, 1, 0, 0, True),
                                        ordinary_profile(), paired)
            self.assertEqual(tuple(p.profile_id for p in base.edge_profile(expander.edge_context)), (gap.profile_id,))
            self.assertEqual(tuple(p.profile_id for p in extra.edge_profile(expander.edge_context)), ('independent-test-air-extension',))
        context = multiprocessing.get_context('spawn')
        output = context.Queue()
        process = context.Process(target=_profile_child, args=(paired, output))
        process.start()
        try:
            self.assertEqual(output.get(timeout=10), (('jump_gap', 'test_air_extension'), gap.profile_id))
            process.join(timeout=10)
            self.assertEqual(process.exitcode, 0)
        finally:
            if process.is_alive():
                process.terminate()
                process.join(timeout=10)
            output.close()

    def test_request_kind_and_policy_match_by_string_value(self):
        kind = ''.join(('jump', '_gap'))
        policies = load_air_transition_solver_policies(Path('config/motion-navigation/verified-height-transitions-v1.json'))
        request = AirTransitionSolveRequest(kind, (0, 1), LandingRegion(.3, .7, 2.3, 2.7, 1.),
                                           CandidateExecutionWindow(11, 12), policy=policies['jump_gap'])
        self.assertEqual(request.kind, policies['jump_gap'].kind)

    def test_policy_coverage_follows_the_registered_background_capabilities(self):
        base = solving_action_spec('jump_gap')
        extra = replace(base, kind_name='test_air_extension', solve_kind='test_air_extension',
                        segment_type=ExtraSegment, edge_type=ExtraEdge, edge_generation_order=99)
        extended = registry.ActionRegistry((*ACTION_REGISTRY.specs, extra))
        source = Path('config/motion-navigation/verified-height-transitions-v1.json')
        with patch.object(registry, 'ACTION_REGISTRY', extended):
            with self.assertRaisesRegex(ContractViolation, 'cover all solve kinds'):
                load_air_transition_solver_policies(source)
            document = json.loads(source.read_text(encoding='utf-8'))
            document['air_transition_solvers']['test_air_extension'] = document['air_transition_solvers']['jump_gap']
            with tempfile.TemporaryDirectory() as directory:
                path = Path(directory) / 'policies.json'
                path.write_text(json.dumps(document), encoding='utf-8', newline='\n')
                self.assertIn('test_air_extension', load_air_transition_solver_policies(path))


if __name__ == '__main__':
    unittest.main()
