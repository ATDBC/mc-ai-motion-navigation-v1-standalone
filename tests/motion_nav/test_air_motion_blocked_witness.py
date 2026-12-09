"""Blocked motion returns a witness while accepted geometry keeps its full facts."""
from unittest.mock import patch
import unittest
import mc2p.motion_nav.air_motion as air
from mc2p.motion_nav.geometry import QueryStatus
from mc2p.motion_nav.movement_transition import MovementMode
from mc2p.motion_nav.world_model import BlockGeometry, ObservationStamp
from tests.motion_nav.test_b09_air_transitions import air_profile, known_world, surface

# Full-scan reference results from the fixed geometry below.
REFERENCE = {'blocked': {'dependencies': ((0, -1, 3),
                              (0, 0, 0),
                              (0, 0, 2),
                              (0, 0, 3),
                              (0, 1, 0),
                              (0, 1, 1),
                              (0, 1, 2),
                              (0, 1, 3),
                              (0, 2, 0),
                              (0, 2, 1),
                              (0, 2, 2),
                              (0, 2, 3),
                              (0, 3, 0),
                              (0, 3, 1),
                              (0, 3, 2)),
             'missing_cells': (),
             'reason': 'air_motion_blocked',
             'status': 'blocked',
             'sweeps': 99},
 'feasible': {'dependencies': ((0, 0, 0),
                               (0, 0, 1),
                               (0, 0, 2),
                               (0, 0, 3),
                               (0, 1, 0),
                               (0, 1, 1),
                               (0, 1, 2),
                               (0, 1, 3),
                               (0, 2, 0),
                               (0, 2, 1),
                               (0, 2, 2),
                               (0, 2, 3),
                               (0, 3, 0),
                               (0, 3, 1),
                               (0, 3, 2)),
              'missing_cells': (),
              'reason': 'air_motion_feasible',
              'status': 'feasible',
              'sweeps': 99},
 'unknown': {'dependencies': ((0, 0, 0),
                              (0, 0, 1),
                              (0, 0, 2),
                              (0, 0, 3),
                              (0, 1, 0),
                              (0, 1, 1),
                              (0, 1, 2),
                              (0, 1, 3),
                              (0, 2, 0),
                              (0, 2, 1),
                              (0, 2, 2),
                              (0, 2, 3),
                              (0, 3, 0),
                              (0, 3, 1),
                              (0, 3, 2)),
             'missing_cells': ((0, 2, 1),),
             'reason': 'air_motion_needs_information',
             'status': 'needs_information',
             'sweeps': 99},
 'unsupported': {'dependencies': ((0, 0, 0),
                                  (0, 0, 1),
                                  (0, 0, 2),
                                  (0, 0, 3),
                                  (0, 1, 0),
                                  (0, 1, 1),
                                  (0, 1, 2),
                                  (0, 1, 3),
                                  (0, 2, 0),
                                  (0, 2, 1),
                                  (0, 2, 2),
                                  (0, 2, 3),
                                  (0, 3, 0),
                                  (0, 3, 1),
                                  (0, 3, 2)),
                 'missing_cells': (),
                 'reason': 'air_motion_unsupported',
                 'status': 'unsupported',
                 'sweeps': 99}}

def fixture(kind):
 blocks={(0,0,0):BlockGeometry.full_cube('minecraft:grass_block'),(0,0,2):BlockGeometry.full_cube('minecraft:grass_block')}
 if kind=='blocked':blocks.update({(0,1,1):BlockGeometry.full_cube('minecraft:stone'),(0,2,1):BlockGeometry.full_cube('minecraft:stone'),(0,3,2):BlockGeometry.full_cube('minecraft:stone')})
 if kind=='unsupported':blocks[(0,0,0)]=BlockGeometry.full_cube('minecraft:ice')
 world=known_world(blocks);start,end=surface(world,0,0,1),surface(world,0,2,1)
 if kind=='unknown':world.invalidate(ObservationStamp(world.session,2,2,'test-clock',100_000_000),((0,2,1),))
 return world.view(),start,end,air_profile(MovementMode.JUMP_GAP)


class AirMotionBlockedWitnessTests(unittest.TestCase):
    def test_nonblocking_results_keep_every_field(self):
        for kind in ('feasible','unknown','unsupported'):
            with self.subTest(kind=kind):
                actual=air.query_air_motion(*fixture(kind))
                expected=REFERENCE[kind]
                self.assertEqual(actual.status.value,expected['status'])
                self.assertEqual(actual.dependencies,expected['dependencies'])
                self.assertEqual(actual.missing_cells,expected['missing_cells'])
                self.assertEqual(actual.reason_code,expected['reason'])

    def test_blocked_prefix_is_sufficient_and_later_offsets_are_not_scanned(self):
        arguments=fixture('blocked')
        with patch.object(air,'sweep',wraps=air.sweep) as sweeps:
            actual=air.query_air_motion(*arguments)
        expected=REFERENCE['blocked']
        self.assertIs(actual.status,QueryStatus.BLOCKED)
        self.assertEqual(actual.reason_code,expected['reason'])
        self.assertTrue(set(actual.dependencies).issubset(expected['dependencies']))
        self.assertTrue(set(actual.missing_cells).issubset(expected['missing_cells']))
        self.assertIn((0,1,1),actual.dependencies)
        self.assertLess(sweeps.call_count,expected['sweeps'])
        self.assertEqual(air.query_air_motion(*fixture('feasible')).status,QueryStatus.FEASIBLE)

if __name__=='__main__':
    unittest.main()
