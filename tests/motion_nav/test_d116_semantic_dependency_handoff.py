"""Controlled drop requires current, nearby landing observations."""
from dataclasses import replace
import unittest

from mc2p.motion_nav.action_preconditions import (
    ActionPreconditionStatus,
    check_action_precondition,
)
from mc2p.motion_nav.world_model import ObservationStamp, VisualAirEvidence
from tests.motion_nav.test_action_preconditions import _drop_route
from tests.motion_nav.test_continuous_descent import SESSION, world_and_anchor
from tests.motion_nav import test_b10_motion_candidate as candidate_fixtures


class SemanticDependencyHandoffTests(unittest.TestCase):


    def test_controlled_drop_still_rejects_missing_stale_far_or_upper_only_evidence(self):
        cases = (
            ("missing", None, 2),
            ("far", (9.0, True), 2),
            ("upper_only", (4.0, False), 2),
            ("stale", (4.0, True), 10),
        )
        for name, evidence, frame_sequence in cases:
            with self.subTest(case=name):
                anchor, physics_world = world_and_anchor(direct_height=6, speed=0.0)
                owner = physics_world._world._owner
                self.assertIsNotNone(owner)
                if evidence is not None:
                    evidence_stamp = ObservationStamp(SESSION, 2, 2, "d116-drop", 100_000_000)
                    owner.confirm_air(
                        evidence_stamp,
                        ((0, 58, 1),),
                        {(0, 58, 1): VisualAirEvidence(
                            evidence_stamp, evidence[0], evidence[1],
                        )},
                    )
                frame = candidate_fixtures.VerifiedMotionRouteIntegrationTests.frame(
                    owner.view(),
                    replace(anchor.physics_state, movement_tick_id=frame_sequence),
                    frame_sequence,
                )

                result = check_action_precondition(
                    _drop_route(), 0, frame, task_id="d116-drop-task",
                    require_landing_sight=True,
                )

                self.assertIn(
                    result.status,
                    {ActionPreconditionStatus.NEEDS_ACQUISITION,
                     ActionPreconditionStatus.NEEDS_INFORMATION},
                )


if __name__ == "__main__":
    unittest.main()
