"""恢复中的局部规划重试不能丢掉已有的恢复授权身份。"""
from __future__ import annotations

import unittest
from unittest.mock import patch

from mc2p.motion_nav.planning_coordinator import PlanningCoordinator
from mc2p.motion_nav.route_admission import (
    AdmissionReason, AdmissionResult, AdmissionStatus, RouteAdmitter,
)
from scripts.d142_disturbance_matrix import disturbance_impulse
from tests.sim.backend import Perturbations
from tests.sim.continuity_courses import all_courses, course_scene
from tests.sim.runner import LatencyMotionWorker, Scenario, run
from tests.sim.transport import production_transport


class RecoveryPermitRegressionTests(unittest.TestCase):
    def test_local_retry_then_connection_refusal_keeps_spent_recovery_identity(self):
        course = next(c for c in all_courses() if c.name == 'long-mixed')
        scenario = Scenario(
            course.name, course_scene(course), course.start, course.goal,
            yaw_degrees=course.yaw_degrees, max_ticks=600,
            damage_points=course.damage_budget,
            perturbations=Perturbations(impulses={
                35: disturbance_impulse(course.start, course.goal, 'light-fwd'),
            }),
        )
        attempts = []
        refused = []
        original_begin = PlanningCoordinator.begin
        original_admit = RouteAdmitter.admit_current_request

        def record_begin(coordinator, request, frame, *, permit, **kwargs):
            attempts.append((frame.body.sequence_id, permit))
            return original_begin(coordinator, request, frame, permit=permit, **kwargs)

        def refuse_after_local_retry(admitter, *args, **kwargs):
            admitted = original_admit(admitter, *args, **kwargs)
            recovery_permits = [permit for _, permit in attempts
                                if permit.recovery_identity is not None]
            if (not refused and len(recovery_permits) >= 2
                    and recovery_permits[-1].recovery_identity == recovery_permits[-2].recovery_identity
                    and admitted.status is AdmissionStatus.ACCEPTED):
                # Make the named refusal sequence explicit; route quality and
                # snapshot latency can otherwise avoid this branch entirely.
                refused.append(args[0].request_id)
                return AdmissionResult(AdmissionStatus.REJECTED,
                                       AdmissionReason.CURRENT_BODY_CANNOT_CONNECT)
            return admitted

        with patch.object(PlanningCoordinator, 'begin', record_begin), \
                patch.object(RouteAdmitter, 'admit_current_request', refuse_after_local_retry):
            result = run(scenario, motion_factory=LatencyMotionWorker,
                         transport=production_transport)

        self.assertEqual(len(refused), 1)
        self.assertEqual(result.outcome, 'success', result.reason)
        self.assertEqual(result.damage, 0.)
        self.assertFalse(result.violations)
        permits = [permit for _, permit in attempts]
        self.assertEqual(len({p.permit_id for p in permits}), len(permits))
        recovery_index = next(i for i, p in enumerate(permits)
                              if p.recovery_identity is not None)
        recovery = permits[recovery_index]
        local_retry = permits[recovery_index + 1]
        self.assertNotEqual(local_retry.source_event_id, recovery.source_event_id)
        self.assertEqual(local_retry.recovery_identity, recovery.recovery_identity)
        self.assertTrue(any(p.kind.value == 'progress'
                            for p in permits[recovery_index + 2:]),
                        '身体释放后仍应从实际位置按 PROGRESS 重锚')


if __name__ == '__main__':
    unittest.main()
