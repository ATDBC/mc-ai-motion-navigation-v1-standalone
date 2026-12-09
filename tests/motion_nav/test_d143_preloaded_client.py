"""T107b client sampling boundaries for a preloaded, finite air tail."""
from dataclasses import replace
import unittest

from mc2p.contracts.action_v1 import (
    ActionSnapshotV1, MovementTickWindowV1, MovementV1, SafeDefaultV1,
)
from tests.sim.client_timing import ClientTimingSampler
from tests.sim.backend import CalculatorBackend, Perturbations, Scene


FORWARD = MovementV1(forward=1, sprint=True)


def parent(sequence=1, start=2, count=11):
    return ActionSnapshotV1(
        "episode-sim", sequence, 0, 4_000_000_000,
        movement=replace(FORWARD, jump=True), valid_for_ticks=1,
        first_effect_window=MovementTickWindowV1(start, start),
        safe_default=SafeDefaultV1(start + 1, FORWARD, count, count * 50_000_000),
    )


class PreloadedClientTests(unittest.TestCase):
    def test_unsampled_parent_never_arms_or_runs_default(self):
        sampler = ClientTimingSampler("episode-sim")
        request = replace(parent(), first_effect_window=None, deadline_monotonic_ns=600_000_000)
        sampler.admit(request, 2, 0, 0)
        selected = [sampler.sample(tick, 700_000_000 + tick) for tick in range(2, 17)]
        self.assertTrue(all(item.movement == MovementV1() for item in selected))
        self.assertFalse(any(event.status.value == "fallback_armed" for event in sampler.events))
        self.assertTrue(any(event.status.value == "not_applied" for event in sampler.events))

    def test_exact_parent_then_exact_k_samples_and_release(self):
        for count in (11, 20):
            with self.subTest(count=count):
                sampler = ClientTimingSampler("episode-sim")
                sampler.admit(parent(count=count), 2, 0, 0)
                self.assertFalse(any(e.status.value == "fallback_armed" for e in sampler.events))
                samples = [sampler.sample(tick, tick * 50_000_000) for tick in range(2, count + 4)]
                self.assertTrue(samples[0].movement.jump)
                self.assertEqual([item.movement for item in samples[1:-1]], [FORWARD] * count)
                self.assertEqual(samples[-1].movement, MovementV1())
                self.assertEqual(sum(e.status.value == "default_active" for e in sampler.events), 1)

    def test_timed_renewal_replaces_default_and_ends_at_same_tick(self):
        for renewal_tick in (3, 6, 11):
            with self.subTest(renewal_tick=renewal_tick):
                sampler = ClientTimingSampler("episode-sim")
                sampler.admit(parent(), 2, 0, 0)
                for tick in range(2, 14):
                    if tick == renewal_tick:
                        sampler.admit(ActionSnapshotV1(
                            "episode-sim", 2, 0, 4_000_000_000,
                            movement=FORWARD, valid_for_ticks=14-tick,
                            first_effect_window=MovementTickWindowV1(tick, tick)), tick, 0, 0)
                    self.assertEqual(sampler.sample(tick, tick * 50_000_000).movement.forward, 1)
                self.assertEqual(sampler.sample(14, 700_000_000).movement, MovementV1())
                self.assertIsNone(sampler.default_parent)

    def test_late_renewal_keeps_existing_tail(self):
        sampler = ClientTimingSampler("episode-sim")
        sampler.admit(parent(), 2, 0, 0)
        sampler.sample(2, 100_000_000)
        sampler.sample(3, 150_000_000)
        sampler.admit(ActionSnapshotV1(
            "episode-sim", 2, 0, 4_000_000_000,
            movement=FORWARD, valid_for_ticks=11,
            first_effect_window=MovementTickWindowV1(3, 3)), 4, 150_000_000, 0)
        for tick in range(4, 14):
            self.assertEqual(sampler.sample(tick, tick * 50_000_000).movement, FORWARD)
        self.assertEqual(sampler.sample(14, 700_000_000).movement, MovementV1())

    def test_permission_cancel_reset_and_close_clear_holds(self):
        for kind in ("permission", "cancel", "reset", "close"):
            with self.subTest(kind=kind):
                sampler = ClientTimingSampler("episode-sim")
                sampler.admit(parent(), 2, 0, 0)
                sampler.sample(2, 100_000_000)
                if kind == "permission":
                    sampler.permitted = False
                elif kind == "cancel":
                    sampler.admit(ActionSnapshotV1("episode-sim", 2, 0, 4_000_000_000,
                        cancel_request_sequence_id=1), 3, 150_000_000, 0)
                elif kind == "reset":
                    sampler.reset("episode-sim")
                else:
                    sampler.clear()
                self.assertEqual(sampler.sample(3, 150_000_000).movement, MovementV1())
                sampler.permitted = True
                self.assertEqual(sampler.sample(4, 200_000_000).movement, MovementV1())

    def test_rejected_and_late_requests_keep_current_ordinary_lease_until_e(self):
        for rejected in (False, True):
            with self.subTest(rejected=rejected):
                sampler = ClientTimingSampler("episode-sim")
                held = ActionSnapshotV1("episode-sim", 1, 0, 4_000_000_000,
                    movement=FORWARD, valid_for_ticks=11,
                    first_effect_window=MovementTickWindowV1(3, 3))
                sampler.admit(held, 3, 0, 0)
                self.assertEqual(sampler.sample(3, 150_000_000).movement, FORWARD)
                request = replace(held, request_sequence_id=2, valid_for_ticks=10,
                    first_effect_window=MovementTickWindowV1(4, 4))
                if rejected:
                    sampler.reject_admission(request, 4, 200_000_000, 0)
                else:
                    sampler.sample(4, 200_000_000)
                    sampler.admit(request, 5, 250_000_000, 0)
                for tick in range(4 if rejected else 5, 14):
                    selected = sampler.sample(tick, tick * 50_000_000)
                    self.assertEqual(selected.movement, FORWARD)
                    self.assertEqual(selected.owner.request_sequence_id, 1)
                self.assertEqual(sampler.sample(14, 700_000_000).movement, MovementV1())

    def test_late_takeoff_never_jumps_or_executes_tail(self):
        backend = self.backend(perturbations=Perturbations(late_ticks=frozenset({2})))
        response = backend.step(parent(), 4_000_000_000)
        self.assertEqual(response.receipt.status, "pending_confirmation")
        self.assertEqual(response.receipt.reason, "window_pending")
        self.assertTrue(any(event.status.value == "window_missed"
                            for event in response.receipt.timing_events))
        backend.stall_python(15)
        self.assertTrue(backend.state.on_ground)
        self.assertEqual(backend.state.position, (.5, 64., .5))
        self.assertTrue(all(m == MovementV1() for m in backend.applied))

    def test_late_window_uses_timing_miss_to_settle_without_false_rejected_receipt(self):
        from mc2p.motion_nav.online_motion import InputApplicationLedger, input_application_has_finished
        from mc2p.motion_nav.world_model import WorldSessionId
        backend = self.backend(perturbations=Perturbations(late_ticks=frozenset({2})))
        request = ActionSnapshotV1("episode-sim", 1, 0, 4_000_000_000,
            movement=FORWARD, valid_for_ticks=11,
            first_effect_window=MovementTickWindowV1(2, 2))
        ledger = InputApplicationLedger(action_timing_v3=True)
        ledger.submit(WorldSessionId("test"), request, requested_first_tick=2)
        response = backend.step(request, 4_000_000_000)
        self.assertEqual(response.receipt.status, "pending_confirmation")
        self.assertFalse(any(event.status.value == "not_applied"
                             for event in response.receipt.timing_events))
        ledger.observe_receipt(response.receipt)
        record = ledger.record(1)
        self.assertEqual(record.status.value, "rejected")
        self.assertTrue(input_application_has_finished(record))

    def backend(self, **kwargs):
        return CalculatorBackend([0], Scene({(0, 63, z): "minecraft:stone" for z in range(20)},
            ((-2, 2), (60, 70), (-2, 20))), (.5, 64, .5), action_timing_v3=True, **kwargs)

    def test_backend_rejected_renewal_retains_tail_and_typed_identity(self):
        backend = self.backend(perturbations=Perturbations(rejected_ticks=frozenset({3})))
        backend.step(parent(), 4_000_000_000)
        renewal = ActionSnapshotV1("episode-sim", 2, 1, 4_000_000_000,
            movement=FORWARD, valid_for_ticks=11, first_effect_window=MovementTickWindowV1(3, 3))
        response = backend.step(renewal, 4_000_000_000)
        self.assertEqual(response.receipt.status, "rejected")
        self.assertTrue(any(e.status.value == "not_applied" and e.request_sequence_id == 2
                            for e in response.receipt.timing_events))
        self.assertTrue(all(m.forward == 1 for tick, owner, m in backend.applied_commands if tick <= 13))
        self.assertEqual(backend.applied[-1], MovementV1())

    def test_stall_clock_and_physics_are_independent(self):
        backend = self.backend()
        backend.step(parent(), 4_000_000_000)
        start = backend.movement_tick
        backend.stall_client(1000)
        self.assertEqual(backend.movement_tick, start)
        backend.stall_python(3)
        self.assertEqual(backend.movement_tick, start + 3)
        self.assertEqual(backend.applied[-3:], [FORWARD] * 3)

    def test_ordinary_lease_wall_expiry_releases_in_air(self):
        for stall_ms, expected in ((1000, FORWARD), (3000, MovementV1())):
            with self.subTest(stall_ms=stall_ms):
                backend = self.backend()
                backend.step(parent(), 4_000_000_000)
                request = ActionSnapshotV1("episode-sim", 2, 1, 2_650_000_000,
                    movement=FORWARD, valid_for_ticks=11,
                    first_effect_window=MovementTickWindowV1(3, 3))
                backend.step(request, 4_000_000_000)
                self.assertFalse(backend.state.on_ground)
                backend.stall_client(stall_ms)
                backend.stall_python(1)
                self.assertEqual(backend.applied[-1], expected)


class PreloadedMonitorTests(unittest.TestCase):
    def fixture(self):
        from mc2p.contracts.action_receipt import ClientInputApplicationV1
        from mc2p.motion_nav.online_motion import InputApplicationLedger
        from mc2p.motion_nav.world_model import WorldSessionId
        from tests.motion_nav.test_navigation_closed_loop import evidence
        request = parent()
        ledger = InputApplicationLedger(action_timing_v3=True)
        ledger.submit(WorldSessionId("test"), request, requested_first_tick=2)
        command = request.movement
        parent_sample = ClientInputApplicationV1("mc2p.input-application.v1", 2,
            request.episode_id, 1, 100, "leased", command.forward, command.strafe,
            command.jump, command.sneak, command.sprint)
        ledger.observe_sample(parent_sample)
        sample = replace(parent_sample, movement_tick_id=3, state="default_active", jump=False)
        return evidence(tick=3, applied_request=1, applied_movement=FORWARD,
            issued_commands=((1, command, 2, request.deadline_monotonic_ns),),
            applied_input_sample=sample, applied_input_record=ledger.record(1))

    def check_i6(self, item):
        from tests.sim.monitor import InvariantMonitor
        monitor = InvariantMonitor()
        monitor.check(item)
        return [violation for violation in monitor.violations if violation[1] == "I6"]

    def test_real_default_sample_has_an_issued_sampled_parent(self):
        from mc2p.motion_nav.online_motion import InputApplicationStatus
        item = self.fixture()
        self.assertEqual(self.check_i6(item), [])
        self.assertEqual(self.check_i6(replace(item, now_ns=5_000_000_000)), [])
        historical = replace(item, applied_input_record=replace(item.applied_input_record,
            status=InputApplicationStatus.SUPERSEDED, resolved_at_tick=4))
        self.assertEqual(self.check_i6(historical), [])

    def test_default_without_sampled_parent_is_not_authorized(self):
        item = self.fixture()
        record = replace(item.applied_input_record, applied_ticks=(), samples=())
        self.assertTrue(self.check_i6(replace(item, applied_input_record=record)))

    def test_default_identity_interval_and_controls_are_all_required(self):
        item = self.fixture()
        sample = item.applied_input_sample
        cases = (
            replace(item, applied_request=None),
            replace(item, issued_commands=()),
            replace(item, applied_input_record=None),
            replace(item, applied_input_sample=replace(sample, episode_id="foreign")),
            replace(item, applied_input_sample=replace(sample, request_sequence_id=2)),
            replace(item, applied_input_sample=replace(sample, movement_tick_id=4)),
            replace(item, tick=2, applied_input_sample=replace(sample, movement_tick_id=2)),
            replace(item, tick=14, applied_input_sample=replace(sample, movement_tick_id=14)),
            replace(item, applied_input_sample=replace(sample, jump=True)),
            replace(item, applied_input_record=replace(item.applied_input_record,
                action=replace(item.applied_input_record.action, safe_default=None))),
        )
        for index, changed in enumerate(cases):
            with self.subTest(index=index):
                self.assertTrue(self.check_i6(changed))

    def test_default_declaration_does_not_authorize_an_ordinary_sample(self):
        item = self.fixture()
        ordinary = replace(item, applied_input_sample=replace(item.applied_input_sample, state="leased"))
        self.assertTrue(self.check_i6(ordinary))


if __name__ == "__main__":
    unittest.main()
