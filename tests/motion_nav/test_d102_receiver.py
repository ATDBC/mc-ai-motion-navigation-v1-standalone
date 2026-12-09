"""Single background consumer and ordinary motion result delivery."""
from dataclasses import replace
import threading
import unittest
from unittest.mock import patch
from mc2p.contracts.common import ContractViolation
from mc2p.motion_nav.async_work import AsyncComputationScope, AsyncWorkIdentity, AsyncWorkKind
from mc2p.motion_nav.motion_solver import SolveResult, SolveStatus
from mc2p.motion_nav.motion_worker import GapMotionSolveResult, MotionResultInbox

class QueuedWorker:
    def __init__(self):
        self.lock = threading.Lock()
        self.results = []
        self.jobs = []
        self.consumer_threads = set()
        self.submitted = threading.Event()
        self.alive = True

    def submit(self, job):
        with self.lock:
            self.jobs.append(job)
        self.submitted.set()
        return True

    def poll_available(self):
        with self.lock:
            self.consumer_threads.add(threading.get_ident())
            result, self.results = tuple(self.results), []
            return result

    def put(self, result):
        with self.lock:
            self.results.append(result)

    def is_alive(self):
        return self.alive

    def close(self):
        self.alive = False


class ReceiverTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.identity = AsyncWorkIdentity(AsyncComputationScope("receiver-world", "receiver-task", 1),
            "receiver-owner", AsyncWorkKind.MOTION_SOLVE, "receiver-edge", 1)


    def test_one_consumer_for_shared_worker(self):
        worker = QueuedWorker()
        inbox = MotionResultInbox(worker=worker)
        self.addCleanup(inbox.close)
        self.assertTrue(inbox.register(self.identity))
        self.assertTrue(inbox.wait_for_receiver(timeout=10))
        main = threading.get_ident()
        for sequence in range(4):
            inbox.drain_once(worker, sequence)
            inbox.peek(self.identity)
        self.assertTrue(inbox.wait_for_receiver(timeout=10))
        self.assertEqual(worker.consumer_threads, {inbox.receiver_thread_id})
        self.assertNotIn(main, worker.consumer_threads)
        other = MotionResultInbox()
        self.addCleanup(other.close)
        with self.assertRaises(ContractViolation):
            other.attach_worker(worker)


    def test_inline_submit_during_poll_is_not_lost(self):
        from types import SimpleNamespace
        from tests.sim.runner import InlineMotionWorker
        worker = InlineMotionWorker()
        first = SimpleNamespace(work_identity=self.identity)
        second = SimpleNamespace(work_identity=replace(self.identity, revision=2))
        worker.submit(first)
        entered, release = threading.Event(), threading.Event()
        def execute(job):
            if job is first:
                entered.set()
                self.assertTrue(release.wait(10))
            return job
        results = []
        with patch("tests.sim.runner.motion_worker._execute_job", side_effect=execute):
            thread = threading.Thread(target=lambda: results.extend(worker.poll_available()))
            thread.start()
            self.assertTrue(entered.wait(10))
            worker.submit(second)
            release.set()
            thread.join(10)
            self.assertFalse(thread.is_alive())
            self.assertEqual(results, [first])
            self.assertEqual(worker.poll_available(), (second,))
            self.assertEqual(worker.poll_available(), ())

    def test_mark_submitted_wakes_receiver_for_legacy_result(self):
        worker = QueuedWorker()
        inbox = MotionResultInbox(worker=worker)
        self.addCleanup(inbox.close)
        identity = self.identity
        self.assertTrue(inbox.register(identity))
        self.assertTrue(inbox.wait_for_receiver(timeout=10))
        result = GapMotionSolveResult(
            identity.subject_id,
            identity.revision,
            SolveResult(SolveStatus.INTERNAL_ERROR),
            0,
            identity,
        )
        worker.put(result)
        with patch.object(inbox._wake, "set", wraps=inbox._wake.set) as wake:
            inbox.mark_submitted(identity)
            wake.assert_called_once_with()
        self.assertTrue(inbox.wait_for_receiver(timeout=10))
        self.assertEqual(inbox.take(identity), (result,))

    def test_successor_transfers_same_inbox_receiver_and_close_is_idempotent(self):
        from mc2p.motion_nav.navigation_session import NavigationSession
        from mc2p.motion_nav.navigation_lifecycle import NavigationTransitionAction
        from tests.motion_nav import test_navigation_session as session_fixtures
        worker = QueuedWorker()
        planner = session_fixtures._InlinePlanner()
        session = NavigationSession("receiver-original", session_fixtures.NavigationSessionTests().profiles(),
                                    planner_worker=planner, motion_worker=worker, clock_ns=lambda: 1_000_000_000)
        self.addCleanup(session._motion_result_inbox.close)
        old = session._motion_result_inbox
        old.attach_worker(worker)
        self.assertTrue(old.wait_for_receiver(timeout=10))
        receiver_id = old.receiver_thread_id
        session._transition(NavigationTransitionAction.MARK_FAILED, "test_receiver_terminal")
        successor = session.spawn_successor("receiver-successor", task_id="receiver-new-task")
        self.addCleanup(successor.close)
        self.addCleanup(successor._motion_result_inbox.close)
        self.assertTrue(old._receiver.is_alive(), "the same service consumer survives shell transfer")
        inbox = successor._motion_result_inbox
        self.assertIs(inbox, old)
        self.assertEqual(inbox.receiver_thread_id, receiver_id)
        inbox.attach_worker(worker)
        self.assertTrue(inbox.register(self.identity))
        self.assertTrue(inbox.wait_for_receiver(timeout=10))
        worker.consumer_threads.clear()
        result = GapMotionSolveResult(self.identity.subject_id, self.identity.revision,
            SolveResult(SolveStatus.INTERNAL_ERROR), 0, self.identity)
        worker.put(result)
        self.assertTrue(inbox.wait_for_receiver(timeout=10))
        self.assertEqual(inbox.take(self.identity), (result,))
        self.assertEqual(worker.consumer_threads, {inbox.receiver_thread_id})
        inbox.close()
        inbox.close()
        self.assertFalse(inbox._receiver.is_alive())

    def test_timed_out_close_returns_claim_only_when_receiver_really_exits(self):
        worker = QueuedWorker()
        inbox = MotionResultInbox(worker=worker)
        self.addCleanup(inbox.close)
        successor = MotionResultInbox()
        self.addCleanup(successor.close)
        self.assertTrue(inbox.wait_for_receiver(timeout=10))
        entered, release = threading.Event(), threading.Event()
        original = worker.poll_available

        def blocked():
            entered.set()
            self.assertTrue(release.wait(10))
            return original()

        with patch.object(worker, "poll_available", side_effect=blocked):
            inbox.wake_receiver()
            try:
                self.assertTrue(entered.wait(10))
                inbox.close(timeout_seconds=.05, close_worker=False)
                self.assertTrue(inbox._receiver.is_alive(), "the polling barrier outlives bounded close")
                with self.assertRaises(ContractViolation):
                    successor.attach_worker(worker)
            finally:
                release.set()
                inbox._receiver.join(10)
        self.assertFalse(inbox._receiver.is_alive())
        try:
            successor.attach_worker(worker)
        except ContractViolation as error:
            self.fail(f"the exited receiver still owns the worker: {error}")
        # Repeated old cleanup must not remove the new consumer's claim.
        inbox.close(close_worker=False)
        inbox.close(close_worker=False)
        third = MotionResultInbox()
        self.addCleanup(third.close)
        with self.assertRaises(ContractViolation):
            third.attach_worker(worker)
        self.assertTrue(successor.register(self.identity))
        self.assertTrue(successor.wait_for_receiver(timeout=10))
        worker.consumer_threads.clear()
        result = GapMotionSolveResult(self.identity.subject_id, self.identity.revision,
            SolveResult(SolveStatus.INTERNAL_ERROR), 0, self.identity)
        worker.put(result)
        self.assertTrue(successor.wait_for_receiver(timeout=10))
        self.assertEqual(successor.take(self.identity), (result,))
        self.assertEqual(worker.consumer_threads, {successor.receiver_thread_id})


if __name__ == "__main__":
    unittest.main()
