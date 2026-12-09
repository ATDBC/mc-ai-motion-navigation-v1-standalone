"""Ordinary motion worker queues, receiver ownership and bounded shutdown."""
from mc2p.motion_nav.motion_solver import (
    DEFAULT_AIR_TRANSITION_POLICIES,

)
from contextlib import redirect_stderr
import errno
import gc
import io
import os
import queue
import tempfile
import time
import threading
import unittest
import weakref
from unittest.mock import Mock, patch

import psutil

from mc2p.contracts.common import ContractViolation
from mc2p.motion_nav.motion_worker import MotionResultInbox, MotionSolverWorker
from tests.motion_nav import test_d102_receiver as receiver_fixtures

QueuedWorker = receiver_fixtures.QueuedWorker


class RegistryTests(unittest.TestCase):
    @staticmethod
    def ordinary_job(revision=1):
        from mc2p.motion_nav.async_work import AsyncComputationScope, AsyncWorkIdentity, AsyncWorkKind
        from mc2p.motion_nav.motion_solver import (
            AirTransitionSolveRequest,
            LandingRegion,
        )
        from mc2p.motion_nav.motion_worker import GapMotionSolveJob
        from mc2p.motion_nav.online_motion import CandidateExecutionWindow
        from tests.motion_nav.test_b10_gap_solver import fixture
        anchor, world, target, _ = fixture()
        identity = AsyncWorkIdentity(AsyncComputationScope(anchor.session.value, "queue-test", 1),
            "queue-owner", AsyncWorkKind.MOTION_SOLVE, "queue-edge", revision)
        return GapMotionSolveJob("queue-edge", revision, anchor, world,
            AirTransitionSolveRequest(
                'jump_gap',
                (0, 1),
                LandingRegion(*target),
                CandidateExecutionWindow(11, 12),
                max_candidates=12,
                max_ticks=20,
                policy=DEFAULT_AIR_TRANSITION_POLICIES['jump_gap'],
            ), identity)


    def test_constructor_exception_hard_exit_full_queue_and_repeat_close_are_bounded(self):
        context = Mock()
        context.Process.return_value.start.side_effect = RuntimeError("start refused")
        first, second = Mock(), Mock()
        context.Queue.side_effect = (first, second)
        original_error_handler = first._on_queue_feeder_error
        with patch("mc2p.motion_nav.motion_worker.multiprocessing.get_context", return_value=context):
            with self.assertRaisesRegex(RuntimeError, "start refused"):
                MotionSolverWorker()
        for channel in (first, second):
            self.assertTrue(channel.close.called, "constructor failure leaked a queue")
            self.assertTrue(channel.cancel_join_thread.called)
            self.assertFalse(channel.join_thread.called)
        self.assertIs(first._on_queue_feeder_error, original_error_handler)
        worker = MotionSolverWorker(max_pending=2)
        self.addCleanup(worker.close)
        inbox = MotionResultInbox(worker=worker)
        self.addCleanup(inbox.close)
        worker._process.terminate()
        worker._process.join(3)
        started = time.monotonic()
        final = inbox.close(timeout_seconds=.5)
        self.assertLess(time.monotonic() - started, 1.)
        self.assertIsNotNone(final.worker_exit_code)
        self.assertNotEqual(final.worker_exit_code, 0, "hard exit must retain its real exit code")
        self.assertTrue(final.fully_released)
        self.assertTrue(inbox.close(timeout_seconds=.5).fully_released)
        queued = QueuedWorker()
        inbox = MotionResultInbox(worker=queued)
        self.addCleanup(inbox.close)
        first, second, third = (self.ordinary_job(revision) for revision in (1, 2, 3))
        self.assertTrue(inbox.register(first.work_identity))
        self.assertTrue(inbox.register(second.work_identity))
        self.assertFalse(inbox.register(third.work_identity))
        self.assertEqual(set(inbox.active_identities), {first.work_identity, second.work_identity})
        final = inbox.close(timeout_seconds=.5)
        self.assertTrue(final.fully_released)

    def test_request_feeder_callback_is_weak_and_restored_only_after_feeder_exit(self):
        context = Mock()
        context.Process.return_value.pid = None
        context.Process.return_value.is_alive.return_value = False
        first, second = Mock(), Mock()
        context.Queue.side_effect = (first, second)
        original = first._on_queue_feeder_error

        with patch(
            "mc2p.motion_nav.motion_worker.multiprocessing.get_context",
            return_value=context,
        ):
            worker = MotionSolverWorker()
        installed = first._on_queue_feeder_error
        closure = () if installed.__closure__ is None else tuple(
            cell.cell_contents for cell in installed.__closure__
        )
        self.assertNotIn(worker, closure)
        owner_refs = [item for item in closure if isinstance(item, weakref.ReferenceType)]
        self.assertEqual(len(owner_refs), 1)
        self.assertIs(owner_refs[0](), worker)

        feeder = Mock(spec=threading.Thread)
        feeder.is_alive.return_value = True
        first._thread = feeder
        first._reader, first._writer = Mock(), Mock()
        with patch("mc2p.motion_nav.motion_worker.sys.platform", "linux"):
            first_close = worker.close(timeout_seconds=0.)
        self.assertTrue(first_close.timed_out)
        self.assertIs(first._on_queue_feeder_error, installed)

        feeder.is_alive.return_value = False
        with patch("mc2p.motion_nav.motion_worker.sys.platform", "linux"):
            second_close = worker.close(timeout_seconds=.05)
        self.assertFalse(second_close.timed_out)
        self.assertIs(first._on_queue_feeder_error, original)

        owner = weakref.ref(worker)
        del worker
        self.assertIsNone(owner())
        installed(OSError(errno.EBADF, "owner already released"), b"queued")
        original.assert_called_once()

    def test_real_worker_lifecycle_matrix_releases_without_cyclic_gc(self):
        scenarios = ("idle", "killed", "full", "large", "crash")
        large = b"x" * (8 * 1024 * 1024)
        process = psutil.Process()

        def resource_count():
            descriptor_or_handle = (
                process.num_handles() if os.name == "nt" else process.num_fds()
            )
            feeders = sum(
                thread.name == "QueueFeederThread"
                for thread in threading.enumerate()
            )
            children = sum(
                child.is_running() and child.status() != psutil.STATUS_ZOMBIE
                for child in process.children(recursive=True)
            )
            return descriptor_or_handle, feeders, children

        def wait_dead(worker):
            deadline = time.monotonic() + 5.
            while worker.is_alive() and time.monotonic() < deadline:
                time.sleep(.01)

        def prepare(worker, scenario):
            if scenario == "idle":
                return
            if scenario == "crash":
                worker._requests.put_nowait(large)
                wait_dead(worker)
                return
            worker._process.terminate()
            worker._process.join(5.)
            if scenario == "full":
                for index in range(16):
                    try:
                        worker._requests.put_nowait(("filler", index))
                    except queue.Full:
                        break
            elif scenario == "large":
                worker._requests.put_nowait(large)
                time.sleep(.05)

        # Warm multiprocessing's process-wide helpers before freezing counts.
        warm = MotionSolverWorker(max_pending=2)
        warm.close()
        del warm
        gc.collect()
        baseline = resource_count()
        previous_gc = gc.isenabled()
        gc.disable()
        references = []
        reports = []
        observed = baseline
        immediate_release = False
        saved_stderr_fd = os.dup(2)
        try:
            with tempfile.TemporaryFile() as captured_stderr:
                os.dup2(captured_stderr.fileno(), 2)
                for scenario in scenarios:
                    for _ in range(10):
                        worker = MotionSolverWorker(max_pending=2)
                        prepare(worker, scenario)
                        reports.append(worker.close(timeout_seconds=5.))
                        references.append(weakref.ref(worker))
                        del worker
            os.dup2(saved_stderr_fd, 2)
            os.close(saved_stderr_fd)
            saved_stderr_fd = None
            time.sleep(.2)
            observed = resource_count()
            immediate_release = all(reference() is None for reference in references)
        finally:
            if saved_stderr_fd is not None:
                os.dup2(saved_stderr_fd, 2)
                os.close(saved_stderr_fd)
            if previous_gc:
                gc.enable()
            gc.collect()
            collected = resource_count()
        self.assertTrue(immediate_release)
        self.assertTrue(all(report.live_workers == 0 for report in reports))
        self.assertTrue(all(report.live_queue_feeders == 0 for report in reports))
        self.assertEqual(observed[1:], baseline[1:])
        if os.name != "nt":
            self.assertEqual(observed[0], baseline[0])
            self.assertEqual(collected, baseline)
        else:
            # Windows multiprocessing owns process/semaphore handles outside
            # the worker object's reference graph.  Their count is diagnostic;
            # immediate worker release plus zero live feeders/children is the
            # formal no-cycle assertion on the project platform.
            self.assertGreaterEqual(observed[0], baseline[0])
            self.assertEqual(collected[1:], baseline[1:])

    def test_worker_transfer_keeps_one_receiver(self):
        from mc2p.motion_nav.navigation_session import NavigationSession
        from mc2p.motion_nav.navigation_lifecycle import NavigationTransitionAction
        from tests.motion_nav import test_navigation_session as fixtures
        worker, planner = QueuedWorker(), fixtures._InlinePlanner()
        session = NavigationSession("lifecycle-original", fixtures.NavigationSessionTests().profiles(),
                                    planner_worker=planner, motion_worker=worker, clock_ns=lambda: 1_000_000_000)
        inbox = session._motion_result_inbox
        self.addCleanup(inbox.close)
        inbox.attach_worker(worker)
        self.assertTrue(inbox.wait_for_receiver(timeout=10))
        receiver = inbox.receiver_thread_id
        session._transition(NavigationTransitionAction.MARK_FAILED, "terminal_for_transfer")
        successor = session.spawn_successor("lifecycle-successor", task_id="successor-task")
        self.addCleanup(successor._motion_result_inbox.close)
        self.addCleanup(successor.close)
        self.assertIs(successor._motion_result_inbox, inbox)
        self.assertEqual(inbox.receiver_thread_id, receiver)
        self.assertTrue(inbox._receiver.is_alive())
        self.assertTrue(worker.is_alive())
        session.close()
        self.assertTrue(inbox._receiver.is_alive(), "old shell cannot close the transferred service")
        other = MotionResultInbox()
        self.addCleanup(other.close)
        with self.assertRaises(ContractViolation):
            other.attach_worker(worker)

    def test_full_native_request_queue_and_feeder_close_are_bounded(self):
        worker = MotionSolverWorker(max_pending=2)
        self.addCleanup(worker.close)
        worker._process.terminate()
        worker._process.join(3)
        job = self.ordinary_job()
        self.assertTrue(worker.submit(job))
        self.assertTrue(worker.submit(job))
        self.assertFalse(worker.submit(job), "a full native FIFO cannot overwrite old jobs")
        started = time.monotonic()
        stderr = io.StringIO()
        with redirect_stderr(stderr):
            report = worker.close()
        self.assertLess(time.monotonic() - started, 5.1)
        self.assertEqual(report.live_workers + report.live_queue_feeders, 0)
        self.assertNotEqual(report.worker_exit_code, 0)
        self.assertEqual(stderr.getvalue(), "", "queue teardown raised an unhandled exception")
        self.assertLessEqual(report.expected_close_feeder_errors, 2)
        self.assertEqual(report.unexpected_feeder_errors, 0)

    def test_windows_send_published_after_pipe_close_is_cancelled(self):
        import sys
        if sys.platform != "win32":
            self.skipTest("the send-overlapped publication race is Windows specific")
        feeder = Mock(spec=threading.Thread)
        feeder.is_alive.return_value = True
        writer = Mock()
        writer._send_ov = None
        pending = Mock()
        # The first endpoint close sees no overlapped send. Its subsequent
        # bounded join observes the send published by the existing feeder.
        def joined(_timeout):
            writer._send_ov = pending
        feeder.join.side_effect = joined
        pending.cancel.side_effect = lambda: setattr(feeder.is_alive, "return_value", False)
        channel = Mock()
        channel._writer, channel._thread = writer, feeder
        worker = MotionSolverWorker.__new__(MotionSolverWorker)
        worker._closed = False
        worker._process = worker._results = None
        worker._requests = channel
        report = worker.close()
        self.assertTrue(pending.cancel.called, "the send published after close still blocks the feeder")
        self.assertEqual(report.live_queue_feeders, 0)
        self.assertFalse(report.timed_out)

    def test_windows_feeder_cancel_precedes_writer_handle_close(self):
        import sys
        if sys.platform != "win32":
            self.skipTest("the overlapped write handle is Windows specific")
        closed = threading.Event()
        feeder = Mock(spec=threading.Thread)
        feeder.is_alive.return_value = True
        writer = Mock()
        writer._send_ov = None
        writer.close.side_effect = closed.set
        pending = Mock()
        def joined(_timeout):
            writer._send_ov = pending
        def cancelled():
            if closed.is_set():
                raise OSError(6, "the write handle is already closed")
            writer.close()  # The existing feeder consumes its sentinel.
            feeder.is_alive.return_value = False
        feeder.join.side_effect = joined
        pending.cancel.side_effect = cancelled
        channel = Mock()
        channel._writer, channel._thread = writer, feeder
        worker = MotionSolverWorker.__new__(MotionSolverWorker)
        worker._closed = False
        worker._process = worker._results = None
        worker._requests = channel
        report = worker.close(timeout_seconds=.05)
        self.assertEqual(report.live_queue_feeders, 0, "cancelling after CloseHandle loses the event wakeup")
        self.assertTrue(closed.is_set(), "the writer must still close after feeder cancellation")

    def test_windows_feeder_consumes_sentinel_and_closes_both_ends_once(self):
        import sys
        if sys.platform != "win32":
            self.skipTest("the overlapped write handle is Windows specific")
        feeder = Mock(spec=threading.Thread)
        feeder.is_alive.return_value = True
        writer, reader, pending = Mock(), Mock(), Mock()
        writer._send_ov = None
        cancelled = threading.Event()
        pending.cancel.side_effect = cancelled.set
        def joined(_timeout):
            if not cancelled.is_set():
                writer._send_ov = pending
                return
            reader.close()
            writer.close()
            feeder.is_alive.return_value = False
        feeder.join.side_effect = joined
        channel = Mock()
        channel._writer, channel._reader, channel._thread = writer, reader, feeder
        worker = MotionSolverWorker.__new__(MotionSolverWorker)
        worker._closed = False
        worker._process = worker._results = None
        worker._requests = channel
        report = worker.close(timeout_seconds=.05)
        self.assertEqual(report.live_queue_feeders, 0)
        self.assertEqual(reader.close.call_count, 1, "the main thread raced the sentinel's reader close")
        self.assertEqual(writer.close.call_count, 1, "the main thread raced the sentinel's writer close")

    def test_posix_close_wakes_feeder_before_queue_sentinel_and_does_not_race_writer(self):
        events = []

        class Endpoint:
            def __init__(self, name):
                self.name = name
                self.closed = False
                self.underlying_close_count = 0

            def close(self):
                events.append(f"close-{self.name}")
                if not self.closed:
                    self.closed = True
                    self.underlying_close_count += 1

        reader, writer = Endpoint("reader"), Endpoint("writer")
        feeder = Mock(spec=threading.Thread)
        feeder.is_alive.return_value = True
        channel = Mock()
        channel._reader, channel._writer, channel._thread = reader, writer, feeder
        channel.close.side_effect = lambda: events.append("queue-close")

        def joined(_timeout):
            events.append("feeder-join")
            self.assertTrue(reader.closed, "closing the read end must wake a blocked POSIX writer")
            self.assertIn("queue-close", events, "the queue sentinel must precede the bounded join")
            reader.close()
            writer.close()
            feeder.is_alive.return_value = False

        feeder.join.side_effect = joined
        worker = MotionSolverWorker.__new__(MotionSolverWorker)
        worker._closed = False
        worker._process = worker._results = None
        worker._requests = channel

        with patch("mc2p.motion_nav.motion_worker.sys.platform", "linux"):
            report = worker.close(timeout_seconds=.05)

        self.assertLess(events.index("close-reader"), events.index("queue-close"))
        self.assertLess(events.index("queue-close"), events.index("feeder-join"))
        self.assertEqual(reader.underlying_close_count, 1)
        self.assertEqual(writer.underlying_close_count, 1)
        self.assertEqual(report.live_queue_feeders, 0)

    def test_posix_live_feeder_keeps_writer_until_bounded_close_reports_it(self):
        feeder = Mock(spec=threading.Thread)
        feeder.is_alive.return_value = True
        reader, writer = Mock(), Mock()
        channel = Mock()
        channel._reader, channel._writer, channel._thread = reader, writer, feeder
        worker = MotionSolverWorker.__new__(MotionSolverWorker)
        worker._closed = False
        worker._process = worker._results = None
        worker._requests = channel

        with patch("mc2p.motion_nav.motion_worker.sys.platform", "linux"):
            report = worker.close(timeout_seconds=0.)

        reader.close.assert_called_once()
        writer.close.assert_not_called()
        self.assertEqual(report.live_queue_feeders, 1)
        self.assertTrue(report.timed_out)

    def test_posix_queue_without_feeder_is_closed_by_main_thread_once(self):
        class Endpoint:
            def __init__(self):
                self.closed = False
                self.underlying_close_count = 0

            def close(self):
                if not self.closed:
                    self.closed = True
                    self.underlying_close_count += 1

        reader, writer = Endpoint(), Endpoint()
        channel = Mock()
        channel._reader, channel._writer, channel._thread = reader, writer, None
        worker = MotionSolverWorker.__new__(MotionSolverWorker)
        worker._closed = False
        worker._process = worker._results = None
        worker._requests = channel

        with patch("mc2p.motion_nav.motion_worker.sys.platform", "linux"):
            first = worker.close(timeout_seconds=.05)
            second = worker.close(timeout_seconds=.05)

        self.assertEqual(reader.underlying_close_count, 1)
        self.assertEqual(writer.underlying_close_count, 1)
        self.assertTrue(first.fully_released)
        self.assertTrue(second.fully_released)

    def test_posix_expected_broken_pipe_is_structured_but_other_errors_still_report(self):
        context = Mock()
        context.Process.return_value.pid = None
        context.Process.return_value.is_alive.return_value = False
        first, second = Mock(), Mock()
        context.Queue.side_effect = (first, second)
        original = first._on_queue_feeder_error

        with patch("mc2p.motion_nav.motion_worker.sys.platform", "linux"), patch(
            "mc2p.motion_nav.motion_worker.multiprocessing.get_context",
            return_value=context,
        ):
            worker = MotionSolverWorker()
            try:
                handler = first._on_queue_feeder_error
                self.assertIsNot(handler, original)
                worker._closed = True
                handler(BrokenPipeError(errno.EPIPE, "expected close wakeup"), b"queued")
                handler(OSError(errno.EBADF, "unexpected close error"), b"queued")
                report = worker.close()
            finally:
                worker.close()

        self.assertEqual(original.call_count, 1)
        self.assertEqual(report.expected_close_feeder_errors, 1)
        self.assertEqual(report.unexpected_feeder_errors, 1)

    def test_expected_close_feeder_errors_are_counted_and_other_errors_are_logged(self):
        context = Mock()
        context.Process.return_value.pid = None
        context.Process.return_value.is_alive.return_value = False
        first, second = Mock(), Mock()
        context.Queue.side_effect = (first, second)
        logger = first._on_queue_feeder_error
        with patch("mc2p.motion_nav.motion_worker.multiprocessing.get_context", return_value=context):
            worker = MotionSolverWorker()
        try:
            first._on_queue_feeder_error(OSError(errno.EPIPE, "outside close"), b"first")
            self.assertEqual(logger.call_count, 1)
            worker._closed = True
            first._on_queue_feeder_error(OSError(errno.EPIPE, "expected close cancellation"), b"second")
            self.assertEqual(logger.call_count, 1, "only the expected close error is kept as a diagnostic")
            first._on_queue_feeder_error(OSError(6, "unexpected handle error"), b"third")
            self.assertEqual(logger.call_count, 2, "an unexpected teardown error must retain the original handler")
            report = worker.close()
            self.assertEqual(report.expected_close_feeder_errors, 1)
            self.assertEqual(report.unexpected_feeder_errors, 2)
        finally:
            worker.close()


    def test_close_with_blocked_port_uses_the_existing_receiver_and_returns(self):
        entered, release = threading.Event(), threading.Event()
        worker = QueuedWorker()
        original = worker.close
        def blocked_close():
            entered.set()
            if not release.wait(10):
                raise AssertionError("worker close test barrier was not released")
            original()
        worker.close = blocked_close
        inbox = MotionResultInbox(worker=worker)
        self.addCleanup(inbox.close)
        started = time.monotonic()
        try:
            report = inbox.close(timeout_seconds=.05)
            self.assertLess(time.monotonic() - started, .5)
            self.assertTrue(entered.is_set())
            self.assertTrue(report.timed_out)
            self.assertEqual((report.live_workers, report.live_receivers), (1, 1))
        finally:
            release.set()
            inbox._receiver.join(10)
        self.assertTrue(inbox.close(timeout_seconds=.5).fully_released)

    def test_inbox_constructor_exception_returns_worker_claim(self):
        worker = QueuedWorker()
        with patch("mc2p.motion_nav.motion_worker.threading.Thread.start", side_effect=RuntimeError("receiver refused")):
            with self.assertRaisesRegex(RuntimeError, "receiver refused"):
                MotionResultInbox(worker=worker)
        self.assertTrue(worker.is_alive(), "failed construction cannot close an explicitly borrowed worker")
        inbox = MotionResultInbox(worker=worker)
        self.addCleanup(inbox.close)
        self.assertTrue(inbox.wait_for_receiver(timeout=10))


if __name__ == "__main__":
    unittest.main()
