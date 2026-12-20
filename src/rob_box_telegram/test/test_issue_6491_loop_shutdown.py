#!/usr/bin/env python3
"""Issue #6491 — a polling attempt must not leave tasks behind when its loop is closed.

On the robot every polling failure put this into the ``telegram-bot`` log:

    Task was destroyed but it is pending!
    task: <Task pending name='Task-2' coro=<TelegramNode._chat_echo_worker() ...>>
    RuntimeError: Event loop is closed

The chat echo worker was either left behind by a failed ``initialize()`` or
cancelled without being awaited, and the loop was closed over it. Its own
cleanup on cancellation (``ChatSender.close``: take the turn indicator off the
chat) therefore never ran. These tests drive the real ``_run_telegram_loop``
with a worker that records what reached it.
"""

from __future__ import annotations

import asyncio
import gc
import logging
import os
import sys
import unittest
from unittest.mock import AsyncMock, MagicMock, patch

# The conflict-recovery tests already install the rclpy/telegram fakes and the
# fake application; reuse them instead of a third, divergent shim.
sys.path.insert(0, os.path.dirname(__file__))
import test_issue_5061_conflict_recovery as recovery  # noqa: E402

from rob_box_telegram import polling_guard  # noqa: E402
from rob_box_telegram.telegram_node import TelegramNode  # noqa: E402

node_mod = recovery.node_mod


class _Record:
    """What the echo workers of all polling attempts went through."""

    def __init__(self):
        self.tasks = []
        self.cancelled = 0
        self.cleaned = 0


def _node_with_recording_worker(record: _Record):
    """The stubbed node of the recovery tests, with a worker shaped like the real one:
    it waits for the queue and, when cancelled, does cleanup that still needs the loop."""
    node = recovery._node_for_run()

    async def worker():
        record.tasks.append(asyncio.current_task())
        try:
            await asyncio.sleep(3600)
        except asyncio.CancelledError:
            record.cancelled += 1
            await asyncio.sleep(0)  # ``ChatSender.close`` awaits Bot API here
            record.cleaned += 1

    node._chat_echo_worker = worker
    return node


class _AsyncioErrors(logging.Handler):
    """Collects what asyncio reports about tasks destroyed with their loop."""

    def __init__(self):
        super().__init__(level=logging.ERROR)
        self.messages = []

    def emit(self, record):
        self.messages.append(record.getMessage())


def _run_loop(node, app, lock_name: str, attempts: int) -> None:
    lock_path = f"/tmp/lock6491_{lock_name}_{os.getpid()}"
    with patch.object(polling_guard, "POLLING_LOCK_PATH", lock_path), patch.object(
        node_mod.Application, "builder", return_value=recovery._builder_for(app)
    ), patch.object(node_mod, "publish_menu", AsyncMock()), patch.object(
        node_mod.rclpy, "ok", recovery._FiniteOk(attempts)
    ):
        TelegramNode._run_telegram_loop(node, "token")
    # The live bot keeps the polling lock for the life of the process; a test gives it back.
    node._polling_lock.release()
    os.remove(lock_path)


class LoopShutdownTest(unittest.TestCase):
    def setUp(self):
        self._errors = _AsyncioErrors()
        logging.getLogger("asyncio").addHandler(self._errors)
        self.addCleanup(logging.getLogger("asyncio").removeHandler, self._errors)

    def _assert_nothing_destroyed(self):
        gc.collect()
        destroyed = [message for message in self._errors.messages if "Task was destroyed" in message]
        self.assertEqual(destroyed, [], "a task went down with its loop while still pending")

    def test_failed_initialize_does_not_leave_the_worker_behind(self):
        """``initialize()`` times out (robot log 15.12 12:13Z): the worker was created before it and nothing
        took it down."""
        record = _Record()
        node = _node_with_recording_worker(record)
        app = recovery._app_with(recovery._QuietUpdater())
        app.initialize = AsyncMock(side_effect=RuntimeError("Timed out"))

        _run_loop(node, app, "init", attempts=2)

        self.assertEqual(len(record.tasks), 2, "expected one worker per polling attempt")
        self.assertTrue(all(task.done() for task in record.tasks), "a worker is still pending after its loop closed")
        self.assertEqual(record.cancelled, 2)
        self.assertEqual(record.cleaned, 2, "the worker's cleanup on cancellation did not run")
        self._assert_nothing_destroyed()

    def test_polling_failure_lets_the_cancelled_worker_finish(self):
        """Polling dies mid-flight (robot log 17.12 16:05Z): the worker was cancelled but never awaited, so the
        cancellation — and the removal of the turn indicator — never reached it."""
        record = _Record()
        node = _node_with_recording_worker(record)
        app = recovery._app_with(recovery._DyingUpdater([RuntimeError("Timed out")] * 5))

        _run_loop(node, app, "polling", attempts=4)

        self.assertGreaterEqual(len(record.tasks), 2, "polling was not restarted")
        self.assertTrue(all(task.done() for task in record.tasks), "a worker is still pending after its loop closed")
        self.assertEqual(record.cancelled, len(record.tasks), "a worker was cancelled twice: cleanup interrupted")
        self.assertEqual(record.cleaned, len(record.tasks), "the worker's cleanup on cancellation did not run")
        self._assert_nothing_destroyed()

    def test_failed_start_polling_takes_down_what_start_left_running(self):
        """``app.start()`` succeeded and left a task running, ``start_polling`` failed: nobody stops the
        application on that path, so its task must be taken down with the loop too."""
        record = _Record()
        node = _node_with_recording_worker(record)
        updater = MagicMock()
        updater.start_polling = AsyncMock(side_effect=RuntimeError("Timed out"))
        updater.stop = AsyncMock()
        app = recovery._app_with(updater)
        background = []

        async def start():
            background.append(asyncio.create_task(asyncio.sleep(3600)))

        app.start = start

        _run_loop(node, app, "start", attempts=1)

        self.assertEqual(len(background), 1)
        self.assertTrue(background[0].cancelled(), "a task started by the application outlived its loop")
        self._assert_nothing_destroyed()


class CancelAndWaitTest(unittest.TestCase):
    def test_the_task_finishes_its_cleanup_before_the_call_returns(self):
        async def scenario():
            steps = []

            async def worker():
                try:
                    await asyncio.sleep(3600)
                except asyncio.CancelledError:
                    await asyncio.sleep(0)
                    steps.append("cleaned")

            task = asyncio.create_task(worker())
            await asyncio.sleep(0)
            await polling_guard.cancel_and_wait(task)
            return task.done(), steps

        self.assertEqual(asyncio.run(scenario()), (True, ["cleaned"]))

    def test_no_task_is_fine(self):
        asyncio.run(polling_guard.cancel_and_wait(None))

    def test_a_stuck_task_is_reported_and_left_to_the_loop_shutdown(self):
        async def scenario():
            async def stubborn():
                try:
                    await asyncio.sleep(3600)
                except asyncio.CancelledError:
                    await asyncio.sleep(3600)  # the Bot API call that does not come back

            task = asyncio.create_task(stubborn())
            await asyncio.sleep(0)
            log = MagicMock()
            await polling_guard.cancel_and_wait(task, log, timeout_s=0.05)
            still_pending = not task.done()
            task.cancel()  # what the loop shutdown does next: the second cancellation ends it
            await asyncio.wait({task})
            return still_pending, task.cancelled(), str(log.warning.call_args)

        still_pending, cancelled, warning = asyncio.run(scenario())
        self.assertTrue(still_pending)
        self.assertTrue(cancelled)
        self.assertIn("1 task(s)", warning)


class CloseLoopTest(unittest.TestCase):
    def test_a_task_that_ignores_cancellation_does_not_block_the_restart(self):
        """Removing the indicator goes through Bot API; with the network down it may hang. The loop is closed
        after the timeout anyway, and the log says how many tasks were abandoned."""
        loop = asyncio.new_event_loop()
        release = []

        async def stubborn():
            try:
                await asyncio.sleep(3600)
            except asyncio.CancelledError:
                gate = asyncio.get_running_loop().create_future()
                release.append(gate)
                await gate  # cleanup that never comes back

        task = loop.create_task(stubborn())
        loop.run_until_complete(asyncio.sleep(0))
        log = MagicMock()

        polling_guard.close_loop(loop, log, timeout_s=0.05)

        self.assertTrue(loop.is_closed())
        self.assertFalse(task.done())
        self.assertEqual(log.warning.call_count, 1)
        self.assertIn("1 task(s)", str(log.warning.call_args))
        task._log_destroy_pending = False  # abandoned on purpose: keep the test output quiet

    def test_a_failing_leftover_task_is_reported_not_raised(self):
        loop = asyncio.new_event_loop()

        async def fails_on_cancel():
            try:
                await asyncio.sleep(3600)
            except asyncio.CancelledError:
                raise ValueError("cleanup blew up") from None

        loop.create_task(fails_on_cancel())
        loop.run_until_complete(asyncio.sleep(0))
        log = MagicMock()

        polling_guard.close_loop(loop, log)

        self.assertTrue(loop.is_closed())
        self.assertIn("cleanup blew up", str(log.warning.call_args))

    def test_closing_twice_and_an_idle_loop_are_fine(self):
        loop = asyncio.new_event_loop()
        polling_guard.close_loop(loop)
        self.assertTrue(loop.is_closed())
        polling_guard.close_loop(loop)  # the retry branch may see a loop that is already closed


if __name__ == "__main__":
    unittest.main()
