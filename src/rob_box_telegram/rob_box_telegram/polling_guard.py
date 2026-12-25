"""Polling lock and Conflict recovery for the Telegram bot (issue #5061).

Telegram allows exactly one ``getUpdates`` consumer per bot token. A second
consumer (a check that constructed ``TelegramNode()`` inside the live
container, or a second process with the same token) makes Telegram answer the
first with ``409 Conflict: terminated by other getUpdates request``.
``python-telegram-bot`` survives that and a broken connection by itself: it
asks again after a pause of 1 to 30 s. While the second consumer runs, it takes
the incoming messages, so the bot looks healthy and hears nothing.

What is decided here, not in a prompt (ADR-0148):

* a file lock held for the whole polling lifetime — the second instance in the
  same container fails before it opens a network connection;
* the log line for every failed request: a ``Conflict`` is an error in plain
  words, a broken connection is a warning (issue #7185);
* a watchdog over the updater task — the library gives polling up on a rejected
  token; whatever ends the task, polling is restarted with backoff.
"""

from __future__ import annotations

import asyncio
import fcntl
import os
from typing import Callable, Optional, TextIO

from . import bot_errors

# One lock per container: both the live bot and a ``docker exec`` check share
# the container filesystem, so the second one sees the lock the first holds.
POLLING_LOCK_PATH = os.environ.get("TELEGRAM_POLLING_LOCK", "/tmp/rob_box_telegram_polling.lock")

# Backoff between bot starts that a Conflict broke. Capped: a foreign
# consumer may hold the token for a long time, and we must not hammer
# getUpdates. Unbounded attempts — the channel must come back on its own once
# the other consumer is gone; a finite cap would leave it dead again.
CONFLICT_BACKOFF_START_S = 5.0
CONFLICT_BACKOFF_CAP_S = 60.0

# Backoff between bot starts that anything else broke: 5, 10, 15 … 60 s.
RESTART_STEP_S = 5.0
RESTART_CAP_S = 60.0

CONFLICT_LOG = (
    "Telegram Conflict (409): another getUpdates is running on this bot token "
    "and takes the incoming messages. Polling keeps asking and comes back once "
    "the other one stops. Do not start a second TelegramNode in this container "
    "— it takes messages away from the live bot."
)

# How long the leftover tasks of a polling attempt get to finish before its
# loop is closed. The chat echo worker takes the turn indicator off the chat
# through Bot API when cancelled; if polling died because the network is down
# that call hangs, and getting polling back matters more than a tidy chat.
LOOP_DRAIN_TIMEOUT_S = 5.0

LOOP_DRAIN_STUCK_LOG = (
    "{count} task(s) of the Telegram loop did not finish within {timeout:g}s after cancellation; "
    "closing the loop over them"
)

LOCK_HELD_LOG = (
    "Telegram polling lock is already held ({path}): another instance in this "
    "container is the bot. This process will NOT call getUpdates. Check the "
    "face owner with `ros2 service call /perception/people ...` from "
    "avatar-supervisor, never by constructing TelegramNode()."
)


class PollingLockHeld(RuntimeError):
    """Another instance in this container already owns the polling lock."""

    def __init__(self, path: str) -> None:
        super().__init__(LOCK_HELD_LOG.format(path=path))
        self.path = path


class PollingLock:
    """Exclusive ``flock`` held for the lifetime of one polling session.

    The descriptor stays open: the kernel drops the lock when the process
    exits, including a crash, so a restarted container is never stuck behind
    its own stale lock.
    """

    def __init__(self, path: str = POLLING_LOCK_PATH) -> None:
        self.path = path
        self._fh: Optional[TextIO] = None

    def acquire(self) -> None:
        fh = open(self.path, "a+")  # noqa: SIM115 — closed in release(), or by process exit
        try:
            fcntl.flock(fh.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError as exc:
            fh.close()
            raise PollingLockHeld(self.path) from exc
        fh.seek(0)
        fh.truncate()
        fh.write(f"{os.getpid()}\n")
        fh.flush()
        self._fh = fh

    def release(self) -> None:
        fh, self._fh = self._fh, None
        if fh is None:
            return
        try:
            fcntl.flock(fh.fileno(), fcntl.LOCK_UN)
        finally:
            fh.close()

    def __enter__(self) -> "PollingLock":
        self.acquire()
        return self

    def __exit__(self, *_exc) -> None:
        self.release()


def is_conflict(exc: BaseException) -> bool:
    """``telegram.error.Conflict``, including one wrapped by the library."""
    seen = set()
    current: Optional[BaseException] = exc
    while current is not None and id(current) not in seen:
        seen.add(id(current))
        if type(current).__name__ == "Conflict":
            return True
        current = current.__cause__ or current.__context__
    return False


def conflict_backoff_s(attempt: int) -> float:
    """5, 10, 20, 40, then 60 seconds — ``attempt`` counts from 1."""
    growth = CONFLICT_BACKOFF_START_S * (2 ** max(0, attempt - 1))
    return min(growth, CONFLICT_BACKOFF_CAP_S)


async def watch_polling(updater_task: "asyncio.Task[object]", poll_s: float = 1.0) -> bool:
    """``True`` once the updater task has ended, ``False`` after one quiet tick.

    ``asyncio.wait`` (not ``wait_for``): a timeout must not cancel the polling
    task it is only observing.
    """
    done, _pending = await asyncio.wait({updater_task}, timeout=poll_s)
    return updater_task in done


def _warn(log, message: str) -> None:
    if log is not None:
        log.warning(message)


def _error(log, message: str) -> None:
    if log is not None:
        log.error(message)


def poll_error_reporter(log) -> Callable[[Exception], None]:
    """``error_callback`` for ``Updater.start_polling``: one line per failed ``getUpdates``.

    Without it the library writes an ERROR with a hundred lines of traceback for every broken connection.
    """

    def report(exc: Exception) -> None:
        if is_conflict(exc):
            _error(log, CONFLICT_LOG)
        elif bot_errors.is_network_trouble(exc):
            _warn(log, f"{bot_errors.UNREACHABLE} ({bot_errors.cause_of(exc)}): polling asks again on its own")
        else:
            _error(log, f"Polling for updates failed: {bot_errors.trace_of(exc)}")

    return report


def polling_task(updater) -> "Optional[asyncio.Task[object]]":
    """The task that calls ``getUpdates``. The library has no public access to it; a test on the real library
    keeps the name of the private field honest."""
    return getattr(updater, "_Updater__polling_task", None)


def _why_ended(task: "asyncio.Task[object]") -> BaseException:
    error = None if task.cancelled() else task.exception()
    return error or RuntimeError("the polling task ended on its own")


async def hold_polling(updater, running: Callable[[], bool], log=None) -> None:
    """Stay here while polling is alive and ``running()``. The end of the polling task is raised, even a clean
    one: ``getUpdates`` has stopped, and the caller has to start the bot again (issue #5061)."""
    task = polling_task(updater)
    if task is None:
        _warn(log, "python-telegram-bot hides its polling task: if polling dies, nobody will notice")
        while running():
            await asyncio.sleep(1.0)
        return
    while running():
        if await watch_polling(task):
            raise _why_ended(task)


def report_restart(log, exc: BaseException, attempt: int) -> float:
    """Say why the bot is being started again and return the pause before that, in seconds."""
    if is_conflict(exc):
        pause_s = conflict_backoff_s(attempt)
        _error(log, f"{CONFLICT_LOG} (attempt {attempt}, retry in {pause_s:.0f}s)")
        return pause_s
    pause_s = min(RESTART_STEP_S * attempt, RESTART_CAP_S)
    cause = bot_errors.cause_of(exc)
    if bot_errors.is_network_trouble(exc):
        _warn(log, f"{bot_errors.UNREACHABLE} ({cause}): bot start {attempt} failed, retry in {pause_s:.0f}s")
    else:
        _error(log, f"Bot crashed ({attempt}): {cause}. Retry in {pause_s:.0f}s")
    return pause_s


async def stop_app(app, log=None) -> None:
    """Stop the application step by step. ``updater.stop()`` raises whatever polling died with, and the steps
    after it still have to run: they close the connections of this attempt."""
    for name, step in (("updater.stop", app.updater.stop), ("stop", app.stop), ("shutdown", app.shutdown)):
        try:
            await step()
        except Exception as exc:  # noqa: BLE001 — the next step must still run
            _warn(log, f"stopping the bot, {name}: {bot_errors.cause_of(exc)}")


def _report(finished, stuck, log, timeout_s: float) -> None:
    """Look at how the cancelled tasks ended. An error nobody retrieved is reported again when the task is
    garbage-collected ("Task exception was never retrieved"), so it is retrieved and logged here."""
    errors = [task.exception() for task in finished if not task.cancelled() and task.exception() is not None]
    for error in errors:
        _warn(log, f"a task of the Telegram loop failed while being shut down: {error!r}")
    if stuck:
        _warn(log, LOOP_DRAIN_STUCK_LOG.format(count=len(stuck), timeout=timeout_s))


async def cancel_and_wait(
    task: "Optional[asyncio.Task[object]]", log=None, timeout_s: float = LOOP_DRAIN_TIMEOUT_S
) -> None:
    """Cancel ``task`` and wait until it has dealt with the cancellation (issue #6491).

    ``task.cancel()`` only asks: the ``CancelledError`` is delivered when the loop runs the task again. The chat
    echo worker takes the turn indicator off the chat in its ``except CancelledError``, so it needs that turn of
    the loop — and it must get there before the loop shutdown cancels it a second time, which would interrupt
    the cleanup half-way.
    """
    if task is None:
        return
    task.cancel()
    finished, stuck = await asyncio.wait({task}, timeout=timeout_s)
    _report(finished, stuck, log, timeout_s)


def _drain(loop: asyncio.AbstractEventLoop, log, timeout_s: float) -> None:
    """Cancel every task still alive on ``loop`` and run the loop until they end (or ``timeout_s`` passes)."""
    pending = [task for task in asyncio.all_tasks(loop) if not task.done()]
    for task in pending:
        task.cancel()
    if pending:
        finished, stuck = loop.run_until_complete(asyncio.wait(pending, timeout=timeout_s))
        _report(finished, stuck, log, timeout_s)
    loop.run_until_complete(loop.shutdown_asyncgens())


def close_loop(loop: asyncio.AbstractEventLoop, log=None, timeout_s: float = LOOP_DRAIN_TIMEOUT_S) -> None:
    """Close the loop of one polling attempt the way ``asyncio.run`` does: cancel what is left, wait, close.

    A bare ``loop.close()`` took down whatever was still pending on the loop (issue #6491): the chat echo
    worker left behind when ``Application.initialize()`` failed, the tasks ``Application.start()`` had started
    when ``start_polling`` failed. Each such failure wrote ``Task was destroyed but it is pending!`` and
    ``RuntimeError: Event loop is closed`` to the log.

    Never raises: the caller is the retry loop, and a failure here must not cost the bot its polling thread.
    """
    if loop.is_closed():
        return
    try:
        _drain(loop, log, timeout_s)
    except Exception as exc:  # noqa: BLE001 — whatever the leftovers do, the loop is closed and polling restarts
        _warn(log, f"shutting down the Telegram loop failed ({exc!r}); closing it as it is")
    finally:
        loop.close()
