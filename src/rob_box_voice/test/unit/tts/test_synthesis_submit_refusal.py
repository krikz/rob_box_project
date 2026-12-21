"""Отказы ограниченного пула синтеза tts_node (BLK-9): «пул полон» и «пул остановлен» - без воркера, с итогом реплики.

Перенесено из ``test/test_tts_node.py::TestSynthesisExecutorBound``: тот файл CI не собирал (``collect_ignore_glob`` в
``test/conftest.py``), а его ``setUp`` подменял ``tts_node.TTS`` времён CoquiTTS, которого в узле давно нет, - все
проверки падали ещё на подготовке. Создание пула и его потолок проверяет ``test_bounded_fanout.py``; здесь - ветки
настоящего ``TTSNode._submit_synthesis``: воркер не запущен, слот не занят, а тот, кто ждёт реплику, получил итог
(``busy`` / ``shutdown``), а не тишину.
"""
from __future__ import annotations

import sys
import threading
from pathlib import Path
from unittest.mock import MagicMock

_PACKAGE_ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(_PACKAGE_ROOT))

from test.unit.tts.conftest import _install_all_mocks  # noqa: E402

_install_all_mocks()

from rob_box_voice.tts_node import TTSNode  # noqa: E402


class _BareNode(TTSNode):
    """``TTSNode`` без тяжёлого ``__init__``: только то, что трогает ``_submit_synthesis``."""

    def __init__(self, slots: int) -> None:  # noqa: D401 - заглушка теста, без super().__init__
        self._play_seq_counter = 0
        self._next_play_seq = 1
        self._play_order_cond = threading.Condition()
        self._pending_seqs = {}
        self._play_active_seq = None
        self._synthesis_executor_shutdown = False
        self._synthesis_in_flight = 0
        self._synthesis_executor = MagicMock()
        self._synthesis_slots = threading.Semaphore(slots)
        self._publish_tts_finished = MagicMock()
        self.get_logger = MagicMock(return_value=MagicMock())


def _free_slots(node: _BareNode) -> int:
    """Сколько слотов свободно сейчас (семафор возвращается как был)."""
    taken = 0
    while node._synthesis_slots.acquire(blocking=False):
        taken += 1
    for _ in range(taken):
        node._synthesis_slots.release()
    return taken


def test_full_pool_drops_submit_and_reports_busy():
    node = _BareNode(slots=1)
    assert node._synthesis_slots.acquire(blocking=False)  # единственный слот занят

    node._submit_synthesis(MagicMock(), "speech-busy")

    node._synthesis_executor.submit.assert_not_called()
    assert node._synthesis_in_flight == 0
    node._publish_tts_finished.assert_called_once_with("speech-busy", success=False, error="busy")


def test_submit_after_shutdown_takes_no_slot_and_reports_shutdown():
    node = _BareNode(slots=2)
    node._synthesis_executor_shutdown = True

    node._submit_synthesis(MagicMock(), "speech-late")

    node._synthesis_executor.submit.assert_not_called()
    assert _free_slots(node) == 2
    node._publish_tts_finished.assert_called_once_with("speech-late", success=False, error="shutdown")


def test_executor_refusing_submit_returns_the_slot():
    """Пул остановили между проверкой и ``submit`` (снос узла): слот и счётчик возвращаются."""
    node = _BareNode(slots=2)
    node._synthesis_executor.submit.side_effect = RuntimeError("cannot schedule new futures after shutdown")

    node._submit_synthesis(MagicMock(), "speech-race")

    assert node._synthesis_in_flight == 0
    assert _free_slots(node) == 2


def test_accepted_submit_holds_a_slot_until_the_worker_is_done():
    node = _BareNode(slots=2)
    future = MagicMock()
    future.exception.return_value = None
    node._synthesis_executor.submit.return_value = future
    worker = MagicMock()

    node._submit_synthesis(worker, "speech-ok")

    submit = node._synthesis_executor.submit
    submit.assert_called_once()
    assert submit.call_args.args[0] is worker
    assert "play_seq" in submit.call_args.kwargs  # очередь воспроизведения - только ключевым аргументом
    assert node._synthesis_in_flight == 1
    assert _free_slots(node) == 1
    node._publish_tts_finished.assert_not_called()

    done_callback = future.add_done_callback.call_args.args[0]
    done_callback(future)

    assert node._synthesis_in_flight == 0
    assert _free_slots(node) == 2
