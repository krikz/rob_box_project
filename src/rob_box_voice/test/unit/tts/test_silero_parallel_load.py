"""Silero: второй поток, пришедший за моделью во время её загрузки, ждёт эту загрузку, а не получает отказ.

Запасной Silero грузится лениво (``silero_warm_load: false``): модель поднимает первая реплика, которой отказали оба
облачных провайдера. Загрузка идёт секунды (на роботе 14.12.2026 - 4,3 с). Раньше ``load()`` второго потока сразу
отвечал ``False`` («модель уже загружается»), и ``tts_node`` отвергал реплику со словами «не удалось загрузить
модель» - хотя модель через секунды была готова. Так пропадали фразы, пришедшие за время загрузки (проба хода
диалога 19.12.2026: обе служебные фразы о смене провайдера).
"""
from __future__ import annotations

import sys
import threading
from pathlib import Path
from unittest.mock import MagicMock

import pytest

_PACKAGE_ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(_PACKAGE_ROOT))

from test.unit.tts.conftest import _install_all_mocks  # noqa: E402

_install_all_mocks()

from rob_box_voice.tts_providers.silero import SileroTTSProvider  # noqa: E402

WAIT_S = 3.0


class _SlowModelFile:
    """Подмена чтения модели с диска: первая загрузка стоит, пока тест её не отпустит."""

    def __init__(self, outcomes):
        self._outcomes = list(outcomes)
        self.calls = 0
        self.entered = threading.Event()
        self.release = threading.Event()

    def __call__(self):
        self.calls += 1
        self.entered.set()
        assert self.release.wait(WAIT_S), "тест не отпустил загрузку модели"
        outcome = self._outcomes.pop(0)
        if isinstance(outcome, Exception):
            raise outcome
        return outcome


@pytest.fixture
def adapter(monkeypatch):
    monkeypatch.setitem(sys.modules, "torch", MagicMock())
    return SileroTTSProvider(logger=MagicMock())


def _load_in_thread(adapter):
    """``load()`` в своём потоке: ``(поток, список с ответом)``."""
    answers = []
    thread = threading.Thread(target=lambda: answers.append(adapter.load()), daemon=True)
    thread.start()
    return thread, answers


def test_second_caller_waits_for_the_load_in_progress(adapter):
    """Модель грузит первый поток - второй дожидается её и получает ``True``; с диска модель читается один раз."""
    model = object()
    slow = adapter._load_from_resource_pack = _SlowModelFile([model])
    first, first_answer = _load_in_thread(adapter)
    assert slow.entered.wait(WAIT_S)

    second, second_answer = _load_in_thread(adapter)
    second.join(0.2)
    assert second_answer == [], "второй поток получил ответ, пока модель ещё грузится"

    slow.release.set()
    first.join(WAIT_S)
    second.join(WAIT_S)
    assert (first_answer, second_answer) == ([True], [True])
    assert adapter.model is model
    assert slow.calls == 1


def test_second_caller_retries_when_the_load_it_waited_for_failed(adapter):
    """Загрузка первого потока сорвалась - второй после ожидания пробует сам, как пробовал бы следующий вызов."""
    model = object()
    slow = adapter._load_from_resource_pack = _SlowModelFile([OSError("диск не ответил"), model])
    first, first_answer = _load_in_thread(adapter)
    assert slow.entered.wait(WAIT_S)
    second, second_answer = _load_in_thread(adapter)

    slow.release.set()
    first.join(WAIT_S)
    second.join(WAIT_S)

    assert (first_answer, second_answer) == ([False], [True])
    assert adapter.model is model
    assert slow.calls == 2
