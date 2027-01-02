"""#5749, #7011 - прогрев MiniMax при старте ``tts_node`` и пульс: соединение готово и к первой фразе, и после паузы.

Робот: первая фраза после старта не укладывалась в срок первого звука трижды из четырёх (13.12 19:19, 14.12 11:37,
15.12 07:55 UTC) - MiniMax помечался мёртвым на 30 с, первые фразы звучали голосом Яндекса. Здесь: прогрев идёт на
переданном loop, касается API клиентом провайдера, пишет время в журнал и никого не помечает.

Пульс (#7011): после паузы в разговоре соединение остывало, и при занятом туннеле площадки новое не успевало к сроку
первого звука. Здесь: удар раз в ``BEAT_S`` - чаще, чем клиент закрывает простаивающее соединение; отказ - строка
журнала; узел уходит - пульс снят.
"""

from __future__ import annotations

import asyncio
import re
import sys
import threading
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import MagicMock

import pytest

_PACKAGE_ROOT = Path(__file__).resolve().parents[3]  # rob_box_voice/
sys.path.insert(0, str(_PACKAGE_ROOT))

from test.unit.tts.conftest import _install_all_mocks  # noqa: E402

_install_all_mocks()

from rob_box_voice.core import minimax_warmup  # noqa: E402
from rob_box_voice.core.minimax_warmup import (  # noqa: E402
    BEAT_S,
    BEAT_TIMEOUT_S,
    PROBE_TIMEOUT_S,
    SLOW_BEAT_S,
    keep_warm,
    start_minimax_warmup,
    stop_minimax_pulse,
    wanted,
    warm_minimax,
)
from rob_box_voice.tts_node import TTSNode  # noqa: E402

BASE_URL = "https://api.minimax.io"


class _Client:
    """Клиент провайдера: запоминает запросы, отвечает кодом или исключением."""

    def __init__(self, status=404, error=None, delay_s=0.0):
        self.calls = []
        self.status, self.error, self.delay_s = status, error, delay_s

    async def head(self, url, timeout):
        self.calls.append((url, timeout))
        if self.delay_s:
            await asyncio.sleep(self.delay_s)
        if self.error is not None:
            raise self.error
        return SimpleNamespace(status_code=self.status)


def _node(chain=("minimax", "yandex", "silero"), key="ключ", client=None, provider_error=None):
    provider = SimpleNamespace(_client=client or _Client(), _base_url=BASE_URL)
    ensure = MagicMock(side_effect=provider_error) if provider_error else MagicMock(return_value=provider)
    return SimpleNamespace(
        provider_chain=list(chain),
        minimax_api_key=key,
        _ensure_minimax_provider=ensure,
        _mark_provider_dead=MagicMock(),
        _publish_provider_state=MagicMock(),
        get_logger=MagicMock(),
        provider=provider,
    )


async def _drop_the_rest():
    rest = [task for task in asyncio.all_tasks() if task is not asyncio.current_task()]
    for task in rest:
        task.cancel()
    await asyncio.gather(*rest, return_exceptions=True)


@pytest.fixture
def loop():
    """Отдельный вечный loop в потоке - как ``_ensure_tts_loop`` у узла."""
    running = asyncio.new_event_loop()
    thread = threading.Thread(target=running.run_forever, daemon=True)
    thread.start()
    yield running
    asyncio.run_coroutine_threadsafe(_drop_the_rest(), running).result(timeout=5)  # пульс живёт до остановки узла
    running.call_soon_threadsafe(running.stop)
    thread.join(timeout=5)
    running.close()


def _log_lines(node, level):
    return [c.args[0] for c in getattr(node.get_logger.return_value, level).call_args_list]


# -- когда прогрев нужен ---------------------------------------------------------------------------------------------


@pytest.mark.parametrize(
    "chain,key,expected",
    [
        (("minimax", "yandex", "silero"), "ключ", True),
        (("yandex", "minimax", "silero"), "ключ", False),
        (("silero",), "ключ", False),
        ((), "ключ", False),
        (("minimax", "yandex", "silero"), "", False),
    ],
)
def test_wanted_only_for_minimax_first_with_a_key(chain, key, expected):
    assert wanted(_node(chain=chain, key=key)) is expected


def test_not_wanted_means_no_task_and_no_loop(loop):
    factory = MagicMock(return_value=loop)
    assert start_minimax_warmup(_node(chain=("yandex", "minimax")), loop_factory=factory) is None
    factory.assert_not_called()


# -- сам прогрев -----------------------------------------------------------------------------------------------------


def test_warmup_touches_the_api_with_the_provider_client_on_the_given_loop(loop):
    node = _node()
    future = start_minimax_warmup(node, loop_factory=lambda: loop)
    assert future.result(timeout=5) == 404
    node._ensure_minimax_provider.assert_called_once_with()
    assert node.provider._client.calls == [(f"{BASE_URL}/", PROBE_TIMEOUT_S)]
    line = _log_lines(node, "info")[-1]
    assert re.search(r"🔥 \[issue 5749\] прогрев MiniMax: клиент \d+\.\d\d с, ответ API \d+\.\d\d с \(HTTP 404\)", line)


def test_warmup_never_marks_the_provider_or_announces_a_provider(loop):
    for client in (_Client(), _Client(error=OSError("сеть недоступна"))):
        node = _node(client=client)
        start_minimax_warmup(node, loop_factory=lambda: loop).result(timeout=5)
        node._mark_provider_dead.assert_not_called()
        node._publish_provider_state.assert_not_called()


def test_failed_touch_is_a_warning_with_the_reason(loop):
    node = _node(client=_Client(error=OSError("сеть недоступна")))
    assert start_minimax_warmup(node, loop_factory=lambda: loop).result(timeout=5) is None
    warning = _log_lines(node, "warning")[-1]
    assert "прогрев MiniMax не удался" in warning and "OSError: сеть недоступна" in warning


def test_provider_that_cannot_be_made_is_a_warning_and_no_request(loop):
    node = _node(provider_error=RuntimeError("MiniMax provider is shutting down"))
    assert start_minimax_warmup(node, loop_factory=lambda: loop).result(timeout=5) is None
    assert "RuntimeError: MiniMax provider is shutting down" in _log_lines(node, "warning")[-1]
    assert node.provider._client.calls == []


def test_start_does_not_wait_for_the_answer(loop):
    """Узел стартует, не дожидаясь API: задача уходит на loop, ``start`` возвращает сразу."""
    node = _node(client=_Client(delay_s=0.5))
    future = start_minimax_warmup(node, loop_factory=lambda: loop)
    assert not future.done()
    assert future.result(timeout=5) == 404


def test_warm_minimax_is_a_coroutine_for_the_tts_loop():
    assert asyncio.iscoroutinefunction(warm_minimax)
    assert PROBE_TIMEOUT_S == 8.0


# -- пульс (#7011) ---------------------------------------------------------------------------------------------------


class _EndOfTest(Exception):
    """Пауза, которой уже не будет: выход из вечного цикла пульса."""


def _pulse(node, beats, between=None):
    """Прожить ``beats`` пауз пульса без ожидания; ``between(номер)`` - что случилось за паузу. Возвращает паузы."""
    pauses = []

    async def pause(seconds):
        if len(pauses) == beats:
            raise _EndOfTest
        pauses.append(seconds)
        if between is not None:
            between(len(pauses))

    with pytest.raises(_EndOfTest):
        asyncio.run(keep_warm(node, pause=pause))
    return pauses


def test_pulse_touches_the_api_after_every_pause():
    node = _node()
    assert _pulse(node, beats=3) == [BEAT_S] * 3
    assert node.provider._client.calls == [(f"{BASE_URL}/", BEAT_TIMEOUT_S)] * 3


def test_pulse_is_faster_than_the_client_closes_an_idle_connection():
    keepalive = pytest.importorskip("rob_box_llm.http_keepalive")
    assert BEAT_S + PROBE_TIMEOUT_S < keepalive.DEFAULT_KEEPALIVE_EXPIRY_S


def test_quick_beat_is_silent():
    node = _node()
    _pulse(node, beats=2)
    node.get_logger.return_value.info.assert_not_called()
    node.get_logger.return_value.warning.assert_not_called()


def test_slow_beat_leaves_the_time_in_the_log(monkeypatch):
    """Долгий ответ - улика затора: по этой строке видно, когда туннель был занят."""
    clock = iter([100.0, 100.0 + SLOW_BEAT_S + 1.1])
    monkeypatch.setattr(minimax_warmup, "time", SimpleNamespace(monotonic=lambda: next(clock)))
    node = _node()
    _pulse(node, beats=1)
    assert "пульс MiniMax 2.6 с" in _log_lines(node, "info")[-1]


def test_failed_beat_is_a_warning_and_the_pulse_goes_on():
    node = _node(client=_Client(error=OSError("сеть недоступна")))
    _pulse(node, beats=2)
    assert len(node.provider._client.calls) == 2
    warnings = _log_lines(node, "warning")
    assert len(warnings) == 2 and "OSError: сеть недоступна" in warnings[-1]


def test_pulse_never_marks_the_provider():
    """Жив ли MiniMax, решает реплика: отказ пульса не уводит голос на Яндекс."""
    for client in (_Client(), _Client(error=OSError("сеть недоступна"))):
        node = _node(client=client)
        _pulse(node, beats=2)
        node._mark_provider_dead.assert_not_called()
        node._publish_provider_state.assert_not_called()


def test_owner_took_another_voice_and_came_back():
    """Хозяин выбрал Яндекс - MiniMax не трогаем; вернул - пульс продолжается сам."""
    node = _node()

    def owner(number):
        node.provider_chain = ["yandex", "minimax"] if number == 1 else ["minimax", "yandex"]

    _pulse(node, beats=2, between=owner)
    assert len(node.provider._client.calls) == 1


def test_start_puts_the_pulse_on_the_same_loop_and_stop_takes_it_off(loop):
    node = _node()
    start_minimax_warmup(node, loop_factory=lambda: loop).result(timeout=5)
    assert not node._minimax_pulse.done()
    stop_minimax_pulse(node)
    assert node._minimax_pulse.cancelled()


def test_nothing_to_stop_when_the_pulse_was_not_started():
    stop_minimax_pulse(_node(chain=("yandex",)))


# -- узел ------------------------------------------------------------------------------------------------------------


def test_node_going_down_takes_the_pulse_off_before_the_client_is_closed():
    order = []

    class Provider:
        async def aclose(self):
            order.append("клиент закрыт")

    node = _node()
    node.minimax_provider = Provider()
    node._minimax_pulse = SimpleNamespace(cancel=lambda: order.append("пульс снят"))
    TTSNode.close_minimax_provider(node)
    assert order == ["пульс снят", "клиент закрыт"]


def test_tts_node_starts_the_warmup_after_the_minimax_fields():
    source = Path(sys.modules[TTSNode.__module__].__file__).read_text(encoding="utf-8")
    fields = source.index("self._minimax_shutdown_requested = False")
    start = source.index("self._minimax_warmup = start_minimax_warmup(self)")
    assert fields < start < source.index("def _ensure_minimax_provider")
    assert re.search(r"^from \.core\.minimax_warmup import start_minimax_warmup, stop_minimax_pulse$", source, re.M)
    assert minimax_warmup.__name__.endswith("core.minimax_warmup")
