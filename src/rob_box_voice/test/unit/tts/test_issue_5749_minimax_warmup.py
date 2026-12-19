"""#5749 - прогрев MiniMax при старте ``tts_node``: провайдер, клиент и TTS-loop - до первой фразы, а не в её сроке.

Робот: первая фраза после старта не укладывалась в срок первого звука трижды из четырёх (13.12 19:19, 14.12 11:37,
15.12 07:55 UTC) - MiniMax помечался мёртвым на 30 с, первые фразы звучали голосом Яндекса. Здесь: прогрев идёт на
переданном loop, касается API клиентом провайдера, пишет время в журнал и никого не помечает.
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
from rob_box_voice.core.minimax_warmup import PROBE_TIMEOUT_S, start_minimax_warmup, wanted, warm_minimax  # noqa: E402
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


@pytest.fixture
def loop():
    """Отдельный вечный loop в потоке - как ``_ensure_tts_loop`` у узла."""
    running = asyncio.new_event_loop()
    thread = threading.Thread(target=running.run_forever, daemon=True)
    thread.start()
    yield running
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


# -- узел ------------------------------------------------------------------------------------------------------------


def test_tts_node_starts_the_warmup_after_the_minimax_fields():
    source = Path(sys.modules[TTSNode.__module__].__file__).read_text(encoding="utf-8")
    fields = source.index("self._minimax_shutdown_requested = False")
    start = source.index("self._minimax_warmup = start_minimax_warmup(self)")
    assert fields < start < source.index("def _ensure_minimax_provider")
    assert re.search(r"^from \.core\.minimax_warmup import start_minimax_warmup$", source, re.M)
    assert minimax_warmup.__name__.endswith("core.minimax_warmup")
