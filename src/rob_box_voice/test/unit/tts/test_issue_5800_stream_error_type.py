"""#5800 - отказ MiniMax внутри потока сохраняет свой тип: пустой тариф отдыхает 300 с и звучит «кончились деньги».

Робот, журнал ``tts_node`` 11.12.2026 19:37:21Z:

    💀 minimax помечен мёртвым на 30s (Exception: MiniMax stream: нет звука (TTSAuthError: minimax stream error 2056:
    Token Plan usage limit reached: Upgrade your Token Plan or purchase Credits for more usage.))

Пять таких отказов за неделю, четыре из них за 11 минут 11.12: поток клал в буфер реплики только текст исключения, узел
получал обычный ``Exception``, провайдер отдыхал как после временного сбоя (30 с) и через полминуты шёл за тем же
отказом; на доске провайдеров стоял класс ``down`` - человеку звучало «У minimax (озвучка) ошибка».

Две половины:

* поток поднимает исключение провайдера как есть (:func:`tts_stream._start`) - срок отдыха решает его тип;
* отказ «ключа» со словами пустого плана - класс ``quota`` (:func:`provider_health.tts_failure_class`): MiniMax
  отвечает на исчерпанный тариф текстом «Token Plan usage limit…», и адаптер по слову «token» называет его
  ``TTSAuthError``. Ключ годен - кончились деньги; так же класс читался и при синтезе по HTTP.
"""

from __future__ import annotations

import json
import sys
import time
from pathlib import Path

import httpx
import pytest

_PACKAGE_ROOT = Path(__file__).resolve().parents[3]  # rob_box_voice/
sys.path.insert(0, str(_PACKAGE_ROOT))

from test.unit.tts.conftest import _install_all_mocks  # noqa: E402

_install_all_mocks()

from rob_box_dialog.degrade import ProviderAnnouncer  # noqa: E402
from rob_box_llm import MiniMaxTTSProvider, TTSSettings  # noqa: E402
from rob_box_llm.errors import (  # noqa: E402
    TTSAuthError,
    TTSBadRequestError,
    TTSConnectionError,
    TTSError,
    TTSRateLimitError,
    TTSTimeoutError,
)
from rob_box_llm.tts import TTSChunk, TTSFormat  # noqa: E402
from rob_box_voice.core import tts_stream  # noqa: E402
from rob_box_voice.core.provider_health import tts_failure_class, tts_provider_states  # noqa: E402
from rob_box_voice.tts_node import TTSNode  # noqa: E402

from test.unit.tts.test_issue_5749_first_audio import (  # noqa: E402
    CHAIN,
    CLOUD_BUDGET_S,
    LOUD_SECOND,
    _chain_node,
    _health,
    _stream_node,
)

#: Текст отказа MiniMax дословно (журнал робота 11.12.2026 19:37:21Z).
PLAN_IS_EMPTY = "Token Plan usage limit reached: Upgrade your Token Plan or purchase Credits for more usage."
STREAM_2056 = f"minimax stream error 2056: {PLAN_IS_EMPTY}"


class _Refusing:
    """Провайдер сам сообщил об отказе до первого звука."""

    def __init__(self, error: BaseException) -> None:
        self.error = error

    async def stream(self, text, *, settings=None):
        raise self.error
        yield  # pragma: no cover - делает функцию асинхронным генератором


class _BreakingAfterSound:
    """Секунда речи, затем обрыв связи."""

    async def stream(self, text, *, settings=None):
        yield TTSChunk(samples=LOUD_SECOND, sample_rate=16000, format=TTSFormat.PCM)
        raise TTSConnectionError("connection reset", provider="minimax")


def _real_provider(event: dict) -> MiniMaxTTSProvider:
    """Настоящий адаптер MiniMax, которому сервер отвечает одним событием потока."""
    body = f"data: {json.dumps(event)}\n\n".encode("utf-8")

    def handler(request: httpx.Request) -> httpx.Response:
        return httpx.Response(200, content=body, headers={"Content-Type": "text/event-stream"})

    client = httpx.AsyncClient(transport=httpx.MockTransport(handler))
    return MiniMaxTTSProvider(api_key="key-for-test", group_id="group-for-test", client=client)


# -- поток: исключение провайдера как есть -----------------------------------------------------------------------


def test_real_adapter_calls_the_empty_plan_an_auth_error_and_the_stream_keeps_it():
    """Ответ сервера из журнала робота проходит настоящий адаптер и поток: наружу - ``TTSAuthError`` с кодом 2056."""
    provider = _real_provider({"base_resp": {"status_code": 2056, "status_msg": PLAN_IS_EMPTY}})
    node = _stream_node(provider, first_audio_s=4.0)

    with pytest.raises(TTSAuthError) as caught:
        tts_stream.open_for_playback(node, "привет", TTSSettings(), time.monotonic() + CLOUD_BUDGET_S)

    assert str(caught.value) == STREAM_2056
    assert caught.value.provider == "minimax"
    assert tts_failure_class(caught.value, permanent=True) == "quota"
    node._publish_audio.assert_not_called()


@pytest.mark.parametrize(
    "error",
    [
        TTSAuthError(STREAM_2056, provider="minimax"),
        TTSAuthError("401: invalid api key", provider="minimax"),
        TTSRateLimitError("429: too many requests", provider="minimax"),
        TTSConnectionError("dns", provider="minimax"),
        TTSTimeoutError("read timeout", provider="minimax"),
        TTSBadRequestError("minimax stream error 2013: invalid voice", provider="minimax"),
        TTSError("minimax stream error 1000: unknown", provider="minimax"),
    ],
)
def test_refusal_before_sound_is_raised_as_the_exception_of_the_provider(error):
    node = _stream_node(_Refusing(error), first_audio_s=4.0)
    began = time.monotonic()

    with pytest.raises(type(error)) as caught:
        tts_stream.open_for_playback(node, "привет", object(), time.monotonic() + CLOUD_BUDGET_S)

    assert caught.value is error, "то самое исключение, а не текст о нём"
    assert time.monotonic() - began < 2.0, "отказ виден сразу, срок первого звука не ждём"
    node._publish_audio.assert_not_called()


def test_headset_stream_raises_the_same_exception():
    error = TTSAuthError(STREAM_2056, provider="minimax")
    node = _stream_node(_Refusing(error), first_audio_s=4.0)

    with pytest.raises(TTSAuthError) as caught:
        tts_stream.open_for_headset(node, "привет", object(), time.monotonic() + CLOUD_BUDGET_S, "sid-1")

    assert caught.value is error


def test_break_after_the_first_sound_is_still_a_broken_reply_not_an_exception():
    """Обрыв ПОСЛЕ начала звука - как был: реплика играется, а её конец помечен текстом ошибки (``play_local``
    закроет её ``minimax_stream_broken``). Исключение наружу не летит - цепочка провайдеров уже не при чём."""
    node = _stream_node(_BreakingAfterSound(), first_audio_s=4.0)

    stream = tts_stream.open_for_playback(node, "привет", object(), time.monotonic() + CLOUD_BUDGET_S)["audio_np"]
    stream.future.result(timeout=5)

    assert len(stream) == 16000 and stream.done
    assert stream.error == "TTSConnectionError: connection reset"


# -- класс отказа: пустой план - не «ключ не подходит» -------------------------------------------------------------


@pytest.mark.parametrize(
    "error, permanent, health",
    [
        (TTSAuthError(STREAM_2056), True, "quota"),
        (TTSAuthError(f"minimax API error 2056: {PLAN_IS_EMPTY}"), True, "quota"),   # тот же отказ по HTTP
        (TTSAuthError("minimax API error 1008: Insufficient Balance"), True, "quota"),  # регистр вендора не важен
        (TTSAuthError("401: invalid api key"), True, "auth"),
        (TTSAuthError("minimax stream error 1004: login fail: Please carry the API secret key"), True, "auth"),
        (TTSAuthError('403: {"trace_id": "2056-402-1008"}'), True, "auth"),   # числа сами по себе - не пустой счёт
        (TTSRateLimitError("minimax API error 2056: Token Plan usage limit reached"), True, "quota"),
        (TTSRateLimitError("429: Usage Limit reached"), True, "quota"),
        (TTSRateLimitError("429: too many requests"), True, "degraded"),
        # слова плана решают только у отказа ключа и лимита: класс - по типу исключения адаптера, не по тексту
        (TTSBadRequestError("minimax API error 2013: text is over the usage limit of one request"), False, "down"),
        (TTSConnectionError("proxy: usage limit page returned instead of the API"), False, "network"),
    ],
)
def test_empty_plan_reported_as_a_key_refusal_is_quota(error, permanent, health):
    assert tts_failure_class(error, permanent=permanent) == health


# -- узел целиком: срок отдыха, доска провайдеров, фраза -----------------------------------------------------------


def _speak(node) -> None:
    TTSNode._synthesize_and_play(node, "Бугагашеньки!", None, None)


def _warned(node) -> str:
    return " | ".join(str(call.args[0]) for call in node.get_logger().warning.call_args_list)


def test_empty_plan_in_the_stream_rests_five_minutes_and_says_the_money_is_gone():
    node = _chain_node(_Refusing(TTSAuthError(STREAM_2056, provider="minimax")))
    announcer, priority = ProviderAnnouncer(), {"tts": list(CHAIN)}
    assert announcer.observe(tts_provider_states(node), priority, 0.0) == []

    _speak(node)

    node._yandex_tts.synthesize_np.assert_called_once()   # реплику говорит запасной
    assert node._provider_dead_until["minimax"] > time.monotonic() + 250.0, "пустой тариф за 30 с не пополнится"
    assert "💀 minimax помечен мёртвым на 300s (TTSAuthError: minimax stream error 2056" in _warned(node)
    assert _health(node) == "quota"
    spoken = announcer.observe(tts_provider_states(node), priority, 5.0)
    assert len(spoken) == 1
    assert "кончились деньги" in spoken[0] and "minimax (озвучка)" in spoken[0].lower()
    assert "yandex" in spoken[0].lower()


def test_next_reply_does_not_go_back_to_minimax_while_it_rests():
    """11.12 робот четырежды за 11 минут шёл за тем же отказом. Теперь следующая реплика MiniMax не трогает."""
    refusing = _Refusing(TTSAuthError(STREAM_2056, provider="minimax"))
    asked = []
    node = _chain_node(refusing)
    node._ensure_minimax_provider = lambda: asked.append(1) or refusing

    _speak(node)
    _speak(node)

    assert len(asked) == 1, "вторая реплика сразу у запасного"
    assert node._yandex_tts.synthesize_np.call_count == 2


def test_wrong_key_in_the_stream_rests_five_minutes_and_says_the_key_does_not_fit():
    node = _chain_node(_Refusing(TTSAuthError("401: invalid api key", provider="minimax")))
    announcer, priority = ProviderAnnouncer(), {"tts": list(CHAIN)}
    announcer.observe(tts_provider_states(node), priority, 0.0)

    _speak(node)

    assert node._provider_dead_until["minimax"] > time.monotonic() + 250.0
    assert _health(node) == "auth"
    spoken = announcer.observe(tts_provider_states(node), priority, 5.0)
    assert len(spoken) == 1 and "ключ не подходит" in spoken[0]


def test_lost_network_in_the_stream_is_a_brief_failure_and_stays_quiet_the_first_time():
    """Временный отказ с сохранённым типом читается как временный (#5749): короткий отдых, первый раз - молча.
    До правки тип терялся, и одиночный обрыв сети объявлялся вслух как «ошибка»."""
    node = _chain_node(_Refusing(TTSConnectionError("dns", provider="minimax")))
    announcer, priority = ProviderAnnouncer(), {"tts": list(CHAIN)}
    announcer.observe(tts_provider_states(node), priority, 0.0)

    _speak(node)

    node._yandex_tts.synthesize_np.assert_called_once()
    assert node._provider_dead_until["minimax"] < time.monotonic() + 31.0
    assert _health(node) == "degraded"
    assert announcer.observe(tts_provider_states(node), priority, 5.0) == []
