"""#5749 - зависший поток MiniMax не съедает срок запасного голоса, одиночный сбой не объявляется вслух.

Робот, 07-14.12.2026, 684 реплики потоком MiniMax: первый звук - медиана 1,13 с, 95 % до 3,1 с; 21 реплика не дала звука
за весь облачный срок (8,4-10 с). Поток ждал первый звук весь этот срок, Yandex пропускался («облачный TTS-бюджет
исчерпан»), холодный Silero добавлял ещё 5-7 с: реплика звучала через 15 с чужим голосом, следом - объявление
«У minimax (озвучка) ошибка. Переключаюсь на yandex.», хотя следующая реплика шла через MiniMax как обычно.

Что закреплено здесь:

* первый звук потока ждём отдельный короткий срок (``minimax_first_audio_s``), остаток облачного срока - Yandex;
* молчание к сроку - отказ класса ``timeout`` (:class:`tts_stream.NoFirstAudio`), отказ самого провайдера - как был;
* первый подряд временный отказ на доске провайдеров - ``degraded``: фраза о нём не звучит; повторился подряд -
  класс настоящий и фраза одна.
"""

from __future__ import annotations

import asyncio
import struct
import sys
import threading
import time
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import MagicMock

import numpy as np
import pytest

_PACKAGE_ROOT = Path(__file__).resolve().parents[3]  # rob_box_voice/
sys.path.insert(0, str(_PACKAGE_ROOT))

from test.unit.tts.conftest import _install_all_mocks  # noqa: E402

_install_all_mocks()

from rob_box_dialog.degrade import ProviderAnnouncer  # noqa: E402
from rob_box_llm.errors import TTSConnectionError, TTSRateLimitError, TTSTimeoutError  # noqa: E402
from rob_box_llm.tts import TTSChunk, TTSFormat  # noqa: E402
from rob_box_voice import tts_node  # noqa: E402
from rob_box_voice.core import tts_stream  # noqa: E402
from rob_box_voice.core.provider_health import record_tts_death, tts_provider_states  # noqa: E402
from rob_box_voice.tts_node import TTSNode  # noqa: E402
from rob_box_voice.tts_providers import YandexTTSProvider, yandex  # noqa: E402

from test.unit.tts.test_provider_chain import _bind_dead_cache, _playback_node  # noqa: E402

CHAIN = ["minimax", "yandex", "silero"]
#: Облачный срок короткой реплики на роботе: ``cloud_tts_budget_s`` 8 с + длина текста / 30.
CLOUD_BUDGET_S = 8.4
#: Секунда громкого PCM 16 кГц - больше предбуфера потока.
LOUD_SECOND = struct.pack("<16000h", *([8000, -8000] * 8000))


class _Silent:
    """Поток MiniMax, который молчит дольше любого срока теста - так выглядит «завис» на роботе."""

    def __init__(self) -> None:
        self.closed = threading.Event()

    async def stream(self, text, *, settings=None):
        try:
            await asyncio.sleep(30)
            yield TTSChunk(samples=b"", sample_rate=16000, format=TTSFormat.PCM)
        finally:
            self.closed.set()


class _Speaking:
    """Поток, который даёт секунду речи через ``delay_s``."""

    def __init__(self, delay_s: float) -> None:
        self._delay_s = delay_s

    async def stream(self, text, *, settings=None):
        await asyncio.sleep(self._delay_s)
        yield TTSChunk(samples=LOUD_SECOND, sample_rate=16000, format=TTSFormat.PCM)
        yield TTSChunk(samples=b"", sample_rate=16000, format=TTSFormat.PCM, finish_reason="stop")


class _Refusing:
    """Провайдер сам сообщил об отказе до первого звука (квота)."""

    async def stream(self, text, *, settings=None):
        raise TTSRateLimitError("2056 Token Plan usage limit reached", provider="minimax")
        yield  # pragma: no cover - делает функцию асинхронным генератором


class _Empty:
    """Поток кончился, не дав ни одного кадра."""

    async def stream(self, text, *, settings=None):
        yield TTSChunk(samples=b"", sample_rate=16000, format=TTSFormat.PCM, finish_reason="stop")


def _stream_node(provider, first_audio_s):
    """То, что читает ``tts_stream._start`` и продюсер потока, без остального узла."""
    node = SimpleNamespace(
        audio_output_sample_rate=16000,
        minimax_timeout=30.0,
        minimax_first_audio_s=first_audio_s,
        _ensure_minimax_provider=lambda: provider,
        _publish_audio=MagicMock(),
        get_logger=MagicMock(),
    )
    node._decoded_audio_to_float32 = TTSNode._decoded_audio_to_float32
    node._decode_minimax_audio = TTSNode._decode_minimax_audio.__get__(node, type(node))
    node._prepare_audio_for_topic = TTSNode._prepare_audio_for_topic.__get__(node, type(node))
    return node


def _health(node, name: str = "minimax") -> str:
    return {state.name: state.health for state in tts_provider_states(node)}[name]


# -- срок первого звука -------------------------------------------------------------------------------------------


def test_first_audio_wait_is_the_shorter_of_the_node_limit_and_the_budget_left():
    node = SimpleNamespace(minimax_first_audio_s=2.5)
    assert tts_stream.first_audio_wait(node, CLOUD_BUDGET_S) == 2.5
    assert tts_stream.first_audio_wait(node, 1.0) == 1.0, "остаток срока меньше предела - ждём только остаток"


def test_first_audio_wait_defaults_to_four_seconds_and_zero_turns_it_off():
    assert tts_stream.first_audio_wait(SimpleNamespace(), CLOUD_BUDGET_S) == tts_stream.FIRST_AUDIO_WAIT_S == 4.0
    assert tts_stream.first_audio_wait(SimpleNamespace(minimax_first_audio_s=0.0), CLOUD_BUDGET_S) == CLOUD_BUDGET_S
    assert tts_stream.first_audio_wait(SimpleNamespace(minimax_first_audio_s=-1.0), CLOUD_BUDGET_S) == CLOUD_BUDGET_S


def test_node_reads_the_limit_from_its_parameter_and_the_default_is_the_measured_one():
    import inspect

    values = {"health_cache_path": "", "health_ttl_s": 300.0, "cloud_tts_budget_s": 8.0, "minimax_first_audio_s": 2.5}
    node = SimpleNamespace(get_parameter=lambda name: SimpleNamespace(value=values[name]), get_logger=MagicMock())
    TTSNode._init_provider_health(node)
    assert node.minimax_first_audio_s == 2.5 and tts_stream.first_audio_wait(node, CLOUD_BUDGET_S) == 2.5
    declared = f'declare_parameter("minimax_first_audio_s", {tts_stream.FIRST_AUDIO_WAIT_S})'
    assert declared in inspect.getsource(TTSNode.__init__), "параметр узла и запасное значение модуля - одно число"


def test_silent_stream_gives_up_at_the_first_audio_limit_not_at_the_cloud_budget():
    provider = _Silent()
    node = _stream_node(provider, first_audio_s=0.2)
    began = time.monotonic()
    with pytest.raises(tts_stream.NoFirstAudio, match=r"нет звука \(не уложился в 0\.2 с\)") as caught:
        tts_stream.open_for_playback(node, "Бугагашеньки!", object(), time.monotonic() + CLOUD_BUDGET_S)
    assert time.monotonic() - began < 2.0, "ждали срок первого звука, а не весь облачный срок"
    assert isinstance(caught.value, TTSTimeoutError) and caught.value.provider == "minimax"
    assert provider.closed.wait(2.0), "брошенный поток закрыт: синтез впустую не идёт"
    node._publish_audio.assert_not_called()


def test_budget_left_shorter_than_the_limit_bounds_the_wait():
    node = _stream_node(_Silent(), first_audio_s=4.0)
    began = time.monotonic()
    with pytest.raises(tts_stream.NoFirstAudio, match=r"не уложился в 0\.[23] с"):
        tts_stream.open_for_playback(node, "привет", object(), time.monotonic() + 0.3)
    assert time.monotonic() - began < 2.0


def test_zero_limit_waits_the_whole_budget_as_before():
    node = _stream_node(_Silent(), first_audio_s=0.0)
    began = time.monotonic()
    with pytest.raises(tts_stream.NoFirstAudio, match=r"не уложился в 0\.[67] с"):
        tts_stream.open_for_playback(node, "привет", object(), time.monotonic() + 0.7)
    assert time.monotonic() - began >= 0.6


def test_headset_stream_has_the_same_first_audio_limit():
    node = _stream_node(_Silent(), first_audio_s=0.2)
    began = time.monotonic()
    with pytest.raises(tts_stream.NoFirstAudio):
        tts_stream.open_for_headset(node, "привет", object(), time.monotonic() + CLOUD_BUDGET_S, "sid-1")
    assert time.monotonic() - began < 2.0


def test_stream_that_speaks_before_the_limit_is_played():
    node = _stream_node(_Speaking(delay_s=0.15), first_audio_s=2.0)
    stream = tts_stream.open_for_playback(node, "привет", object(), time.monotonic() + CLOUD_BUDGET_S)["audio_np"]
    stream.future.result(timeout=5)
    assert len(stream) == 16000 and stream.error is None and not stream.cancelled


def test_stream_that_speaks_after_the_limit_is_dropped():
    """Звук пришёл позже срока: реплика уже у запасного, поздние куски в топик динамика не идут."""
    node = _stream_node(_Speaking(delay_s=0.6), first_audio_s=0.2)
    with pytest.raises(tts_stream.NoFirstAudio):
        tts_stream.open_for_playback(node, "привет", object(), time.monotonic() + CLOUD_BUDGET_S)
    time.sleep(0.7)
    node._publish_audio.assert_not_called()


def test_provider_refusal_before_sound_is_not_called_a_timeout():
    node = _stream_node(_Refusing(), first_audio_s=4.0)
    with pytest.raises(TTSRateLimitError, match="2056 Token Plan usage limit reached") as caught:
        tts_stream.open_for_playback(node, "привет", object(), time.monotonic() + CLOUD_BUDGET_S)
    assert not isinstance(caught.value, TTSTimeoutError), "отказ провайдера - не «не уложился в срок»"


def test_stream_that_ended_without_sound_is_not_called_a_timeout():
    node = _stream_node(_Empty(), first_audio_s=4.0)
    began = time.monotonic()
    with pytest.raises(Exception, match="поток кончился без звука") as caught:
        tts_stream.open_for_playback(node, "привет", object(), time.monotonic() + CLOUD_BUDGET_S)
    assert not isinstance(caught.value, TTSTimeoutError)
    assert time.monotonic() - began < 2.0, "конец потока виден сразу, срок не ждём"


# -- первый подряд временный отказ: на доске ``degraded`` -----------------------------------------------------------


def _health_node(streak: int):
    return SimpleNamespace(
        provider_chain=list(CHAIN),
        _provider_is_dead=lambda name: name == "minimax",
        _provider_transient_streak={"minimax": streak},
    )


@pytest.mark.parametrize(
    "error, repeated",
    [
        (tts_stream.NoFirstAudio("MiniMax stream: нет звука (не уложился в 4.0 с)", provider="minimax"), "timeout"),
        (TTSTimeoutError("read timeout"), "timeout"),
        (TimeoutError("первый кусок реплики не готов за 15.0 с"), "timeout"),
        (TTSConnectionError("dns"), "network"),
    ],
)
def test_first_brief_failure_in_a_row_is_degraded_and_a_repeat_has_its_class(error, repeated):
    first = _health_node(streak=1)
    record_tts_death(first, "minimax", error, False)
    assert _health(first) == "degraded"
    second = _health_node(streak=2)
    record_tts_death(second, "minimax", error, False)
    assert _health(second) == repeated
    third = _health_node(streak=3)
    record_tts_death(third, "minimax", error, False)
    assert _health(third) == repeated


def test_node_without_a_streak_counter_counts_the_failure_as_first():
    node = SimpleNamespace(provider_chain=list(CHAIN), _provider_is_dead=lambda name: name == "minimax")
    record_tts_death(node, "minimax", TTSTimeoutError("t"), False)
    assert _health(node) == "degraded"


def test_empty_streak_counter_of_a_stub_counts_the_failure_as_first():
    node = SimpleNamespace(
        provider_chain=list(CHAIN), _provider_is_dead=lambda name: name == "minimax", _provider_transient_streak=None,
    )
    record_tts_death(node, "minimax", TTSConnectionError("dns"), False)
    assert _health(node) == "degraded"


def test_unknown_error_quota_and_bad_key_are_reported_at_once():
    """Тихим бывает только временный отказ: непонятная ошибка, пустой счёт и ключ объявляются сразу."""
    node = _health_node(streak=1)
    record_tts_death(node, "minimax", RuntimeError("MiniMax stream: нет звука (TTSRateLimitError: 2056)"), False)
    assert _health(node) == "down"
    record_tts_death(node, "minimax", TTSRateLimitError("2056 Token Plan usage limit reached"), True)
    assert _health(node) == "quota"
    record_tts_death(node, "minimax", RuntimeError("PERMISSION_DENIED"), True)
    assert _health(node) == "auth"


def test_single_timeout_is_not_announced_and_a_repeat_in_a_row_is_announced_once():
    announcer = ProviderAnnouncer()
    priority = {"tts": list(CHAIN)}
    dead: set = set()
    node = SimpleNamespace(
        provider_chain=list(CHAIN), _provider_is_dead=lambda name: name in dead, _provider_transient_streak={},
    )
    error = tts_stream.NoFirstAudio("MiniMax stream: нет звука (не уложился в 4.0 с)", provider="minimax")
    assert announcer.observe(tts_provider_states(node), priority, 0.0) == []

    dead.add("minimax")
    node._provider_transient_streak["minimax"] = 1
    record_tts_death(node, "minimax", error, False)
    assert announcer.observe(tts_provider_states(node), priority, 5.0) == [], "одиночный сбой - молча"

    dead.clear()  # 30 с отдыха вышли, MiniMax снова в цепочке
    assert announcer.observe(tts_provider_states(node), priority, 36.0) == []

    dead.add("minimax")
    node._provider_transient_streak["minimax"] = 2
    record_tts_death(node, "minimax", error, False)
    spoken = announcer.observe(tts_provider_states(node), priority, 41.0)
    assert len(spoken) == 1
    assert spoken[0] == "Голос подвис, договорю запасным.", "слово Шифу 28.12.2026: без имён провайдеров"
    assert announcer.observe(tts_provider_states(node), priority, 43.0) == [], "фраза одна, не на каждый тик"


# -- цепочка целиком: реплика уходит Yandex в пределах облачного срока -------------------------------------------


def _chain_node(provider):
    node = _playback_node()
    _bind_dead_cache(node)
    node._transient_ttl_for_streak = TTSNode._transient_ttl_for_streak.__get__(node, type(node))
    node._reset_provider_fail_streak = TTSNode._reset_provider_fail_streak.__get__(node, type(node))
    node._provider_transient_streak = {}
    node.provider_chain = list(CHAIN)
    node.cloud_tts_budget_s = 8.0
    node.minimax_streaming = True
    node.minimax_timeout = 30.0
    node.minimax_first_audio_s = 0.2
    # всё, что читает ``TTSNode._minimax_settings`` (настройки одни для HTTP и потока)
    node.minimax_speed, node.minimax_language = 1.0, "ru"
    node.minimax_sample_rate, node.minimax_format = 32000, tts_node.TTSFormat.PCM
    node.minimax_emotion = node.minimax_pitch_raw = node.minimax_volume_raw = ""
    node.minimax_pronunciation_dict_raw = ""
    node._publish_tts_finished = MagicMock()
    node._release_play_seq = MagicMock()
    node._ensure_minimax_provider = lambda: provider
    node._decoded_audio_to_float32 = TTSNode._decoded_audio_to_float32
    node._decode_minimax_audio = TTSNode._decode_minimax_audio.__get__(node, type(node))
    node._yandex_tts = YandexTTSProvider("fake-key", object(), logger=MagicMock())
    node._yandex_tts.synthesize_np = MagicMock(return_value=np.zeros(2205, dtype=np.float32))
    return node


def test_hung_minimax_stream_hands_the_reply_to_yandex_and_stays_quiet_about_it():
    node = _chain_node(_Silent())
    began = time.monotonic()
    TTSNode._synthesize_and_play(node, "Бугагашеньки!", None, None)
    assert time.monotonic() - began < 3.0, "реплика не ждёт весь облачный срок"
    node._yandex_tts.synthesize_np.assert_called_once()  # Yandex не пропущен как «бюджет исчерпан»
    node._silero_tts.synthesize_np.assert_not_called()
    node.playback_manager.play_audio.assert_called_once()
    assert TTSNode._provider_is_dead(node, "minimax"), "медленные идут полосами: MiniMax отдыхает свой короткий срок"
    assert node._provider_dead_until["minimax"] < time.monotonic() + 31.0
    assert _health(node) == "degraded", "одиночный сбой на доске провайдеров - не отказ, фразы о нём нет"


def test_second_hang_in_a_row_is_a_real_failure_with_a_longer_rest():
    node = _chain_node(_Silent())
    TTSNode._synthesize_and_play(node, "Еду в холл.", None, None)
    node._provider_dead_until["minimax"] = time.monotonic() - 1.0  # 30 с вышли, а MiniMax завис снова
    TTSNode._synthesize_and_play(node, "Еду в холл.", None, None)
    assert node._yandex_tts.synthesize_np.call_count == 2
    assert _health(node) == "timeout"
    assert node._provider_dead_until["minimax"] > time.monotonic() + 100.0, "вторая ступень лестницы - 120 с"


def test_success_between_two_hangs_makes_the_second_one_first_again():
    node = _chain_node(_Silent())
    TTSNode._synthesize_and_play(node, "Еду в холл.", None, None)
    assert _health(node) == "degraded"
    node._provider_dead_until["minimax"] = time.monotonic() - 1.0
    node._ensure_minimax_provider = lambda: _Speaking(delay_s=0.0)
    node.playback_manager.play_stream.return_value = ("done", 0)
    TTSNode._synthesize_and_play(node, "Приехал.", None, None)
    assert node._provider_transient_streak == {}, "успех сбросил счёт отказов подряд"
    node._ensure_minimax_provider = lambda: _Silent()
    TTSNode._synthesize_and_play(node, "Еду в холл.", None, None)
    assert _health(node) == "degraded"


class _RpcError(yandex.grpc.RpcError):
    """Отказ gRPC с кодом сервиса, как у настоящего клиента."""

    def __init__(self, code: str) -> None:
        super().__init__(code)
        self._name = code

    def code(self):
        return SimpleNamespace(name=self._name)

    def details(self) -> str:
        return "failed to connect to all addresses; No route to host"


@pytest.mark.parametrize("code, repeated", [("UNAVAILABLE", "network"), ("DEADLINE_EXCEEDED", "timeout")])
def test_one_network_glitch_of_yandex_is_not_a_breakdown(monkeypatch, code, repeated):
    """Робот, 27.12.2026 14:08Z: одна реплика попала на «No route to host», и он сказал вслух «У yandex (озвучка)
    ошибка. Переключаюсь на silero.», а через полминуты Yandex снова отвечал."""
    monkeypatch.setattr(yandex, "build_yandex_request", MagicMock())
    monkeypatch.setattr(yandex, "yandex_collect_audio", MagicMock(side_effect=_RpcError(code)))
    node = _chain_node(_Silent())
    node._yandex_tts = YandexTTSProvider("fake-key", object(), logger=MagicMock())
    for expected in ("degraded", repeated):
        node._provider_dead_until.clear()
        TTSNode._synthesize_and_play(node, "Еду в холл.", None, None)
        assert _health(node, "yandex") == expected
    assert node._silero_tts.synthesize_np.call_count == 2, "реплику договаривает Silero"
