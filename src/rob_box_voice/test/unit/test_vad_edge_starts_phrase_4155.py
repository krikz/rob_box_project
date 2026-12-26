"""Сегментатор ``audio_node`` и ``/audio/vad`` (#4155): какой сигнал начинает фразу, которую потом получает STT.

Для приглушения музыки под голос человека (``mcp_server`` → ``SpeechDuck.on_vad``) нужен сигнал «человек заговорил»,
который стоит у начала фразы. Замер на роботе 28.10 (комментарий к #4155) сложился в «``/audio/vad`` почти не поднимается
и на настоящих фразах». Здесь — поведение самого сегментатора (``check_vad_and_doa`` + ``audio_callback``) на сценарии
«VAD открылся на ``burst`` секунд»: каждая фраза, ушедшая на ``/audio/speech_audio`` (её читает STT), открыта подъёмом
``/audio/vad`` ровно за ``burst - 0.1 + speech_continuation`` до публикации. Другого сигнала начала фразы у
сегментатора нет: ``/audio/speech_detected`` объявлен в docstring ``audio_node``, но не публикуется (ADR-0137 F6).
"""

from __future__ import annotations

import importlib
import sys
import types
from unittest.mock import MagicMock

import pytest

TICK_S = 0.1  # период опроса VAD (publish_rate 10 Гц)
RATE = 16000
CHUNK = bytes(int(TICK_S * RATE) * 2)  # 0,1 с тишины, 16 бит моно
CONTINUATION_S, PREFETCH_S = (
    1.5,
    1.5,
)  # дефолты parameter speech_continuation / speech_prefetch


class _Time:
    def __init__(self, seconds: float) -> None:
        self.seconds = seconds

    def __sub__(self, other: "_Time") -> types.SimpleNamespace:
        return types.SimpleNamespace(
            nanoseconds=int(round((self.seconds - other.seconds) * 1e9))
        )


class _Clock:
    def __init__(self) -> None:
        self.t = 0.0

    def now(self) -> _Time:
        return _Time(self.t)


class _Node:
    def __init__(self, *a, **kw):
        pass


@pytest.fixture
def audio_module(monkeypatch):
    """``rob_box_voice.audio_node`` поверх заглушек rclpy/std_msgs/PyAudio; после теста модуль выгружается."""
    stubs = {
        "rclpy": types.SimpleNamespace(
            init=None, shutdown=None, spin=None, ok=lambda: False
        ),
        "rclpy.node": types.SimpleNamespace(Node=_Node),
        "rclpy.qos": MagicMock(),
        "std_msgs": MagicMock(),
        "std_msgs.msg": MagicMock(),
        "audio_common_msgs": MagicMock(),
        "audio_common_msgs.msg": MagicMock(),
        "pyaudio": MagicMock(),
        "rob_box_voice.utils.audio_utils": MagicMock(),
        "rob_box_voice.utils.respeaker_interface": MagicMock(),
    }
    for name, module in stubs.items():
        monkeypatch.setitem(sys.modules, name, module)
    import rob_box_voice

    def forget():
        sys.modules.pop("rob_box_voice.audio_node", None)
        if hasattr(rob_box_voice, "audio_node"):
            delattr(rob_box_voice, "audio_node")

    forget()
    yield importlib.import_module("rob_box_voice.audio_node")
    forget()


def _segmenter(module, clock, events):
    """``AudioNode`` без ROS и железа: настоящие ``audio_callback`` и ``check_vad_and_doa``, VAD читается из ``vad``."""
    node = module.AudioNode.__new__(module.AudioNode)
    node.logger = MagicMock()
    node.get_logger = lambda: node.logger
    node.get_clock = lambda: clock
    node.respeaker = MagicMock()
    node.respeaker.is_connected.return_value = True
    node.sample_rate, node.channels, node.mix_channels, node.is_running = (
        RATE,
        1,
        [],
        True,
    )
    node.speech_continuation, node.speech_prefetch = CONTINUATION_S, PREFETCH_S
    node.speech_min_duration, node.speech_max_duration = 0.3, 15.0
    node.speech_prefetch_bytes = int(PREFETCH_S * RATE * 2)
    node.speech_audio_buffer = node.speech_prefetch_buffer = b""
    node.is_speeching = node.prev_vad = False
    node.speech_stopped_time = _Time(-10.0)
    node.music_active = node.barge_in_with_music = (
        True  # музыка играет, AEC пропускает VAD без RMS-гейта (#1764)
    )
    node.tts_active, node._current_db = False, -20.0
    node._empty_speech_streak, node.audio_stall_empty_speech_count = 0, 3
    node._last_audio_data_monotonic = None
    node._read_and_publish_doa = lambda: None
    node.audio_pub, node.speech_audio_pub, node.vad_pub = (
        MagicMock(),
        MagicMock(),
        MagicMock(),
    )
    node.vad_pub.publish.side_effect = lambda m: events.append(
        (clock.t, "vad", bool(m.data))
    )
    node.speech_audio_pub.publish.side_effect = lambda m: events.append(
        (clock.t, "phrase", len(m.data) / 2 / RATE)
    )
    return node


def _run(node, clock, vad_ticks: set, seconds: float) -> None:
    """Каждые ``TICK_S``: ``audio_callback`` (0,1 с звука) и опрос VAD; ``vad_ticks`` — номера тиков с поднятым VAD."""
    for step in range(int(round(seconds / TICK_S)) + 1):
        clock.t = round(step * TICK_S, 6)
        node.respeaker.get_vad.return_value = 1 if step in vad_ticks else 0
        node.audio_callback(CHUNK, len(CHUNK) // 2, None, 0)
        node.check_vad_and_doa()


@pytest.mark.parametrize("burst_s", [0.1, 0.4, 1.2])
def test_every_phrase_for_stt_is_opened_by_a_vad_rise_and_a_short_burst_makes_a_three_second_phrase(
    audio_module, burst_s
):
    """Всплеск VAD в 0,1 с (как под вокалом кавера: 0,09–0,40 с) — фраза ~3 с: pre-roll 1,5 с + хвост 1,5 с."""
    clock, events = _Clock(), []
    node = _segmenter(audio_module, clock, events)
    first = 20  # тик 2,0 с
    ticks = set(range(first, first + int(round(burst_s / TICK_S))))
    _run(node, clock, ticks, 8.0)

    kinds = [(kind, value) for _, kind, value in events if kind == "vad"]
    assert kinds == [
        ("vad", True),
        ("vad", False),
    ], "фронты /audio/vad: подъём и спад, больше ничего"
    rise_t, fall_t = events[0][0], events[1][0]
    phrases = [(t, seconds) for t, kind, seconds in events if kind == "phrase"]
    assert len(phrases) == 1, f"одна фраза на один всплеск: {events}"
    phrase_t, phrase_s = phrases[0]
    assert rise_t < fall_t < phrase_t, "подъём VAD раньше фразы"
    last_high_t = (first + len(ticks) - 1) * TICK_S
    assert (rise_t, fall_t) == pytest.approx((first * TICK_S, last_high_t + TICK_S))
    assert phrase_t == pytest.approx(
        last_high_t + CONTINUATION_S
    )  # прогон 28.10: 0,1 с → подъём 2,0 с, фраза 3,5 с
    assert phrase_s == pytest.approx(
        PREFETCH_S + (phrase_t - rise_t)
    )  # 0,1 с → 3,0 с; замер: речь=3,06–3,57 с
    node.logger.warning.assert_not_called()


def test_without_a_vad_rise_nothing_goes_to_stt(audio_module):
    clock, events = _Clock(), []
    node = _segmenter(audio_module, clock, events)
    _run(node, clock, set(), 6.0)
    assert events == []


_HEARD = b"\x64\x00" * (len(CHUNK) // 2)
_PLAYBACK = b"\x00\x10" * (len(CHUNK) // 2)


def _greeting_capture(module, more_vad=(), *, active_at_start=False):
    """Два всплеска VAD до TTS (#6515, 20.12 08:34:43Z). В тесте шаг 100 мс, три секунды на продолжение."""
    clock, events = _Clock(), []
    node = _segmenter(module, clock, events)
    node.speech_continuation = 3.0
    delivered = []
    # Заглушка AudioData общая с сырым звуком: фиксировать байты именно при публикации фразы.
    node.speech_audio_pub.publish.side_effect = lambda msg: delivered.append((clock.t, bytes(msg.data)))
    ticks = set(range(20, 29)) | {33} | set(more_vad)
    if active_at_start:
        ticks.update(range(33, 39))
    for step in range(84):
        clock.t = round(step * TICK_S, 6)
        if step == 37:
            node._on_robot_speech(True)
        if step == 64:
            node._on_robot_speech(False)
        block = _PLAYBACK if 37 <= step < 64 else _HEARD
        node.respeaker.get_vad.return_value = step in ticks
        node.audio_callback(block, len(block) // 2, None, 0)
        node.check_vad_and_doa()
    node.speech_audio_pub.publish.assert_called_once()
    return delivered[0]


def test_robot_greeting_in_silent_tail_does_not_reach_stt_or_biometrics(audio_module):
    published_at, buf = _greeting_capture(audio_module)
    # Последний положительный VAD в 3,3 с, до TTS. Публикация всё так же в 6,3 с, длина та же:
    # по ней STT определяет время начала фразы. Звук до старта TTS остаётся побайтно.
    assert published_at == 6.3
    assert len(buf) == 58 * len(CHUNK)
    assert buf[: 31 * len(CHUNK)] == _HEARD * 31
    assert not any(buf[31 * len(CHUNK):]), "в хвост после последнего VAD попал голос робота"


@pytest.mark.parametrize("more_vad, active_at_start", [({45}, False), (set(), True)])
def test_barge_in_or_ongoing_voice_keeps_the_entire_phrase_across_playback(audio_module, more_vad, active_at_start):
    published_at, buf = _greeting_capture(audio_module, more_vad, active_at_start=active_at_start)
    assert published_at == (6.8 if active_at_start else 7.5)
    assert buf == _HEARD * 31 + _PLAYBACK * 27 + _HEARD * (5 if active_at_start else 12)


def _noisy_room(module, *, background: int, voice_ticks, seconds: float):
    """Просьба с 2,0 до 3,4 с на громкости 8000, вокруг — всплески VAD громкости ``background`` каждую секунду."""
    clock, delivered = _Clock(), []
    node = _segmenter(module, clock, [])
    node.speech_continuation = 3.0
    node.speech_audio_pub.publish.side_effect = lambda msg: delivered.append((clock.t, len(msg.data) / 2 / RATE))
    frames = len(CHUNK) // 2
    for step in range(int(seconds / TICK_S)):
        clock.t = round(step * TICK_S, 6)
        speaking, noise = step in voice_ticks, step >= 35 and step % 10 < 2
        level = 8000 if speaking else background if noise else 10
        block = level.to_bytes(2, "little", signed=True) * frames
        node.respeaker.get_vad.return_value = speaking or noise
        node.audio_callback(block, frames, None, 0)
        node.check_vad_and_doa()
    return delivered


def test_background_quieter_than_the_request_does_not_keep_it_open(audio_module):
    """Робот, 26.12 15:37Z: «который сейчас час» распознано сразу, а ответ — через 80 с: рядом шумели, VAD давал всплеск
    каждые 1–2 с, и трёх секунд тишины не было. Просьба звучала на −3…−20 дБ, фон — на −30…−45 дБ."""
    delivered = _noisy_room(audio_module, background=300, voice_ticks=set(range(20, 34)), seconds=20.0)
    assert delivered, "в шуме фраза всё равно кончается"
    at, seconds = delivered[0]
    assert at == pytest.approx(3.3 + 3.0, abs=0.35), "через 3 с после последнего слова, а не когда стихнет вокруг"
    assert seconds < 6.5


def test_a_voice_as_loud_as_the_request_goes_on_with_it(audio_module):
    """Человек думает вслух или говорит вдвоём с соседом одинаково громко — это одна речь, как раньше."""
    delivered = _noisy_room(audio_module, background=6000, voice_ticks=set(range(20, 34)), seconds=14.0)
    assert delivered == [], "речь продолжается"


def test_a_slammed_door_does_not_make_the_words_after_it_background(audio_module):
    """Хлопок 0,2 с в 8 раз громче голоса: мерой фразы он не становится, слова после него её продлевают."""
    clock, delivered = _Clock(), []
    node = _segmenter(audio_module, clock, [])
    node.speech_continuation = 3.0
    node.speech_audio_pub.publish.side_effect = lambda msg: delivered.append((clock.t, len(msg.data) / 2 / RATE))
    frames = len(CHUNK) // 2
    for step in range(120):
        clock.t = round(step * TICK_S, 6)
        door, talking = step in (20, 21), 24 <= step < 74
        level = 30000 if door else 3000 if talking else 10
        block = level.to_bytes(2, "little", signed=True) * frames
        node.respeaker.get_vad.return_value = door or talking
        node.audio_callback(block, frames, None, 0)
        node.check_vad_and_doa()
    assert len(delivered) == 1, "пять секунд речи не разрезаны"
    assert delivered[0][0] == pytest.approx(7.3 + 3.0, abs=0.35)
