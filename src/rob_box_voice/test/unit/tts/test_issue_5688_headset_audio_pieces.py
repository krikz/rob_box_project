"""Реплика ТАРС в шлем уходит кусками, а не одним сообщением (#5688).

Сеанс владельца 13.12.2026 через консоль площадки: синтез шести ответов ТАРС прошёл, до шлема дошёл один. Каждая
реплика шла одним ``AudioData`` (160 кБ - 1,1 МБ), то есть 3-17 пакетами zenoh подряд, а класс доставки звука -
«при заторе выбросить». Куски меньше одного пакета, выданные с темпом, от очереди так не зависят.

Проверяется: нарезка (без потерь, по размеру, по паузам), темп, отмена, порядок двух реплик и то, что нода шлёт в
топик именно куски с ключом реплики.
"""

from __future__ import annotations

import sys
import threading
from pathlib import Path
from unittest.mock import MagicMock

import numpy as np

_PACKAGE_ROOT = Path(__file__).resolve().parents[3]  # rob_box_voice/
sys.path.insert(0, str(_PACKAGE_ROOT))

from test.unit.tts.conftest import _install_all_mocks  # noqa: E402

_install_all_mocks()

from rob_box_voice.core import headset_audio  # noqa: E402
from rob_box_voice.tts_node import TTSNode  # noqa: E402

RATE = 16000
LONGEST = headset_audio.PIECE_MAX_BYTES // headset_audio.BYTES_PER_SAMPLE


def _speech(phrases: int, phrase_s: float = 1.2, pause_s: float = 0.25) -> tuple:
    """Речь-заглушка: фразы (тон 220 Гц) через паузы тишины. Возвращает звук и границы пауз в отсчётах."""
    phrase = (0.4 * np.sin(2 * np.pi * 220.0 * np.arange(int(phrase_s * RATE)) / RATE)).astype(np.float32)
    pause = np.zeros(int(pause_s * RATE), dtype=np.float32)
    parts, pauses, position = [], [], 0
    for _ in range(phrases):
        parts.append(phrase)
        position += len(phrase)
        parts.append(pause)
        pauses.append((position, position + len(pause)))
        position += len(pause)
    return np.concatenate(parts), pauses


def _cuts(pieces: list) -> list:
    return list(np.cumsum([len(piece) for piece in pieces])[:-1])


# ── нарезка ───────────────────────────────────────────────────────────────────────────────────────────


def test_a_reply_that_fits_one_packet_stays_whole() -> None:
    audio, _ = _speech(1)
    pieces = headset_audio.split_at_pauses(audio, RATE)
    assert len(pieces) == 1 and pieces[0] is not None
    assert np.array_equal(pieces[0], audio)


def test_pieces_add_up_to_the_reply_sample_for_sample() -> None:
    audio, _ = _speech(24)  # ~35 с, как самый длинный ответ сеанса
    pieces = headset_audio.split_at_pauses(audio, RATE)
    assert len(pieces) > 15
    assert np.array_equal(np.concatenate(pieces), audio)


def test_every_piece_fits_one_zenoh_packet_and_is_not_tiny() -> None:
    audio, _ = _speech(24)
    pieces = headset_audio.split_at_pauses(audio, RATE)
    sizes = [len(piece) * headset_audio.BYTES_PER_SAMPLE for piece in pieces]
    assert max(sizes) <= headset_audio.PIECE_MAX_BYTES < 65_535
    assert min(sizes[:-1]) >= headset_audio.PIECE_MAX_BYTES // 2, "кусок короче половины предела - лишние стыки"


def test_every_cut_falls_into_a_pause_of_speech() -> None:
    audio, pauses = _speech(24)
    cuts = _cuts(headset_audio.split_at_pauses(audio, RATE))
    assert cuts
    for cut in cuts:
        assert any(start <= cut <= end for start, end in pauses), f"рез на {cut / RATE:.2f} с попал в речь"


def test_speech_without_a_pause_is_still_cut_at_its_quietest_place() -> None:
    """Пауз нет, но в окне есть провал громкости - рез там, а не где кончился предел."""
    samples = int(3.0 * RATE)
    audio = np.full(samples, 0.5, dtype=np.float32)
    dip = slice(int(1.3 * RATE), int(1.3 * RATE) + int(0.04 * RATE))
    audio[dip] = 0.05
    cuts = _cuts(headset_audio.split_at_pauses(audio, RATE))
    assert len(cuts) == 1
    assert dip.start <= cuts[0] <= dip.stop


def test_monotone_sound_still_moves_forward() -> None:
    """Громкость ровная - нарезка не зацикливается и не выдаёт пустых кусков."""
    audio = np.full(LONGEST * 3 + 123, 0.3, dtype=np.float32)
    pieces = headset_audio.split_at_pauses(audio, RATE)
    assert all(len(piece) > 0 for piece in pieces)
    assert np.array_equal(np.concatenate(pieces), audio)


def test_empty_reply_is_one_empty_piece() -> None:
    pieces = headset_audio.split_at_pauses(np.zeros(0, dtype=np.float32), RATE)
    assert [len(piece) for piece in pieces] == [0]


# ── темп и отмена ─────────────────────────────────────────────────────────────────────────────────────


def test_pieces_go_out_paced_not_in_a_burst() -> None:
    audio, _ = _speech(24)
    pieces = headset_audio.split_at_pauses(audio, RATE)
    order: list = []
    sent = headset_audio.publish_in_pieces(
        pieces, RATE, lambda piece: order.append(("кусок", len(piece))),
        cancelled=lambda: False, sleep=lambda seconds: order.append(("пауза", seconds)),
    )
    assert sent == len(pieces)
    assert order[0][0] == "кусок", "первый кусок уходит сразу, без паузы"
    kinds = [kind for kind, _ in order]
    assert kinds == ["кусок"] + ["пауза", "кусок"] * (len(pieces) - 1)
    waited = sum(value for kind, value in order if kind == "пауза")
    expected = sum(len(piece) for piece in pieces[:-1]) / RATE / headset_audio.PACE
    assert abs(waited - expected) < 1e-6
    assert waited < len(audio) / RATE / 2, "выдача медленнее половины длительности - очередь в шлеме опустеет"


def test_cancel_stops_the_rest_of_the_reply() -> None:
    audio, _ = _speech(24)
    pieces = headset_audio.split_at_pauses(audio, RATE)
    published: list = []
    sent = headset_audio.publish_in_pieces(
        pieces, RATE, published.append, cancelled=lambda: len(published) >= 2, sleep=lambda _seconds: None,
    )
    assert sent == 2 and len(published) == 2


def test_cancel_before_the_first_piece_sends_nothing() -> None:
    audio, _ = _speech(3)
    published: list = []
    sent = headset_audio.publish_in_pieces(
        headset_audio.split_at_pauses(audio, RATE), RATE, published.append,
        cancelled=lambda: True, sleep=lambda _seconds: None,
    )
    assert sent == 0 and published == []


# ── нода: в топик уходят куски ────────────────────────────────────────────────────────────────────────


class _Capture:
    def __init__(self) -> None:
        self.messages: list = []

    def publish(self, msg) -> None:
        self.messages.append(msg)


def _node() -> TTSNode:
    node = object.__new__(TTSNode)
    logger = MagicMock()
    node.get_logger = lambda: logger
    node._avatar_audio_pub = _Capture()
    node._avatar_audio_meta_pub = _Capture()
    node._avatar_tts_request_id = "последний-запрос"
    node.audio_output_sample_rate = RATE
    node._prepare_audio_for_topic = lambda audio, _rate: audio
    node._speech = MagicMock()
    node._speech.is_cancelled = lambda _speech_id: False
    return node


def _pcm(node: TTSNode) -> bytes:
    return b"".join(bytes(msg.data) for msg in node._avatar_audio_pub.messages)


def test_node_sends_the_headset_reply_as_pieces_with_its_own_key(monkeypatch) -> None:
    import json

    monkeypatch.setattr(headset_audio, "_sleep", lambda _seconds: None)
    node = _node()
    audio, _ = _speech(24)

    TTSNode._sap_publish_for_sink(node, audio, RATE, "headset", None, {}, None, None, "sid-tars")

    messages = node._avatar_audio_pub.messages
    assert len(messages) > 15, "реплика в 35 с ушла одним сообщением"
    assert max(len(msg.data) for msg in messages) <= headset_audio.PIECE_MAX_BYTES
    whole = (np.clip(audio, -1.0, 1.0) * 32767).astype("<i2").tobytes()
    assert _pcm(node) == whole, "куски в топике не складываются в исходную реплику"
    metas = [json.loads(msg.data) for msg in node._avatar_audio_meta_pub.messages]
    assert len(metas) == len(messages), "мета идёт перед каждым куском"
    assert {meta["request_id"] for meta in metas} == {"sid-tars"}
    assert {meta["sample_rate"] for meta in metas} == {RATE}


def test_node_without_speech_id_keeps_the_last_headset_request_as_the_key(monkeypatch) -> None:
    import json

    monkeypatch.setattr(headset_audio, "_sleep", lambda _seconds: None)
    node = _node()
    audio, _ = _speech(1)

    TTSNode._sap_publish_for_sink(node, audio, RATE, "headset", None, {}, None, None)

    assert len(node._avatar_audio_pub.messages) == 1
    assert json.loads(node._avatar_audio_meta_pub.messages[0].data)["request_id"] == "последний-запрос"


def test_cancelled_reply_stops_going_to_the_headset(monkeypatch) -> None:
    monkeypatch.setattr(headset_audio, "_sleep", lambda _seconds: None)
    node = _node()
    node._speech.is_cancelled = lambda _speech_id: len(node._avatar_audio_pub.messages) >= 3
    audio, _ = _speech(24)

    sent = headset_audio.publish_reply(node, audio, RATE, "sid-barge")

    assert sent == 3 and len(node._avatar_audio_pub.messages) == 3
    assert "отменена" in node.get_logger().info.call_args.args[0]


def test_two_replies_never_interleave_in_the_topic(monkeypatch) -> None:
    """Вторая реплика готова, пока первая ещё отдаёт куски, - её куски идут после, а не вперемешку."""
    first_piece_sent = threading.Event()
    second_reply_waiting = threading.Event()
    order: list = []

    class _Node:
        def get_logger(self):
            return MagicMock()

        def _publish_headset_audio(self, piece, sample_rate, *, request_id=None) -> None:
            order.append(request_id)
            if request_id == "первая":
                first_piece_sent.set()

    def slow(_seconds: float) -> None:
        second_reply_waiting.wait(timeout=2.0)

    monkeypatch.setattr(headset_audio, "_sleep", slow)
    monkeypatch.setattr(headset_audio, "_cancelled", lambda _node, _speech_id: False)
    audio, _ = _speech(6)
    node = _Node()
    first = threading.Thread(target=headset_audio.publish_reply, args=(node, audio, RATE, "первая"))
    second = threading.Thread(target=headset_audio.publish_reply, args=(node, audio, RATE, "вторая"))
    first.start()
    assert first_piece_sent.wait(timeout=2.0)
    second.start()
    second_reply_waiting.set()
    first.join(timeout=5.0)
    second.join(timeout=5.0)

    assert not first.is_alive() and not second.is_alive()
    count = len(headset_audio.split_at_pauses(audio, RATE))
    assert order == ["первая"] * count + ["вторая"] * count


def test_not_an_array_goes_out_as_it_came() -> None:
    """Заглушки тестов и всё, что не массив, уходят одним сообщением, как раньше."""
    node = MagicMock()
    thing = object()
    assert headset_audio.publish_reply(node, thing, RATE, None) == 1
    node._publish_headset_audio.assert_called_once_with(thing, RATE, request_id=None)
