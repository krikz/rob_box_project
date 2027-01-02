"""Обычный голос, которого не заметила плата: дальше платы идёт только то, что сказано роботу."""

from __future__ import annotations

import json
import sys
from types import SimpleNamespace
from unittest.mock import MagicMock

import pytest

from rob_box_voice.core import far_calls
from rob_box_voice.core.far_calls import FarCalls
from rob_box_voice.core.own_stt import OwnStt
from rob_box_voice.core.phrase_end import is_called
from rob_box_voice.core.utterance_id import compute_utterance_id

NAMES = ("робот",)


class Model:
    """Вместо GigaAM: слова написаны в самом звуке."""

    def create_stream(self):
        stream = SimpleNamespace(result=SimpleNamespace(text=""))
        stream.accept_waveform = lambda rate, wave: setattr(stream, "wave", wave)
        return stream

    def decode_stream(self, stream):
        stream.result.text = "".join(chr(round(value * 32768.0)) for value in stream.wave)


def spoken(words):
    """Звук, который :class:`Model` разберёт в ``words``."""
    return b"".join(ord(letter).to_bytes(2, "little") for letter in words)


@pytest.fixture
def room():
    """Робот и то, что он услышал: ``room(*куски, talking=)`` - что ушло дальше, по порядку; ``None`` - речь кончилась."""
    own = OwnStt(MagicMock(), Model)

    def hear(*pieces, talking=False):
        sent, log = [], []
        calls = FarCalls(own, lambda text: is_called(text, NAMES), lambda: talking, lambda *piece: sent.append(piece), log.append)
        for number, words in enumerate(pieces):
            calls.on_speech(b"" if words is None else spoken(words), 100.0 + number)
            own._pool.submit(lambda: None).result(5)
        return [(piece.pcm.decode("utf-16-le"), json.loads(mark)) for piece, mark in sent], log

    yield hear
    own._pool.shutdown(wait=True)


def test_talk_that_is_not_for_the_robot_goes_nowhere(room):
    sent, log = room("а ты ему что", "сломался наш робот вчера", None)
    assert (sent, log) == ([], []), "ни облаку, ни журналу"


def test_a_call_goes_the_usual_way_with_marks_and_an_end(room):
    sent, log = room("робот", "какая погода", None)
    first = compute_utterance_id(spoken("робот"))
    assert sent == [
        ("робот", {"id": first, "phrase": first, "index": 0, "final": False, "pause": True}),
        ("какая погода", {"id": compute_utterance_id(spoken("какая погода")), "phrase": first, "index": 1, "final": False, "pause": True}),
        ("", {"id": "", "phrase": first, "index": 2, "final": True}),
    ]
    assert len(log) == 1 and "погода" not in log[0]


def test_what_is_said_before_the_name_is_not_for_the_robot(room):
    sent, _log = room("а мы вчера", "робот", "который час", None)
    assert [words for words, _mark in sent] == ["робот", "который час", ""]
    assert [mark["index"] for _words, mark in sent] == [0, 1, 2]


def test_the_name_may_come_last(room):
    assert [words for words, _mark in room("включи музыку робот", None)[0]] == ["включи музыку робот", ""]


def test_the_next_speech_needs_the_name_again(room):
    sent, _log = room("робот привет", None, "а мы пошли", None)
    assert [words for words, _mark in sent] == ["робот привет", ""]


def test_in_a_talk_the_robot_listens_without_a_name(room):
    assert [words for words, _mark in room("на кухню", None, talking=True)[0]] == ["на кухню", ""]


def test_a_noise_without_words_is_nothing(room):
    assert room("", None, talking=True) == ([], [])


@pytest.mark.parametrize("own, enabled", [(None, True), (MagicMock(), False)])
def test_without_its_own_recognition_or_switched_off_it_is_as_before(monkeypatch, own, enabled):
    monkeypatch.setitem(sys.modules, "audio_common_msgs.msg", MagicMock())
    node = MagicMock(_own_stt=own)
    node.get_parameter.return_value.value = enabled
    far_calls.watch(node, MagicMock(), MagicMock(), 10)
    node.create_subscription.assert_not_called()


def test_the_node_gives_the_piece_to_everyone_who_hears_phrases(monkeypatch):
    """Сначала метка и эхо-окно, потом звук: опоздай они, и кусок ушёл бы в диалог сам по себе. Конец речи - темой, за звуком."""
    monkeypatch.setitem(sys.modules, "audio_common_msgs.msg", MagicMock())
    order, own = MagicMock(), OwnStt(MagicMock(), Model)
    node = MagicMock(_own_stt=own, wake_words=NAMES)
    node.get_parameter.return_value.value = True
    node._echo.quiet_s.return_value, node._echo.reply_open.return_value = 1000.0, False
    node._echo.on_far, node._speech_chunks.on_mark = order.on_far, order.on_mark
    node.create_publisher.side_effect = lambda kind, topic, qos: SimpleNamespace(
        publish=lambda message: getattr(order, topic.rsplit("/", 1)[1])(message.data)
    )
    message_type = lambda data: SimpleNamespace(data=data)  # noqa: E731
    far_calls.watch(node, message_type, message_type, 10)
    heard = node.create_subscription.call_args.args[2]
    stamp = SimpleNamespace(sec=100, nanosec=500_000_000)
    for words in ("робот".ljust(16000), ""):
        heard(SimpleNamespace(header=SimpleNamespace(stamp=stamp), audio=SimpleNamespace(data=spoken(words))))
    own._pool.submit(lambda: None).result(5)
    own._pool.shutdown(wait=True)
    assert [call[0] for call in order.mock_calls] == ["on_mark", "on_far", "speech_audio", "speech_chunk"]
    assert order.on_far.call_args.args == (100.5, 101.5)
