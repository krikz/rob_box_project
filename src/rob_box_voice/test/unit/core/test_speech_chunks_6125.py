"""Одна речь — один ход (#6125, шаг 1): куски длинной речи — одной репликой в диалог.

Сцена — живой робот 17.12 12:44–12:45Z (Loki ``voice-assistant``): аудио-история про робота, куски по 11–15 с, каждый
стал отдельным ходом (8 ответов модели, минута речи в очереди). Тексты кусков ниже — дословно из ``ПРИНЯТО
(respeaker)`` того сеанса (начала).
"""

from __future__ import annotations

from types import SimpleNamespace
from typing import List, Tuple

import pytest

from rob_box_voice.core import speech_chunks as sc
from rob_box_voice.core.speech_split import mark_payload

STORY = [
    "починить самому себе робот беспрекословно подчинился но когда владелец увидел его в таком состоянии",
    "он немедленно отправился ругать их но вскоре начал осознавать что этот робот отличается от обычных машин",
    "в отличие от других роботов которые убрали бы ее этот позволил пауку закончить свою работу",
]


class Clock:
    def __init__(self) -> None:
        self.t = 100.0

    def __call__(self) -> float:
        return self.t


def _marks(chunks: SimpleNamespace, ids: List[str], *, final_last: bool = True) -> None:
    for index, chunk_id in enumerate(ids):
        chunks.on_mark(mark_payload(chunk_id, ids[0], index, final_last and index == len(ids) - 1))


def test_story_chunks_become_one_utterance():
    chunks = sc.SpeechChunks(clock=Clock())
    _marks(chunks, ["c0", "c1", "c2"])
    assert chunks.take("c0", STORY[0], 15.0) == (sc.HOLD, "")
    assert chunks.take("c1", STORY[1], 15.0) == (sc.HOLD, "")
    verdict, whole = chunks.take("c2", STORY[2], 12.0)
    assert verdict == sc.WHOLE and whole == " ".join(STORY)
    assert chunks.pending() == 0


def test_chunk_without_words_does_not_break_the_speech():
    chunks = sc.SpeechChunks(clock=Clock())
    _marks(chunks, ["c0", "c1", "c2"])
    chunks.take("c0", STORY[0], 15.0)
    assert chunks.take("c1", "", 15.0) == (sc.HOLD, "")  # кусок музыки/паузы — пусто
    assert chunks.take("c2", STORY[2], 12.0) == (sc.WHOLE, f"{STORY[0]} {STORY[2]}")


def test_phrase_without_a_mark_goes_alone_as_before():
    chunks = sc.SpeechChunks(clock=Clock())
    assert chunks.take("solo", "робот какой у тебя сейчас вайб", 5.0) == (sc.SOLO, "робот какой у тебя сейчас вайб")


def test_end_mark_without_sound_releases_what_was_heard():
    """Хвост речи короче порога длины audio_node отбросил — метка конца без звука отдаёт накопленное."""
    chunks = sc.SpeechChunks(clock=Clock())
    _marks(chunks, ["c0", "c1"], final_last=False)
    chunks.take("c0", STORY[0], 15.0)
    chunks.take("c1", STORY[1], 15.0)
    phrase = chunks.on_mark(mark_payload("", "c0", 2, True))
    assert phrase == "c0"
    assert chunks.flush("c0") == sc.Ended(f"{STORY[0]} {STORY[1]}", 30.0)


def test_speech_without_its_last_chunk_is_released_after_the_timeout():
    clock = Clock()
    chunks = sc.SpeechChunks(clock=clock)
    _marks(chunks, ["c0", "c1"], final_last=False)
    chunks.take("c0", STORY[0], 15.0)
    clock.t += sc.PENDING_TIMEOUT_S - 1
    assert chunks.expired() == []
    clock.t += 2
    assert chunks.expired() == [("c0", STORY[0], 15.0)]
    assert chunks.pending() == 0


@pytest.mark.parametrize("data", ["", "не json", "{}", '{"id": "c0"}', "[1, 2]"])
def test_broken_mark_is_ignored(data):
    chunks = sc.SpeechChunks(clock=Clock())
    assert chunks.on_mark(data) is None
    assert chunks.take("c0", "текст", 1.0) == (sc.SOLO, "текст")


# --- исполнение у stt_node -------------------------------------------------------------------------------------------


class _Log:
    def __init__(self) -> None:
        self.lines: List[str] = []

    def info(self, line: str) -> None:
        self.lines.append(line)


class _Node:
    """Узел stt_node в объёме, который трогает модуль: публикация реплики и отказ по пустому тексту."""

    def __init__(self, chunks=None) -> None:
        self.published: List[Tuple[str, str]] = []
        self.rejected: List[str] = []
        self.log = _Log()
        self._active_utterance_id = ""
        if chunks is not None:
            self._speech_chunks = chunks

    def get_logger(self) -> _Log:
        return self.log

    def publish_result(self, text: str, utterance_id: str = "", duration_s: float = 0.0, provider: str = "") -> None:
        self.published.append((text, utterance_id))

    def _handle_rejected_text(self, text, source, duration, admission) -> None:
        self.rejected.append(text)


def test_node_holds_chunks_and_publishes_the_whole_story_once():
    chunks = sc.SpeechChunks(clock=Clock())
    _marks(chunks, ["c0", "c1", "c2"])
    node = _Node(chunks)
    for chunk_id, text in zip(["c0", "c1", "c2"], STORY):
        sc.publish(node, text, chunk_id, 14.0, "yandex")
    assert node.published == [(" ".join(STORY), "c2")]
    assert any("одной репликой" in line for line in node.log.lines)


def test_node_without_the_joiner_publishes_each_phrase_as_before():
    node = _Node()
    sc.publish(node, STORY[0], "c0", 14.0, "yandex")
    assert node.published == [(STORY[0], "c0")]


def test_empty_chunk_mid_speech_is_silent_and_empty_last_chunk_releases_the_speech():
    chunks = sc.SpeechChunks(clock=Clock())
    _marks(chunks, ["c0", "c1", "c2"])
    node = _Node(chunks)
    sc.publish(node, STORY[0], "c0", 15.0, "yandex")
    node._active_utterance_id = "c1"
    sc.rejected(node, "", "respeaker", 15.0, None)
    assert node.published == [] and node.rejected == [], "кусок без слов посреди речи — молча, без «не расслышал»"
    node._active_utterance_id = "c2"
    sc.rejected(node, "", "respeaker", 3.0, None)
    assert node.published == [(STORY[0], "c2")]


def test_rejected_phrase_outside_a_long_speech_is_rejected_as_before():
    node = _Node(sc.SpeechChunks(clock=Clock()))
    node._active_utterance_id = "solo"
    sc.rejected(node, "не", "respeaker", 0.6, None)
    assert node.rejected == ["не"] and node.published == []


def test_end_mark_from_ros_publishes_the_speech():
    chunks = sc.SpeechChunks(clock=Clock())
    _marks(chunks, ["c0"], final_last=False)
    node = _Node(chunks)
    sc.publish(node, STORY[0], "c0", 15.0, "yandex")
    sc._on_mark(node, mark_payload("", "c0", 1, True))
    assert node.published == [(STORY[0], "")]
