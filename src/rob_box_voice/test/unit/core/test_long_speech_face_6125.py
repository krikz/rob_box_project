"""Лицо «слушаю», пока человек рассказывает роботу длинное (#6125, шаг 5).

Тексты — из живого сеанса 17.12 12:44Z (аудио-история про робота: «робот» в середине рассказа — не обращение) и
обращение «робот, послушай…» в начале длинной речи.
"""

from __future__ import annotations

import ast
import json
from pathlib import Path
from types import SimpleNamespace
from typing import Any, Dict, List

import pytest

from rob_box_dialog import knowledge as kn
from rob_box_dialog.session import Session
from rob_box_voice.core import long_speech_face as face
from rob_box_voice.core import speech_chunks as sc
from rob_box_voice.core.speech_split import mark_payload

WAKE = ("робот", "роббокс")
NOW = 1_000_000.0
STORY = "починить самому себе робот беспрекословно подчинился но когда владелец увидел его в таком состоянии"
TOLD = "робот послушай что сегодня было я пошёл в магазин а там на кассе стоял такой же робот как ты"


class _Log:
    def __init__(self) -> None:
        self.lines: List[str] = []

    def info(self, line: str) -> None:
        self.lines.append(line)


class _DialogNode:
    """``dialog_node`` в объёме модуля: сессия Личности, таблица вейков, логгер, подписки."""

    def __init__(self) -> None:
        self._session = Session("personality", clock=lambda: NOW, wake_words=WAKE)
        self._wake = list(WAKE)
        self.log = _Log()
        self.subscriptions: List[Any] = []

    def get_logger(self) -> _Log:
        return self.log

    def create_subscription(self, msg_type, topic, callback, depth) -> None:
        self.subscriptions.append((msg_type, topic, callback, depth))


@pytest.fixture
def shown(monkeypatch) -> List[Dict[str, Any]]:
    calls: List[Dict[str, Any]] = []
    monkeypatch.setattr(face.expression_client, "express", lambda node, **kw: calls.append(kw))
    return calls


def _partial(text: str, index: int = 0) -> str:
    return json.dumps({"phrase": "c0", "index": index, "text": text}, ensure_ascii=False)


def test_wake_at_the_start_of_a_long_speech_is_addressed():
    snap = _DialogNode()._session.snapshot
    assert face.addressed_why(TOLD, WAKE, snap, NOW) == "вейк в начале"
    assert face.addressed_why("ну вот робот слушай дальше", WAKE, snap, NOW) == "вейк в начале"


def test_wake_in_the_middle_of_a_story_is_not_an_address():
    """#6124: «робот» четвёртым словом чужого рассказа — не зов (17 из 19 таких за неделю)."""
    assert face.addressed_why(STORY, WAKE, _DialogNode()._session.snapshot, NOW) == ""


def test_alone_mode_takes_any_long_speech():
    node = _DialogNode()
    node._session.push_scene(kn.ALONE_SCENE, "user", ttl_s=600.0)
    assert face.addressed_why(STORY, WAKE, node._session.snapshot, NOW) == "наедине"


def test_silence_keeps_the_face_even_for_a_call():
    node = _DialogNode()
    node._session.push_scene("Silence", "user")
    assert face.addressed_why(TOLD, WAKE, node._session.snapshot, NOW) == ""


def test_partial_addressed_to_the_robot_shows_listening(shown):
    node = _DialogNode()
    assert face.on_partial(node, _partial(TOLD, index=1), clock=lambda: NOW) is True
    assert shown == [dict(turn_id="", epoch=node._session.snapshot.epoch, agent="personality",
                          emotion=face.LISTEN_SCENE, ttl_ms=face.LISTEN_TTL_MS)]
    assert face.LISTEN_SCENE in kn.REFLEXES["addressed"].face, "та же сцена, что у рефлекса «addressed»"
    assert any("👂 [#6125]" in line and "кусок 2" in line for line in node.log.lines)


@pytest.mark.parametrize("data", ["", "не json", "[1, 2]", _partial(STORY)])
def test_broken_or_foreign_partial_keeps_the_face(shown, data):
    node = _DialogNode()
    assert face.on_partial(node, data, clock=lambda: NOW) is False
    assert shown == [] and node.log.lines == []


def test_watch_subscribes_to_the_partial_topic(shown):
    node = _DialogNode()
    face.watch(node, SimpleNamespace)
    (_type, topic, callback, _depth), = node.subscriptions
    assert topic == sc.PARTIAL_TOPIC
    callback(SimpleNamespace(data=_partial(TOLD)))
    assert len(shown) == 1


def test_dialog_node_watches_long_speech():
    """Шов: ``DialogNode.__init__`` подписывает модуль (иначе тема без читателя и лицо молчит)."""
    source = Path(__file__).resolve().parents[3] / "rob_box_voice" / "dialog_node.py"
    tree = ast.parse(source.read_text(encoding="utf-8"))
    init = next(n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef) and n.name == "__init__"
                and any(isinstance(c, ast.ClassDef) and c.name == "DialogNode" and n in c.body
                        for c in ast.walk(tree)))
    calls = [ast.unparse(n.func) for n in ast.walk(init) if isinstance(n, ast.Call)]
    assert "long_speech_face.watch" in calls


# --- stt_node: текст идущей речи ------------------------------------------------------------------------------------


class _SttNode:
    """``stt_node`` в объёме склейки: публикация реплики и темы текста идущей речи."""

    def __init__(self, chunks: sc.SpeechChunks) -> None:
        self._speech_chunks = chunks
        self.partials: List[Dict[str, Any]] = []
        self.published: List[str] = []
        self.log = _Log()
        self._speech_partial = lambda data: self.partials.append(json.loads(data))

    def get_logger(self) -> _Log:
        return self.log

    def publish_result(self, text: str, utterance_id: str = "", duration_s: float = 0.0, provider: str = "") -> None:
        self.published.append(text)


def test_each_held_chunk_sends_the_speech_so_far():
    chunks = sc.SpeechChunks(clock=lambda: 100.0)
    for index, chunk_id in enumerate(["c0", "c1", "c2"]):
        chunks.on_mark(mark_payload(chunk_id, "c0", index, index == 2))
    node = _SttNode(chunks)
    parts = [TOLD, "и он мне говорит", "вот такая история"]
    for chunk_id, text in zip(["c0", "c1", "c2"], parts):
        sc.publish(node, text, chunk_id, 15.0, "yandex")
    assert node.partials == [
        {"phrase": "c0", "index": 0, "text": parts[0]},
        {"phrase": "c0", "index": 1, "text": f"{parts[0]} {parts[1]}"},
    ], "последний кусок текста идущей речи не шлёт — вся речь уходит репликой"
    assert node.published == [" ".join(parts)]


def test_phrase_outside_a_long_speech_sends_no_partial():
    node = _SttNode(sc.SpeechChunks(clock=lambda: 100.0))
    sc.publish(node, "робот какой у тебя сейчас вайб", "solo", 4.0, "yandex")
    assert node.partials == [] and node.published == ["робот какой у тебя сейчас вайб"]


def test_stt_watch_creates_the_partial_publisher():
    sent: List[Any] = []
    publishers: List[str] = []

    class _Pub:
        def publish(self, msg) -> None:
            sent.append(msg)

    class _Node:
        def create_publisher(self, msg_type, topic, depth):
            publishers.append(topic)
            return _Pub()

        def create_subscription(self, *args) -> None:
            pass

        def create_timer(self, *args) -> None:
            pass

    node = _Node()
    sc.watch(node, SimpleNamespace)
    assert publishers == [sc.PARTIAL_TOPIC]
    node._speech_partial("{}")
    assert sent[0].data == "{}"
