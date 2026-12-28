"""Чего просили, а робот не смог (#4033): темы из слов робота, отказы тулов, окна харнесса. Фразы выдуманы."""

from __future__ import annotations

import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "scripts" / "observability"))

import log_requests as lr  # noqa: E402

B = 1793743000.0


def _dialog(ts: float, body: str) -> str:
    return f"[dialog_node-3] [INFO] [{ts:.9f}] [dialog_node]: {body}"


def _event(tail: str) -> str:
    return _dialog(B, f"📨 [execute] событие {tail} ход_ждёт=True запрос=True")


@pytest.fixture(autouse=True)
def words_of_docs(monkeypatch):
    """Словарь документов: «телеграм» и ``wifi`` — свои слова проекта, «Василий» в нём нет."""
    monkeypatch.setattr(lr, "_docs_words", lambda: {"wifi": (5, 0), "телеграм": (9, 2), "чайник": (3, 0)})


@pytest.mark.parametrize(
    "reply, topic",
    [
        ("Я не умею варить кофе, зато могу спеть.", "варить кофе"),
        ("Кофе я варить не умею.", "варить кофе"),
        ("К сожалению, не могу вскипятить чайник!", "вскипятить чайник"),
        ("У меня нет датчика дождя.", "нет датчика дождя"),
        ("Датчика дождя у меня нет.", "нет датчика дождя"),
        ("У меня нет доступа к календарю.", "нет доступа к календарю"),
    ],
)
def test_the_topic_is_the_verb_with_its_object(reply, topic):
    assert [found.text for found in lr.topics(reply)] == [topic]


@pytest.mark.parametrize(
    "reply",
    [
        "Не могу поехать прямо сейчас, я на зарядке.",
        "Не могу поехать: дверь закрыта.",
        "Не могу найти такого человека.",
        "У меня нет слов!",
        "У меня нет доступа.",
        "Не могу помочь.",
        "Я умею варить кофе.",
    ],
)
def test_a_busy_minute_or_a_failed_search_is_not_a_missing_skill(reply):
    assert lr.topics(reply) == []


def test_one_reply_gives_a_topic_once():
    assert len(lr.topics("Не умею варить кофе. Правда, не умею варить кофе!")) == 1


@pytest.mark.parametrize(
    "reply, public",
    [
        ("Не умею варить кофе.", True),
        ("Не умею настраивать wifi.", True),
        ("Не умею звонить Василию.", False),
        ("Не умею набирать 112.", False),
        ("Не умею открывать Zorbix.", False),
    ],
)
def test_a_name_a_number_and_a_foreign_word_stay_on_the_host(reply, public):
    assert [found.public for found in lr.topics(reply)] == [public]


@pytest.mark.parametrize(
    "tail, code",
    [
        ("approach_person 0123456789ab/0 rejected person_not_in_view", "approach_person:person_not_in_view"),
        ("follow_person 0123456789ab/c1/0 rejected lock_held", "follow_person:lock_held"),
        ("find_person 0123456789ab/0 timeout", "find_person:timeout"),
        ("find_person 0123456789ab/0 rejected вышло время ожидания", "find_person:timeout"),
        ("request_music 0123456789ab/0 rejected не вышло совсем", "request_music:other"),
        ("Странный-тул 0123456789ab/0 rejected lock_held", "?:lock_held"),
    ],
)
def test_a_refusal_is_the_tool_and_the_code(tail, code):
    assert lr.refusal(_event(tail)) == code


@pytest.mark.parametrize(
    "tail",
    [
        "approach_person 0123456789ab/0 done",
        "follow_person 0123456789ab/0 rejected canceled",
        "music_library 0123456789ab/0 rejected needs_confirmation",
        "memory_forget 0123456789ab/0 rejected needs_forget_me_confirmation ход_ждёт=True запрос=True",
    ],
)
def test_done_stopped_and_asked_first_are_not_refusals(tail):
    """«Стереть всё? Скажи «да, забудь»» - вопрос: 28.12.2026 смотритель счёл его отказом."""
    assert lr.refusal(_event(tail)) is None


def test_the_words_come_from_the_voice_and_from_the_answer_of_the_model():
    voiced = _dialog(B, "🔊 TTS: speech_id=ab12, gain=1.0, text='Кофе варить не умею.'")
    answer = '[dialog_node-3] 🔎 LLM RESPONSE: content=\'\' finish=tool_calls tool_calls=[{"speech": "Не умею."}]'
    assert lr.said(voiced) == ["Кофе варить не умею."]
    assert lr.said(answer) == ["Не умею."]
    assert lr.said(_dialog(B, "📨 [execute] событие observe")) == []


def test_a_cut_line_gives_only_whole_sentences():
    """Журнал режет реплику: по обрывку «не умею вари» тему не заводим."""
    cut = _dialog(B, "🔊 TTS: speech_id=ab12, gain=1.0, text='Песню спою. А вот кофе не умею вари")
    assert lr.said(cut) == ["Песню спою."]


def test_harness_windows_open_and_close():
    lines = [
        _dialog(B, "🧪 [e2e] e2e-БД: off"),
        _dialog(B + 10, "🧪 [e2e] e2e-БД: /tmp/a.db"),
        _dialog(B + 20, "🧪 [e2e] e2e-БД: /tmp/a.db"),
        _dialog(B + 30, "🧪 [e2e] e2e-БД: off"),
        _dialog(B + 40, "🧪 [e2e] e2e-БД: /tmp/b.db"),
    ]
    assert lr.harness_windows(lines) == [(B + 10, B + 30), (B + 40, float("inf"))]
