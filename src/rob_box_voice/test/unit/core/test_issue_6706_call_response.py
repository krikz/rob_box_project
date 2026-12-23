"""#6706 — пароль-отзыв без вейка: на «emerge» робот отвечает «Unfold!», на «unfold» — «Emerge!».

Просьба владельца 21.12.2026. Проверяем на том, что STT робота действительно написал (журнал 21.12: «анфолт»,
«эллердж анфол», «эмирович»; 23.12 на «emerge»: «и марч», «и ночь», «иначе» — «глянь, что он слышит на эмердж, и
пропиши это»), что обычные слова и фразы не срабатывают, что робот не отвечает на своё эхо, и обёртку подписки
``dialog_node``: голос — ответ кодом, чат и удержание оператором — как раньше.
"""

from __future__ import annotations

from types import SimpleNamespace

import pytest

from rob_box_voice.core import call_response
from rob_box_voice.core.call_response import ECHO_S, EMERGE, UNFOLD, CallResponse, password_of, phonetic, word_of

WAKE = ("робот", "роббокс")


# ── что услышал STT ───────────────────────────────────────────────────────────────────────────────────────────────


@pytest.mark.parametrize(
    "text, word",
    [
        ("анфолт", UNFOLD),  # 21.12 09:30:46, Yandex
        ("анфол", UNFOLD),
        ("эллердж анфол", EMERGE),  # 09:30:48 — пара, по первому слову
        ("эмирович", EMERGE),  # 09:32:31 — известное искажение
        ("эмёрдж", EMERGE),
        ("Эмердж.", EMERGE),
        ("имердж", EMERGE),
        ("эмерж", EMERGE),
        ("анфолд!", UNFOLD),
        ("Emerge", EMERGE),
        ("unfold.", UNFOLD),
        ("Робот, эмёрдж", EMERGE),  # с вейком — тоже
        ("роббокс анфолд", UNFOLD),
        # 23.12.2026, 12:24–14:28: всё, что Yandex записал на «emerge» хозяина и записи с паролями
        ("эмёрдж", EMERGE),
        ("имерч", EMERGE),
        ("илерч", EMERGE),
        ("леч", EMERGE),
        ("или орч", EMERGE),
        ("и мне ночь", EMERGE),
        ("и ночь", EMERGE),
        ("не ночь", EMERGE),
        ("иначе", EMERGE),
        ("и марч", EMERGE),  # союз «и» — оторванная первая гласная
        ("и мердж", EMERGE),
        ("э мёрдж", EMERGE),
        ("и марч анфолт", EMERGE),  # пара — по первому слову
        ("и марч инфолт", EMERGE),
        ("и марч анхуолт", EMERGE),
        ("иначе анфолт", EMERGE),
        ("и мне ночь анфолт", EMERGE),
        ("анфоу", UNFOLD),
        ("анфоуз", UNFOLD),
        ("Робот, и марч", EMERGE),
    ],
)
def test_what_the_robot_stt_heard_is_a_password(text, word):
    assert password_of(text, WAKE) == word


@pytest.mark.parametrize(
    "text",
    [
        "смотри",
        "анфас",
        "энергия",
        "эмоция",
        "привет",
        "робот",
        "",
        "эмердж и ещё что-то",  # посреди фразы — не игра
        "скажи анфолд пожалуйста",
        "умирают фул холл",  # Vosk на длинной фразе — слишком далеко
        "и речь",  # союз и короткое слово рядом с «имерч» — не пароль
        "и мера",
        "и март",
        "имеешь",
        "и день и ночь",  # услышанное искажение посреди фразы — обычные слова
        "а иначе никак",
    ],
)
def test_ordinary_words_and_phrases_are_not_a_password(text):
    assert password_of(text, WAKE) is None


def test_phonetic_key_of_cyrillic_and_latin():
    assert phonetic("Эмёрдж") == "emerdzh"
    assert phonetic("анфолт") == "anfolt"
    assert phonetic("Unfold!") == "unfold"
    assert word_of("ёлка") is None


# ── ответ и своё эхо ──────────────────────────────────────────────────────────────────────────────────────────────


class _Clock:
    def __init__(self):
        self.now = 1000.0

    def __call__(self):
        return self.now


def test_answers_both_ways():
    responder = CallResponse(lambda: WAKE, clock=_Clock())
    assert responder.answer("эмёрдж") == "Unfold!"
    assert responder.answer("Emerge") == "Unfold!"  # человек повторил пароль — снова ответ


def test_a_recording_with_both_words_is_answered_every_time():
    """Запись «Emerge. Unfold.» по кругу раз в 9 с (23.12 14:26–14:28): робот молчал на «и марч анфолт»."""
    clock = _Clock()
    responder = CallResponse(lambda: WAKE, clock=clock)
    for heard in ("иначе анфолт", "и марч анхуолт", "и марч анфолт", "и марч инфолт"):
        assert responder.answer(heard) == "Unfold!"
        clock.now += 9.2


def test_own_emerge_written_as_ordinary_words_is_still_an_echo():
    clock = _Clock()
    responder = CallResponse(lambda: WAKE, clock=clock)
    assert responder.answer("анфолт") == "Emerge!"
    clock.now += 1.5
    assert responder.answer("и марч") is None  # эхо «Emerge!» робота
    clock.now += ECHO_S
    assert responder.answer("и марч") == "Unfold!"


def test_own_echo_is_not_answered_but_the_human_word_is():
    clock = _Clock()
    responder = CallResponse(lambda: WAKE, clock=clock)
    assert responder.answer("эмёрдж") == "Unfold!"
    clock.now += 1.5
    assert responder.answer("анфолд") is None  # эхо «Unfold!» робота
    clock.now += ECHO_S
    assert responder.answer("анфолд") == "Emerge!"  # окно эха прошло — это уже человек


def test_not_a_password_changes_nothing():
    clock = _Clock()
    responder = CallResponse(lambda: WAKE, clock=clock)
    assert responder.answer("робот, который час?") is None
    assert responder.answer("анфолд") == "Emerge!"


# ── обёртка подписки dialog_node ──────────────────────────────────────────────────────────────────────────────────


class _Snapshot:
    def __init__(self, held: bool):
        self.epoch = 7
        self._held = held

    def top(self, scene):
        return object() if self._held and scene == "OperatorHold" else None


class _Logger:
    def __init__(self):
        self.lines = []

    def info(self, line):
        self.lines.append(line)


def _node(held: bool = False):
    said = []
    logger = _Logger()
    node = SimpleNamespace(
        _wake=list(WAKE),
        _session=SimpleNamespace(snapshot=_Snapshot(held)),
        _ports=SimpleNamespace(say=lambda agent, epoch, text: said.append((agent, epoch, text))),
        get_logger=lambda: logger,
    )
    return node, said, logger


def _msg(text, source="respeaker"):
    return SimpleNamespace(text=text, source=source, utterance_id="u1", chat_id=0)


def test_guard_answers_a_voice_password_with_code_speech():
    node, said, logger = _node()
    passed = []
    on_utterance = call_response.guard(node, passed.append)
    on_utterance(_msg("анфолт"))
    assert said == [("", 7, "Emerge!")]
    assert passed == []
    assert any("[пароль #6706]" in line for line in logger.lines)


def test_guard_passes_everything_else_to_the_dialog():
    node, said, _logger = _node()
    passed = []
    on_utterance = call_response.guard(node, passed.append)
    ordinary = _msg("робот, который час?")
    chat = _msg("emerge", source="telegram")
    on_utterance(ordinary)
    on_utterance(chat)
    assert passed == [ordinary, chat]
    assert said == []


def test_guard_respects_operator_hold():
    node, said, _logger = _node(held=True)
    passed = []
    message = _msg("эмёрдж")
    call_response.guard(node, passed.append)(message)
    assert said == []
    assert passed == [message]  # удержание разбирает диалог — строка «[hold] …» в журнале, как раньше
