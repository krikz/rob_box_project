"""#6706 — пароль-отзыв без вейка: на «emerge» робот отвечает «Unfold!», на «unfold» — «Emerge!».

Просьба владельца 21.12.2026. Проверяем на том, что STT робота действительно написал (журнал 21.12: «анфолт»,
«эллердж анфол», «эмирович»; 23.12: «илерч», «и ночь», «и марч анфолт», «эльрович»), что обычные слова и фразы не
срабатывают, что робот не отвечает на своё эхо, и обёртку подписки ``dialog_node``: голос — ответ кодом, чат и удержание
оператором — как раньше. Второй заход STT по-английски — ``stt/test_issue_6706_password_english.py``.
"""

from __future__ import annotations

from types import SimpleNamespace

import pytest

from rob_box_voice.core import call_response
from rob_box_voice.core.call_response import (
    ECHO_S,
    EMERGE,
    UNFOLD,
    CallResponse,
    near_password,
    password_of,
    phonetic,
    word_of,
)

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
        ("имерч", EMERGE),  # 23.12 14:24:21, Yandex
        ("илерч", EMERGE),  # 14:22:54
        ("леч", EMERGE),  # 14:22:44
        ("не ночь", EMERGE),  # 14:23:19
        ("и ночь", EMERGE),  # 14:23:28
        ("или орч", EMERGE),  # 14:24:40
        ("и мне ночь", EMERGE),  # 14:25:15
        ("и мне ночь анфолт", EMERGE),
        ("и марч", EMERGE),
        ("и марч анфолт", EMERGE),  # 14:26:46 — «emerge» разорвано надвое
        ("и марч инфолт", EMERGE),  # 14:26:55
        ("и марч анхуолт", EMERGE),  # 14:26:28
        ("иначе анфолт", EMERGE),  # 14:26:19
        ("анфоу", UNFOLD),  # 14:24:42
        ("анхуолт", UNFOLD),
        ("элерович", EMERGE),  # 23.12 15:07:21 — «чот не отвечает на мой эмердж»
        ("эльрович", EMERGE),  # 15:09:39
        ("Робот, и марч", EMERGE),
    ],
)
def test_what_the_robot_stt_heard_is_a_password(text, word):
    assert password_of(text, WAKE) == word


@pytest.mark.parametrize(
    "text",
    [
        "иначе",  # 09:32:17 — обычное слово, не пароль
        "смотри",
        "анфас",
        "энергия",
        "эмоция",
        "привет",
        "робот",
        "",
        "эмердж и ещё что-то",  # посреди фразы — не игра
        "скажи анфолд пожалуйста",
        "скажи анфолд",
        "анфолд иначе",
        "имеешь",  # по буквам близко к «имерч», но слово обычное
        "и меч",
        "и речь",  # слова не склеиваются во что попало
        "и лечь",
        "и вверх",
        "ночь",
        "а ночью мы спим",
        "умирают фул холл",  # Vosk на длинной фразе — слишком далеко
    ],
)
def test_ordinary_words_and_phrases_are_not_a_password(text):
    assert password_of(text, WAKE) is None


@pytest.mark.parametrize("text", ["имеешь", "и меч", "и речь", "химера", "инфо", "Энергия."])
def test_one_distorted_word_is_near_a_password(text):
    assert near_password(text)


@pytest.mark.parametrize(
    "text",
    [
        "эмердж",  # уже пароль
        "эльрович",
        "анфолд",
        "",
        None,
        "привет",
        "робот",
        "да",
        "стоп",
        "робот, который час",
        "энергия у нас быстро кончается",  # слово похоже, но фраза длинная
    ],
)
def test_passwords_and_ordinary_phrases_are_not_near(text):
    assert not near_password(text)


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
