"""Слова песни, которые дал человек, поются как есть (rob_box_project#6327, стенд 19.12.2026 12:43Z, `zub`, №98).

«Робот, спой песню с этими словами: Зима пришла в наш тихий город, снег ложится на дома, …» - путь пения живой, сегменты
писала модель: шесть строк человека спеты дословно, за ними три её собственных. Теперь сегменты песни и рэпа со
словами человека строит код (``given_words``); модель выбирает вид и подложку.

LLM нет: ответ модели - заготовка, владелец выступления - заглушка, что запоминает выступление.
"""

import asyncio

import pytest

from rob_box_dialog import knowledge as kn
from rob_box_dialog.address import VOICE, Addressed
from rob_box_dialog.command import Command, Performance
from rob_box_dialog.given_words import given_lines, lines_of, sung_as_given, verses, words_of
from rob_box_dialog.session import Session
from rob_box_dialog.turn import Answer, TurnEngine

HEARD = ("Робот, спой песню с этими словами: Зима пришла в наш тихий город, снег ложится на дома, фонари горят как "
         "звёзды, и на улице темно, ветер воет за окошком, а в печи трещит огонь.")
LINES = ("Зима пришла в наш тихий город,", "снег ложится на дома,", "фонари горят как звёзды,", "и на улице темно,",
         "ветер воет за окошком,", "а в печи трещит огонь.")
#: Сегменты модели со стенда: строки человека и три её собственных.
MODEL_SEGMENTS = ("Зима пришла в наш тихий город,\nснег ложится на дома,\nфонари горят как звёзды,\nи на улице темно.",
                  "Ветер воет за окошком,\nа в печи трещит огонь.\nОн согреет нас немножко,\nи уляжется тревога,\n"
                  "и уляжется тревога.")


def song(segments=MODEL_SEGMENTS, kind="song", **fields):
    return Command(perform=Performance(kind=kind, segments=tuple(segments), backing="calm", **fields))


# -- слова человека ---------------------------------------------------------------------------------------------------


def test_the_words_after_the_phrase_are_the_lines_of_the_song():
    assert words_of(HEARD).startswith("Зима пришла") and words_of(HEARD).endswith("трещит огонь.")
    assert given_lines(HEARD) == LINES


def test_written_lines_stay_lines():
    text = "спой песню с этими словами:\n" + "\n".join(f"строка номер {n} про зиму и снег" for n in range(1, 7))
    assert given_lines(text) == tuple(f"строка номер {n} про зиму и снег" for n in range(1, 7))


def test_quoted_words_are_the_words_inside_the_quotes():
    """Текст из чата: слова в кавычках, после них - просьба, а не строка песни."""
    text = "спой песню со словами «" + " ".join(f"{line}" for line in LINES) + "», пожалуйста"
    assert given_lines(text) == LINES


@pytest.mark.parametrize("text", [
    "спой песню со словами про зиму",
    "Робот, спой песню с этими словами: зима, снег, звёзды",
    "спой песню про зиму и снег",
])
def test_a_theme_is_not_the_words_of_a_song(text):
    assert given_lines(text) == ()


def test_verses_are_four_lines_each():
    assert verses(LINES) == ("\n".join(LINES[:4]), "\n".join(LINES[4:]))
    assert all(len(verse) <= kn.SEGMENT_MAX_CHARS for verse in verses(("а" * 300,) * 6))
    assert len(verses(("строка",) * 100)) == kn.SEGMENTS_MAX


def test_clauses_keep_their_marks_and_order():
    assert lines_of("раз, два! три? четыре… пять; шесть.") == ("раз,", "два!", "три?", "четыре…", "пять;", "шесть.")


def test_the_perform_rule_tells_what_to_do_with_given_words():
    """Слово владельца в ТГ 19.12.2026 16:40Z: «иногда интересно, чтобы он сочинил, используя слова, если там пара слов
    всего» - пара слов: песню пишет модель и держит в ней эти слова; целый текст поётся как есть (его кладёт код)."""
    [perform] = [rule for rule in kn.PROMPT_RULES if rule.key == "perform"]
    assert "a few words → compose it yourself and keep every one of those words in it" in perform.text
    assert "sung exactly as given" in perform.text


# -- команда ----------------------------------------------------------------------------------------------------------


def test_the_song_sings_the_human_lines_not_the_model_lines():
    sung, counts = sung_as_given(song(voice_per_segment=("", "")), HEARD)
    assert sung.perform.segments == verses(LINES) and counts == (6, 2)
    assert "Он согреет нас немножко," not in "\n".join(sung.perform.segments)
    assert sung.perform.kind == "song" and sung.perform.backing == "calm" and sung.perform.voice_per_segment is None


@pytest.mark.parametrize("cmd", [
    song(kind="tale"),
    Command(speech="Хорошо."),
])
def test_other_commands_stay_as_they_are(cmd):
    assert sung_as_given(cmd, HEARD) == (cmd, None)


def test_an_edit_of_a_running_song_stays_as_it_is():
    cmd = Command(perform=song().perform, edit_pending=True)
    assert sung_as_given(cmd, HEARD) == (cmd, None)


def test_without_the_words_the_model_writes_the_song():
    cmd = song()
    assert sung_as_given(cmd, "Робот, спой песню про зиму") == (cmd, None)


# -- ход: выступлению уходят строки человека ---------------------------------------------------------------------------


class _Ports:
    def __init__(self, command):
        self.command, self.performed = command, []

    async def ask(self, messages, tools, timeout_s):
        return Answer(self.command, "deepseek")

    async def execute(self, actions, snapshot, turn_id):
        return []

    def say(self, turn_id, epoch, text, voice=None, emotion=None):
        return "sp1"

    def stage(self, turn_id, epoch, stage, status, reason="", **kwargs):
        pass

    def cancel_speech(self, epoch, reason, boundary="as_requested"):
        pass

    def stop_perform(self, how):
        return False

    def intent(self, turn_id, epoch, kind):
        pass

    def perform(self, turn_id, epoch, perf, edit):
        self.performed.append(perf)
        return {"status": "pending"}


def test_the_turn_hands_the_human_lines_to_the_performer():
    ports = _Ports(song())
    asyncio.run(TurnEngine(Session("personality"), ports, system_prompt="Ты робот.").run(Addressed(HEARD, VOICE)))
    [perf] = ports.performed
    assert perf.segments == verses(LINES) and perf.kind == "song" and perf.backing == "calm"
