"""Задание оператора - не вопрос о каталоге звуков (стенд 16.12.2026 15:31:13-15:31:19Z, роль «кот Бегемот»).

Задание личности от оператора (``source=operator``, 2126 знаков) несло «Звук: короткий «ха-ха» (play_sound) на удачной
шутке» и «Веди счёт: сколько лиц на…». ``tools_view.catalogs_asked`` по всему тексту увидел вопрос «сколько … звук»,
``turn.catalog_owed`` вернул модели ``sound_catalog``, после повтора код выкинул её анимации и чтение точек, сам прочитал
``get_sound_info`` и сказал «Звуков у меня 53: эмоции — 21, интерфейс — 12, эффекты — 20. Назвать какие-нибудь?» -
роль не началась. Ход задания оператора (``knowledge.TASK_SOURCES``) - не вопрос человека: каталога он не требует.

LLM нет: ответы модели - заготовки, владельцы - заглушки (``test_sound_answer_after_query_n109``).
"""

import asyncio

import pytest

from rob_box_dialog import knowledge as kn
from rob_box_dialog.address import VOICE, Addressed
from rob_box_dialog.command import Command, ToolCall
from rob_box_dialog.session import Session
from rob_box_dialog.tools_view import catalogs_asked
from rob_box_dialog.turn import TurnEngine, _Turn, catalog_owed

from test_sound_answer_after_query_n109 import SOUND_DATA, Ports, _answer

#: Слова задания из живого хода (сокращено): «звук» и «сколько» - в разных фразах.
TASK = ("Задание от оператора: РОЛЬ: ты — кот Бегемот. Называй себя «кот Бегемот, учёный и почтенный». "
        "Звук: короткий «ха-ха» (play_sound) на удачной шутке. Веди счёт: сколько лиц нашёл, говори вслух.")
GREETING = "Не шалю, никого не трогаю, починяю примус."
HAPPY = ToolCall("play_animation", {"animation": "happy"})


def _turn(text, source):
    return _Turn("t1", 0, text, source, deadline=None)


def _run(ports, text, source):
    asyncio.run(TurnEngine(Session("personality"), ports, system_prompt="Ты робот.").run(Addressed(text, source)))


def _reads(ports):
    return [call for batch in ports.executed for call in batch if call[0] == kn.SOUND_CATALOG_TOOL]


def test_operator_task_with_sound_and_count_words_starts_the_role_not_the_sound_catalog():
    ports = Ports([_answer(speech=GREETING, actions=(HAPPY,))], {kn.SOUND_CATALOG_TOOL: ("done", SOUND_DATA)})
    _run(ports, TASK, "operator")
    assert len(ports.asked) == 1, "без повтора «каталог звуков без данных»"
    assert ports.executed == [[("play_animation", {"animation": "happy"})]], "анимация роли исполнена"
    assert _reads(ports) == [], "каталог звуков код сам не читал"
    assert GREETING in ports.said and not any(said.startswith("Звуков у меня") for said in ports.said)


@pytest.mark.parametrize("source, expected", [
    ("operator", ""),
    (kn.TASK_SOURCE, ""),
    (VOICE, kn.VIOLATION_SOUND_CATALOG),
])
def test_only_a_person_asks_for_the_catalog(source, expected):
    """Те же слова от человека правило каталога ловит, как раньше; задание и его продолжение - нет."""
    assert "sounds" in catalogs_asked(TASK)
    snap = Session("personality").snapshot
    assert catalog_owed(snap, _turn(TASK, source), Command(speech=GREETING, actions=(HAPPY,))) == expected


def test_task_sources_are_the_operator_task_and_its_continuation():
    assert set(kn.TASK_SOURCES) == {"operator", kn.TASK_SOURCE}
