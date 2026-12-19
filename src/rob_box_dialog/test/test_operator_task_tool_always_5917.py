"""Задание личности у ТАРС - всегда в срезе хода, как ``say`` (rob_box_project#5917, живая сессия 16.12.2026).

Сессия владельца в шлеме, 12:17-12:24Z: «тарс, давай придумаем задание для личности» - тул в срезе (группа ``task`` по
словам «задание», «личность»), а дальше черновик обсуждали без этих слов, и тула не было ни в одном ходе. ТАРС
проговаривал черновик голосом (на экран ТАРС 2 черновик выводит вызов тула - «на экране ничего нет»), на описание
сцены с музыкой запустил диджей-сет и анимацию сам, а на «запускаем» сказал динамиками через ``say`` «Привет,
мастерская! Я Тарс…». Реплики ниже - дословно из журнала супервизора (``[turn-v2]``, срез ``tools(N)``).
"""

import pytest

from rob_box_dialog import knowledge as kn
from rob_box_dialog.session import MusicStateRef, SessionSnapshot
from rob_box_dialog.tools_view import available_tools

TASK_TOOL = kn.HANDOFF_TOOLS[0]
#: Реплики оператора той сессии, на которых тула в срезе не было (журнал avatar-supervisor 16.12.2026).
SESSION_LINES = (
    "сейчас робот стоит на кирпичах у меня в мастерской давай придумаем чтобы он какую нибудь глупость говорил "
    "показывал анимацию играл музыку что нибудь такое весельчак какой нибудь такой",
    "тарф",
    "где подробности я не вижу",
    "у на экране ничего нет",
    "еще раз ты упустил момент робот стоит на кирпичах понял тарс он ехать не может тарс",
    "я не вижу черновик где черновик",
    "давай добавим спецэффекты разные которые есть на глазах",
    "таз блять",
    "запускаем",
)


def _snap(agent: str, **kw) -> SessionSnapshot:
    return SessionSnapshot(agent=agent, session_id="t", epoch=0, started_at=0.0, **kw)


def _names(agent: str, text: str, **kw) -> list:
    return [t.name for t in available_tools(_snap(agent, **kw), agent=agent, text=text)]


def test_the_task_tool_is_the_personality_task():
    assert kn.HANDOFF_TOOLS == ("personality_task",)
    assert kn.TOOL_GROUPS["task"].tools == kn.HANDOFF_TOOLS


@pytest.mark.parametrize("text", SESSION_LINES)
def test_operator_sees_the_task_tool_whatever_the_words(text):
    names = _names("operator", text)

    assert TASK_TOOL in names and "say" in names
    assert len(names) <= kn.TOOLS_VISIBLE_MAX


def test_task_tool_survives_a_full_music_slice():
    """Музыка играет и названа словами: шесть музыкальных схем не вытесняют задание (оно стоит до групп)."""
    names = _names("operator", "включи диджей сет и музыку погромче", music=MusicStateRef("playing"))

    assert TASK_TOOL in names
    assert {"stop_music", "dj_set"} <= set(names)
    assert len(names) <= kn.TOOLS_VISIBLE_MAX


@pytest.mark.parametrize("text", ("давай придумаем задание для личности", "запускаем"))
def test_the_personality_never_gets_the_task_tool(text):
    assert TASK_TOOL not in _names("personality", text)


def test_the_chat_gets_the_task_tool_by_the_words_only():
    """Чат Telegram 17.12.2026 15:40-15:44Z: «передай это личности» восемь раз, канала не было. Тул чату дан каталогом,
    но всегда в срезе он только у ТАРС: у чата его открывают слова «задание»/«личность», иначе он вытеснял бы тулы
    лиц из среза чата."""
    assert kn.HANDOFF_ALWAYS_AGENTS == ("operator",)
    assert TASK_TOOL in _names("telegram", "передай это личности: Гой еси, Духъ Машинный")
    assert TASK_TOOL in _names("telegram", "давай придумаем задание для личности")
    assert TASK_TOOL not in _names("telegram", "найди похожих на 71cda108")
