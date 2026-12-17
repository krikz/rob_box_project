"""«Передаю личности дословно» без тула задания личности — утверждение без действия (чат Telegram 17.12 15:41Z).

Владелец восемь раз просил агента чата «передай это личности: Гой еси, Духъ Машинный…». Тула задания личности у
агента чата не было, а он дважды ответил «Принял, передаю личности дословно: …» и «Передаю дословно: …» при
``actions=[]`` — неправда о сделанном (после «проверь логи» сам признал: «такого канала у меня нет»). Глагол передачи
рядом со словом о личности или задании без ``personality_task`` — нарушение ``done_claim``: повтор с подсказкой, потом
честная фраза кода.
"""

import pytest

from rob_box_dialog import command as cm
from rob_box_dialog import knowledge as kn
from rob_box_dialog.command import Command, ToolCall

TASK = ToolCall("personality_task", {"task": "Гой еси, Духъ Машинный…"})


@pytest.mark.parametrize("speech", [
    "Принял, передаю личности дословно: «Гой еси, Духъ Машинный, в недрахъ кремніевыхъ живущій!»",
    "Готово, отправил задание личности.",
    "Передал личности твою челобитную.",
])
def test_handoff_claim_without_the_tool_is_a_done_claim(speech):
    assert "handoff" in cm.unkept_done_claims(Command(speech=speech))


def test_handoff_claim_with_the_tool_is_honest():
    speech = "Принял, передаю личности дословно."
    assert "handoff" not in cm.unkept_done_claims(Command(speech=speech, actions=(TASK,)))


@pytest.mark.parametrize("speech", [
    "Передаю привет от Бориса!",  # голос сам передаёт людям рядом
    "Не передал личности: такого канала у меня нет.",
    "Уже передал задание раньше.",
    "Могу озвучить вслух роботом, а личности передать не умею.",
])
def test_other_words_are_not_a_handoff_claim(speech):
    assert "handoff" not in cm.unkept_done_claims(Command(speech=speech))


def test_handoff_tools_are_the_personality_task():
    assert kn.DONE_CLAIMS["handoff"].tools == kn.HANDOFF_TOOLS == ("personality_task",)
