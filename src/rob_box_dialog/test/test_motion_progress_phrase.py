"""Промежуточная фраза хода, что ждёт движения: «Еду.», а не «Секунду, думаю.» (17.12.2026 01:10:41Z).

«Роббокс, подъедь к человеку» → ``approach_person``; подъезд ехал 19 с, на шестой секунде код сказал «Минутку,
обдумываю.» - робот ехал у всех на виду, а говорил, что думает; «Подъехал.» - ещё через 15 с. На стенде HIL 16.12
(23:36:36Z, 23:38:23Z) - то же. Ключ фразы - по тому, чего ход ждёт (``knowledge.PROGRESS_PHRASES``): движение
(``action.motion``) - ``motion.progress``.

LLM нет: ответы модели - заготовки, владелец подъезда отвечает с задержкой.
"""

import asyncio

import pytest

from rob_box_dialog import knowledge as kn
from rob_box_dialog import phrases
from rob_box_dialog.address import VOICE, Addressed
from rob_box_dialog.command import Command, ToolCall
from rob_box_dialog.session import Session
from rob_box_dialog.turn import Answer, TurnEngine
from test_identity_ask_a29 import Ports

APPROACH = ToolCall(kn.APPROACH_TOOL, {})


@pytest.fixture(autouse=True)
def _quick(monkeypatch):
    monkeypatch.setattr(kn, "PROGRESS_AFTER_S", 0.05)


class SlowApproach(Ports):
    """Подъезд к человеку едет ``drive_s`` секунд, потом ``done``."""

    def __init__(self, answers, drive_s=0.4):
        super().__init__(answers)
        self.drive_s = drive_s

    async def execute(self, actions, snapshot, turn_id):
        results = await super().execute(actions, snapshot, turn_id)
        await asyncio.sleep(self.drive_s)
        return results


def _run(ports, text="Роббокс, подъедь к человеку"):
    asyncio.run(TurnEngine(Session("personality"), ports, system_prompt="Ты робот.").run(Addressed(text, VOICE)))


def test_waiting_for_motion_says_it_drives_not_that_it_thinks():
    ports = SlowApproach([Answer(Command(actions=(APPROACH,)), "deepseek")])
    _run(ports)
    assert ports.executed == [[(kn.APPROACH_TOOL, {})]]
    filler, *rest = ports.said
    assert filler in phrases.catalog()["motion.progress"], ports.said
    assert filler not in phrases.catalog()[kn.PROGRESS_LLM_PHRASE]
    assert rest, "итог подъезда звучит после фразы ожидания"


def test_motion_progress_key_is_in_the_table_and_the_catalog():
    assert kn.PROGRESS_PHRASES["action.motion"] == "motion.progress"
    assert "motion.progress" in kn.PHRASE_KEYS
    assert all("дума" not in text and "соображ" not in text for text in phrases.catalog()["motion.progress"])
