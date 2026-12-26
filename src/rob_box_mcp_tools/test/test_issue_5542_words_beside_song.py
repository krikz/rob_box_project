"""«Спой хором X и поздравь всех» (#5542): музыке — только песня, поздравление говорит ход.

Живой ход 24.12.2026 09:23:56Z: «робот спой хором лэтэт сноу и поздравь всех с наступающим новым годом». Адаптер отдаёт
тулу всю реплику хода (``llm_adapter.apply_turn_context``), и поздравление стояло в названии песни. Кто и когда его
говорит — ``turn.words_then_song`` ядра и его тесты.
"""

from __future__ import annotations

import asyncio

import pytest

from rob_box_dialog import knowledge as dkn
from rob_box_dialog.address import VOICE, Addressed
from rob_box_dialog.command import Command
from rob_box_dialog.session import Session
from rob_box_dialog.turn import Answer, TurnEngine
from rob_box_mcp_tools.engine.sung_order import song_words

from .test_issue_5542_choir_order import stand  # noqa: F401 — стенд ``request_music`` с хором
from .test_sing_route_host_4079 import OrderPorts, _named_host

pytestmark = pytest.mark.unit

GREETING = "поздравь всех с наступающим новым годом"


@pytest.mark.parametrize("heard, song", [
    (f"робот спой хором лэтэт сноу и {GREETING}", "робот спой хором лэтэт сноу"),
    ("поздравь Машу с днём рождения, а потом спой хором калинку", "спой хором калинку"),
    ("сыграй калинку и расскажи, кто её написал", "сыграй калинку"),
])
def test_the_words_about_the_song_come_without_the_words_to_say(heard, song):
    assert song_words(heard) == song


@pytest.mark.parametrize("heard", [
    None,
    "",
    "робот спой хором калинку",
    "сыграй калинку и спой её",
    "спой хором калинку и поздравь в ней Машу",
    "поздравь всех",
])
def test_one_request_stays_as_it_was_said(heard):
    assert song_words(heard) == heard


def test_the_order_gets_the_song_and_the_rest_of_the_turn_untouched(stand, monkeypatch):  # noqa: F811 — фикстура
    orders = []
    real = stand.req.order

    def order(*args, **options):
        orders.append((args, options))
        return real(*args, **options)

    monkeypatch.setattr(stand.req, "order", order)
    stand.req.execute(intent="melody", text="сыграй валькирии", turn_id="t7", mood="весело",
                      heard_text=f"сыграй валькирии и {GREETING}")
    assert orders == [(("melody", "сыграй валькирии", "весело", None, "t7", "сыграй валькирии"),
                       {"engine": None, "chat": None, "recited": None})]


class SpokenPorts(OrderPorts):
    """Порты хода с моделью: слова отзвучали сразу, порядок сказанного и заказанного — в ``story``."""

    def __init__(self, words):
        super().__init__()
        self.answer, self.engine, self.story = Answer(Command(speech=words)), None, []

    async def execute(self, actions, snapshot, turn_id):
        self.story += [("order", call.tool, dict(call.args)) for call in actions]
        return await super().execute(actions, snapshot, turn_id)

    def say(self, turn_id, epoch, text, *args, **kwargs):
        self.story.append(("say", text))
        speech_id = f"sp{len(self.story)}"
        loop = asyncio.get_running_loop()
        loop.call_soon(self.engine.speech_started, speech_id)
        loop.call_soon(self.engine.speech_ended, speech_id, len(text))
        return speech_id


def test_the_turn_greets_first_and_then_orders_only_the_song(monkeypatch):
    """Ход ядра с путём пения робота: поздравляет модель, песню после него заказывает код — без слов поздравления."""
    monkeypatch.setattr(dkn, "STOP_SPEECH_POLL_S", 0.01)
    host, _lines, asked = _named_host()
    ports = SpokenPorts("С новым годом, друзья!")
    ports.engine = TurnEngine(Session("personality"), ports, system_prompt="Ты робот.", sing=host)
    done = asyncio.run(ports.engine.run(Addressed("сыграй калинку и поздравь всех с новым годом", VOICE)))
    assert ports.story[:2] == [
        ("say", "С новым годом, друзья!"),
        ("order", "request_music", {"intent": "melody", "text": "сыграй калинку"}),
    ]
    assert asked == ["сыграй калинку"] and done.llm_calls == 1
