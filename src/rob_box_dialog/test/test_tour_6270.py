"""Экскурсия: встретить гостей, на каждой точке развернуться к ним и посмотреть, все ли здесь (rob_box_project#6270, шаг 3).

Слово владельца (ТГ 18.12.2026 22:39Z): «интересно глянуть, как он будет вести себя как гид: в дверь заходят два
человека, и он их водит и рассказывает». Проба на стенде с гостями (сим vector, 19.12.2026 03:55Z, ядро 0.7.165, без
правил экскурсии): модель сразу поехала по точкам с готовыми словами «Это столовая… Оба на месте? Отлично, идём
дальше.» - к гостям не подъехала (они остались в холле), ни разу не развернулась, «оба на месте» сказала, не посмотрев.

Правило ``tour``: встреча - разворот и подъезд к гостям с поручением поздороваться; на каждой точке - поездка и шаг
разворота ``move_direction`` 180° с поручением по приезде: посмотреть камерой, все ли здесь, рассказать о месте. Ход
по приезде после разворота знает место - имя поездки перед разворотом (``stop_place``).

LLM нет: ответы модели - заготовки, владельцы - заглушки (``stop_stand``).
"""

import asyncio

import pytest

from rob_box_dialog import action_chain as ac
from rob_box_dialog import knowledge as kn
from rob_box_dialog.address import VOICE, Addressed
from rob_box_dialog.command import Command, parse, validate
from rob_box_dialog.turn import Answer, settle, stop_place
from stop_stand import LOOK, SPEAK, TRIP, Ports, engine_for, trip, words  # noqa: E402 — стенд рядом

TURN = kn.MOVE_DIRECTION_TOOL
LOOK_AROUND = "Посмотри камерой, все ли двое гостей здесь; все - коротко расскажи о месте; меньше - позови их."
ORDER = ("Робот, ты гид: встреть двоих гостей и поезжай с ними в столовую, на месте развернись к ним, проверь, что оба "
         "здесь, расскажи о столовой и вернись в холл.")


@pytest.fixture(autouse=True)
def _quick(monkeypatch):
    monkeypatch.setattr(kn, "STOP_SPEECH_POLL_S", 0.01)
    monkeypatch.setattr(kn, "STOP_REPLY_WINDOW_S", 0.0)
    monkeypatch.setattr(kn, "STOP_REPLY_WINDOW_AFTER_WORDS_S", 0.0)
    monkeypatch.setattr(kn, "STOP_REPLY_STT_LAG_S", 0.0)


def turn_around(then=None):
    """Разворот на месте. ``angle`` (#6137) есть в каталоге продукта на роботе, а в каталоге пакета ядра его ещё нет -
    тест не зависит от каталога: поворот по умолчанию."""
    item = {"tool": TURN, "args": {"direction": "направо"}}
    if then is not None:
        item[kn.STOP_BRIEF_FIELD] = then
    return item


def tour():
    """Экскурсия по правилу: разворот, подъезд к гостям с приветствием, столовая и разворот, холл и разворот."""
    meet = {"tool": kn.APPROACH_TOOL, "args": {}, kn.STOP_BRIEF_FIELD: "Поздоровайся с гостями, представься гидом."}
    return parse({"speech": "Встречаю гостей!", "actions": [
        turn_around(), meet, trip("столовая"), turn_around(LOOK_AROUND), trip("холл"),
        turn_around("Попрощайся с гостями."),
    ]})


# --- правило --------------------------------------------------------------------------------------------------------


def _rule(key):
    [rule] = [rule for rule in kn.PROMPT_RULES if rule.key == key]
    return rule.text


def test_the_tour_rule_meets_the_guests_and_turns_to_them_at_each_place():
    text = _rule("tour")
    assert "You lead people who walk behind you" in text
    assert "then `approach_person` with a `then` note: greet them" in text
    assert "else a turn step `move_direction` «направо» with `angle` 180" in text
    assert "put the turn step after the trip and give the note to it" in text
    assert "count the people against how many you lead" in text
    assert "Never say in ready words that everyone is here: you have not looked." in text
    assert "at most 8 actions" in text and kn.CHAIN_ROUTE_ACTIONS_MAX == 8


def test_the_tour_rule_is_in_the_prompt_of_the_personality():
    assert "You lead people who walk behind you" in kn.prompt_rules(kn.AGENTS[0])
    assert "You lead people who walk behind you" not in kn.prompt_rules(kn.TEXT_CHANNEL_AGENT)


# --- план ------------------------------------------------------------------------------------------------------------


def test_the_tour_plan_is_a_valid_chain_within_the_route_limit():
    tools = [TRIP, TURN, kn.APPROACH_TOOL, LOOK, SPEAK]
    checked = validate(tour(), tools)
    assert isinstance(checked, Command), checked
    assert ac.runs_as_chain(checked.actions)
    assert not ac.over_limit(ac.chain_of(checked.actions))


def test_the_place_of_a_turn_is_the_trip_before_it():
    chain = ac.chain_of(tour().actions)
    assert stop_place(chain, 3) == "столовая", "разворот после столовой - остановка в столовой"
    assert stop_place(chain, 5) == "холл"
    assert stop_place(chain, 0) == "", "разворот в самом начале - места нет"
    assert stop_place(chain, 2) == "столовая"


# --- вереница --------------------------------------------------------------------------------------------------------


def test_the_stop_after_a_turn_knows_its_place_and_reads_its_notes():
    """После разворота в столовой ход по приезде видит «[приехал: столовая. …]» и читает блокнот столовой."""
    ports = Ports([Answer(tour(), "stub"), words("Здравствуйте! Я ваш гид, идите за мной."),
                   words("Это столовая, здесь обедают."), words("Спасибо, до свидания!")],
                  notes={"столовая": ["Гостям нравится рассказ про пироги."]})

    async def main():
        engine = engine_for(ports)
        await engine.run(Addressed(ORDER, VOICE))
        await asyncio.wait_for(settle(engine), 10.0)

    asyncio.run(main())
    stops = [messages[-1]["content"].splitlines()[-1] for messages, _tools in ports.asked[1:]]
    assert stops[1] == kn.STOP_NOTE.format(place="столовая", brief=LOOK_AROUND)
    assert stops[2].startswith("[приехал: холл.")
    reads = [args["query"] for tool, args, _owner in ports.memory if tool == kn.ROUTE_NOTES_READ_TOOL]
    assert "столовая" in reads and "холл" in reads
    said = [row[1] for row in ports.log if row[0] == "say"]
    assert "Это столовая, здесь обедают." in said
