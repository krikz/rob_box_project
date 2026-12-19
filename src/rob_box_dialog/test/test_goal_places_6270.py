"""«Куда ещё» видит места, где робот ещё не был; запись блокнота на остановке не звучит (rob_box_project#6270).

Стенд HIL 19.12.2026, выкатка №89 (ядро 0.7.165), «продай три газеты», везде отказы (03:40-03:59Z):

- ход «куда ещё» промолчал: в его срезе не было ``list_waypoints`` - других мест модель не видела. Срез выбирался и по
  пометке хода, а в ней среди мест, где робот уже был, - «библиотека»: она открыла группу музыки, и та вытеснила точки;
- на кафедре робот вслух прочёл свою запись: «Запомнил: На кафедре Борис Аркадьевич отказался покупать газету у кота
  Бегемота.» - модель вызвала ``memory_save`` без речи, и успех записи сказал код.

Теперь в пометке «куда ещё» - места карты, где робот ещё не был; срез этого хода - по словам просьбы; записи блокнота
в ходах на остановке код не озвучивает.

LLM нет: ответы модели - заготовки, владельцы - заглушки (``stop_stand``).
"""

import asyncio

import pytest

from rob_box_dialog import knowledge as kn
from rob_box_dialog.address import VOICE, Addressed
from rob_box_dialog.command import parse
from rob_box_dialog.session import Session
from rob_box_dialog.tools_view import available_tools
from rob_box_dialog.turn import Answer, fresh_places, settle
from stop_stand import Ports, engine_for, trip  # noqa: E402 — стенд рядом

SELL = "Предложи газету тем, кто там есть, и спроси «Берёте?»."
GOAL = {"kind": "sell", "target": 3, "item": "газета"}
ORDER = "Робот, ты кот Бегемот: продай три газеты, езди по этажу, пока не продашь, и вернись в холл."
MAP = ("холл", "столовая", "библиотека", "вахта", "кафедра", "санузел")


@pytest.fixture(autouse=True)
def _quick(monkeypatch):
    monkeypatch.setattr(kn, "STOP_SPEECH_POLL_S", 0.01)
    monkeypatch.setattr(kn, "STOP_REPLY_WINDOW_S", 0.0)
    monkeypatch.setattr(kn, "STOP_REPLY_WINDOW_AFTER_WORDS_S", 0.0)
    monkeypatch.setattr(kn, "STOP_REPLY_STT_LAG_S", 0.0)


class MapPorts(Ports):
    """Стенд с реестром точек карты (порт ``waypoints``, как у хоста)."""

    def waypoints(self):
        return MAP


def route(places, back="холл"):
    raw = {"speech": "Пошёл продавать.", "actions": [trip(place, SELL) for place in places] + [trip(back)],
           kn.GOAL_FIELD: GOAL}
    return Answer(parse(raw), "stub")


def answer(raw):
    return Answer(parse(raw), "stub")


def drive(ports, text=ORDER):
    async def main():
        engine = engine_for(ports)
        await engine.run(Addressed(text, VOICE))
        await asyncio.wait_for(settle(engine), 10.0)

    asyncio.run(main())


def replica(messages):
    return messages[-1]["content"].splitlines()[-1]


def more_turns(ports):
    return [(replica(messages), tools) for messages, tools in ports.asked
            if replica(messages).startswith("[цель маршрута не выполнена")]


# --- места, где ещё не был ----------------------------------------------------------------------------------------


def test_fresh_places_keep_the_map_order_without_visited_and_the_way_back():
    assert fresh_places(MAP, ("столовая", "библиотека"), "холл") == ("вахта", "кафедра", "санузел")
    assert fresh_places(None, ("столовая",), "холл") == (), "реестр неизвестен - пусто"


def test_fresh_places_are_capped():
    many = tuple(f"аудитория {n}" for n in range(40))
    assert len(fresh_places(many, (), "")) == kn.GOAL_MORE_FRESH_MAX


def test_where_else_note_names_the_places_not_yet_visited():
    ports = MapPorts([route(["столовая", "библиотека"]), answer({"speech": "Жаль."}), answer({"speech": "Жаль."}),
                      answer({"passed": "nothing_to_say"})])
    drive(ports)
    [(note, _tools)] = more_turns(ports)
    assert "Уже был: столовая, библиотека. Ещё не был: вахта, кафедра, санузел. Поезжай" in note


def test_where_else_note_without_a_map_says_nothing_about_fresh_places():
    ports = Ports([route(["столовая"]), answer({"speech": "Жаль."}), answer({"passed": "nothing_to_say"})])
    drive(ports)
    [(note, _tools)] = more_turns(ports)
    assert "Ещё не был" not in note and "Уже был: столовая. Поезжай" in note


def test_where_else_slice_comes_from_the_request_not_from_place_names():
    """«библиотека» в пометке открыла бы музыку (``music_library``) - срез хода «куда ещё» по словам просьбы её не
    берёт, а поездка в нём есть."""
    music = set(kn.TOOL_GROUPS["music"].tools)
    by_note = available_tools(Session("personality").snapshot, text="Уже был: библиотека. Поезжай туда")
    assert music & {entry.name for entry in by_note}, "контроль: по пометке «библиотека» музыка в срез попала бы"
    ports = MapPorts([route(["библиотека"]), answer({"speech": "Жаль."}), answer({"passed": "nothing_to_say"})])
    drive(ports)
    [(_note, tools)] = more_turns(ports)
    assert "navigate_to_waypoint" in tools
    assert not set(tools) & music


# --- блокнот на остановке молчит ------------------------------------------------------------------------------------


def test_a_note_saved_at_a_stop_is_not_read_aloud():
    """Запись в блокнот без речи на остановке: код не говорит «Запомнил: …» - это записи робота, не людям."""
    save = answer({"actions": [{"tool": "memory_save",
                                "args": {"fact": "На кафедре Борис Аркадьевич отказался покупать газету."}}]})
    ports = Ports([answer({"speech": "Еду на кафедру.", "actions": [trip("кафедра", SELL)]}), save])
    drive(ports, text="Робот, съезди на кафедру и предложи газету.")
    said = [row[1] for row in ports.log if row[0] == "say"]
    assert not any("Борис Аркадьевич" in text or text.startswith("Запомнил") for text in said)
    assert [tool for tool, _args, owner in ports.memory if tool == "memory_save"], "запись при этом сделана"


def test_words_next_to_a_note_at_a_stop_are_said_as_they_are():
    """«Жаль! Запомню, что вы не любите газеты.» рядом с записью звучит словами модели, а не фразой записи."""
    words = "Жаль! Запомню, что вы не любите газеты."
    save = answer({"speech": words, "actions": [{"tool": "memory_save",
                                                 "args": {"fact": "На кафедре не любят газеты."}}]})
    ports = Ports([answer({"speech": "Еду на кафедру.", "actions": [trip("кафедра", SELL)]}), save])
    drive(ports, text="Робот, съезди на кафедру и предложи газету.")
    said = [row[1] for row in ports.log if row[0] == "say"]
    assert words in said and not any(text.startswith("Запомнил") for text in said)
