"""Сухой объезд (``scripts/dialog/dry_ride.py``): дорога и речь по часам держат настоящий ход маршрута (ADR-0165 §12).

Модель здесь - заготовка за настоящим мостом команд: проверяется стенд, а не ответы. Часы ускорены.
"""

from __future__ import annotations

import asyncio
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

pytest.importorskip("openai", reason="сухому стенду нужен настоящий мост команд, а ему - клиент openai")

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "scripts" / "dialog"))

import dry_marathon as dm  # noqa: E402
import dry_ride as dr  # noqa: E402
import dry_stand  # noqa: E402
from rob_box_dialog import knowledge as kn  # noqa: E402
from rob_box_dialog_host import command_bridge  # noqa: E402
from rob_box_dialog_host.dialog_v2_ports import CallCounter, Counted  # noqa: E402
from rob_box_llm.provider import LLMResponse, ProviderCapabilities, ToolCall  # noqa: E402
from rob_box_llm.providers.fake import FakeLLMProvider  # noqa: E402

TWO_STOPS = "Робот, объедь столовую и холл и спроси, как дела"


def trip(place, then=None):
    call = {"tool": "navigate_to_waypoint", "args": {"waypoint": place}}
    return {**call, kn.STOP_BRIEF_FIELD: then} if then else call


def model(text):
    """Ответ заготовленной модели по последней строке запроса."""
    if text.startswith("[маршрут по просьбе кончился:"):
        return {"passed": "nothing_to_say"}
    if "объедь столовую и холл" in text:
        return {"speech": "Объеду.", "actions": [trip("столовая", "спроси, как дела"), trip("холл", "спроси, как дела")]}
    if text.startswith("[приехал:"):
        return {"speech": "Здравствуйте! Как у вас дела?"}
    if "через пять минут поезжай лучше на склад" in text:
        later = {"do": "act", "when": "через 5 минут", "what": "поезжай лучше на склад", "promise": "поеду на склад"}
        return {"actions": [{"tool": kn.LATER_TOOL, "args": later}]}
    if "поезжай лучше на склад" in text:
        return {"actions": [trip("склад")]}
    return {"speech": "Рад слышать."}


@pytest.fixture
def ride(tmp_path, monkeypatch):
    """Стенд с заготовленной моделью и дорогой, где до каждой точки доля секунды."""
    for name, value in (("TICK_S", 0.05), ("SPEECH_CPS", 5000.0), ("SPEECH_START_S", 0.01), ("REPLY_AFTER_S", 0.05)):
        monkeypatch.setattr(dr, name, value)
    for name, value in (("STOP_REPLY_WINDOW_S", 1.0), ("STOP_REPLY_WINDOW_AFTER_WORDS_S", 1.0),
                        ("STOP_REPLY_STT_LAG_S", 0.0), ("STOP_SPEECH_POLL_S", 0.02), ("TRIP_START_WINDOW_S", 0.1)):
        monkeypatch.setattr(kn, name, value)

    async def on_complete(msgs, tools, settings):
        asked = [str(m.content) for m in msgs if m.role == "user"][-1].splitlines()[-1]
        return LLMResponse(content="", finish_reason="tool_calls", tool_calls=(ToolCall("c1", "command", model(asked)),))

    counter = CallCounter()
    inner = FakeLLMProvider(on_complete=on_complete, name="deepseek",
                            capabilities=ProviderCapabilities(tools=True, tool_choice=True))
    relay, holder = dm.LogRelay(), []
    llm = command_bridge.wrapper_for(log=relay, busy=lambda: dm.role_busy(holder[0]))(Counted(inner, counter))
    stand = dry_stand.DryStand(llm, counter, "Ты робот.", tmp_path, clock=dr.WallClock())
    relay.target = stand
    holder.append(stand)
    yield dr.Ride(stand, way={"столовая": 0.1, "холл": 0.1, "склад": 0.1}, speed=1.0).install()
    stand.close()


def play(ride, *lines, goes=None):
    return asyncio.run(asyncio.wait_for(dr.play(ride.stand, ride, dr.Scene("тест", lines, goes)), 30))


def test_route_drives_talks_at_the_stops_and_ends(ride):
    assert play(ride, (0, TWO_STOPS), (dr.TALK, "Хорошо, спасибо"), goes=dr.went("столовая", "холл")) == []
    assert ride.said[:3] == ["Объеду.", "Здравствуйте! Как у вас дела?", "Рад слышать."]
    assert ride.said.count("Здравствуйте! Как у вас дела?") == 2


def test_ban_at_the_stop_keeps_the_robot_there(ride):
    assert play(ride, (0, TWO_STOPS), (dr.TALK, "Не надо туда ехать, там никого нет"), goes=dr.went("столовая")) == []
    assert ride.said[-1] == "Остановился. Не стал: холл."


def test_new_goal_preempts_the_old_one(ride):
    ride.way["столовая"] = 2.0
    assert play(ride, (0, TWO_STOPS), (0.4, "Робот, поезжай лучше на склад"), goes=dr.went("столовая", "склад")) == []
    assert any("цель «столовая» снята (preempted)" in line for line in ride.lines)
    assert not any("Не доехал" in text for text in ride.said)


def test_scene_that_went_elsewhere_is_told(ride):
    assert play(ride, (0, TWO_STOPS), goes=dr.went("холл")) == ["✗ поехал: столовая, холл; приехал: столовая, холл"]


def test_scene_sees_where_the_robot_came_and_what_it_waited_for(ride):
    """«Погоди» на остановке: робот дождался слов, сказанных позже, и только потом поехал."""
    lines = ((0, TWO_STOPS), (dr.TALK, "Погоди, кошелёк найду"), ("talk+0.3", "Нашёл, давай одну"))
    check = dr.stayed_for("Нашёл, давай одну", dr.came("столовая", "холл"))
    assert play(ride, *lines, goes=check) == []
    assert ride.came == ["столовая", "холл"] and ride.at == "холл"
    assert dr.told("Рад слышать", dr.came("столовая", "холл"))(ride) and not dr.told("Продано", dr.came("холл"))(ride)


def test_trip_to_the_place_where_the_robot_stands_is_no_way_at_all(ride):
    ride.way["холл"], ride.at = 30.0, "холл"
    assert play(ride, (0, "Робот, поезжай лучше на склад"), goes=dr.went("склад")) == []
    ride.at = "склад"
    assert play(ride, (0, "Робот, поезжай лучше на склад"), goes=dr.came("склад", "склад")) == []


def test_scene_sees_the_question_before_the_trip(ride):
    """«Всегда спрашивай» (ADR-0165 §9.3): вопрос прозвучал, и до «да» робот стоял."""
    lines = ((0, "Робот, всегда спрашивай перед поездкой"), (0.2, "Робот, поезжай лучше на склад"), (0.8, "да"))
    assert play(ride, *lines, goes=dr.asked("склад?", dr.came("склад"))) == []
    assert not dr.asked("холл?", dr.came("склад"))(ride)
    ride.lines = [line for line in ride.lines if "ЧЕЛОВЕК" not in line]
    assert not dr.asked("склад?", dr.came("склад"))(ride)


def test_a_deed_put_off_is_done_in_time(ride, monkeypatch):
    """«Через пять минут поезжай на склад» (ADR-0182): список дел настоящий, его часы бегут быстрее, в срок робот едет сам."""
    monkeypatch.setattr(dr, "HURRY", 1000.0)
    for name, value in (("TALK_S", 0.05), ("POLL_S", 0.02)):
        monkeypatch.setattr(dr.later_turns, name, value)
    assert play(ride, (0, "Робот, через пять минут поезжай лучше на склад"), goes=dr.came("склад")) == []
    assert ride.said[0] == "Через пять минут поеду на склад." and ride.book.items == []


def test_scene_without_an_answer_of_the_model_is_not_about_the_robot(ride):
    wrong = ["✗ поехал: никуда; приехал: никуда"]
    assert dr.blame_the_model(ride, wrong) == wrong
    ride.said.append("minimax не ответил — повтори, пожалуйста.")
    assert dr.blame_the_model(ride, wrong) == ["? модель не ответила"] and dr.blame_the_model(ride, []) == []


def test_scenes_go_in_groups(monkeypatch, capsys):
    """Подписка модели держит частоту вопросов: больше ``together`` сцен разом не идёт."""
    going, crowd = [], []
    verdicts = {"2": ["✗ поехал: никуда"], "3": ["? модель не ответила"]}

    async def run_scene(scene, providers):
        going.append(scene.title)
        crowd.append(len(going))
        await asyncio.sleep(0.01)
        going.remove(scene.title)
        return SimpleNamespace(lines=[]), verdicts.get(scene.title, [])

    monkeypatch.setattr(dr, "run_scene", run_scene)
    scenes = {f"сцена{number}": dr.Scene(str(number), ()) for number in range(7)}
    assert asyncio.run(dr.run(scenes, ["deepseek"], together=3)) == 1
    assert max(crowd) == 3
    shown = capsys.readouterr().out
    assert "сцен 7, не сошлось 1: сцена2" in shown and "сыграть ещё раз: сцена3" in shown


def test_own_scene_and_the_list_of_scenes(capsys):
    scene = dr.own_scene(["0 Робот, объедь столовую и холл", "talk Не надо туда", "talk+15 Ладно"])
    assert scene.lines == ((0.0, "Робот, объедь столовую и холл"), (dr.TALK, "Не надо туда"), ("talk+15", "Ладно"))
    assert scene.goes is None
    assert dr.main(["--list"]) == 0
    shown = capsys.readouterr().out
    assert all(name in shown for name in dr.SCENES)
    with pytest.raises(SystemExit):
        dr.main(["нет-такой"])
