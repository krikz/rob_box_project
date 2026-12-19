"""Ход по приезде зовёт людей в кадре по имени лица; роль маршрута держится на остановках (rob_box_project#6270).

Стенд HIL 19.12.2026 (выкатка №88, ядро 0.7.164), коммивояжёр «кот Бегемот»:

- круг 3, столовая 02:51Z: ход по приезде видит лицо «Захар» с записью «В столовой 19 декабря Захар купил газету»,
  модель отвечает «Доброе утро, Захар! Свежая газета, три рубля. Берёте?» - страж чужих имён вырезает «Захар»: собеседник
  хода по правам - тот, кто дал поручение (голос не подтверждён), и имя лица из кадра для него «чужое» (#4388). А правило
  ``stop`` велит звать человека по имени именно из камеры;
- «продай три газеты» 02:32-02:48Z: на остановках ровное «Доброе утро! Вот свежая газета, три рубля. Берёте?» - роли
  Бегемота, заданной в просьбе, в поручениях по приезде нет; в холле «Три газеты проданы - все три!» и следом итог кода
  «Продано 3 из 3.».

LLM нет: ответы модели - заготовки, владельцы - заглушки (``stop_stand``).
"""

import asyncio
from dataclasses import replace

import pytest

from rob_box_dialog import knowledge as kn
from rob_box_dialog.address import VOICE, Addressed
from rob_box_dialog.command import Command, parse
from rob_box_dialog.session import Session, SpeakerRef
from rob_box_dialog.turn import Answer, _Turn, foreign_keys, settle, stop_foreign_keys
from rob_box_dialog.turn_log import ASSISTANT, USER, WindowEntry
from rob_box_dialog.words import name_key
from stop_stand import LOOK, Ports, engine_for, look, trip  # noqa: E402 — стенд рядом

SELL = "Предложи газету тем, кто там есть, и спроси «Берёте?»."
SEEN_ZAKHAR = {"people": [], "faces": [{"id": "1fed9a5e", "name": "Захар", "age_s": 0.5,
                                        "notes": ["В столовой 19 декабря Захар купил газету за три рубля."]}]}
UNCONFIRMED = SpeakerRef(person_ref=None, name=None, name_state="unknown")


@pytest.fixture(autouse=True)
def _quick(monkeypatch):
    monkeypatch.setattr(kn, "STOP_REPLY_WINDOW_S", 0.0)
    monkeypatch.setattr(kn, "STOP_REPLY_WINDOW_AFTER_WORDS_S", 0.0)
    monkeypatch.setattr(kn, "STOP_REPLY_STT_LAG_S", 0.0)


def _window(*authors):
    return tuple(WindowEntry(USER, "съезди в столовую", speaker=who) for who in authors) + (
        WindowEntry(ASSISTANT, "Еду в столовую."),)


def _seen(*names):
    return ({"tool": LOOK, "data": {"faces": [{"name": name} for name in names]}},)


# --- страж чужих имён ---------------------------------------------------------------------------------------------


def test_the_arrival_turn_may_call_a_face_in_view_by_its_name():
    banned = stop_foreign_keys(_window("Пётр Сергеевич"), ["Захар"])
    assert name_key("Захар") not in banned


def test_the_arrival_turn_may_not_call_someone_from_the_talk_who_is_not_in_view():
    banned = stop_foreign_keys(_window("Пётр Сергеевич"), ["Захар"])
    assert name_key("Пётр") in banned and name_key("Сергеевич") in banned
    assert not stop_foreign_keys(_window("Пётр Сергеевич"), ["Пётр Сергеевич"]), "он в кадре - зови"


def test_foreign_keys_of_the_arrival_turn_ignore_the_unconfirmed_order_giver():
    """Собеседник хода по приезде - тот, кто дал поручение, голос не подтверждён: раньше любое имя лица из кадра было
    для него «чужим». Теперь в ходе по приезде лица в кадре - те, к кому приехал."""
    snap = replace(Session("personality").snapshot, speaker=UNCONFIRMED)
    arrival = _Turn("t2", 0, "[приехал: столовая. …]", kn.STOP_SOURCE, deadline=None, seen=_seen("Захар"))
    assert name_key("Захар") not in foreign_keys(_window("Пётр Сергеевич"), arrival, Command(), snap)
    talk = _Turn("t3", 0, "привет", VOICE, deadline=None, seen=_seen("Захар"))
    assert name_key("Захар") in foreign_keys(_window(), talk, Command(), snap), "вне остановки - как было (#4388)"


def test_the_arrival_turn_says_the_name_of_the_face_without_a_retry():
    """Через движок: в ходе по приезде камера видит «Захар» - «Доброе утро, Захар!» звучит как есть, повтора нет."""
    route = Answer(parse({"speech": "Еду в столовую.", "actions": [trip("столовая", SELL)]}), "stub")
    greet = Answer(parse({"speech": "Доброе утро, Захар! Свежая газета. Берёте?"}), "stub")
    ports = Ports([route, look(), greet], seen=SEEN_ZAKHAR)

    async def main():
        engine = engine_for(ports)
        await engine.run(Addressed("Робот, съезди в столовую и предложи газету.", VOICE))
        await settle(engine)

    asyncio.run(main())
    said = [row[1] for row in ports.log if row[0] == "say"]
    assert "Доброе утро, Захар! Свежая газета. Берёте?" in said
    assert not ports.answers, "лишнего вызова модели (повтора по нарушению) нет"


# --- правило и пометка -------------------------------------------------------------------------------------------


def _stop_rule():
    [rule] = [rule for rule in kn.PROMPT_RULES if rule.key == "stop"]
    return rule.text


def test_the_role_of_the_route_holds_at_every_stop():
    text = _stop_rule()
    assert "in the role the request gave you for the route" in text
    assert "the role holds at every stop, so carry it into each `then` note" in text
    assert "Call a person by a name only when the camera data gives that name" in text


def test_the_goal_note_says_the_code_tells_the_result():
    note = kn.GOAL_NOTE.format(verb="продать", target=3, item=" (газета)", done=3)
    assert note.endswith("итог цели в конце маршрута скажет код - не повторяй его]")


def test_the_goal_route_ends_with_a_plain_trip_back():
    """Стенд 02:32Z: у дороги обратно было поручение «вернулся в холл, коротко отметь это» - такая поездка для кода не
    дорога обратно, и «куда ещё» (0.7.165) спросил бы уже из холла. Последняя поездка - обратно и без поручения."""
    fragment = kn.prompt_fragment()
    assert "последняя поездка — обратно и без поручения" in fragment
    assert "места кончились, а цель нет, — спросит тебя, куда ещё" in fragment
