"""Цель не выполнена, а места плана кончились - «куда ещё» (rob_box_project#6270, шаг 2б).

Слово владельца (ТГ 18.12.2026 22:39Z): «интересно, чтоб было не определённое количество точек, а какая-то цель,
например продай пять товаров». Первая версия цели (0.7.163) считала проданное и не ехала на остановки, когда цель
выполнена, но кончалась вместе с планом: места кончились - робот ехал обратно, даже если продал одну из пяти.

Теперь перед дорогой обратно (у плана без неё - после последней остановки) код даёт модели ход «куда ещё»: реплика -
пометка с целью, счётом и местами, где робот уже был. Его вереница продолжает ту же цель со счётом, прежняя кончается
молча; промолчал - едет обратно, итог как был. Ходов «куда ещё» на цель - не больше ``GOAL_ROUNDS_MAX``.

LLM нет: ответы модели - заготовки, владельцы - заглушки (``stop_stand``).
"""

import asyncio

import pytest

from rob_box_dialog import knowledge as kn
from rob_box_dialog import phrases
from rob_box_dialog.address import VOICE, Addressed
from rob_box_dialog.command import parse
from rob_box_dialog.session import Session
from rob_box_dialog.turn import Answer, TurnEngine, _Turn, command_form, settle
from stop_stand import SPEAK, TRIP, Ports, trip  # noqa: E402 — стенд рядом

SELL = "Предложи газету тем, кто там есть, коротко и весело, спроси «Берёте?»."
GOAL = {"kind": "sell", "target": 3, "item": "газета"}
ORDER = "Робот, ты кот Бегемот: продай три газеты, езди по этажу, пока не продашь, и вернись в холл."


class Events:
    """Писатель событий хода: копит (вид, текст, данные)."""

    def __init__(self):
        self.rows = []

    def write(self, kind, *, turn_id, epoch, agent, text="", data=None):
        self.rows.append((kind, text, dict(data or {})))

    def chain(self):
        return [(text, data) for kind, text, data in self.rows if kind == "chain"]


@pytest.fixture(autouse=True)
def _quick(monkeypatch):
    """Никто не отвечает: окно ответа на остановке - один шаг опроса."""
    monkeypatch.setattr(kn, "STOP_SPEECH_POLL_S", 0.01)
    monkeypatch.setattr(kn, "STOP_REPLY_WINDOW_S", 0.0)
    monkeypatch.setattr(kn, "STOP_REPLY_WINDOW_AFTER_WORDS_S", 0.0)
    monkeypatch.setattr(kn, "STOP_REPLY_STT_LAG_S", 0.0)


def route(places, goal=GOAL, back="холл", speech="Пошёл продавать газеты."):
    """Маршрут с целью: остановки с поручением продать и дорога обратно (``back=None`` - без неё)."""
    actions = [trip(place, SELL) for place in places] + ([trip(back)] if back else [])
    raw = {"speech": speech, "actions": actions}
    if goal is not None:
        raw[kn.GOAL_FIELD] = goal
    return Answer(parse(raw), "stub")


def sold(text, done=None):
    """Ответ модели в ходе на остановке: слова и сколько продано."""
    raw = {"speech": text}
    if done is not None:
        raw[kn.GOAL_DONE_FIELD] = done
    return Answer(parse(raw), "stub")


def passed():
    return Answer(parse({"passed": "nothing_to_say"}), "stub")


def more_note(done, places, back=" (холл)", target=3, fresh=""):
    return kn.GOAL_MORE_NOTE.format(verb=kn.GOAL_VERBS["sell"], target=target, item=" (газета)", done=done,
                                    places=places, back=back, fresh=fresh)


def result(done, target=3):
    return phrases.text(kn.GOAL_RESULT_PHRASES["sell"], done=done, target=target)


def drive(ports, text=ORDER, source=VOICE):
    events = Events()

    async def main():
        ids = iter(f"t{n}" for n in range(1, 100))
        engine = TurnEngine(Session("personality"), ports, system_prompt="Ты робот.", new_id=lambda: next(ids),
                            events=events)
        ports.engine = engine
        await engine.run(Addressed(text, source))
        await asyncio.wait_for(settle(engine), 10.0)
        return engine

    return asyncio.run(main()), events


def went(ports):
    return [row[1] for row in ports.log if row[0] == "go"]


def said(ports):
    return [row[1] for row in ports.log if row[0] == "say"]


def replica(messages):
    """Реплика хода в запросе модели - последняя строка последнего сообщения (выше - раздел ``system_context``)."""
    return messages[-1]["content"].splitlines()[-1]


def asked_more(ports):
    """Реплики ходов «куда ещё», что видела модель."""
    return [replica(messages) for messages, _tools in ports.asked
            if replica(messages).startswith("[цель маршрута не выполнена")]


# --- форма и пометка -----------------------------------------------------------------------------------------------


def test_where_else_turn_may_stay_silent_and_may_not_set_a_new_count_of_its_own():
    form = command_form(_Turn("t1", 0, more_note(1, "столовая"), kn.GOAL_SOURCE, deadline=None),
                        Session("personality").snapshot)
    assert form.passed is True, "больше ехать некуда - честно промолчать"
    assert form.goal_done is False, "вереницы с целью в этом снимке нет - сделанного в ходе «куда ещё» нет"


def test_the_note_tells_the_goal_the_count_the_places_and_the_way_back():
    note = more_note(1, "столовая, аудитория 101")
    assert note.startswith("[цель маршрута не выполнена: продать 3 (газета), сделано 1.")
    assert "Уже был: столовая, аудитория 101." in note and "последняя - обратно (холл)." in note
    assert "поле goal не нужно" in note and note.endswith("passed]")


# --- вереница -------------------------------------------------------------------------------------------------------


def test_goal_not_met_asks_where_else_before_going_back_and_the_new_route_goes_on_with_the_count():
    """Цель 3: в столовой взяли одну, в 101-й - ни одной. Места плана кончились - в холл робот не едет, а получает ход
    «куда ещё»; новая вереница едет в деканат, там берут две - цель выполнена: библиотека мимо, обратно в холл, итог
    «Продано 3 из 3.»."""
    ports = Ports([route(["столовая", "аудитория 101"]), sold("Держите, свежая!", 1), sold("Жаль, в другой раз."),
                   route(["деканат", "библиотека"], goal=None, speech="Поищу покупателей дальше!"),
                   sold("Две - пожалуйста!", 2)])
    engine, events = drive(ports)
    assert went(ports) == ["столовая", "аудитория 101", "деканат", "холл"]
    assert asked_more(ports) == [more_note(1, "столовая, аудитория 101")]
    assert "Поищу покупателей дальше!" in said(ports), "план новой вереницы звучит"
    assert said(ports)[-1].endswith(result(3)) and sum(result(3) in text for text in said(ports)) == 1
    assert not any(result(1) in text for text in said(ports)), "прежняя вереница итога не говорит"
    chain = events.chain()
    handed = [data for _text, data in chain if data.get("handed")]
    assert len(handed) == 1 and handed[0]["phase"] == "end" and handed[0]["goal"]["done"] == 1
    back = [data for _text, data in chain if data.get("status") == kn.GOAL_MORE_STEP]
    assert [(d["n"], d["place"]) for d in back] == [(3, "холл")], "дорога обратно прежней - в ленте «ушла дальше»"
    plans = [data for _text, data in chain if data["phase"] == "plan"]
    assert plans[1]["goal"] == {"kind": "sell", "target": 3, "item": "газета", "done": 1}, "та же цель и её счёт"
    assert plans[0]["goal"]["done"] == 0, "у новой цели счёт с нуля"
    assert not engine.chains


def test_the_new_route_skips_places_already_done_from_the_count_it_carries():
    """Новая вереница считает от прежнего счёта: одна продана раньше, две - в деканате, на третьей остановке цель уже
    выполнена."""
    ports = Ports([route(["столовая"]), sold("Держите!", 1),
                   route(["деканат", "библиотека", "кафедра"], goal=None), sold("Две!", 2)])
    drive(ports)
    assert went(ports) == ["столовая", "деканат", "холл"]


def test_the_end_keeps_the_stops_passed_by_in_their_places():
    """Лента мостика (vector4 19.12.2026 09:41Z): остановки, что вереница проехала мимо (цель выполнена), - в
    ``statuses`` события ``end`` на своих местах, а не выпадают (номера итогов не съезжают на следующий шаг)."""
    ports = Ports([route(["столовая"]), sold("Держите!", 1),
                   route(["деканат", "библиотека", "кафедра"], goal=None), sold("Две!", 2)])
    engine, events = drive(ports)
    ends = [data for _text, data in events.chain() if data["phase"] == "end" and not data.get("handed")]
    assert ends[-1]["statuses"] == ["done", kn.GOAL_MET_STEP, kn.GOAL_MET_STEP, "done"]
    assert ends[-1]["goal"]["done"] == 3
    assert not engine.chains


def test_where_else_passed_goes_back_and_says_the_result_as_before():
    ports = Ports([route(["столовая", "аудитория 101"]), sold("Держите!", 1), sold("Жаль."), passed()])
    engine, events = drive(ports)
    assert went(ports) == ["столовая", "аудитория 101", "холл"]
    assert len(asked_more(ports)) == 1
    assert said(ports)[-1].endswith(result(1))
    assert not any(data.get("handed") for _text, data in events.chain())
    assert not engine.chains


def test_where_else_rounds_are_limited():
    """Никто не покупает: «куда ещё» - не больше ``GOAL_ROUNDS_MAX`` раз, потом робот едет обратно и говорит итог."""
    places = ("деканат", "библиотека", "кафедра", "буфет")[:kn.GOAL_ROUNDS_MAX]
    answers = [route(["столовая"]), sold("Жаль.")]
    for place in places:
        answers += [route([place], goal=None, speech=f"Еду: {place}."), sold("Жаль.")]
    ports = Ports(answers)
    engine, _events = drive(ports)
    assert len(asked_more(ports)) == kn.GOAL_ROUNDS_MAX
    assert went(ports) == ["столовая", *places, "холл"]
    assert said(ports)[-1].endswith(result(0))
    assert not ports.answers and not engine.chains


def test_where_else_sees_every_place_it_has_been():
    ports = Ports([route(["столовая"]), sold("Жаль."), route(["деканат"], goal=None), sold("Жаль."), passed()])
    drive(ports)
    assert asked_more(ports) == [more_note(0, "столовая"), more_note(0, "столовая, деканат")]


def test_plan_without_the_way_back_asks_after_the_last_stop():
    ports = Ports([route(["столовая", "аудитория 101"], back=None), sold("Жаль."), sold("Жаль."), passed()])
    drive(ports)
    assert asked_more(ports) == [more_note(0, "столовая, аудитория 101", back="")]
    assert went(ports) == ["столовая", "аудитория 101"]
    assert said(ports)[-1].endswith(result(0))


def test_where_else_turn_slice_has_the_trip_and_it_goes_without_asking():
    """Срез хода «куда ещё» - по словам просьбы: поездка в нём есть и едет без «Поехать: …?» - её и просили."""
    ports = Ports([route(["столовая"]), sold("Жаль."), route(["деканат"], goal=None), sold("Беру!", 3)])
    drive(ports)
    more_tools = [tools for messages, tools in ports.asked if replica(messages).startswith("[цель маршрута не")]
    assert TRIP in more_tools[0]
    assert not any("Поехать" in text for text in said(ports))
    assert went(ports) == ["столовая", "деканат", "холл"]


def test_where_else_turn_that_drives_without_a_route_ends_the_old_one_without_going_back():
    """Ход «куда ещё» поехал одной поездкой без дела на месте (не вереница): прежняя вереница обратно не едет -
    робот уже едет, куда решила модель; итог - как обычно."""
    single = Answer(parse({"speech": "Поеду-ка в холл.", "actions": [trip("холл")]}), "stub")
    ports = Ports([route(["столовая"]), sold("Держите!", 1), single])
    engine, _events = drive(ports)
    assert went(ports) == ["столовая", "холл"], "в холл - один раз"
    assert said(ports)[-1].endswith(result(1))
    assert not engine.chains


def test_goal_met_asks_nothing():
    ports = Ports([route(["столовая", "аудитория 101"]), sold("Берём все три!", 3)])
    drive(ports)
    assert not asked_more(ports)
    assert went(ports) == ["столовая", "холл"]


def test_failed_trip_asks_nothing():
    ports = Ports([route(["столовая", "аудитория 101"]), sold("Держите!", 1)],
                  outcome={"аудитория 101": ("rejected", "unknown_waypoint")})
    drive(ports)
    assert not asked_more(ports)
    assert went(ports) == ["столовая", "аудитория 101"], "провал поездки гасит остаток - как было"


def test_route_without_a_goal_asks_nothing():
    ports = Ports([route(["столовая"], goal=None), sold("Жаль.")])
    drive(ports)
    assert not asked_more(ports)
    assert went(ports) == ["столовая", "холл"]


def test_operator_task_keeps_its_own_continuation():
    """Задание оператора с целью: «куда ещё» не спрашивается - у задания своё продолжение (``TASK_NOTE``)."""
    ports = Ports([route(["столовая"]), sold("Жаль."), passed()])
    drive(ports, text="Продай три газеты по этажу и вернись в холл.", source="operator")
    assert not asked_more(ports)
    task_turns = [replica(messages) for messages, _tools in ports.asked
                  if replica(messages).startswith("[задание оператора идёт")]
    assert len(task_turns) == 1, "после вереницы - продолжение задания, как было"
