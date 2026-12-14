"""Робот в пути: стоп поездки виден модели при любых словах, а снимок хода говорит, куда он едет (rob_box_project#5524).

С ядром 0.7.60 поездка длится до четверти часа (#5632). Срез тулов собирался только по словам реплики: из 29 способов
остановить робота посреди пути кодом стоп давали пять («стой», «стоп»…), ещё пять открывали модели ``stop_navigation``
(«отмени поездку», «не едь»…), а 19 не давали ничего - «подожди», «тормози», «отбой», «не надо». Модель при этом не знала,
что робот едет, а честное «Еду к точке 212» на вопрос «куда ты едешь?» валидатор считал словами без действия.

Исполнитель и движок - настоящие, тулы и модель - заглушки (порты из теста #5632).
"""

import asyncio

import pytest

from rob_box_dialog import knowledge as kn
from rob_box_dialog.address import VOICE, Addressed
from rob_box_dialog.command import Busy, Command, Invalid, ToolCall, unkept_done_claims, validate
from rob_box_dialog.context import build_context
from rob_box_dialog.execute import ActionRequest
from rob_box_dialog.owners import TOOL_OWNERS
from rob_box_dialog.session import SceneFrame, Session, SessionSnapshot
from rob_box_dialog.tools_view import available_tools
from rob_box_dialog.turn import Answer, TurnEngine, trip_view, trips_in_flight
from test_issue_5632_long_trips import CANCELED, POINT, SNAP, TRIP, WINDOW_S, Ports, Trips, _answer, _settled, _texts

OWNERS = tuple(TOOL_OWNERS)
STOP = ToolCall(kn.STOP_TOOL, {})
#: Способы остановить робота посреди пути, которые до правки не давали ни стопа кодом, ни тула в срезе.
UNHEARD = ("подожди", "тормози", "постой", "отбой", "не надо", "не надо никуда ехать", "передумал", "останься",
           "жди здесь", "давай обратно", "хорош")


@pytest.fixture(autouse=True)
def short_window(monkeypatch):
    monkeypatch.setattr(kn, "TRIP_START_WINDOW_S", WINDOW_S)


def _snap(**kw):
    return SessionSnapshot(agent="personality", session_id="t", epoch=0, started_at=0.0, owners=OWNERS, **kw)


def _names(tools):
    return [tool.name for tool in tools]


# --- исполнитель: кто в пути --------------------------------------------------------------------------------------


def test_executor_names_the_trip_from_its_start_until_the_tool_answers():
    async def scenario():
        trips = Trips()
        at_rest = trips.executor.trips()
        running = asyncio.ensure_future(trips.executor.run([TRIP], SNAP, "t1"))
        await trips.reached.wait()
        in_window = trips.executor.trips()  # окно старта ещё идёт: обещания нет, а робот уже едет
        await running
        promised = trips.executor.trips()
        trips.release()
        await _settled(trips)
        return at_rest, in_window, promised, trips.executor.trips()

    at_rest, in_window, promised, arrived = asyncio.run(scenario())
    assert at_rest == () and arrived == ()
    assert [(r.tool, dict(r.args)) for r in in_window] == [("navigate_to_waypoint", {"waypoint": POINT})]
    assert promised == in_window


def test_tool_that_is_not_a_trip_is_not_a_trip_while_it_runs():
    async def scenario():
        trips = Trips(held=("move_direction",))
        running = asyncio.ensure_future(trips.executor.run([ToolCall("move_direction", {"direction": "forward"})],
                                                           SNAP, "t1"))
        await trips.reached.wait()
        seen = trips.executor.trips()
        trips.release()
        await running
        return seen

    assert asyncio.run(scenario()) == (), "шаг на метр итог говорит в ходе: в пути - только поездка к цели"


def test_trip_stays_a_trip_after_the_epoch_changed_until_the_tool_answers():
    """«Хватит говорить» меняет эпоху, а робот едет: признак держится на туле, а не на эпохе речи."""

    async def scenario():
        trips = Trips()
        await trips.executor.run([TRIP], SNAP, "t1")
        trips.epoch = lambda: 1
        after_stop_of_speech = trips.executor.trips()
        trips.release()
        await asyncio.sleep(WINDOW_S * 2)
        return after_stop_of_speech, trips.executor.trips(), trips.late

    during, after, late = asyncio.run(scenario())
    assert len(during) == 1 and after == ()
    assert late == [], "итог прошлой эпохи до фразы не дошёл - как и раньше"


# --- исполнитель: итог поездки, которую остановил свой стоп ------------------------------------------------------


STOPPED = ("done", {kn.NAV_OUTCOME_FIELD: kn.STOP_CONFIRMED})


async def _trip_then_stop(trip_outcome, stop_outcome=STOPPED, stop=True):
    """Поездка под обещанием, затем (если ``stop``) стоп тулом; поездка кончается ``trip_outcome``."""
    trips = Trips({"navigate_to_waypoint": trip_outcome, kn.STOP_TOOL: stop_outcome})
    await trips.executor.run([TRIP], SNAP, "t1")
    stopped = await trips.executor.run([STOP], SNAP, "t2") if stop else []
    trips.release()
    await asyncio.sleep(WINDOW_S * 2)
    return trips, stopped


def test_trip_cancelled_by_the_agents_own_stop_says_nothing_late():
    trips, [stopped] = asyncio.run(_trip_then_stop(("rejected", CANCELED)))
    assert stopped.status == "done"
    assert trips.late == [], "«Не доехал …: движение отменили» после «Останавливаюсь.» - упрёк за просьбу человека"
    assert trips.executor.trips() == ()


def test_trip_cancelled_by_someone_else_is_still_said_late():
    """Цель сняли с мостика или пультом: стопа этого агента не было - робот говорит, почему встал."""
    trips, _ = asyncio.run(_trip_then_stop(("rejected", CANCELED), stop=False))
    assert [(r.status, r.data[kn.NAV_OUTCOME_FIELD]) for r in trips.late] == [("rejected", kn.NAV_CANCELED)]


def test_trip_that_arrived_before_the_stop_took_effect_says_it_arrived():
    arrived = ("done", {"outcome": "succeeded", "arrival": kn.NAV_ARRIVED, "target": POINT})
    trips, _ = asyncio.run(_trip_then_stop(arrived))
    assert [r.status for r in trips.late] == ["done"]


@pytest.mark.parametrize("stop_outcome", [
    ("rejected", {"reason": "error"}),
    ("done", {kn.NAV_OUTCOME_FIELD: kn.STOP_IDLE}),
], ids=["stop_failed", "nothing_to_stop"])
def test_stop_that_did_not_confirm_the_cancel_leaves_the_trip_outcome_spoken(stop_outcome):
    trips, _ = asyncio.run(_trip_then_stop(("rejected", CANCELED), stop_outcome))
    assert [r.data[kn.NAV_OUTCOME_FIELD] for r in trips.late] == [kn.NAV_CANCELED]


def test_second_stop_that_found_nothing_keeps_the_mark_of_the_stop_that_cancelled():
    """«Стой.» - «Да стой же!»: первый стоп отмену подтвердил, второй застал робота уже стоящим. Итог поездки, которую
    отменил первый, по-прежнему молчит: второй стоп снимает только свои пометки, а своих у него нет."""

    async def scenario():
        trips = Trips({"navigate_to_waypoint": ("rejected", CANCELED), kn.STOP_TOOL: STOPPED})
        await trips.executor.run([TRIP], SNAP, "t1")
        await trips.executor.run([STOP], SNAP, "t2")
        trips.outcomes[kn.STOP_TOOL] = ("done", {kn.NAV_OUTCOME_FIELD: kn.STOP_IDLE})
        await trips.executor.run([STOP], SNAP, "t3")
        trips.release()
        await asyncio.sleep(WINDOW_S * 2)
        return trips

    assert asyncio.run(scenario()).late == []


def test_stop_that_failed_takes_back_only_its_own_marks():
    """«Стой.» (робот встал) - «Поезжай в столовую.» - «Стой.» (стоп не сработал): первую поездку остановил первый
    стоп, и о ней робот молчит; вторую этот агент не останавливал - её отмену он называет."""

    async def scenario():
        trips = Trips({"navigate_to_waypoint": ("rejected", CANCELED), kn.STOP_TOOL: STOPPED})
        await trips.executor.run([TRIP], SNAP, "t1")
        await trips.executor.run([STOP], SNAP, "t2")
        await trips.executor.run([TRIP], SNAP, "t3")
        trips.outcomes[kn.STOP_TOOL] = ("rejected", {"reason": "error"})
        await trips.executor.run([STOP], SNAP, "t4")
        trips.release()
        await _settled(trips)
        await asyncio.sleep(WINDOW_S * 2)
        return trips

    assert [r.turn_id for r in asyncio.run(scenario()).late] == ["t3/0"]


def test_stop_whose_request_was_never_sent_leaves_the_trip_outcome_spoken():
    """Стоп до владельца не дошёл (отправка упала): отмены от этого агента не было - отмену поездки робот называет."""

    async def scenario():
        trips = Trips({"navigate_to_waypoint": ("rejected", CANCELED)})
        deliver = trips.send

        async def send(request):
            if request.tool == kn.STOP_TOOL:
                raise RuntimeError("транспорт упал")
            await deliver(request)

        trips.executor._send = send
        await trips.executor.run([TRIP], SNAP, "t1")
        [stopped] = await trips.executor.run([STOP], SNAP, "t2")
        trips.release()
        await _settled(trips)
        return trips, stopped

    trips, stopped = asyncio.run(scenario())
    assert (stopped.status, stopped.reason) == ("rejected", "error")
    assert [r.data[kn.NAV_OUTCOME_FIELD] for r in trips.late] == [kn.NAV_CANCELED]


def test_stop_cut_short_before_its_answer_leaves_the_trip_outcome_spoken():
    """Ход со стопом оборвали до ответа владельца (человек перебил): подтверждения нет - пометки этого стопа сняты."""

    async def scenario():
        trips = Trips({"navigate_to_waypoint": ("rejected", CANCELED), kn.STOP_TOOL: STOPPED},
                      held=("navigate_to_waypoint", "navigate_to_coordinates", kn.STOP_TOOL))
        await trips.executor.run([TRIP], SNAP, "t1")
        stopping = asyncio.ensure_future(trips.executor.run([STOP], SNAP, "t2"))
        await asyncio.sleep(WINDOW_S)
        stopping.cancel()
        await asyncio.gather(stopping, return_exceptions=True)
        trips.release()
        await _settled(trips)
        return trips

    late = asyncio.run(scenario()).late
    assert [r.data[kn.NAV_OUTCOME_FIELD] for r in late if r.tool == "navigate_to_waypoint"] == [kn.NAV_CANCELED]


def test_stop_marks_only_the_trips_it_found_on_the_way():
    """Стоп, потом новая поездка: её отмену кем-то другим робот называет - стоп был не про неё."""

    async def scenario():
        trips = Trips({"navigate_to_waypoint": ("rejected", CANCELED), kn.STOP_TOOL: STOPPED})
        await trips.executor.run([STOP], SNAP, "t1")
        await trips.executor.run([TRIP], SNAP, "t2")
        trips.release()
        await _settled(trips)
        return trips

    assert [r.turn_id for r in asyncio.run(scenario()).late] == ["t2/0"]


# --- срез: стоп поездки виден при любых словах --------------------------------------------------------------------


@pytest.mark.parametrize("phrase", UNHEARD)
def test_stop_tool_is_offered_on_the_way_whatever_the_words(phrase):
    text = f"Робот, {phrase}"
    assert kn.STOP_TOOL not in _names(available_tools(_snap(), text=text)), "по словам срез его не даёт"
    assert kn.STOP_TOOL in _names(available_tools(_snap(), text=text, moving=True))


def test_stop_tool_on_the_way_is_not_pushed_out_by_groups_and_the_slice_still_fits():
    worst = " ".join(stem for group in kn.TOOL_GROUPS.values() for stem in group.stems)
    tools = _names(available_tools(_snap(), text=worst, moving=True))
    assert kn.STOP_TOOL in tools and len(tools) <= kn.TOOLS_VISIBLE_MAX and len(set(tools)) == len(tools)
    assert set(kn.TOOLS_ALWAYS) <= set(tools)


def test_on_the_way_gives_the_stop_and_nothing_else():
    at_rest = _names(available_tools(_snap(), text="Робот, подожди"))
    on_the_way = _names(available_tools(_snap(), text="Робот, подожди", moving=True))
    assert set(on_the_way) - set(at_rest) == {kn.STOP_TOOL}
    assert not set(on_the_way) & set(kn.MOTION_TOOLS), "ехать дальше без глагола движения срез не даёт"


def test_on_the_way_does_not_open_the_stop_to_a_product_without_navigation_or_in_silence():
    owners = tuple(owner for owner in OWNERS if owner != "navigation")
    no_base = SessionSnapshot(agent="personality", session_id="t", epoch=0, started_at=0.0, owners=owners)
    assert kn.STOP_TOOL not in _names(available_tools(no_base, text="Робот, подожди", moving=True))
    silenced = _snap(scenes=(SceneFrame("Silence", "user"),))
    assert available_tools(silenced, text="Робот, подожди", moving=True) == ()


# --- снимок хода: куда еду ----------------------------------------------------------------------------------------


def _request(tool, args):
    return ActionRequest("t1/0", 0, "personality", tool, args, "action.motion", 3.0, True)


def test_trip_section_names_the_goal_in_the_words_of_the_call():
    assert trip_view(()) is None
    assert trip_view((_request("navigate_to_waypoint", {"waypoint": " аудитория 212 "}),)) == {
        "driving": True, "to": "аудитория 212"}
    assert trip_view((_request("navigate_to_coordinates", {"x": 1.5, "y": -2, "theta": 0.0}),)) == {
        "driving": True, "to": {"x": 1.5, "y": -2}}
    assert trip_view((_request("navigate_to_waypoint", {"waypoint": ""}),)) == {"driving": True}
    assert trip_view((_request("navigate_to_coordinates", {"x": True, "y": 1}),)) == {"driving": True}


def test_trip_section_names_the_last_goal_sent():
    first = _request("navigate_to_waypoint", {"waypoint": "холл"})
    second = _request("navigate_to_waypoint", {"waypoint": "столовая"})
    assert trip_view((first, second)) == {"driving": True, "to": "столовая"}


def test_trip_is_a_snapshot_section_between_position_and_providers():
    order = kn.CONTEXT_SECTIONS
    assert order.index("position") < order.index("trip") < order.index("providers")
    text = build_context({"trip": {"driving": True, "to": POINT}, "providers": ["llm: ok"]})
    assert f'<trip>{{"driving":true,"to":"{POINT}"}}</trip>' in text
    assert "<trip>" not in build_context({"trip": None, "providers": ["llm: ok"]})


def test_host_without_the_port_has_no_trips():
    assert trips_in_flight(object()) == ()

    class Host:
        def trips_in_flight(self):
            return [_request("navigate_to_waypoint", {"waypoint": POINT})]

    assert [r.tool for r in trips_in_flight(Host())] == ["navigate_to_waypoint"]


# --- правило промпта -----------------------------------------------------------------------------------------------


def test_prompt_tells_the_voice_agent_what_the_trip_section_means():
    [rule] = [rule for rule in kn.PROMPT_RULES if rule.key == "trip"]
    assert rule.agents == (kn.AGENTS[0],), "у чата и пульта оператора порта «в пути» нет - правила им не нужно"
    assert "`trip`" in rule.text and f"`{kn.STOP_TOOL}`" in rule.text
    assert kn.prompt_rules(kn.AGENTS[0]).count(rule.text) == 1
    assert rule.text not in kn.prompt_rules(kn.TEXT_CHANNEL_AGENT)


# --- валидатор: «еду» в пути - правда -----------------------------------------------------------------------------


@pytest.mark.parametrize("speech", ["Еду к точке аудитория 212.", "Сейчас направляюсь в аудиторию 212."])
def test_saying_i_am_driving_is_true_on_the_way_and_words_without_action_at_rest(speech):
    cmd = Command(speech=speech)
    assert unkept_done_claims(cmd) == ("motion",)
    assert unkept_done_claims(cmd, driving=True) == ()
    tools = [tool for tool in kn.TOOLS_ALWAYS]
    assert isinstance(validate(cmd, tools, busy=Busy()), Invalid)
    assert validate(cmd, tools, busy=Busy(driving=True)) == cmd


@pytest.mark.parametrize("speech", ["Приехал на точку аудитория 212.", "Я доехал."])
def test_saying_i_have_arrived_stays_untrue_on_the_way(speech):
    cmd = Command(speech=speech)
    assert unkept_done_claims(cmd, driving=True) == ("motion",)
    assert isinstance(validate(cmd, list(kn.TOOLS_ALWAYS), busy=Busy(driving=True)), Invalid)


def test_driving_does_not_excuse_other_claims():
    cmd = Command(speech="Еду к точке. Точку диван сохранил.")
    assert unkept_done_claims(cmd, driving=True) == ("waypoint_save",)


# --- ход: человек останавливает робота словами, которых в правилах нет --------------------------------------------


class DrivingPorts(Ports):
    """Порты хоста робота: исполнитель и поездки из теста #5632, плюс порт «в пути». ``seen`` - что видел каждый
    вызов модели: имена тулов и последнее сообщение (снимок хода с репликой)."""

    def __init__(self, answers, **kwargs):
        super().__init__(answers, **kwargs)
        self.seen = []
        self.trips.outcomes[kn.STOP_TOOL] = ("done", {kn.NAV_OUTCOME_FIELD: kn.STOP_CONFIRMED})

    def trips_in_flight(self):
        return self.trips.executor.trips()

    async def ask(self, messages, tools, timeout_s):
        self.seen.append((_names(tools), messages[-1]["content"]))
        return await super().ask(messages, tools, timeout_s)

    async def execute(self, actions, snapshot, turn_id):
        results = await super().execute(actions, snapshot, turn_id)
        if any(call.tool == kn.STOP_TOOL for call in actions):  # владелец движения снял цель: тул поездки отвечает
            self.trips.outcomes["navigate_to_waypoint"] = ("rejected", CANCELED)
            self.trips.release()
        return results


def _engine(ports):
    ids = iter(f"t{n}" for n in range(1, 100))
    return ports.bind(TurnEngine(Session("personality", owners=OWNERS), ports, system_prompt="Ты робот.",
                                 new_id=lambda: next(ids)))


def test_wait_said_on_the_way_reaches_the_model_with_the_stop_tool_and_the_trip():
    """«Робот, подожди» посреди пути: модель видит стоп поездки и раздел ``trip``, зовёт стоп - робот стоит."""

    async def scenario():
        ports = DrivingPorts([_answer(TRIP), _answer(STOP)])
        engine = _engine(ports)
        await engine.run(Addressed("Робот, поезжай в аудиторию 212", VOICE))
        await engine.run(Addressed("Робот, подожди", VOICE))
        await _settled(ports.trips)
        return ports

    ports = asyncio.run(scenario())
    (_first_tools, first_context), (tools, context) = ports.seen
    assert "<trip>" not in first_context, "до поездки робот стоит"
    assert kn.STOP_TOOL in tools
    assert f'<trip>{{"driving":true,"to":"{POINT}"}}</trip>' in context
    assert ports.order == ["navigate_to_waypoint", kn.STOP_TOOL]
    assert ports.trips.executor.trips() == ()
    assert _texts(ports) == [f"Еду к точке {POINT}.", "Останавливаюсь."], "о стопе говорит стоп, упрёка следом нет"
    assert ports.trips.late == []


def test_after_arrival_the_next_turn_is_at_rest_again():
    async def scenario():
        ports = DrivingPorts([_answer(TRIP), Answer(Command(speech="Двенадцать часов."), "stub")])
        engine = _engine(ports)
        await engine.run(Addressed("Робот, поезжай в аудиторию 212", VOICE))
        ports.trips.release()
        await _settled(ports.trips)
        await engine.run(Addressed("Робот, подожди, сколько времени?", VOICE))
        return ports

    ports = asyncio.run(scenario())
    tools, context = ports.seen[-1]
    assert kn.STOP_TOOL not in tools and "<trip>" not in context


def test_host_without_the_port_keeps_the_slice_by_words_as_before():
    """Чат и пульт оператора порта «в пути» не дают: их ход не меняется."""

    class Recording(Ports):
        def __init__(self, answers):
            super().__init__(answers)
            self.seen = []

        async def ask(self, messages, tools, timeout_s):
            self.seen.append((_names(tools), messages[-1]["content"]))
            return await super().ask(messages, tools, timeout_s)

    async def scenario():
        ports = Recording([_answer(TRIP), Answer(Command(speech="Жду."), "stub")])
        engine = _engine(ports)
        await engine.run(Addressed("Робот, поезжай в аудиторию 212", VOICE))
        await engine.run(Addressed("Робот, подожди", VOICE))
        ports.trips.release()
        return ports

    tools, context = asyncio.run(scenario()).seen[-1]
    assert kn.STOP_TOOL not in tools and "<trip>" not in context
