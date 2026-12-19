"""Поездка дольше двух минут: ход закрывается обещанием, итог говорит код поздним исходом (rob_box_project#5632).

Стенд HIL 13.12.2026, этаж 58 × 15 м, «аудитория 212» от вахты - около 55 м пути: тул ждал цель 120 с (срок класса
``action.motion``), отменил её на ходу и ответил «Не доехал до точки за отведённое время», робот встал посреди
коридора в 35 м от точки. Путь в 49 м занимает 366 с. Ход всё это время молчал.

Тулы и модель - заглушки, исполнитель и движок - настоящие. Поездкой управляет тест: тул отвечает, когда тест его
отпустит; окно старта сжато до :data:`WINDOW_S`.
"""

import asyncio
import logging

import pytest

from rob_box_dialog import action_chain
from rob_box_dialog import knowledge as kn
from rob_box_dialog import phrases
from rob_box_dialog import respond
from rob_box_dialog.address import VOICE, Addressed
from rob_box_dialog.command import Command, ToolCall
from rob_box_dialog.execute import Executor, OwnerEvent, full_wait, promising, transport_timeouts, wait_s
from rob_box_dialog.respond import ActionResult
from rob_box_dialog.session import Session
from rob_box_dialog.turn import Answer, TurnEngine, action_term, say_late, settle

#: Окно старта в тестах, с: тул, что отвечает сразу, в него укладывается, поездку тест держит дольше.
WINDOW_S = 0.03
POINT = "аудитория 212"
TRIP = ToolCall("navigate_to_waypoint", {"waypoint": POINT})
ARRIVED = {"outcome": "succeeded", "arrival": kn.NAV_ARRIVED, "elapsed_s": 366.0, "target": POINT}
CANCELED = {"outcome": "canceled", "reason": "canceled", "target": POINT}
PREEMPTED = {"outcome": kn.NAV_PREEMPTED, "reason": kn.NAV_PREEMPTED, "target": POINT}
UNKNOWN = {"outcome": kn.NAV_UNKNOWN_TARGET, "reason": kn.NAV_UNKNOWN_TARGET, "target": POINT}
ALREADY = {"outcome": "succeeded", "arrival": kn.NAV_ALREADY_THERE, "elapsed_s": 0.06, "target": POINT}
SNAP = Session("personality").snapshot


@pytest.fixture(autouse=True)
def short_window(monkeypatch):
    monkeypatch.setattr(kn, "TRIP_START_WINDOW_S", WINDOW_S)


class Trips:
    """Владелец поездок: на запрос отвечает исходом ``outcomes[тул]`` (статус, данные) - сразу или, если тул в
    ``held``, когда тест вызовет :meth:`release`. ``requests`` - запросы по порядку."""

    def __init__(self, outcomes=None, held=("navigate_to_waypoint", "navigate_to_coordinates"), on_late=None):
        self.outcomes = {"navigate_to_waypoint": ("done", ARRIVED), **(outcomes or {})}
        self.held = held
        self.requests, self.late = [], []
        self.reached = asyncio.Event()
        self.gate = asyncio.Event()
        self.executor = Executor(self.send, on_late=on_late or self.late.append, epoch=lambda: self.epoch())
        self.epoch = lambda: 0

    async def send(self, request):
        self.requests.append(request)
        if request.tool in self.held:
            self.reached.set()
            await self.gate.wait()
        status, data = self.outcomes.get(request.tool, ("done", {}))
        self.executor.on_event(OwnerEvent(request.turn_id, status, data.get("reason"), {**dict(request.args), **data}))

    def release(self):
        self.gate.set()


async def _settled(trips, count=1):
    """Дождаться ``count`` поздних исходов (цикл событий доставляет их на следующих тактах)."""
    for _ in range(200):
        if len(trips.late) >= count:
            return
        await asyncio.sleep(0.005)


# --- исполнитель: окно старта, обещание, поздний итог ---------------------------------------------------------------


def test_trip_longer_than_the_start_window_is_promised_and_its_outcome_comes_late():
    """Поездка через этаж: ожидание хода закрыто обещанием по окну старта, итог тула - поздний исход, не ``timeout``."""

    async def scenario():
        trips = Trips()
        started = asyncio.get_running_loop().time()
        [promise] = await trips.executor.run([TRIP], SNAP, "t1")
        waited = asyncio.get_running_loop().time() - started
        assert trips.late == [], "итога ещё нет: тул едет"
        trips.release()
        await _settled(trips)
        return trips, promise, waited

    trips, promise, waited = asyncio.run(scenario())
    assert (promise.status, promise.reason) == ("pending", None)
    assert waited < 1.0, "ход не ждёт поездку"
    assert respond.phrase_from_result(promise).text == f"Еду к точке {POINT}."
    assert not respond.failed(promise) and respond.outcome_emotion((promise,)) is None, "обещание - не провал"
    [arrived] = trips.late
    assert (arrived.status, arrived.turn_id) == ("done", "t1/0")
    assert respond.phrase_from_result(arrived).text == f"Приехал на точку {POINT}."
    [request] = trips.requests
    assert (request.promise, request.timeout_s) == (True, WINDOW_S)


@pytest.mark.parametrize("outcome,said", [
    (("rejected", UNKNOWN), f"Не знаю точку {POINT}."),
    (("done", ALREADY), f"Я уже на точке {POINT}."),
    (("rejected", {"outcome": "lock_held", "reason": "lock_held", "target": POINT}),
     f"Руль занят, не поеду к точке {POINT}."),
])
def test_outcome_inside_the_start_window_is_said_in_the_turn_as_before(outcome, said):
    """Немедленный исход (не знаю точку, уже на ней, руль занят) приходит за окно старта: обещания нет."""

    async def scenario():
        trips = Trips({"navigate_to_waypoint": outcome}, held=())
        out = await trips.executor.run([TRIP], SNAP, "t2")
        await asyncio.sleep(WINDOW_S * 2)
        return trips, out

    trips, [result] = asyncio.run(scenario())
    assert result.status == outcome[0] and respond.phrase_from_result(result).text == said
    assert trips.late == [], "исход сказан в ходе - второй раз не приходит"


def test_trip_by_coordinates_is_promised_without_a_name():
    async def scenario():
        trips = Trips()
        out = await trips.executor.run([ToolCall("navigate_to_coordinates", {"x": 1.0, "y": 2.0})], SNAP, "t3")
        trips.release()
        return out

    [promise] = asyncio.run(scenario())
    assert promise.status == "pending" and respond.phrase_from_result(promise).text == "Еду."


def test_promised_trip_is_not_a_promise_the_host_expires():
    """Хост ставит срок обещаниям реплик (``ChatTurns.tick``: 120 с) - обещание поездки он не видит: её итог несёт
    транспорт вызова. Иначе чат и ТАРС закрывали бы поездку ``timeout`` на второй минуте пути."""

    async def scenario():
        trips = Trips()
        await trips.executor.run([TRIP], SNAP, "t4")
        promised, expected = trips.executor.promised(), trips.executor.expects("t4/0")
        trips.release()
        await _settled(trips)
        return promised, expected, trips

    promised, expected, trips = asyncio.run(scenario())
    assert promised == () and expected
    assert [r.status for r in trips.late] == ["done"]


def test_real_promise_by_event_ref_is_still_the_hosts_to_expire():
    """Обещание владельца с ``event_ref`` (озвучка: итог придёт событием речи) срок по-прежнему получает от хоста."""

    async def scenario():
        late = []
        executor = Executor(lambda r: executor.on_event(OwnerEvent(r.turn_id, "pending", event_ref="speech-1")),
                            on_late=late.append)
        await executor.run([ToolCall("say_aloud", {"text": "привет"})], Session("telegram").snapshot, "t5")
        promised = executor.promised()
        executor.expire("speech-1")
        await asyncio.sleep(0.01)
        return promised, late

    promised, late = asyncio.run(scenario())
    assert promised == ("speech-1",) and [r.status for r in late] == ["timeout"]


def test_late_outcome_of_a_trip_stopped_by_the_human_is_dropped(caplog):
    """«Стой» в пути меняет эпоху: исход отменённой поездки - строка журнала, не фраза поверх «Остановился»."""

    async def scenario():
        trips = Trips({"navigate_to_waypoint": ("rejected", CANCELED)})
        await trips.executor.run([TRIP], SNAP, "t6")
        trips.epoch = lambda: 1
        trips.release()
        await asyncio.sleep(0.05)
        return trips

    with caplog.at_level(logging.WARNING):
        trips = asyncio.run(scenario())
    assert trips.late == [] and "stale_epoch navigate_to_waypoint t6/0" in caplog.text


def test_chain_step_waits_for_the_trip_itself():
    """Шаг вереницы ждёт настоящий итог (``full_wait``): обещание пустило бы следующий шаг в пути."""

    async def scenario():
        trips = Trips()
        with full_wait():
            task = asyncio.ensure_future(trips.executor.run([TRIP], SNAP, "t7/c0"))
            await trips.reached.wait()
            await asyncio.sleep(WINDOW_S * 3)
            waiting = not task.done()
            trips.release()
            out = await task
        return trips, waiting, out

    trips, waiting, [result] = asyncio.run(scenario())
    assert waiting, "окно старта прошло, а шаг ещё ждёт поездку"
    assert result.status == "done" and trips.late == []
    [request] = trips.requests
    assert (request.promise, request.timeout_s) == (False, kn.TRIP_WAIT_S)


def test_chain_step_gives_up_only_after_the_whole_trip_wait(monkeypatch):
    """Тул молчит дольше всего срока поездки - честное «время вышло», как раньше на 120-й секунде."""
    monkeypatch.setattr(kn, "TRIP_WAIT_S", WINDOW_S * 2)

    async def scenario():
        trips = Trips()
        with full_wait():
            return await trips.executor.run([TRIP], SNAP, "t8/c0")

    [result] = asyncio.run(scenario())
    assert result.status == "timeout" and respond.phrase_from_result(result).text == "Не доехал — время вышло."


def test_context_of_full_wait_ends_with_the_step():
    assert promising()
    with full_wait():
        assert not promising()
    assert promising()


def test_turn_budget_grows_by_the_start_window_and_the_step_budget_by_the_whole_trip():
    """Срок хода под действие (``TurnDeadline.grant``): ходу - окно старта, иначе потолок хода (60 с) вырос бы до
    четверти часа и для ответа модели после поездки; шагу вереницы - весь срок поездки."""
    assert action_term([TRIP]) == WINDOW_S + kn.ACTION_GRACE_S
    with full_wait():
        assert action_term([TRIP]) == kn.TRIP_WAIT_S + kn.ACTION_GRACE_S


# --- знание: кто едет долго и сколько его ждут ----------------------------------------------------------------------


def test_only_trips_to_a_goal_are_long_and_everything_waits_for_them_long_enough(monkeypatch):
    monkeypatch.undo()  # числа прода, а не окно тестов
    # слежение за человеком (rob_box_project#6036) и за предметом (#6074) - тоже минуты: едет, пока не скажут «стой»
    assert set(kn.LATE_SPOKEN_TOOLS) == {"navigate_to_waypoint", "navigate_to_coordinates", *kn.FOLLOW_TOOLS,
                                         kn.FIND_TOOL}
    assert set(kn.LATE_SPOKEN_TOOLS) <= set(kn.MOTION_TOOLS)
    assert {kn.TOOL_CLASSES[tool] for tool in kn.LATE_SPOKEN_TOOLS} == {"action.motion"}
    assert "action.motion" not in kn.LATE_SPOKEN_CLASSES, "стоп навигации, шаг на метр и карта итог говорят в ходе"
    # окно старта: обещание раньше промежуточной фразы хода; срок тула: этаж 58 м (49 м за 366 с) с запасом
    assert 0 < kn.TRIP_START_WINDOW_S < kn.PROGRESS_AFTER_S
    assert kn.TRIP_TOOL_CEILING_S >= 2 * 366 and kn.TRIP_WAIT_S > kn.TRIP_TOOL_CEILING_S
    waits = transport_timeouts()
    for tool in kn.LATE_SPOKEN_TOOLS:
        assert wait_s(tool, "action.motion", promise=True) == kn.TRIP_START_WINDOW_S
        assert wait_s(tool, "action.motion") == kn.TRIP_WAIT_S
        assert waits[tool] == kn.TRIP_WAIT_S + kn.ACTION_GRACE_S, "транспорт несёт итог дольше исполнителя"
    for tool in ("move_direction", "stop_navigation", "start_mapping"):
        assert wait_s(tool, "action.motion", promise=True) == wait_s(tool, "action.motion") == 120.0
        assert waits[tool] == 120.0 + kn.ACTION_GRACE_S


def test_chain_with_a_trip_gets_the_whole_trip_as_its_term():
    """Срок вереницы - сумма ожиданий шагов: с 120 с на поездку вереница через этаж кончалась «Не успел…»."""
    chain = action_chain.chain_of([TRIP, ToolCall("save_waypoint", {"name": "диван"})])
    assert chain.steps[0].expected_s == kn.TRIP_WAIT_S
    assert action_chain.term_s(chain) == kn.TRIP_WAIT_S + kn.ACTION_CLASSES["action.local"].timeout_s
    assert not action_chain.past_term(chain, 366.0) and not action_chain.over_limit(chain)


def test_preempted_trip_has_no_phrase_of_its_own():
    """Человек послал робота в другое место: о поездке говорит новая цель, старая молчит - в ходе, вереницей, поздно."""
    preempted = ActionResult("t9/0", 0, "personality", "navigate_to_waypoint", "action.motion", "rejected",
                             kn.NAV_PREEMPTED, PREEMPTED)
    assert respond.phrase_from_result(preempted) is None and respond.join([preempted]) is None
    assert kn.NAV_PREEMPTED not in kn.NAV_FAILURE_OUTCOMES, "своей фразы «Не доехал до точки …» у исхода нет"
    for key in ("motion.trip_started", "motion.trip_started_unnamed"):
        assert key in phrases.catalog()


# --- ход: «Еду к точке …», потом «Приехал на точку …» ---------------------------------------------------------------


class Ports:
    """Порты хода с настоящим исполнителем: модель - заготовки, поездки - :class:`Trips`. ``modes`` - что видел
    каждый вызов исполнения: обещание (ход) или полный срок (шаг вереницы)."""

    def __init__(self, answers, trips_outcomes=None, held=("navigate_to_waypoint",)):
        self.answers = list(answers)
        self.trips = Trips(trips_outcomes, held=held, on_late=self._late)
        self.said, self.intents, self.modes, self.order = [], [], [], []
        self.engine = None

    def bind(self, engine):
        self.engine = engine
        self.trips.epoch = lambda: engine.session.snapshot.epoch
        return engine

    async def ask(self, messages, tools, timeout_s):
        return self.answers.pop(0)

    async def execute(self, actions, snapshot, turn_id):
        self.modes.append(promising())
        self.order.extend(call.tool for call in actions)
        return await self.trips.executor.run(actions, snapshot, turn_id)

    def _late(self, result):
        self.trips.late.append(result)
        say_late(self.engine, result)

    def say(self, turn_id, epoch, text, voice=None, emotion=None):
        self.said.append((text, emotion))
        return f"sp{len(self.said)}"

    def stage(self, *args, **kwargs):
        pass

    def cancel_speech(self, epoch, reason, boundary="as_requested"):
        pass

    def stop_perform(self, how):
        return False

    def intent(self, turn_id, epoch, kind):
        self.intents.append(kind)
        if kind == "stop_motion":  # владелец движения отменяет цель - тул отвечает исходом отмены
            self.trips.outcomes["navigate_to_waypoint"] = ("rejected", CANCELED)
            self.trips.release()

    def perform(self, turn_id, epoch, perf, edit):
        return None


def _engine(ports):
    ids = iter(f"t{n}" for n in range(1, 100))
    return ports.bind(TurnEngine(Session("personality"), ports, system_prompt="Ты робот.", new_id=lambda: next(ids)))


def _answer(*calls, speech=None):
    return Answer(Command(speech=speech, actions=tuple(calls)), "stub")


def _texts(ports):
    return [text for text, _ in ports.said]


def test_go_to_a_far_point_says_going_at_once_and_arrived_on_arrival():
    """«Поезжай в аудиторию 212»: через окно старта - «Еду к точке …», ход закрыт; по приезде - «Приехал на точку …»."""

    async def scenario():
        ports = Ports([_answer(TRIP)])
        engine = _engine(ports)
        agg = await engine.run(Addressed("Робот, поезжай в аудиторию 212", VOICE))
        closed_with = list(ports.said)
        ports.trips.release()
        await _settled(ports.trips)
        return ports, agg, closed_with

    ports, agg, closed_with = asyncio.run(scenario())
    [(promise, emotion)] = closed_with
    assert promise == f"Еду к точке {POINT}." and emotion != "sad", "ход закрыт обещанием, без грусти"
    assert (agg.stage, agg.status) == ("done", "finished") and agg.latency_ms < 2000
    assert _texts(ports) == [f"Еду к точке {POINT}.", f"Приехал на точку {POINT}."]
    assert ports.modes == [True]


def test_robot_answers_while_it_drives():
    """Ход закрыт - робот слушает дальше: вопрос в пути получает ответ, поездка идёт."""

    async def scenario():
        ports = Ports([_answer(TRIP), Answer(Command(speech="Двенадцать часов."), "stub")])
        engine = _engine(ports)
        await engine.run(Addressed("Робот, поезжай в аудиторию 212", VOICE))
        await engine.run(Addressed("Робот, сколько времени?", VOICE))
        mid = _texts(ports)
        ports.trips.release()
        await _settled(ports.trips)
        return ports, mid

    ports, mid = asyncio.run(scenario())
    assert mid == [f"Еду к точке {POINT}.", "Двенадцать часов."]
    assert _texts(ports)[-1] == f"Приехал на точку {POINT}."


def test_stop_on_the_way_is_not_followed_by_did_not_reach():
    """«Стой» в пути: движение гаснет (``stop_motion``), исход отменённой поездки не звучит - эпоха сменилась."""

    async def scenario():
        ports = Ports([_answer(TRIP)])
        engine = _engine(ports)
        await engine.run(Addressed("Робот, поезжай в аудиторию 212", VOICE))
        await engine.run(Addressed("Робот, стой", VOICE))
        await asyncio.sleep(0.05)
        return ports

    ports = asyncio.run(scenario())
    assert "stop_motion" in ports.intents
    assert ports.trips.late == [], "исход прошлой эпохи до фразы не дошёл"
    assert not any("Не доехал" in text or "Приехал" in text for text in _texts(ports))


def test_outcome_that_failed_late_is_said_sadly_and_a_preempted_one_is_not_said():
    async def scenario(outcome):
        ports = Ports([_answer(TRIP)], {"navigate_to_waypoint": outcome})
        engine = _engine(ports)
        await engine.run(Addressed("Робот, поезжай в аудиторию 212", VOICE))
        ports.trips.release()
        await _settled(ports.trips)
        return ports

    aborted = {"outcome": "aborted", "reason": "aborted", "target": POINT}
    failed = asyncio.run(scenario(("rejected", aborted)))
    assert failed.said[-1] == (f"Не доехал до точки {POINT}: навигация прервалась.", "sad")
    preempted = asyncio.run(scenario(("rejected", PREEMPTED)))
    assert _texts(preempted) == [f"Еду к точке {POINT}."] and [r.reason for r in preempted.trips.late] == ["preempted"]


def test_filler_is_not_said_while_the_turn_waits_for_the_start_window(monkeypatch):
    """Промежуточная фраза хода («Секунду, думаю.») перед обещанием не звучит: исход или «Еду …» уже на подходе."""
    monkeypatch.setattr(kn, "PROGRESS_AFTER_S", WINDOW_S / 3)

    async def scenario(call, held):
        ports = Ports([_answer(call)], held=held)
        await _engine(ports).run(Addressed("Робот, поезжай в аудиторию 212", VOICE))
        ports.trips.release()
        return ports

    trip = asyncio.run(scenario(TRIP, ("navigate_to_waypoint",)))
    assert _texts(trip)[0] == f"Еду к точке {POINT}."
    assert phrases.text("understand.progress") not in _texts(trip)


def test_chain_step_gets_the_real_outcome_and_the_next_step_starts_after_arrival():
    """«Съезди в аудиторию и запомни там диван»: второй шаг начинается после приезда, а не по окну старта."""

    async def scenario():
        save = ToolCall("save_waypoint", {"name": "диван"})
        ports = Ports([_answer(TRIP, save)])
        engine = _engine(ports)
        await engine.run(Addressed("Робот, поезжай в аудиторию 212 и запомни там диван", VOICE))
        await ports.trips.reached.wait()
        await asyncio.sleep(WINDOW_S * 3)
        on_the_way = list(ports.order)
        ports.trips.release()
        await settle(engine)
        return ports, on_the_way

    ports, on_the_way = asyncio.run(scenario())
    assert on_the_way == ["navigate_to_waypoint"], "окно старта прошло, а второй шаг не начат: робот в пути"
    assert ports.order == ["navigate_to_waypoint", "save_waypoint"] and ports.modes == [False, False]
    assert ports.trips.late == [], "итог поездки взял шаг вереницы - поздней фразы нет"
    assert _texts(ports)[-1].startswith("Готово.") and f"Приехал на точку {POINT}." not in _texts(ports)
