"""Стенд тестов остановок маршрута (rob_box_project#5756): поручение по приезде и разговор на остановке.

LLM нет: ответы модели - заготовки по порядку вызовов, владельцы тулов - заглушки. Общий для
``test_issue_5756_stop_brief.py`` и ``test_issue_5756_stop_talk.py``.
"""

import asyncio
from types import SimpleNamespace

from rob_box_dialog import knowledge as kn
from rob_box_dialog import memory
from rob_box_dialog.command import Command, parse, validate
from rob_box_dialog.respond import ActionResult
from rob_box_dialog.session import Session
from rob_box_dialog.turn import Answer, TurnEngine

TRIP, SPEAK, LOOK = "navigate_to_waypoint", kn.SPEECH_CHANNEL_TOOLS[0], kn.STOP_TURN_TOOLS[0]
#: Что камера видит по умолчанию: одно узнанное лицо.
SEEN = {"people": [{"name": "Фёдор Иванович", "face_px": 61}]}
#: Ответ модели на ход продолжения просьбы (``knowledge.REQUEST_NOTE``), когда заготовок не осталось: всё сделано.
PASSED = Answer(parse({"passed": "nothing_to_say"}), "stub")


def continues_request(messages):
    """Реплика хода - пометка продолжения просьбы после маршрута (``turn.continue_request``)."""
    return messages[-1]["content"].splitlines()[-1].startswith("[маршрут по просьбе кончился:")


def without_continuation(log):
    """Журнал стенда без хода продолжения просьбы: его ``ask`` (пометка ``REQUEST_NOTE``, ответ ``passed``)."""
    return [row for row in log if not (row[0] == "ask" and row[1].startswith("[маршрут по просьбе кончился:"))]


def asks(ports):
    """Запросы модели без хода продолжения просьбы после маршрута (``turn.continue_request``)."""
    return [entry for entry in ports.asked if not continues_request(entry[0])]


def trip(name, then=None):
    """Поездка к точке ``name`` в ``actions`` команды; ``then`` - поручение себе по приезде."""
    item = {"tool": TRIP, "args": {"waypoint": name}}
    if then is not None:
        item[kn.STOP_BRIEF_FIELD] = then
    return item


class Ports:
    """Модель - заготовки по порядку вызовов. Поездка отвечает ``done``, кроме ``outcome`` (точка → (статус,
    причина)); запрос зрения отдаёт ``seen``. Реплика по умолчанию отзвучала сразу; ``speech="held"`` - звучит, пока
    тест не скажет ``finish``. Тулы памяти отвечают записной книжкой ``notes`` (запрос → записи) её владельцу и
    копят вызовы в ``memory``: ``(тул, аргументы, владелец памяти снимка)`` - в ``log`` их нет."""

    def __init__(self, answers, outcome=None, speech="at_once", seen=None, notes=None):
        self.answers, self.outcome, self.speech = list(answers), dict(outcome or {}), speech
        self.seen = dict(SEEN if seen is None else seen)
        self.notes = dict(notes or {})
        self.engine = None
        self.log, self.asked, self.sounding, self.stages, self.memory = [], [], [], [], []

    async def ask(self, messages, tools, timeout_s):
        self.asked.append((list(messages), [getattr(t, "name", None) or t["function"]["name"] for t in tools]))
        self.log.append(("ask", messages[-1]["content"].splitlines()[-1]))
        if not self.answers and continues_request(messages):
            return PASSED  # ход продолжения просьбы после маршрута: заготовок нет - просьба выполнена
        return self.answers.pop(0)

    async def execute(self, actions, snapshot, turn_id):
        out = []
        for n, call in enumerate(actions):
            cls = kn.TOOL_CLASSES[call.tool]
            if call.tool in kn.PERSON_SCOPED_TOOLS:
                out.append(self.remember(call, snapshot, f"{turn_id}/{n}", cls))
                continue
            if cls == "query":
                self.log.append(("look", call.tool))
                out.append(ActionResult(f"{turn_id}/{n}", snapshot.epoch, snapshot.agent, call.tool, cls, "done",
                                        None, dict(self.seen)))
                continue
            name = call.args.get("waypoint") or call.tool
            self.log.append(("go", name))
            status, reason = self.outcome.get(name, ("done", None))
            out.append(ActionResult(f"{turn_id}/{n}", snapshot.epoch, snapshot.agent, call.tool, cls, status, reason,
                                    dict(call.args)))
        return out

    def remember(self, call, snapshot, ref, cls):
        """Тул памяти: чтение - записи книжки по запросу (чужому владельцу - пусто), запись - ``saved`` с id."""
        owner = memory.memory_owner(snapshot)
        self.memory.append((call.tool, dict(call.args), owner))
        if cls == "query":
            found = self.notes.get(call.args.get("query"), []) if owner == kn.ROUTE_NOTES_PERSON else []
            data = {"results": [{"kind": "fact", "content": text} for text in found], "total": len(found),
                    "query": call.args.get("query")}
        else:
            data = {"event": "saved", "fact_id": len(self.memory), "fact": call.args.get("fact")}
        return ActionResult(ref, snapshot.epoch, snapshot.agent, call.tool, cls, "done", None, data)

    def say(self, turn_id, epoch, text, voice=None, emotion=None):
        speech_id = f"sp{len([row for row in self.log if row[0] == 'say']) + 1}"
        self.log.append(("say", text))
        if self.speech == "at_once":
            asyncio.get_running_loop().call_soon(self.engine.speech_ended, speech_id, len(text))
        else:
            self.sounding.append((speech_id, text))
        return speech_id

    def finish(self):
        while self.sounding:
            speech_id, text = self.sounding.pop(0)
            self.engine.speech_ended(speech_id, len(text))

    def stage(self, turn_id, epoch, stage, status, reason="", **kwargs):
        self.stages.append((turn_id, stage, status, kwargs.get("source", "")))

    def cancel_speech(self, epoch, reason, boundary="as_requested"):
        while self.sounding:
            self.engine.speech_ended(self.sounding.pop(0)[0], 0)

    def stop_perform(self, how):
        return False

    def intent(self, turn_id, epoch, kind):
        self.log.append(("intent", kind))

    def perform(self, turn_id, epoch, perf, edit):
        return None


class Checked(Ports):
    """Заготовка проходит проверку моста, как на роботе: форма хода - текущая, тулы - срез этого хода. Нарушения
    ходов копятся в ``judged`` по порядку вызовов модели; невалидный ответ заменяется честным молчанием."""

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.judged = []

    async def ask(self, messages, tools, timeout_s):
        answer = await super().ask(messages, tools, timeout_s)
        checked = validate(answer.result, self.asked[-1][1], SimpleNamespace(agent="personality"))
        self.judged.append([] if isinstance(checked, Command) else [v.reason for v in checked.all])
        return Answer(checked if isinstance(checked, Command) else Command(speech="Не понял."), "stub")


def engine_for(ports, session=None):
    ids = iter(f"t{n}" for n in range(1, 100))
    engine = TurnEngine(session or Session("personality"), ports, system_prompt="Ты робот.", new_id=lambda: next(ids))
    ports.engine = engine
    return engine


async def until(check, ticks=400):
    for _ in range(ticks):
        if check():
            return True
        await asyncio.sleep(0.005)
    return False


def look():
    return Answer(parse({"actions": [{"tool": LOOK}]}), "stub")


def words(text):
    return Answer(parse({"speech": text}), "stub")
