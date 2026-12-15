"""«Робот, едь в точку зал» → «Еду в зал.» без поездки (rob_box_project#5691, сеанс владельца 13.12.2026).

Журнал ``voice-assistant``, 14:30:22Z и 14:31:38Z, стенд в HIL. Владелец сказал «едь» - в промежуточных гипотезах
распознавателя так и было, в итоге он отдал «робот едет в точку зал». Срез хода: ``list_waypoints, save_waypoint,
stop_navigation, get_current_pose`` - без ``navigate_to_waypoint``: тулы движения открывает глагол человека, а «едет»
в таблице глаголов не было. Модель ответила ``command{speech: "Еду в зал."}``, ``verdict=speech actions=[]`` - слова
прозвучали, робот остался на месте. Проверка утверждений «еду» пропускала нарочно («вкусную еду»).

Две половины: форма начала реплики - команда движения (срез); «еду» головой части предложения без тула движения в
команде - утверждение о несделанном (валидатор). Планом вереницы с поездкой те же слова законны (#4403): «Еду: …» -
фраза плана кода, поэтому настоящее время езды лежит в своей таблице ``GOING_CLAIMS``, а не в ``DONE_CLAIMS``.
"""

import asyncio

import pytest

from rob_box_dialog import knowledge as kn
from rob_box_dialog import phrases
from rob_box_dialog.address import VOICE, Addressed
from rob_box_dialog.command import Command, Invalid, ToolCall, explain, parse, unkept_done_claims, validate
from rob_box_dialog.respond import ActionResult
from rob_box_dialog.session import Session, SessionSnapshot
from rob_box_dialog.tools_view import available_tools, groups_for, motion_led, motion_named
from rob_box_dialog.turn import Answer, TurnEngine
from rob_box_dialog.words import done_claims, going_claims

#: Реплика хода дословно, как её получила модель (вейк уже снят воротами адресации).
HEARD = "едет в точку зал"
#: Речь модели из тех же двух ходов дословно.
LIES = ["Еду в зал.", "Еду в точку зал."]
#: Срез тех ходов (без тулов движения) и он же с ними.
SLICE = ("list_waypoints", "save_waypoint", "stop_navigation", "get_current_pose", "play_animation", "memory_save")
SLICE_WITH_MOTION = (*SLICE, *kn.MOTION_TOOLS)


def _snap():
    return SessionSnapshot(agent="personality", session_id="t", epoch=0, started_at=0.0)


def _names(text):
    return {t.name for t in available_tools(_snap(), text=text)}


# ---------------------------------------------------------------------------------------------------------------
# 1. срез: форма начала реплики - команда движения
# ---------------------------------------------------------------------------------------------------------------


@pytest.mark.parametrize("text", [
    HEARD,
    "Едет в точку зал.",
    "едет в зал",                  # без слова «точка»: группу навигации открывает сама форма
    "едешь на кухню",
    "ехать в коридор",
    "поедет к окну",
    "поедешь в зал",
])
def test_lead_form_is_a_motion_command(text):
    assert motion_led(text) and motion_named(text)
    assert kn.MOTION_GROUP in groups_for(_snap(), text)
    assert {"navigate_to_waypoint", "move_direction"} <= _names(text)


@pytest.mark.parametrize("text", [
    "автобус едет в парк",         # рассказ: форма не первым словом
    "кто едет в зал",
    "едет ли автобус до вокзала",  # вопрос
    "расскажи, как едет поезд",
    "покажи точку зал",
    "добавь в точку зал",          # соседний ход сеанса: сохранение точки, не поездка
])
def test_the_same_form_elsewhere_is_not_a_command(text):
    assert not motion_led(text) and not motion_named(text)
    assert not set(kn.MOTION_TOOLS) & _names(text)


def test_point_word_alone_still_opens_only_the_waypoint_tools():
    """«Точку» по-прежнему открывает группу навигации без тулов движения - их даёт только глагол (#3779)."""
    names = _names("добавь в точку зал")
    assert {"list_waypoints", "save_waypoint", "stop_navigation"} <= names
    assert not set(kn.MOTION_TOOLS) & names


def test_imperatives_from_the_table_are_unchanged():
    for text in ("едь в точку зал", "поезжай в зал", "езжай в зал"):
        assert motion_named(text) and not motion_led(text)


# ---------------------------------------------------------------------------------------------------------------
# 2. валидатор: «еду» без тула движения - утверждение о несделанном
# ---------------------------------------------------------------------------------------------------------------


@pytest.mark.parametrize("text", [
    *LIES,
    "Хорошо, еду.",
    "Ну я иду к тебе.",
    "Мы едем к окну!",
    "Идём на кухню.",
    "Принято, еду в коридор, жди.",
    "Направляюсь на кухню.",
    "Уже выдвигаюсь? Нет, отправляюсь прямо сейчас.",
])
def test_going_words_are_a_motion_claim(text):
    assert going_claims(text) == ("motion",)


@pytest.mark.parametrize("text", [
    "Люблю вкусную еду.",                 # «еду» - не езда
    "Приготовлю еду на всех.",
    "Про еду поговорим позже.",
    "За едой иду не я.",
    "Уже еду к тебе.",                    # не этот ход
    "Не еду: руль у оператора.",
    "Еду?",                               # вопрос
    "Куда идём?",
    "Скажи «поезжай в зал» - и поеду.",   # условие, а не «еду»
    "Могу поехать в зал, если скажешь.",
])
def test_not_a_motion_claim(text):
    assert going_claims(text) == ()
    assert "motion" not in done_claims(text)


@pytest.mark.parametrize("lie", LIES)
def test_the_live_lie_without_a_motion_tool_is_a_violation(lie):
    for tools in (SLICE, SLICE_WITH_MOTION):
        result = validate(parse({"speech": lie}), tools)
        assert isinstance(result, Invalid) and result.reason == kn.VIOLATION_DONE_CLAIM
        assert "navigate_to_waypoint" in result.all[0].allowed
        assert kn.DONE_CLAIM_HINT in explain(result)


@pytest.mark.parametrize("tool", kn.MOTION_TOOLS)
def test_the_same_words_with_a_motion_tool_are_not_an_unkept_claim(tool):
    cmd = Command(speech=LIES[0], actions=(ToolCall(tool, {}),))
    assert unkept_done_claims(cmd) == ()


def test_other_tools_do_not_back_the_claim():
    cmd = Command(speech=LIES[0], actions=(ToolCall("list_waypoints", {}), ToolCall("save_waypoint", {"name": "зал"})))
    assert unkept_done_claims(cmd) == ("motion",)


def test_the_plan_of_a_trip_keeps_the_same_words_legal():
    """Инвариант #4403: план звучит до шагов. Фраза плана кода и речь модели рядом с тулом поездки - не ложь."""
    plan = phrases.text("chain.plan.trip", items="зал, коридор")
    assert plan.startswith("Еду") and going_claims(plan) == ("motion",) and done_claims(plan) == ()
    trip = {"speech": LIES[0], "actions": [{"tool": "navigate_to_waypoint", "args": {"waypoint": "зал"}}]}
    result = validate(parse(trip), SLICE_WITH_MOTION)
    assert not (isinstance(result, Invalid) and result.reason == kn.VIOLATION_DONE_CLAIM)


def test_a_chain_without_any_motion_tool_does_not_make_the_words_true():
    saves = [{"tool": "save_waypoint", "args": {"name": name}} for name in ("а", "б", "в", "г")]
    result = validate(parse({"speech": LIES[0], "actions": saves}), SLICE_WITH_MOTION)
    assert isinstance(result, Invalid) and kn.VIOLATION_DONE_CLAIM in {v.reason for v in result.all}


def test_the_trip_command_itself_is_valid():
    result = validate(parse({"actions": [{"tool": "navigate_to_waypoint", "args": {"waypoint": "зал"}}]}),
                      SLICE_WITH_MOTION)
    assert not isinstance(result, Invalid)


# ---------------------------------------------------------------------------------------------------------------
# 3. ход целиком: модель видит тул поездки; ложь после повтора не звучит
# ---------------------------------------------------------------------------------------------------------------


class Ports:
    """Транспорт хода: модель отвечает заготовками, исполнитель всё делает (``done``), речь - в ``said``."""

    def __init__(self, answers):
        self.answers = list(answers)
        self.asked = []
        self.executed = []
        self.said = []

    async def ask(self, messages, tools, timeout_s):
        self.asked.append([t.name for t in tools])
        return self.answers.pop(0)

    async def execute(self, actions, snapshot, turn_id):
        out = []
        for n, call in enumerate(actions):
            self.executed.append((call.tool, dict(call.args)))
            out.append(ActionResult(f"{turn_id}/{n}", snapshot.epoch, snapshot.agent, call.tool,
                                    kn.TOOL_CLASSES[call.tool], "done", None, dict(call.args)))
        return out

    def say(self, turn_id, epoch, text, voice=None, emotion=None):
        self.said.append(text)
        return f"sp{len(self.said)}"

    def stage(self, *args, **kwargs):
        pass

    def cancel_speech(self, epoch, reason, boundary="as_requested"):
        pass

    def stop_perform(self, how):
        return False

    def intent(self, turn_id, epoch, kind):
        pass

    def perform(self, turn_id, epoch, perf, edit):
        return None


def _run(ports, text):
    ids = iter(f"t{n}" for n in range(1, 100))
    engine = TurnEngine(Session("personality"), ports, system_prompt="Ты робот.", new_id=lambda: next(ids))
    asyncio.run(engine.run(Addressed(text, VOICE)))
    return engine


def test_the_heard_phrase_offers_the_trip_tool_and_the_trip_runs():
    trip = Command(actions=(ToolCall("navigate_to_waypoint", {"waypoint": "зал"}),))
    ports = Ports([Answer(trip, "deepseek")])
    _run(ports, HEARD)
    assert "navigate_to_waypoint" in ports.asked[0], "в срезе хода нет тула поездки - как в сеансе 13.12"
    assert ports.executed == [("navigate_to_waypoint", {"waypoint": "зал"})]
    assert not set(LIES) & set(ports.said)


def test_after_the_exhausted_retry_the_lie_is_not_voiced():
    """Модель и после повтора сказала «еду» без тула: невалидная команда доходит до хода, звучит фраза кода."""
    ports = Ports([Answer(Invalid(kn.VIOLATION_DONE_CLAIM, "speech утверждает motion без тула"), "deepseek")])
    _run(ports, HEARD)
    assert ports.executed == []
    assert ports.said == [phrases.text(kn.DONE_CLAIM_PHRASE)]
    assert done_claims(ports.said[0]) == () and going_claims(ports.said[0]) == ()
