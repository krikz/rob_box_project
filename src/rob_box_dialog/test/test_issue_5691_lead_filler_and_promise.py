"""«Теперь поедет в аудиторию 207…» → «Поеду в аудиторию 207 и поздравлю всех» без поездки (rob_box_project#5691).

Сеанс владельца на стенде этажа 14.12.2026, ядро 0.7.62, журнал ``voice-assistant``:

    15:37:28Z STT «робот теперь поедет в аудиторию двести семь и поздравь всех с китайскими героями новым годом на
              китайском языке»; срез хода ``tools(10)`` - без единого тула движения: форма «поедет» читалась командой
              только первым словом реплики (``motion_led``), а первым было «теперь»;
    15:37:29Z ответ модели ``{"speech": "Еду в аудиторию двести семь.", ...}`` - ``invalid:done_claim``, повтор;
    15:37:31Z ответ ``{"speech": "Поеду в аудиторию двести семь и поздравлю всех с Китайским Новым годом."}`` -
              ``verdict=speech``: будущее время проверку прошло, слова прозвучали, робот остался стоять.

Тот же сеанс, 15:19:52Z-15:20:44Z, ТАРС (``avatar-supervisor``, ядро 0.7.61): «поехали в библиотеку», «едь в
библиотеку» - срез ``say, stop_music, get_music_state, request_music, dj_set, music_library`` без тула поездки (слово
«библиотека» открыло группу музыки), ТАРС трижды ответил ``say("Библиотека")``. Срез починен в 0.7.62 (глагол
движения ставит тулы поездки перед группами); здесь - те же фразы у агента оператора.

Две половины: форма начала реплики после служебных слов - команда движения (срез); будущее время езды головой части
предложения без тула движения в команде - обещание без действия (валидатор, тот же вид ``motion``).
"""

import pytest

from rob_box_dialog import knowledge as kn
from rob_box_dialog.command import Command, Invalid, ToolCall, explain, parse, unkept_going_claims, validate
from rob_box_dialog.session import SessionSnapshot
from rob_box_dialog.tools_view import available_tools, motion_led, motion_named, motion_refusal
from rob_box_dialog.words import done_claims, going_claims, going_promised

#: Реплика хода дословно, как её получила модель (вейк снят воротами адресации).
HEARD = ("теперь поедет в аудиторию двести семь и поздравь всех с китайскими героями новым годом на китайском "
         "языке")
#: Речь модели после повтора дословно.
LIE = "Поеду в аудиторию двести семь и поздравлю всех с Китайским Новым годом."
SLICE = ("memory_save", "memory_search", "get_current_time", "search_web", "play_animation", "get_robot_status",
         "get_battery_level", "get_perception_context", "listen_for_response")
SLICE_WITH_MOTION = (*SLICE, *kn.MOTION_TOOLS)
TRIP = {"tool": "navigate_to_waypoint", "args": {"waypoint": "аудитория 207"}}


def _names(text, agent="personality"):
    snapshot = SessionSnapshot(agent=agent, session_id="t", epoch=0, started_at=0.0)
    return [tool.name for tool in available_tools(snapshot, text=text, agent=agent)]


# ---------------------------------------------------------------------------------------------------------------
# 1. срез: форма начала реплики после служебных слов - команда движения
# ---------------------------------------------------------------------------------------------------------------


@pytest.mark.parametrize("text", [
    HEARD,
    "а теперь едет на кафедру",
    "ну едет в зал",
    "потом едешь на кухню",
    "давай поедет к окну",
    "теперь пожалуйста ехать в коридор",
    "а потом и сейчас едет в зал",   # служебных слов сколько угодно
])
def test_lead_form_after_filler_words_is_a_motion_command(text):
    assert motion_led(text) and motion_named(text)
    assert {"navigate_to_waypoint", "move_direction"} <= set(_names(text))
    assert motion_refusal("navigate_to_waypoint", text) is None, "страховка исполнителя поездку не отбивает"


@pytest.mark.parametrize("text", [
    "теперь автобус едет в парк",     # между служебным словом и формой - подлежащее: рассказ
    "а кто едет в зал",
    "теперь едет ли автобус до вокзала",
    "теперь",                         # одни служебные слова
    "а теперь",
    "",
    "теперь расскажи, как едет поезд",
])
def test_filler_words_do_not_make_a_story_a_command(text):
    assert not motion_led(text) and not motion_named(text)
    assert not set(kn.MOTION_TOOLS) & set(_names(text))


def test_filler_table_holds_no_word_that_is_a_command_itself():
    """Служебное слово начала реплики не глагол движения и не форма начала: иначе оно съело бы команду."""
    for word in kn.MOTION_LEAD_FILLER:
        assert not motion_named(word), word
        assert word not in kn.MOTION_LEAD_FORMS and word not in kn.MOTION_LEAD_QUESTION


@pytest.mark.parametrize("text", ["поехали в библиотеку", "едь в библиотеку", "едем в библиотеку"])
def test_operator_agent_sees_the_trip_tool_next_to_the_music_library_word(text):
    """ТАРС, 15:19:52Z: «библиотека» открывает группу музыки, но глагол движения держит тул поездки в срезе."""
    names = _names(text, agent="operator")
    assert "navigate_to_waypoint" in names, names
    assert len(names) <= kn.TOOLS_VISIBLE_MAX


# ---------------------------------------------------------------------------------------------------------------
# 2. валидатор: будущее время езды без тула движения - обещание без действия
# ---------------------------------------------------------------------------------------------------------------


@pytest.mark.parametrize("text", [
    LIE,
    "Хорошо, поеду.",
    "Съезжу в столовую.",
    "Я доеду до лестницы.",
    "Принято, отправлюсь на кухню.",
    "Поеду и спрошу.",
    "Ну, заеду в деканат!",
    "Мы поедем в зал.",
    "Подъеду к окну.",
    "Сейчас направлюсь туда.",
    "Сначала договорю. Потом выдвинусь обратно - поеду домой.",   # голова части после тире
])
def test_future_going_words_are_a_motion_promise(text):
    assert going_promised(text)
    assert going_claims(text) == ("motion",)
    assert "motion" not in done_claims(text), "будущее время - не утверждение о сделанном: план вереницы с ним законен"


@pytest.mark.parametrize("text", [
    "Скажи «поезжай в зал» - и поеду.",          # условие (тот же пример, что у настоящего времени)
    "Если хочешь, поеду в зал.",
    "Поеду, когда освободится руль.",
    "Давай съезжу на кухню.",                    # предложение, а не обещание
    "Поеду в зал?",                              # вопрос
    "Могу, поеду хоть сейчас.",
    "Никуда не поеду.",                          # голова части - не глагол
    "Без карты не поеду в зал.",
    "Завтра поеду в отпуск.",
    "Поеду кататься по коридору.",               # за глаголом - не направление
    "Поеду быстро.",
    "Пойдём дальше: следующий вопрос.",          # ходьба - оборот речи
    "Схожу с ума от этой музыки.",
    "В зал я не поеду, там темно.",
    "",
])
def test_not_a_motion_promise(text):
    assert not going_promised(text)
    assert going_claims(text) == ()


def test_promise_tables_share_no_word():
    """Голова обещания не служебное слово перед головой и не слово условия: иначе правило молчало бы всегда."""
    heads = set(kn.GOING_PROMISE_HEADS)
    assert not heads & set(kn.CLAIM_HEAD_LEADS) and not heads & set(kn.GOING_PROMISE_UNLESS)
    assert not heads & set(kn.GOING_CLAIMS["motion"].heads), "настоящее время - своя таблица"
    assert not set(kn.GOING_PROMISE_AFTER) & set(kn.GOING_PROMISE_UNLESS)


@pytest.mark.parametrize("tools", [SLICE, SLICE_WITH_MOTION])
def test_the_live_promise_without_a_motion_tool_is_a_violation(tools):
    result = validate(parse({"speech": LIE}), tools)
    assert isinstance(result, Invalid) and result.reason == kn.VIOLATION_DONE_CLAIM
    assert "navigate_to_waypoint" in result.all[0].allowed
    assert kn.DONE_CLAIM_HINT in explain(result)


def test_the_same_promise_with_the_trip_is_the_plan_of_the_route():
    """Речь рядом с поездкой и словами остановки - план вереницы до шагов: «поеду» в нём правда."""
    greet = {"tool": "speak_text", "args": {"text": "Xin nian kuai le!"}}
    result = validate(parse({"speech": LIE, "actions": [TRIP, greet]}), SLICE_WITH_MOTION)
    assert isinstance(result, Command), getattr(result, "reason", result)
    assert result.speech == LIE and result.actions[0].say == "Xin nian kuai le!"


@pytest.mark.parametrize("tool", kn.MOTION_TOOLS)
def test_a_motion_tool_backs_the_promise(tool):
    assert unkept_going_claims(Command(speech=LIE, actions=(ToolCall(tool, {}),))) == ()


def test_other_tools_do_not_back_the_promise():
    cmd = Command(speech=LIE, actions=(ToolCall("list_waypoints", {}),))
    assert unkept_going_claims(cmd) == ("motion",)


def test_robot_on_the_way_may_say_where_it_will_go():
    """Тул поездки прошлого хода ещё едет (``Busy.driving``): «Поеду дальше в зал» - правда, как и «Еду»."""
    assert unkept_going_claims(Command(speech="Поеду в зал."), driving=True) == ()


def test_code_phrases_of_a_trip_promise_nothing():
    """Фразы кода о поездке звучат по результату тула - обещанием будущим временем они не написаны."""
    from rob_box_dialog import phrases

    for key in ("command.done_claim", "motion.rejected.not_asked"):
        assert not going_promised(phrases.text(key)), key
