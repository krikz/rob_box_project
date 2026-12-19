"""Битбокс Химеры — форма хода ``beatbox`` (rob_box_project#5492).

Слово Шифу 12.12.2026: «хочу раскрыть потенциал химеры в акапелле, битбоксе». Живой ход 08:21Z: «робот зачитай
битбокс кайфовый» — путь пения пуст, слово «битбокс» открыло группу музыки (начинается с «бит»), срез из двенадцати
тулов занят ею, ``chimera_perform`` в него не попал. Модель ответила ``perform{kind: rap}``, и Химера прочитала
буквы «Бум, тк, бум-бум, тк, пщщ, пщщ». Готовые рисунки битбокса лежат клипами в поставке Химеры (монорепо #5534).

Форма решает структурой (ADR-0148): просьба о битбоксе — семья ``beatbox``; тул Химеры обязателен, действие — ``call``,
существо сужено до битбокса, выступления в схеме нет, заказ музыки закрыт.
"""

import asyncio

import pytest

from rob_box_dialog import knowledge as kn
from rob_box_dialog.address import VOICE, Addressed
from rob_box_dialog.command import Command, ToolCall, current_form, form_schema, parse, tool_schema, validate
from rob_box_dialog.owners import OWNERS
from rob_box_dialog.respond import ActionResult
from rob_box_dialog.session import Session, SessionSnapshot
from rob_box_dialog.tools_view import available_tools, groups_for
from rob_box_dialog.turn import Answer, TurnEngine, command_form, form_tools

HEARD = "робот зачитай битбокс кайфовый"  # так STT отдал реплику Шифу
CALL = {"tool": kn.CHIMERA_TOOL, "args": {"action": "call", "creature": "битбокс", "call": "качающий"}}
#: Ответ модели из живого хода (первые строки): рэп, в котором битбокс — буквы.
RAP = {"perform": {"kind": "rap", "backing": "none", "segments": [
    "Бум, тк, бум-бум, тк, пщщ, пщщ", "Бум, тк, бум-бум, тк, пщ, пщ, кайф",
    "Справа колёса шуршат, слева плата гудит", "Голосом рта бью по биту, как молоток"]}}


def _snap() -> SessionSnapshot:
    return SessionSnapshot(agent="personality", session_id="t", epoch=0, started_at=0.0, owners=OWNERS)


def _form(text: str, sing: str = ""):
    from rob_box_dialog.turn import _Turn

    return command_form(_Turn("t1", 0, text, VOICE, deadline=None), _snap(), sing=sing)


ASKED = [
    HEARD,
    "Робот, сделай битбокс",
    "давай битбокс",
    "Робот, битбокс!",
    "кексик битбокс давай",
    "покажи битбокс",
    "а ты умеешь битбокс",
    "можешь битбокс?",
    "спой битбокс",
    "включи битбокс",
    "робот побитбоксь",
    "битбоксни что-нибудь",
    "зачитай битбоксом быстрый",
    "хочу быстрый битбокс",
    "изобрази битбокс химерой",
    "сыграй химерой битбокс",
]


@pytest.mark.parametrize("text", ASKED)
def test_a_request_for_beatbox_is_recognised(text):
    assert kn.beatbox_asked(text), text
    assert kn.sing_family("", text=text) == "beatbox", text


NOT_ASKED = [
    "что такое битбокс",  # вопрос
    "робот что такое битбокс",  # вопросительное слово после вейка: вейк здесь не снят
    "как делать битбокс",
    "кто придумал битбокс",
    "расскажи про битбокс",  # тема разговора
    "расскажи историю битбокса",  # родительный падеж: говорят о нём, не просят его
    "хочу послушать историю битбокса",
    "зачитай рэп про битбокс",
    "зачитай рэп под битбокс",  # подложка: рэп читается как раньше
    "не надо битбокс",
    "хватит битбокса",
    "выключи битбокс",
    "робот без битбокса пожалуйста",
    "я вчера слушал битбокс на концерте",  # глагола просьбы нет, реплика длинная
    "зачитай рэп",
    "включи бит",
    "сделай бит потяжелее",
]


@pytest.mark.parametrize("text", NOT_ASKED)
def test_talk_about_beatbox_and_refusals_are_not_a_request(text):
    assert not kn.beatbox_asked(text), text
    assert kn.sing_family("", text=text) != "beatbox", text


def test_the_family_wins_on_an_empty_and_a_live_route_only():
    """«Спой битбокс» хост считает пением (``live:song``), «зачитай битбокс» — нет: клип должен звучать один и тот
    же. Генерацию и правку играющего семья не перебивает; «химер» рядом её не отменяет."""
    assert kn.sing_family("", text=HEARD) == "beatbox"
    assert kn.sing_family("live:song", text="спой битбокс") == "beatbox"
    assert kn.sing_family("live:rap", over_music=True, text="зачитай битбокс") == "beatbox"
    assert kn.sing_family("generate:song:V6", text="сгенерируй песню, давай битбокс") == "generate"
    assert kn.sing_family("edit:rap+faster", text="сделай битбокс") == "edit"
    assert kn.sing_family("", text="сыграй химерой битбокс") == "beatbox"
    # прежние семьи на месте
    assert kn.sing_family("live:rap", text="зачитай рэп под битбокс") == "live"
    assert kn.sing_family("live:song", text="спой химерой песню") == "chimera"
    assert kn.sing_family("", text="скажи химерой привет") == "chimera"
    assert kn.sing_family("", text="покажи химеру") == ""


def test_the_word_opens_the_sound_group():
    """Основа «битбокс» — в ``SOUND_STEMS``: группа ``sound`` открыта рядом с музыкой, которую открывает «бит»."""
    assert kn.BEATBOX_STEM in kn.SOUND_STEMS
    assert {"sound", "music"} <= set(groups_for(_snap(), HEARD))


def test_the_form_requires_the_chimera_clip_and_closes_performance_and_music():
    form = _form(HEARD)
    sing = form.sing_form
    assert form.sing == "" and sing is kn.SING_FORMS["beatbox"]
    assert sing.needs_tool == kn.CHIMERA_TOOL and sing.tool_actions == ("call",) and sing.perform_closed
    assert form.closed_tools() == ("generate_music", "request_music", "dj_set")
    assert kn.sing_kinds(form.sing, form.text) == ()

    command = form_schema(kn.command_schema("json"), form)
    assert "perform" not in command["properties"]  # выступления модель не видит
    assert "perform" not in command.get("required", [])

    schema = tool_schema(kn.CHIMERA_TOOL, form)
    assert schema["properties"]["action"]["enum"] == ["call"]
    assert schema["properties"]["creature"]["enum"] == [kn.BEATBOX_CREATURE]
    assert {"бутсы и кошки", "качающий", "быстрый"} <= set(schema["properties"]["call"]["enum"])
    assert set(schema["properties"]) == {"action", "creature", "call"}  # полей речи и пения в схеме нет


def test_the_slice_drops_music_orders_and_gets_the_chimera_tool():
    """Срез без формы — как в живом ходе: музыка есть, тула Химеры нет. Форма убирает заказ музыки и возвращает тул."""
    form = _form(HEARD)
    plain = [tool.name for tool in available_tools(_snap(), text=HEARD)]
    assert kn.CHIMERA_TOOL not in plain and "request_music" in plain
    offered = [tool.name for tool in form_tools(available_tools(_snap(), text=HEARD), form, "personality", OWNERS)]
    assert kn.CHIMERA_TOOL in offered
    assert not {"generate_music", "request_music", "dj_set"} & set(offered)


def test_the_validator_takes_the_clip_and_rejects_the_rap_of_letters():
    form = _form(HEARD)
    offered = [tool.name for tool in form_tools(available_tools(_snap(), text=HEARD), form, "personality", OWNERS)]
    assert isinstance(validate(parse({"actions": [CALL]}), offered, form=form), Command)

    rap = validate(parse(RAP), offered, form=form)  # живой ответ модели 12.12 08:21Z
    assert rap.reason == kn.VIOLATION_SING_ROUTE and "perform.kind=rap" in rap.detail and "beatbox" in rap.detail
    words = validate(parse({"speech": "Бум, тк, пщщ!"}), offered, form=form)
    assert words.reason == kn.VIOLATION_SING_ROUTE and kn.CHIMERA_TOOL in words.detail
    music = validate(parse({"actions": [{"tool": "request_music", "args": {"text": "битбокс"}}]}), offered, form=form)
    assert music.reason in (kn.VIOLATION_SING_ROUTE, "tool_not_available")
    animal = validate(parse({"actions": [{**CALL, "args": {**CALL["args"], "creature": "птица"}}]}), offered, form=form)
    assert not isinstance(animal, Command)  # существо вне перечня формы — не битбокс


#: Ответ модели из живых ходов 12.12.2026 12:29Z и 12:33Z (ядро 0.7.51) на «зачитай битбокс»: слова рядом с клипом.
ANNOUNCED = {"speech": "Сейчас будет битбокс, держись!", "actions": [CALL]}


def test_words_beside_the_clip_are_dropped_not_bounced_to_the_model():
    """До 0.7.52 такая команда была ``speech_with_actions``: второй вызов модели, 1,5 с тишины до клипа."""
    form = _form("робот зачитай битбокс")
    offered = [tool.name for tool in form_tools(available_tools(_snap(), text=HEARD), form, "personality", OWNERS)]
    cmd = validate(parse(ANNOUNCED), offered, form=form)
    assert isinstance(cmd, Command), cmd
    assert cmd.speech is None and "speech" in cmd.dropped
    assert [(a.tool, dict(a.args)) for a in cmd.actions] == [(kn.CHIMERA_TOOL, CALL["args"])]
    # одни слова без клипа — по-прежнему не ответ на просьбу о битбоксе: речь не отброшена, команда возвращена модели
    words = validate(parse({"speech": "Сейчас будет битбокс, держись!"}), offered, form=form)
    assert words.reason == kn.VIOLATION_SING_ROUTE and kn.CHIMERA_TOOL in words.detail


def test_words_beside_a_loud_action_outside_the_beatbox_form_are_still_a_violation():
    """Мутация: отбрасывать речь рядом с любым действием нельзя — вне формы без выступления слова рядом с громким
    действием по-прежнему нарушение (модель должна выбрать: сказать или сделать)."""
    plain = _form("Робот, включи музыку")
    assert plain.sing_form is None or not plain.sing_form.perform_closed
    offered = [tool.name for tool in available_tools(_snap(), text="Робот, включи музыку")]
    assert "request_music" in offered
    order = {"tool": "request_music", "args": {"intent": "melody", "text": "джаз", "engine": "synth"}}
    loud = validate(parse({"speech": "Включаю!", "actions": [order]}), offered, form=plain)
    assert not isinstance(loud, Command) and loud.reason == kn.VIOLATION_SPEECH_WITH_ACTIONS, loud
    # и рядом с клипом Химеры вне формы битбокса (звук животного по просьбе) правило прежнее
    free = _form("Робот, покажи химеру")
    assert free.sing_form is None or not free.sing_form.perform_closed
    roar = {"tool": kn.CHIMERA_TOOL, "args": {"action": "call", "creature": "птица"}}
    offered_free = [t.name for t in form_tools(available_tools(_snap(), text="Робот, покажи химеру"), free,
                                               "personality", OWNERS)]
    beside = validate(parse({"speech": "Слушай!", "actions": [roar]}), [*offered_free, kn.CHIMERA_TOOL], form=free)
    assert not isinstance(beside, Command), beside
    assert kn.VIOLATION_SPEECH_WITH_ACTIONS in [violation.reason for violation in beside.violations], beside
    # семья ``chimera`` («скажи химерой…») — форма пения с тулом, но выступление в ней не закрыто: правило прежнее
    spoken = _form("Робот, скажи химерой привет")
    assert spoken.sing_form is not None and spoken.sing_form.needs_tool == kn.CHIMERA_TOOL
    assert not spoken.sing_form.perform_closed
    say = {"tool": kn.CHIMERA_TOOL, "args": {"action": spoken.sing_form.tool_actions[0], "text": "привет"}}
    offered_say = [t.name for t in form_tools(available_tools(_snap(), text="Робот, скажи химерой привет"), spoken,
                                              "personality", OWNERS)]
    with_words = validate(parse({"speech": "Говорю!", "actions": [say]}), [*offered_say, kn.CHIMERA_TOOL], form=spoken)
    assert not isinstance(with_words, Command), with_words
    assert kn.VIOLATION_SPEECH_WITH_ACTIONS in [violation.reason for violation in with_words.violations], with_words


def test_other_forms_keep_their_performance_field():
    """Мутация: если ``perform_closed`` снять с семьи ``beatbox`` — красным станет тест выше; здесь — что остальные
    формы поле не потеряли и перечень существ вне формы прежний."""
    live = _form("Робот, спой песню", "live:song")
    assert "perform" in form_schema(kn.command_schema("json"), live)["properties"]
    # без выступления — только формы клипа Химеры: битбокс и голос существа (rob_box_project#5542)
    assert {name for name, form in kn.SING_FORMS.items() if form.perform_closed} == {"beatbox", "creature"}
    free = tool_schema(kn.CHIMERA_TOOL, _form("Робот, покажи химеру"))
    assert len(free["properties"]["creature"]["enum"]) > 1


class _Ports:
    def __init__(self, answers):
        self.answers, self.asked, self.forms = list(answers), [], []

    async def ask(self, messages, tools, timeout_s):
        self.asked.append([t.name for t in tools])
        self.forms.append(current_form())
        return self.answers.pop(0)

    async def execute(self, actions, snapshot, turn_id):
        return [
            ActionResult(
                f"{turn_id}/{n}", snapshot.epoch, snapshot.agent, a.tool, kn.TOOL_CLASSES[a.tool], "done", None, dict(a.args)
            )
            for n, a in enumerate(actions)
        ]

    def say(self, turn_id, epoch, text, voice=None, emotion=None):
        return "sp"

    def stage(self, *args, **kwargs):
        pass

    def cancel_speech(self, epoch, reason, boundary="as_requested"):
        pass

    def stop_perform(self, how):
        return False

    def intent(self, turn_id, epoch, kind):
        pass

    def perform(self, turn_id, epoch, perf, edit):
        return {"status": "pending"}


def test_the_whole_turn_offers_the_clip_tool_to_the_model():
    """Ход целиком с хостом пути пения, который на эту реплику отвечает пустым путём, как на роботе."""
    ports = _Ports([Answer(Command(actions=(ToolCall(kn.CHIMERA_TOOL, CALL["args"]),)))])
    engine = TurnEngine(Session("personality", owners=OWNERS), ports, system_prompt="Ты робот.",
                        sing=lambda text, recent, playing: "")
    asyncio.run(engine.run(Addressed(HEARD, VOICE)))
    form = ports.forms[-1]
    assert form.sing == "" and form.sing_form is kn.SING_FORMS["beatbox"]
    assert kn.CHIMERA_TOOL in ports.asked[-1]
    assert not {"generate_music", "request_music", "dj_set"} & set(ports.asked[-1])
