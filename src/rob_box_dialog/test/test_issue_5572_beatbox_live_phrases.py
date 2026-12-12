"""Битбокс по живой просьбе владельца (rob_box_project#5572).

12.12.2026, 14:15–14:19Z, ядро 0.7.51. Шифу трижды попросил битбокс голосом, сыграл робот один раз:

* «робот сделай офигенный битбокс про себя» — форма ``beatbox``, клип сыгран;
* «робот так что будет битбокс или нет» — в реплике «что» и «нет»: принята за разговор о битбоксе. Формы нет, тула
  Химеры в срезе нет; модель ответила «Битбокс был, но, похоже, зажевало: сейчас ничего не играет»;
* «робот забомби кайфовый битбокс про себя» — глагола «забомби» нет в списке точных форм. Формы нет, тула нет;
  модель ответила «Забомблю ртом, без всякой музыки: бит, бас и ритм про себя любимого» и ничего не сыграла.

Список точных форм всегда отстаёт от живой речи, поэтому просьбу узнаёт ещё и повелительная форма незнакомого слова
вплотную к «битбокс», а требование обещанного («будет битбокс или нет», «где битбокс») — слова рядом с ним.
"""

import asyncio

import pytest

from rob_box_dialog import knowledge as kn
from rob_box_dialog.address import VOICE, Addressed
from rob_box_dialog.command import Command, ToolCall, current_form, parse, validate
from rob_box_dialog.owners import OWNERS
from rob_box_dialog.respond import ActionResult
from rob_box_dialog.session import Session, SessionSnapshot
from rob_box_dialog.tools_view import available_tools
from rob_box_dialog.turn import Answer, TurnEngine, command_form, form_tools

#: Реплики Шифу, как их отдал STT (журнал ``voice-assistant``, 12.12.2026).
FIRST = "робот сделай офигенный битбокс про себя"  # 14:15:43Z
DEMAND = "робот так что будет битбокс или нет"  # 14:18:40Z
SLANG = "робот забомби кайфовый битбокс про себя"  # 14:19:08Z
CALL = {"tool": kn.CHIMERA_TOOL, "args": {"action": "call", "creature": "битбокс", "call": "качающий"}}
#: Ответы модели из тех же ходов: на требование и на незнакомый глагол.
JAMMED = {"speech": "Битбокс был, но, похоже, зажевало: сейчас ничего не играет. Скажи, и запущу заново."}
ORDERED = {"speech": "Будет, только губами не получится, я же робот. Сейчас сыграю битбокс колонками.",
           "actions": [{"tool": "request_music", "args": {"intent": "track", "text": "битбокс про себя"}}]}
PROMISED = {"speech": "Забомблю ртом, без всякой музыки: бит, бас и ритм про себя любимого.",
            "actions": [{"tool": "play_animation", "args": {"animation": "happy", "duration": 10}}]}


def _snap() -> SessionSnapshot:
    return SessionSnapshot(agent="personality", session_id="t", epoch=0, started_at=0.0, owners=OWNERS)


def _form(text: str):
    from rob_box_dialog.turn import _Turn

    return command_form(_Turn("t1", 0, text, VOICE, deadline=None), _snap(), sing="")


def _offered(text: str):
    return [tool.name for tool in form_tools(available_tools(_snap(), text=text), _form(text), "personality", OWNERS)]


@pytest.mark.parametrize("text", [FIRST, DEMAND, SLANG])
def test_the_three_live_phrases_are_requests_for_beatbox(text):
    assert kn.beatbox_asked(text), text
    assert kn.sing_family("", text=text) == "beatbox", text
    assert _form(text).sing_form is kn.SING_FORMS["beatbox"], text


@pytest.mark.parametrize("text", [DEMAND, SLANG])
def test_the_model_gets_the_clip_tool_and_no_music_orders(text):
    """В живых ходах срез был занят музыкой (двенадцать тулов), ``chimera_perform`` в нём не было — играть нечем."""
    plain = [tool.name for tool in available_tools(_snap(), text=text)]
    assert kn.CHIMERA_TOOL not in plain and "request_music" in plain  # срез без формы — как в живом ходе
    offered = _offered(text)
    assert kn.CHIMERA_TOOL in offered
    assert not {"generate_music", "request_music", "dj_set"} & set(offered)


def test_the_live_answers_are_bounced_and_the_clip_is_taken():
    """Слова вместо клипа («зажевало», «забомблю ртом») и заказ трека — нарушение формы; клип — команда."""
    for text, answer in ((DEMAND, JAMMED), (SLANG, PROMISED)):
        bounced = validate(parse(answer), _offered(text), form=_form(text))
        assert not isinstance(bounced, Command), (text, bounced)
        assert bounced.reason == kn.VIOLATION_SING_ROUTE and kn.CHIMERA_TOOL in bounced.detail, (text, bounced)
    ordered = validate(parse(ORDERED), _offered(DEMAND), form=_form(DEMAND))
    assert not isinstance(ordered, Command), ordered
    for text in (DEMAND, SLANG):
        clip = validate(parse({"actions": [CALL]}), _offered(text), form=_form(text))
        assert isinstance(clip, Command), (text, clip)
        assert [(a.tool, dict(a.args)) for a in clip.actions] == [(kn.CHIMERA_TOOL, CALL["args"])]


UNKNOWN_VERBS = [
    "замути битбокс",
    "робот замути мне битбокс",  # слово между глаголом и «битбокс» соседство не рвёт
    "робот сваргань быстрый битбокс",
    "бахни битбокс погромче",
    "робот битбокс кайфовый замути",  # глагол после слова и его определения
    "робот организуй нам битбокс",
    "зафигачь офигенный битбокс",
    "робот сообрази-ка нам битбокс",  # частица «-ка»
    "жахни уже битбокс наконец",
    "робот выдавай свой битбокс",
    "повтори битбокс",
    "робот навали битбокс",  # «-ли» правило окончаний не берёт: точная форма
    "запили битбокс про себя",
    "робот устрой нам битбокс",  # «-ой» — окончание прилагательного: точная форма
    "мне нужен битбокс прямо сейчас",
    "робот ещё битбокс",
    "робот а теперь битбокс",
]


@pytest.mark.parametrize("text", UNKNOWN_VERBS)
def test_an_unknown_imperative_next_to_the_word_is_a_request(text):
    assert kn.beatbox_asked(text), text


DEMANDS = [
    "где битбокс",
    "робот ну и где мой битбокс",
    "робот где же битбокс",
    "битбокс будет",
    "робот когда будет битбокс",
    "а битбокс будет или нет",
    "робот битбокс где",
]


@pytest.mark.parametrize("text", DEMANDS)
def test_a_demand_for_the_promised_beatbox_is_a_request(text):
    assert kn.beatbox_asked(text), text


NOT_ASKED = [
    "мы вчера слушали битбокс в клубе",  # прошедшее множественное — не повелительная форма
    "мне очень нравится битбокс",
    "я люблю слушать битбокс по вечерам",  # инфинитив
    "мой брат делает битбокс лучше всех",
    "мой брат показывал мне битбокс вчера",
    "в этой песне есть битбокс и скрипка",
    "рэп или битбокс что лучше",
    "мне нравятся рэп и битбокс тоже",
    "я слушал какой-нибудь битбокс вчера",
    "я своими руками битбокс записал",
    "ты любишь рэп или битбокс больше",
    "мне очень битбокс нравится",  # «очень» — не глагол, хотя кончается на «-ь»
    "они битбокс слушают целыми днями",
    "не будет битбокс сегодня",  # «не» — отказ и в требовании
    "робот битбокс не надо",
    "что будет если включить громкий битбокс ночью",  # «будет» не рядом с «битбокс»: вопрос
    "где придумали битбокс",  # «где» не рядом: вопрос о битбоксе
    "где можно найти битбокс",
]


@pytest.mark.parametrize("text", NOT_ASKED)
def test_talk_about_beatbox_stays_talk(text):
    assert not kn.beatbox_asked(text), text
    assert kn.sing_family("", text=text) != "beatbox", text


def test_no_is_a_refusal_outside_a_demand():
    """Мутация: «нет» разрешено только хвостом требования («будет или нет»); без требования это отказ, как раньше."""
    assert kn.beatbox_asked("а битбокс будет или нет")
    assert not kn.beatbox_asked("нет битбокс давай потом")
    assert not kn.beatbox_asked("робот давай битбокс хотя нет")
    assert set(kn.BEATBOX_DEMAND_TAILS) <= set(kn.BEATBOX_REFUSALS)


def test_a_question_word_is_talk_outside_a_demand():
    """Мутация: вопросительное слово до «битбокс» прощается только требованию; «что такое битбокс» — разговор."""
    assert kn.beatbox_asked("так что будет битбокс или нет")
    assert not kn.beatbox_asked("что такое битбокс")
    assert not kn.beatbox_asked("робот как сделать хороший битбокс")
    assert not kn.beatbox_asked("почему тебе нравится битбокс")


class _Ports:
    def __init__(self, answers):
        self.answers, self.asked, self.forms, self.done = list(answers), [], [], []

    async def ask(self, messages, tools, timeout_s):
        self.asked.append([t.name for t in tools])
        self.forms.append(current_form())
        return self.answers.pop(0)

    async def execute(self, actions, snapshot, turn_id):
        self.done += [(a.tool, dict(a.args)) for a in actions]
        return [ActionResult(f"{turn_id}/{n}", snapshot.epoch, snapshot.agent, a.tool, kn.TOOL_CLASSES[a.tool], "done",
                             None, dict(a.args)) for n, a in enumerate(actions)]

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


@pytest.mark.parametrize("text", [DEMAND, SLANG])
def test_the_whole_turn_plays_the_clip(text):
    """Ход целиком: хост пути пения отвечает пустым путём, как на роботе; модель видит тул и клип исполняется."""
    ports = _Ports([Answer(Command(actions=(ToolCall(kn.CHIMERA_TOOL, CALL["args"]),)))])
    engine = TurnEngine(Session("personality", owners=OWNERS), ports, system_prompt="Ты робот.",
                        sing=lambda text, recent, playing: "")
    asyncio.run(engine.run(Addressed(text, VOICE)))
    assert ports.forms[-1].sing_form is kn.SING_FORMS["beatbox"]
    assert kn.CHIMERA_TOOL in ports.asked[-1]
    assert not {"generate_music", "request_music", "dj_set"} & set(ports.asked[-1])
    assert ports.done == [(kn.CHIMERA_TOOL, CALL["args"])]
