"""Голос существа Химеры — форма хода ``creature`` (rob_box_project#5542).

Живой ход 12.12.2026 08:15Z: «робот зачитай что нибудь аллигатором» — модель ответила ``perform{kind: rap, backing:
beat}`` про аллигатора, само существо не прозвучало. Слово Шифу 13.12: «чтобы она порычала прикольно аллигатором или
птицей, она же умеет, пусть просто попытается … не надо от этого какой-то точности».

Форма решает структурой (ADR-0148), как у битбокса: просьба голосом существа — семья ``creature``; тул Химеры
обязателен, действие — ``call``, в перечнях остаются названное существо и его вызовы, выступления в схеме нет, заказ
музыки закрыт.
"""

import pytest

from rob_box_dialog import knowledge as kn
from rob_box_dialog.address import VOICE
from rob_box_dialog.command import Command, form_schema, parse, tool_schema, validate
from rob_box_dialog.owners import OWNERS
from rob_box_dialog.session import SessionSnapshot
from rob_box_dialog.tools_view import available_tools
from rob_box_dialog.turn import command_form, form_tools, sing_label

HEARD = "робот зачитай что нибудь аллигатором"  # так STT отдал реплику Шифу
CALL = {"tool": kn.CHIMERA_TOOL, "args": {"action": "call", "creature": "аллигатор", "call": "рык"}}
#: Ответ модели из живого хода: рэп про аллигатора под бит.
RAP = {"perform": {"kind": "rap", "backing": "beat", "segments": [
    "Аллигатор в камышах, зубы в два ряда,", "Он не слушает рэп, он жуёт провода.",
    "Я качу по берегу, фары горят,", "Аллигатор смотрит, будто тоже рад."]}}


def _snap() -> SessionSnapshot:
    return SessionSnapshot(agent="personality", session_id="t", epoch=0, started_at=0.0, owners=OWNERS)


def _form(text: str, sing: str = ""):
    from rob_box_dialog.turn import _Turn

    return command_form(_Turn("t1", 0, text, VOICE, deadline=None), _snap(), sing=sing)


def _offered(text: str, form):
    return [tool.name for tool in form_tools(available_tools(_snap(), text=text), form, "personality", OWNERS)]


ASKED = [
    (HEARD, "аллигатор"),
    ("Робот, скажи что-нибудь птицей", "птица"),
    ("спой слоном", "слон"),
    ("робот говори химера аллигатор", "аллигатор"),  # живой ход 12.12 08:16Z: рык тогда прозвучал
    ("химера аллигатор", "аллигатор"),
    ("изобрази птицу", "птица"),
    ("изобрази птицу химерой", "птица"),
    ("изобрази большого злого аллигатора", "аллигатор"),
    ("покажи слона", "слон"),
    ("скажи как аллигатор", "аллигатор"),
    ("робот порычи как аллигатор", "аллигатор"),
    ("пой как птица", "птица"),
    ("порычи крокодилом", "аллигатор"),
    ("порычи что нибудь аллигатором", "аллигатор"),
    ("голосом аллигатора скажи привет", "аллигатор"),
    ("включи звук птицы", "птица"),
    ("как говорит слон", "слон"),
    ("робот а как кричит тюлень", "тюлень"),
    ("покажи как рычит аллигатор", "аллигатор"),
    ("Робот, аллигатором!", "аллигатор"),
    ("скажи привет маленькой птичкой", "птица"),
    ("зачитай рэп слоником", "слон"),
]


@pytest.mark.parametrize("text, creature", ASKED)
def test_a_request_in_a_creature_voice_is_recognised(text, creature):
    assert kn.creature_asked(text) == creature, text
    assert kn.sing_family("", text=text) == "creature", text


NOT_ASKED = [
    "расскажи про аллигатора",  # тема разговора
    "расскажи про химеру и аллигатора",
    "зачитай рэп про аллигатора",
    "спой песню про слона",
    "расскажи сказку о птичке",
    "расскажи басню слон и моська",
    "что ест слон",  # вопрос
    "скажи что ест слон",
    "какие птицы живут в лесу",
    "расскажи как живет слон",
    "как зовут слона",
    "что случилось с тюленем",
    "робот ты видел птицу в окне",  # глагола просьбы рядом нет
    "мой сын был слоном на утреннике",  # сказуемое, а не голос
    "ты как слон",
    "слон большой",
    "не надо аллигатором",  # отказ
    "хватит птицей",
    "скажи аллигатором или птицей",  # два существа: код молча не выбирает
    "зачитай рэп",
    "робот послушай птицеферма закрылась",  # основа похожа, формы нет
    "включи птичку",  # название песни: заказ музыки остаётся открыт
    "сыграй слона",
    "спой птичку",
    "поставь песню птица",
]


@pytest.mark.parametrize("text", NOT_ASKED)
def test_talk_about_a_creature_is_not_a_request_for_its_voice(text):
    assert kn.creature_asked(text) == "", text
    assert kn.sing_family("", text=text) != "creature", text


def test_the_family_wins_on_an_empty_and_a_live_route_and_beatbox_goes_first():
    assert kn.sing_family("", text=HEARD) == "creature"
    assert kn.sing_family("live:song", text="спой слоном") == "creature"
    assert kn.sing_family("live:rap", over_music=True, text="зачитай рэп аллигатором") == "creature"
    assert kn.sing_family("generate:song:V6", text="сгенерируй песню и спой слоном") == "generate"
    assert kn.sing_family("edit:rap+faster", text="скажи птицей") == "edit"
    assert kn.sing_family("", text="зачитай битбокс аллигатором") == "beatbox"
    # прежние семьи на месте
    assert kn.sing_family("live:rap", text="зачитай рэп про аллигатора") == "live"
    assert kn.sing_family("live:song", text="спой химерой песню") == "chimera"
    assert kn.sing_family("", text="скажи химерой привет") == "chimera"
    assert kn.sing_family("", text="расскажи про слона") == ""


def test_the_form_narrows_the_tool_to_the_named_creature_and_closes_performance_and_music():
    form = _form(HEARD)
    sing = form.sing_form
    assert form.sing == "" and sing_label(form) == "семья:creature"
    assert sing.needs_tool == kn.CHIMERA_TOOL and sing.tool_actions == ("call",) and sing.perform_closed
    assert dict(sing.tool_values) == {"creature": ("аллигатор",), "call": ("рык",)}
    assert form.closed_tools() == ("generate_music", "request_music", "dj_set")
    assert kn.sing_kinds(form.sing, form.text) == ()

    command = form_schema(kn.command_schema("json"), form)
    assert "perform" not in command["properties"]  # выступления модель не видит

    schema = tool_schema(kn.CHIMERA_TOOL, form)
    assert schema["properties"]["action"]["enum"] == ["call"]
    assert schema["properties"]["creature"]["enum"] == ["аллигатор"]
    assert schema["properties"]["call"]["enum"] == ["рык"]
    assert set(schema["properties"]) == {"action", "creature", "call"}

    bird = tool_schema(kn.CHIMERA_TOOL, _form("скажи что-нибудь птицей"))
    assert bird["properties"]["creature"]["enum"] == ["птица"]
    assert bird["properties"]["call"]["enum"] == ["щебет", "жужжание"]


def test_the_static_form_carries_no_creature_and_other_forms_are_untouched():
    assert kn.SING_FORMS["creature"].tool_values == ()
    assert kn.creature_form("аллигатор").tool_values == (("creature", ("аллигатор",)), ("call", ("рык",)))
    assert kn.creature_form("дракон") is kn.SING_FORMS["creature"]  # существа нет в поставке: перечни не выдумываются
    assert _form("робот зачитай битбокс").sing_form is kn.SING_FORMS["beatbox"]
    assert _form("расскажи про аллигатора").sing_form is None
    assert set(kn.CREATURE_CALLS) == set(kn.CREATURE_FORMS)
    assert kn.BEATBOX_CREATURE not in kn.CREATURE_CALLS


def test_the_slice_gets_the_chimera_tool_and_loses_music_orders():
    form = _form(HEARD)
    plain = [tool.name for tool in available_tools(_snap(), text=HEARD)]
    assert kn.CHIMERA_TOOL not in plain  # как в живом ходе: тула Химеры в срезе не было
    offered = _offered(HEARD, form)
    assert kn.CHIMERA_TOOL in offered
    assert not {"generate_music", "request_music", "dj_set"} & set(offered)


def test_the_validator_takes_the_growl_and_rejects_the_rap_about_the_alligator():
    form = _form(HEARD)
    offered = _offered(HEARD, form)
    assert isinstance(validate(parse({"actions": [CALL]}), offered, form=form), Command)

    rap = validate(parse(RAP), offered, form=form)  # живой ответ модели 12.12 08:15Z
    assert rap.reason == kn.VIOLATION_SING_ROUTE and "perform.kind=rap" in rap.detail and "creature" in rap.detail
    words = validate(parse({"speech": "Р-р-р, я аллигатор!"}), offered, form=form)
    assert words.reason == kn.VIOLATION_SING_ROUTE and kn.CHIMERA_TOOL in words.detail
    bird = validate(parse({"actions": [{**CALL, "args": {**CALL["args"], "creature": "птица"}}]}), offered, form=form)
    assert not isinstance(bird, Command)  # просили аллигатора
    squeak = validate(parse({"actions": [{**CALL, "args": {**CALL["args"], "call": "писк"}}]}), offered, form=form)
    assert not isinstance(squeak, Command)  # писка у аллигатора нет


def test_words_beside_the_growl_are_dropped_not_bounced_to_the_model():
    form = _form(HEARD)
    cmd = validate(parse({"speech": "Сейчас порычу!", "actions": [CALL]}), _offered(HEARD, form), form=form)
    assert isinstance(cmd, Command), cmd
    assert cmd.speech is None and "speech" in cmd.dropped
    assert [(a.tool, dict(a.args)) for a in cmd.actions] == [(kn.CHIMERA_TOOL, CALL["args"])]
