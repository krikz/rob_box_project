"""Вопрос об умениях — рассказ, а не обещание (rob_box_project#5538).

Живой ход 12.12.2026 09:46Z (ядро 0.7.49): «Робот, расскажи в трёх предложениях, что ты умеешь». Модель трижды
ответила рассказом об умениях, валидатор трижды отбил его как обещание без тула (``music_promise``,
``search_promise``, ``music_promise``), повторы кончились, и код сказал «Сейчас музыка не играет».

Признак — в реплике человека (``tools_view.abilities_asked``), не в словах ответа: в таком ходе гарды обещаний
музыки, голоса и поиска речь не судят. На просьбу сделать («включи музыку») те же слова остаются обещанием.
"""

import pytest

from rob_box_dialog import knowledge as kn
from rob_box_dialog.address import VOICE
from rob_box_dialog.command import Command, Form, parse, validate
from rob_box_dialog.owners import OWNERS
from rob_box_dialog.session import SessionSnapshot
from rob_box_dialog.tools_view import abilities_asked, available_tools
from rob_box_dialog.turn import command_form, sing_label

HEARD = "Робот, расскажи в трёх предложениях, что ты умеешь"
#: Ответы модели из живого хода — до места, где лог их обрезал.
ANSWERS = [
    ("Я РОББОКС: могу рассказать время, погоду и новости, найти ответ в интернете или в программе мероприятия. "
     "Ещё я включаю музыку, показываю эмоции и анимации на своей матрице, танцую.", kn.VIOLATION_MUSIC_PROMISE),
    ("Я могу ставить музыку, диджей-сеты и генерации, включая мелодии по названию. Ещё ищу информацию в интернете, "
     "отвечаю по программе мероприятия и подсказываю время.", kn.VIOLATION_SEARCH_PROMISE),
    ("Я ставлю музыку, диджей-сеты и мелодии по названию.", kn.VIOLATION_MUSIC_PROMISE),
]


def _snap() -> SessionSnapshot:
    return SessionSnapshot(agent="personality", session_id="t", epoch=0, started_at=0.0, owners=OWNERS)


def _form(text: str) -> Form:
    from rob_box_dialog.turn import _Turn

    return command_form(_Turn("t1", 0, text, VOICE, deadline=None), _snap())


def _tools(text: str):
    return [tool.name for tool in available_tools(_snap(), text=text)]


ASKED = [
    HEARD,
    "что ты умеешь",
    "робот что ты можешь",
    "а что ты ещё умеешь делать",
    "чем ты можешь помочь",
    "на что ты способен",
    "скажи что умеешь",
    "расскажи о своих возможностях",
    "какие у тебя функции",
    "перечисли свои умения",
    "робот какие у тебя есть навыки",
]


@pytest.mark.parametrize("text", ASKED)
def test_a_question_about_abilities_is_recognised(text):
    assert abilities_asked(text), text
    assert _form(text).abilities, text


NOT_ASKED = [
    "ты можешь включить музыку",  # просьба: вопросительного слова перед глаголом нет
    "можешь найти рецепт борща",
    "включи музыку",
    "покажи свои возможности",  # показать делом: обещания судятся как обычно
    "что играет",
    "что ты сейчас делаешь",
    "ты умеешь петь",  # ответ «умею, сейчас спою» должен кончиться пением
    "у тебя есть функция будильника",  # ни просьбы рассказать, ни вопросительного слова
    "расскажи анекдот",
]


@pytest.mark.parametrize("text", NOT_ASKED)
def test_requests_and_other_questions_are_not_abilities(text):
    assert not abilities_asked(text), text
    assert not _form(text).abilities, text


@pytest.mark.parametrize("speech, violation", ANSWERS)
def test_the_live_answers_are_valid_on_the_abilities_question(speech, violation):
    form = _form(HEARD)
    assert form.abilities
    assert isinstance(validate(parse({"speech": speech}), _tools(HEARD), form=form), Command), speech


@pytest.mark.parametrize("speech, violation", ANSWERS)
def test_the_same_words_stay_a_promise_on_a_request(speech, violation):
    """Мутация: без признака в форме ответы краснеют теми же нарушениями, что на роботе."""
    request = "Робот, включи что-нибудь"
    form = _form(request)
    assert not form.abilities
    rejected = validate(parse({"speech": speech}), _tools(request), form=form)
    assert not isinstance(rejected, Command) and rejected.reason == violation, (speech, rejected)


def test_a_real_promise_in_an_abilities_answer_is_the_price_of_the_rule():
    """Что правило отпускает сознательно: обещание в ответе на вопрос об умениях не судится. Действия при этом
    по-прежнему проверяются — тул вне среза остаётся нарушением."""
    form = _form(HEARD)
    said = validate(parse({"speech": "Умею многое. Сейчас включу музыку."}), _tools(HEARD), form=form)
    assert isinstance(said, Command)
    unknown = {"speech": "Вот.", "actions": [{"tool": "no_such_tool", "args": {}}]}
    assert not isinstance(validate(parse(unknown), _tools(HEARD), form=form), Command)


def test_the_form_log_names_the_family_of_an_empty_route():
    """Строка лога формы: у пустого пути видно семью (rob_box_project#5492: битбокс идёт без пути пения)."""
    assert sing_label(_form("робот зачитай битбокс кайфовый")) == "семья:beatbox"
    assert sing_label(_form("скажи химерой привет")) == "семья:chimera"
    assert sing_label(_form(HEARD)) == "-"
    assert sing_label(Form(sing="live:rap")) == "live:rap"
