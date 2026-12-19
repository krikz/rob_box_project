"""Музыку заказывают без слова о музыке: срез хода открывает её группу, а обещание без тула видно валидатору
(rob_box_project#5485).

Живой сеанс на роботе 11.12.2026 (голосовой стек, DeepSeek). Реплики человека - дословно из STT, ответы модели -
дословно из лога ``voice-assistant``:

- «Робот, врубай токкату баха на органе на синтезаторе» → срез хода ``tools(10)`` без единого тула музыки, ответ
  ``{"speech": "Токкату Баха на органе врубаю."}``, строка ``verdict=speech actions=[]`` - слова прозвучали, музыки нет;
- «Робот, давай вагнера полет волкирий ебанем на синтезаторе» → тот же срез, «Валькирии на синтезаторе — погнали.
  Включаю.» - и тишина.

Две причины в знании: (1) глагол «врубай» и инструмент называют музыку, а в словах группы их не было; (2) обещание
рядом с инструментом вместо слова «музыка» валидатор обещанием не считал. Третья - в мосте: модель обещала то, чего в
срезе не видела (``rob_box_dialog_host/test/test_music_promise_widen_5485.py``).
"""

import ast
from pathlib import Path

import pytest

from rob_box_dialog import knowledge as kn
from rob_box_dialog.command import Invalid, explain, parse, validate
from rob_box_dialog.session import Session
from rob_box_dialog.tools_view import groups_for
from rob_box_dialog.words import music_promises

HEARD_TOCCATA = "Робот, врубай токкату баха на органе на синтезаторе"
HEARD_WAGNER = "Робот, давай вагнера полет волкирий ебанем на синтезаторе"
SAID_TOCCATA = "Токкату Баха на органе врубаю."
SAID_WAGNER = "Валькирии на синтезаторе — погнали. Включаю."
#: Срез тех двух ходов (``tools(10)`` в логе, без самого ``command``): ни одного тула музыки
SLICE_OF_THE_SESSION = ("memory_save", "memory_search", "get_current_time", "search_web", "play_animation",
                        "get_robot_status", "get_battery_level", "get_perception_context", "listen_for_response")
_MUSIC_KNOWLEDGE = Path(__file__).resolve().parents[2] / "rob_box_music" / "rob_box_music" / "knowledge.py"


def _groups(text: str) -> tuple:
    return groups_for(Session("personality").snapshot, text, agent="personality")


# ---------------------------------------------------------------------------------------------------------------
# срез: какие слова человека открывают группу музыки
# ---------------------------------------------------------------------------------------------------------------


@pytest.mark.parametrize("text", [
    HEARD_TOCCATA,
    HEARD_WAGNER,
    "врубай токкату баха на органе",          # те же просьбы без слова движка
    "давай вагнера полет волкирий ебанем",
    "баха на органе, пожалуйста",             # один инструмент, без глагола
    "что-нибудь на гитаре",
    "вруби что-нибудь бодрое",                # один глагол
])
def test_a_request_without_the_word_music_opens_the_music_group(text):
    assert "music" in _groups(text)


@pytest.mark.parametrize("text", [
    "организуй встречу на завтра",            # «организуй» - не «орган»
    "органично получилось",
    "сколько органов чувств у человека",      # множественное число - не инструмент, на котором играют
    "расскажи про синтез речи",               # «синтез» - не «синт»
    "ты ебанутый что ли",                     # ругательство без просьбы включить
])
def test_lookalike_words_do_not_open_the_music_group(text):
    assert "music" not in _groups(text)


def test_the_new_verbs_are_weak_like_the_old_ones():
    """«Вруби» - общий глагол, как «включи»: группа музыки по нему одному уступает группе, названной прямо."""
    assert _groups("вруби голос надежного мужика") == _groups("включи голос надежного мужика") == ("voice", "music")
    assert set(kn.TOOL_GROUPS["music"].weak) == set(kn.MUSIC_WEAK_VERB_STEMS) >= {"включи", "поставь"}


def test_the_instrument_words_are_the_instruments_the_music_package_plays():
    """Слова инструментов у диалога свои (пакет от ``rob_box_music`` не зависит) - сверяются с его таблицами: основы
    ``INSTRUMENTS``, слова движка ``MUSIC_ENGINES`` и падежи из ``INSTRUMENT_ENDINGS``."""
    stems, endings, engine_words = _music_tables()
    assert set(stems) <= set(kn.MUSIC_INSTRUMENT_STEMS)
    assert set(kn.MUSIC_INSTRUMENT_ENDINGS) <= set(endings)
    assert set(engine_words) <= set(kn.MUSIC_INSTRUMENT_FORMS)
    assert set(kn.MUSIC_INSTRUMENT_FORMS) <= set(kn.TOOL_GROUPS["music"].forms)
    assert all(word == word.lower() and "ё" not in word and " " not in word for word in kn.MUSIC_INSTRUMENT_FORMS)


def _music_tables() -> tuple:
    """Основы ``INSTRUMENTS``, ``INSTRUMENT_ENDINGS`` и однословные слова движка ``MUSIC_ENGINES`` из файла знания
    музыки (разбор текста, без импорта пакета: как ``test_issue_5025_chimera_say_play_schema``)."""
    found: dict = {}
    for node in ast.walk(ast.parse(_MUSIC_KNOWLEDGE.read_text(encoding="utf-8"))):
        name = getattr(getattr(node, "target", None), "id", "")
        if isinstance(node, ast.AnnAssign) and name in ("INSTRUMENTS", "INSTRUMENT_ENDINGS", "MUSIC_ENGINES"):
            found[name] = node.value
    stems = [stem for call in found["INSTRUMENTS"].values for stem in ast.literal_eval(call.args[0])]
    endings = ast.literal_eval(found["INSTRUMENT_ENDINGS"])
    words = [ast.literal_eval(key) for engine in found["MUSIC_ENGINES"].values for keyword in engine.keywords
             if keyword.arg == "name_words" for key in keyword.value.keys]
    return stems, endings, [word.split()[-1] for word in words]


# ---------------------------------------------------------------------------------------------------------------
# обещание: «врубаю» рядом с инструментом - обещание музыки
# ---------------------------------------------------------------------------------------------------------------


@pytest.mark.parametrize("text", [
    SAID_TOCCATA,
    SAID_WAGNER,
    "Сыграю на гитаре что-нибудь тихое.",
    "Сейчас врублю музыку.",
])
def test_a_promise_next_to_an_instrument_is_a_promise_to_start_music(text):
    assert music_promises(text) == ("start",)


@pytest.mark.parametrize("text", [
    "Играю роль строгого учителя.",
    "Да, играю на синтезаторе с рождения.",   # умение, не обещание: «играю» в таблице обещаний нет
    "Организую встречу на завтра.",
    "Органайзер включу, если попросишь.",     # «органа…» - не орган
    "Органы чувств включаю на полную.",
    "Синтез речи включаю заново.",            # «синте…» - не синтезатор
    "Включаю свет.",
    "Включаю.",                               # без предмета обещание не про музыку
])
def test_other_phrases_with_the_same_words_are_not_promises(text):
    assert music_promises(text) == ()


@pytest.mark.parametrize("said", [SAID_TOCCATA, SAID_WAGNER])
def test_the_answers_of_the_session_are_violations_that_name_the_tools_that_keep_the_promise(said):
    """Нарушение несёт тулы, что сдержали бы обещание (``allowed``): по ним мост открывает группу, если в срезе хода
    их не было, а модель на повторе видит перечень."""
    result = validate(parse({"speech": said}), SLICE_OF_THE_SESSION)
    assert isinstance(result, Invalid) and result.reason == kn.VIOLATION_MUSIC_PROMISE
    (violation,) = result.all
    assert violation.allowed == kn.MUSIC_PROMISES["start"].tools and "request_music" in violation.allowed
    assert "request_music" in explain(result)


def test_the_promise_with_its_tool_is_kept():
    call = {"tool": "request_music", "args": {"intent": "melody", "text": HEARD_TOCCATA, "engine": "synth"}}
    result = validate(parse({"speech": SAID_TOCCATA, "actions": [call]}), (*SLICE_OF_THE_SESSION, "request_music"))
    assert kn.VIOLATION_MUSIC_PROMISE not in {v.reason for v in getattr(result, "all", ())}
