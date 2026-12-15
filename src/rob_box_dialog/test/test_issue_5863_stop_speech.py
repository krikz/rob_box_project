"""Слова модели рядом со стопом поездки отбрасываются, второго вызова модели нет (rob_box_project#5863).

Стенд этажа 15.12.2026 11:20–11:21Z (ядро 0.7.71): робот едет к «деканату», человек говорит слово отмены.
«Робот, подожди» - модель ответила одним ``stop_navigation``, стоп ушёл через 0,93 с. «Робот, тормози» и «Робот, отбой,
не надо никуда ехать» - модель положила рядом со стопом свои слова (``LIVE_BRAKE``, ``LIVE_CANCEL``), валидатор отбил
``speech_with_actions``, мост позвал модель второй раз, и стоп ушёл через 1,99 и 1,90 с - всё это время робот ехал.
Слова модели всё равно не звучали: «Останавливаюсь.» говорит код по исходу стопа.
"""

from types import SimpleNamespace

from rob_box_core.tool_catalog import TOOL_CATALOG
from rob_box_dialog import knowledge as kn
from rob_box_dialog.command import Command, Invalid, parse, validate

ALL = [t.name for t in TOOL_CATALOG]
#: Первые ответы модели в журнале стенда (``verdict=invalid:speech_with_actions``).
LIVE_BRAKE = '{"speech": "Останавливаюсь, никуда не еду.", "actions": [{"tool": "stop_navigation"}]}'
LIVE_CANCEL = '{"speech": "Отбой, останавливаюсь.", "actions": [{"tool": "stop_navigation"}]}'


def _valid(raw, session=None):
    checked = validate(parse(raw), ALL, session)
    assert isinstance(checked, Command), checked
    return checked


def test_live_brake_answer_is_a_stop_without_words():
    checked = _valid(LIVE_BRAKE)
    assert [a.tool for a in checked.actions] == [kn.STOP_TOOL]
    assert checked.speech is None and "speech" in checked.dropped


def test_live_cancel_answer_is_a_stop_without_words():
    checked = _valid(LIVE_CANCEL)
    assert [a.tool for a in checked.actions] == [kn.STOP_TOOL] and checked.speech is None


def test_a_stop_without_words_is_untouched():
    checked = _valid('{"actions": [{"tool": "stop_navigation"}]}')
    assert checked.speech is None and "speech" not in checked.dropped


def test_words_beside_a_stop_and_another_action_are_judged_as_before():
    """Рядом со стопом есть ещё действие - правило не трогает речь, её судит ``speech_with_actions``."""
    raw = ('{"speech": "Останавливаюсь и включаю музыку.", "actions": [{"tool": "stop_navigation"}, '
           '{"tool": "request_music", "args": {"intent": "track", "text": "включи джаз"}}]}')
    checked = validate(parse(raw), ALL)
    assert isinstance(checked, Invalid), checked
    assert kn.VIOLATION_SPEECH_WITH_ACTIONS in {v.reason for v in checked.violations}


def test_the_text_channel_keeps_its_words_beside_a_stop():
    """У телеграм-агента речь рядом с действиями - текст в чат, он законен и не отбрасывается."""
    checked = _valid(LIVE_BRAKE, session=SimpleNamespace(agent=kn.TEXT_CHANNEL_AGENT))
    assert checked.speech == "Останавливаюсь, никуда не еду." and "speech" not in checked.dropped
