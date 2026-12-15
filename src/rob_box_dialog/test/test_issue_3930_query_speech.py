"""Слова модели рядом с одними запросами данных уходят в ``dropped``, второго вызова модели нет (rob_box_project#3930).

Журнал робота 14–15.12.2026 (ядро 0.7.71–0.7.78): из 7 повторов моста по ``speech_with_actions`` за сутки три — запрос
и речь. Модель писала план словами до данных («Еду по двум точкам с товаром.» + ``list_waypoints`` — показ «ГОЛОВЫ»
15.12 19:57:56Z; «Еду в аудиторию двести шесть, потом в двести восемь.» + ``list_waypoints`` — сеанс владельца 15:49:26Z),
валидатор отбивал, мост звал модель второй раз (1,0–1,2 с, ~9 тыс. токенов), и она отвечала тем же запросом без слов.
Слова до данных всё равно не звучат (#4065): данные уходят модели, звучит её ответ по ним.
"""

from types import SimpleNamespace

from rob_box_core.tool_catalog import TOOL_CATALOG
from rob_box_dialog import knowledge as kn
from rob_box_dialog.command import Command, Form, Invalid, parse, validate

ALL = [t.name for t in TOOL_CATALOG]
#: Первые ответы модели из журнала (``verdict=invalid:speech_with_actions``, повтор моста).
LIVE_DEMO = '{"actions": [{"tool": "list_waypoints"}], "speech": "Еду по двум точкам с товаром."}'
LIVE_OWNER = '{"speech": "Еду в аудиторию двести шесть, потом в двести восемь.", "actions": [{"tool": "list_waypoints"}]}'
OPEN = Form(passed=False, voice=False)


def _checked(raw, form=OPEN, session=None):
    return validate(parse(raw), ALL, session, form=form)


def test_live_demo_answer_is_the_query_without_words():
    checked = _checked(LIVE_DEMO)
    assert isinstance(checked, Command), checked
    assert [a.tool for a in checked.actions] == ["list_waypoints"]
    assert checked.speech is None and "speech" in checked.dropped


def test_live_owner_answer_is_the_query_without_words():
    checked = _checked(LIVE_OWNER)
    assert isinstance(checked, Command) and checked.speech is None and "speech" in checked.dropped


def test_several_queries_drop_the_words_too():
    raw = ('{"speech": "Сейчас посмотрю.", "actions": [{"tool": "get_perception_context"}, '
           '{"tool": "memory_search", "args": {"query": "Фёдор Иванович"}}]}')
    checked = _checked(raw)
    assert isinstance(checked, Command) and checked.speech is None
    assert [a.tool for a in checked.actions] == ["get_perception_context", "memory_search"]


def test_a_query_without_words_is_untouched():
    checked = _checked('{"actions": [{"tool": "list_waypoints"}]}')
    assert isinstance(checked, Command) and "speech" not in checked.dropped


def test_the_class_of_the_call_decides_not_the_tool():
    """``music_library``: ``list`` — запрос (слова отбрасываются), ``play`` — громкое действие (нарушение, как раньше)."""
    listing = _checked('{"speech": "Гляну.", "actions": [{"tool": "music_library", "args": {"action": "list"}}]}')
    assert isinstance(listing, Command) and listing.speech is None
    playing = _checked('{"speech": "Включаю.", "actions": [{"tool": "music_library", '
                       '"args": {"action": "play", "track_ref": "last"}}]}')
    assert isinstance(playing, Invalid), playing
    assert kn.VIOLATION_SPEECH_WITH_ACTIONS in {v.reason for v in playing.violations}


def test_words_beside_a_query_and_a_loud_action_are_judged_as_before():
    raw = ('{"speech": "Смотрю точки и включаю джаз.", "actions": [{"tool": "list_waypoints"}, '
           '{"tool": "request_music", "args": {"intent": "track", "text": "включи джаз"}}]}')
    checked = _checked(raw)
    assert isinstance(checked, Invalid), checked
    assert kn.VIOLATION_SPEECH_WITH_ACTIONS in {v.reason for v in checked.violations}


def test_words_before_listening_are_a_question_and_are_judged_as_before():
    """Слова рядом с ``listen_for_response`` — вопрос перед ожиданием ответа (``knowledge.QUERY_SPEECH_KEPT_TOOLS``):
    правило их не отбрасывает (журнал 15.12 11:19:19Z: «Отбой, стою на месте в холле.» + ``listen_for_response``)."""
    raw = '{"speech": "Куда едем?", "actions": [{"tool": "listen_for_response"}]}'
    checked = _checked(raw)
    assert isinstance(checked, Invalid), checked
    assert kn.VIOLATION_SPEECH_WITH_ACTIONS in {v.reason for v in checked.violations}


def test_the_last_iteration_after_a_query_keeps_the_words():
    """Последняя итерация после запроса (``Form.speech_required``): запрос уже не исполняется, слова — сам ответ;
    правило их не трогает (как раньше — нарушение, #4157)."""
    asked = Form(passed=False, voice=False, speech_required=True)
    checked = _checked('{"speech": "Ищу.", "actions": [{"tool": "memory_search", "args": {"query": "имя"}}]}', asked)
    assert isinstance(checked, Invalid), checked
    assert kn.VIOLATION_SPEECH_WITH_ACTIONS in {v.reason for v in checked.violations}


def test_the_text_channel_keeps_its_words_beside_a_query():
    """У телеграм-агента речь рядом с действиями — текст в чат, она законна и не отбрасывается."""
    raw = '{"speech": "Смотрю список точек.", "actions": [{"tool": "list_waypoints"}]}'
    checked = _checked(raw, session=SimpleNamespace(agent=kn.TEXT_CHANNEL_AGENT))
    assert isinstance(checked, Command) and checked.speech == "Смотрю список точек."
    assert "speech" not in checked.dropped
