"""#3609 — «сыграй в лесу родилась ёлочка»: пьеса, названная словами каталога, играет сама, а не похожая на неё.

Живые заказы 24.12: «в лесу родилась елочка» → LLM «The Little Fir Tree» → ноты не собрались → «A Little Respect»;
«кристмас три» → «Forrest Gump»; «happy new year» → «Happy» группы Intwine; «карлу зэ бэлс» → переспрос. Здесь —
настоящий архив рингтонов, свой каталог партитур (синтетические ноты под настоящими названиями) и фейковая LLM с двумя
ответами: сразу и с рассуждением.
"""

from __future__ import annotations

from dataclasses import replace
from functools import partial
from types import SimpleNamespace

import pytest

from rob_box_mcp_tools.core.rtttl_library import RtttlLibrary, _default_archive
from rob_box_mcp_tools.engine import request_slots, slot_answers
from rob_box_mcp_tools.engine.classic import classic_picker
from rob_box_mcp_tools.engine.engine_tools import UNBUILT_TEXT, DjSetTool, library_records, theme_finder, word_hooks
from rob_box_mcp_tools.engine.full_names import whole_order
from rob_box_mcp_tools.engine.known_piece import knows_order
from rob_box_mcp_tools.engine.piece import PieceChain, whole_title
from rob_box_mcp_tools.engine.request_slots import Catalog, RequestSlotParser, doubt_text
from rob_box_mcp_tools.engine.search import phonetic_key, terms
from rob_box_voice.core.media_command_grammar import parse_media_command

from .test_adr0154_pr5_score_search import make_library, synthetic
from .test_engine_request_music import _tools
from .test_engine_session import _rig
from .test_issue_3609_request_slots import EMPTY

pytestmark = pytest.mark.unit

ELOCHKA = "V Lesu Rodilas' Elochka"
#: Размер, который синт не собирает: единица такта короче 16-й (ADR-0154 §3.6). Вальс он играет вальсом.
UNPLAYED = (3, 32)
#: Каталог партитур: ``(id, название, автор, размер)``.
NOTES = (
    ("pdmx:elochka", ELOCHKA, "Л.Бекман", (4, 4)),
    ("pdmx:shchedryk", "Щедрик (Shchedryk)", "Mykola Leontovych", UNPLAYED),
    ("pdmx:carol", "Carol of the Bells", "Mykola Leontovych", (4, 4)),
    ("pdmx:medley", "Christmas Trombone Medley", "Leontovych", (4, 4)),
    ("pdmx:rockin", "Rockin' Around the Christmas Tree", "Brenda Lee", (4, 4)),
    ("pdmx:flowers", "Waltz of the Flowers", "Tchaikovsky", UNPLAYED),
    ("pdmx:newyear", "Happy New Year", "", UNPLAYED),
)


class Model:
    """LLM разбора: ответ сразу (``fast``) и с рассуждением (``thought``) по словам заказа; ``calls`` — что спросили."""

    def __init__(self, fast=None, thought=None):
        self.fast, self.thought, self.calls = fast or {}, thought or {}, []

    def __call__(self, system, user, tool, deadline_s, max_tokens, think=True):
        text = user.split("«", 1)[1].split("»", 1)[0]
        self.calls.append((text, think))
        args = {**EMPTY, **(self.thought if think else self.fast).get(text, {})}
        call = SimpleNamespace(name=tool["function"]["name"], arguments=args)
        return "ok", SimpleNamespace(tool_calls=[call], truncated_tool_args=False), ""


def score_catalog(folder, notes):
    """Каталог партитур ``notes`` — ``(id, название, автор, размер)``."""
    return make_library(folder, [replace(synthetic(material_id, title), composer=composer, meter=meter)
                                 for material_id, title, composer, meter in notes])


def piece_chain(archive, scores):
    """Одиночная пьеса с тем поиском, что у ``DjSetTool`` на роботе (:func:`whole_order`)."""
    def library():
        return archive

    dj = DjSetTool(None, None, melodies=lambda ids: {}, finder=whole_order(library, theme_finder(library)),
                   scores=scores, lines=False, titles=lambda ids: {})
    return PieceChain(dj, library_records(library), word_hooks(library), classic_picker(library))


def slot_parser(archive, scores, pieces, model=None, spawn=lambda fn: fn()):
    return RequestSlotParser(lambda text: terms(archive, text), Catalog(lambda: archive, scores), ask=model,
                             named=lambda work: whole_title(pieces, work), spawn=spawn)


@pytest.fixture(scope="module")
def archive(tmp_path_factory):
    """Свой архив — без русских песен (:mod:`.test_issue_3609_russian_songs`): «ёлочку» здесь знают одни партитуры."""
    return RtttlLibrary(str(tmp_path_factory.mktemp("by_words") / "voice_memory.db"), str(_default_archive()))


@pytest.fixture(scope="module")
def scores(tmp_path_factory):
    return score_catalog(tmp_path_factory.mktemp("by_words_scores"), NOTES)


@pytest.fixture
def pieces(archive, scores):
    return piece_chain(archive, scores)


@pytest.fixture
def parser_of(archive, scores, pieces):
    return partial(slot_parser, archive, scores, pieces)


def _parse(parser, text, **options):
    command = parse_media_command(text)
    return parser.parse(text, command.name or text, command, **options)


def _order(parser, pieces, text):
    """Заказ целиком через тул ``request_music``."""
    _dj, request = _tools(_rig())
    request._slots, request._pieces = parser, pieces
    return request.execute(intent="melody", text=text)


def _title(result):
    assert result.success, result.message
    return result.data["title"]


# ── Название словами каталога ─────────────────────────────────────────────────────────────────────────────────────


@pytest.mark.parametrize("text", ["сыграй в лесу родилась ёлочка", "сыграй в лесу родилась елочка"])
def test_the_title_itself_does_not_wait_for_the_model(parser_of, pieces, monkeypatch, text):
    """Название стоит в каталоге словами человека: играет оно, ответа LLM («The Little Fir Tree») никто не ждёт."""
    monkeypatch.setattr(slot_answers, "later", lambda spawn, run: lambda timeout: pytest.fail("ждём LLM"))
    parser = parser_of(Model({text: {"work": "The Little Fir Tree"}}))
    slots = _parse(parser, text)
    assert (slots.source, slots.work_confirmed, slots.doubt) == ("code", True, "")
    assert _title(_order(parser, pieces, text)) == ELOCHKA


def test_known_words_are_one_title_together(parser_of, pieces):
    """Архив знает и «happy», и «new», и «year», но заказано не «Happy»: слова вместе — название из каталога."""
    model = Model()
    slots = _parse(parser_of(model), "сыграй happy new year")
    assert (slots.query, slots.work_confirmed, model.calls) == ("happy new year", True, [])


def test_a_dropped_short_word_belongs_to_the_title(parser_of, pieces):
    """Поиск бросает «три» за краткость, но «кристмас три» — «Christmas Tree»: с ним название стоит в каталоге."""
    model = Model({"сыграй кристмас три": {"work": "Forrest Gump"}})
    parser = parser_of(model)
    assert _parse(parser, "сыграй кристмас три").work_confirmed
    assert _title(_order(parser, pieces, "сыграй кристмас три")) == "Oh Christmas Tree"
    assert model.calls == []


def test_one_word_is_a_title_when_the_model_named_nothing(parser_of, pieces):
    """Одно слово каталогу знакомо как часть названия — сначала слушаем LLM, и только её молчание решает код."""
    silent = parser_of(Model())
    assert _parse(silent, "сыграй ёлочку").source == "code"
    assert _title(_order(silent, pieces, "сыграй ёлочку")) == ELOCHKA
    named = _parse(parser_of(Model({"сыграй ёлочку": {"work": "Carol of the Bells"}})), "сыграй ёлочку")
    assert (named.source, named.query) == ("llm", "Carol of the Bells")


def test_loanwords_sound_like_their_originals():
    assert phonetic_key("кристмас") == phonetic_key("christmas")


@pytest.mark.parametrize(("text", "known", "asked"), [
    ("сыграй в лесу родилась ёлочка", True, True),
    ("сыграй ёлочку", True, True),
    ("сыграй happy new year", True, False),
    ("сыграй в города", False, False),
    ("сыграй в прятки", False, False),
])
def test_the_robot_knows_such_an_order(parser_of, pieces, text, known, asked):
    """Заказ пьесы, которую робот знает, уходит кодом (:mod:`.known_piece`); «сыграй в города» — игра, не музыка."""
    model = Model()
    assert knows_order(parser_of(model), pieces, text) is known
    assert bool(model.calls) is asked


# ── Второй вопрос модели ──────────────────────────────────────────────────────────────────────────────────────────


def test_the_model_thinks_only_when_the_quick_answer_is_empty(parser_of, pieces):
    """«Карлу зэ бэлс» без рассуждения модель не узнаёт — тот же вопрос с рассуждением; дальше ответ помнит кэш."""
    text = "сыграй карлу зэ бэлс"
    model = Model(thought={text: {"work": "Carol of the Bells"}})
    parser = parser_of(model)
    slots = _parse(parser, text)
    assert (slots.source, slots.query, slots.work_confirmed) == ("llm", "Carol of the Bells", True)
    assert model.calls == [(text, False), (text, True)]
    assert _title(_order(parser, pieces, text)) == "Carol Of The Bells"
    assert model.calls == [(text, False), (text, True)]


def test_a_silent_model_is_not_asked_again(parser_of):
    """Модель не ответила — рассуждать она тоже не успеет: второго вопроса нет, остаётся разбор кодом."""
    calls = []

    def ask(*_question, think=True):
        calls.append(think)
        return "error", None, "timeout"

    assert _parse(parser_of(ask), "сыграй карлу зэ бэлс").source == "code"
    assert calls == [False]


def test_one_question_when_thinking_is_not_allowed(parser_of):
    text = "сыграй карлу зэ бэлс"
    model = Model(thought={text: {"work": "Carol of the Bells"}})
    slots = _parse(parser_of(model), text, think=False)
    assert (slots.doubt, model.calls) == ("карлу зэ бэлс", [(text, False)])


def test_a_late_thought_answers_the_next_order(parser_of, monkeypatch):
    """Рассуждение не успело к заказу — переспрос; ответ допишется в кэш, и следующий такой заказ играет."""
    monkeypatch.setattr(request_slots, "THINK_PLAY_S", 0.0)
    monkeypatch.setattr(request_slots, "THINK_DOUBT_S", 0.0)
    text, waiting = "сыграй карлу зэ бэлс", []
    model = Model(thought={text: {"work": "Carol of the Bells"}})
    parser = parser_of(model, spawn=lambda run: run() if not model.calls else waiting.append(run))
    assert _parse(parser, text, wait_s=0.0).doubt == "карлу зэ бэлс"
    for run in waiting:
        run()
    slots = _parse(parser, text, wait_s=0.0)
    assert (slots.source, slots.query) == ("cache", "Carol of the Bells")
    assert model.calls == [(text, False), (text, True)]


def test_one_word_of_several_is_not_the_title(parser_of, pieces):
    """«Зима, Эдуард Хиль» — не любая «Winter»: одно слово вместо трёх без автора из каталога — переспрос."""
    text = "сыграй зима эдуард хиль"
    answer = {text: {"work": "Winter", "composer": "Eduard Khil"}}
    result = _order(parser_of(Model(answer, answer)), pieces, text)
    assert (result.success, result.data["reason"]) == (False, "not_found")
    assert result.data["message"] == doubt_text("зима эдуард хиль")


# ── Ноты не собрались, заказ не ясен ──────────────────────────────────────────────────────────────────────────────


def test_another_reading_when_the_notes_do_not_build(parser_of, pieces):
    """Ноты «Щедрика» не собрались — играет «Carol of the Bells»: то же произведение под другим названием."""
    text = "сыграй щедрик"
    model = Model({text: {"work": "Shchedryk"}}, {text: {"work": "Carol of the Bells"}})
    result = _order(parser_of(model), pieces, text)
    assert _title(result) == "Carol Of The Bells"
    assert (result.data["played"] or {}).get("replacement_for") is None


def test_another_piece_of_the_author_is_called_a_replacement(parser_of, pieces):
    text = "сыграй леонтович щедрик"
    answer = {text: {"work": "Shchedryk", "composer": "Leontovych"}}
    result = _order(parser_of(Model(answer, answer)), pieces, text)
    assert _title(result) == "Carol of the Bells"
    assert result.data["played"]["replacement_for"] == "леонтович щедрик"


def test_a_replacement_waits_for_the_other_reading(parser_of, pieces):
    """Другая пьеса автора — не ответ, пока модель с рассуждением не назвала саму песню иначе."""
    text = "сыграй леонтович щедрик"
    model = Model({text: {"work": "Shchedryk", "composer": "Leontovych"}}, {text: {"work": "Carol of the Bells"}})
    result = _order(parser_of(model), pieces, text)
    assert _title(result) == "Carol Of The Bells"
    assert result.data["played"].get("replacement_for") is None


@pytest.mark.parametrize(("text", "name", "model"), [
    ("сыграй вальс цветов", "вальс цветов", {"work": "Waltz of the Flowers"}),
    ("сыграй happy new year", "happy new year", {}),
])
def test_the_named_piece_that_does_not_build_is_refused_by_name(parser_of, pieces, text, name, model):
    """Пьеса есть, а собрать её нельзя: чужая не играет, человек слышит, какие ноты не вышли."""
    result = _order(parser_of(Model({text: model}, {text: model})), pieces, text)
    assert (result.success, result.data["reason"]) == (False, "compose_error")
    assert result.data["message"] == UNBUILT_TEXT.format(title=name)


@pytest.mark.parametrize(("text", "heard", "answer"), [
    ("сыграй пять минут", "пять минут", {}),
    ("сыграй потолок ледяной дверь скрипучая", "потолок ледяной дверь скрипучая", {}),
    ("игорек спойте чижика пойжика", "игорек чижика пойжика", {}),
    ("сыграй гимн северной кореи", "гимн северной кореи", {"work": "Aegukka"}),
])
def test_an_unclear_order_is_asked_again(parser_of, pieces, text, heard, answer):
    """Понятые остатки («минут», «гимн») — не заказ: модель ничего не узнала или назвала то, чего нет, — переспрос."""
    result = _order(parser_of(Model({text: answer}, {text: answer})), pieces, text)
    assert (result.success, result.data["reason"]) == (False, "not_found")
    assert result.data["message"] == doubt_text(heard)


def test_a_wish_is_not_a_part_of_the_title(parser_of, pieces):
    """«Красивый вальс»: «красивый» — пожелание, вальс играет без переспроса."""
    assert _order(parser_of(Model()), pieces, "сыграй красивый вальс").success
