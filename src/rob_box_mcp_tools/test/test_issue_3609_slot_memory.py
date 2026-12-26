"""#3609 — робот помнит, что модель ответила о заказах, и после перезапуска; на частые заказы ответы готовы заранее.

Модель отвечает 0,6–5 с, а кэш разборов жил в памяти процесса: после перезапуска «лунная соната» снова ждала. Здесь —
настоящий архив RTTTL, настоящая база на диске и подставная модель, которая считает вопросы.
"""

from __future__ import annotations

import json
from datetime import datetime, timedelta
from importlib.resources import files

import pytest

from rob_box_mcp_tools.core.rtttl_library import RtttlLibrary, _default_archive
from rob_box_mcp_tools.core.rtttl_ru import songs
from rob_box_mcp_tools.engine import slot_memory
from rob_box_mcp_tools.engine.engine_tools import DjSetTool, RequestMusicTool
from rob_box_mcp_tools.engine.known_piece import knows_order
from rob_box_mcp_tools.engine.request_slots import Catalog, RequestSlotParser
from rob_box_mcp_tools.engine.search import ThemeHits, terms
from rob_box_mcp_tools.engine.slot_memory import SlotMemory, phrase_key, ready_answers
from rob_box_music import request_slots as rs

from .test_issue_3609_request_slots import FakeLLM, Log, NoScores, _parse
from .test_issue_3609_title_by_words import piece_chain, score_catalog

pytestmark = pytest.mark.unit

BEE = "сыграй полет шмеля"
ANSWERS = {BEE: {"work": "Flight of the Bumblebee"}}
NOW = datetime(2026, 12, 26, 1, 0)


@pytest.fixture(scope="module")
def archive(tmp_path_factory):
    return RtttlLibrary(str(tmp_path_factory.mktemp("memory") / "voice_memory.db"), str(_default_archive()))


@pytest.fixture
def base(tmp_path):
    return str(tmp_path / "tools.db")


def _started(archive, llm, memory):
    """Разборщик, как после запуска узла: кэш разборов пуст, память — ``memory``."""
    log = Log()
    parser = RequestSlotParser(lambda text: terms(archive, text), Catalog(lambda: archive, NoScores()), ask=llm,
                               spawn=lambda fn: fn(), log=lambda: log, memory=memory)
    return parser, log


def _own(base, now=NOW, log=None):
    """Память без готовых ответов: только то, о чём робот спрашивал сам."""
    return SlotMemory(lambda: base, ready=dict, now=lambda: now, log=lambda: log or Log())


def _ready(**told):
    """Готовые ответы теста: ``название → произведение``."""
    answers = {phrase_key(name.replace("_", " ")): rs.validate({"work": work}) for name, work in told.items()}
    return SlotMemory(ready=lambda: answers)


# ── Свои ответы переживают перезапуск ─────────────────────────────────────────────────────────────────────────────


def test_after_a_restart_the_model_is_not_asked_again(archive, base):
    first, second = FakeLLM(ANSWERS), FakeLLM(ANSWERS)
    _parse(_started(archive, first, _own(base))[0], BEE)
    slots = _parse(_started(archive, second, _own(base))[0], BEE)
    assert first.calls == [BEE] and second.calls == []
    assert slots.source == "cache" and slots.work_confirmed and slots.query == "Flight of the Bumblebee"


def test_the_same_order_in_other_words_is_remembered(archive, base):
    """«Полёт шмеля» и «полёта шмеля» — один заказ: сверяются основы слов."""
    _parse(_started(archive, FakeLLM(ANSWERS), _own(base))[0], BEE)
    llm = FakeLLM(ANSWERS)
    assert _parse(_started(archive, llm, _own(base))[0], "включи полёта шмеля").query == "Flight of the Bumblebee"
    assert llm.calls == []


def test_a_late_answer_is_remembered_too(archive, base):
    jobs = []
    parser = RequestSlotParser(lambda text: terms(archive, text), Catalog(lambda: archive, NoScores()),
                               ask=FakeLLM(ANSWERS), wait_s=0.0, spawn=jobs.append, memory=_own(base))
    assert _parse(parser, BEE).source == "code"
    for job in jobs:
        job()  # ответ пришёл, когда заказ уже решён без него
    assert _own(base).recall("полет шмеля")[0]["work"] == "Flight of the Bumblebee"


def test_only_an_answer_that_settles_the_order_is_kept(archive, base):
    """Быстрый ответ, которого каталог не знает, не помнится: модель спросят ещё раз, с рассуждением — он и останется."""
    llm = FakeLLM({"сыграй абырвалг шмабырвалг": {"work": "Abyrvalg Opus 999"}})
    parser, _log = _started(archive, llm, _own(base))
    parser.parse("сыграй абырвалг шмабырвалг", "абырвалг шмабырвалг", think=False)
    assert _own(base).recall("абырвалг шмабырвалг") is None
    parser.parse("сыграй абырвалг шмабырвалг", "абырвалг шмабырвалг")
    fields, thought = _own(base).recall("абырвалг шмабырвалг")
    assert thought and fields["work"] == "Abyrvalg Opus 999"
    again = FakeLLM()
    assert _parse(_started(archive, again, _own(base))[0], "сыграй абырвалг шмабырвалг").doubt and again.calls == []


def test_a_quick_answer_does_not_replace_a_thoughtful_one(base):
    _own(base).keep("щедрик", {"work": "Carol of the Bells"}, thought=True)
    _own(base).keep("щедрик", {"work": "Shchedryk"}, thought=False)
    assert _own(base).recall("щедрик") == ({"work": "Carol of the Bells"}, True)


@pytest.mark.parametrize("later, edition", [(NOW + timedelta(days=slot_memory.TTL_DAYS + 1), None), (NOW, "другой")])
def test_an_old_answer_is_forgotten(base, monkeypatch, later, edition):
    """Прошёл срок или вопрос к модели переписали — ответ уже не годится и место новому уступает."""
    _own(base).keep("щедрик", {"work": "Carol of the Bells"}, thought=True)
    if edition:
        monkeypatch.setattr(slot_memory, "_edition", lambda: edition)
    assert _own(base, later).recall("щедрик") is None
    _own(base, later).keep("щедрик", {"work": "Shchedryk"}, thought=False)
    assert _own(base, later).recall("щедрик") == ({"work": "Shchedryk"}, False)


def test_the_tool_remembers_in_the_base_of_the_archive(archive):
    """Перезапуск узла — новый тул ``request_music``, а база архива та же."""
    order = "сыграй абырвалг"

    def started(llm):
        dj = DjSetTool(None, None, melodies=lambda ids: {}, finder=lambda theme: ThemeHits(), scores=NoScores())
        dj.library = lambda: archive
        return RequestMusicTool(None, None, dj, slots_ask=llm)._slots

    first, second = FakeLLM({order: {"work": "Chicken Dance"}}), FakeLLM()
    assert _parse(started(first), order).work == _parse(started(second), order).work == "Chicken Dance"
    assert (first.calls, second.calls) == ([order], [])


def test_a_broken_base_does_not_break_the_order(archive, tmp_path):
    broken = tmp_path / "tools.db"
    broken.write_text("это не база")
    log, llm = Log(), FakeLLM(ANSWERS)
    slots = _parse(_started(archive, llm, _own(str(broken), log=log))[0], BEE)
    assert slots.source == "llm" and slots.query == "Flight of the Bumblebee" and llm.calls == [BEE]
    assert any("память ответов" in line for line in log.lines)


# ── Готовые ответы ────────────────────────────────────────────────────────────────────────────────────────────────


@pytest.mark.parametrize("order", [BEE, "включи полёт шмеля", "сыграй музыку из фильма полёт шмеля",
                                   "сыграй из полёта шмеля"])
def test_a_ready_answer_needs_no_model(archive, order):
    llm = FakeLLM()
    slots = _parse(_started(archive, llm, _ready(полёт_шмеля="Flight of the Bumblebee"))[0], order)
    assert llm.calls == [] and slots.source == "cache" and slots.work_confirmed
    assert slots.query == "Flight of the Bumblebee"


def test_an_order_the_grammar_did_not_take_apart(archive):
    """«Сыграй мы чемпионы» грамматика отдаёт целиком, вместе с глаголом."""
    parser, _log = _started(archive, FakeLLM(), _ready(мы_чемпионы="We Are The Champions"))
    order = "сыграй мы чемпионы"
    assert parser.parse(order, order).query == "We Are The Champions"


def test_a_ready_answer_beats_the_guess_of_the_code(archive):
    """Архив знает слово «гладиатор» — и без ответа играл цирковой марш «Entry Of The Gladiators»."""
    order = "сыграй гладиатора"
    assert _parse(_started(archive, None, None)[0], order).source == "code"
    told = _parse(_started(archive, None, _ready(гладиатор="Gladiator"))[0], order)
    assert told.source == "cache" and told.query == "Gladiator" and told.work_confirmed


def test_a_ready_answer_to_the_whole_order_beats_our_song(archive):
    """Имя песни из «Мэри Поппинс» в заказе есть, а просят другую. «Wind of Change» — в партитурах, здесь их нет:
    ответ теста — другой ветер."""
    parser, _log = _started(archive, None, _ready(ветер_перемен_скорпионс="Candle In The Wind"))
    orders = ("сыграй ветер перемен", "сыграй ветер перемен скорпионс")
    assert [_parse(parser, order).query for order in orders] == ["ветер перемен", "Candle In The Wind"]


def test_a_ready_answer_unknown_to_the_catalog_is_ignored(archive):
    """Архив сменился, и названного в нём больше нет — заказ идёт к модели."""
    llm = FakeLLM(ANSWERS)
    slots = _parse(_started(archive, llm, _ready(полёт_шмеля="Abyrvalg Opus 999"))[0], BEE)
    assert llm.calls == [BEE] and slots.query == "Flight of the Bumblebee"


def test_the_turn_takes_a_ready_order_without_the_main_model(archive, tmp_path):
    """Ход спрашивает «знаешь такую пьесу?» до основной модели (``engine.known_piece``): ответ готов — да, если просят
    именно музыку и она в архиве есть."""
    pieces = piece_chain(archive, score_catalog(tmp_path, ()))
    memory = _ready(полёт_шмеля="Flight of the Bumblebee", гладиатор="Gladiator", халф_лайф="")
    parser, _log = _started(archive, None, memory)
    orders = (BEE, "сыграй гладиатора", "включи гладиатора", "сыграй халф лайф")
    assert [order for order in orders if knows_order(parser, pieces, order)] == [BEE, "сыграй гладиатора"]


def test_music_the_archive_does_not_have_is_asked_about(archive):
    """Ничего не названо — такой музыки нет: переспрос вместо пьесы с похожим названием."""
    llm = FakeLLM()
    slots = _parse(_started(archive, llm, _ready(халф_лайф=""))[0], "сыграй музыку из игры халф лайф")
    assert slots.doubt == "халф лайф" and llm.calls == []


# ── Файл готовых ответов ──────────────────────────────────────────────────────────────────────────────────────────


def test_an_order_has_one_answer_in_the_file():
    """Фразы, одинаковые по основам слов («лунная соната», «лунную сонату»), затёрли бы друг друга молча."""
    told = json.loads((files("rob_box_mcp_tools.data") / slot_memory.READY_FILE).read_text(encoding="utf-8"))["answers"]
    assert len(ready_answers()) == sum(map(len, told.values()))


def test_no_ready_answer_takes_the_name_of_our_song():
    """Песню по её имени человек получает нашу: ответ на то же имя сыграл бы другую."""
    memory = SlotMemory()
    assert [name for song in songs() for name in song["names"] if memory.ready(name) is not None] == []


@pytest.mark.parametrize("work, answer", [
    ("лунную сонату", "Moonlight Sonata"), ("полёт шмеля", "Flight of the Bumblebee"),
    ("из фильма матрица", "The Matrix"), ("халф лайф", ""), ("ветер перемен скорпионс", "Wind of Change"),
    ("вальс", "Blue Danube"),  # поиск находил рингтон «Walls»
    ("фокстрот", "For You Rio Rita"),
    ("нфс андеграунд трек", "Get Low"),  # живой отказ 25.12: «Не нашёл ноты «нфс андеграунд трек»»
    ("из игры сталкер", "He Was a Good Stalker"), ("тетрис", None),
    ("из теккена", ""),  # играла «The King And I»
])
def test_famous_music_is_ready(work, answer):
    """Файл пакета читается; подтверждает ли каталог робота каждый ответ, меряет проба заказов — партитур здесь нет."""
    ready = SlotMemory().ready(work)
    assert (ready[0]["work"] if ready else None) == answer


@pytest.mark.parametrize("asked", ["марио музыку", "марио тема", "сыграй марио трек"])
def test_the_word_for_music_at_the_end_is_not_the_title(asked):
    """«Марио музыку» — тот же заказ, что «марио»; одно слово «музыку» — не название."""
    assert SlotMemory().ready(asked) == SlotMemory().ready("марио") is not None
    assert SlotMemory().ready("музыку") is None


@pytest.mark.parametrize("name, form", [
    ("сумерки", "сумерек"), ("крёстный отец", "крёстного отца"), ("ходячий замок", "ходячего замка"),
    ("король лев", "короля льва"), ("друзья", "друзей"), ("джек воробей", "джека воробья"),
    ("черепашки ниндзя", "черепашек ниндзя"), ("грязные танцы", "грязных танцев"),
    ("последняя фантазия", "последней фантазии"), ("растения против зомби", "растений против зомби"),
])
def test_a_film_is_known_in_any_case(name, form):
    """Гласная выпадает («отец» — «отца»), а окончания «-ые» и «-ых» поиск не срезает: ответ всё равно один."""
    assert SlotMemory().ready(f"из {form}") == SlotMemory().ready(name) is not None
