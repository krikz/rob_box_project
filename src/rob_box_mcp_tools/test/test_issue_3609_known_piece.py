"""#3609 — «сыграй калинку»: пьесу по имени узнаёт код, до основной модели (``engine.known_piece``).

Живой ход 23.12 20:18:11Z: 3,4 с до ответа, из них 1,9 с — модель, хотя название стоит в самой реплике. Здесь — что
код узнаёт сам и что оставляет модели: настоящий архив рингтонов, индекса партитур нет. Что ход делает с узнанной
пьесой — ``test_sing_route_host_4079.py``.
"""

from __future__ import annotations

from types import SimpleNamespace

import pytest

from rob_box_mcp_tools.core.rtttl_library import RtttlLibrary
from rob_box_mcp_tools.engine.classic import ClassicPick, classic_picker
from rob_box_mcp_tools.engine.engine_tools import DjSetTool, library_records, theme_finder, word_hooks
from rob_box_mcp_tools.engine.known_piece import KNOWN_INTENT, known_answer, knows_order, named_order
from rob_box_mcp_tools.engine.piece import PieceChain, keep_last
from rob_box_mcp_tools.engine.request_slots import Catalog, RequestSlotParser
from rob_box_mcp_tools.engine.same_piece import exactly_named
from rob_box_mcp_tools.engine.score_library import ScoreLibrary
from rob_box_mcp_tools.engine.search import ThemeHits, names_alias, names_music, names_theme, terms
from rob_box_music.works import WorkRef

from .test_engine_request_music import _tools
from .test_engine_session import _rig
from .test_issue_3609_one_piece_no_model import FUR_ELISE, _candidates, _words
from .test_piece_fail_open import Scores, _hits, _material, _records

pytestmark = pytest.mark.unit

#: Строки каталога партитур и рингтонов как есть.
KALINKA = (("Kalinka", "Iván Lariónov"), ("Kalinka", "Tradizionale Russa"))
RINGTONES = (("Kalinka V2.0", "Unknown"), ("Kalinka V1.0", "Unknown"))


# ── реплика целиком — заказ по имени ────────────────────────────────────────────────────────────────────────────

@pytest.mark.parametrize("text, name", [
    ("сыграй калинку", "калинку"),
    ("включи тетрис", "тетрис"),
    ("сыграй калинку на гитаре", "калинку"),  # инструмент — слот, не название
    ("сыграй калинку на синтезаторе", "калинку"),  # и движок тоже
])
def test_the_whole_remark_names_a_piece(text, name):
    assert named_order(text).name == name


@pytest.mark.parametrize("text", [
    "спой калинку",  # пение: свой путь хода
    "сгенерируй калинку",  # генерация
    "сыграй ещё Моцарта",  # продолжение сыгранного
    "сыграй Моцарта в стиле техно",  # стиль выбирает модель
    "сыграй что-нибудь", "сыграй мелодию",  # названия нет
    "расскажи про калинку", "мне нравится калинка", "",
])
def test_other_remarks_are_not_an_order_by_name(text):
    assert named_order(text) is None


# ── каталог: слова названия ─────────────────────────────────────────────────────────────────────────────────────

@pytest.fixture(scope="module")
def archive(tmp_path_factory):
    return RtttlLibrary(db_path=str(tmp_path_factory.mktemp("known") / "voice_memory.db"))


@pytest.fixture(scope="module")
def pieces(archive, tmp_path_factory):
    """Цепочка пьес робота на архиве рингтонов: партитур в машине нет, звука тоже."""
    def library():
        return archive

    scores = ScoreLibrary(str(tmp_path_factory.mktemp("known_scores") / "нет"))
    dj = DjSetTool(None, None, melodies=lambda ids: {}, finder=theme_finder(library), scores=scores, lines=False,
                   titles=lambda ids: {})
    return PieceChain(dj, library_records(library), word_hooks(library), classic_picker(library))


@pytest.fixture(scope="module")
def slots(archive, pieces):
    return RequestSlotParser(lambda text: terms(archive, text), Catalog(lambda: archive, pieces._dj._scores), ask=None)


@pytest.mark.parametrize("text", [
    "сыграй тетрис", "включи тетрис",  # алиас библиотеки — только музыка, глагол не важен
    "сыграй имперский марш", "включи имперский марш", "сыграй в пещере горного короля", "сыграй к Элизе",
    "сыграй Моцарта", "включи Моцарта", "сыграй Баха на органе",  # автор: любая его пьеса
    "сыграй токкату Баха",  # автор и пьеса
])
def test_a_piece_the_robot_knows_needs_no_model(slots, pieces, text):
    assert knows_order(slots, pieces, text)


@pytest.mark.parametrize("text", [
    "включи свет", "включи сирену",  # «включить» можно не только музыку
    "сыграй сирену", "сыграй робота", "сыграй ритм",  # в каталоге есть похожее, а не пьеса с таким названием
    "сыграй короля",  # фамилия исполнителя, а не композитор
    "включи космос", "сыграй космос",  # тема: под неё подбирают музыку
    "сыграй в города",  # игра
    "сыграй абырвалг",  # каталог не знает слова
])
def test_a_doubtful_order_is_left_to_the_model(slots, pieces, text):
    assert not knows_order(slots, pieces, text)


def test_a_library_alias_is_known_without_a_search(slots):
    """Название — алиас библиотеки: какая это мелодия, она знает, поиск кандидатов не нужен."""
    def search(*_args):
        raise AssertionError("поиск кандидатов позван")

    assert knows_order(slots, SimpleNamespace(knows=search), "сыграй имперский марш")


def test_without_the_catalog_nothing_is_known(pieces):
    assert not knows_order(None, pieces, "сыграй тетрис")


def test_words_of_music_themes_and_aliases(archive):
    def word(text):
        return terms(archive, text)[0]

    assert names_music(word("тетрис")) and names_music(word("моцарта")) and not names_music(word("калинку"))
    assert names_theme(word("космос")) and not names_theme(word("тетрис"))
    assert names_alias(terms(archive, "имперский марш")) and not names_alias(terms(archive, "марш"))


# ── кандидаты: названа ли пьеса точно ───────────────────────────────────────────────────────────────────────────

@pytest.mark.parametrize("title, composer, found, music, exact", [
    (("kalinka",), (), KALINKA, False, True),
    (("kalinka",), (), KALINKA[:1], False, False),  # одно слово и одна запись — может быть случайностью
    (("kalinka",), (), KALINKA[:1], True, True),  # «на гитаре» — речь точно о музыке
    (("kalinka",), (), RINGTONES, True, False),  # версия в названии: «ровно так» пьеса не зовётся
    (("rhythm",), (), (("I Got Rhythm", "George Gershwin"), ("Rhythm Is a Dancer", "Snap")), True, False),
    (("hotel", "california"), (), (("Hotel California", "Eagles"),), False, True),
    (("hotel", "california"), (), (("California Dreaming", "The Mamas"),), True, False),
    (("toccata",), ("bach",), (("Toccata and Fugue in D minor", "Johann Sebastian Bach"),), False, True),
    (("toccata",), ("bach",), (("Prelude in C", "Johann Sebastian Bach"),), False, False),
    ((), ("mozart",), (("Lacrimosa", "Wolfgang Amadeus Mozart"),), False, True),
    ((), ("mozart",), (), True, False),
    ((), ("king",), (("Stand by Me", "Ben E. King"),), True, False),  # «короля» — фамилия, не композитор
])
def test_exactly_named(title, composer, found, music, exact):
    ref = WorkRef(_words(*composer), _words(*title))
    assert exactly_named(ref, _candidates(ref, found), music) is exact


# ── один поиск на вопрос и заказ ────────────────────────────────────────────────────────────────────────────────

def test_the_last_search_is_kept_for_a_while():
    searched, now = [], [100.0]

    def find(work, key):
        searched.append((work, key))
        return len(searched)

    ask = keep_last(find, 10.0, clock=lambda: now[0])
    assert ask("калинку", "") == ask("калинку", "") == 1
    assert ask("калинку", "ля минор") == 2  # другая тональность — другой вопрос
    assert ask("калинку", "") == 3  # помнится только последний
    now[0] += 10.0
    assert ask("калинку", "") == 3
    now[0] += 0.1
    assert ask("калинку", "") == 4 and len(searched) == 4


def test_the_order_after_the_question_does_not_search_again():
    searched = []

    def work_hits(work):
        searched.append(work)
        return _hits([], work, "elise")

    scores = Scores({f"pdmx:{n}": _material(f"pdmx:{n}") for n in range(len(FUR_ELISE))})
    chain = PieceChain(SimpleNamespace(work_hits=work_hits, _scores=scores), _records({}), lambda _word: ThemeHits(),
                       lambda query, **_kw: ClassicPick(query, False, ""))
    chain.knows("элизе")
    pick, _played, _reasons, _count = chain.play("элизе", "", 5, None)
    assert pick is not None and searched == ["элизе"]


# ── тул: вопрос кода ничего не играет ───────────────────────────────────────────────────────────────────────────

def test_the_question_plays_nothing(slots, pieces):
    rig = _rig()
    _dj, request = _tools(rig)
    request._slots, request._pieces = slots, pieces
    for text, known in (("сыграй тетрис", True), ("включи свет", False)):
        result = request.execute(intent=KNOWN_INTENT, text=text)
        assert result.success and result.data == {"ok": True, "known": known} == known_answer(slots, pieces, text)
    rig.clock.run_until(rig.clock.beat + 2)
    assert rig.events == [] and rig.states == []
