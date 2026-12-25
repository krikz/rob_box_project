"""#3609 — «спой хором новогоднюю песню», «детскую», «из мультфильма»: каждый раз другая.

Готовые хоры группы поют по очереди и сразу, без счёта голосов; спели все — раскладывается песня группы, которой хором
ещё не было. Раньше готовый искали по тегу просьбы: «детскую» раскладывали заново при готовых «Чунга-чанге» и
«Антошке».
"""

from __future__ import annotations

from datetime import datetime, timedelta, timezone
from types import SimpleNamespace

import pytest

from rob_box_mcp_tools.core.rtttl_library import RtttlLibrary
from rob_box_mcp_tools.core.rtttl_ru import slug, songs
from rob_box_mcp_tools.core.ru_song_groups import _CHRISTMAS, called, group, title_of
from rob_box_mcp_tools.engine import choir_order as co
from rob_box_mcp_tools.engine.choir_find import asked_piece, piece_of, spoken_name
from rob_box_mcp_tools.engine.choir_group import choir_of_group
from rob_box_mcp_tools.engine.gen import choir as gc
from rob_box_mcp_tools.engine.gen import library as gen_library

from .test_issue_3609_title_by_words import Model, piece_chain, score_catalog, slot_parser
from .test_issue_5542_choir_order import _ask, _choir, stand  # noqa: F401 — фикстура

pytestmark = pytest.mark.unit

DAY_AGO, HOUR_AGO = (gen_library.utc_iso(datetime.now(timezone.utc) - timedelta(hours=hours)) for hours in (24, 1))


def _row(track_id, *tags, played=DAY_AGO, rating=0):
    return {"id": track_id, "tags": [gc.KIND, *tags], "rating": rating, "last_played_at": played}


def _never():
    pytest.fail("спросили, можно ли раскладывать")


def _titles(said):
    """Как зовут песни группы ``said``."""
    return [title_of(name) for name in group(said)]


# ── Что спеть ─────────────────────────────────────────────────────────────────────────────────────────────────────────


@pytest.mark.parametrize(("said", "tags"), [
    ("детскую песню", ("чунга чанга",)),
    ("детскую песню", ("chunga changa", "чунга-чангу")),  # любое из имён записи, в любом падеже
    ("новогоднюю песню", ("jingle bells",)),  # рингтон архива
    ("новогоднюю песню", ("щедрик", "новогодняя песня")),  # в файле песен его нет: так его зовут на полке
    ("песню про зиму", ("щедрик", "новогодняя песня")),
])
def test_the_ready_choir_of_the_group_sings_at_once(said, tags):
    ready = _row("mine", *tags, played=None)
    assert choir_of_group(said, [_row("other", "марио"), ready], _never, 5) == (ready, "")


def test_the_one_not_sung_for_the_longest_is_first_and_a_disliked_one_waits_for_its_name():
    shelf = [_row("bad", "антошка", rating=-1), _row("old", "чунга чанга"), _row("new", "голубой вагон")]
    assert choir_of_group("детскую песню", shelf, _never, 5)[0]["id"] == "old"


def test_a_wide_name_on_the_shelf_does_not_answer_a_narrow_order():
    shelf = [_row("carol", "новогодняя песня")]
    assert choir_of_group("новогоднюю песню", shelf, _never, 5)[0]["id"] == "carol"
    assert choir_of_group("детскую новогоднюю песню", shelf, lambda: False, 5) == (None, "")


def test_all_were_sung_lately_so_a_new_one_is_arranged():
    said = "детскую новогоднюю песню"
    first, *others = _titles(said)
    shelf = [_row("sung", spoken_name(first), played=HOUR_AGO), _row("bad", spoken_name(others[0]), rating=-1)]
    arranged = {choir_of_group(said, shelf, lambda: True, seed) for seed in range(30)}
    assert arranged == {(None, spoken_name(title)) for title in others[1:]}  # отвергнутую заново не раскладывают
    assert choir_of_group(said, shelf, lambda: False, 5) == (shelf[0], "")  # нельзя раскладывать — споют готовую


@pytest.mark.parametrize("said", ["щедрик", "катюшу", "какую-нибудь песню", ""])
def test_other_orders_are_not_of_a_group(said):
    assert choir_of_group(said, [_row("a", said, "новогодняя песня")], _never, 5) == (None, "")


# ── Заказ целиком ─────────────────────────────────────────────────────────────────────────────────────────────────────


def _sung(stand, text, words=None):  # noqa: F811
    return stand.req.execute(intent="melody", text=words or text, heard_text=text, turn_id=None)


def test_ready_choirs_of_the_group_take_turns(stand):  # noqa: F811
    """Песню выбрала модель, а человек просил любую: поют по очереди."""
    ready = {_choir(stand.lib, "Чунга-чанга", ["чунга чанга"], "a"), _choir(stand.lib, "Антошка", ["антошка"], "b")}
    _choir(stand.lib, "Марио", ["марио"], "c")
    results = [_sung(stand, "спой хором детскую песню", "спой хором антошку") for _ in range(4)]
    order = [result.data["library_id"] for result in results]
    assert set(order) == ready and order[:2] == order[2:]
    assert not stand.jobs


def test_the_next_song_of_the_group_is_arranged_when_all_were_sung(stand, monkeypatch):  # noqa: F811
    ready = _choir(stand.lib, "Чунга-чанга", ["чунга чанга", "детская песня"])
    stand.lib.meta.set_rating(ready, 1)
    monkeypatch.setattr(gen_library, "utc_iso", lambda: HOUR_AGO)
    assert _ask(stand, "спой хором детскую песню").data["library_id"] == ready
    searched, search = [], co.asked_piece
    monkeypatch.setattr(co, "asked_piece",
                        lambda tool, name, judge: searched.append(name) or search(tool, "валькирии", judge))
    result = _ask(stand, "спой хором детскую песню")
    assert result.success and result.data["pending"] == gc.KIND, result
    assert len(searched) == 1 and searched[0] in map(spoken_name, _titles("детскую песню"))
    # пока она раскладывается, поёт готовая, а не отказ
    assert _ask(stand, "спой хором другую детскую песню").data["library_id"] == ready
    stand.jobs[0]()
    assert searched[0] in stand.maker.named(searched)["tags"]  # в следующий раз она готова


def test_new_words_to_a_tune_are_not_an_order_of_a_group(stand):  # noqa: F811
    _choir(stand.lib, "Щедрик", ["щедрик", "новогодняя песня"])
    result = _ask(stand, "спой хором песню про ёлочку под новогоднюю мелодию")
    assert not result.success and result.data["message"] == co.refusal_text("words")  # сочинять в стенде некому


# ── Названия, по которым ищут ноты ────────────────────────────────────────────────────────────────────────────────────


@pytest.fixture(scope="module")
def search(tmp_path_factory):
    """Настоящий поиск по архиву робота, без модели."""
    folder = tmp_path_factory.mktemp("choir_groups")
    library = RtttlLibrary(db_path=str(folder / "voice_memory.db"))
    pieces = piece_chain(library, score_catalog(folder, ()))
    return SimpleNamespace(_slots=slot_parser(library, None, pieces, Model()), _pieces=pieces, _seed=lambda: 5)


def test_every_song_of_the_groups_is_found_by_its_title(search):
    """Название — из файла, а ноты ищет обычный поиск. Не нашлась бы — робот ответил бы «не нашёл ноты» песни, о которой
    его не просили. Под названиями находки хор ляжет на полку, и там его узнают: второй раз песню не раскладывают."""
    ours = {str(song["names"][0]): slug(song["names"][0]) for song in songs()}
    names = {**ours, **{title: name for name, title in _CHRISTMAS.items()}}
    found = {title: asked_piece(search, spoken_name(title)) for title in names}
    assert [title for title, pick in found.items() if pick is None] == []
    assert {title: found[title][0].melody_id for title in ours} == ours
    pieces = {title: piece_of(search, pick[0], (spoken_name(title),)) for title, pick in found.items()}
    shelved = {title: {song for name in piece.names for song in called(name)} for title, piece in pieces.items()}
    assert shelved == {title: {name} for title, name in names.items()}


def test_the_carols_of_the_archive_are_called_as_in_the_archive(search):
    records = {name: search._pieces.record(name)["title"] for name in _CHRISTMAS}  # noqa: SLF001
    assert records == _CHRISTMAS == {name: title_of(name) for name in _CHRISTMAS}
    assert set(_CHRISTMAS) <= set(group("новогоднюю песню"))
