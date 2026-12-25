"""#3609 — сет, за темой которого стоят наши песни: «новогодний», «сет из советских мультфильмов», «Шаинский».

Слов такой темы в названиях нет: поиск не находил ничего, и сет играл строку таблицы тем (новогодний — четыре
мелодии) или случайный пул. Песни берутся по меткам, авторам и фильмам файла песен (:func:`ru_song_groups.set_group`).
"""

from __future__ import annotations

import random
from types import SimpleNamespace

import pytest

from rob_box_mcp_tools.core.rtttl_library import RtttlLibrary, _default_archive
from rob_box_mcp_tools.core.rtttl_ru import slug, songs
from rob_box_mcp_tools.core.ru_song_groups import group_words, set_group, set_songs
from rob_box_mcp_tools.engine.engine_tools import (DjSetTool, library_melodies, library_records, theme_finder,
                                                   theme_finders)
from rob_box_mcp_tools.engine.piece_cover import theme_covers
from rob_box_mcp_tools.engine.search import THEME_LIST_HOOKS, genre_hooks, theme_search
from rob_box_mcp_tools.engine.theme_grounding import heard_theme, names_theme
from rob_box_music.theme import seeded_profile

from .test_engine_session import _rig, _started

pytestmark = pytest.mark.unit

#: Песни файла, которые сет сыграет: такт у его треков — четыре четверти.
SONGS = {slug(song["names"][0]): song for song in songs() if song["meter"] == "4/4"}
WALTZES = {slug(song["names"][0]) for song in songs() if song["meter"] == "3/4"} | {"wewishyo"}
#: Новогодние рингтоны архива — в той же группе.
CAROLS = {"jinglebe_6", "lastchri_5", "letitsno_2"}


@pytest.fixture(scope="module")
def library(tmp_path_factory):
    return RtttlLibrary(db_path=str(tmp_path_factory.mktemp("set_groups") / "voice_memory.db"))


@pytest.fixture(scope="module")
def of_set(library):
    """Поиск мелодий по теме сета."""
    return theme_finder(lambda: library, groups=True)


def _tagged(*tags, without=("christmas",)):
    """Песни файла со всеми метками ``tags`` и ни с одной из ``without``."""
    return {name for name, song in SONGS.items() if {*tags} <= {*song["tags"]} and not {*without} & {*song["tags"]}}


# ── Песни темы ────────────────────────────────────────────────────────────────────────────────────────────────────────


@pytest.mark.parametrize(("expected", "themes"), [
    (_tagged("christmas", without=[]) | CAROLS, ["новогодний", "новый год", "новогодняя ночь", "ёлочный", "рождество"]),
    (_tagged("kids"), ["детский", "для детей", "детские песни", "детский праздник", "внуков"]),
    (_tagged("tv"), ["мультфильмы", "мультиков", "мультяшный"]),
    (_tagged("war"), ["военные песни", "военных лет", "патриотический", "девятое мая", "дню победы"]),
    (_tagged("folk", without=["world"]), ["русских народных"]),
    (_tagged(without=["world", "kids", "christmas"]), ["русский", "русские песни", "русская вечеринка"]),
    (_tagged("kids", "christmas", without=[]), ["детей новый год"]),
    ({name for name, song in SONGS.items() if song["artist"] == "Владимир Шаинский"}, ["шаинский", "песни шаинского"]),
])
def test_the_theme_calls_the_songs_of_the_kind(expected, themes):
    assert len(expected) >= 4
    assert {theme: set(set_songs(theme)) for theme in themes} == dict.fromkeys(themes, expected)


def test_a_waltz_is_no_track_of_a_set():
    """«В землянке» и «Синий платочек» — на три четверти."""
    themes = ("военных лет", "новогодний", "русский", "советский", "фильмы")
    assert not WALTZES & {name for theme in themes for name in set_songs(theme)}
    assert set_songs("в землянке") == ()


@pytest.mark.parametrize("theme", [
    "классика", "рок", "русский рок", "космос", "новый", "праздник", "вечеринка", "любовь", "весёлые песни", "",
])
def test_other_themes_are_not_about_our_songs(theme):
    assert set_songs(theme) == ()


def test_the_named_song_opens_the_set_and_the_others_change_places(library):
    """Иначе все новогодние сеты начинались бы с одной песни."""
    first = {set_group(library, "ёлочка", random.Random(seed))[0] for seed in range(5)}
    assert first == {slug("В лесу родилась ёлочка")}
    orders = {set_group(library, "новогодний", random.Random(seed)) for seed in range(5)}
    assert len({order[0] for order in orders}) > 1
    assert {frozenset(order) for order in orders} == {frozenset(set_songs("новогодний"))}


def test_a_library_of_its_own_archive_has_only_its_songs(tmp_path):
    own = RtttlLibrary(str(tmp_path / "voice_memory.db"), str(_default_archive()))
    assert set(set_group(own, "новогодний")) == CAROLS


# ── Тема из реплики ───────────────────────────────────────────────────────────────────────────────────────────────────


@pytest.mark.parametrize(("said", "theme"), [
    ("включи сет из советских песен", "советских"),
    ("включи сет из песен военных лет", "военных лет"),
    ("сыграй сет из советских мультфильмов", "советских мультфильмов"),
    ("включи сет из песен шаинского", "шаинского"),
    ("сет для внуков", "внуков"),
    ("сет на девятое мая", "девятое мая"),
    ("включи сет из гостьи из будущего", "гостьи будущего"),
    ("сделай сет из новогодних и детских песен", "новогодних и детских"),
    ("включи шаинского на полчаса", "шаинского"),  # слова «сет» нет: тему держит сама группа
    ("сет для вечеринки", ""),  # повод — не тема
    ("сет для знатоков музыки", ""),
])
def test_the_words_of_the_group_are_the_theme(said, theme):
    heard = heard_theme(said)
    assert heard == theme
    assert names_theme(heard, said) is bool(theme)


@pytest.mark.parametrize(("said", "words"), [
    ("сет из советских песен", "советских"),
    ("песни военных лет для гостей", "военных лет"),
    ("музыка из гостьи из будущего", "гостьи из будущего"),  # предлог внутри названия
    ("сет для знатоков музыки", ""),
])
def test_only_the_words_of_the_group_are_taken(said, words):
    heard = said.split()
    assert " ".join(heard[at] for at in sorted(group_words(heard))) == words


# ── Мелодии темы ──────────────────────────────────────────────────────────────────────────────────────────────────────


@pytest.mark.parametrize("theme", [
    "новогодний", "детский", "советские мультфильмы", "шаинский", "дед мороз", "русский",
])
def test_a_set_plays_the_songs_of_its_theme(of_set, theme):
    hits = of_set(theme)
    assert set(hits.names) <= set(set_songs(theme))
    assert len(hits.names) == len(set(hits.names)) == min(len(set_songs(theme)), THEME_LIST_HOOKS)
    assert hits.named and not hits.exact and not hits.missing
    assert not any(part.terms for part in hits.query.parts)  # «новогодний» в названии партитуры — чужая пьеса


@pytest.mark.parametrize(("theme", "song"), [
    ("простоквашино", "Кабы не было зимы"),
    ("гостьи будущего", "Прекрасное далёко"),
    ("приключения электроника", "Крылатые качели"),
    ("спокойной ночи", "Спят усталые игрушки"),  # часть названия
])
def test_a_film_with_one_song_is_that_song(of_set, theme, song):
    hits = of_set(theme)
    assert (hits.names, hits.exact) == ((slug(song),), True)


def test_a_part_of_the_title_calls_every_song_of_the_film(of_set):
    hits = of_set("ивана васильевича")
    assert {SONGS[name]["from"][0] for name in hits.names} == {"Иван Васильевич меняет профессию"}
    assert len(hits.names) == 2 and not hits.exact


@pytest.mark.parametrize("theme", ["электроника", "солнце", "погода", "будущее", "судьба"])
def test_a_word_of_a_film_title_is_not_the_film(of_set, library, theme):
    """Стиль и обычное слово: «Приключения **Электроника**», «Белое **солнце** пустыни», «**Ну**, погоди»."""
    assert of_set(theme).names == theme_search(library, theme).names
    assert not set(of_set(theme).names) & SONGS.keys()


def test_a_list_of_groups_takes_them_by_turns(of_set):
    hits = of_set("новогодние и детские песни")
    christmas, kids = set(set_songs("новогодние")), set(set_songs("детские"))
    assert len(hits.parts) == 2 and not hits.missing
    assert set(hits.parts[0]) <= christmas and set(hits.parts[1]) <= kids
    assert [name in christmas for name in hits.names[:6]] == [True, False] * 3


@pytest.mark.parametrize(("theme", "kind"), [
    ("тетрис, детские песни, марио", "детские песни"),
    ("ссср и марио", "ссср"),  # по слову «ссср» в архиве лежит безымянный гимн
])
def test_a_group_is_a_part_of_a_list(of_set, theme, kind):
    hits = of_set(theme)
    ours = [part for part in hits.parts if SONGS.keys() & {*part}]
    assert len(ours) == 1 and {*ours[0]} <= {*set_songs(kind)}
    assert not hits.missing
    assert [bool(part.terms) for part in hits.query.parts if part.text == kind] == [False]


def test_movies_are_ours_and_the_worlds(of_set, library):
    hits = of_set("музыка из фильмов")
    ours, world = set(set_songs("фильмы")), set(genre_hooks(library, "movie"))
    assert [name in ours for name in hits.names[:6]] == [True, False] * 3
    assert set(hits.names) <= ours | world


def test_the_bridge_and_a_track_know_the_group_too(library):
    """А одну песню сыграем и на три четверти."""
    of_set, of_piece, bridge, of_track = theme_finders(lambda: library, None)
    assert {frozenset(find("военные песни").names) for find in (of_set, bridge, of_track)} == {
        frozenset(set_songs("военные песни"))}
    assert WALTZES & set(of_piece("военную песню").names)


# ── Сет ───────────────────────────────────────────────────────────────────────────────────────────────────────────────


def test_the_set_starts_with_our_songs(library, of_set):
    rig = _rig()
    dj = DjSetTool(None, rig.owner, melodies=library_melodies(lambda: library), finder=of_set, seed=lambda: 7)
    data = dj.execute(action="start", heard_text="включи сет из советских мультфильмов").data
    assert (data["theme"], data["theme_source"]) == ("советских мультфильмов", "theme")
    songs_of_theme = set(set_songs(data["theme"]))
    rig.clock.run_until(rig.clock.beat + 2)
    assert _started(rig)[0]["track_id"] == data["track_id"]
    assert set(dj.theme_profile(data["theme"]).hook_ids[:len(songs_of_theme)]) == songs_of_theme


@pytest.mark.parametrize(("theme", "first"), [
    ("новогодний", slug("В лесу родилась ёлочка")),
    ("снегопад", "jinglebe_6"),  # не о наших песнях: главная — первая мелодия строки таблицы тем
])
def test_covers_of_a_group_have_no_main_song(library, theme, first):
    """Каверы новогоднего сета всегда начинались бы с «Jingle Bells», какая бы песня ни стояла первой."""
    found = (slug("В лесу родилась ёлочка"), "letitsno_2", "jinglebe_6")
    profile = seeded_profile("новогодний", found=found, exact=False)
    dj = SimpleNamespace(theme_profile=lambda _theme, find=None: profile, quick_find=None, _scores=None)
    covers = theme_covers(dj, theme, 7, records=library_records(lambda: library))
    assert profile.row == "winter"
    assert (covers[0][0].material, len(covers)) == (first, 3)
