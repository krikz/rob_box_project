"""#3609 — английское название, записанное русскими буквами, узнаётся по звукам (``core.title_sound``).

Данные — не выдумка: 248 известных песен 26.12.2026 произнёс синтез («сыграй Stairway to Heaven»), а записало
распознавание с настройками робота («с тейрвой ту хэвон»): ``data/heard_titles_2026_12_26.tsv``. Архив — настоящий;
партитур, где есть ещё десятка три этих песен, в машине тестов нет.
"""

from __future__ import annotations

from pathlib import Path

import pytest

from rob_box_mcp_tools.core.rtttl_library import RtttlLibrary
from rob_box_mcp_tools.core.title_sound import SURE, SoundName, TitleSounds, name_sound
from rob_box_mcp_tools.engine.heard_title import archive_names

pytestmark = pytest.mark.unit

HEARD = [line.split("\t") for line in
         (Path(__file__).parent / "data/heard_titles_2026_12_26.tsv").read_text(encoding="utf-8").splitlines()]


@pytest.fixture(scope="module")
def sounds(tmp_path_factory):
    library = RtttlLibrary(db_path=str(tmp_path_factory.mktemp("sounds") / "voice_memory.db"))
    return TitleSounds(archive_names(library, None))


def _letters(name):
    return "".join(letter for letter in name.lower() if letter.isalnum())


def _same_song(title, name):
    """Одна песня: архив пишет её и «Other Side», и «Staying Alive», и «7 Nation Army»."""
    got = name.title or name.artist
    return _letters(got) == _letters(title) or TitleSounds([SoundName(got)]).nearest(title).edits <= SURE


def test_songs_said_in_russian_letters_are_recognised(sounds):
    """Из 248 песен уверенно узнаны хотя бы 140, и ни одна не принята за другую."""
    found = [(title, heard, sounds.nearest(heard)) for title, heard in HEARD]
    sure = [(title, heard, hit.name) for title, heard, hit in found if hit is not None and hit.sure]
    assert [(title, heard, name) for title, heard, name in sure if not _same_song(title, name)] == []
    assert len(sure) >= 140


@pytest.mark.parametrize("heard, title", [
    ("с тейрвой ту хэвон", "Stairway To Heaven"), ("лэд пит сноу", "Let It Snow"),
    ("хаутелл калифорния", "Hotel California"), ("смэлс лайк тин спирит", "Smells Like Teen Spirit"),
    ("мамба намбер файв", "Mambo"), ("вэлкам ту зе найт", ""),
])
def test_words_run_together_or_fall_apart(sounds, heard, title):
    """Границы слов у распознавания свои: сверяется вся фраза, без пробелов."""
    hit = sounds.nearest(heard)
    assert hit is not None and (title in hit.name.title if title else not hit.sure)


@pytest.mark.parametrize("heard, artist", [
    ("депешмоут", "Depeche Mode"), ("зе битлз", "The Beatles"), ("майкл джексон", "Michael Jackson"),
    ("ганс эн роузес", "Guns N' Roses"), ("ред хот чили пепперс", "Red Hot Chili Peppers"),
])
def test_artists_are_recognised_too(sounds, heard, artist):
    hit = sounds.nearest(heard)
    assert hit.sure and _letters(hit.name.artist or hit.name.title) == _letters(artist)


@pytest.mark.parametrize("heard, title, artist", [
    ("металлика энтер сэндман", "Enter Sandman", "Metallica"),
    ("энтер сэндман металлика", "Enter Sandman", "Metallica"),
    ("нирвана кам азьйюа", "Come As You Are", "Nirvana"),
])
def test_the_artist_may_stand_on_either_side(sounds, heard, title, artist):
    hit = sounds.nearest(heard)
    assert hit.sure and (hit.name.title, hit.name.artist) == (title, artist)


@pytest.mark.parametrize("order", [
    "лунную сонату", "полёт шмеля", "три белых коня", "гимн северной кореи", "весёлую песенку для игорька",
    "пять минут", "что-нибудь спокойное", "музыку из старого фильма", "луна", "зима", "белый", "солнце", "мечта",
])
def test_russian_orders_are_not_taken_for_english_titles(sounds, order):
    """Уверенно узнаётся разве что русская песня библиотеки — под своим же именем («Пять минут»)."""
    hit = sounds.nearest(order)
    assert hit is None or not hit.sure or hit.name.title.lower() == order


def test_sounds_of_a_name():
    assert name_sound("Silent Night") == name_sound("сайлент найт").replace("e", "a", 1)
    assert name_sound("Mambo No. 5") == name_sound("mambo no five")  # цифру называют словом
    assert name_sound("Señorita") == name_sound("Senorita")
    assert name_sound("джаз") == name_sound("jazz").replace("e", "a")  # «дж» — один звук
    assert name_sound("!!!") == "" and TitleSounds([SoundName("!!!")]).nearest("что угодно") is None


def test_the_best_known_of_equal_names_wins():
    names = [SoundName("Mama", "Rare"), SoundName("Mama", known=1), SoundName("Mamma", known=7)]
    assert TitleSounds(names).nearest("мама").name == SoundName("Mamma", known=7)
