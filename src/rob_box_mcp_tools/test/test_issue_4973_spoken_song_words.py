"""#4973: слова, сказанные голосом одной строкой («спой песню с этими словами: …»), поются дословно.

После STT у речи нет переводов строк: ``song_request`` клал хвост после «этими словами» в ``SongRequest.lyrics``
одной строкой, ``given_song`` звал ``check_song`` - «строк мало: нужно от 6, есть 1», и человек слышал отказ вместо
песни со своими словами. Теперь такие слова бьются на строки по клаузам; сами слова не меняются.
"""

from __future__ import annotations

import pytest

from rob_box_mcp_tools.engine.gen.song import (MIN_LINES, TITLE_MAX, SongFailed, SongRequest, given_song,
                                               lyrics_prompt, song_title, spoken_lines)
from rob_box_mcp_tools.engine.song_order import song_request

pytestmark = pytest.mark.unit

WORDS = ("Зима пришла в наш тихий город, снег ложится на дома, фонари горят как звёзды, и на улице темно, "
         "ветер воет за окошком, а в печи трещит огонь.")


def _args(heard: str, text: str = "песня про зиму") -> tuple:
    return ("song", text, "", "pop", "turn-4973", heard)


def test_spoken_words_after_phrase_become_a_song_word_for_word():
    """Голосом «спой песню с этими словами: …» - песня из этих слов, строки по клаузам."""
    request = song_request(_args(f"спой песню с этими словами: {WORDS}"), "pop")
    assert request.lyrics.rstrip(".") == WORDS.rstrip(".")  # хвост после фразы - как сказан, одной строкой
    song = given_song(request)
    lines = song.lyrics.splitlines()
    assert len(lines) >= MIN_LINES
    assert " ".join(lines) == request.lyrics  # слова и порядок те же, поменялись только переводы строк
    assert lines[0] == "Зима пришла в наш тихий город," and lines[-1].startswith("а в печи трещит огонь")


def test_few_words_are_not_a_ready_text_the_song_is_written_with_them():
    """Слово владельца 19.12 16:40Z: «иногда интересно, чтобы он сочинил, используя слова, если там пара слов
    всего». Пара слов после «с этими словами» - не готовый текст (раньше - отказ «строк мало»): песню пишет LLM,
    и слова человека названы ей как обязательные."""
    request = song_request(_args("спой песню с этими словами: зима пришла, снег идёт"), "pop")
    assert request.lyrics == "" and request.words == "зима пришла, снег идёт"
    prompt = lyrics_prompt(request, "ru")
    assert "Слова человека — они должны прозвучать в песне: зима пришла, снег идёт" in prompt


def test_ready_words_stay_verbatim_and_carry_no_extra_words_request():
    """Слова, которых хватает на песню, - как раньше, дословно; поля «сочини с ними» у них нет."""
    request = song_request(_args(f"спой песню с этими словами: {WORDS}"), "pop")
    assert request.lyrics and request.words == ""
    assert "должны прозвучать" not in lyrics_prompt(request, "ru")


def test_ready_text_that_is_too_short_is_still_refused_by_the_check():
    """Готовый текст, поданный как слова песни напрямую (не хвост фразы), проверку не обходит."""
    with pytest.raises(SongFailed):
        given_song(SongRequest("зима", "pop", "", "зима пришла,\nснег идёт"))


def test_multiline_words_are_kept_as_they_are():
    """Многострочные слова (Telegram) - как поданы, без перебивки."""
    lyrics = "\n".join(part.strip() for part in WORDS.split(","))
    assert spoken_lines(lyrics) == lyrics
    request = song_request(_args("", text=lyrics), "pop")
    assert given_song(request).lyrics == lyrics.strip()


def test_title_from_the_words_is_cut_at_a_clause_not_mid_word():
    """Живьём 19.12 (заказ через Suno): тема — сами слова песни, и название было «Зима пришла в наш тихий город, снег
    ложи» — так робот его и произнёс. Теперь — первая клауза."""
    heard = f"сгенерируй песню через Суно с этими словами: {WORDS}"
    request = song_request(_args(heard, text=WORDS.rstrip(".")), "pop")
    assert given_song(request).title == "Зима пришла в наш тихий город"


@pytest.mark.parametrize("theme, title", [
    ("песня про зиму", "песня про зиму"),
    ("Очень длинное название без запятых которое никак не помещается в сорок знаков",
     "Очень длинное название без запятых"),
    ("  Короткая тема.  ", "Короткая тема."),
    ("", ""),
])
def test_song_title_never_breaks_a_word(theme, title):
    assert song_title(theme) == title and len(song_title(theme)) <= TITLE_MAX
