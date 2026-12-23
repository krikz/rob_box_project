"""«Что играет / когда будет X»: вопрос узнаёт грамматика, факты отвечает снимок плеера, а не LLM (06.10: «Марио
реально играет», когда звучал Тетрис). Здесь — фраза → интент, факты снимка → атрибуты ``<music_state>``, факты деки →
ответ про одиночный трек (``get_music_state``). Ответ диджея про сет и «когда будет X» проверяют
``src/rob_box_mcp_tools/test/test_engine_dj_lines.py`` и ``test_dj_line.py`` ядра."""

from __future__ import annotations

import pytest
from rob_box_dialog.music_state import MusicStateMemory
from rob_box_dialog_host.media_phrases import NOTHING_PLAYING_TEXT, now_playing_track_text
from rob_box_dialog_host.music_player_state import build_music_state_payload, parse_music_state

from rob_box_voice.core.media_command_grammar import MediaIntent, parse_media_command

FACTS = {"enabled": True, "theme": "Марио, Тетрис, Аладдин", "track_no": 2, "tracks": 4, "melody": "Тетрис",
         "next_melodies": ["Аладдин"], "not_found": ["Марио"], "title": "«Тетрис» · трек 2 из 4"}


def _snap(dj=FACTS):
    return parse_music_state(build_music_state_payload(playing=True, track_id="s:02:B:x", form_ends_at=None,
                                                       dj=dj, ts=100.0))


@pytest.mark.parametrize("text", [
    "что сейчас играет",
    "что играет",
    "робот что играет",
    "а что это за трек",
    "какая мелодия играет",
    # живой лог #3613: на эти вопросы при ``[music] started req99682…`` LLM сказала «в плеере тишина»
    "что ты включил",
    "а раскажи что ты сейчас включил",
    "скажи какой трек играет",
])
def test_question_about_the_track_is_now_playing(text):
    command = parse_media_command(text)
    assert command.intent is MediaIntent.NOW_PLAYING and command.name == ""


@pytest.mark.parametrize("text,name", [
    ("когда будет марио", "марио"),
    ("где марио все его треки", "марио"),
    ("когда будет аладдин", "аладдин"),
    ("когда будет тетрис", "тетрис"),
    ("где тетрис", "тетрис"),
    # грамматика не знает, что есть в сете: чужое имя она тоже отдаёт именем
    ("где мой телефон", "телефон"),
    ("когда ужин", "ужин"),
])
def test_question_about_a_name_keeps_the_name(text, name):
    command = parse_media_command(text)
    assert command.intent is MediaIntent.NOW_PLAYING and command.name == name


@pytest.mark.parametrize("text", ["где ты", "что ты умеешь", "сделай погромче", "поставь тетрис"])
def test_other_phrases_are_not_now_playing(text):
    assert parse_media_command(text).intent is not MediaIntent.NOW_PLAYING


# ── факты сета из снимка → ``<music_state>`` ───────────────────────────────────────────────────────────────────────


def test_music_state_shows_melody_facts_to_llm():
    memory = MusicStateMemory()
    memory.observe_state(_snap())
    tag = memory.section(now=100.0)
    assert tag["melody"] == "Тетрис" and tag["next_melodies"] == "Аладдин" and tag["not_found"] == "Марио"
    assert tag["track"] == "«Тетрис» · трек 2 из 4" and tag["set_tracks"] == "4"


#: Живой прогон 06.10: «когда будет Тетрис?» на треке 2 из 2 — LLM ответила «Тетрис будет следующим».
LAST = {"enabled": True, "theme": "Марио, Тетрис", "track_no": 2, "tracks": 2, "melody": "Super Mario World",
        "played": [[1, "Тетрис"]], "next_melodies": [], "next_known": False, "not_found": [],
        "title": "«Super Mario World» · трек 2 из 2"}


def test_played_melodies_reach_music_state():
    memory = MusicStateMemory()
    memory.observe_state(_snap(LAST))
    assert memory.section(now=100.0)["played"] == "1: Тетрис"


# ── #3613: одиночный трек и пьеса деки — «что играет» отвечает код по фактам владельца плеера ───────────────────────

#: Свой синт-трек (#4060): названия нет - ``title`` это метка деки «тема · темп», слова заказа в ``name`` не кладутся.
CLUB = {"enabled": False, "title": "космос · 124 BPM", "source": "synth", "style": "club",
        "bpm": 124, "started_at": 40.0}
PIECE = {"enabled": False, "title": "Toccata", "name": "Toccata, Бах", "source": "piece", "bpm": 96,
         "instrument_played": "organ", "started_at": 70.0, "length_s": 120.0}


def _answer(facts, now=100.0):
    """Ответ на «что играет» по фактам деки; время считает код, как ``PlayerOwner.now_playing``."""
    deck = {**facts, "playing": True}
    if "started_at" in facts:
        deck["elapsed_s"] = now - facts["started_at"]
        if "length_s" in facts:
            deck["remaining_s"] = facts["length_s"] - deck["elapsed_s"]
    return now_playing_track_text(deck)


def test_nothing_playing():
    assert now_playing_track_text({"playing": False}) == NOTHING_PLAYING_TEXT


def test_live_3613_single_club_track_is_named_by_code():
    assert _answer(CLUB) == ("Сейчас играет музыка — клуб, синтез Ренардо, 124 удара в минуту. "
                             "Играет уже 1 минуту и повторяется, пока не скажешь «стоп».")


def test_4060_order_words_of_an_old_server_are_not_the_title_of_the_club_track():
    """Живой 28.10: слова заказа в ``name`` старого сервера («какую нибудь спокойную музыку») названием не служат."""
    say = _answer({**CLUB, "name": "какую нибудь спокойную музыку"})
    assert say == _answer(CLUB) and "спокойную" not in say


def test_piece_says_source_instrument_and_time_left():
    assert _answer(PIECE) == ("Сейчас играет «Toccata, Бах» — пьеса по нотам партитуры, 96 ударов в минуту, на органе. "
                              "Играет уже 30 секунд, осталось 1 минута 30 секунд.")


def test_piece_author_stays_outside_the_quotes_like_the_launch_phrase():
    """Живой прогон 13.10: запуск «Ставлю «…Toccata», Louis Vierne.» — ответ «что играет» называет так же."""
    say = _answer({**PIECE, "name": "Toccata", "composer": "Louis Vierne"})
    assert say.startswith("Сейчас играет «Toccata», Louis Vierne — пьеса по нотам партитуры")


def test_music_state_tag_tells_llm_the_piece_ends_and_its_source():
    """``<music_state>`` для хода LLM: пьеса — один проход (``repeat=once``, сколько осталось), источник — из снимка."""
    memory = MusicStateMemory()
    memory.observe_state(_snap(PIECE))
    tag = memory.section(now=100.0)
    assert tag["repeat"] == "once" and tag["ends_in_s"] == "90" and tag["source"] == "piece"
    memory.observe_state(_snap(CLUB))
    assert memory.section(now=100.0)["repeat"] == "loop"


def test_old_snapshot_without_facts_still_names_the_title():
    """Снимок без фактов заказа (сервер старее подписчика) — название из ``title``, без выдумок об источнике."""
    assert _answer({"enabled": False, "title": "космос · 124 BPM"}) == "Сейчас играет «космос · 124 BPM»."


def test_4060_single_generated_cover_track_is_told_by_title_original_and_style():
    say = _answer({"enabled": False, "name": "Тихий вечер", "source": "generated", "style": "rock",
                   "cover": "Группа крови", "bpm": 60.0, "started_at": 40.0, "track_id": "gen_abc_1",
                   "library_id": "a1b2c3"})
    assert say == ("Сейчас играет «Тихий вечер» — сгенерированный трек из библиотеки, кавер на «Группа крови», рок. "
                   "Играет уже 1 минуту и повторяется, пока не скажешь «стоп».")
    assert "gen_abc_1" not in say and "60" not in say
