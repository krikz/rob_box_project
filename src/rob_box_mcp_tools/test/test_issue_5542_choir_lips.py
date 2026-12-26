"""Губы под пение (#5542): код гласной на каждые 40 мс записи хора — из нот и слогов раскладки, лежит рядом с mp3.

Раньше под песню рот открывался одной «а»: о том, что поётся, лицо знало только громкость (``dj.choir_levels``).
"""

from __future__ import annotations

import json
from itertools import groupby
from pathlib import Path
from types import SimpleNamespace

import pytest

from rob_box_mcp_tools.engine.gen import choir as gc
from rob_box_mcp_tools.engine.gen.choir_lips import LIPS_FILE, choir_vowels, kept_vowels
from rob_box_mcp_tools.engine.gen.library_play import play_library_track
from rob_box_music.arrange.choir import LA, OOH, ChoirPlan, ChoirSong, Clip, Sound, Voice

from .test_choir_levels import _library
from .test_engine_player_owner import FakeAdapter, _owner
from .test_issue_5542_choir_order import RIDE_HEARD, Render, _ask, stand  # noqa: F401 — фикстура

pytestmark = pytest.mark.unit

SONG = ChoirSong(60.0, 4.0, 0, "major", ((60, 0.0, 8.0),))  # доля — секунда, 25 окон


def _word(onset, nucleus, coda=""):
    """Слог слова, как его отдаёт движок."""
    start, end = ([{"ipa": sign, "stress": 0} for sign in signs] for signs in (onset, coda))
    raw = {"text": "", "onset": start, "nucleus": {"ipa": nucleus, "stress": 1}, "coda": end, "wordEnd": True,
           "phraseEnd": False}
    return Sound("", raw=json.dumps(raw))


def _voice(group, *notes, at=0.0):
    return Voice(group, Clip("female", tuple((60, *note) for note in notes)), at, group, 0.0)


def _codes(*voices, seconds=4.0, start_s=0.0):
    return choir_vowels(ChoirPlan(SONG, 1, voices), start_s, seconds)


def _runs(codes):
    return [(code, len(list(same))) for code, same in groupby(codes)]


def test_the_vowel_of_the_note_sounds_from_its_beat():
    codes = _codes(_voice("lead", (0.0, 1.0, LA), (1.0, 1.0, OOH), at=1.0), start_s=0.4)
    assert _runs(codes) == [("0", 35), ("1", 25), ("4", 25), ("0", 15)]


@pytest.mark.parametrize("nucleus, code", [("a", "1"), ("oʊ", "2"), ("ɛ", "3"), ("ʊ", "4"), ("ɨ", "5"), ("i", "5")])
def test_words_open_the_mouth_by_their_vowels(nucleus, code):
    assert set(_codes(_voice("lead", (0.0, 1.0, _word("s", nucleus))), seconds=1.0)) == {code}


def test_lips_shut_before_the_vowel_and_at_the_end_of_the_syllable():
    codes = _codes(_voice("lead", (0.5, 0.5, _word(("p", "r"), "a")), (1.0, 0.5, _word("d", "o", "m"))), seconds=2.0)
    assert _runs(codes) == [("0", 10), ("6", 2), ("1", 13), ("2", 11), ("6", 2), ("0", 12)]


def test_the_singer_leads_the_mouth_and_the_choir_fills_his_long_rests():
    lead = _voice("lead", (0.0, 1.0, LA), (1.2, 0.8, _word("t", "e")))
    choir = _voice("voices", (0.0, 4.0, OOH))
    amp = _voice("amp", (0.0, 4.0, _word("", "i")))
    assert _runs(_codes(lead, choir, amp)) == [("1", 30), ("3", 20), ("4", 50)]  # вдох в 0,2 с — ещё «а»


def test_nobody_sings_nobody_moves_the_lips():
    assert set(_codes()) == {"0"} and len(_codes(seconds=1.01)) == 26


# ── рядом с записью и в снимке деки ──

class LipRender(Render):
    """Подставной счёт, который кладёт рядом с mp3 губы."""

    def __call__(self, cmd, **options):
        order = json.loads(Path(cmd[-1]).read_text(encoding="utf-8"))
        Path(order["out"]).with_name(LIPS_FILE).write_text("0112", encoding="ascii")
        return super().__call__(cmd, **options)


def test_the_lips_are_kept_with_the_record(stand):  # noqa: F811
    stand.render = LipRender()
    _ask(stand, RIDE_HEARD)
    stand.jobs.pop()()
    row = stand.maker.shelf()[0]
    mp3 = stand.lib.root_dir / str(row["id"]) / "track.mp3"
    assert row["kind"] == gc.KIND and mp3.is_file() and kept_vowels(str(mp3)) == "0112"


@pytest.mark.parametrize("kept, told", [("0110", "01100000"), ("011222222222", "01122222"), (None, None), ("да", None)])
def test_the_playing_choir_tells_the_vowels_with_the_loudness(tmp_path, kept, told):
    if kept is not None:
        (tmp_path / LIPS_FILE).write_text(kept, encoding="utf-8")
    adapter = FakeAdapter()
    owner, states, _, _ = _owner(adapter)
    assert play_library_track(SimpleNamespace(_player_owner=owner), _library(tmp_path), "song").success
    adapter.fire()
    dj = json.loads(states[-1])["dj"]
    assert dj["choir_levels"] == "00999000" and dj.get("choir_vowels") == told
