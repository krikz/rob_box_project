"""#3609 — «включи гранж на две минуты», «сочини песню на пять минут»: срок у записи.

Запись кончается вместе с файлом, поэтому срок она набирает целыми повторами. ``request_music``, ``play_library_track``,
``BridgeHold`` и ``PlayerOwner`` настоящие, на симуляторе клока; файлы, KIE и ffmpeg — фейковые.
"""

from __future__ import annotations

import math

import pytest

from rob_box_mcp_tools.base import MCPToolResult
from rob_box_mcp_tools.engine.gen import gen_session as gs
from rob_box_mcp_tools.engine.gen.audio import repeated
from rob_box_mcp_tools.engine.gen.cover import CoverResult
from rob_box_mcp_tools.engine.gen.instrumental import InstrumentalResult
from rob_box_mcp_tools.engine.gen.library import GeneratedMusicLibrary
from rob_box_mcp_tools.engine.gen.song import SURE_REPEAT, SongRequest, SongResult, done_text
from rob_box_mcp_tools.engine.instrumental_order import InstrumentalOrder
from rob_box_mcp_tools.engine.song_order import song_request
from rob_box_music.model import AudioTrack

from . import test_adr0158_pr4_cover as covers
from . import test_adr0158_pr7_song as songs
from .test_adr0158_pr8_gen_set import fake_ffmpeg
from .test_adr0158_single_instrumental import _request
from .test_adr0158_song_bridge_hold import _events, _song_request, _wait
from .test_engine_session import _rig

pytestmark = pytest.mark.unit


def _bridge(rig):
    """Мост ожидания встал: его ``started``."""
    rig.clock.run_until(rig.clock.beat + 2)
    return _events(rig, "started")[0]


def _live(rig):
    """Готовый трек вошёл вместо моста: его ``started``."""
    _wait(lambda: rig.owner._pending is not None)  # noqa: SLF001 — cue поставлен из фона
    rig.clock.run_until(rig.clock.beat + 40)
    return _events(rig, "started")[-1]


# ── Трек кэша ─────────────────────────────────────────────────────────────────────────────────────────────────────


@pytest.mark.parametrize(("time", "sounds_s"), [
    ("", 30.0),
    (" на две минуты", 3 * 32 + 30.0),  # проход — целые такты, 32 секунды: четыре ближе к сроку, чем три
    (" на пять секунд", 30.0),  # меньше файла — он доигрывает
])
def test_a_track_of_the_cache_repeats_until_the_time(tmp_path, monkeypatch, time, sounds_s):
    t = _request(tmp_path, monkeypatch, style="grunge")
    said = f"Робот, включи гранж{time}"
    result = t.req.execute(intent="track", text=said, heard_text=said)
    assert result.success and (result.data["source"], result.data["duration_s"]) == ("cache", sounds_s)


# ── Сочинённый трек ───────────────────────────────────────────────────────────────────────────────────────────────


@pytest.mark.parametrize(("time", "form_beats", "length"), [
    ("", 152.0, "2 минуты 30 секунд"),
    (" на пять минут", 2 * 152.0, "5 минут 2 секунды"),
])
def test_a_generated_track_repeats_and_its_length_is_named(tmp_path, monkeypatch, time, form_beats, length):
    """Мост — петля одного прохода: срок просили треку, а не ожиданию. Темой заказа срок не становится."""
    t = _request(tmp_path, monkeypatch)
    said = f"сгенерируй рок про океан{time}"
    assert t.req.execute(intent="track", text=said, heard_text=said).data["pending"] == "instrumental"
    assert _bridge(t.rig)["form_beats"] == 28.0
    t.jobs[0]()
    live = _live(t.rig)
    assert (live["track_id"], live["form_beats"]) == (t.req.hold.live_id, form_beats)
    assert t.kie.jobs[0].style_tags.endswith(", океан")
    assert t.said == [f"А вот новый трек «Rock T1.0» на тему «океан», рок, {length}."]


def test_the_time_is_not_the_theme_of_a_generated_track(tmp_path, monkeypatch):
    """Модель пересказала заказ («рок на пять минут»): темы в нём нет, есть жанр и срок."""
    t = _request(tmp_path, monkeypatch)
    said = "сгенерируй рок на пять минут"
    assert t.req.execute(intent="track", text="рок на пять минут", heard_text=said).data["pending"] == "instrumental"
    _bridge(t.rig)
    t.jobs[0]()
    assert _live(t.rig)["form_beats"] == 2 * 152.0
    assert "минут" not in t.kie.jobs[0].style_tags
    assert t.said == ["А вот новый трек «Rock T1.0», рок, 5 минут 2 секунды."]


@pytest.mark.parametrize(("seconds", "time", "length"), [
    (None, {}, "2 минуты 30 секунд"),
    (300.0, {"seconds": 300.0}, "5 минут 2 секунды"),
])
def test_a_generated_track_without_a_bridge_plays_as_long_as_asked(seconds, time, length):
    asked, said = [], []

    def play(track_id, **named):
        asked.append((track_id, named))
        return MCPToolResult(success=True, data={"duration_s": 302.0} if named else {})

    InstrumentalOrder(None, play, said.append).done(InstrumentalResult("t1", "Гроза", 150.0), "rock", None, seconds)
    assert asked == [("t1", time)] and said == [f"А вот новый трек «Гроза», рок, {length}."]


# ── Кавер ─────────────────────────────────────────────────────────────────────────────────────────────────────────


@pytest.mark.parametrize(("time", "passes"), [("", 1), (" на пять минут", 5)])
def test_a_cover_repeats_until_the_time(tmp_path, monkeypatch, time, passes):
    monkeypatch.setattr(gs, "audio_track", covers._fake_audio)
    rig, maker = _rig(), covers.FakeMaker()
    lib = GeneratedMusicLibrary(str(tmp_path / "lib"))
    said = f"сыграй валькирии на гитаре{time}"
    assert covers._request(rig, maker, [], [], lib).execute(intent="melody", text=said, heard_text=said).success
    bars = math.ceil(60 / (4 * 60 / _bridge(rig)["bpm"]))  # файл — минута
    maker.orders[0].done(CoverResult(covers._cached(lib), task_id="T1", credits=12.0))
    assert _live(rig)["form_beats"] == passes * 4 * bars


# ── Песня голосом робота ──────────────────────────────────────────────────────────────────────────────────────────


@pytest.mark.parametrize(("time", "named", "passes"), [("", {}, 1), (" на две минуты", {"seconds": 120.0}, 2)])
def test_a_song_repeats_until_the_time(tmp_path, monkeypatch, time, named, passes):
    audio = gs.audio_track
    monkeypatch.setattr(gs, "audio_track", lambda info, track_id, run=None: audio(info, track_id, run=fake_ffmpeg))
    rig, req, studio, lib = _song_request(tmp_path, seconds=30.0)
    said = songs.PHRASE + time
    assert req.execute(intent="track", text=said, heard_text=said).data["pending"] == "song"
    assert studio.requests == [SongRequest(songs.PHRASE, "grunge", **named)]
    assert _bridge(rig)["form_beats"] == 28.0
    song = lib.save_track(b"MP3:60.0", prompt="song", title="Песня", is_instrumental=False, kind="robot_song",
                          style_key="grunge", genre="grunge", task_id="S1", variant=0, duration_ms=60000)["id"]
    assert studio.play(song, **named).success
    assert _live(rig)["form_beats"] == passes * 60.0


@pytest.mark.parametrize(("named", "again"), [
    ({}, ""),
    ({"seconds": 300.0}, " — повторю её, чтобы хватило на 5 минут"),
])
def test_the_studio_plays_the_song_for_the_time_and_says_so(tmp_path, named, again):
    asked, said = [], []
    studio, *_ = songs._studio(GeneratedMusicLibrary(str(tmp_path / "lib")), said=said)
    studio._play = lambda _track_id, **time: asked.append(time) or MCPToolResult(success=True)
    songs._run(studio, SongRequest("т", "grunge", **named))
    assert asked == [named]
    assert said == [f"Песня «Я робот» готова, 1 минута 15 секунд{again}. Пою голосом Надёжный мужчина."]


@pytest.mark.parametrize(("duration_s", "seconds", "again"), [
    (75.0, None, False),
    (75.0, 60.0, False),
    (75.0, 118.0, False),  # полторы песни с небольшим: второй раз может и не прозвучать
    (75.0, 125.0, True),
    (0.0, 300.0, False),  # длины песни не знаем
])
def test_a_repeat_is_promised_only_when_it_is_certain(duration_s, seconds, again):
    result = SongResult("t1", "Гроза", duration_s, "minimax", "Russian_ReliableMan", "T1", 12.0)
    assert ("повторю её" in done_text(result, seconds)) is again


@pytest.mark.parametrize("bpm", [55, 60, 90, 128, 174])
@pytest.mark.parametrize("duration_s", [60.1, 74.8, 120.4, 239.9])
def test_a_promised_repeat_is_heard(bpm, duration_s):
    track = AudioTrack("t1", "/song.wav", duration_s, bpm_nominal=bpm)
    assert repeated(track, SURE_REPEAT * duration_s).passes == 2


# ── Срок и слова песни ────────────────────────────────────────────────────────────────────────────────────────────

LYRICS = "Ветер тихо дует над рекою,\nПобудь со мной ещё на пять минут,\n" * 3
SPOKEN = " ".join(LYRICS.split()).rstrip(",")  # сказано вслух: одной строкой
PLAIN = SPOKEN.lower().replace(",", "")  # распознаватель бывает и без знаков


@pytest.mark.parametrize(("text", "heard", "expected"), [
    ("песня про кота на две минуты", "сочини песню про кота на две минуты",
     SongRequest("песня про кота", "rock", seconds=120.0)),
    ("", "сочини песню про кота на две минуты", SongRequest("сочини песню про кота", "rock", seconds=120.0)),
    ("песня про кота", "сочини песню про кота", SongRequest("песня про кота", "rock")),
    ("", "спой песню с этими словами: зима и снег на две минуты",
     SongRequest("зима и снег", "rock", words="зима и снег", seconds=120.0)),
])
def test_the_time_is_not_a_part_of_the_theme(text, heard, expected):
    assert song_request(("track", text, None, "rock", "t1", heard), "rock") == expected


@pytest.mark.parametrize(("text", "heard", "lyrics", "seconds"), [
    (LYRICS, "спой песню на две минуты", LYRICS, 120.0),
    (LYRICS, "спой песню", LYRICS, None),
    (LYRICS, f"спой песню на две минуты с этими словами {SPOKEN}", SPOKEN, 120.0),
    (LYRICS, f"спой песню с этими словами {SPOKEN}", SPOKEN, None),
    (LYRICS, f"спой песню на две минуты с этими словами {PLAIN}", LYRICS, 120.0),  # строки расставила модель
    (LYRICS, f"спой песню {PLAIN}", LYRICS, None),
])
def test_a_line_of_the_song_is_not_a_time(text, heard, lyrics, seconds):
    """«Побудь со мной ещё на пять минут» — слова песни: сроком не становятся и из неё не пропадают."""
    asked = song_request(("track", text, None, "rock", "t1", heard), "rock")
    assert (asked.lyrics, asked.seconds) == (lyrics, seconds)
    assert " ".join(asked.theme.lower().replace(",", "").split()) == PLAIN  # из темы песня берёт название
