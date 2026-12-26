"""«Спой хором …» (#5542): мелодия из библиотеки робота голосами Химеры.

Живой случай 23.12 16:11Z: «робот, спой хором инспектор гаджет» — робот сочинил стишок под случайный клубный бит,
мелодию «Инспектора Гаджета» из своего каталога не взял. Настоящие ``request_music`` + поиск пьесы + ``BridgeHold`` +
``PlayerOwner`` на симуляторе клока и настоящая библиотека генераций; счёт голосов — подставной процесс.
"""

from __future__ import annotations

import json
from pathlib import Path
from types import SimpleNamespace

import pytest

from rob_box_mcp_tools.engine import choir_order as co
from rob_box_mcp_tools.engine.choir_find import NAME_WAIT_S
from rob_box_mcp_tools.engine.choir_say import ready_text
from rob_box_mcp_tools.engine.engine_tools import SOURCE_DECLINED, DjSetTool, RequestMusicTool
from rob_box_mcp_tools.engine.gen import choir as gc
from rob_box_mcp_tools.engine.cut_in import CUT_IN_CUE_BEATS
from rob_box_mcp_tools.engine.gen import gen_session as gs
from rob_box_mcp_tools.engine.gen import library
from rob_box_mcp_tools.engine.gen.library_play import play_library_track
from rob_box_mcp_tools.engine.piece import asked_for
from rob_box_mcp_tools.engine.search import PartQuery, Term, ThemeHits, ThemeQuery
from rob_box_mcp_tools.engine.source_route import cache_tracks
from rob_box_mcp_tools.tool_outcome import tool_outcome_line
from rob_box_music.material import ScoreMaterial
from rob_box_music.model import Key, PitchEvent
from rob_box_music.request_slots import RequestSlots
from rob_box_music.works import RTTTL, SCORE, WorkCandidate, WorkRef, WorkWord

from .test_adr0158_pr4_cover import RIDE, _records
from .test_adr0158_pr8_gen_set import _lib, fake_ffmpeg
from .test_adr0158_song_bridge_hold import BAR, _events, _wait
from .test_engine_session import _rig
from .test_issue_3604_composer_filter import HITS, _both
from .test_piece_fail_open import Scores

pytestmark = pytest.mark.unit

RIDE_HEARD = "робот спой хором валькирии"
WAGNER = ThemeHits(("rideofth",), query=ThemeQuery("вагнера", (
    PartQuery("вагнера", (Term("вагнера", ("wagner",)),)),)))
RIDE_HITS = ThemeHits(("rideofth",), query=ThemeQuery("ride of the valkyries", (
    PartQuery("ride of the valkyries", (Term("valkyries", ("valkyries",)),)),)))
#: «Лакримоза» на 12/8 без аккордов: синт такую партитуру не собирает, хор поёт.
LACRIMOSA = ScoreMaterial("pdmx:QmL", "Lacrimosa", "Mozart", "s", "PD", (12, 8), 60, Key(2, "minor"),
                          tuple(PitchEvent(60 + i % 4, i * 1.5, 1.5, 2) for i in range(32)), ())
LACRIMOSA_HITS = ThemeHits((), query=ThemeQuery("лакримозу", (
    PartQuery("лакримозу", (Term("лакримозу", ("lacrimosa",)),)),)))
WHOLE = {"ok": True, "seconds": 34.0, "bpm": 100, "bars": 12, "voices": 21, "spent": {"sing": 40.0}}


class Host:
    """Движок голосов: ``why`` — почему он не работает."""

    def __init__(self, why=""):
        self.why = why

    def refusal(self):
        return self.why


class Render:
    """Подставной ``choir_render``: помнит заказы, пишет «mp3» на ``seconds`` или отвечает отказом."""

    def __init__(self, answer=None):
        self.answer, self.orders = answer or WHOLE, []

    def __call__(self, cmd, **options):
        assert cmd[1:3] == ["-m", gc.RENDER_MODULE] and options["timeout"] == gc.RENDER_TIMEOUT_S
        order = json.loads(Path(cmd[-1]).read_text(encoding="utf-8"))
        self.orders.append(order)
        if self.answer["ok"]:
            Path(order["out"]).write_bytes(f"MP3:{self.answer['seconds']}".encode())
        return SimpleNamespace(stdout=("шум движка\n" + json.dumps(self.answer)).encode(), stderr=b"")


class Shelf(Scores):
    """Индекс партитур, у материала которого есть файл и жанры."""

    def source(self, material_id):
        return Path(f"/scores/{material_id}.json"), "classical"


@pytest.fixture
def stand(tmp_path, monkeypatch):
    """``request_music`` с хором; счёт ждёт в ``jobs`` (фон запускает тест)."""
    real = gs.audio_track
    monkeypatch.setattr(gs, "audio_track", lambda info, track_id, run=None: real(info, track_id, run=fake_ffmpeg))
    stamps = iter(range(1000, 9000))  # у часов Windows шаг 15 мс: в тесте песни «звучат» в один и тот же миг
    monkeypatch.setattr(library, "utc_iso", lambda: str(next(stamps)))
    lib, rig = _lib(tmp_path), _rig(tracks=1)

    def words(said):
        known = {"вагнера": WAGNER, "ride of the valkyries": RIDE_HITS, "лакримозу": LACRIMOSA_HITS}
        return _both(HITS, False) if "валькири" in said else known.get(said, ThemeHits())

    scores = Shelf()
    dj = DjSetTool(None, rig.owner, melodies=lambda ids: {}, finder=words, seed=lambda: 4242, scores=scores)
    node = SimpleNamespace(_player_owner=rig.owner, _dj_set_tool=dj, _music_confirm=None)
    ticks = iter(range(1, 1000))

    def play(track_id, hold=None, seconds=None):
        return play_library_track(node, lib, track_id, clock=lambda: next(ticks), run=fake_ffmpeg, hold=hold,
                                  seconds=seconds)

    made = SimpleNamespace(rig=rig, lib=lib, dj=dj, jobs=[], said=[], render=Render(), host=Host(), scores=scores)
    made.req = RequestMusicTool(None, rig.owner, dj, melodies=lambda ids: {}, seed=lambda: 5, records=_records,
                                words=words, gen_library=lambda: lib, play_cached=play, speak=made.said.append)
    made.maker = gc.ChoirMaker(lambda: lib, host=made.host, run=lambda *a, **k: made.render(*a, **k),
                               spawn=made.jobs.append)
    made.req.choir = co.ChoirOrder(made.maker, play, made.said.append)
    return made


def _ask(stand, text, turn=None, intent="melody"):
    return stand.req.execute(intent=intent, text=text, heard_text=text, turn_id=turn)


def _choir(lib, title, names=(), source="x", rating=0, work=""):
    track_id = lib.save_track(f"MP3:20:{title}:{source}".encode(), prompt=title, title=f"{title} (хор)", kind=gc.KIND,
                              gen_provider=gc.PROVIDER, request_key=gc.ChoirPiece(title, source).request_key,
                              tags=[gc.KIND, *names], work_id=work, duration_ms=20000)["id"]
    if rating:
        lib.meta.set_rating(track_id, rating)
    return track_id


# ── новая песня: мост мелодией, потом голоса ──

def test_new_song_is_found_by_name_and_the_choir_replaces_the_synth_on_a_bar(stand):
    result = _ask(stand, RIDE_HEARD)
    assert result.success and result.data["pending"] == gc.KIND, result
    assert result.data["melody_id"] == "rideofth"  # поётся та же мелодия, что играет «сыграй валькирии»
    title = result.data["title"]
    assert result.data["source_message"] == co.wait_text("валькирии")  # вслух — по-русски, как просили
    assert tool_outcome_line("request_music", True, result.data, None).endswith("принят, готовится: choir")
    assert len(stand.jobs) == 1 and not stand.render.orders  # счёт в фоне: ответ тула его не ждёт
    stand.rig.clock.run_until(stand.rig.clock.beat + 2)
    bridge = _events(stand.rig, "started")[0]
    assert bridge["track_id"] == stand.req.hold.bridge_id
    stand.rig.clock.run_until(bridge["start_beat"] + 1.5 * bridge["form_beats"])
    ready = stand.rig.clock.beat
    stand.jobs[0]()
    order = stand.render.orders[0]
    assert order["record"]["rtttl"] == RIDE["rtttl"] and "score" not in order
    _wait(lambda: stand.rig.owner._pending is not None)  # noqa: SLF001 — вход поставлен из фона
    stand.rig.clock.run_until(ready + 3 * bridge["form_beats"])
    live = _events(stand.rig, "started")[-1]
    assert live["track_id"] == stand.req.hold.live_id
    assert live["start_beat"] - ready <= BAR + CUT_IN_CUE_BEATS
    assert stand.said == []  # голоса вошли сами: реплика поверх входа не нужна
    row = stand.maker.shelf()[0]
    assert row["kind"] == gc.KIND and row["title"] == f"{title} (хор)" and row["prompt"] == title
    assert row["tags"][:2] == [gc.KIND, "валькирии"] and co.spoken_name(title) in row["tags"]
    assert row["last_played_at"] and stand.maker.busy() == ""


def test_the_second_time_the_song_plays_from_disk(stand):
    _ask(stand, RIDE_HEARD)
    stand.jobs.pop()()
    for text in (RIDE_HEARD, "спой валькирий хором", "спой хором ещё раз"):
        result = _ask(stand, text)
        assert result.success and result.data["source"] == "cache" and "pending" not in result.data, (text, result)
        assert result.data["title"] == RIDE["title"] and result.data["source_message"] == ready_text("валькирии")
    assert not stand.jobs and len(stand.render.orders) == 1


def test_failed_render_says_so_and_the_melody_plays_to_its_end(stand):
    stand.render = Render({"ok": False, "error": "chimera: boom"})
    _ask(stand, RIDE_HEARD)
    stand.rig.clock.run_until(stand.rig.clock.beat + 2)
    stand.jobs[0]()
    assert stand.said == [co.refusal_text("render")] and stand.maker.shelf() == []
    _wait(lambda: stand.rig.owner._queued is not None)  # noqa: SLF001 — финал моста, не тишина
    assert stand.maker.busy() == ""  # следующую просьбу провал не держит


def test_another_order_took_the_deck_the_song_waits_on_the_shelf(stand):
    _ask(stand, RIDE_HEARD)
    stand.rig.clock.run_until(stand.rig.clock.beat + 2)
    ready = _choir(stand.lib, "Калинка", ["калинка"])
    assert _ask(stand, "спой хором калинку").data["library_id"] == ready
    stand.jobs[0]()
    assert stand.said == [] and len(stand.maker.shelf()) == 2
    assert stand.maker.named(["валькирии"]) is not None


# ── отказы: честные и без остановки музыки ──

def test_unknown_name_is_refused_and_the_music_goes_on(stand):
    _choir(stand.lib, "Калинка", ["калинка"])
    playing = _ask(stand, "спой хором калинку")
    stand.rig.clock.run_until(stand.rig.clock.beat + 2)
    result = _ask(stand, "спой хором загадку")
    assert not result.success and result.data["reason"] == SOURCE_DECLINED
    assert result.data["message"] == "Не нашёл ноты «загадку». Хором готово: «Калинка»."
    assert not stand.jobs and stand.rig.owner.now_playing()["track_id"] == playing.data["track_id"]


def test_author_alone_is_enough_but_his_other_piece_is_not_the_named_one(stand):
    """«Спой хором нирвану» — любая песня автора; «токкату Вагнера» — именно она, а не «ближайшее» того же автора."""
    result = _ask(stand, "спой хором токкату вагнера")
    assert not result.success and result.data["message"] == "Не нашёл ноты «токкату вагнера»."
    result = _ask(stand, "спой хором вагнера")
    assert result.success and result.data["pending"] == gc.KIND and result.data["melody_id"] == "rideofth"


NIRVANA, KATYUSHA = WorkWord(("nirvana",)), WorkWord(latin=("katyusha",))


@pytest.mark.parametrize("ref, candidate, asked", [
    (WorkRef((NIRVANA,)), WorkCandidate("1", SCORE, "Teen Spirit", "Nirvana", composer_match=1.0), True),
    (WorkRef((NIRVANA,)), WorkCandidate("1", SCORE, "Teen Spirit", "Cobain"), False),
    (WorkRef((), (KATYUSHA,)), WorkCandidate("2", SCORE, "Katyusha [Piano]", title_match=1.0), True),
    (WorkRef((), (KATYUSHA,)), WorkCandidate("2", SCORE, "Katya", title_match=0.5), False),
    # слова нет в архиве рингтонов: запись «нашлась иначе», это ещё не она
    (WorkRef((), (KATYUSHA,)), WorkCandidate("3", RTTTL, "Mundian", title_match=1.0), False),
    (WorkRef((), (NIRVANA,)), WorkCandidate("3", RTTTL, "Nirvana Theme", title_match=1.0), True),
    (WorkRef((NIRVANA,), (KATYUSHA,)), WorkCandidate("4", SCORE, "Lithium", composer_match=1.0), False),
])
def test_what_counts_as_the_asked_piece(ref, candidate, asked):
    assert asked_for(ref, candidate) is asked


# ── ноты, которые синту не по силам: хор поёт в любом размере ──

def _ordered_lacrimosa(stand):
    """«Калинка» хором играет, просят «Лакримозу»: ``(ответ, что играло)``."""
    stand.scores.materials[LACRIMOSA.material_id] = LACRIMOSA
    _choir(stand.lib, "Калинка", ["калинка"])
    playing = _ask(stand, "спой хором калинку")
    stand.rig.clock.run_until(stand.rig.clock.beat + 2)
    return _ask(stand, "спой хором лакримозу"), playing.data["track_id"]


def test_the_score_in_twelve_eight_is_sung_after_what_plays_now(stand):
    result, before = _ordered_lacrimosa(stand)
    assert result.success and result.data["pending"] == gc.KIND, result
    assert result.data["source_message"] == co.wait_text("лакримозу", False)
    assert "послушай мелодию" not in result.data["source_message"]
    assert stand.rig.owner.now_playing()["track_id"] == before  # что играло, то и играет, пока хор раскладывают
    stand.jobs[0]()
    order = stand.render.orders[0]
    assert Path(order["score"]) == Path("/scores/pdmx:QmL.json") and order["genres"] == "classical"
    now = stand.rig.owner.now_playing()
    assert now["pending"] and stand.maker.last()["request_key"] == "choir:pdmx:QmL:v1"


def test_music_stopped_while_the_choir_was_arranged_stays_stopped(stand):
    _ordered_lacrimosa(stand)
    stand.rig.owner.stop()
    stand.jobs[0]()
    assert not stand.rig.owner.is_playing() and stand.said == []
    assert stand.maker.named(["лакримоза"]) is not None  # песня не пропала: по просьбе споёт сразу


def test_other_music_ordered_meanwhile_goes_on(stand):
    _ordered_lacrimosa(stand)
    other = _ask(stand, "сыграй валькирии")
    stand.rig.clock.run_until(stand.rig.clock.beat + 2)
    stand.jobs[0]()
    assert stand.rig.owner.now_playing()["track_id"] == other.data["track_id"]


def test_deck_that_ended_by_itself_is_free_for_the_choir():
    now, clock, played = {"track_id": "a", "remaining_s": 30.0}, SimpleNamespace(t=100.0), []
    tool = SimpleNamespace(_owner=SimpleNamespace(now_playing=lambda: dict(now)),
                           _dj=SimpleNamespace(status=lambda: {"active": False}))
    deck = co.OpenDeck(tool, lambda track_id: played.append(track_id) or SimpleNamespace(success=True), lambda: clock.t)
    now.clear()
    assert not deck.deliver("x") and not deck.fail() and not played  # до конца трека ещё 30 с: его остановили
    clock.t = 130.0
    assert deck.deliver("x") and deck.fail() and played == ["x"]


# ── название, которого архив не знает, разбирает LLM ──

@pytest.mark.parametrize("slots, found", [
    (RequestSlots("валькирии", work="Ride of the Valkyries"), True),
    (RequestSlots("рагнарёк", doubt="рагнарёк"), False),
])
def test_unknown_name_waits_for_its_parse(stand, slots, found):
    asked = []
    stand.req._slots = SimpleNamespace(  # noqa: SLF001
        parse=lambda text, work, command=None, wait_s=None: asked.append((text, work, wait_s)) or slots)
    result = _ask(stand, "спой хором рагнарёк")
    assert asked == [("сыграй рагнарек", "рагнарек", NAME_WAIT_S)]
    assert result.success is found
    assert found or result.data["message"] == "Не нашёл ноты «рагнарек»."


def test_broken_search_is_said_and_the_music_goes_on(stand):
    playing = _ask(stand, "сыграй валькирии")
    stand.rig.clock.run_until(stand.rig.clock.beat + 2)
    stand.req._pieces.asked = lambda *args: 1 / 0  # noqa: SLF001
    result = _ask(stand, RIDE_HEARD)
    assert not result.success and result.data["message"] == co.refusal_text("internal")
    assert stand.rig.owner.now_playing()["track_id"] == playing.data["track_id"]


def test_only_one_song_is_arranged_at_a_time(stand):
    first = _ask(stand, RIDE_HEARD, turn="T1")
    again = _ask(stand, RIDE_HEARD, turn="T1")  # модель позвала тул дважды в одном ходе
    assert again.success and again.data["pending"] == gc.KIND
    assert again.data["source_message"] == first.data["source_message"]
    other = _ask(stand, "спой хором валькирии ещё раз", turn="T2")
    assert not other.success and other.data["message"].startswith("Ещё раскладываю на голоса «")
    assert len(stand.jobs) == 1


@pytest.mark.parametrize("why, words", [
    ("engine_missing", "голосовой движок не работает"), ("no_library", "библиотека песен недоступна")])
def test_no_engine_or_library_is_said_before_the_deck_changes(stand, why, words):
    stand.host.why = why
    result = _ask(stand, RIDE_HEARD)
    assert not result.success and result.data["message"] == f"Хором не вышло: {words}."
    assert not stand.jobs and not stand.rig.owner.is_playing()


# ── просьба без названия ──

def test_unnamed_choir_is_the_one_not_sung_for_long_and_again_is_the_last_one(stand):
    first, second = _choir(stand.lib, "Калинка", ["калинка"], "a"), _choir(stand.lib, "Катюша", ["катюша"], "b")
    _choir(stand.lib, "Чижик", ["чижик"], "c", rating=-1)  # не понравился: сам робот его не выбирает
    order = [_ask(stand, "спой хором").data["library_id"] for _ in range(3)]
    assert order[0] != order[1] and set(order) == {first, second} and order[2] == order[0]
    assert _ask(stand, "спой ещё раз хором").data["library_id"] == order[2]


def test_unnamed_choir_takes_the_melody_that_plays_now(stand):
    _choir(stand.lib, "Калинка", ["калинка"])
    playing = _ask(stand, "сыграй валькирии")
    assert playing.success and "pending" not in playing.data
    stand.rig.clock.run_until(stand.rig.clock.beat + 2)
    result = _ask(stand, "а теперь хором")
    assert result.success and result.data["pending"] == gc.KIND and result.data["melody_id"] == "rideofth"


def test_deck_name_is_only_a_melody():
    assert co.deck_name({"playing": True, "source": "piece", "title": "Калинка"}) == "калинка"
    assert co.deck_name({"playing": True, "source": "generated", "title": "Ride (cover)", "cover": "Ride"}) == "ride"
    assert co.deck_name({"playing": True, "source": "synth", "title": "Клуб 124"}) == ""
    assert co.deck_name({"playing": False, "source": "piece", "title": "Калинка"}) == ""


# ── полка ──

def test_ready_song_is_found_by_notes_and_by_work(stand):
    by_notes = _choir(stand.lib, "Ride", ["ride"], "rideofth")
    by_work = _choir(stand.lib, "Hey", (), "b", work="Hey Jude")
    assert stand.maker.ready(gc.ChoirPiece("Ride", "rideofth"))["id"] == by_notes
    assert stand.maker.ready(gc.ChoirPiece("Hey", "heyjude_2", work="Hey Jude"))["id"] == by_work
    assert stand.maker.ready(gc.ChoirPiece("Hey", "heyjude_2")) is None
    assert stand.maker.named([gc.KIND]) is None  # тег вида — не название


def test_choir_of_an_older_arrangement_is_not_ready(stand, monkeypatch):
    _choir(stand.lib, "Калинка", ["калинка"])
    monkeypatch.setattr(gc.ChoirMaker, "version_mark", ":v999")
    assert stand.maker.shelf() == []


def test_other_music_requests_do_not_see_the_choir(stand):
    """«Включи музыку» и сет берут кэш по стилю: хор им не кандидат, у него своя просьба."""
    _choir(stand.lib, "Калинка", ["калинка"])
    assert cache_tracks(stand.lib) == ()


# ── ответ процесса ──

@pytest.mark.parametrize("stdout, stderr, expected", [
    (b'{"ok": true, "seconds": 1}\n', b"", {"ok": True, "seconds": 1}),
    (b'log\n{"ok": false, "error": "x"}\n\n', b"warn", {"ok": False, "error": "x"}),
    (b"", b"Traceback: boom", {"ok": False, "error": "Traceback: boom"}),
    (b"not json", b"", {"ok": False, "error": "ответа нет"}),
])
def test_render_answer(stdout, stderr, expected):
    assert gc.render_answer(stdout, stderr) == expected


def test_order_names_the_notes_once():
    ringtone = gc.ChoirPiece("Ride", "rideofth", record=RIDE).order(Path("o.mp3"))
    score = gc.ChoirPiece("Hey", "Qm1", score="/opt/x.json", genres="rock", theme=(RIDE["rtttl"],)).order(Path("o.mp3"))
    assert ringtone["record"] == RIDE and not {"score", "theme"} & set(ringtone)
    assert score["score"] == "/opt/x.json" and score["genres"] == "rock" and "record" not in score
    assert score["theme"] == [RIDE["rtttl"]]
