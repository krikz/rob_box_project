"""«Сочини и спой хором …» (#5542): новая песня со словами, срок и запись в чат.

Живые просьбы 24.12.2026: «сочини и спой хором …» голосом (12:52–15:41Z) робот читал под случайный бит или искал всю
фразу как название, а из ТГ (17:12:43Z, «…и пришли сюда файл») ответил «не нашёл ноты». Настоящие ``request_music`` и
``ChoirMaker`` на стенде ``test_issue_5542_choir_order``; подставные — сами слова (``write_song``), счёт голосов и чат.
"""

from __future__ import annotations

import json
from types import SimpleNamespace

import pytest

from rob_box_mcp_tools.engine import choir_find
from rob_box_mcp_tools.engine import choir_order as co
from rob_box_mcp_tools.engine.gen import choir as gc
from rob_box_mcp_tools.engine.gen.song_post import CHOIR_PERFORMER, SONG_FILE, song_message
from rob_box_mcp_tools.tool_outcome import tool_outcome_line
from rob_box_music.arrange.new_song import SongText

from .test_adr0158_pr4_cover import RIDE
from .test_adr0158_song_bridge_hold import _events, _wait
from .test_issue_5542_choir_order import LACRIMOSA, RIDE_HEARD, SOURCE_DECLINED, _choir
from .test_issue_5542_choir_order import stand  # noqa: F401 — фикстура

pytestmark = pytest.mark.unit

SONG = SongText(("раз строка", "два строка"), ("припев",), ("три строка",), title="Снег во дворе")
COMPOSE, ABOUT = "робот сочини и спой хором про снег во дворе", "про снег во дворе"
TOLD = "Спой хором что мы пришли отмечать новый год а никто ещё не пришёл и мы сидим и ждём остальных"
UNDER, UNDER_TITLE = "спой хором приглашение на новый год под валькирии", "Ride Of The Valkyries"
CHAT = "telegram:1"
WAIT = "Сочиняю новую песню — через минуту-другую спою хором."


@pytest.fixture
def studio(stand, monkeypatch):  # noqa: F811
    """Стенд хора, у которого есть кому писать слова: ``wrote`` — что просили, ``song`` — что вышло, ``posts`` — чат."""
    stand.song, stand.wrote, stand.posts = SONG, [], []

    def write(ask, said, topic=""):
        assert ask == "модель"
        stand.wrote.append((said, topic))
        return stand.song

    monkeypatch.setattr(co, "write_song", write)
    stand.play = stand.req.choir._play  # noqa: SLF001 — дека того же стенда
    stand.post = lambda *message: stand.posts.append(message)
    stand.req.choir = co.ChoirOrder(stand.maker, stand.play, stand.said.append, ask="модель",
                                    post=lambda *message: stand.post(*message))
    return stand


def _ask(studio, text, chat=None, turn=None):
    return studio.req.execute(intent="melody", text=text, heard_text=text, turn_id=turn, chat=chat)


def _songs(posts):
    return [(chat, json.loads(text), kind) for chat, text, *rest in posts for kind in rest]


# ── новая песня ──

def test_the_song_is_written_sung_and_put_on_the_deck(studio):
    result = _ask(studio, COMPOSE)
    assert result.success and result.data["pending"] == co.NEW_SONG and result.data["title"] == ABOUT
    assert result.data["source_message"] == WAIT
    assert tool_outcome_line("request_music", True, result.data, None).endswith("принят, готовится: choir_song")
    assert not studio.wrote and not studio.said  # слова сочиняются в фоне: ответ их не ждёт
    studio.jobs.pop()()
    assert studio.wrote == [(COMPOSE, ABOUT)]
    assert studio.said == ["Придумал: «Снег во дворе». Распеваемся."]
    order = studio.render.orders[0]
    assert order["words"]["verse"] == list(SONG.verse) and order["seed"] and "record" not in order
    row = studio.maker.shelf()[0]
    assert row["lyrics"] == "раз строка\nдва строка\n\nприпев\n\nтри строка" and row["last_played_at"]
    studio.rig.clock.run_until(studio.rig.clock.beat + 8)
    assert row["id"][:8] in _events(studio.rig, "started")[-1]["track_id"]
    assert studio.maker.busy() == "" and not studio.posts


def test_what_is_playing_plays_until_the_song_is_ready(studio):
    kalinka = _choir(studio.lib, "Калинка", ["калинка"])
    _ask(studio, "спой хором калинку", turn="1")
    studio.rig.clock.run_until(studio.rig.clock.beat + 8)
    assert _ask(studio, COMPOSE, turn="2").data["pending"] == co.NEW_SONG
    assert kalinka[:8] in studio.rig.owner.now_playing()["track_id"]


def test_the_same_turn_repeats_the_promise_and_another_one_is_told_to_wait(studio):
    first = _ask(studio, COMPOSE, turn="7")
    again = _ask(studio, COMPOSE, turn="7")
    assert again.data["source_message"] == first.data["source_message"] and again.data["pending"] == co.NEW_SONG
    other = _ask(studio, "робот я просил тебя сочинить и спеть хором", turn="8")
    assert not other.success and other.data["reason"] == SOURCE_DECLINED
    assert other.data["message"] == "Ещё сочиняю «про снег во дворе», подожди немного."
    assert len(studio.jobs) == 1


def test_the_long_story_is_not_read_back_as_a_title(studio):
    _ask(studio, TOLD, turn="1")
    assert _ask(studio, COMPOSE, turn="2").data["message"] == "Ещё сочиняю песню, подожди немного."


def test_a_new_song_is_new_even_if_one_like_it_is_on_the_shelf(studio):
    ready = _choir(studio.lib, "Снег во дворе", ["снег во дворе", ABOUT])
    assert _ask(studio, COMPOSE).data["pending"] == co.NEW_SONG
    studio.jobs.pop()()
    assert _ask(studio, "спой хором снег во дворе").data["library_id"] == ready  # а названную — с полки


def test_no_words_no_song(studio):
    studio.song = None
    _ask(studio, COMPOSE)
    studio.jobs.pop()()
    assert studio.said == ["Хором не вышло: слова не придумались."] and not studio.render.orders
    assert studio.maker.busy() == "" and studio.maker.shelf() == []


def test_without_a_model_the_robot_says_so_at_once(studio):
    studio.req.choir = co.ChoirOrder(studio.maker, studio.play, studio.said.append)
    result = _ask(studio, COMPOSE)
    assert not result.success and result.data["message"] == "Хором не вышло: слова не придумались."
    assert not studio.jobs


# ── тема или название ──

def test_a_story_is_a_topic_and_nothing_is_searched_for(studio):
    result = _ask(studio, TOLD)
    assert result.data["pending"] == co.NEW_SONG and result.data["source_message"] == WAIT
    studio.jobs.pop()()
    assert studio.wrote[0][0] == TOLD


def test_what_may_be_a_title_is_searched_for_first(studio):
    result = _ask(studio, "спой хором про кота")
    assert result.data["source_message"] == "Готовой песни такой нет: сочиняю свою — через минуту-другую спою хором."
    studio.jobs.pop()()
    assert studio.wrote == [("спой хором про кота", "про кота")]


def test_an_unknown_title_is_refused_and_can_be_composed_next(studio):
    result = _ask(studio, "спой хором рагнарек", turn="1")
    assert not result.success and not studio.jobs
    assert result.data["message"] == "Не нашёл ноты «рагнарек». Скажи «сочини и спой хором» — придумаю свою."
    assert _ask(studio, "сочини и спой хором", turn="2").data["title"] == "рагнарек"


def test_an_old_refusal_is_forgotten(studio, monkeypatch):
    _ask(studio, "спой хором рагнарек", turn="1")
    monkeypatch.setattr(co, "MISSED_S", 0.0)
    assert _ask(studio, "сочини и спой хором", turn="2").data["title"] == ""


# ── новые слова на известную мелодию ──

def test_the_new_words_are_sung_on_the_known_tune(studio):
    """Живая просьба 24.12 14:16Z: «спой хором приглашение на … под доктор дре стил»."""
    result = _ask(studio, UNDER)
    assert result.data["pending"] == co.NEW_SONG and result.data["title"] == "приглашение на новый год"
    assert result.data["source_message"] == (
        f"Сочиняю новую песню на мелодию «{UNDER_TITLE}» — через минуту-другую спою хором, а пока послушай мелодию.")
    studio.rig.clock.run_until(studio.rig.clock.beat + 2)
    assert _events(studio.rig, "started")[0]["track_id"] == studio.req.hold.bridge_id  # её пока играет синт
    studio.jobs.pop()()
    order = studio.render.orders[0]
    assert order["words"]["verse"] == list(SONG.verse) and "record" not in order
    assert order["under"]["record"]["rtttl"] == RIDE["rtttl"]
    assert studio.wrote == [(UNDER, "приглашение на новый год")]
    assert _ask(studio, UNDER).data["library_id"] == studio.maker.shelf()[0]["id"]  # второй раз — с полки


def test_a_tune_that_is_not_found_is_said_at_once(studio):
    result = _ask(studio, "спой хором приглашение на новый год под калинку")
    assert result.data["pending"] == co.NEW_SONG and result.data["title"] == "приглашение на новый год"
    assert result.data["source_message"] == WAIT + " Нот «калинку» не нашёл — мелодия будет своя."


def test_a_tune_that_carries_no_words_is_not_played_and_not_ordered(studio, monkeypatch):
    monkeypatch.setattr(choir_find, "carries_words", lambda piece: False)
    result = _ask(studio, UNDER)
    assert result.data["source_message"] == WAIT + f" На мелодию «{UNDER_TITLE}» слова не ложатся — будет своя."
    studio.rig.clock.run_until(studio.rig.clock.beat + 2)
    assert not studio.rig.owner.is_playing()
    studio.jobs.pop()()
    assert "under" not in studio.render.orders[0]


def test_a_broken_tune_does_not_cancel_the_song(studio, caplog):
    studio.scores.materials[LACRIMOSA.material_id] = LACRIMOSA  # а файла партитуры нет
    result = _ask(studio, "спой хором приглашение на новый год под лакримозу")
    assert result.data["pending"] == co.NEW_SONG
    assert result.data["source_message"] == WAIT + " Мелодию «лакримозу» взять не вышло — будет своя."
    assert "мелодия «лакримозу»: FileNotFoundError" in caplog.text


# ── запись в чат ──

def test_the_song_asked_for_in_a_chat_is_announced_and_sent_there(studio):
    text = TOLD + " и пришли сюда файл"
    result = _ask(studio, text, chat=CHAT)
    assert result.data["source_message"] == WAIT + " Файл пришлю сюда."
    studio.jobs.pop()()
    assert studio.wrote[0][0] == TOLD  # слова о файле — не тема песни
    track_id = studio.maker.shelf()[0]["id"]
    assert studio.posts[0] == (CHAT, "Придумал: «Снег во дворе». Распеваемся.")
    song = {"id": track_id, "title": "Снег во дворе", "performer": CHOIR_PERFORMER}
    assert _songs(studio.posts) == [(CHAT, song, SONG_FILE)]
    assert studio.said == []  # просили из чата: вслух ничего не добавлено


def test_a_ready_song_is_sent_at_once_and_plays_the_asked_time(studio):
    ready = _choir(studio.lib, "Калинка", ["калинка"])
    result = _ask(studio, "спой хором калинку на пять минут и пришли файл", chat=CHAT)
    assert result.data["library_id"] == ready and 280 < result.data["duration_s"] < 320
    assert result.data["source_message"] == "Пою хором «Калинка». Файл пришлю сюда."
    assert studio.posts == [(CHAT, song_message(ready, "Калинка", "choir"), SONG_FILE)]


def test_by_voice_the_file_is_offered_in_telegram(studio):
    _choir(studio.lib, "Калинка", ["калинка"])
    result = _ask(studio, "спой хором калинку и пришли файл")
    assert result.data["source_message"] == "Пою хором «Калинка». Файл присылаю только в Телеграм — попроси меня там."
    assert not studio.posts


def test_a_chat_that_did_not_ask_for_the_file_does_not_get_it(studio):
    _ask(studio, COMPOSE, chat=CHAT)
    studio.jobs.pop()()
    assert [len(message) for message in studio.posts] == [2]  # только реплика


def test_the_song_plays_when_the_chat_is_down(studio):
    def broken(*_message):
        raise RuntimeError("чат недоступен")

    studio.post = broken
    _ask(studio, COMPOSE + " и пришли файл", chat=CHAT)
    studio.jobs.pop()()
    assert studio.maker.shelf()[0]["last_played_at"]


def test_the_failure_is_told_to_the_chat_even_if_the_deck_is_taken(studio):
    studio.render.answer = {"ok": False, "error": "chimera: boom"}
    _choir(studio.lib, "Калинка", ["калинка"])
    _ask(studio, COMPOSE, chat=CHAT, turn="1")
    _ask(studio, "спой хором калинку", turn="2")
    studio.jobs.pop()()
    assert studio.posts[-1] == (CHAT, "Хором не вышло: голоса не собрались.") and studio.said == []


# ── срок ──

def test_the_new_song_plays_the_asked_time(studio):
    _ask(studio, "сочини и спой хором про снег во дворе на пять минут")
    studio.jobs.pop()()
    studio.rig.clock.run_until(studio.rig.clock.beat + 8)
    assert studio.wrote == [("сочини и спой хором про снег во дворе", ABOUT)]
    assert studio.render.orders[0]["seconds"] == 300.0  # срок закладывается в саму песню
    assert 270 < studio.rig.owner.now_playing()["length_s"] < 330  # и дека повторяет её, если она короче


def test_the_choir_that_replaces_the_synth_plays_the_asked_time(studio):
    result = _ask(studio, RIDE_HEARD + " на три минуты")
    assert result.data["pending"] == gc.KIND
    studio.rig.clock.run_until(studio.rig.clock.beat + 2)
    studio.jobs.pop()()
    _wait(lambda: studio.rig.owner._pending is not None)  # noqa: SLF001 — вход поставлен из фона
    studio.rig.clock.run_until(studio.rig.clock.beat + 64)
    assert 150 < studio.rig.owner.now_playing()["length_s"] < 210


def test_the_deck_passes_the_time_only_when_it_is_asked_for():
    calls = []
    tool = SimpleNamespace(_dj=SimpleNamespace(status=lambda: {"active": False}),
                           _owner=SimpleNamespace(now_playing=lambda: {}))
    deck = co.OpenDeck(tool, lambda track_id, **options: calls.append(options) or SimpleNamespace(success=True))
    assert deck.deliver("song") and deck.deliver("song", "Снег", seconds=300.0)
    assert calls == [{}, {"seconds": 300.0}]
