"""#5542 — «пришли мне файл этой песни»: запись уходит в чат Телеграма, откуда просят.

До сих пор файл приходил только вместе с заказом хора («спой хором … и пришли сюда файл»). Здесь настоящие библиотека
(SQLite на tmp) и ``MusicLibraryTool``: какую песню он берёт, что уходит боту и что говорит робот, когда слать нечего.
Файл по этому сообщению шлёт бот — ``rob_box_telegram/test/test_song_file_5542.py``.
"""

from __future__ import annotations

import json
from types import SimpleNamespace

import pytest

from rob_box_dialog.respond import phrase_from_result
from rob_box_mcp_tools.engine.gen.library import GeneratedMusicLibrary
from rob_box_mcp_tools.engine.gen.song_post import SONG_FILE

from .test_tools.test_gen_library import NO_ID, MusicLibraryTool, _as_dialog_result, _fake_node

pytestmark = pytest.mark.unit

CHAT = "telegram:42"
THIS = "last_generated"  # так диалог помечает «эту песню» (``rob_box_dialog.track_ref``)
SILENCE = {"playing": False}
SYNTH = {"playing": True, "library_id": None}


@pytest.fixture
def studio(tmp_path):
    """Библиотека с двумя песнями: «Утро» и хоровая «Калинка»; ``deck`` — что сейчас играет."""
    library = GeneratedMusicLibrary(str(tmp_path / "music_library"))
    ids = {title: library.save_track(b"MP3", prompt="x", title=title, kind=kind)["id"]
           for title, kind in (("Утро", "song"), ("Калинка", "choir"))}
    node, rig = _fake_node(), SimpleNamespace(library=library, ids=ids, deck=SILENCE, posts=[])
    node._player_owner = SimpleNamespace(now_playing=lambda: rig.deck)
    rig.tool = MusicLibraryTool(node, library, post=lambda *message: rig.posts.append(message))
    return rig


def _send(studio, chat=CHAT, **args):
    """Вызов, как его исполняет сервер: сначала тул подставляет id (``bind_arguments``), потом исполняет."""
    call = {"action": "send", **args}
    result = studio.tool.execute(**studio.tool.bind_arguments({**call, "chat": chat}))
    said = phrase_from_result(_as_dialog_result(call, result)).text
    assert said == result.message, "тул и диалог говорят об исходе одно и то же"
    return result


def _titles(studio):
    return [json.loads(text)["title"] for _chat, text, _kind in studio.posts]


# ── Какую песню слать ─────────────────────────────────────────────────────────────────────────────────────────────


def test_the_named_song_goes_to_the_chat_that_asked(studio):
    studio.tool.execute(action="list")
    result = _send(studio, track_id=studio.ids["Утро"])
    song = {"id": studio.ids["Утро"], "title": "Утро", "performer": "Роббокс"}
    assert studio.posts == [(CHAT, json.dumps(song, ensure_ascii=False), SONG_FILE)]
    assert result.success and result.message == "Отправляю «Утро» файлом."


def test_a_choir_is_signed_as_a_choir(studio):
    studio.tool.execute(action="list")
    _send(studio, track_id=studio.ids["Калинка"])
    assert json.loads(studio.posts[0][1])["performer"] == "Хор робота"


@pytest.mark.parametrize("args", [{}, {"track_ref": THIS}, {"track_ref": THIS, "track_id": "Калинка"}])
def test_this_song_is_the_one_that_plays(studio, args):
    """Играет запись — «эта песня» она, даже если модель взяла из списка другую."""
    studio.tool.execute(action="list")
    studio.library.generated.note(studio.ids["Калинка"])  # сочинена только что, но играет не она
    studio.deck = {"playing": True, "library_id": studio.ids["Утро"]}
    _send(studio, **{key: studio.ids.get(value, value) for key, value in args.items()})
    assert _titles(studio) == ["Утро"]


def test_in_silence_it_is_the_newest_song(studio):
    studio.library.increment_play_count(studio.ids["Утро"])
    studio.library.generated.note(studio.ids["Калинка"])
    _send(studio)
    assert _titles(studio) == ["Калинка"]


def test_then_the_last_one_that_played(studio):
    studio.library.increment_play_count(studio.ids["Утро"])
    _send(studio)
    assert _titles(studio) == ["Утро"]


def test_a_song_from_the_list_is_sent_while_the_synth_plays(studio):
    studio.tool.execute(action="list")
    studio.deck = SYNTH
    _send(studio, track_ref=THIS, track_id=studio.ids["Утро"])
    assert _titles(studio) == ["Утро"]


# ── Слать нечего ──────────────────────────────────────────────────────────────────────────────────────────────────


def _refusal(studio, **args):
    result = _send(studio, **args)
    assert not result.success and studio.posts == []
    return result.data["reason"], result.message


def test_by_voice_there_is_no_chat(studio):
    studio.deck = {"playing": True, "library_id": studio.ids["Утро"]}
    assert _refusal(studio, chat=None) == ("no_chat", "Файл присылаю только в Телеграм — попроси меня там.")


def test_the_synth_has_no_recording(studio):
    """Записанное раньше вместо играющего не подсовываем."""
    studio.library.generated.note(studio.ids["Калинка"])
    studio.deck = SYNTH
    assert _refusal(studio) == ("no_file", "Файла у этой музыки нет: её играет синтезатор, а не запись.")


def test_nothing_has_played_yet(studio):
    assert _refusal(studio) == ("no_track", "Не знаю, о каком треке речь: ничего из библиотеки ещё не играло.")


def test_a_lost_recording_is_not_promised(studio):
    (studio.library.root_dir / studio.ids["Утро"] / "track.mp3").unlink()
    studio.tool.execute(action="list")
    assert _refusal(studio, track_id=studio.ids["Утро"]) == (
        "file_lost", "Прислать не могу: «Утро» — запись не сохранилась.")


@pytest.mark.parametrize("made_up", ["Утро", NO_ID])
def test_an_id_out_of_thin_air_is_refused(studio, made_up):
    """Id, которого тул не называл, — ни настоящий, ни выдуманный (#4025)."""
    call = {"action": "send", "chat": CHAT, "track_id": studio.ids.get(made_up, made_up)}
    result = studio.tool.execute(**studio.tool.bind_arguments(call))
    assert result.data["reason"] == "unknown_track" and studio.posts == []
