"""Слова новой песни хора (#5542): вопросы модели разом и заказ на песню из её слов.

Замер 24.12.2026 у DeepSeek: один ответ из десяти — битый JSON, обрыв связи виден через 36 с. Песня собирается из тех,
кто ответил вовремя; здесь — что чужой сбой её не роняет, какую модель спрашивают и что уходит в счёт голосов.
"""

from __future__ import annotations

import asyncio
from pathlib import Path

import pytest

from rob_box_mcp_tools.engine import chooser_model
from rob_box_mcp_tools.engine.gen import choir_words as cw
from rob_box_mcp_tools.engine.gen.choir import ChoirPiece
from rob_box_music.arrange.new_song import SongText
from rob_box_music.arrange.song_words import Ask

pytestmark = pytest.mark.unit

SONG = SongText(("раз строка", "два строка"), ("припев",), ("три строка",), mood="minor", pace="slow",
                title="Ёлка во дворе")
TUNE = ChoirPiece("Калинка", "kalinkav", record={"id": "kalinkav", "rtttl": "K:d=4,o=5,b=140:e,d"})


class Provider:
    """Подставная модель: на «молчи» не отвечает, на «сломайся» бросает, остальным возвращает вопрос."""

    def __init__(self):
        self.calls = []

    async def complete_json(self, system, user, schema, **options):
        self.calls.append(options)
        if user == "молчи":
            await asyncio.sleep(30)
        if user == "сломайся":
            raise ValueError("не JSON")
        return {"answer": user}


@pytest.fixture
def provider(monkeypatch):
    made = Provider()
    monkeypatch.setattr(chooser_model, "build_provider", lambda kind, env, **options: made)
    monkeypatch.setattr(cw, "ASK_DEADLINE_S", 0.2)
    return made


def _asks(*users):
    return [Ask("система", user, {"type": "object"}, temperature=1.1) for user in users]


def test_a_broken_or_silent_answer_leaves_the_others_in_place(provider):
    ask = cw.harness_ask_all(env={})
    assert ask(_asks("первая", "сломайся", "молчи", "четвёртая")) == [
        {"answer": "первая"}, None, None, {"answer": "четвёртая"}]
    assert ask([]) == []


@pytest.mark.parametrize("env, model", [
    ({}, "deepseek-v4-pro"), ({"LLM_HARNESS_PROVIDER": "deepseek"}, "deepseek-v4-pro"),
    ({"LLM_HARNESS_PROVIDER": "minimax"}, "")])  # у других провайдеров — их модель по умолчанию
def test_the_words_are_written_by_the_senior_model_without_reasoning(provider, env, model):
    cw.harness_ask_all(env=env)(_asks("первая"))
    assert provider.calls == [{"think": False, "temperature": 1.1, "model": model}]


def test_without_a_key_there_is_nobody_to_ask(monkeypatch, caplog):
    monkeypatch.setattr(chooser_model, "build_provider", lambda kind, env, **options: None)
    assert cw.harness_ask_all(env={}) is None and "нет ключа" in caplog.text


def test_the_same_words_make_the_same_song():
    piece = cw.song_piece(SONG, "ёлка")
    assert piece == cw.song_piece(SONG, "ёлка") and piece.seed > 0
    assert piece.request_key == f"choir:song:{piece.seed:08x}:v1"
    other = SongText(SONG.verse, SONG.chorus, ("другая строка",), title=SONG.title)
    assert cw.song_piece(other, "ёлка").request_key != piece.request_key


def test_the_same_words_of_another_length_or_on_another_tune_are_another_song():
    """Записи с тем же ключом хор берёт готовыми: минутная песня вместо трёхминутной — не она."""
    keys = {cw.song_piece(SONG, "ёлка", seconds, under).request_key
            for seconds in (None, 60.0, 180.0) for under in (None, TUNE)}
    assert len(keys) == 6


def test_the_song_is_found_again_by_its_topic_and_its_title():
    assert cw.song_piece(SONG, "двор зимой").names == ("двор зимой", "елка во дворе")
    assert cw.song_piece(SONG).names == ("елка во дворе",)
    untitled = SongText(SONG.verse, SONG.chorus, SONG.second)
    assert cw.song_piece(untitled, "двор зимой").title == "Двор зимой"
    assert cw.song_piece(untitled).title == cw.UNTITLED
    asked = ("приглашение на новый год под калинку",)
    assert cw.song_piece(SONG, "приглашение", None, TUNE, asked).names == ("приглашение", "елка во дворе", *asked)


def test_the_order_carries_the_words_and_the_seed_instead_of_notes():
    piece = cw.song_piece(SONG, "ёлка")
    order = piece.order(Path("song.mp3"))
    assert "record" not in order and "score" not in order
    assert order["seed"] == piece.seed and order["words"]["verse"] == SONG.verse and order["words"]["pace"] == "slow"
    assert "seconds" not in order and "under" not in order
    assert piece.lyrics == "раз строка\nдва строка\n\nприпев\n\nтри строка"


def test_the_order_carries_the_length_and_the_notes_of_the_known_tune():
    order = cw.song_piece(SONG, "ёлка", 120.0, TUNE).order(Path("song.mp3"))
    assert order["seconds"] == 120.0 and order["title"] == SONG.title
    assert order["under"] == {"title": "Калинка", "record": TUNE.record}
