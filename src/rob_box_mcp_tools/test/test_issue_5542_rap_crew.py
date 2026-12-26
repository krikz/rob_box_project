"""«Зачитай рэп хором» (#5542): читают несколько голосов, а не поют песню на прочитанное перед этим.

Слово Шифу 26.12.2026 12:31Z: «я попросил зачитать рэп хором, но он не рэп сделал, а песенку». Журнал: «зачитай рэпчик
хором» после стихов под музыку — хор разложил на голоса те самые стихи.
"""

from __future__ import annotations

import importlib.util
import json

import pytest

from rob_box_mcp_tools.engine import choir_order as co
from rob_box_mcp_tools.engine.choir_request import NEW, choir_request
from rob_box_mcp_tools.engine.gen import choir as gc

from .test_issue_5542_choir_compose import SONG, studio  # noqa: F401 — фикстура
from .test_issue_5542_choir_order import stand  # noqa: F401 — фикстура

pytestmark = pytest.mark.unit

READ = "Утро тихое в окно заглянет,\nСолнце в комнату войдёт.\nКто проснулся, пусть не вянет:\nРобот песенку поёт."


@pytest.mark.parametrize("heard, topic, recited", [
    ("робот зачитай рэпчик хором", "", False),  # живой ход 26.12.2026 12:29:41Z
    ("зачитай рэп хором про енота", "про енота", False),
    ("хором прочитай рэп для бабушки", "для бабушки", False),
    ("зачитай этот рэп хором", "", True),
    ("спой хором этот рэп", "", True),
    ("зачитай рэп толпой про гаражи", "про гаражи", False),
    ("а теперь прочитай хором", "", True),  # названия нет — то, что читал
    ("прочитай хором стих про зиму", "про зиму", False),
])
def test_the_rap_is_new_unless_it_is_this_one(heard, topic, recited):
    asked = choir_request(heard, heard)
    assert (asked.rap, asked.how, asked.topic, asked.recited) == (True, NEW, topic, recited)


def _ask(studio, text, recited=""):  # noqa: F811
    return studio.req.execute(intent="melody", text=text, heard_text=text, recited=recited)


def test_a_rap_is_written_and_read_not_the_verses_heard_before(studio, monkeypatch):  # noqa: F811
    monkeypatch.setattr(studio.req.choir._guests, "next", lambda: "elephant")  # noqa: SLF001
    result = _ask(studio, "робот зачитай рэпчик хором", READ)
    assert result.data["pending"] == co.NEW_SONG
    assert result.data["source_message"] == "Сочиняю рэп — через минуту-другую зачитаем хором."
    studio.jobs.pop()()
    assert studio.wrote == [("робот зачитай рэпчик хором", "")]
    assert studio.said == ["Придумал: «Снег во дворе». Раздаём строчки."]
    order = studio.render.orders[0]
    assert order["rap"] is True and order["words"]["verse"] == list(SONG.verse) and order["guest"] == "elephant"


def test_the_rap_is_on_the_shelf_but_not_among_the_songs(studio):  # noqa: F811
    _ask(studio, "зачитай рэп хором про снег")
    studio.jobs.pop()()
    row = studio.maker.shelf(gc.RAP)[0]
    assert row["title"] == "Снег во дворе (рэп хором)" and gc.performer(row) == gc.RAP
    assert studio.maker.shelf() == []  # «спой что-нибудь хором» его не берёт


def test_this_rap_is_read_by_the_crew_and_the_second_time_from_the_shelf(studio, monkeypatch):  # noqa: F811
    given = []
    monkeypatch.setattr(co, "sing_given", lambda ask, said, text: given.append(text) or SONG)
    first = _ask(studio, "зачитай этот рэп хором", READ)
    assert first.data["source_message"] == "Раздаю строчки — через минуту-другую зачитаем хором."
    studio.jobs.pop()()
    assert given == [READ] and studio.render.orders[0]["rap"] is True
    again = _ask(studio, "зачитай этот рэп хором", READ)
    assert again.data["source_message"] == "Читаем хором «Снег во дворе»." and not studio.jobs


@pytest.mark.skipif(importlib.util.find_spec("scipy") is None, reason="нет scipy")
def test_the_order_becomes_verses_and_a_hook(monkeypatch):
    from rob_box_mcp_tools.engine.gen import choir_render as cr

    def syllables(_engine, line):
        words = line.split()
        return [{"text": word, "onset": [], "nucleus": {"ipa": "a", "stress": 1}, "coda": [], "wordEnd": True,
                 "phraseEnd": word is words[-1]} for word in words]

    monkeypatch.setattr(cr, "line_syllables", syllables)
    lines = {"verse": ["раз два три четыре"] * 4, "chorus": ["эй давай вставай"] * 4, "second": ["пять шесть семь"] * 4}
    words = {**lines, "title": "Счёт", "mood": "major", "pace": "medium"}
    order = {"title": "Счёт", "words": words, "seed": 1, "rap": True, "guest": "seal"}
    plan = cr.order_plan(json.loads(json.dumps(order)), "движок")
    read = [voice for voice in plan.voices if voice.name.startswith("mc")]
    assert len(read) == 16 and plan.beats  # два куплета и припев после каждого, под битбокс
    assert [note[3].text for note in read[0].clip.notes] == lines["verse"][0].split()
    assert sum(voice.clip.body == "seal" for voice in plan.voices) >= 2  # гость — до первой строки и после последней
