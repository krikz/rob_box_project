"""Звери в песнях хора (#5542): «спой калинку аллигатором» — солирует зверь, а в обычную песню он заходит гостем.

Живой ход 26.12.2026 12:32:00Z: на «спой аллигатором какую-нибудь интересную мелодию» робот прочитал стишок про
аллигаторов. Настоящие ``request_music`` и ``ChoirMaker`` на стенде ``test_issue_5542_choir_order``, счёт голосов
подставной.
"""

from __future__ import annotations

import importlib.util
import random
import re
from pathlib import Path

import numpy as np
import pytest

from rob_box_mcp_tools.engine import choir_order as co
from rob_box_mcp_tools.engine.choir_find import said_title
from rob_box_mcp_tools.engine.choir_group import solemn
from rob_box_mcp_tools.engine.choir_request import FIND, choir_request
from rob_box_mcp_tools.engine.gen import beasts
from rob_box_mcp_tools.engine.gen import choir as gc
from rob_box_music.arrange.creatures import CREATURES, ZOO

from .test_issue_5542_choir_order import RIDE_HEARD, _ask, _choir
from .test_issue_5542_choir_order import stand  # noqa: F401 — фикстура

pytestmark = pytest.mark.unit

HEARD = "робот спой аллигаторам какую нибудь интересную мелодию"  # так распознаватель отдал реплику Шифу
RIDE_BY_ALLIGATOR = "спой валькирии аллигатором"
RIDE_TITLE = "Ride Of The Valkyries"


@pytest.mark.parametrize("heard, singer, names", [
    (HEARD, "alligator", ()),
    ("спой калинку птичкой", "songbird", ("калинку",)),
    ("спой хором зверей калинку", ZOO, ("калинку",)),
    ("пропой мелодию слоном", "elephant", ()),
    ("спой что-нибудь весёлое тюленем", "seal", ()),
    ("пусть слон споёт катюшу", "elephant", ("катюшу",)),
    ("насвисти мелодию", "songbird", ()),
    ("спой хором калинку", "", ("калинку",)),
])
def test_the_request_names_the_singer_and_the_song(heard, singer, names):
    asked = choir_request(heard, heard)
    assert (asked.singer, asked.names, asked.how) == (singer, names, FIND)


def test_the_beast_sings_the_named_song_and_it_has_a_place_of_its_own_on_the_shelf(stand):  # noqa: F811
    result = _ask(stand, RIDE_BY_ALLIGATOR)
    assert result.success and result.data["pending"] == co.NEW_SONG
    assert result.data["source_message"] == (
        "Разучиваем «валькирии» — через минуту-другую споёт аллигатор, а пока послушай мелодию.")
    stand.jobs.pop()()
    order = stand.render.orders[0]
    assert order["singer"] == "alligator" and "guest" not in order and order["record"]["rtttl"]
    row = stand.maker.shelf("alligator")[0]
    assert row["title"] == f"{RIDE_TITLE} (поёт аллигатор)" and gc.performer(row) == "alligator"
    assert stand.maker.shelf() == [] and stand.maker.named(["валькирии"]) is None  # «спой хором» её не берёт
    again = _ask(stand, RIDE_BY_ALLIGATOR)
    assert again.data["library_id"] == row["id"] and not stand.jobs
    assert again.data["source_message"] == "Поёт аллигатор: «валькирии»."


def test_the_same_song_by_people_and_by_another_beast_is_another_record(stand):  # noqa: F811
    _ask(stand, RIDE_BY_ALLIGATOR)
    stand.jobs.pop()()
    for text in ("спой валькирии слоном", RIDE_HEARD):
        assert "pending" in _ask(stand, text).data, text
        stand.jobs.pop()()
    assert [order.get("singer") for order in stand.render.orders] == ["alligator", "elephant", None]


def test_without_a_name_the_beast_takes_a_tune_it_has_not_sung(stand, monkeypatch):  # noqa: F811
    monkeypatch.setattr(beasts, "TUNES", ("валькирии",))
    result = _ask(stand, HEARD)
    assert result.success and result.data["title"] == RIDE_TITLE


def test_without_a_name_the_song_on_the_deck_is_sung(stand):  # noqa: F811
    _choir(stand.lib, "Калинка", ["калинка"])
    _ask(stand, RIDE_HEARD)
    stand.rig.clock.run_until(stand.rig.clock.beat + 2)
    stand.jobs.pop()()
    assert co.deck_names(stand.req)
    assert _ask(stand, "а теперь спой это тюленем").data["title"] == RIDE_TITLE


def test_tunes_go_round():
    left = [{"tags": ["choir", tune]} for tune in beasts.TUNES[1:]]
    assert {beasts.tune_for(left, seed) for seed in range(9)} == {beasts.TUNES[0]}
    every = [{"tags": ["choir", tune]} for tune in beasts.TUNES]
    assert len({beasts.tune_for(every, seed) for seed in range(60)}) > 3


# ── гость ──

def test_a_usual_song_gets_a_guest_and_it_is_not_the_last_one(stand, monkeypatch):  # noqa: F811
    monkeypatch.setattr(stand.req.choir._guests, "next", iter(["seal", ""]).__next__)  # noqa: SLF001
    _ask(stand, RIDE_HEARD)
    stand.jobs.pop()()
    assert stand.render.orders[0]["guest"] == "seal" and "singer" not in stand.render.orders[0]
    assert stand.maker.shelf()[0]["title"].endswith("(хор)")


@pytest.mark.parametrize("names, quiet", [
    (("темная ночь",), True), (("смуглянку", "smuglyanka"), True), (("гимн ссср",), True), (("калинка",), False),
    ((), False)])
def test_no_beast_drops_in_on_a_war_song_or_an_anthem(names, quiet):
    assert solemn(names) is quiet


def test_guests_change_and_sometimes_nobody_comes():
    guests = beasts.Guests(random.Random(1))
    came = [guests.next() for _ in range(200)]
    assert set(came) == {beasts.NOBODY, *CREATURES}
    for at in range(beasts.GUEST_REST, len(came)):
        assert came[at] not in came[at - beasts.GUEST_REST:at]


@pytest.mark.parametrize("title, names, said", [
    ("Katyusha", ("катюшу", "katyusha"), "катюшу"),
    ("Калинка", ("калинку",), "Калинка"),
    ("Yesterday", ("yesterday",), "Yesterday"),
])
def test_a_foreign_title_is_said_as_it_was_asked_for(title, names, said):
    assert said_title(title, names) == said


def test_every_beast_of_the_engine_has_words_of_its_own():
    assert set(beasts.SINGS) == {*CREATURES, ZOO}
    assert beasts.wait_text(ZOO, "Калинка", False) == "Разучиваем «Калинка» — через минуту-другую споёт хор зверей."
    assert beasts.ready_text("elephant", "Калинка") == "Трубит слон: «Калинка»."


# ── звук ──

def test_the_record_is_played_at_the_speed_of_each_note():
    pytest.importorskip("scipy")
    from rob_box_mcp_tools.engine.gen import choir_mix as cm

    pitch, seconds = 860.0, 2.0
    record = np.sin(2 * np.pi * pitch * np.arange(int(seconds * cm.RATE)) / cm.RATE)
    speed = ((0.5, 0.5), (1.5, 0.25))  # полсекунды как есть, секунда вдвое ниже, дальше вчетверо
    sound = cm.at_speed(record, speed)
    assert len(sound) / cm.RATE == pytest.approx(1.5 + (seconds - 1.0) / 0.25, abs=0.01)
    for first, wanted in ((0.1, pitch), (0.8, pitch / 2), (3.0, pitch / 4)):
        part = sound[int(first * cm.RATE): int((first + 0.4) * cm.RATE)]
        spectrum = np.abs(np.fft.rfft(part * np.hanning(len(part))))
        assert np.argmax(spectrum) / 0.4 == pytest.approx(wanted, abs=3)
    assert cm.at_speed(record, ()) is record


def test_the_engine_of_the_image_knows_the_score_command():
    """Заплату накладывает Dockerfile голоса; команду зовёт ядро (``VoiceJob.command``)."""
    folder = Path(__file__).resolve().parents[3] / "docker/sound/voice_assistant"
    if not folder.is_dir():
        pytest.skip("тесты пакета без репозитория")
    recipe = (folder / "Dockerfile").read_text(encoding="utf-8")
    patch = (folder / "chimera_creature_score.patch").read_text(encoding="utf-8")
    assert "COPY docker/sound/voice_assistant/chimera_creature_score.patch /tmp/creature_score.patch" in recipe
    assert re.search(r"git apply /tmp/engine\.patch /tmp/creature_score\.patch", recipe)
    assert '"creature-score" => render::creature_score' in patch


@pytest.mark.skipif(importlib.util.find_spec("scipy") is None, reason="нет scipy")
@pytest.mark.parametrize("extra, body", [({"singer": "seal"}, "seal"), ({"guest": "songbird"}, "songbird"), ({}, "")])
def test_the_order_puts_the_beast_into_the_plan(extra, body):
    from rob_box_mcp_tools.engine.gen.choir_render import order_plan

    from .test_adr0158_pr4_cover import RIDE

    plan = order_plan({"title": RIDE_TITLE, "record": dict(RIDE), "out": "x.mp3", **extra})
    assert {voice.clip.body for voice in plan.voices} & set(CREATURES) == ({body} if body else set())
