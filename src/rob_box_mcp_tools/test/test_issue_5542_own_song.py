"""«Спой весну» (#5542): песню, которую робот уже пел, он играет, а не сочиняет вместо неё стишок.

Робот 27.12.2026, голосом: «спой хором под землёй» - готовая песня через 0,7 с; «спой под землёй» и «спой свою песню
весна» - свой стишок под бит; «включи песню под землёй» - «Under The Sea» и заказ платного кавера. Три шва: слова → название
(:mod:`engine.own_song`), просьба → путь хода (``SingRouteHost``), заказ → запись (``early_answer`` в ``request_music``).
"""

from __future__ import annotations

import pytest

from rob_box_mcp_tools.engine.choir_say import ready_text
from rob_box_mcp_tools.engine.known_piece import KNOWN_INTENT
from rob_box_mcp_tools.engine.own_song import song_title
from rob_box_mcp_tools.engine.sing_route import NAMED_ROUTE

from .test_issue_5542_choir_order import _ask, _choir, stand  # noqa: F401 — стенд ``request_music`` с хором
from .test_sing_route_host_4079 import _host, _named_host

pytestmark = pytest.mark.unit

UNDER = "Под землёй"
UNDER_NAMES = ["под землёй", "песню под землёй"]


@pytest.mark.parametrize("text, title", [
    ("спой весну", "весну"), ("ну спой нам ещё раз свою песню весна, пожалуйста", "весна"), ("спой под землёй", "под землей"),
    ("включи песню под землёй", "под землей"), ("включи под землёй", "под землей"), ("поставь песню весна", "весна"),
])
def test_title_of_the_song_is_heard(text, title):
    assert song_title(text) == title


@pytest.mark.parametrize("text", [
    "включи весну", "включи свет", "спой", "спой песню", "спой ещё раз", "спой про весну", "спой песню о весне",
    "сыграй весну", "расскажи и спой", "под землёй", "спой погромче", "спой хором весну", "спой весёлую песню",
    "спой с Suno песню про кабана", "",
])
def test_other_requests_name_no_song(text):
    assert song_title(text) == ""


@pytest.mark.parametrize("text", ["спой под землёй", "спой свою песню под землёй", "включи песню под землёй",
                                  "включи под землёй"])
def test_song_the_robot_sang_is_played_from_the_shelf(stand, text):  # noqa: F811 — фикстура
    ready = _choir(stand.lib, UNDER, UNDER_NAMES)
    result = _ask(stand, text)
    assert result.success and result.data["library_id"] == ready and not stand.jobs, result
    assert result.data["source_message"] == ready_text(UNDER)
    assert stand.req.execute(intent=KNOWN_INTENT, text=text).data["known"] is True


@pytest.mark.parametrize("text", ["спой под водой", "спой про подземелье", "спой песенку повеселее"])
def test_another_song_is_not_taken_for_it(stand, text):  # noqa: F811 — фикстура
    _choir(stand.lib, UNDER, UNDER_NAMES)
    assert stand.req.choir.knows(text) is False and stand.req.choir.sing_own(text) is None


@pytest.mark.parametrize("known, route", [(True, NAMED_ROUTE), (False, "live:song")])
def test_the_shelf_decides_before_the_word_sing_takes_the_turn(known, route):
    host, lines, asked = _named_host(known)
    assert host("спой весну", (), False) == route and asked == ["спой весну"]
    assert ("🎚️ [named] путь хода play:named: «весну» — робот знает, заказ — кодом" in lines) is known


@pytest.mark.parametrize("text", ["спой про кота", "спой весну и станцуй", "спой песню"])
def test_other_singing_does_not_ask_the_shelf(text):
    host, _lines, asked = _named_host()
    assert host(text, (), False) != NAMED_ROUTE and asked == []


def test_a_named_voice_of_the_registry_sings_live():
    host, _lines = _host()
    assert host("спой весну голосом Алисы", (), False, voiced=True) == "live:song"
