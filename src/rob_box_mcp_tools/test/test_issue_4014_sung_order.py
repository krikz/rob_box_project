"""«Сыграй X и спой» (#4014, ADR-0176): названную вещь играет синт и поёт хор, а не свой стишок под случайный бит.

Проверка 11.12.2026: «сыграй Полёт валькирий и спой его» → ``choose_sing`` видел только «спой», путь — ``live:song``, форма
хода закрывала ``request_music``, и робот пел своё: вещь, которую человек назвал, никто не искал. Здесь три шва: слова →
просьба (:mod:`engine.sung_order`), просьба → путь хода (``SingRouteHost``), заказ → хор (``early_answer`` в
``request_music``). Без хора отказ прежний — ``decline:cover_and_vocal`` (``test_issue_4015_named_song``).
"""

from __future__ import annotations

import asyncio

import pytest

from rob_box_dialog.address import VOICE, Addressed
from rob_box_dialog.session import Session
from rob_box_dialog.turn import TurnEngine
from rob_box_mcp_tools.engine import choir_order as co
from rob_box_mcp_tools.engine.engine_tools import SOURCE_DECLINED
from rob_box_mcp_tools.engine.gen import choir as gc
from rob_box_mcp_tools.engine.sing_route import NAMED_ROUTE
from rob_box_mcp_tools.engine.sung_order import choir_words, sung_order

from .test_issue_5542_choir_order import _ask, _choir, stand  # noqa: F401 — стенд ``request_music`` с хором
from .test_sing_route_host_4079 import OrderPorts, _host, _named_host

pytestmark = pytest.mark.unit

VALKYRIES = "Робот, сыграй Полёт валькирий и спой его"
#: Исходная просьба карточки (Telegram, 24.10).
HILL = "сгенерируй Running Up That Hill на балалайке и гуслях и спой женским голосом молодой китаянки"


# ── слова → просьба ──


@pytest.mark.parametrize(
    "text, name",
    [
        (VALKYRIES, "полет валькирий"),
        ("спой калинку и сыграй", "калинку"),
        ("сыграй и спой калинку", "калинку"),
        ("сыграй яблони и груши и спой", "яблони и груши"),
        ("сыграй в лесу родилась елочка и спой", "в лесу родилась елочка"),
        # инструменты и голос — не часть названия
        (HILL, "running up that hill"),
        ("сыграй калинку под гитару и спой", "калинку"),
    ],
)
def test_the_piece_to_play_and_sing_is_named_without_the_words_about_music(text, name):
    order = sung_order(text)
    assert (order.name, order.sure) == (name, True)


@pytest.mark.parametrize("text", ["включи свет и спой", "поставь калинку и спой", "сыграй частушки и спой",
                                  "сыграй колыбельную и спой", "сыграй русскую народную и спой", "сыграй в города и спой"])
def test_a_thing_that_may_be_no_piece_is_left_to_the_library(text):
    assert sung_order(text).sure is False


@pytest.mark.parametrize("text", ["сыграй калинку", "спой калинку", "спой хором калинку", "спой про енота",
                                  "сыграй калинку и спой катюшу", "сыграй калинку и спой погромче", "сыграй и спой",
                                  "сыграй что-нибудь и спой", "сочини песню про кота и спой", ""])
def test_other_requests_are_not_this_one(text):
    assert sung_order(text) is None


# ── просьба → путь хода ──


def test_the_named_piece_goes_to_the_order_before_the_word_sing_takes_the_turn():
    host, lines, asked = _named_host(known=False)
    assert host(VALKYRIES, (), False) == NAMED_ROUTE
    assert asked == []  # вещь названа: нет её в библиотеке — это скажет тул, а не свой стишок
    assert lines == ["🎚️ [named] путь хода play:named: «полет валькирий» просят сыграть и спеть, заказ — кодом"]


def test_the_voice_the_choir_cannot_take_stays_in_the_log():
    host, lines, _asked = _named_host(known=False)
    assert host(HILL, (), False) == NAMED_ROUTE
    assert lines == [
        "🎚️ [named] путь хода play:named: «running up that hill» просят сыграть и спеть, заказ — кодом; "
        "непонятые=['женским голосом молодой китаянки']: голоса хор не меняет"
    ]


@pytest.mark.parametrize("known, route", [(True, NAMED_ROUTE), (False, "live:song")])
def test_the_library_decides_when_the_thing_may_be_no_piece(known, route):
    host, _lines, asked = _named_host(known)
    assert host("включи свет и спой", (), False) == route
    assert asked == ["включи свет"]


@pytest.mark.parametrize("text, route", [
    ("сыграй калинку и спой катюшу", "live:song"), ("сыграй калинку, спой её и станцуй", "live:song"),
    ("сыграй весёлое и спой", "live:song"), ("спой вживую", "live:song"),
    ("сгенерируй песню про кота и спой", "generate:song:V6"),
])
def test_other_singing_goes_its_old_way(text, route):
    host, _lines, asked = _named_host()
    assert host(text, (), False) == route and asked == []


def test_a_named_voice_of_the_registry_sings_live():
    """«…голосом Алисы»: чужим голосом поёт выступление, у хора такого голоса нет."""
    host, _lines = _host()
    assert host("сыграй калинку и спой голосом Алисы", (), False, voiced=True) == "live:song"


def test_the_turn_orders_the_piece_without_the_model():
    host, _lines, _asked = _named_host()
    ports = OrderPorts()
    engine = TurnEngine(Session("personality"), ports, system_prompt="Ты робот.", sing=host)
    done = asyncio.run(engine.run(Addressed("сыграй калинку и спой её", VOICE)))
    assert ports.asked == [] and done.llm_calls == 0
    assert ports.executed == [("request_music", {"intent": "melody", "text": "сыграй калинку и спой её"})]
    assert ports.said == ["Ставлю «Калинка»."]


# ── заказ → хор ──


@pytest.mark.parametrize("intent, text, heard, words", [
    ("melody", "сыграй калинку и спой её", "Робот, сыграй калинку и спой её", ("калинку", "калинку")),
    # название модель написала верно, а распознавание — нет: ищут оба
    ("melody", "сыграй калинку и спой", "сыграй малинку и спой", ("калинку", "малинку")),
    ("melody", "Калинка", "сыграй калинку и спой", ("Калинка", "калинку")),
    ("melody", "сыграй калинку и спой", None, ("калинку", "калинку")),
    ("melody", HILL, HILL, ("running up that hill", "running up that hill")),
    ("melody", "спой хором калинку", "робот спой хором калинку", ("спой хором калинку", "робот спой хором калинку")),
    ("track", "сыграй калинку хором и спой", "сыграй калинку хором и спой", ("калинку", "калинку")),
    ("track", "сыграй клубняк и спой", "сыграй клубняк и спой", None),
    ("melody", "сыграй калинку", "сыграй калинку", None),
    ("melody", "спой калинку", "спой калинку", None),
])
def test_the_choir_gets_the_name(intent, text, heard, words):
    assert choir_words(intent, text, heard) == words


def test_the_piece_is_played_and_then_sung_by_the_choir(stand):  # noqa: F811 — фикстура
    result = _ask(stand, "робот сыграй валькирии и спой")
    assert result.success and result.data["pending"] == gc.KIND, result
    assert result.data["melody_id"] == "rideofth"  # мелодия та же, что у «сыграй валькирии» и «спой хором валькирии»
    assert result.data["source_message"] == co.wait_text(result.data["title"])
    assert len(stand.jobs) == 1


@pytest.mark.parametrize("how", ["её", "женским голосом молодой китаянки"])
def test_a_ready_choir_sings_at_once(stand, how):  # noqa: F811 — фикстура
    ready = _choir(stand.lib, "Калинка", ["калинка"])
    result = _ask(stand, f"сыграй калинку и спой {how}")
    assert result.success and result.data["library_id"] == ready and not stand.jobs


def test_a_piece_without_notes_is_refused_by_name(stand):  # noqa: F811 — фикстура
    result = _ask(stand, "сыграй загадку и спой её")
    assert not result.success and result.data["reason"] == SOURCE_DECLINED
    assert result.data["message"] == "Не нашёл ноты «загадку»."
    assert not stand.jobs and not stand.rig.owner.is_playing()
