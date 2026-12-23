"""#7002, #7034, #3868: ``/stop``, кнопку «Стоп навиг.», ``/stopmusic``, ``/clear`` и кнопки под вопросом «Поехали?»
узнаёт код диалога, а не модель.

Бот слал диалогу строку ``/stop``. Стоп-слова в ней нет, реплика уходила модели, и останавливать ли робота, решала
она. Теперь бот шлёт слова из ``chat_refs``. Тест берёт правила из того же пакета ядра, что стоит в образе голоса:
перестанет ядро узнавать эти слова — кнопка снова начнёт спрашивать модель, и робот поедет дальше.
"""

from __future__ import annotations

import importlib.util
from pathlib import Path

import pytest

from rob_box_dialog import trip_ask
from rob_box_dialog.address import SOURCE_TELEGRAM
from rob_box_dialog.agents import agent_spec, allows_tier1
from rob_box_dialog.command import Command, ToolCall
from rob_box_dialog.grammar import match
from rob_box_dialog.interrupt import on_interrupt
from rob_box_dialog.profile import load_profile
from rob_box_dialog.session import MusicStateRef, Session

REPO = Path(__file__).resolve().parents[3]
ROBOT_PROFILE = REPO / "docker" / "sound" / "config" / "assistant.yaml"

pytestmark = pytest.mark.skipif(not ROBOT_PROFILE.is_file(), reason="нет docker/ (окружение без профиля робота)")


def _chat_refs():
    path = REPO / "src/rob_box_telegram/rob_box_telegram/chat_refs.py"
    spec = importlib.util.spec_from_file_location("chat_refs_stop_words", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


BOT = _chat_refs()


def _snapshot(state: str):
    """Чем робот занят в момент нажатия: ничем, играет музыку, ведёт сет, молчит по просьбе."""
    session = Session("telegram", wake_words=load_profile(ROBOT_PROFILE).wake_personality)
    if state in ("music", "dj"):
        session.set_music(MusicStateRef(state="playing"))
    if state == "dj":
        session.push_scene("DJ", "user")
    if state == "silence":
        session.push_scene("Silence", "user")
    return session.snapshot


@pytest.mark.parametrize("state", ["idle", "music", "dj", "silence"])
@pytest.mark.parametrize("words, keeps_music", [(BOT.STOP_ALL_WORDS, False), (BOT.STOP_MOTION_WORDS, True)])
def test_stop_words_of_the_bot_are_a_clear_stop_of_motion(words, keeps_music, state):
    snapshot = _snapshot(state)
    command = match(words, snapshot)
    assert (command.kind, command.disputed, command.rest) == ("stop_all", False, "")
    assert bool(command.args.get("keep_music")) is keeps_music
    stop = on_interrupt(words, snapshot)
    assert stop.interrupts and stop.stop_motion
    # Музыку гасит только /stop, и только когда есть что гасить.
    assert bool(stop.music) is (not keeps_music and state in ("music", "dj"))


@pytest.mark.parametrize("state", ["music", "dj"])
def test_stopmusic_words_turn_the_music_off_and_leave_the_motion(state):
    snapshot = _snapshot(state)
    command = match(BOT.STOP_MUSIC_WORDS, snapshot)
    assert (command.kind, command.disputed, command.rest) == ("music_off", False, "")
    assert not on_interrupt(BOT.STOP_MUSIC_WORDS, snapshot).stop_motion


@pytest.mark.parametrize("state", ["idle", "silence"])
def test_stopmusic_words_are_ordinary_text_while_nothing_plays(state):
    """Гасить нечего: ответит модель. Поездку эти слова не трогают и тогда."""
    assert match(BOT.STOP_MUSIC_WORDS, _snapshot(state)) is None
    assert not on_interrupt(BOT.STOP_MUSIC_WORDS, _snapshot(state)).stop_motion


@pytest.mark.parametrize("state", ["idle", "music", "dj", "silence"])
def test_clear_words_start_the_conversation_over(state):
    command = match(BOT.NEW_SESSION_WORDS, _snapshot(state))
    assert (command.kind, command.disputed, command.rest) == ("new_session", False, "")


@pytest.mark.parametrize("kind", ["stop_all", "music_off", "new_session"])
def test_chat_agent_is_allowed_to_run_these_by_code(kind):
    assert allows_tier1(agent_spec("telegram"), kind)


@pytest.mark.parametrize("command", ["/stop", "/stopmusic", "/clear"])
def test_the_slash_command_itself_is_ordinary_text_for_the_dialogue(command):
    """Почему бот не может просто переслать команду строкой: код ядра её не узнаёт, решала бы модель."""
    for state in ("idle", "music", "dj", "silence"):
        assert match(command, _snapshot(state)) is None


ROUTE = Command(
    actions=tuple(ToolCall("navigate_to_waypoint", {"waypoint": name}) for name in ("столовая", "аудитория 101"))
)


@pytest.mark.parametrize("state", ["idle", "music", "dj", "silence"])
@pytest.mark.parametrize("words, goes", [(BOT.ROUTE_GO_WORDS, True), (BOT.ROUTE_NO_WORDS, False)])
def test_buttons_under_the_route_question_are_an_answer_and_stop_nothing(words, goes, state):
    """Кнопка отвечает на вопрос, а робот тем временем занят своим: ни музыка, ни чужая поездка от неё не гаснут."""
    session = Session("telegram", wake_words=load_profile(ROBOT_PROFILE).wake_personality)
    trip_ask.offer_route(session, ROUTE, "tg:42:700", "объедь столовую и аудиторию 101")
    snapshot = _snapshot(state)
    assert match(words, snapshot) is None
    assert not on_interrupt(words, snapshot).interrupts
    reply = trip_ask.reply(session, words, SOURCE_TELEGRAM)
    assert (reply.yes, reply.command.actions) == (goes, ROUTE.actions)
