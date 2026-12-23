"""#7002: ``/stop`` и кнопку «Стоп навиг.» узнаёт код диалога, а не модель.

Бот слал диалогу строку ``/stop``. Стоп-слова в ней нет, реплика уходила модели, и останавливать ли робота, решала
она. Теперь бот шлёт слова из ``chat_refs``. Тест берёт правила стопа из того же пакета ядра, что стоит в образе
голоса: перестанет ядро узнавать эти слова — кнопка снова начнёт спрашивать модель, и робот поедет дальше.
"""

from __future__ import annotations

import importlib.util
from pathlib import Path

import pytest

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


def test_the_slash_command_itself_is_not_a_stop_for_the_dialogue():
    """Почему бот не может просто переслать ``/stop``: для ядра это обычный текст."""
    assert match("/stop", _snapshot("idle")) is None
