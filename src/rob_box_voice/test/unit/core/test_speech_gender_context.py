"""Род речи робота в снимке хода: ``speech_gender`` по звучащему голосу (сцена владельца 18.12.2026).

Подсказка модели велит брать род о себе из ``speech_gender`` («я сделал» / «я сделала»), а раздел пропал вместе с путём
v1 (#4359, 04.11.2026): модель угадывала - на сцене 18.12.2026 07:20Z при мужском голосе «Весельчак» робот говорил «я
видела», «я приехала, понаблюдала». Раздел считает код по каталогу голосов (#3696), а не модель по имени голоса.
"""

from __future__ import annotations

import ast
import types
from pathlib import Path

import pytest

from rob_box_core.msg_stub import install_dialog_msgs_stub

install_dialog_msgs_stub()

from rob_box_dialog import knowledge as kn  # noqa: E402
from rob_box_dialog.context import build_context  # noqa: E402

from rob_box_voice.core import plan_host  # noqa: E402

DIALOG_NODE = Path(plan_host.__file__).resolve().parents[1] / "dialog_node.py"


def _node(provider: str = "minimax", applied: str | None = None) -> types.SimpleNamespace:
    voice = types.SimpleNamespace(applied=applied, provider=provider if applied else None)
    return types.SimpleNamespace(_actual_tts_provider=provider, _actual_tts_voice=None,
                                 _session=types.SimpleNamespace(snapshot=types.SimpleNamespace(voice=voice)))


@pytest.mark.parametrize("provider, applied, gender", [
    ("minimax", "English_Jovialman", "male"),  # «Весельчак» сцены 18.12
    ("minimax", "Russian_BrightHeroine", "female"),
    ("yandex", "alena", "female"),
    ("yandex", "omazh", "male"),  # средний пол каталога - робот «он»
    ("minimax", "voice_not_in_catalog", "male"),  # голос вне каталога
])
def test_speech_gender_is_the_gender_of_the_robot_voice(provider, applied, gender):
    assert plan_host.speech_gender(_node(provider, applied)) == gender


def test_the_default_voice_speaks_as_he():
    assert plan_host.speech_gender(_node()) == "male"


def test_the_section_reaches_the_window():
    assert "speech_gender" in kn.CONTEXT_SECTIONS
    window = build_context({"speech_gender": plan_host.speech_gender(_node(applied="English_Jovialman"))})
    assert "<speech_gender>male</speech_gender>" in window


def test_the_host_puts_the_section_into_every_turn():
    """``dialog_node._sections`` - снимок каждого хода: раздел рода рядом с ``tts_context``."""
    tree = ast.parse(DIALOG_NODE.read_text(encoding="utf-8"))
    sections = next(n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef) and n.name == "_sections")
    keys = {key.value for node in ast.walk(sections) if isinstance(node, ast.Dict)
            for key in node.keys if isinstance(key, ast.Constant)}
    assert {"tts_context", "speech_gender"} <= keys
