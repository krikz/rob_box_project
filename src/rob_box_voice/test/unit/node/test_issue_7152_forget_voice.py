"""«Забудь меня» (ADR-0123 §11, #7152): профиль голоса стирает ``speaker_id_node`` - имя, кличка и эмбеддинги разом."""

from __future__ import annotations

import json
import sys
from types import SimpleNamespace
from unittest.mock import MagicMock

import numpy as np
import pytest

# pyaudio/usb через audio_utils и respeaker_interface — железо, которого в тестах нет
for _hw in ("pyaudio", "usb", "usb.core", "usb.util", "sounddevice"):
    sys.modules.setdefault(_hw, MagicMock())

from rob_box_voice.core import forget_voice  # noqa: E402
from rob_box_voice.utils.speaker_embeddings import SpeakerDatabase  # noqa: E402

pytestmark = pytest.mark.unit


def _voice(index):
    vector = np.zeros(256, dtype=np.float32)
    vector[index] = 1.0
    return vector


@pytest.fixture
def node(tmp_path):
    lines = []
    logger = SimpleNamespace(info=lines.append, warning=lines.append)
    made = SimpleNamespace(_db=SpeakerDatabase(str(tmp_path / "speakers.db")), _growth_session=None, lines=lines,
                           get_logger=lambda: logger)
    yield made
    made._db.close()


def _request(speaker_id):
    return json.dumps({"request_id": "r1", "speaker_id": speaker_id})


def test_the_profile_goes_with_its_embeddings(node):
    sasha = node._db.register("Саша", _voice(0), duration_sec=5.0)
    boris = node._db.register("Борис", _voice(1), duration_sec=5.0)
    sasha_id, boris_id = (getattr(made, "speaker_id", made) for made in (sasha, boris))
    node._growth_session = {"speaker_id": sasha_id, "name": "Саша"}
    assert forget_voice.forget(node, _request(sasha_id)) == {"request_id": "r1", "speaker_id": sasha_id, "ok": True}
    assert [speaker["id"] for speaker in node._db.list_speakers()] == [boris_id]
    assert node._db.orphaned_embedding_count() == 0 and node._growth_session is None


def test_growth_of_another_profile_goes_on(node):
    sasha = node._db.register("Саша", _voice(0), duration_sec=5.0)
    node._growth_session = {"speaker_id": "другой", "name": "Борис"}
    forget_voice.forget(node, _request(getattr(sasha, "speaker_id", sasha)))
    assert node._growth_session["speaker_id"] == "другой"


@pytest.mark.parametrize("request_text, ok", [(_request("нет-такого"), False), (_request(""), False)])
def test_no_such_profile_is_said_honestly(node, request_text, ok):
    assert forget_voice.forget(node, request_text)["ok"] is ok


@pytest.mark.parametrize("broken", ["", "не json", "[]", json.dumps({"speaker_id": "x"})])
def test_a_broken_request_gets_no_answer(node, broken):
    assert forget_voice.forget(node, broken) is None
    assert "не разобрана" in node.lines[-1]


def test_the_name_does_not_get_into_the_log(node):
    """Человек просил себя забыть: в журнале только начало id."""
    sasha = node._db.register("Саша", _voice(0), duration_sec=5.0)
    forget_voice.forget(node, _request(getattr(sasha, "speaker_id", sasha)))
    assert not any("Саша" in line for line in node.lines)
