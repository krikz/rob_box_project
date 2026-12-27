"""«Забудь меня» (ADR-0123 §11, #7152): профиль голоса стирает ``speaker_id_node`` - имя, кличка и эмбеддинги разом."""

from __future__ import annotations

import asyncio
import json
import sqlite3
import sys
from types import SimpleNamespace
from unittest.mock import MagicMock

import numpy as np
import pytest
from rob_box_harness.memory import SQLiteVoiceMemory, get_speaker_profile, touch_speaker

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
    logger = SimpleNamespace(info=lines.append, warning=lines.append, error=lines.append)
    params = {"memory_db_path": str(tmp_path / "harness_voice.db")}
    made = SimpleNamespace(_db=SpeakerDatabase(str(tmp_path / "speakers.db")), _growth_session=None, lines=lines,
                           params=params, get_logger=lambda: logger,
                           get_parameter=lambda name: SimpleNamespace(value=params[name]))
    yield made
    made._db.close()


def _visits(node, speaker_ids, came=()):
    """Счётчики встреч (``harness_voice.db``) этих голосов; ``came`` - кто перед этим говорил с роботом."""

    async def ask():
        store = SQLiteVoiceMemory(db_path=node.params["memory_db_path"])
        await store.init()
        for speaker_id in came:
            await touch_speaker(store, speaker_id, now=1.0)
        found = [await get_speaker_profile(store, speaker_id) for speaker_id in speaker_ids]
        await store.teardown()
        return [profile and profile["dialog_count"] for profile in found]

    return asyncio.run(ask())


def _request(speaker_id):
    return json.dumps({"request_id": "r1", "speaker_id": speaker_id})


def test_the_profile_goes_with_its_embeddings(node):
    sasha_id = node._db.register("Саша", _voice(0), duration_sec=5.0)
    boris_id = node._db.register("Борис", _voice(1), duration_sec=5.0)
    node._growth_session = {"speaker_id": sasha_id, "name": "Саша"}
    assert forget_voice.forget(node, _request(sasha_id)) == {"request_id": "r1", "speaker_id": sasha_id, "ok": True}
    assert [speaker["id"] for speaker in node._db.list_speakers()] == [boris_id]
    assert node._db.orphaned_embedding_count() == 0 and node._growth_session is None
    assert node._db.identify(_voice(0)) is None and node._db.identify(_voice(1)).name == "Борис"


def test_the_count_of_visits_goes_too(node):
    sasha, boris = (node._db.register(name, _voice(index), duration_sec=5.0)
                    for index, name in enumerate(("Саша", "Борис")))
    assert _visits(node, [sasha, boris], came=[sasha, boris, boris]) == [1, 2]
    forget_voice.forget(node, _request(sasha))
    assert _visits(node, [sasha, boris]) == [None, 2]


def test_the_voice_is_forgotten_without_the_count(node, tmp_path):
    """Счётчик не открылся - имя и голос всё равно стёрты, а в журнале видно, что осталось."""
    (tmp_path / "папка").mkdir()
    node.params["memory_db_path"] = str(tmp_path / "папка")
    sasha = node._db.register("Саша", _voice(0), duration_sec=5.0)
    assert forget_voice.forget(node, _request(sasha))["ok"] is True
    assert any("счётчик встреч" in line for line in node.lines)


def test_a_locked_base_is_not_called_forgotten(node):
    """Ответа нет: тул дождётся срока и скажет, что имя и голос остались."""
    base, node._db = node._db, SimpleNamespace(delete_speaker=_locked, close=lambda: None)
    base.close()
    assert forget_voice.forget(node, _request("spk_1")) is None
    assert "не стёрт" in node.lines[-1]


def _locked(_speaker_id):
    raise sqlite3.OperationalError("database is locked")


def test_growth_of_another_profile_goes_on(node):
    sasha = node._db.register("Саша", _voice(0), duration_sec=5.0)
    node._growth_session = {"speaker_id": "другой", "name": "Борис"}
    forget_voice.forget(node, _request(sasha))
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
    forget_voice.forget(node, _request(sasha))
    assert not any("Саша" in line for line in node.lines)
