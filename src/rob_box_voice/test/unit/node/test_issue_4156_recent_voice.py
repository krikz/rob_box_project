"""Issue #4156 — короткая фраза того, кого робот только что узнал.

Живой случай 28.12.2026: «робот, меня зовут Федот и я люблю чай» — записал; следом «запомни, я люблю чай» — «голос
знакомый, но не уверен чей». У фразы в 1,2–1,8 с тот же голос набирает 0,665–0,838, имя звучит с 0,80, остальные
профили отстают до 0,53. Правило — ``core/recent_voice.py``, замер — docs/dialog/voice_models_2026-12-24.md.

Узел собран без ROS (``object.__new__``, как в соседних тестах #2863 и #2829), база голосов настоящая.
"""

from __future__ import annotations

import collections
import json
import math
import sys
import threading
import types
from pathlib import Path
from unittest.mock import MagicMock

import numpy as np
import pytest

_audio_common = types.ModuleType("audio_common_msgs")
_audio_common_msg = types.ModuleType("audio_common_msgs.msg")
_audio_common_msg.AudioData = MagicMock
sys.modules.setdefault("audio_common_msgs", _audio_common)
sys.modules.setdefault("audio_common_msgs.msg", _audio_common_msg)

for _hw in ("pyaudio", "usb", "usb.core", "usb.util", "sounddevice"):
    sys.modules.setdefault(_hw, MagicMock())

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))

from rob_box_core.speaker_wire import speaker_result_to_payload  # noqa: E402

from rob_box_voice import speaker_id_node as sid_node  # noqa: E402
from rob_box_voice.core import recent_voice  # noqa: E402
from rob_box_voice.utils import speaker_embeddings as se_mod  # noqa: E402
from rob_box_voice.utils.speaker_embeddings import SpeakerDatabase, SpeakerMatch  # noqa: E402

LONG = 4.2  # речи хватает на эталон
SHORT = 1.4


def _axis(index: int) -> np.ndarray:
    vector = np.zeros(256, dtype=np.float32)
    vector[index] = 1.0
    return vector


def _voice(**scores: float) -> np.ndarray:
    """Вектор фразы с заданным сходством с голосами: ``_voice(fedot=0.70, anna=0.40)``; остаток — ни на кого."""
    vector = sum(score * VOICES[name] for name, score in scores.items())
    rest = 1.0 - sum(score * score for score in scores.values())
    return (vector + math.sqrt(max(rest, 0.0)) * _axis(200)).astype(np.float32)


VOICES = {"fedot": _axis(0), "anna": _axis(1), "guest": _axis(2)}


class _Clock:
    """Часы правила: время идёт, когда скажут."""

    def __init__(self) -> None:
        self.now = 1000.0

    def monotonic(self) -> float:
        return self.now


@pytest.fixture()
def clock(monkeypatch):
    clock = _Clock()
    monkeypatch.setattr(recent_voice, "time", clock)
    return clock


@pytest.fixture()
def node(tmp_path, monkeypatch, clock):
    monkeypatch.setattr(se_mod, "IDENTIFY_THRESHOLD", 0.72)
    monkeypatch.setattr(se_mod, "REGISTER_MATCH_THRESHOLD", 0.75)
    monkeypatch.setattr(se_mod, "GALLERY_WARMUP_SIZE", 1)  # галерея не растёт: счёт фразы — ровно тот, что задан
    monkeypatch.setattr(se_mod, "MIN_REGISTER_AUDIO_DURATION_SEC", 3.0)

    instance = object.__new__(sid_node.SpeakerIdNode)
    instance._db = SpeakerDatabase(str(tmp_path / "speakers.db"))
    instance._sample_rate = 16000
    instance._recent_embeddings = collections.deque(maxlen=20)
    instance._pending_register_name = None
    instance._pending_register_lock = threading.Lock()
    instance._result_pub = MagicMock()
    instance._e2e_mode_active = False
    instance.get_logger = MagicMock(return_value=MagicMock())
    instance._growth_session_gap_sec = 30.0
    instance._growth_session = None
    instance._growth_owner_min_score = 0.65
    instance._name_confidence_min_gap = 0.15
    instance._name_confidence_band_high = 0.80
    instance._name_tie_gap = sid_node.NAME_TIE_GAP
    instance._identify_min_voiced_sec = 1.0
    instance._unnamed_profiles_enabled = False
    yield instance
    instance._db.close()


def _say(node, vector: np.ndarray, voiced_sec: float = SHORT) -> dict:
    """Фраза от микрофона до ``/voice/speaker/result``."""
    node._result_pub.publish.reset_mock()
    node._db.embed_audio_ex = MagicMock(
        return_value=types.SimpleNamespace(embedding=vector, raw_sec=voiced_sec + 1.0, voiced_sec=voiced_sec)
    )
    node._process_utterance(b"\x00\x00" * 16000, "utt-4156")
    results = [
        speaker_result_to_payload(call.args[0]) for call in node._result_pub.publish.call_args_list
    ]
    assert len(results) == 1
    return results[0]


def _introduce(node, name: str, voice: str) -> str:
    """Человек представился: «меня зовут …»."""
    assert node._do_register(name, VOICES[voice], None, duration_sec=LONG, utterance_id="utt-intro")
    return next(row["id"] for row in node._db.list_speakers() if row["name"] == name)


@pytest.mark.parametrize("score", [0.665, 0.70, 0.79])
def test_short_phrase_right_after_introduction_has_the_name(node, clock, score):
    """Случай Федота: «запомни, я люблю чай» через минуту после «меня зовут Федот»."""
    fedot = _introduce(node, "Федот", "fedot")
    clock.now += 60

    result = _say(node, _voice(fedot=score))

    assert result["name"] == "Федот" and result["speaker_id"] == fedot
    assert result["confidence"] == pytest.approx(score, abs=0.001), "счёт — настоящий, не подтянутый"
    assert "tentative_kind" not in result
    assert result["epithet"] == node._db.get_epithet(fedot) is not None


def test_the_same_phrase_from_the_street_has_no_name(node, clock):
    """Никого не узнавали — короткой фразе верим не больше прежнего."""
    node._db.register("Федот", VOICES["fedot"], duration_sec=LONG)

    assert _say(node, _voice(fedot=0.70))["is_known"] is False
    assert _say(node, _voice(fedot=0.76))["name"] is None


def test_two_minutes_later_the_name_needs_the_full_score(node, clock):
    _introduce(node, "Федот", "fedot")
    clock.now += recent_voice.WINDOW_SEC + 1

    assert _say(node, _voice(fedot=0.76))["name"] is None
    assert _say(node, _voice(fedot=0.84))["name"] == "Федот", "уверенный счёт — как раньше"


def test_confident_phrase_opens_the_window_and_a_helped_one_does_not_prolong_it(node, clock):
    _introduce(node, "Федот", "fedot")
    clock.now += 500
    assert _say(node, _voice(fedot=0.86), voiced_sec=LONG)["name"] == "Федот"

    clock.now += 100
    assert _say(node, _voice(fedot=0.70))["name"] == "Федот"
    clock.now += 100
    assert _say(node, _voice(fedot=0.70)).get("name") is None, "двести секунд после последнего уверенного счёта"


@pytest.mark.parametrize("name", ["Анна", ""], ids=["другой человек", "голос без имени"])
def test_rival_nearby_leaves_the_name_unsaid(node, clock, name):
    node._db.register("Анна", VOICES["anna"], duration_sec=LONG)
    _introduce(node, "Федот", "fedot")
    if not name:
        with node._db._conn:
            node._db._conn.execute("UPDATE speakers SET name='' WHERE name='Анна'")

    assert _say(node, _voice(fedot=0.70, anna=0.60)).get("name") is None
    assert _say(node, _voice(fedot=0.70, anna=0.40))["name"] == "Федот"


def test_someone_else_right_after_is_not_the_one_who_introduced_himself(node, clock):
    """Посторонний, похожий на Федота на 0,60, и Анна из базы с короткой фразой."""
    node._db.register("Анна", VOICES["anna"], duration_sec=LONG)
    _introduce(node, "Федот", "fedot")

    assert _say(node, _voice(fedot=0.60)).get("name") is None
    assert _say(node, _voice(anna=0.75, fedot=0.30))["name"] is None, "Анну сегодня ещё не узнавали"
    assert _say(node, _voice(anna=0.86), voiced_sec=LONG)["name"] == "Анна"
    assert _say(node, _voice(anna=0.75, fedot=0.30))["name"] == "Анна"
    assert _say(node, _voice(fedot=0.70, anna=0.30)).get("name") is None, "теперь последней узнали Анну"


@pytest.mark.parametrize(
    ("voiced_sec", "score", "name"),
    [(1.9, 0.66, "Федот"), (2.1, 0.66, None), (2.1, 0.73, "Федот"), (3.0, 0.79, None), (3.0, 0.80, "Федот")],
)
def test_the_longer_the_phrase_the_more_it_must_show(node, clock, voiced_sec, score, name):
    _introduce(node, "Федот", "fedot")

    assert _say(node, _voice(fedot=score), voiced_sec=voiced_sec).get("name") == name


def test_second_person_introducing_himself_is_not_swallowed(node, clock):
    """Двое представляются подряд: похожий голос второго — новый человек, а не новое имя первого."""
    fedot = _introduce(node, "Федот", "fedot")
    clock.now += 10
    assert node._do_register("Кирилл", _voice(fedot=0.74), None, duration_sec=LONG, utterance_id="utt-2")

    names = {row["id"]: row["name"] for row in node._db.list_speakers()}
    assert names.pop(fedot) == "Федот" and list(names.values()) == ["Кирилл"]


def test_already_known_and_renamed_open_the_window_too(node, clock):
    _introduce(node, "Федот", "fedot")
    clock.now += 500
    assert node._do_register("Федот", _voice(fedot=0.76), None, duration_sec=2.0, utterance_id="utt-again")
    assert _say(node, _voice(fedot=0.70))["name"] == "Федот", "«я Федот» голосом Федота"

    clock.now += 500
    assert node._do_register("Фёдор", _voice(fedot=0.90), None, duration_sec=LONG, utterance_id="utt-rename")
    assert _say(node, _voice(fedot=0.70))["name"] == "Фёдор"


def test_nameless_profile_gets_no_name_and_forgotten_one_is_gone(node, clock):
    fedot = _introduce(node, "Федот", "fedot")
    node._db.delete_speaker(fedot)

    assert _say(node, _voice(fedot=0.70))["is_known"] is False

    recent_voice.remember(node, SpeakerMatch(speaker_id="sid", name="", confidence=0.9))
    nameless = SpeakerMatch(speaker_id="other", name="", confidence=0.7)
    assert recent_voice.confirmed(node, VOICES["guest"], nameless, SHORT) is None


def test_zero_window_turns_the_rule_off_on_a_running_node(node, clock):
    """``ros2 param set /speaker_id_node recent_voice_window_sec 0`` — без перезапуска."""
    _introduce(node, "Федот", "fedot")
    answer = node.parameters_callback([types.SimpleNamespace(name="recent_voice_window_sec", value=0.0)])

    assert answer.successful is True
    assert _say(node, _voice(fedot=0.70)).get("name") is None


def test_live_config_declares_the_window():
    config = Path(__file__).resolve().parents[5] / "docker/sound/config/voice_assistant/speaker_id_node.yaml"
    assert f"recent_voice_window_sec: {json.dumps(recent_voice.WINDOW_SEC)}" in config.read_text(encoding="utf-8")
