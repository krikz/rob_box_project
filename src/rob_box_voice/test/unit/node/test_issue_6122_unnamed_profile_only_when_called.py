"""#6122 (вариант Б): профиль без имени — только голосу, который звал робота.

Замер 10–17.12: из 36 безымянных профилей за неделю 21 завёл голос из видео или разговор рядом — робот молчал,
слова вызова не звучало (17.12 07:45–09:10 диктор новостей 61 раз «узнавался» как «Приятель»). Теперь решение
«завести профиль» ждёт текста фразы: слово вызова — профиль, как раньше (#3858); нет — профиля нет. Опознание фразы
уходит сразу; узнавание уже заведённых не меняется.

Нода собрана через ``object.__new__``, как в тестах #3858.
"""

from __future__ import annotations

import collections
import sys
import threading
import types
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from typing import Deque, List, Optional, Tuple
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
from rob_box_voice.core import addressed_voice as av  # noqa: E402
from rob_box_voice.utils.speaker_embeddings import SpeakerDatabase  # noqa: E402

WAKE = ("робот", "роббокс", "тарс")
#: Фраза диктора из утреннего видео 17.12 (по смыслу; дословно не записывалась) и обращение к роботу.
NEWS = "в столице сегодня ожидается небольшой снег температура около нуля градусов"
CALL = "робот привет я тут впервые расскажи что ты умеешь"


class _Log:
    def __init__(self) -> None:
        self.lines: List[str] = []

    def info(self, line: str) -> None:
        self.lines.append(line)


class Clock:
    def __init__(self) -> None:
        self.t = 100.0

    def __call__(self) -> float:
        return self.t


# --- правило «звал робота» -----------------------------------------------------------------------------------------


@pytest.mark.parametrize("text, expected", [
    ("робот привет", True),
    ("тарс включи свет", True),
    (NEWS, False),
    ("", False),
    (CALL, True),
    ("и вот тогда этот робот беспрекословно подчинился но когда владелец увидел его в таком состоянии ушёл", False),
    ("знаешь что было вчера я пошёл в магазин а там такая очередь стояла скажи робот", True),
])
def test_called(text, expected):
    assert av.called(text, WAKE) is expected


# --- отложенный профиль ----------------------------------------------------------------------------------------------


def _voices(clock=None):
    log = _Log()
    voices = av.AddressedVoices(WAKE, submit=lambda run: run(), log=log, clock=clock or Clock())
    return voices, log


def test_call_after_the_phrase_enrolls():
    voices, _log = _voices()
    enrolled: List[str] = []
    assert voices.hold("u1", lambda: enrolled.append("u1")) is True
    assert enrolled == [] and voices.pending() == 1
    voices.on_utterance("u1", CALL, echo=False)
    assert enrolled == ["u1"] and voices.pending() == 0


def test_background_voice_gets_no_profile():
    voices, log = _voices()
    enrolled: List[str] = []
    voices.hold("u2", lambda: enrolled.append("u2"))
    voices.on_utterance("u2", NEWS, echo=False)
    assert enrolled == []
    assert any("🔕 [#6122]" in line and "не звал" in line for line in log.lines)


def test_echo_gets_no_profile():
    voices, log = _voices()
    enrolled: List[str] = []
    voices.hold("u3", lambda: enrolled.append("u3"))
    voices.on_utterance("u3", CALL, echo=True)
    assert enrolled == [] and any("эхо" in line for line in log.lines)


def test_text_before_the_embedding_is_remembered():
    """Реплика пришла раньше эмбеддинга (фраза рядом с речью робота: профили меняет вердикт stt_node)."""
    voices, _log = _voices()
    enrolled: List[str] = []
    voices.on_utterance("u4", CALL, echo=False)
    voices.hold("u4", lambda: enrolled.append("u4"))
    assert enrolled == ["u4"] and voices.pending() == 0


def test_no_text_in_time_gets_no_profile():
    clock = Clock()
    voices, log = _voices(clock)
    enrolled: List[str] = []
    voices.hold("u5", lambda: enrolled.append("u5"))
    clock.t += av.VERDICT_TIMEOUT_S - 1
    voices.expire()
    assert voices.pending() == 1
    clock.t += 2
    voices.expire()
    voices.on_utterance("u5", CALL, echo=False)  # опоздавшая реплика профиль уже не заводит
    assert enrolled == [] and voices.pending() == 0
    assert any("нет за" in line for line in log.lines)


def test_phrase_without_id_is_not_held():
    voices, _log = _voices()
    assert voices.hold("", lambda: None) is False


# --- нода биометрии --------------------------------------------------------------------------------------------------


class _Embed:
    def __init__(self, embedding, voiced_sec: float) -> None:
        self.embedding = embedding
        self.voiced_sec = voiced_sec
        self.raw_sec = voiced_sec


class _FakePublisher:
    def __init__(self) -> None:
        self.messages: list = []

    def publish(self, msg) -> None:
        self.messages.append(speaker_result_to_payload(msg))


def _embedding(seed: int) -> np.ndarray:
    v = np.random.default_rng(seed).standard_normal(256).astype(np.float32)
    return v / np.linalg.norm(v)


@pytest.fixture()
def node(tmp_path, monkeypatch):
    import rob_box_voice.utils.speaker_embeddings as se_mod

    monkeypatch.setattr(se_mod, "IDENTIFY_THRESHOLD", 0.72)
    monkeypatch.setattr(se_mod, "REGISTER_MATCH_THRESHOLD", 0.75)
    monkeypatch.setattr(se_mod, "GALLERY_WARMUP_SIZE", 5)
    monkeypatch.setattr(se_mod, "MIN_REGISTER_AUDIO_DURATION_SEC", 3.0)
    instance = object.__new__(sid_node.SpeakerIdNode)
    instance._db = SpeakerDatabase(str(tmp_path / "speakers.db"))
    instance._sample_rate = 16000
    instance._recent_embeddings: Deque[Tuple[float, np.ndarray, float, Optional[str]]] = collections.deque(maxlen=20)
    instance._MAX_EMBED_AGE_SEC = 30.0
    instance._REGISTER_UTTERANCE_WAIT_SEC = 0.2
    instance._REGISTER_UTTERANCE_POLL_SEC = 0.02
    instance._pending_register_name = None
    instance._pending_register_lock = threading.Lock()
    instance._result_pub = _FakePublisher()
    instance.get_logger = MagicMock(return_value=MagicMock())
    instance._growth_session_gap_sec = 30.0
    instance._growth_session = None
    instance._growth_owner_min_score = 0.65
    instance._name_confidence_min_gap = 0.15
    instance._name_confidence_band_high = 0.80
    instance._identify_min_voiced_sec = 1.0
    instance._unnamed_profiles_enabled = True
    instance._unnamed_profiles_max = 3
    instance._executor = ThreadPoolExecutor(max_workers=2)
    instance._addressed_voices = av.AddressedVoices(WAKE, submit=lambda run: run(), log=_Log())
    yield instance
    instance._executor.shutdown(wait=True)
    instance._db.close()


def _hear(node, embedding: np.ndarray, voiced_sec: float, utterance_id: str) -> list:
    node._db.embed_audio_ex = lambda *_a, **_k: _Embed(embedding, voiced_sec)
    before = len(node._result_pub.messages)
    node._process_utterance(b"\x00" * 3200, utterance_id)
    return node._result_pub.messages[before:]


def test_stranger_who_called_the_robot_gets_a_profile_after_the_text(node):
    (identified,) = _hear(node, _embedding(1), 4.5, "u1")
    assert identified["is_known"] is False and identified["utterance_id"] == "u1", "опознание — сразу, как раньше"
    assert node._db.list_speakers() == [], "профиля до текста фразы нет"
    node._addressed_voices.on_utterance("u1", CALL, echo=False)
    (profile,) = node._db.list_speakers()
    assert profile["name"] == "" and profile["epithet"]
    enrolled = node._result_pub.messages[-1]
    assert enrolled["source"] == "enroll" and enrolled["utterance_id"] == "u1"
    assert enrolled["speaker_id"] == profile["id"]


def test_voice_from_a_video_gets_no_profile(node):
    _hear(node, _embedding(2), 6.0, "u2")
    node._addressed_voices.on_utterance("u2", NEWS, echo=False)
    assert node._db.list_speakers() == []


def test_known_voice_is_not_held(node):
    """Узнанный голос профиля не заводит — ждать его текста нечего (рост и опознание как раньше)."""
    base = _embedding(3)
    _hear(node, base, 4.5, "u3")
    node._addressed_voices.on_utterance("u3", CALL, echo=False)
    _hear(node, base, 4.5, "u4")
    assert node._addressed_voices.pending() == 0


def test_rule_off_enrolls_at_once_as_before(node):
    """Параметр ``unnamed_profiles_addressed_only=false`` (правила нет) — профиль сразу, как в #3858."""
    node._addressed_voices = None
    (result,) = _hear(node, _embedding(4), 4.5, "u5")
    assert result["source"] == "enroll" and len(node._db.list_speakers()) == 1


def test_install_reads_the_wake_words_of_the_robot_profile(monkeypatch):
    from rob_box_voice import robot_profile

    profile = MagicMock(wake_personality=("робот",), wake_operator=("тарс",))
    monkeypatch.setattr(robot_profile, "load", lambda *_a: profile)
    subs: list = []
    fake = MagicMock()
    fake.create_subscription.side_effect = lambda *args: subs.append(args[1])
    voices = av.install(fake, enabled=True, submit=lambda run: run())
    assert voices is not None and voices.wake_words == ("робот", "тарс")
    assert sorted(subs) == sorted(["/voice/stt/utterance", "/voice/stt/echo"])
    assert av.install(MagicMock(), enabled=False, submit=lambda run: run()) is None
